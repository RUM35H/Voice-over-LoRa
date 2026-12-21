#include "config.h"
#include "diagnostics.h"
#include "wire_format.h"

#include <Arduino.h>
#include <cmath>
#include <esp_adc/adc_continuous.h>
#include <esp_attr.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <inttypes.h>
#include <soc/soc_caps.h>

namespace {
constexpr unsigned ADC_MAX = 4095;
constexpr uint64_t DMA_SAMPLE_PRODUCT = uint64_t(ADC_SAMPLE_RATE) * ADC_DMA_CHUNK_MS;
constexpr unsigned DMA_SAMPLES = DMA_SAMPLE_PRODUCT / 1000;
constexpr unsigned DMA_BYTES = DMA_SAMPLES * SOC_ADC_DIGI_RESULT_BYTES;
constexpr unsigned DECIMATION = ADC_SAMPLE_RATE / MIC_SAMPLE_RATE;
constexpr unsigned CAPTURE_SAMPLES = MIC_SAMPLE_RATE * MIC_CAPTURE_SECONDS;
constexpr unsigned PLOT_STRIDE = MIC_SAMPLE_RATE / MIC_PLOT_HZ;
constexpr bool PLOT_LEVELS = MIC_SERIAL_PLOTTER && MIC_PLOT_STYLE == MicPlotStyle::Levels;
constexpr bool PLOT_WAVEFORM = MIC_SERIAL_PLOTTER && MIC_PLOT_STYLE == MicPlotStyle::Waveform;
constexpr float PCM_COUNTS_PER_ADC_COUNT = 16.0f;
constexpr float PI_FLOAT = 3.14159265358979323846f;
constexpr adc_atten_t ATTENUATION = ADC_ATTENUATION_DB == 12 ? ADC_ATTEN_DB_12 :
    ADC_ATTENUATION_DB == 6 ? ADC_ATTEN_DB_6 : ADC_ATTENUATION_DB == 2.5f ? ADC_ATTEN_DB_2_5 : ADC_ATTEN_DB_0;
static_assert(ADC_ATTENUATION_DB == 0 || ADC_ATTENUATION_DB == 2.5f ||
              ADC_ATTENUATION_DB == 6 || ADC_ATTENUATION_DB == 12);
static_assert(ADC_SAMPLE_RATE >= SOC_ADC_SAMPLE_FREQ_THRES_LOW &&
              ADC_SAMPLE_RATE <= SOC_ADC_SAMPLE_FREQ_THRES_HIGH &&
              ADC_SAMPLE_RATE % MIC_SAMPLE_RATE == 0, "Use a supported ADC DMA rate divisible by the PCM rate");
static_assert(DMA_SAMPLE_PRODUCT % 1000 == 0 && DMA_BYTES > 0 &&
              DMA_BYTES % SOC_ADC_DIGI_DATA_BYTES_PER_CONV == 0, "Use a whole, word-aligned ADC DMA chunk");
static_assert(sizeof(adc_digi_output_data_t) == SOC_ADC_DIGI_RESULT_BYTES);
static_assert(MIC_CAPTURE_SECONDS > 0 && uint64_t(MIC_SAMPLE_RATE) * MIC_CAPTURE_SECONDS <= UINT32_MAX / sizeof(int16_t));
static_assert(MIC_LOWPASS_HZ > 0 && MIC_LOWPASS_HZ < MIC_SAMPLE_RATE / 2 &&
              MIC_FILTER_TAPS >= 3 && MIC_FILTER_TAPS % 2 == 1);
static_assert(MIC_DIGITAL_GAIN >= 0 && MIC_FIXED_DC_COUNTS >= 0 && MIC_FIXED_DC_COUNTS <= ADC_MAX);
static_assert(MIC_LEVEL_WINDOW_MS > 0);
static_assert(PLOT_STRIDE > 0 && MIC_SAMPLE_RATE % MIC_PLOT_HZ == 0);
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "Serial PCM is little-endian");

struct Samples {
  uint32_t rawCount = 0;
  uint32_t pcmCount = 0;
  unsigned rawMin = ADC_MAX;
  unsigned rawMax = 0;
  int pcmMin = INT16_MAX;
  int pcmMax = INT16_MIN;
  uint64_t rawSum = 0;
  int64_t pcmSum = 0;
  uint64_t pcmSquares = 0;
  uint32_t rawClips = 0;
  uint32_t pcmClips = 0;
  uint32_t badChannels = 0;
  uint32_t readTimeouts = 0;
  uint32_t readErrors = 0;
};

struct SignalReport {
  Samples samples;
  int64_t durationUs;
  uint32_t dmaOverruns;
};

struct PlotPoint {
  unsigned raw;
  float pcm;
};

struct FilterState {
  float history[MIC_FILTER_TAPS];
  unsigned oldest;
  unsigned phase;
  unsigned plotPhase;
  float dc;
  bool haveDc;
};

adc_continuous_handle_t adc;
adc_channel_t adcChannel;
portMUX_TYPE overrunLock = portMUX_INITIALIZER_UNLOCKED;
uint32_t dmaOverruns = 0;
alignas(4) uint8_t dmaData[DMA_BYTES];
float taps[MIC_FILTER_TAPS];
float dcAlpha;
FilterState filter;
QueueHandle_t signalReports;
QueueHandle_t plotPoints;
int16_t* captureBuffer;

bool IRAM_ATTR onPoolOverflow(adc_continuous_handle_t, const adc_continuous_evt_data_t*, void*) {
  portENTER_CRITICAL_ISR(&overrunLock);
  ++dmaOverruns;
  portEXIT_CRITICAL_ISR(&overrunLock);
  return false;
}

uint32_t overrunCount() {
  portENTER_CRITICAL(&overrunLock);
  const uint32_t count = dmaOverruns;
  portEXIT_CRITICAL(&overrunLock);
  return count;
}

void prepareFilter() {
  // Same Hamming-windowed sinc and DC estimator as the streaming transmitter.
  constexpr int center = (MIC_FILTER_TAPS - 1) / 2;
  constexpr float cutoff = MIC_LOWPASS_HZ / ADC_SAMPLE_RATE;
  float sum = 0;
  for (unsigned i = 0; i < MIC_FILTER_TAPS; ++i) {
    const int offset = int(i) - center;
    const float sinc = offset == 0 ? 2 * cutoff :
        sinf(2 * PI_FLOAT * cutoff * offset) / (PI_FLOAT * offset);
    const float window = 0.54f - 0.46f * cosf(2 * PI_FLOAT * i / (MIC_FILTER_TAPS - 1));
    taps[i] = sinc * window;
    sum += taps[i];
  }
  for (float& tap : taps) tap /= sum;
  dcAlpha = 1 - expf(-2 * PI_FLOAT * MIC_DC_CUTOFF_HZ / ADC_SAMPLE_RATE);
}

esp_err_t configureAdc() {
  adc_unit_t unit;
  esp_err_t error = adc_continuous_io_to_channel(MIC_ADC_PIN, &unit, &adcChannel);
  if (error != ESP_OK) return error;
  if (unit != ADC_UNIT_1) return ESP_ERR_INVALID_ARG;

  adc_continuous_handle_cfg_t buffers{};
  buffers.max_store_buf_size = DMA_BYTES * 12;
  buffers.conv_frame_size = DMA_BYTES;
  error = adc_continuous_new_handle(&buffers, &adc);
  if (error != ESP_OK) return error;

  adc_digi_pattern_config_t pattern{};
  pattern.atten = ATTENUATION;
  pattern.channel = adcChannel;
  pattern.unit = ADC_UNIT_1;
  pattern.bit_width = 12;
  adc_continuous_config_t config{};
  config.pattern_num = 1;
  config.adc_pattern = &pattern;
  config.sample_freq_hz = ADC_SAMPLE_RATE;
  config.conv_mode = ADC_CONV_SINGLE_UNIT_1;
  config.format = ADC_DIGI_OUTPUT_FORMAT_TYPE1;
  error = adc_continuous_config(adc, &config);
  if (error == ESP_OK) {
    adc_continuous_evt_cbs_t events{};
    events.on_pool_ovf = onPoolOverflow;
    error = adc_continuous_register_event_callbacks(adc, &events, nullptr);
  }
  if (error != ESP_OK) adc_continuous_deinit(adc);
  return error;
}

bool processRaw(unsigned raw, int16_t& output, Samples& stats) {
  ++stats.rawCount;
  stats.rawMin = min(stats.rawMin, raw);
  stats.rawMax = max(stats.rawMax, raw);
  stats.rawSum += raw;
  if (raw == 0 || raw == ADC_MAX) ++stats.rawClips;

  if constexpr (MIC_CONVERSION == MicConversion::StreamingOriginal) {
    if (!filter.haveDc) {
      filter.dc = float(raw);
      filter.haveDc = true;
    }
    filter.dc += dcAlpha * (float(raw) - filter.dc);
  } else {
    filter.dc = MIC_FIXED_DC_COUNTS;
  }
  filter.history[filter.oldest] = float(raw) - filter.dc;
  if (++filter.oldest == MIC_FILTER_TAPS) filter.oldest = 0;
  if (++filter.phase != DECIMATION) return false;
  filter.phase = 0;

  float filtered = 0;
  unsigned tap = 0;
  for (unsigned i = filter.oldest; i < MIC_FILTER_TAPS; ++i) filtered += taps[tap++] * filter.history[i];
  for (unsigned i = 0; i < filter.oldest; ++i) filtered += taps[tap++] * filter.history[i];
  float pcm = filtered * (PCM_COUNTS_PER_ADC_COUNT * MIC_DIGITAL_GAIN);
  if (pcm > INT16_MAX || pcm < INT16_MIN) {
    ++stats.pcmClips;
    pcm = pcm > INT16_MAX ? INT16_MAX : INT16_MIN;
  }
  output = int16_t(pcm);
  ++stats.pcmCount;
  stats.pcmMin = min(stats.pcmMin, int(output));
  stats.pcmMax = max(stats.pcmMax, int(output));
  stats.pcmSum += output;
  stats.pcmSquares += int32_t(output) * int32_t(output);
  return true;
}

esp_err_t readBlock(Samples& stats, int16_t* recording) {
  uint32_t bytes = 0;
  const esp_err_t error = adc_continuous_read(adc, dmaData, sizeof(dmaData), &bytes, 100);
  if (error != ESP_OK) {
    if (error == ESP_ERR_TIMEOUT) ++stats.readTimeouts;
    else ++stats.readErrors;
    return error;
  }

  for (unsigned offset = 0; offset < bytes; offset += sizeof(adc_digi_output_data_t)) {
    adc_digi_output_data_t result;
    memcpy(&result, dmaData + offset, sizeof(result));
    if (result.type1.channel != unsigned(adcChannel)) {
      ++stats.badChannels;
      if (recording) return ESP_ERR_INVALID_RESPONSE;
      continue;
    }
    int16_t pcm;
    if (!processRaw(result.type1.data, pcm, stats)) continue;
    if (recording) {
      recording[stats.pcmCount - 1] = pcm;
      if (stats.pcmCount == CAPTURE_SAMPLES) break;
    } else if constexpr (PLOT_WAVEFORM) {
      if (++filter.plotPhase == PLOT_STRIDE) {
        filter.plotPhase = 0;
        const PlotPoint point{result.type1.data, float(pcm)};
        // Plot points are a preview. A slow display never stalls DMA reads.
        xQueueSend(plotPoints, &point, 0);
      }
    }
  }
  return ESP_OK;
}

void signalTask(void*) {
  constexpr int64_t WINDOW_US = PLOT_LEVELS ? MIC_LEVEL_WINDOW_MS * 1000LL : 1000000;
  int64_t startUs = esp_timer_get_time();
  uint32_t previousOverruns = overrunCount();
  Samples samples;
  for (;;) {
    const esp_err_t error = readBlock(samples, nullptr);
    if (error != ESP_OK && error != ESP_ERR_TIMEOUT) vTaskDelay(1);
    const int64_t now = esp_timer_get_time();
    if (now - startUs >= WINDOW_US) {
      const uint32_t overflows = overrunCount();
      if constexpr (PLOT_LEVELS) {
        // Summarize the whole window, including peaks between serial plot updates.
        if (samples.pcmCount != 0) {
          const float rms = sqrtf(float(samples.pcmSquares) / samples.pcmCount);
          const PlotPoint point{samples.rawMax - samples.rawMin, rms / PCM_COUNTS_PER_ADC_COUNT};
          xQueueSend(plotPoints, &point, 0);
        }
      } else if constexpr (!MIC_SERIAL_PLOTTER) {
        const SignalReport report{samples, now - startUs, overflows - previousOverruns};
        xQueueOverwrite(signalReports, &report);
      }
      samples = {};
      startUs = now;
      previousOverruns = overflows;
    }
  }
}

void printSignalReport(const SignalReport& report) {
  const Samples& s = report.samples;
  const double rawMean = s.rawCount ? double(s.rawSum) / s.rawCount : 0;
  const double pcmMean = s.pcmCount ? double(s.pcmSum) / s.pcmCount : 0;
  const double rms = s.pcmCount ? sqrt(double(s.pcmSquares) / s.pcmCount) : 0;
  Serial.printf("raw_adc_min=%u raw_adc_max=%u raw_adc_mean=%.1f raw_adc_pp=%u "
                "pcm_min=%d pcm_max=%d pcm_mean=%.1f pcm_rms=%.1f pcm_clip=%u adc_rails=%u "
                "actual_pcm_hz=%.1f actual_adc_hz=%.1f dma_overruns=%u read_timeouts=%u "
                "read_errors=%u invalid_channel=%u\n",
                s.rawCount ? s.rawMin : 0, s.rawMax, rawMean, s.rawCount ? s.rawMax - s.rawMin : 0,
                s.pcmCount ? s.pcmMin : 0, s.pcmCount ? s.pcmMax : 0, pcmMean, rms, unsigned(s.pcmClips),
                unsigned(s.rawClips), s.pcmCount * 1000000.0 / report.durationUs,
                s.rawCount * 1000000.0 / report.durationUs, unsigned(report.dmaOverruns),
                unsigned(s.readTimeouts), unsigned(s.readErrors), unsigned(s.badChannels));
}

void recordAndSend() {
  filter = {};
  const uint32_t startOverruns = overrunCount();
  esp_err_t error = adc_continuous_flush_pool(adc);
  const int64_t startUs = esp_timer_get_time();
  if (error == ESP_OK) error = adc_continuous_start(adc);
  if (error != ESP_OK) {
    Serial.printf("# Capture start failed (%s)\n", esp_err_to_name(error));
    return;
  }

  Samples stats;
  while (stats.pcmCount < CAPTURE_SAMPLES && error == ESP_OK && overrunCount() == startOverruns) {
    error = readBlock(stats, captureBuffer);
  }
  const esp_err_t stopError = adc_continuous_stop(adc);
  const int64_t durationUs = esp_timer_get_time() - startUs;
  const uint32_t overruns = overrunCount() - startOverruns;
  if (error == ESP_OK) error = stopError;
  if (error == ESP_OK && overruns != 0) error = ESP_ERR_NO_MEM;
  if (error != ESP_OK || overruns != 0 || stats.pcmCount != CAPTURE_SAMPLES) {
    Serial.printf("# Capture aborted (%s) samples=%u/%u dma_overruns=%u read_timeouts=%u invalid_channel=%u\n",
                  esp_err_to_name(error), unsigned(stats.pcmCount), CAPTURE_SAMPLES, unsigned(overruns),
                  unsigned(stats.readTimeouts), unsigned(stats.badChannels));
    return;
  }

  const auto* payload = reinterpret_cast<const uint8_t*>(captureBuffer);
  const unsigned bytes = CAPTURE_SAMPLES * sizeof(int16_t);
  uint8_t header[MIC_HEADER_BYTES];
  writeLe32(header, CAPTURE_SAMPLES);
  writeLe32(header + 4, MIC_SAMPLE_RATE);
  writeLe32(header + 8, bytes);
  writeLe32(header + 12, crc32(payload, bytes));
  writeLe64(header + 16, durationUs);
  writeLe32(header + 24, stats.rawClips);
  writeLe32(header + 28, stats.pcmClips);

  Serial.printf("# Capture complete samples=%u capture_us=%" PRId64 " actual_pcm_hz=%.1f adc_rails=%u pcm_clip=%u\n",
                CAPTURE_SAMPLES, durationUs, CAPTURE_SAMPLES * 1000000.0 / durationUs,
                unsigned(stats.rawClips), unsigned(stats.pcmClips));
  Serial.flush();
  // The Arduino loop is the sole serial writer. No text between marker and payload end.
  Serial.write(MIC_MARKER, sizeof(MIC_MARKER));
  Serial.write(header, sizeof(header));
  Serial.write(payload, bytes);
  Serial.flush();
  Serial.println("# Ready for Button 1");
}
}  // namespace

bool setupMicrophone() {
  prepareFilter();
  const esp_err_t error = configureAdc();
  if (error != ESP_OK) {
    Serial.printf("# ADC initialization failed (%s)\n", esp_err_to_name(error));
    return false;
  }
  if constexpr (MODE == MIC_AUDIO_CAPTURE) {
    captureBuffer = static_cast<int16_t*>(malloc(CAPTURE_SAMPLES * sizeof(int16_t)));
    if (!captureBuffer) {
      Serial.printf("# Cannot allocate %u bytes for capture\n", unsigned(CAPTURE_SAMPLES * sizeof(int16_t)));
      return false;
    }
  } else {
    if constexpr (MIC_SERIAL_PLOTTER) plotPoints = xQueueCreate(64, sizeof(PlotPoint));
    else signalReports = xQueueCreate(1, sizeof(SignalReport));
    if (!(MIC_SERIAL_PLOTTER ? plotPoints : signalReports)) {
      Serial.println("# Signal output queue allocation failed");
      return false;
    }
    const esp_err_t startError = adc_continuous_start(adc);
    if (startError != ESP_OK) {
      Serial.printf("# ADC start failed (%s)\n", esp_err_to_name(startError));
      return false;
    }
    if (xTaskCreatePinnedToCore(signalTask, "mic_signal", 4096, nullptr, 3, nullptr, 1) != pdPASS) {
      adc_continuous_stop(adc);
      Serial.println("# Microphone task allocation failed");
      return false;
    }
  }

  if (MODE == MIC_AUDIO_CAPTURE || !MIC_SERIAL_PLOTTER) {
    Serial.printf("# adc_pin=%d adc_channel=%d adc_hz=%u pcm_hz=%u dma_chunk_ms=%u attenuation_db=%.1f "
                  "gain=%.2f conversion=%s\n", MIC_ADC_PIN, int(adcChannel), ADC_SAMPLE_RATE,
                  MIC_SAMPLE_RATE, ADC_DMA_CHUNK_MS, ADC_ATTENUATION_DB, MIC_DIGITAL_GAIN,
                  MIC_CONVERSION == MicConversion::StreamingOriginal ? "streaming_original" : "fixed_dc");
  }
  if constexpr (MODE == MIC_AUDIO_CAPTURE) {
    Serial.printf("# MIC_AUDIO_CAPTURE armed, %u seconds (%u samples). Open PC script and press Button 1.\n",
                  MIC_CAPTURE_SECONDS, CAPTURE_SAMPLES);
  }
  return true;
}

void serviceMicrophone(bool pressed) {
  if constexpr (MODE == MIC_AUDIO_CAPTURE) {
    if (pressed) recordAndSend();
  } else if constexpr (MIC_SERIAL_PLOTTER) {
    PlotPoint point;
    for (unsigned i = 0; i < 8 && xQueueReceive(plotPoints, &point, 0) == pdPASS; ++i) {
      if constexpr (PLOT_LEVELS) Serial.printf("raw_pp:%u\tpcm_rms_adc:%.1f\n", point.raw, point.pcm);
      else Serial.printf("raw_adc:%u\tpcm:%d\n", point.raw, int(point.pcm));
    }
  } else {
    SignalReport report;
    if (xQueueReceive(signalReports, &report, 0) == pdPASS) printSignalReport(report);
  }
}

