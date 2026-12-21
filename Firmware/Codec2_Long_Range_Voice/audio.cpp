#include "audio.h"

#include <cmath>
#include <cstring>
#include <driver/i2s_std.h>
#include <esp_adc/adc_continuous.h>
#include <esp_attr.h>
#include <esp_timer.h>
#include <soc/soc_caps.h>

namespace {
constexpr float PI_F = 3.14159265358979323846f;
constexpr unsigned ADC_DMA_CHUNK_SAMPLES = ADC_SAMPLE_RATE * ADC_DMA_CHUNK_MS / 1000;
constexpr unsigned ADC_CHUNK_BYTES = ADC_DMA_CHUNK_SAMPLES * SOC_ADC_DIGI_RESULT_BYTES;
static_assert(ADC_CHUNK_BYTES > 0 && ADC_CHUNK_BYTES % SOC_ADC_DIGI_DATA_BYTES_PER_CONV == 0);
static_assert(sizeof(adc_digi_output_data_t) == SOC_ADC_DIGI_RESULT_BYTES, "Use original ESP32 Type 1 ADC DMA");

// The Xtensa toolchain does not guarantee lock-free uint32_t atomics.
// Use ESP-IDF's ISR-safe spinlock around each DMA overflow counter.
struct DmaOverflowCounter {
  portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
  uint32_t count = 0;

  void IRAM_ATTR incrementFromIsr() {
    portENTER_CRITICAL_ISR(&lock);
    ++count;
    portEXIT_CRITICAL_ISR(&lock);
  }

  uint32_t read() {
    portENTER_CRITICAL(&lock);
    const uint32_t value = count;
    portEXIT_CRITICAL(&lock);
    return value;
  }
};

adc_continuous_handle_t adc;
adc_channel_t adcChannel;
DmaOverflowCounter adcOverflows;
alignas(4) uint8_t adcData[ADC_CHUNK_BYTES];
AcquisitionItem acquisition;

float lowPass[MIC_FILTER_TAPS];
float history[MIC_FILTER_TAPS];
float dcAlpha;

i2s_chan_handle_t speaker;
DmaOverflowCounter i2sOverflows;
int16_t stereoBlock[I2S_BLOCK_SAMPLES * 2];

bool IRAM_ATTR onAdcOverflow(adc_continuous_handle_t, const adc_continuous_evt_data_t*, void*) {
  adcOverflows.incrementFromIsr();
  return false;
}

bool IRAM_ATTR onI2sOverflow(i2s_chan_handle_t, i2s_event_data_t*, void*) {
  i2sOverflows.incrementFromIsr();
  return false;
}

void prepareMicrophoneFilter() {
  // A windowed sinc suppresses out-of-band energy before decimation.
  // The dot product runs only at 8 kHz. No per-sample trigonometry.
  constexpr int center = (MIC_FILTER_TAPS - 1) / 2;
  constexpr float cutoff = MIC_LOWPASS_HZ / ADC_SAMPLE_RATE;
  float sum = 0;
  for (size_t i = 0; i < MIC_FILTER_TAPS; ++i) {
    const int offset = int(i) - center;
    const float sinc = offset == 0 ? 2 * cutoff : sinf(2 * PI_F * cutoff * offset) / (PI_F * offset);
    const float window = 0.54f - 0.46f * cosf(2 * PI_F * i / (MIC_FILTER_TAPS - 1));
    lowPass[i] = sinc * window;
    sum += lowPass[i];
  }
  for (float& tap : lowPass) tap /= sum;
  dcAlpha = 1 - expf(-2 * PI_F * MIC_DC_CUTOFF_HZ / ADC_SAMPLE_RATE);
}

float filteredSample(size_t oldest) {
  float result = 0;
  size_t tap = 0;
  for (size_t i = oldest; i < MIC_FILTER_TAPS; ++i) result += lowPass[tap++] * history[i];
  for (size_t i = 0; i < oldest; ++i) result += lowPass[tap++] * history[i];
  return result;
}

int16_t toPcm(float filtered) {
  constexpr float adcToPcm = (1U << (16 - ADC_RESOLUTION)) * MIC_DIGITAL_GAIN;
  const float sample = filtered * adcToPcm;
  if (sample > INT16_MAX) {
    return INT16_MAX;
  }
  if (sample < INT16_MIN) {
    return INT16_MIN;
  }
  return int16_t(sample);
}
}  // namespace

esp_err_t initializeMicrophone() {
  adc_unit_t unit;
  esp_err_t error = adc_continuous_io_to_channel(MIC_ADC_PIN, &unit, &adcChannel);
  if (error != ESP_OK) return error;
  if (unit != ADC_UNIT_1) return ESP_ERR_INVALID_ARG;

  adc_continuous_handle_cfg_t handleConfig{};
  handleConfig.max_store_buf_size = ADC_CHUNK_BYTES * ADC_DMA_POOL_CHUNKS;
  handleConfig.conv_frame_size = ADC_CHUNK_BYTES;
  error = adc_continuous_new_handle(&handleConfig, &adc);
  if (error != ESP_OK) return error;

  adc_digi_pattern_config_t pattern{};
  pattern.atten = ADC_ATTEN_DB_12;
  pattern.channel = adcChannel;
  pattern.unit = ADC_UNIT_1;
  pattern.bit_width = ADC_RESOLUTION;
  adc_continuous_config_t config{};
  config.pattern_num = 1;
  config.adc_pattern = &pattern;
  config.sample_freq_hz = ADC_SAMPLE_RATE;
  config.conv_mode = ADC_CONV_SINGLE_UNIT_1;
  config.format = ADC_DIGI_OUTPUT_FORMAT_TYPE1;
  error = adc_continuous_config(adc, &config);
  if (error == ESP_OK) {
    adc_continuous_evt_cbs_t callbacks{};
    callbacks.on_pool_ovf = onAdcOverflow;
    error = adc_continuous_register_event_callbacks(adc, &callbacks, nullptr);
  }
  if (error != ESP_OK) {
    adc_continuous_deinit(adc);
    return error;
  }

  prepareMicrophoneFilter();
  return ESP_OK;
}

void captureMicrophone(QueueHandle_t pcmQueue, CaptureStats& stats, unsigned frameSamples) {
  stats = {};
  acquisition.last = false;
  memset(history, 0, sizeof(history));
  const uint32_t initialOverflows = adcOverflows.read();
  stats.error = adc_continuous_flush_pool(adc);
  if (stats.error != ESP_OK) return;
  stats.startUs = esp_timer_get_time();
  stats.error = adc_continuous_start(adc);
  if (stats.error != ESP_OK) {
    stats.stopUs = esp_timer_get_time();
    return;
  }

  unsigned phase = 0;
  size_t oldest = 0;
  size_t framePosition = 0;
  bool haveDc = false;
  float dc = 0;
  while (stats.pcmSamples < SESSION_PCM_SAMPLES) {
    uint32_t bytes = 0;
    stats.error = adc_continuous_read(adc, adcData, sizeof(adcData), &bytes, ADC_READ_TIMEOUT_MS);
    if (stats.error != ESP_OK || adcOverflows.read() != initialOverflows) break;
    for (uint32_t i = 0; i < bytes && stats.pcmSamples < SESSION_PCM_SAMPLES; i += SOC_ADC_DIGI_RESULT_BYTES) {
      adc_digi_output_data_t result;
      memcpy(&result, adcData + i, sizeof(result));
      if (result.type1.channel != unsigned(adcChannel)) {
        stats.error = ESP_ERR_INVALID_RESPONSE;
        break;
      }
      const unsigned raw = result.type1.data;
      if (!haveDc) {
        dc = raw;
        haveDc = true;
      }
      dc += dcAlpha * (float(raw) - dc);
      history[oldest] = float(raw) - dc;
      if (++oldest == MIC_FILTER_TAPS) oldest = 0;
      if (++phase != DECIMATION) continue;
      phase = 0;
      acquisition.pcm.samples[framePosition++] = toPcm(filteredSample(oldest));
      ++stats.pcmSamples;
      if (framePosition == frameSamples) {
        if (xQueueSend(pcmQueue, &acquisition, 0) != pdPASS) {
          stats.error = ESP_ERR_NO_MEM;
          break;
        }
        framePosition = 0;
      }
    }
    if (stats.error != ESP_OK) break;
  }

  const esp_err_t stopError = adc_continuous_stop(adc);
  stats.stopUs = esp_timer_get_time();
  const uint32_t lost = adcOverflows.read() - initialOverflows;
  stats.adcOverflows = lost;
  if (framePosition && framePosition < frameSamples && stats.error == ESP_OK && !lost) {
    memset(acquisition.pcm.samples + framePosition, 0, (frameSamples - framePosition) * sizeof(int16_t));
    xQueueSend(pcmQueue, &acquisition, portMAX_DELAY);
  }
  if (stats.error == ESP_OK && lost != 0) stats.error = ESP_ERR_NO_MEM;
  if (stats.error == ESP_OK) stats.error = stopError;
}

esp_err_t initializeSpeaker() {
  i2s_chan_config_t channel = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  channel.dma_desc_num = I2S_DMA_BUFFERS;
  channel.dma_frame_num = I2S_BLOCK_SAMPLES;
  channel.auto_clear_after_cb = true;
  esp_err_t error = i2s_new_channel(&channel, &speaker, nullptr);
  if (error != ESP_OK) return error;

  i2s_std_config_t config{};
  config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE);
  config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  config.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  config.gpio_cfg.bclk = gpio_num_t(I2S_BCLK_PIN);
  config.gpio_cfg.ws = gpio_num_t(I2S_LRC_PIN);
  config.gpio_cfg.dout = gpio_num_t(I2S_DOUT_PIN);
  config.gpio_cfg.din = I2S_GPIO_UNUSED;
  error = i2s_channel_init_std_mode(speaker, &config);
  if (error == ESP_OK) {
    i2s_event_callbacks_t callbacks{};
    callbacks.on_send_q_ovf = onI2sOverflow;
    error = i2s_channel_register_event_callback(speaker, &callbacks, nullptr);
  }
  if (error == ESP_OK) error = i2s_channel_enable(speaker);
  if (error != ESP_OK) i2s_del_channel(speaker);
  return error;
}

bool writeSpeakerBlock(const int16_t* mono) {
  if (mono) {
    for (size_t i = 0; i < I2S_BLOCK_SAMPLES; ++i) {
      const int16_t sample = int16_t(mono[i] * SPEAKER_VOLUME);
      stereoBlock[2 * i] = stereoBlock[2 * i + 1] = sample;
    }
  } else {
    memset(stereoBlock, 0, sizeof(stereoBlock));
  }
  size_t written = 0;
  return i2s_channel_write(speaker, stereoBlock, sizeof(stereoBlock), &written, I2S_WRITE_TIMEOUT_MS) == ESP_OK &&
         written == sizeof(stereoBlock);
}

uint32_t speakerDmaOverflows() {
  return i2sOverflows.read();
}
