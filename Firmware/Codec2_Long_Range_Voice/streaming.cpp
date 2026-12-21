#include "streaming.h"

#include "lora_handler.h"
#include "radio_timing.h"

#include <Arduino.h>
#include <atomic>
#include <cstring>
#include <esp_attr.h>
#include <esp_random.h>
#include <esp_timer.h>

namespace {
QueueHandle_t startupQueue;
TaskHandle_t audioTaskHandle;
TaskHandle_t codecTaskHandle;
TaskHandle_t radioTaskHandle;
CODEC2* codecState;

std::atomic<StreamState> state{DEVICE_MODE == DeviceMode::Tx ? StreamState::Idle : StreamState::Listening};
std::atomic<unsigned> activeMode{START_MODE};
std::atomic<bool> modePending{false};
std::atomic<bool> modeFailed{false};
std::atomic<bool> radioReady{false};
std::atomic<unsigned> uiPackets{0};
std::atomic<bool> transmitting{false};
std::atomic<uint32_t> lastRxMs{0}, txStartedMs{0}, uiElapsedMs{0};
std::atomic<unsigned> uiFrames{0};
std::atomic<bool> playing{false};

// RF counters are cumulative since the last preset change, including traffic
// before any valid session ID was available.
struct Counters {
  unsigned headers, done, valid, crc, noCrc, length, format, duplicates, overflow, badTest;
  int idle;
};
struct RxView {
  Counters rf;
  float rssi, snr;
  int frequency;
  unsigned missing;
};
enum class Result { Complete, Incomplete, Timeout, Error };
struct Summary {
  unsigned mode, session, packets, frames, bytes, peak, errors, adcLost;
  int64_t firstUs, elapsedUs, recordingUs, playbackUs;
  unsigned decoded;
  float rssiSum, snrSum, minSnr;
  int64_t frequencySum;
  Counters rf;
  Result result;
};
struct PacketLog {
  unsigned id, first, bytes;
  int64_t timeUs;
  float rssi, snr;
  long frequency;
};
QueueHandle_t summaries, rxView, packetLogs;
std::atomic<unsigned> logDrops{0};

void logPacket(const PacketLog& entry) {
  if (ENABLE_PACKET_LOGGING && xQueueSend(packetLogs, &entry, 0) != pdPASS) ++logDrops;
}

void reportStartup(const char* problem = nullptr, esp_err_t driverError = ESP_OK) {
  const StartupStatus result{problem, driverError};
  xQueueSend(startupQueue, &result, portMAX_DELAY);
}

StartupStatus launchTask(TaskFunction_t entry, const char* name, uint32_t stack,
                         UBaseType_t priority, BaseType_t core, TaskHandle_t& handle) {
  if (xTaskCreatePinnedToCore(entry, name, stack, nullptr, priority, &handle, core) != pdPASS) {
    return {name, ESP_ERR_NO_MEM};
  }
  StartupStatus result;
  xQueueReceive(startupQueue, &result, portMAX_DELAY);
  return result;
}

const ModeConfig& selectedMode() {
  return MODES[activeMode.load()];
}

const char* prepareCodec() {
  codecState = codec2_create(CODEC2_MODE_700C);
  if (!codecState) return "codec2_create failed";
  if (unsigned(codec2_samples_per_frame(codecState)) != MAX_PCM_FRAME_SAMPLES ||
      unsigned(codec2_bits_per_frame(codecState)) != 28 ||
      unsigned(codec2_bytes_per_frame(codecState)) != sizeof(EncodedFrame)) {
    codec2_destroy(codecState);
    codecState = nullptr;
    return "Unexpected Codec2 frame dimensions";
  }
  return nullptr;
}

void endCodecSession() {
  if (codecState) codec2_destroy(codecState);
  codecState = nullptr;
}

bool codecStartup() {
  const char* problem = prepareCodec();
  endCodecSession();
  reportStartup(problem);
  if (problem) vTaskDelete(nullptr);
  return !problem;
}

const char* configureRadio(const ModeConfig& mode) {
  if (const char* problem = initializeRadio(mode)) return problem;
  if constexpr (DEVICE_MODE == DeviceMode::Rx) return startRadioReception(mode);
  return nullptr;
}

void applyRequestedMode() {
  const unsigned next = (activeMode.load() + 1) % MODE_COUNT;
  const ModeConfig& target = MODES[next];
  if (const char* problem = configureRadio(target)) {
    Serial.printf("# ERROR preset %u: %s\n", next+1, problem);
    modeFailed.store(true);
    const char* restoreProblem = configureRadio(selectedMode());
    radioReady.store(!restoreProblem);
    if (restoreProblem) Serial.printf("# ERROR restore previous preset: %s\n", restoreProblem);
  } else {
    uiPackets.store(0);
    lastRxMs.store(0);
    uiFrames.store(0);
    uiElapsedMs.store(0);
    state.store(DEVICE_MODE == DeviceMode::Tx ? StreamState::Idle : StreamState::Listening);
    activeMode.store(next);
    radioReady.store(true);
    modeFailed.store(false);
  }
  modePending.store(false);
}

QueueHandle_t acquiredPcm;
QueueHandle_t encodedFrames;
std::atomic<bool> txBusy{false};
std::atomic<bool> txEncodingDone{false};
std::atomic<uint32_t> txCompleteMs{0};
CaptureStats txCapture;
unsigned txEncoded;
unsigned txQueuePeak;
bool txCodecError;

void acquisitionTask(void*) {
  const esp_err_t error = initializeMicrophone();
  reportStartup(error == ESP_OK ? nullptr : "ADC continuous initialization failed", error);
  if (error != ESP_OK) {
    vTaskDelete(nullptr);
    return;
  }
  static const AcquisitionItem end{{}, true};
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    state.store(StreamState::Recording);
    captureMicrophone(acquiredPcm, txCapture, MAX_PCM_FRAME_SAMPLES);
    state.store(StreamState::Draining);
    // Capture has stopped, so the terminal message can wait for queue space.
    xQueueSend(acquiredPcm, &end, portMAX_DELAY);
  }
}

void encodingTask(void*) {
  if (!codecStartup()) return;
  static AcquisitionItem input;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    txCapture = {};
    txEncoded = txQueuePeak = 0;
    const char* problem = prepareCodec();
    txCodecError = problem != nullptr;
    if (problem) Serial.printf("# ERROR Codec2: %s\n", problem);
    if (!txCodecError) {
      xTaskNotifyGive(audioTaskHandle);
      while (xQueueReceive(acquiredPcm, &input, portMAX_DELAY) == pdPASS && !input.last) {
        EncodedFrame frame{};
        codec2_encode(codecState, frame.bytes, input.pcm.samples);
        uiFrames.store(++txEncoded);
        xQueueSend(encodedFrames, &frame, portMAX_DELAY);
        const unsigned depth = uxQueueMessagesWaiting(encodedFrames);
        if (depth > txQueuePeak) txQueuePeak = depth;
        if (txQueuePeak == 0) txQueuePeak = 1;
        xTaskNotifyGive(radioTaskHandle);
      }
    }
    endCodecSession();
    txEncodingDone.store(true);
    xTaskNotifyGive(radioTaskHandle);
  }
}

// Leave frames in the FIFO until a batch is ready, including a short tail.
unsigned waitForBatch(unsigned wanted) {
  while (uxQueueMessagesWaiting(encodedFrames) < wanted) {
    if (txEncodingDone.load()) {
      const unsigned available = uxQueueMessagesWaiting(encodedFrames);
      return available < wanted ? available : wanted;
    }
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }
  return wanted;
}

void transmitBatch(const ModeConfig& mode, uint8_t* payload, unsigned first, unsigned count, Summary& summary) {
  writePacketHeader(payload, {uint16_t(summary.session), uint16_t(first), uint8_t(count), packetFlags(first, count)});
  const unsigned length = wireBytes(count);
  int64_t start, finish;
  transmitting.store(true);
  const bool sent = sendRadioPacket(mode, payload, length, start, finish);
  transmitting.store(false);
  if (sent) {
    if (!summary.packets) summary.firstUs = start;
    uiPackets.store(++summary.packets);
    summary.bytes += packedBytes(count);
    logPacket({summary.session, first, length, finish - start, 0, 0, 0});
  } else {
    ++summary.errors;
  }
  summary.elapsedUs = finish;
}

void transmissionTask(void*) {
  const char* problem = configureRadio(selectedMode());
  radioReady.store(!problem);
  reportStartup(problem);
  if (problem) {
    vTaskDelete(nullptr);
    return;
  }
  uint16_t session = uint16_t(esp_random());
  uint8_t payload[MAX_PACKET_BYTES];
  for (;;) {
    // A preset is stable from button press until the last packet is sent.
    while (!txBusy.load()) {
      if (modePending.load()) {
        if (!txBusy.load()) applyRequestedMode();
      } else {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      }
    }
    Summary summary{};
    summary.session = ++session;
    summary.mode = activeMode.load();
    const ModeConfig& mode = selectedMode();
    const int64_t started = esp_timer_get_time();
    for (unsigned first = 0; first < SESSION_FRAMES; first += FRAMES_PER_PACKET) {
      const unsigned count = packetFrameCount(first);
      memset(payload, 0, sizeof(payload));
      uint8_t* data = payload + PACKET_HEADER_BYTES;
      if constexpr (RADIO_DIAGNOSTIC_MODE) {
        for (unsigned i = 0; i < packedBytes(count); ++i) data[i] = testByte(session, first, i);
        if (count & 1) data[packedBytes(count)-1] &= 0xf0;
        uiFrames.store(first + count);
      } else {
        if (waitForBatch(count) != count) break;  // Aborted ADC capture, no malformed short packet.
        for (unsigned i = 0; i < count; ++i) {
          EncodedFrame frame;
          xQueueReceive(encodedFrames, &frame, portMAX_DELAY);
          packFrame(data, i, frame);
        }
      }
      transmitBatch(mode, payload, first, count, summary);
    }
    int64_t origin = started;
    if constexpr (!RADIO_DIAGNOSTIC_MODE) {
      while (!txEncodingDone.load()) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      txEncodingDone.store(false);
      xQueueReset(encodedFrames);  // Only an incomplete ADC batch can remain.
      summary.recordingUs = txCapture.stopUs - txCapture.startUs;
      origin = txCapture.startUs;
      summary.frames = txEncoded;
      summary.peak = txQueuePeak;
      summary.adcLost = txCapture.adcOverflows;
      summary.errors += txCodecError || txCapture.error != ESP_OK;
    } else {
      summary.frames = SESSION_FRAMES;
    }
    if (summary.firstUs) summary.firstUs -= origin;
    if (summary.elapsedUs) summary.elapsedUs -= origin;
    if (summary.errors || summary.packets != PACKET_COUNT) summary.result = Result::Error;
    uiElapsedMs.store(summary.elapsedUs / 1000);
    txCompleteMs.store(millis());
    state.store(summary.result == Result::Complete ? StreamState::Complete : StreamState::Incomplete);
    // Only the completed session can wait for the Arduino loop to print.
    xQueueSend(summaries, &summary, portMAX_DELAY);
    txBusy.store(false);
  }
}

// A message holds a queue of packed packets indexed by sequence number.
// The radio owns a slot until it hands it off. Only the player returns it.
struct Message {
  Summary stats;
  uint8_t received[(PACKET_COUNT + 7) / 8];
  uint8_t data[RADIO_DIAGNOSTIC_MODE ? 1 : PACKET_COUNT * packedBytes(FRAMES_PER_PACKET)];

  bool has(unsigned index) const {
    return received[index / 8] & (1u << (index % 8));
  }
};
QueueHandle_t freeMessages, readyMessages;
Message* current;
RxView view;
int64_t deadlineUs;
unsigned highFrame;
uint16_t recentSessions[RX_RECENT_SESSIONS];
size_t recentCount, recentCursor;
uint16_t previousHeaders;

void updateHeaders() {
  const uint16_t now = radioHeaderCount();
  view.rf.headers += uint16_t(now - previousHeaders);
  previousHeaders = now;
}

void closeMessage(Result reason) {
  Summary& s = current->stats;
  s.elapsedUs = esp_timer_get_time() - s.firstUs;
  s.result = reason;
  s.rf = view.rf;
  view.missing = SESSION_FRAMES - s.frames;
  uiElapsedMs.store(s.elapsedUs / 1000);
  state.store(reason == Result::Timeout ? StreamState::Timeout :
              reason == Result::Complete ? StreamState::Complete : StreamState::Incomplete);
  recentSessions[recentCursor] = s.session;
  recentCursor = (recentCursor + 1) % RX_RECENT_SESSIONS;
  if (recentCount < RX_RECENT_SESSIONS) ++recentCount;
  // Each queue has capacity for both slots, so the radio never waits on audio.
  const BaseType_t posted = xQueueSend(readyMessages, &current, 0);
  configASSERT(posted == pdPASS);
  (void)posted;
  current = nullptr;
}

bool testPayloadOK(const uint8_t* data, const PacketHeader& h) {
  const unsigned size = packedBytes(h.count);
  for (unsigned i = 0; i < size; ++i) {
    uint8_t expected = testByte(h.session, h.firstFrame, i);
    if (i + 1 == size && (h.count & 1)) expected &= 0xf0;
    if (data[i] != expected) return false;
  }
  return true;
}

void acceptPacket(const PacketHeader& h, const uint8_t* data, const RadioReception& r) {
  if (RADIO_DIAGNOSTIC_MODE && !testPayloadOK(data, h)) {
    ++view.rf.badTest;
    return;
  }
  for (size_t i = 0; i < recentCount; ++i) {
    if (recentSessions[i] == h.session) {
      ++view.rf.duplicates;
      return;
    }
  }
  if (current && current->stats.session != h.session) closeMessage(Result::Incomplete);
  if (!current) {
    if (modePending.load()) return;
    if (xQueueReceive(freeMessages, &current, 0) != pdPASS) {
      ++view.rf.overflow;
      return;
    }
    current->stats = {};
    memset(current->received, 0, sizeof(current->received));
    current->stats.session = h.session;
    current->stats.mode = activeMode.load();
    current->stats.firstUs = r.receivedUs;
    current->stats.minSnr = r.snr;
    highFrame = view.missing = 0;
    uiElapsedMs.store(0);
    state.store(StreamState::Receiving);
  }
  const unsigned index = h.firstFrame / FRAMES_PER_PACKET;
  if (current->has(index)) {
    ++view.rf.duplicates;
    return;
  }
  current->received[index / 8] |= 1u << (index % 8);
  if constexpr (!RADIO_DIAGNOSTIC_MODE) {
    memcpy(current->data + index * packedBytes(FRAMES_PER_PACKET), data, packedBytes(h.count));
  }
  Summary& s = current->stats;
  s.frames += h.count;
  s.bytes += packedBytes(h.count);
  s.rssiSum += r.rssi;
  s.snrSum += r.snr;
  s.frequencySum += r.frequencyError;
  if (r.snr < s.minSnr) s.minSnr = r.snr;
  view.rssi = r.rssi;
  view.snr = r.snr;
  view.frequency = r.frequencyError;
  uiPackets.store(++s.packets);
  uiFrames.store(s.frames);
  lastRxMs.store(uint32_t(r.receivedUs / 1000));
  logPacket({s.session, h.firstFrame, r.length, r.receivedUs - s.firstUs, r.rssi, r.snr, r.frequencyError});
  const unsigned next = unsigned(h.firstFrame) + h.count;
  if (next > highFrame) {
    highFrame = next;
    deadlineUs = r.receivedUs + receptionTimeoutUs(selectedMode(), next);
  }
  view.missing = highFrame - s.frames;
  if (s.packets == PACKET_COUNT) closeMessage(Result::Complete);
  else if (h.flags & PACKET_END) closeMessage(Result::Incomplete);
}

void IRAM_ATTR wakeOnRadioPacket(void* task) {
  BaseType_t taskAwoken = pdFALSE;
  vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(task), &taskAwoken);
  if (taskAwoken) portYIELD_FROM_ISR();
}

void receptionTask(void*) {
  const char* problem = configureRadio(selectedMode());
  radioReady.store(!problem);
  if (problem) {
    reportStartup(problem);
    vTaskDelete(nullptr);
    return;
  }
  attachInterruptArg(digitalPinToInterrupt(LORA_DIO0), wakeOnRadioPacket,
                     xTaskGetCurrentTaskHandle(), RISING);
  reportStartup();

  previousHeaders = radioHeaderCount();
  uint8_t payload[MAX_PACKET_BYTES];
  uint32_t sampledMs = 0;
  for (;;) {
    if (modePending.load() && uxQueueMessagesWaiting(freeMessages) == 2) {
      applyRequestedMode();
      recentCount = recentCursor = 0;
      view = {};
      if (radioReady.load()) previousHeaders = radioHeaderCount();
      xQueueOverwrite(rxView, &view);
    }
    if (!radioReady.load()) {
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      continue;
    }
    RadioReception r{};
    PacketHeader header{};
    const auto result = readRadioPacket(payload, r);
    if (result != ReceiveResult::None) {
      updateHeaders();
      ++view.rf.done;
      if (result == ReceiveResult::PayloadCrc) ++view.rf.crc;
      else if (result == ReceiveResult::MissingCrc) ++view.rf.noCrc;
      else if (result == ReceiveResult::BadLength) ++view.rf.length;
      else {
        ++view.rf.valid;
        if (!parsePacketHeader(payload, r.length, header)) ++view.rf.format;
        else acceptPacket(header, payload + PACKET_HEADER_BYTES, r);
      }
    }
    const bool timeout = current && esp_timer_get_time() >= deadlineUs;
    if (timeout) closeMessage(Result::Timeout);
    const bool sample = millis() - sampledMs >= 250;
    if (sample) {
      sampledMs = millis();
      updateHeaders();
      if (current) uiElapsedMs.store((esp_timer_get_time() - current->stats.firstUs) / 1000);
      else if (int level = idleRssi()) view.rf.idle = level;
    }
    if (sample || timeout || result != ReceiveResult::None) xQueueOverwrite(rxView, &view);
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
  }
}

// The 40 KiB codec task owns I2S. No message-length PCM queue or mid-clip waits.
void playMessage(Message& m) {
  Summary& s = m.stats;
  const int64_t received = s.firstUs;
  s.firstUs = 0;
  if (prepareCodec()) {
    ++s.errors;
    return;
  }
  playing.store(true);
  const uint32_t before = speakerDmaOverflows();
  static PcmFrame pcm;
  for (unsigned i = 0; i < PACKET_COUNT; ++i) {
    const bool present = m.has(i);
    if (!present && !INSERT_SILENCE_FOR_LOST_FRAMES) continue;
    const unsigned count = packetFrameCount(i * FRAMES_PER_PACKET);
    for (unsigned j = 0; j < count; ++j) {
      if (present) {
        auto frame = unpackFrame(m.data + i * packedBytes(FRAMES_PER_PACKET), j);
        codec2_decode(codecState, pcm.samples, frame.bytes);
        ++s.decoded;
      }
      for (unsigned offset = 0; offset < MAX_PCM_FRAME_SAMPLES; offset += I2S_BLOCK_SAMPLES) {
        if (!writeSpeakerBlock(present ? pcm.samples + offset : nullptr)) {
          ++s.errors;
          vTaskDelay(1);
        } else if (!s.firstUs) {
          s.firstUs = esp_timer_get_time() + int64_t(I2S_DMA_BUFFERS - 1) * I2S_BLOCK_MS * 1000;
        }
      }
    }
  }
  for (unsigned i = 0; i < I2S_DMA_BUFFERS; ++i) {
    if (!writeSpeakerBlock(nullptr)) ++s.errors;
  }
  if (s.firstUs) {
    s.playbackUs = esp_timer_get_time() - s.firstUs;
    s.firstUs -= received;
  }
  s.errors += speakerDmaOverflows() - before;
  playing.store(false);
  endCodecSession();
}

void playbackTask(void*) {
  if constexpr (!RADIO_DIAGNOSTIC_MODE) {
    const esp_err_t error = initializeSpeaker();
    if (error != ESP_OK) {
      reportStartup("I2S1 initialization failed", error);
      vTaskDelete(nullptr);
      return;
    }
    if (!codecStartup()) return;
  } else reportStartup();
  for (;;) {
    Message* m;
    if constexpr (RADIO_DIAGNOSTIC_MODE) {
      xQueueReceive(readyMessages, &m, portMAX_DELAY);
    } else {
      // Keep I2S DMA supplied while idle. Otherwise the driver's completion
      // queue overflows continuously between messages and distorts diagnostics.
      while (xQueueReceive(readyMessages, &m, 0) != pdPASS) {
        if (!writeSpeakerBlock(nullptr)) vTaskDelay(1);
      }
    }
    if constexpr (!RADIO_DIAGNOSTIC_MODE) playMessage(*m);
    else m->stats.firstUs = 0;
    xQueueSend(summaries, &m->stats, portMAX_DELAY);
    xQueueSend(freeMessages, &m, portMAX_DELAY);
  }
}
}  // namespace

StartupStatus initializeStreaming() {
  startupQueue = xQueueCreate(1, sizeof(StartupStatus));
  summaries = xQueueCreate(4, sizeof(Summary));
  if (ENABLE_PACKET_LOGGING) packetLogs = xQueueCreate(8, sizeof(PacketLog));
  if (!startupQueue || !summaries || (ENABLE_PACKET_LOGGING && !packetLogs))
    return {"Startup or log queue allocation failed", ESP_ERR_NO_MEM};

  StartupStatus result;
  if constexpr (DEVICE_MODE == DeviceMode::Tx) {
    if constexpr (!RADIO_DIAGNOSTIC_MODE) {
      acquiredPcm = xQueueCreate(TX_PCM_QUEUE_FRAMES, sizeof(AcquisitionItem));
      encodedFrames = xQueueCreate(VOICE_FRAMES, sizeof(EncodedFrame));
      if (!acquiredPcm || !encodedFrames) return {"TX queue allocation failed", ESP_ERR_NO_MEM};
    }
    result = launchTask(transmissionTask, "lora_tx", RADIO_TASK_STACK_BYTES, 4, 0, radioTaskHandle);
    if constexpr (!RADIO_DIAGNOSTIC_MODE) {
      if (!result.problem) result = launchTask(acquisitionTask, "adc_dma", AUDIO_TASK_STACK_BYTES, 5, 0, audioTaskHandle);
      if (!result.problem) result = launchTask(encodingTask, "codec_enc", CODEC_TASK_STACK_BYTES, 3, 1, codecTaskHandle);
    }
  } else {
    static Message slots[2];
    freeMessages = xQueueCreate(2, sizeof(Message*));
    readyMessages = xQueueCreate(2, sizeof(Message*));
    rxView = xQueueCreate(1, sizeof(RxView));
    if (!freeMessages || !readyMessages || !rxView) return {"RX queue allocation failed", ESP_ERR_NO_MEM};
    for (auto& slot : slots) {
      Message* p = &slot;
      xQueueSend(freeMessages, &p, 0);
    }
    result = launchTask(playbackTask, "codec_play", RADIO_DIAGNOSTIC_MODE ? AUDIO_TASK_STACK_BYTES :
                        CODEC_TASK_STACK_BYTES, 3, 1, codecTaskHandle);
    if (!result.problem) result = launchTask(receptionTask, "lora_rx", RADIO_TASK_STACK_BYTES, 4, 0, radioTaskHandle);
  }
  return result;
}

void printLogHeader() {
  if (!ENABLE_CSV_LOGGING) return;
  Serial.println("role,kind,id,preset,sf,bw_hz,cr,pre,power_dbm,fpp,expected,packets,frames,packed_bytes,"
                 "status,errors,heap_min,elapsed_ms,first_ms,record_ms,tx_peak,adc_ovf,missing_packets,"
                 "missing_frames,missing_ms,decoded,play_ms,pdr_pct,rssi_dbm,snr_db,min_snr_db,fei_hz,"
                 "idle_dbm,headers,rx_done,phy_ok,crc_err,no_crc,len_err,format_err,duplicates,overflow,test_err,log_drops");
}

void serviceStatistics() {
  // Serial and OLED run on the Arduino loop, never inside an interrupt.
  static uint32_t lastReport;
  if constexpr (DEVICE_MODE == DeviceMode::Rx) {
    if (RADIO_REPORT_MS && millis() - lastReport >= RADIO_REPORT_MS) {
      lastReport = millis();
      RxView v{};
      xQueuePeek(rxView, &v, 0);
      const auto& c = v.rf;
      Serial.printf("# RF preset=%u idle=%d hdr=%u done=%u phy_ok=%u crc=%u no_crc=%u len=%u fmt=%u dup=%u overflow=%u test_err=%u\n",
                    activeMode.load()+1, c.idle, c.headers, c.done, c.valid, c.crc, c.noCrc, c.length,
                    c.format, c.duplicates, c.overflow, c.badTest);
    }
  }
  PacketLog p;
  while (ENABLE_PACKET_LOGGING && xQueueReceive(packetLogs, &p, 0) == pdPASS) {
    Serial.printf("# PKT id=%u first=%u bytes=%u ms=%.2f rssi=%.2f snr=%.2f fei=%ld\n",
                  p.id, p.first, p.bytes, p.timeUs/1e3, p.rssi, p.snr, p.frequency);
  }
  Summary s;
  while (xQueueReceive(summaries, &s, 0) == pdPASS) {
    const bool rx = DEVICE_MODE == DeviceMode::Rx;
    const char* role = rx ? "RX" : "TX";
    const char* status = s.result == Result::Complete ? "COMPLETE" : s.result == Result::Timeout ? "TIMEOUT" :
                         s.result == Result::Incomplete ? "INCOMPLETE" : "ERROR";
    const auto& m = MODES[s.mode];
    const auto& c = s.rf;
    const unsigned lost = rx ? SESSION_FRAMES - s.frames : 0;
    const unsigned missingMs = RADIO_DIAGNOSTIC_MODE ? 0 : lost * FRAME_MS;
    const double n = s.packets ? s.packets : 1;
    if (!ENABLE_CSV_LOGGING) {
      Serial.printf("%s id=%u %s packets=%u/%u frames=%u lost_ms=%u elapsed_ms=%.1f first_ms=%.1f play_ms=%.1f "
                    "rssi=%.1f snr=%.1f fei=%.0f errors=%u\n", role, s.session, status, s.packets, PACKET_COUNT,
                    s.frames, missingMs, s.elapsedUs/1e3, s.firstUs/1e3, s.playbackUs/1e3, s.rssiSum/n,
                    s.snrSum/n, s.frequencySum/n, s.errors);
      continue;
    }
    Serial.printf("%s,%s,%u,%u,%u,%u,%u,%ld,%d,%u,%u,%u,%u,%u,%s,%u,%u,%.2f,%.2f,%.2f,%u,%u,",
                  role, RADIO_DIAGNOSTIC_MODE ? "TEST" : "700C", s.session, s.mode+1, m.spreadingFactor,
                  unsigned(m.bandwidthHz), m.codingRate, m.preambleLength, LORA_TX_POWER, FRAMES_PER_PACKET,
                  PACKET_COUNT, s.packets, s.frames, s.bytes, status, s.errors, unsigned(ESP.getMinFreeHeap()),
                  s.elapsedUs/1e3, s.firstUs/1e3, s.recordingUs/1e3, s.peak, s.adcLost);
    Serial.printf("%u,%u,%u,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.0f,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                  PACKET_COUNT-s.packets, lost, missingMs, s.decoded, s.playbackUs/1e3, 100.0*s.packets/PACKET_COUNT,
                  s.rssiSum/n, s.snrSum/n, s.minSnr, s.frequencySum/n, c.idle, c.headers, c.done, c.valid,
                  c.crc, c.noCrc, c.length, c.format, c.duplicates, c.overflow, c.badTest, logDrops.load());
  }
}

void requestRecording() {
  if constexpr (DEVICE_MODE == DeviceMode::Tx) {
    if (modePending.load() || !radioReady.load()) return;
    if (txBusy.exchange(true)) return;
    txStartedMs.store(millis());
    uiPackets.store(0);
    uiFrames.store(0);
    state.store(RADIO_DIAGNOSTIC_MODE ? StreamState::Draining : StreamState::Recording);
    if constexpr (!RADIO_DIAGNOSTIC_MODE) xTaskNotifyGive(codecTaskHandle);
    xTaskNotifyGive(radioTaskHandle);
  }
}

void requestNextMode() {
  if (!modePending.exchange(true)) xTaskNotifyGive(radioTaskHandle);
}

StreamStatus streamingStatus() {
  StreamStatus view{};
  view.state = state.load();
  view.frames = uiFrames.load();
  view.elapsedMs = uiElapsedMs.load();
  view.modeIndex = activeMode.load();
  view.modePending = modePending.load();
  view.modeFailed = modeFailed.load();
  view.radioReady = radioReady.load();
  view.packets = uiPackets.load();
  if constexpr (DEVICE_MODE == DeviceMode::Tx) {
    view.busy = txBusy.load();
    if (view.state == StreamState::Complete && millis() - txCompleteMs.load() >= TX_COMPLETE_DISPLAY_MS) {
      view.state = StreamState::Idle;
    }
    if (view.busy) view.elapsedMs = millis() - txStartedMs.load();
    if (encodedFrames) view.encodedQueued = uxQueueMessagesWaiting(encodedFrames);
    view.recordLed = view.state == StreamState::Recording;
    view.radioLed = transmitting.load();
  } else {
    RxView snapshot{};
    xQueuePeek(rxView, &snapshot, 0);
    view.rssi = snapshot.rssi;
    view.snr = snapshot.snr;
    view.frequencyError = snapshot.frequency;
    view.channelRssi = snapshot.rf.idle;
    view.crcErrors = snapshot.rf.crc;
    view.headers = snapshot.rf.headers;
    view.rxDone = snapshot.rf.done;
    view.missingFrames = snapshot.missing;
    if (playing.load()) view.state = StreamState::Playing;
    view.recordLed = view.state == StreamState::Playing;
    view.radioLed = view.packets > 0 && millis() - lastRxMs.load() < RX_LED_FLASH_MS;
  }
  return view;
}
