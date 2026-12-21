#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <codec2.h>
#include <driver/uart.h>
#include <esp_system.h>
#include <inttypes.h>
#include <new>

#include "audio.h"
#include "config.h"

// Codec2 uses more stack than the default Arduino loop on this ESP32.
SET_LOOP_TASK_STACK_SIZE(40 * 1024)

namespace {
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
bool oledReady;
bool audioReady;
bool serialReady = true;
TestMode mode = DEFAULT_MODE;

int16_t* recording;
uint8_t encoded[SESSION_FRAMES][CODEC_FRAME_BYTES];

struct Button {
  int pin;
  bool rawPressed;
  bool stablePressed;
  uint32_t changedMs;

  void reset() {
    rawPressed = stablePressed = digitalRead(pin) == LOW;
    changedMs = millis();
  }

  bool pressed(uint32_t now) {
    const bool down = digitalRead(pin) == LOW;
    if (down != rawPressed) {
      rawPressed = down;
      changedMs = now;
    }
    if (rawPressed == stablePressed || now - changedMs < BUTTON_DEBOUNCE_MS) return false;
    stablePressed = rawPressed;
    return stablePressed;
  }
};

Button recordButton{BUTTON1, false, false, 0};
Button modeButton{BUTTON2, false, false, 0};

bool initializeOled() {
  if (!Wire.begin(OLED_SDA, OLED_SCL)) return false;
  Wire.beginTransmission(OLED_ADDRESS);
  if (Wire.endTransmission() != 0 ||
      !display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, false, false)) return false;
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextWrap(false);
  return true;
}

void showStatus(const char* stage, bool idle = false) {
  const char* label = mode == TestMode::Direct ? "Direct PCM" : "Codec2 700C";
  if (oledReady) {
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(label);
    display.setCursor(0, 18);
    display.println(stage);
    if (idle) {
      display.setCursor(0, 36);
      display.println("B1: Record");
      display.println("B2: Switch mode");
    }
    display.display();
  }
  if (serialReady) Serial.printf("# %s | %s\n", label, stage);
}

void showError(const char* stage, esp_err_t error) {
  showStatus(stage);
  if (serialReady) Serial.printf("# %s: %s\n", stage, esp_err_to_name(error));
}

CODEC2* makeCodec() {
  CODEC2* codec = codec2_create(CODEC2_MODE_700C);
  if (codec && (codec2_samples_per_frame(codec) != PCM_FRAME_SAMPLES ||
                codec2_bits_per_frame(codec) != CODEC_FRAME_BITS ||
                codec2_bytes_per_frame(codec) != CODEC_FRAME_BYTES)) {
    codec2_destroy(codec);
    return nullptr;
  }
  return codec;
}

bool codecRoundTrip() {
  showStatus("Compressing");
  CODEC2* encoder = makeCodec();
  if (!encoder) {
    showStatus("Encoder setup failed");
    return false;
  }
  for (size_t i = 0; i < SESSION_FRAMES; ++i) {
    codec2_encode(encoder, encoded[i], recording + i * PCM_FRAME_SAMPLES);
    delay(1);
  }
  codec2_destroy(encoder);

  showStatus("Decompressing");
  CODEC2* decoder = makeCodec();
  if (!decoder) {
    showStatus("Decoder setup failed");
    return false;
  }
  for (size_t i = 0; i < SESSION_FRAMES; ++i) {
    // All encoded frames are available, so the decoded clip can reuse the PCM buffer.
    codec2_decode(decoder, recording + i * PCM_FRAME_SAMPLES, encoded[i]);
    delay(1);
  }
  codec2_destroy(decoder);
  return true;
}

uint32_t pcmCrc32(const uint8_t* bytes, size_t count) {
  uint32_t crc = UINT32_MAX;
  for (size_t i = 0; i < count; ++i) {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320U : 0U);
    }
  }
  return crc ^ UINT32_MAX;
}

void writeLe32(uint8_t* bytes, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) bytes[i] = uint8_t(value >> (8 * i));
}

bool writeExport(const uint8_t* bytes, size_t size, uint32_t started, uint32_t budgetMs) {
  // On this ESP32, USB serial is bridged to UART0. With its driver TX buffer
  // disabled, uart_tx_chars writes only to available FIFO space and returns.
  while (size != 0 && millis() - started < budgetMs) {
    const int written = uart_tx_chars(UART_NUM_0, reinterpret_cast<const char*>(bytes), size);
    if (written < 0) return false;
    bytes += written;
    size -= written;
    if (size != 0) delay(1);
  }
  return size == 0;
}

bool exportDirectPcm(const CaptureStats& capture, uint32_t beforePlayback) {
  const auto* payload = reinterpret_cast<const uint8_t*>(recording);
  const size_t bytes = capture.pcmSamples * sizeof(recording[0]);
  const uint32_t afterPlayback = pcmCrc32(payload, bytes);
  if (serialReady) {
    Serial.printf("# PCM CRC before=%08" PRIX32 " after=%08" PRIX32 "\n", beforePlayback, afterPlayback);
  }
  if (beforePlayback != afterPlayback) {
    if (serialReady) Serial.println("# Capture aborted: PCM buffer changed during playback");
    showStatus("PCM buffer changed", true);
    return false;
  }

  // MICPCM1 is the format used by the existing capture_mic_audio.py.
  const uint64_t duration = capture.elapsedUs;
  uint8_t header[32];
  writeLe32(header, capture.pcmSamples);
  writeLe32(header + 4, AUDIO_SAMPLE_RATE);
  writeLe32(header + 8, bytes);
  writeLe32(header + 12, afterPlayback);
  writeLe32(header + 16, uint32_t(duration));
  writeLe32(header + 20, uint32_t(duration >> 32));
  writeLe32(header + 24, capture.adcClips);
  writeLe32(header + 28, capture.pcmClips);
  constexpr uint8_t marker[] = {'M', 'I', 'C', 'P', 'C', 'M', '1', '\n'};
  const uint32_t budgetMs = (uint64_t(bytes + sizeof(header) + sizeof(marker)) * 10000 / SERIAL_BAUD_RATE) + 2000;
  const uint32_t started = millis();
  serialReady = writeExport(marker, sizeof(marker), started, budgetMs) &&
                writeExport(header, sizeof(header), started, budgetMs) &&
                writeExport(payload, bytes, started, budgetMs) &&
                uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(200)) == ESP_OK;
  if (!serialReady) showStatus("USB export timeout", true);
  return serialReady;
}

void recordAndPlay() {
  showStatus("Recording");
  const CaptureStats capture = captureMicrophone(recording);
  const double captureSeconds = capture.elapsedUs / 1000000.0;
  const double sampleRate = captureSeconds > 0 ? capture.pcmSamples / captureSeconds : 0;
  if (serialReady) {
    Serial.printf("# capture samples=%u duration_s=%.3f sample_hz=%.1f adc_clips=%u pcm_clips=%u adc_overruns=%u\n",
                  capture.pcmSamples, captureSeconds, sampleRate, capture.adcClips, capture.pcmClips, capture.adcOverflows);
  }
  if (capture.error != ESP_OK || capture.pcmSamples != SESSION_PCM_SAMPLES) {
    if (serialReady && EXPORT_DIRECT_PCM && mode == TestMode::Direct) Serial.println("# Capture aborted");
    showError("Capture failed", capture.error != ESP_OK ? capture.error : ESP_ERR_INVALID_SIZE);
    return;
  }

  if (mode == TestMode::Codec2 && !codecRoundTrip()) return;

  const bool exportPcm = EXPORT_DIRECT_PCM && mode == TestMode::Direct;
  uint32_t crcBefore = 0;
  if (exportPcm) {
    crcBefore = pcmCrc32(reinterpret_cast<const uint8_t*>(recording),
                         capture.pcmSamples * sizeof(recording[0]));
  }
  showStatus("Playing audio");
  const esp_err_t error = playSpeaker(recording);
  if (exportPcm) {
    if (serialReady && error != ESP_OK) Serial.printf("# I2S playback failed: %s\n", esp_err_to_name(error));
    showStatus("Sending PCM over USB");
    if (!exportDirectPcm(capture, crcBefore)) return;
  }
  if (error == ESP_OK) showStatus("Ready", true);
  else showError("Playback failed", error);
}
}  // namespace

void setup() {
  Serial.setTxBufferSize(0);  // writeExport uses the UART0 TX FIFO directly.
  Serial.begin(SERIAL_BAUD_RATE);
  const esp_reset_reason_t reason = esp_reset_reason();
  Serial.printf("# Boot reset_reason=%d%s\n", int(reason), reason == ESP_RST_BROWNOUT ? " (brownout)" : "");
  pinMode(BUTTON1, INPUT_PULLUP);
  pinMode(BUTTON2, INPUT_PULLUP);
  recordButton.reset();
  modeButton.reset();

  oledReady = initializeOled();
  if (!oledReady) Serial.println("# OLED unavailable. Status uses USB serial.");

  recording = new (std::nothrow) int16_t[SESSION_PCM_SAMPLES];
  if (!recording) {
    showError("PCM allocation error", ESP_ERR_NO_MEM);
    return;
  }

  const esp_err_t microphoneError = initializeMicrophone();
  if (microphoneError != ESP_OK) {
    showError("Mic setup failed", microphoneError);
    return;
  }
  const esp_err_t speakerError = initializeSpeaker();
  if (speakerError != ESP_OK) {
    showError("Speaker setup failed", speakerError);
    return;
  }

  audioReady = true;
  showStatus("Ready", true);
}

void loop() {
  if (audioReady) {
    const uint32_t now = millis();
    if (modeButton.pressed(now)) {
      mode = mode == TestMode::Direct ? TestMode::Codec2 : TestMode::Direct;
      showStatus("Ready", true);
    }
    if (recordButton.pressed(now)) {
      recordAndPlay();
      recordButton.reset();
      modeButton.reset();
    }
  }
  delay(1);
}

