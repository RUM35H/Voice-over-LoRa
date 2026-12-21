#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>

#include "config.h"
#include "lora_handler.h"
#include "radio_timing.h"
#include "streaming.h"

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
bool oledReady;
bool streamingReady;
uint32_t lastDisplayMs;
unsigned displayedMode = START_MODE;
bool displayedModePending;
bool displayedModeFailed;
struct Button {
  bool rawPressed;
  bool stablePressed;
  bool eligible;
  uint32_t changedMs;
};

Button recordButton;
Button modeButton;

bool initializeOled() {
  if (!Wire.begin(OLED_SDA, OLED_SCL)) return false;
  // SSD1306 begin can succeed even with no device connected.
  Wire.beginTransmission(OLED_ADDRESS);
  if (Wire.endTransmission() != 0 ||
      !display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, false, false)) return false;
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextWrap(false);
  return true;
}

bool buttonPressed(Button& button, int pin, uint32_t now, bool eligible) {
  const bool pressed = digitalRead(pin) == LOW;
  if (pressed != button.rawPressed) {
    button.rawPressed = pressed;
    button.changedMs = now;
    if (pressed) {
      button.eligible = eligible;
    }
  }
  if (pressed != button.stablePressed && now - button.changedMs >= BUTTON_DEBOUNCE_MS) {
    button.stablePressed = pressed;
    return pressed && button.eligible;
  }
  return false;
}

const char* stateLabel(StreamState state) {
  switch (state) {
    case StreamState::Idle: return "IDLE";
    case StreamState::Recording: return "RECORDING";
    case StreamState::Draining: return "DRAINING";
    case StreamState::Complete: return "COMPLETE";
    case StreamState::Listening: return "LISTENING";
    case StreamState::Receiving: return "RECEIVING";
    case StreamState::Incomplete: return "INCOMPLETE";
    case StreamState::Timeout: return "TIMEOUT";
    case StreamState::Playing: return "PLAYING";
  }
  return "";
}

void drawStatus(const StreamStatus& status) {
  if (!oledReady) return;
  const ModeConfig& mode = MODES[status.modeIndex];
  display.clearDisplay();
  display.setCursor(0, 0);
  const char* label = !status.radioReady ? "RADIO ERROR" : status.modePending ? "MODE QUEUED" :
                      status.modeFailed ? "MODE ERROR" : stateLabel(status.state);
  display.printf("%s %s %s\n", DEVICE_MODE == DeviceMode::Tx ? "TX" : "RX", label,
                 RADIO_DIAGNOSTIC_MODE ? "TEST" : "700C");
  display.printf("%u/%u SF%u %uk 4/%u\n", status.modeIndex + 1, MODE_COUNT,
                 mode.spreadingFactor, unsigned(mode.bandwidthHz / 1000), mode.codingRate);
  display.printf("%gM P%ld %ddBm\n", LORA_FREQUENCY / 1e6, mode.preambleLength, LORA_TX_POWER);
  display.printf("FPP %u %uB CRC %s\n", FRAMES_PER_PACKET, MAX_PACKET_BYTES, LORA_CRC_ENABLED ? "on" : "off");
  display.printf("Pkt %u/%u Frm %u\n", status.packets, PACKET_COUNT, status.frames);
  if constexpr (DEVICE_MODE == DeviceMode::Tx) {
    display.printf("Queue %u %ums\n", status.encodedQueued, status.elapsedMs);
    if (!RADIO_DIAGNOSTIC_MODE) display.printf("Rec %ums\n", unsigned(RECORDING_DURATION_MS));
    display.printf("%s LDO %s", LORA_EXPLICIT_HEADER ? "Explicit" : "Implicit", radioLdoEnabled(mode) ? "on" : "off");
  } else {
    if (status.packets) {
      display.printf("R%.1f S%.1f\n", status.rssi, status.snr);
      display.printf("FEI %dHz Loss %u\n", status.frequencyError, status.missingFrames);
    } else {
      display.printf("Idle %ddBm\nHDR %u Done %u\n", status.channelRssi, status.headers, status.rxDone);
    }
    display.printf("CRCerr %u %ums", status.crcErrors, status.elapsedMs);
  }
  display.display();
}

void logConfiguration(unsigned index) {
  const ModeConfig& mode = MODES[index];
  Serial.printf("# %s %s preset=%u Hz=%ld SF=%u BW=%u CR=4/%u power=%d preamble=%ld "
                "header=%s crc=%d sync=%02X ldo=%d record_ms=%u fpp=%u packets=%u bytes=%u\n",
                DEVICE_MODE == DeviceMode::Tx ? "TX" : "RX", RADIO_DIAGNOSTIC_MODE ? "test" : "700C",
                index+1, LORA_FREQUENCY, mode.spreadingFactor, unsigned(mode.bandwidthHz), mode.codingRate,
                LORA_TX_POWER, mode.preambleLength, LORA_EXPLICIT_HEADER ? "explicit" : "implicit",
                LORA_CRC_ENABLED, LORA_SYNC_WORD, radioLdoEnabled(mode), unsigned(RECORDING_DURATION_MS),
                FRAMES_PER_PACKET, PACKET_COUNT, MAX_PACKET_BYTES);
}

void setup() {
  Serial.setTxBufferSize(SERIAL_TX_BUFFER_BYTES);
  Serial.begin(SERIAL_BAUD_RATE);
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  digitalWrite(LED1, HIGH);
  digitalWrite(LED2, HIGH);
  if constexpr (DEVICE_MODE == DeviceMode::Tx) {
    pinMode(BUTTON1, INPUT_PULLUP);
    recordButton.rawPressed = recordButton.stablePressed = digitalRead(BUTTON1) == LOW;
  }
  pinMode(BUTTON2, INPUT_PULLUP);
  modeButton.rawPressed = modeButton.stablePressed = digitalRead(BUTTON2) == LOW;

  oledReady = initializeOled();
  if (!oledReady) Serial.println("# OLED unavailable. Serial output active.");
  const StartupStatus startup = initializeStreaming();
  if (startup.problem) {
    const char* driverStatus = startup.driverError == ESP_OK ? "" : esp_err_to_name(startup.driverError);
    Serial.printf("# ERROR startup %s %s. Reset after resolving the error.\n", startup.problem, driverStatus);
    if (oledReady) {
      display.clearDisplay();
      display.setCursor(0, 0);
      display.println("Startup failed");
      display.println("See serial monitor");
      display.display();
    }
    return;
  }
  streamingReady = true;
  const StreamStatus status = streamingStatus();
  logConfiguration(status.modeIndex);
  printLogHeader();
  drawStatus(status);
  lastDisplayMs = millis();
}

void loop() {
  if (streamingReady) {
    const uint32_t now = millis();
    if (buttonPressed(modeButton, BUTTON2, now, true)) requestNextMode();
    const StreamStatus status = streamingStatus();
    if constexpr (DEVICE_MODE == DeviceMode::Tx) {
      if (buttonPressed(recordButton, BUTTON1, now, !status.busy && !status.modePending && status.radioReady)) {
        requestRecording();
      }
    }
    digitalWrite(LED1, status.recordLed ? LOW : HIGH);
    digitalWrite(LED2, status.radioLed ? LOW : HIGH);

    const bool modeChanged = status.modeIndex != displayedMode;
    if (modeChanged || status.modePending != displayedModePending || status.modeFailed != displayedModeFailed ||
        now - lastDisplayMs >= OLED_UPDATE_INTERVAL_MS) {
      displayedMode = status.modeIndex;
      displayedModePending = status.modePending;
      displayedModeFailed = status.modeFailed;
      lastDisplayMs = now;
      drawStatus(status);
      if (modeChanged) logConfiguration(status.modeIndex);
    }
    serviceStatistics();
  }
  delay(1);
}
