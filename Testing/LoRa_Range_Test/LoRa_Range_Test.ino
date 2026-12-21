#include <Arduino.h>
#include <inttypes.h>
#include <string.h>
#include <SPI.h>
#include <Wire.h>
#include <LoRa.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// GPIO assignments
constexpr uint8_t LORA_RST = 14;
constexpr uint8_t LORA_DIO0 = 26;
constexpr uint8_t LORA_NSS = 5;
constexpr uint8_t LORA_MOSI = 23;
constexpr uint8_t LORA_MISO = 19;
constexpr uint8_t LORA_SCK = 18;
constexpr uint8_t OLED_SDA = 21;
constexpr uint8_t OLED_SCL = 22;
constexpr uint8_t LED1 = 13;
constexpr uint8_t LED2 = 27;
constexpr uint8_t BUTTON1 = 17;
constexpr uint8_t BUTTON2 = 16;

// User configuration. Keep the radio settings and TOTAL_PACKETS matched.
constexpr bool TX_MODE = true;
constexpr long LORA_FREQUENCY = 433000000;  // Ra-02 nominal range: 410–525 MHz
constexpr int LORA_SF = 12;                 // 7–12, explicit header
constexpr long LORA_BW = 500000;            // Hz; see supported values below
constexpr int LORA_CR = 5;                 // 5–8 for 4/5 through 4/8
constexpr int LORA_TX_POWER = 17;          // 2–20 dBm, PA_BOOST
constexpr long LORA_PREAMBLE_LENGTH = 8;   // 6–65535 symbols
constexpr int LORA_SYNC_WORD = 0x12;       // 0x00–0xFF
constexpr bool LORA_CRC_ENABLED = true;
constexpr uint32_t PACKET_INTERVAL_MS = 1000;
constexpr uint32_t TOTAL_PACKETS = 30;
constexpr int OLED_WIDTH = 128;
constexpr int OLED_HEIGHT = 64;            // 32 or 64 pixels
constexpr int OLED_ADDRESS = 0x3C;         // 0x3C or 0x3D
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
constexpr uint32_t RX_LED_FLASH_MS = 80;
constexpr uint32_t RX_DISPLAY_REFRESH_MS = 250;
constexpr uint32_t RX_STARTUP_DISPLAY_MS = 2000;
constexpr uint32_t OLED_PAGE_MS = 2000;

// Constants and experiment state
constexpr size_t PAYLOAD_BYTES = 26;
constexpr long SUPPORTED_BANDWIDTHS[] = {
    7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000, 500000
};
static_assert(TOTAL_PACKETS > 0, "TOTAL_PACKETS must be positive");

// SX1278 LoRa-mode registers used for precise LDO and packet completion.
constexpr uint8_t REG_FIFO = 0x00;
constexpr uint8_t REG_FIFO_ADDR_PTR = 0x0D;
constexpr uint8_t REG_FIFO_RX_CURRENT_ADDR = 0x10;
constexpr uint8_t REG_IRQ_FLAGS = 0x12;
constexpr uint8_t REG_RX_NB_BYTES = 0x13;
constexpr uint8_t REG_MODEM_CONFIG_3 = 0x26;
constexpr uint8_t IRQ_TX_DONE = 0x08;
constexpr uint8_t IRQ_PAYLOAD_CRC_ERROR = 0x20;
constexpr uint8_t IRQ_RX_DONE = 0x40;
constexpr uint8_t LOW_DATA_RATE_OPTIMIZE = 0x08;
const SPISettings LORA_SPI_SETTINGS(8000000, MSBFIRST, SPI_MODE0);

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
bool oledReady = false;
bool radioReady = false;
uint8_t oledPage = 0;
uint32_t lastPageChangeMs = 0;

struct Button {
  uint8_t pin;
  bool rawPressed;
  bool stablePressed;
  uint32_t changedMs;
};
Button button1 = {BUTTON1, false, false, 0};
Button button2 = {BUTTON2, false, false, 0};

bool txRunning = false;
bool txInFlight = false;
bool txFailed = false;
bool txIntervalWarning = false;
uint32_t txTimeoutMs = 0;
uint32_t txSent = 0;
uint32_t txStartMs = 0;
uint32_t txDurationMs = 0;
uint32_t txActualIntervalMs = 0;

bool rxSeen[TOTAL_PACKETS] = {};
bool rxFinalized = false;
bool rxLedOn = false;
bool rxShowingStartup = false;
bool rxDisplayDirty = false;
uint32_t rxStartupMs = 0;
uint32_t rxDisplayMs = 0;
uint32_t rxLastMs = 0;
uint32_t rxLastCounter = 0;
uint32_t rxHighestCounter = 0;
uint32_t rxUnique = 0;
uint32_t rxDuplicates = 0;
int rxLastRssi = 0;
float rxLastSnr = 0;
double rxRssiSum = 0;
double rxSnrSum = 0;

void updateTxDisplay();
void updateRxDisplay(uint32_t now);
bool buttonPressed(Button& button, uint32_t now);
void logTxPacket();
void logRxPacket();
void logRxSummary();

// Hardware initialization
void initializeGPIO() {
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  digitalWrite(LED1, HIGH);
  digitalWrite(LED2, HIGH);
  pinMode(LORA_DIO0, INPUT);
  pinMode(BUTTON1, INPUT_PULLUP);
  button1.rawPressed = button1.stablePressed = digitalRead(BUTTON1) == LOW;
  if (!TX_MODE) {
    pinMode(BUTTON2, INPUT_PULLUP);
    button2.rawPressed = button2.stablePressed = digitalRead(BUTTON2) == LOW;
  }
}

bool initializeOLED() {
  if (OLED_WIDTH != 128 || (OLED_HEIGHT != 32 && OLED_HEIGHT != 64) ||
      (OLED_ADDRESS != 0x3C && OLED_ADDRESS != 0x3D)) {
    Serial.println("# ERROR OLED: use 128x32 or 128x64 and address 0x3C or 0x3D");
    return false;
  }
  if (!Wire.begin(OLED_SDA, OLED_SCL)) {
    return false;
  }
  // SSD1306::begin() does not report a missing I2C device, so probe first.
  Wire.beginTransmission(OLED_ADDRESS);
  if (Wire.endTransmission() != 0 ||
      !display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, false, false)) {
    return false;
  }
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextWrap(false);
  return true;
}

bool initializeLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  return LoRa.begin(LORA_FREQUENCY) == 1;
}

// LoRa parameter configuration
const char* configurationError() {
  if (LORA_FREQUENCY < 410000000L || LORA_FREQUENCY > 525000000L) {
    return "LORA_FREQUENCY must be 410000000–525000000 Hz";
  }
  if (LORA_SF < 7 || LORA_SF > 12) return "LORA_SF must be 7–12";
  bool validBandwidth = false;
  for (long bandwidth : SUPPORTED_BANDWIDTHS) {
    if (LORA_BW == bandwidth) validBandwidth = true;
  }
  if (!validBandwidth) return "LORA_BW must be in SUPPORTED_BANDWIDTHS";
  if (LORA_CR < 5 || LORA_CR > 8) return "LORA_CR must be 5–8";
  if (LORA_TX_POWER < 2 || LORA_TX_POWER > 20) return "LORA_TX_POWER must be 2–20 dBm";
  if (LORA_PREAMBLE_LENGTH < 6 || LORA_PREAMBLE_LENGTH > 65535) {
    return "LORA_PREAMBLE_LENGTH must be 6–65535";
  }
  if (LORA_SYNC_WORD < 0 || LORA_SYNC_WORD > 255) return "LORA_SYNC_WORD must be 0x00–0xFF";
  if (PACKET_INTERVAL_MS == 0 || PACKET_INTERVAL_MS > INT32_MAX) {
    return "PACKET_INTERVAL_MS must be 1–2147483647";
  }
  return nullptr;
}

void readRadioBytes(uint8_t address, uint8_t* bytes, size_t count) {
  SPI.beginTransaction(LORA_SPI_SETTINGS);
  digitalWrite(LORA_NSS, LOW);
  SPI.transfer(address);
  for (size_t i = 0; i < count; ++i) bytes[i] = SPI.transfer(0);
  digitalWrite(LORA_NSS, HIGH);
  SPI.endTransaction();
}

uint8_t readRadioRegister(uint8_t address) {
  uint8_t value;
  readRadioBytes(address, &value, 1);
  return value;
}

void writeRadioRegister(uint8_t address, uint8_t value) {
  SPI.beginTransaction(LORA_SPI_SETTINGS);
  digitalWrite(LORA_NSS, LOW);
  SPI.transfer(address | 0x80);
  SPI.transfer(value);
  digitalWrite(LORA_NSS, HIGH);
  SPI.endTransaction();
}

void configureLoRa() {
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setTxPower(LORA_TX_POWER, PA_OUTPUT_PA_BOOST_PIN);
  LoRa.setPreambleLength(LORA_PREAMBLE_LENGTH);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  if (LORA_CRC_ENABLED) {
    LoRa.enableCrc();
  } else {
    LoRa.disableCrc();
  }

  // LoRa 0.8.0 sets LDO in both setters above, but integer division can
  // round a symbol just above 16 ms down to 16 ms (e.g. SF11 / 125 kHz).
  const uint32_t symbolNumerator = (1UL << LORA_SF) * 1000UL;
  const bool ldoEnabled = symbolNumerator > 16UL * LORA_BW;
  const uint8_t modemConfig = readRadioRegister(REG_MODEM_CONFIG_3);
  const uint8_t corrected = ldoEnabled ? modemConfig | LOW_DATA_RATE_OPTIMIZE
                                       : modemConfig & ~LOW_DATA_RATE_OPTIMIZE;
  if (corrected != modemConfig) writeRadioRegister(REG_MODEM_CONFIG_3, corrected);

  // A four-byte explicit-header packet needs fewer than 64 symbols
  // beyond the programmed preamble. Allow another 100 ms for software.
  txTimeoutMs = 100 + ((LORA_PREAMBLE_LENGTH + 64ULL) * symbolNumerator) / LORA_BW;
}

// Packet encoding and decoding
void encodeCounter(uint32_t counter, uint8_t* payload) {
  payload[0] = uint8_t(counter >> 24);
  payload[1] = uint8_t(counter >> 16);
  payload[2] = uint8_t(counter >> 8);
  payload[3] = uint8_t(counter);
}

uint32_t decodeCounter(const uint8_t* payload) {
  return (uint32_t(payload[0]) << 24) | (uint32_t(payload[1]) << 16) |
         (uint32_t(payload[2]) << 8) | uint32_t(payload[3]);
}

// Button handling
bool buttonPressed(Button& button, uint32_t now) {
  const bool pressed = digitalRead(button.pin) == LOW;
  if (pressed != button.rawPressed) {
    button.rawPressed = pressed;
    button.changedMs = now;
  }
  if (pressed != button.stablePressed &&
      now - button.changedMs >= BUTTON_DEBOUNCE_MS) {
    button.stablePressed = pressed;
    return pressed;  // A stable falling edge is one press.
  }
  return false;
}

// Transmitter logic
void startTxTest() {
  txSent = 0;
  txRunning = true;
  txFailed = false;
  txIntervalWarning = false;
  txDurationMs = 0;
  oledPage = 0;
  lastPageChangeMs = millis();
  Serial.println("# TX test started");
  updateTxDisplay();
}

void failTxTest(const char* reason) {
  LoRa.idle();
  digitalWrite(LED1, HIGH);
  txInFlight = false;
  txRunning = false;
  txFailed = true;
  Serial.printf("# ERROR TX counter=%" PRIu32 ": %s; press Button 1 to restart\n",
                txSent + 1, reason);
  updateTxDisplay();
}

void transmitPacket() {
  uint8_t payload[PAYLOAD_BYTES];
  encodeCounter(txSent + 1, payload);
  if (LoRa.beginPacket(false) != 1 || LoRa.write(payload, sizeof(payload)) != sizeof(payload)) {
    failTxTest("could not prepare four-byte packet");
    return;
  }

  writeRadioRegister(REG_IRQ_FLAGS, IRQ_TX_DONE);
  const uint32_t previousStartMs = txStartMs;
  digitalWrite(LED1, LOW);
  txStartMs = millis();
  txActualIntervalMs = txSent == 0 ? 0 : txStartMs - previousStartMs;
  // Start asynchronously; count this packet only after the hardware's TX_DONE.
  if (LoRa.endPacket(true) != 1) {
    failTxTest("could not start transmission");
    return;
  }
  txInFlight = true;
}

void runTransmitter() {
  if (!txRunning) return;
  if (txInFlight) {
    const bool txDone = readRadioRegister(REG_IRQ_FLAGS) & IRQ_TX_DONE;
    const uint32_t elapsedMs = millis() - txStartMs;
    if (!txDone) {
      if (elapsedMs >= txTimeoutMs) failTxTest("timed out waiting for TX_DONE");
      return;
    }

    digitalWrite(LED1, HIGH);
    writeRadioRegister(REG_IRQ_FLAGS, IRQ_TX_DONE);
    txInFlight = false;
    txDurationMs = elapsedMs;
    ++txSent;
    logTxPacket();
    if (!txIntervalWarning &&
        (txDurationMs > PACKET_INTERVAL_MS ||
         (txSent > 1 && txActualIntervalMs > PACKET_INTERVAL_MS + 1))) {
      txIntervalWarning = true;
      Serial.println("# WARN TX: requested interval cannot be maintained; see actual_interval_ms");
    }
    if (txSent == TOTAL_PACKETS) {
      txRunning = false;
      Serial.println("# TX test complete");
    }
    updateTxDisplay();
  }

  // Schedule from the previous start. Overdue packets start as soon as
  // completion logging and the display update allow.
  if (txRunning && (txSent == 0 || millis() - txStartMs >= PACKET_INTERVAL_MS)) {
    transmitPacket();
  }
}

// Receiver logic
uint32_t rxMissing() {
  return (rxFinalized ? TOTAL_PACKETS : rxHighestCounter) - rxUnique;
}

double deliveryPercent(uint32_t expected) {
  return 100.0 * rxUnique / expected;
}

void resetRxStatistics() {
  memset(rxSeen, 0, sizeof(rxSeen));
  rxFinalized = false;
  rxLedOn = false;
  rxShowingStartup = false;
  rxDisplayDirty = true;
  rxLastMs = 0;
  rxLastCounter = 0;
  rxHighestCounter = 0;
  rxUnique = 0;
  rxDuplicates = 0;
  rxLastRssi = 0;
  rxLastSnr = 0;
  rxRssiSum = 0;
  rxSnrSum = 0;
  digitalWrite(LED2, HIGH);
  oledPage = 0;
  lastPageChangeMs = millis();
  Serial.println("# RX statistics reset");
}

void finalizeRxTest() {
  if (rxFinalized) return;
  rxFinalized = true;
  rxShowingStartup = false;
  rxDisplayDirty = true;
  oledPage = 0;
  lastPageChangeMs = millis();
  logRxSummary();
}

void receivePacket() {
  // receive(0) maps DIO0 to RX_DONE. Unlike parsePacket(), reading
  // this event and its FIFO data leaves the radio in continuous RX.
  const uint8_t irq = readRadioRegister(REG_IRQ_FLAGS);
  if ((irq & IRQ_RX_DONE) == 0) return;
  const uint32_t receivedMs = millis();
  const bool crcError = irq & IRQ_PAYLOAD_CRC_ERROR;
  const uint8_t packetSize = readRadioRegister(REG_RX_NB_BYTES);
  uint8_t payload[PAYLOAD_BYTES];
  int rssi = 0;
  float snr = 0;
  if (!rxFinalized && !crcError && packetSize == PAYLOAD_BYTES) {
    rssi = LoRa.packetRssi();
    snr = LoRa.packetSnr();
    writeRadioRegister(REG_FIFO_ADDR_PTR, readRadioRegister(REG_FIFO_RX_CURRENT_ADDR));
    readRadioBytes(REG_FIFO, payload, sizeof(payload));
  }
  // The FIFO start pointer will be set from the next RX_DONE event.
  writeRadioRegister(REG_IRQ_FLAGS, irq);

  if (rxFinalized) return;
  if (crcError) {
    Serial.println("# WARN RX: payload CRC error");
    return;
  }
  if (packetSize != PAYLOAD_BYTES) {
    Serial.printf("# WARN RX: invalid packet size %u bytes\n", unsigned(packetSize));
    return;
  }
  const uint32_t counter = decodeCounter(payload);
  if (counter == 0 || counter > TOTAL_PACKETS) {
    Serial.printf("# WARN RX: invalid counter %" PRIu32 "\n", counter);
    return;
  }

  rxLastCounter = counter;
  rxLastMs = receivedMs;
  rxLastRssi = rssi;
  rxLastSnr = snr;
  rxShowingStartup = false;
  rxDisplayDirty = true;
  digitalWrite(LED2, LOW);
  rxLedOn = true;

  if (rxSeen[counter - 1]) {
    ++rxDuplicates;
    Serial.printf("# WARN RX: duplicate counter %" PRIu32 "\n", counter);
  } else {
    rxSeen[counter - 1] = true;
    ++rxUnique;
    if (counter > rxHighestCounter) rxHighestCounter = counter;
    rxRssiSum += rssi;
    rxSnrSum += snr;
  }
  logRxPacket();
  if (counter == TOTAL_PACKETS) finalizeRxTest();
}

void runReceiver() {
  if (digitalRead(LORA_DIO0) == HIGH) receivePacket();

  const uint32_t now = millis();
  if (rxLedOn && now - rxLastMs >= RX_LED_FLASH_MS) {
    digitalWrite(LED2, HIGH);
    rxLedOn = false;
  }
  if (rxShowingStartup && now - rxStartupMs >= RX_STARTUP_DISPLAY_MS) {
    rxShowingStartup = false;
    rxDisplayDirty = true;
  }
  if (!rxShowingStartup && (rxDisplayDirty || rxLastCounter != 0) &&
      now - rxDisplayMs >= RX_DISPLAY_REFRESH_MS) {
    updateRxDisplay(now);
  }
}

void handleButtons(uint32_t now) {
  const bool button1Pressed = buttonPressed(button1, now);
  if (TX_MODE) {
    if (button1Pressed && !txRunning) startTxTest();
  } else {
    if (button1Pressed) resetRxStatistics();
    if (buttonPressed(button2, now) && !button1Pressed) finalizeRxTest();
  }
}

// OLED display functions
void beginDisplayFrame() {
  display.clearDisplay();
  display.setCursor(0, 0);
}

void showRadioSettings() {
  display.printf("Freq: %.6f MHz\n", LORA_FREQUENCY / 1000000.0);
  display.printf("SF:%d BW:%g kHz\n", LORA_SF, LORA_BW / 1000.0);
  display.printf("CR:4/%d PWR:%ddBm\n", LORA_CR, LORA_TX_POWER);
}

void updateTxDisplay() {
  if (!oledReady) return;
  beginDisplayFrame();
  if (OLED_HEIGHT == 64 || oledPage == 0) {
    const char* status = txFailed ? "ERROR" : txRunning ? "RUNNING" :
                         txSent == TOTAL_PACKETS ? "COMPLETE" : "READY";
    display.printf("TX %s\n", status);
    display.printf("%" PRIu32 "/%" PRIu32 "\n", txSent, TOTAL_PACKETS);
    display.printf("Interval: %" PRIu32 "ms\n", PACKET_INTERVAL_MS);
    if (txSent > 0) display.printf("TX approx: %" PRIu32 "ms\n", txDurationMs);
  }
  if (OLED_HEIGHT == 64 || oledPage == 1) {
    if (OLED_HEIGHT == 32) display.println("TX SETTINGS");
    if (OLED_HEIGHT == 64 && txSent == 0) display.setCursor(0, 32);
    showRadioSettings();
  }
  display.display();
}

void updateRxDisplay(uint32_t now) {
  rxDisplayMs = now;
  rxDisplayDirty = false;
  if (!oledReady) return;
  beginDisplayFrame();
  const bool hasPackets = rxLastCounter != 0;
  if (OLED_HEIGHT == 64 || oledPage == 0) {
    display.println(rxFinalized ? "RX FINAL" : "RX PROVISIONAL");
    if (hasPackets) {
      display.printf("%" PRIu32 "/%" PRIu32 "\n", rxLastCounter, TOTAL_PACKETS);
      display.printf("RSSI: %d dBm\n", rxLastRssi);
      display.printf("SNR: %.2f dB\n", rxLastSnr);
    } else {
      display.println(rxFinalized ? "No packets received" : "Waiting for packets");
      display.println("RSSI: --  SNR: --");
      display.println();
    }
  }
  if (OLED_HEIGHT == 64 || oledPage == 1) {
    display.printf("Unique: %" PRIu32 "\n", rxUnique);
    display.printf("%s: %" PRIu32 "\n", rxFinalized ? "Lost" : "Missing", rxMissing());
    if (hasPackets || rxFinalized) {
      display.printf("%s PDR: %.1f%%\n", rxFinalized ? "Final" : "Prov.",
                     deliveryPercent(rxFinalized ? TOTAL_PACKETS : rxHighestCounter));
    } else {
      display.println("Prov. PDR: --");
    }
    if (hasPackets) {
      display.printf("Last RX: %.1fs", (now - rxLastMs) / 1000.0);
    } else {
      display.print("Last RX: --");
    }
  }
  display.display();
}

void advanceDisplayPage(uint32_t now) {
  if (!oledReady || OLED_HEIGHT != 32 || rxShowingStartup ||
      now - lastPageChangeMs < OLED_PAGE_MS) return;
  lastPageChangeMs = now;
  oledPage ^= 1;
  if (TX_MODE) {
    if (!txInFlight) updateTxDisplay();
  } else {
    rxDisplayDirty = true;
  }
}

// Serial logging. Lines starting with # are separate from CSV.
void logConfiguration(const char* radioStatus) {
  Serial.printf("# mode=%s lora_init=%s oled_init=%s header=explicit\n",
                TX_MODE ? "TX" : "RX", radioStatus, oledReady ? "OK" : "FAILED");
  Serial.printf("# frequency_hz=%ld sf=%d bw_hz=%ld cr=4/%d tx_power_dbm=%d\n",
                LORA_FREQUENCY, LORA_SF, LORA_BW, LORA_CR, LORA_TX_POWER);
  Serial.printf("# preamble_symbols=%ld sync_word=0x%02X crc=%s payload_bytes=%u\n",
                LORA_PREAMBLE_LENGTH, unsigned(LORA_SYNC_WORD),
                LORA_CRC_ENABLED ? "ON" : "OFF", unsigned(PAYLOAD_BYTES));
  Serial.printf("# packet_interval_ms=%" PRIu32 " total_packets=%" PRIu32 "\n",
                PACKET_INTERVAL_MS, TOTAL_PACKETS);
}

void logTxPacket() {
  Serial.printf("%" PRIu32 ",%" PRIu32 ",%u,%" PRIu32 ",",
                txStartMs, txSent, unsigned(PAYLOAD_BYTES), txDurationMs);
  if (txSent > 1) Serial.print(txActualIntervalMs);
  Serial.printf(",%d,%ld,%d,%d\n", LORA_SF, LORA_BW, LORA_CR, LORA_TX_POWER);
}

void logRxPacket() {
  Serial.printf("%" PRIu32 ",%" PRIu32 ",%d,%.2f,%" PRIu32 ",%" PRIu32
                ",%" PRIu32 ",%.2f\n",
                rxLastMs, rxLastCounter, rxLastRssi, rxLastSnr, rxUnique,
                rxMissing(), rxDuplicates, deliveryPercent(rxHighestCounter));
}

void logRxSummary() {
  const double pdr = deliveryPercent(TOTAL_PACKETS);
  Serial.printf("# RX FINAL expected=%" PRIu32 " unique=%" PRIu32 " lost=%" PRIu32
                " duplicates=%" PRIu32 " final_pdr_percent=%.2f final_loss_percent=%.2f\n",
                TOTAL_PACKETS, rxUnique, rxMissing(), rxDuplicates, pdr, 100.0 - pdr);
  if (rxUnique > 0) {
    Serial.printf("# average_rssi_dbm=%.2f average_snr_db=%.2f\n",
                  rxRssiSum / rxUnique, rxSnrSum / rxUnique);
  } else {
    Serial.println("# average_rssi_dbm=NA average_snr_db=NA");
  }
}

void setup() {
  Serial.begin(115200);
  initializeGPIO();
  oledReady = initializeOLED();
  if (!oledReady) Serial.println("# ERROR OLED initialization failed; using serial");

  const char* error = configurationError();
  if (error) {
    Serial.printf("# ERROR configuration: %s\n", error);
  } else {
    radioReady = initializeLoRa();
    if (radioReady) configureLoRa();
    else Serial.println("# ERROR LoRa initialization failed; check SPI wiring and power");
  }
  logConfiguration(error ? "SKIPPED" : radioReady ? "OK" : "FAILED");

  if (!radioReady) {
    if (oledReady) {
      beginDisplayFrame();
      display.println(error ? "Invalid configuration" : "LoRa init failed");
      display.println("See serial monitor");
      display.display();
    }
    return;
  }

  lastPageChangeMs = millis();
  if (TX_MODE) {
    Serial.println("# tx_duration_ms is approximate; actual_interval_ms is empty on packet 1");
    Serial.println("timestamp_ms,counter,payload_bytes,tx_duration_ms,actual_interval_ms,"
                   "sf,bw_hz,cr,tx_power_dbm");
    updateTxDisplay();
  } else {
    Serial.println("timestamp_ms,counter,rssi_dbm,snr_db,unique_received,missing,duplicates,"
                   "provisional_pdr_percent");
    LoRa.receive(0);  // Continuous RX, explicit header.
    if (oledReady) {
      rxShowingStartup = true;
      rxStartupMs = millis();
      beginDisplayFrame();
      display.println("RX SETTINGS");
      showRadioSettings();
      display.display();
    }
  }
}

void loop() {
  if (radioReady) {
    const uint32_t now = millis();
    handleButtons(now);
    advanceDisplayPage(now);
    if (TX_MODE) {
      runTransmitter();
    } else {
      runReceiver();
    }
  }
  delay(1);  // Yield between polls without waiting for the next RF event.
}
