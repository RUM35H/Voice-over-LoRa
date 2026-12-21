#include "lora_handler.h"
#include "radio_timing.h"

#include <Arduino.h>
#include <LoRa.h>
#include <SPI.h>
#include <cmath>
#include <esp_timer.h>

namespace {
constexpr uint8_t REG_FIFO = 0x00;
constexpr uint8_t REG_OP_MODE = 0x01;
constexpr uint8_t REG_PA_CONFIG = 0x09;
constexpr uint8_t REG_FIFO_ADDR_PTR = 0x0D;
constexpr uint8_t REG_FIFO_RX_CURRENT_ADDR = 0x10;
constexpr uint8_t REG_IRQ_FLAGS = 0x12;
constexpr uint8_t REG_RX_NB_BYTES = 0x13;
constexpr uint8_t REG_HOP_CHANNEL = 0x1C;
constexpr uint8_t REG_MODEM_CONFIG_1 = 0x1D;
constexpr uint8_t REG_MODEM_CONFIG_2 = 0x1E;
constexpr uint8_t REG_MODEM_CONFIG_3 = 0x26;
constexpr uint8_t REG_DETECTION_OPTIMIZE = 0x31;
constexpr uint8_t REG_HIGH_BW_OPTIMIZE_1 = 0x36;
constexpr uint8_t REG_DETECTION_THRESHOLD = 0x37;
constexpr uint8_t REG_VERSION = 0x42;
constexpr uint8_t REG_PA_DAC = 0x4D;
constexpr uint8_t SX1278_VERSION = 0x12;
constexpr uint8_t LORA_MODE_MASK = 0xC7;  // LoRa enable, register bank and operating mode.
constexpr uint8_t LORA_RX_CONTINUOUS = 0x85;
constexpr unsigned RX_ENTRY_ATTEMPTS = 3;
constexpr uint32_t RX_ENTRY_TIMEOUT_MS = 20;
constexpr uint8_t IRQ_TX_DONE = 0x08;
constexpr uint8_t IRQ_PAYLOAD_CRC_ERROR = 0x20;
constexpr uint8_t IRQ_RX_DONE = 0x40;
constexpr uint8_t CRC_ON_PAYLOAD = 0x40;
constexpr uint8_t LOW_DATA_RATE_OPTIMIZE = 0x08;
const SPISettings RADIO_SPI_SETTINGS(RADIO_SPI_CLOCK, MSBFIRST, SPI_MODE0);

static_assert(LORA_FREQUENCY >= 410000000L && LORA_FREQUENCY <= 525000000L, "Use a Ra-02 carrier frequency");
static_assert(LORA_TX_POWER >= 2 && LORA_TX_POWER <= 17, "Select 2–17 dBm on the standard PA_BOOST range");
static_assert(LORA_PREAMBLE_LENGTH >= 6 && LORA_PREAMBLE_LENGTH <= 65535);
static_assert(LORA_SYNC_WORD >= 0 && LORA_SYNC_WORD <= UINT8_MAX);

void readRegisters(uint8_t address, uint8_t* bytes, unsigned length) {
  SPI.beginTransaction(RADIO_SPI_SETTINGS);
  digitalWrite(LORA_NSS, LOW);
  SPI.transfer(address);
  for (unsigned i = 0; i < length; ++i) bytes[i] = SPI.transfer(0);
  digitalWrite(LORA_NSS, HIGH);
  SPI.endTransaction();
}

uint8_t readRegister(uint8_t address) {
  uint8_t value;
  readRegisters(address, &value, 1);
  return value;
}

void writeRegister(uint8_t address, uint8_t value) {
  SPI.beginTransaction(RADIO_SPI_SETTINGS);
  digitalWrite(LORA_NSS, LOW);
  SPI.transfer(address | 0x80);
  SPI.transfer(value);
  digitalWrite(LORA_NSS, HIGH);
  SPI.endTransaction();
}

}  // namespace

const char* initializeRadio(const ModeConfig& mode) {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  pinMode(LORA_DIO0, INPUT);
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  LoRa.setSPIFrequency(RADIO_SPI_CLOCK);
  if (LoRa.begin(LORA_FREQUENCY) != 1) {
    Serial.printf("# LORA_INIT spi_hz=%u version=0x%02X expected=0x%02X\n",
                  unsigned(RADIO_SPI_CLOCK), unsigned(readRegister(REG_VERSION)), unsigned(SX1278_VERSION));
    return "LoRa.begin failed. Check SPI, power and reset.";
  }

  // Use the configured values directly. LoRa 0.8.0 computes LDO using
  // register readback that can divide by zero if SPI returns a bad SF.
  const uint8_t modem1 = loRaModemConfig1(mode);
  const uint8_t modem2 = loRaModemConfig2(mode);
  const uint8_t modem3 = 0x04 | (radioLdoEnabled(mode) ? LOW_DATA_RATE_OPTIMIZE : 0);
  writeRegister(REG_MODEM_CONFIG_1, modem1);
  writeRegister(REG_MODEM_CONFIG_2, modem2);
  writeRegister(REG_MODEM_CONFIG_3, modem3);
  writeRegister(REG_DETECTION_OPTIMIZE, 0xC3);
  writeRegister(REG_DETECTION_THRESHOLD, 0x0A);
  writeRegister(REG_HIGH_BW_OPTIMIZE_1, 0x03);
  LoRa.setTxPower(LORA_TX_POWER, PA_OUTPUT_PA_BOOST_PIN);
  LoRa.setPreambleLength(mode.preambleLength);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  if (readRegister(REG_MODEM_CONFIG_1) != modem1 || readRegister(REG_MODEM_CONFIG_2) != modem2 ||
      readRegister(REG_MODEM_CONFIG_3) != modem3) return "LoRa modem configuration readback failed";
  const uint8_t paConfig = 0x80 | (LORA_TX_POWER - 2);
  if (readRegister(REG_PA_DAC) != 0x84 ||
      readRegister(REG_PA_CONFIG) != paConfig) return "LoRa PA configuration readback failed";
  writeRegister(REG_IRQ_FLAGS, 0xFF);
  return nullptr;
}

const char* startRadioReception(const ModeConfig& mode) {
  const uint8_t modem1 = loRaModemConfig1(mode);
  const uint8_t modem2 = loRaModemConfig2(mode);
  for (unsigned attempt = 1; attempt <= RX_ENTRY_ATTEMPTS; ++attempt) {
    LoRa.idle();
    delay(2);
    LoRa.receive(LORA_EXPLICIT_HEADER ? 0 : MAX_PACKET_BYTES);

    // Allow the mode transition to settle. Verify the chip ID and modem
    // settings as well so a stray SPI value cannot pass the mode check alone.
    const uint32_t started = millis();
    uint8_t after;
    do {
      delay(2);
      after = readRegister(REG_OP_MODE);
    } while ((after & LORA_MODE_MASK) != LORA_RX_CONTINUOUS && millis() - started < RX_ENTRY_TIMEOUT_MS);
    const uint8_t version = readRegister(REG_VERSION);
    const uint8_t config = readRegister(REG_MODEM_CONFIG_1);
    const uint8_t config2 = readRegister(REG_MODEM_CONFIG_2);
    const bool ready = (after & LORA_MODE_MASK) == LORA_RX_CONTINUOUS &&
                       version == SX1278_VERSION && config == modem1 && config2 == modem2;
    if (ready) return nullptr;
  }
  return "LoRa continuous RX readback failed";
}

uint16_t radioHeaderCount() {
  uint8_t bytes[2];
  readRegisters(0x14, bytes, 2);  // RegRxHeaderCntValueMsb/Lsb
  return uint16_t(bytes[0] << 8 | bytes[1]);
}

int idleRssi() {
  // Skip samples while a signal is detected or the modem is synchronised.
  if (readRegister(0x18) & 0x03) return 0;
  return LoRa.rssi();
}

ReceiveResult readRadioPacket(uint8_t* payload, RadioReception& reception) {
  const uint8_t irq = readRegister(REG_IRQ_FLAGS);
  if (!(irq & IRQ_RX_DONE)) return ReceiveResult::None;
  reception.receivedUs = esp_timer_get_time();
  reception.length = readRegister(REG_RX_NB_BYTES);
  ReceiveResult result = ReceiveResult::Packet;
  if (irq & IRQ_PAYLOAD_CRC_ERROR) result = ReceiveResult::PayloadCrc;
  else if (LORA_EXPLICIT_HEADER && LORA_CRC_ENABLED && !(readRegister(REG_HOP_CHANNEL) & CRC_ON_PAYLOAD))
    result = ReceiveResult::MissingCrc;
  else if (reception.length < PACKET_HEADER_BYTES || reception.length > MAX_PACKET_BYTES)
    result = ReceiveResult::BadLength;
  if (result == ReceiveResult::Packet) {
    reception.snr = LoRa.packetSnr();
    reception.rssi = LoRa.packetRssi() + (reception.snr < 0 ? reception.snr : 0);
    reception.frequencyError = LoRa.packetFrequencyError();
    writeRegister(REG_FIFO_ADDR_PTR, readRegister(REG_FIFO_RX_CURRENT_ADDR));
    readRegisters(REG_FIFO, payload, reception.length);
  }
  // parsePacket() changes RX mode. Read and acknowledge the IRQ/FIFO in place.
  writeRegister(REG_IRQ_FLAGS, irq);
  return result;
}

bool sendRadioPacket(const ModeConfig& mode, const uint8_t* payload, unsigned length,
                     int64_t& startUs, int64_t& endUs) {
  startUs = endUs = esp_timer_get_time();
  const uint64_t timeoutUs = packetAirtimeUs(mode, length) + TX_DONE_MARGIN_MS * 1000ULL;
  if (LoRa.beginPacket(!LORA_EXPLICIT_HEADER) != 1 || LoRa.write(payload, length) != length) {
    LoRa.idle();
    endUs = esp_timer_get_time();
    return false;
  }
  writeRegister(REG_IRQ_FLAGS, IRQ_TX_DONE);
  startUs = esp_timer_get_time();
  if (LoRa.endPacket(true) == 1) {
    do {
      if (readRegister(REG_IRQ_FLAGS) & IRQ_TX_DONE) {
        endUs = esp_timer_get_time();
        writeRegister(REG_IRQ_FLAGS, IRQ_TX_DONE);
        return true;
      }
      vTaskDelay(1);
      endUs = esp_timer_get_time();
    } while (uint64_t(endUs - startUs) < timeoutUs);
    // Check once more at the deadline in case the task was preempted.
    if (readRegister(REG_IRQ_FLAGS) & IRQ_TX_DONE) {
      writeRegister(REG_IRQ_FLAGS, IRQ_TX_DONE);
      return true;
    }
  }
  LoRa.idle();
  endUs = esp_timer_get_time();
  return false;
}
