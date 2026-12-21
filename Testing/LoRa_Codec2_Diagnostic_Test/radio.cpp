#include "config.h"
#include "diagnostics.h"
#include "packet_checks.h"

#include <Arduino.h>
#include <LoRa.h>
#include <SPI.h>
#include <atomic>
#include <bitset>
#include <esp_attr.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <inttypes.h>

namespace {
// SX127x registers used by the streaming firmware for continuous RX and TX_DONE.
constexpr uint8_t REG_FIFO = 0x00;
constexpr uint8_t REG_FIFO_ADDR_PTR = 0x0D;
constexpr uint8_t REG_FIFO_RX_CURRENT_ADDR = 0x10;
constexpr uint8_t REG_IRQ_FLAGS = 0x12;
constexpr uint8_t REG_RX_NB_BYTES = 0x13;
constexpr uint8_t REG_HOP_CHANNEL = 0x1C;
constexpr uint8_t REG_MODEM_CONFIG_3 = 0x26;
constexpr uint8_t IRQ_TX_DONE = 0x08;
constexpr uint8_t IRQ_PAYLOAD_CRC_ERROR = 0x20;
constexpr uint8_t IRQ_RX_DONE = 0x40;
constexpr uint8_t CRC_ON_PAYLOAD = 0x40;
constexpr uint8_t LDO_BIT = 0x08;
constexpr uint64_t XTAL_HZ = 32000000;
constexpr uint64_t TX_MARGIN_US = 100000;
constexpr unsigned RX_QUEUE_SLOTS = 24;
constexpr unsigned TRACKED_SLOTS = MODE == LORA_STREAM_INSPECT_RX ? STREAM_PACKET_COUNT : TEST_PACKET_COUNT;
constexpr unsigned RECENT_IDS = 8;
const SPISettings SPI_SETTINGS(8000000, MSBFIRST, SPI_MODE0);

constexpr unsigned bandwidthDivisor() {
  constexpr long bands[] = {7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000, 500000};
  constexpr unsigned divisors[] = {4096, 3072, 2048, 1536, 1024, 768, 512, 256, 128, 64};
  for (unsigned i = 0; i < sizeof(bands) / sizeof(bands[0]); ++i) {
    if (bands[i] == LORA_BW) return divisors[i];
  }
  return 0;
}

constexpr uint64_t SYMBOL_CLOCKS = (1ULL << LORA_SF) * bandwidthDivisor();
constexpr bool LDO_ENABLED =
    LORA_LDO == LdoMode::On || (LORA_LDO == LdoMode::Auto && SYMBOL_CLOCKS * 1000 > 16 * XTAL_HZ);
static_assert(LORA_SF >= 7 && LORA_SF <= 12, "These diagnostics use explicit LoRa headers");
static_assert(bandwidthDivisor() != 0);
static_assert(LORA_CR >= 5 && LORA_CR <= 8 && LORA_TX_POWER >= 2 && LORA_TX_POWER <= 20);
static_assert(LORA_FREQUENCY >= 410000000L && LORA_FREQUENCY <= 525000000L);
static_assert(LORA_PREAMBLE_LENGTH >= 6 && LORA_PREAMBLE_LENGTH <= 65535 &&
              LORA_SYNC_WORD >= 0 && LORA_SYNC_WORD <= 255);

constexpr uint64_t airtimeUs(unsigned bytes) {
  const int numerator = 8 * int(bytes) - 4 * LORA_SF + 28 + (LORA_CRC_ENABLED ? 16 : 0);
  const int denominator = 4 * (LORA_SF - (LDO_ENABLED ? 2 : 0));
  const int groups = numerator > 0 ? (numerator + denominator - 1) / denominator : 0;
  const uint64_t quarterSymbols = 4ULL * (LORA_PREAMBLE_LENGTH + 8 + groups * LORA_CR) + 17;
  constexpr uint64_t clock = 4 * XTAL_HZ;
  return (quarterSymbols * SYMBOL_CLOCKS * 1000000 + clock - 1) / clock;
}

struct Reception {
  int64_t receivedUs;
  int rssi;
  float snr;
  unsigned length;
  bool crcPresent;
  bool crcError;
  uint8_t bytes[LORA_PAYLOAD_LIMIT];
};

struct Totals {
  unsigned inspected;
  unsigned valid;
  unsigned invalid;
  unsigned unique;
  unsigned duplicates;
  unsigned late;
  unsigned integrityFailures;
  unsigned missingClosed;
  unsigned expectedClosed;
  unsigned zeroPackets;
  unsigned repeatedPackets;
  unsigned paddingFrames;
};

struct Sequence {
  std::bitset<TRACKED_SLOTS> seen;
  uint16_t id;
  bool known;
  bool open;
  unsigned highest;
  unsigned unique;
  int64_t lastUs;
};

QueueHandle_t receivedPackets;
std::atomic<unsigned> queueDrops{0};
unsigned reportedQueueDrops;
Totals totals{};
Sequence sequence{};
uint16_t closedIds[RECENT_IDS];
unsigned closedCount;
unsigned closedCursor;
uint16_t txBurst;

void readRegisters(uint8_t address, uint8_t* output, unsigned length) {
  SPI.beginTransaction(SPI_SETTINGS);
  digitalWrite(LORA_NSS, LOW);
  SPI.transfer(address);
  for (unsigned i = 0; i < length; ++i) output[i] = SPI.transfer(0);
  digitalWrite(LORA_NSS, HIGH);
  SPI.endTransaction();
}

uint8_t readRegister(uint8_t address) {
  uint8_t value;
  readRegisters(address, &value, 1);
  return value;
}

void writeRegister(uint8_t address, uint8_t value) {
  SPI.beginTransaction(SPI_SETTINGS);
  digitalWrite(LORA_NSS, LOW);
  SPI.transfer(address | 0x80);
  SPI.transfer(value);
  digitalWrite(LORA_NSS, HIGH);
  SPI.endTransaction();
}

bool configureRadio() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  pinMode(LORA_DIO0, INPUT);
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQUENCY)) return false;

  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setTxPower(LORA_TX_POWER, PA_OUTPUT_PA_BOOST_PIN);
  LoRa.setPreambleLength(LORA_PREAMBLE_LENGTH);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  if (LORA_CRC_ENABLED) LoRa.enableCrc();
  else LoRa.disableCrc();
  const uint8_t config = readRegister(REG_MODEM_CONFIG_3);
  writeRegister(REG_MODEM_CONFIG_3, LDO_ENABLED ? config | LDO_BIT : config & ~LDO_BIT);
  writeRegister(REG_IRQ_FLAGS, 0xFF);
  return true;
}

bool readReception(Reception& packet) {
  const uint8_t irq = readRegister(REG_IRQ_FLAGS);
  if (!(irq & IRQ_RX_DONE)) return false;

  packet.receivedUs = esp_timer_get_time();
  packet.length = readRegister(REG_RX_NB_BYTES);
  packet.crcError = (irq & IRQ_PAYLOAD_CRC_ERROR) != 0;
  packet.crcPresent = (readRegister(REG_HOP_CHANNEL) & CRC_ON_PAYLOAD) != 0;
  packet.rssi = LoRa.packetRssi();
  packet.snr = LoRa.packetSnr();
  // Capture even malformed payloads and CRC-error bytes for diagnostics.
  writeRegister(REG_FIFO_ADDR_PTR, readRegister(REG_FIFO_RX_CURRENT_ADDR));
  readRegisters(REG_FIFO, packet.bytes, packet.length);
  writeRegister(REG_IRQ_FLAGS, irq);
  return true;
}

void IRAM_ATTR onRxDone(void* task) {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(task), &woken);
  if (woken) portYIELD_FROM_ISR();
}

void receptionTask(void*) {
  attachInterruptArg(digitalPinToInterrupt(LORA_DIO0), onRxDone, xTaskGetCurrentTaskHandle(), RISING);
  LoRa.receive(0); // Always continuous, explicit header.
  Reception packet{};
  for (;;) {
    if (readReception(packet) && xQueueSend(receivedPackets, &packet, 0) != pdPASS) {
      queueDrops.fetch_add(1);
    }
    // The periodic poll also covers a missed DIO0 edge.
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
  }
}

bool sendPacket(const uint8_t* bytes, unsigned length, int64_t& startUs, int64_t& endUs) {
  startUs = esp_timer_get_time();
  if (LoRa.beginPacket(false) == 1 && LoRa.write(bytes, length) == length) {
    writeRegister(REG_IRQ_FLAGS, IRQ_TX_DONE);
    if (LoRa.endPacket(true) == 1) {
      const int64_t deadline = startUs + airtimeUs(length) + TX_MARGIN_US;
      for (;;) {
        const bool done = (readRegister(REG_IRQ_FLAGS) & IRQ_TX_DONE) != 0;
        endUs = esp_timer_get_time();
        if (done) {
          writeRegister(REG_IRQ_FLAGS, IRQ_TX_DONE);
          return true;
        }
        if (endUs >= deadline) break;
        delay(1);
      }
    }
  }
  LoRa.idle();
  endUs = esp_timer_get_time();
  return false;
}

void printHex(const char* field, const uint8_t* bytes, unsigned length) {
  constexpr char DIGITS[] = "0123456789ABCDEF";
  char hex[LORA_PAYLOAD_LIMIT * 2 + 1];
  for (unsigned i = 0; i < length; ++i) {
    hex[i * 2] = DIGITS[bytes[i] >> 4];
    hex[i * 2 + 1] = DIGITS[bytes[i] & 0x0F];
  }
  hex[length * 2] = '\0';
  Serial.printf("%s=%s\n", field, hex);
}

void transmitBurst() {
  const uint16_t burst = ++txBurst;
  int64_t previousStartUs = 0;
  unsigned sent = 0;
  for (unsigned slot = 1; slot <= TEST_PACKET_COUNT; ++slot) {
    while (slot > 1 && esp_timer_get_time() - previousStartUs < int64_t(TEST_PACKET_INTERVAL_MS) * 1000) {
      delay(1);
    }
    uint8_t packet[TEST_PACKET_BYTES];
    buildTestPacket(packet, burst, uint16_t(slot));
    int64_t startUs, endUs;
    const bool ok = sendPacket(packet, sizeof(packet), startUs, endUs);
    if (ok) ++sent;
    previousStartUs = startUs;
    Serial.printf("TX burst=%04X seq=%u packet_bytes=%u data_bytes=%u crc32=%08" PRIX32
                  " start_us=%" PRId64 " done_us=%" PRId64 " duration_us=%" PRId64 " result=%s\n",
                  unsigned(burst), slot, TEST_PACKET_BYTES, TEST_PAYLOAD_BYTES,
                  readLe32(packet + sizeof(packet) - CRC32_BYTES), startUs, endUs, endUs - startUs,
                  ok ? "TX_DONE" : "failed");
    printHex("data_hex", packet + TEST_HEADER_BYTES, TEST_PAYLOAD_BYTES);
    printHex("packet_hex", packet, sizeof(packet));
  }
  Serial.printf("TX burst=%04X completed=%u/%u\n", unsigned(burst), sent, TEST_PACKET_COUNT);
}

bool wasClosed(uint16_t id) {
  for (unsigned i = 0; i < closedCount; ++i) if (closedIds[i] == id) return true;
  return false;
}

void printTotals() {
  const unsigned drops = queueDrops.load();
  const unsigned missing = totals.missingClosed + (sequence.open ? sequence.highest - sequence.unique : 0);
  const unsigned expected = totals.expectedClosed + (sequence.open ? TRACKED_SLOTS : 0);
  const double pdr = expected ? 100.0 * totals.unique / expected : 0;
  Serial.printf("TOTAL rx=%u inspected=%u valid=%u invalid=%u unique=%u missing=%u duplicate=%u late=%u "
                "integrity_failures=%u queue_drops=%u expected=%u pdr_pct=",
                totals.inspected + drops, totals.inspected, totals.valid, totals.invalid, totals.unique,
                missing, totals.duplicates, totals.late, totals.integrityFailures, drops, expected);
  if (expected) Serial.printf("%.1f", pdr);
  else Serial.print("NA");
  if constexpr (MODE == LORA_STREAM_INSPECT_RX) {
    Serial.printf(" zero_packets=%u repeated_packets=%u padding_frames=%u",
                  totals.zeroPackets, totals.repeatedPackets, totals.paddingFrames);
  }
  Serial.println();
}

void closeSequence(const char* reason) {
  if (!sequence.open) return;
  sequence.open = false;
  const unsigned missing = TRACKED_SLOTS - sequence.unique;
  totals.missingClosed += missing;
  totals.expectedClosed += TRACKED_SLOTS;
  closedIds[closedCursor] = sequence.id;
  closedCursor = (closedCursor + 1) % RECENT_IDS;
  if (closedCount < RECENT_IDS) ++closedCount;
  Serial.printf("CLOSED id=%04X reason=%s unique=%u expected=%u missing=%u",
                unsigned(sequence.id), reason, sequence.unique, TRACKED_SLOTS, missing);
  if (sequence.highest < TRACKED_SLOTS) Serial.printf(" missing_tail_slots=%u-%u", sequence.highest + 1, TRACKED_SLOTS);
  Serial.println();
}

void observeSlot(uint16_t id, unsigned slot, bool last, int64_t receivedUs) {
  if (!sequence.known || sequence.id != id) {
    if (wasClosed(id)) {
      ++totals.late;
      Serial.printf("LATE id=%04X slot=%u previously_closed\n", unsigned(id), slot);
      return;
    }
    closeSequence("new_id");
    sequence = {};
    sequence.known = sequence.open = true;
    sequence.id = id;
  }
  if (sequence.seen[slot - 1]) {
    ++totals.duplicates;
    Serial.printf("DUPLICATE id=%04X slot=%u\n", unsigned(id), slot);
    return;
  }
  if (!sequence.open) {
    ++totals.late;
    Serial.printf("LATE id=%04X slot=%u previously_closed\n", unsigned(id), slot);
    return;
  }

  sequence.seen[slot - 1] = true;
  ++sequence.unique;
  ++totals.unique;
  if (slot > sequence.highest + 1) {
    Serial.printf("GAP id=%04X missing_slots=%u-%u\n", unsigned(id), sequence.highest + 1, slot - 1);
  } else if (slot < sequence.highest) {
    Serial.printf("BACKFILL id=%04X slot=%u\n", unsigned(id), slot);
  }
  sequence.highest = max(sequence.highest, slot);
  sequence.lastUs = receivedUs;
  if (last) closeSequence("last_packet");
}

void checkReceptionTimeout() {
  if (!sequence.open) return;
  constexpr unsigned intervalMs = MODE == LORA_STREAM_INSPECT_RX ?
      STREAM_FRAMES_PER_PACKET * STREAM_FRAME_MS : TEST_PACKET_INTERVAL_MS;
  constexpr unsigned fullBytes = MODE == LORA_STREAM_INSPECT_RX ? STREAM_FULL_PACKET_BYTES : TEST_PACKET_BYTES;
  // Allow time for all outstanding slots, including consecutive losses at high SF.
  constexpr uint64_t SLOT_BUDGET_US = intervalMs * 1000ULL + airtimeUs(fullBytes) + TX_MARGIN_US;
  const uint64_t timeoutUs = (TRACKED_SLOTS - sequence.highest) * SLOT_BUDGET_US + 250000;
  if (uint64_t(esp_timer_get_time() - sequence.lastUs) >= timeoutUs) {
    closeSequence("timeout");
    printTotals();
  }
}

void inspectTest(const Reception& rx, bool badHardwareCrc) {
  const TestPacket packet = inspectTestPacket(rx.bytes, rx.length);
  if (packet.hasHeader) {
    Serial.printf("TEST burst=%04X seq=%u pattern_match=%s\n", unsigned(packet.burst),
                  unsigned(packet.sequence), packet.patternMatches ? "yes" : "no");
  }
  if (packet.hasCrc) {
    Serial.printf("CRC32 received=%08" PRIX32 " calculated=%08" PRIX32 " match=%s\n",
                  packet.receivedCrc, packet.calculatedCrc,
                  packet.receivedCrc == packet.calculatedCrc ? "yes" : "no");
    printHex("data_hex", rx.bytes + TEST_HEADER_BYTES, rx.length - TEST_HEADER_BYTES - CRC32_BYTES);
  }
  if (badHardwareCrc || packet.error) {
    ++totals.invalid;
    if (badHardwareCrc || (packet.hasCrc && packet.receivedCrc != packet.calculatedCrc) ||
        (rx.length == TEST_PACKET_BYTES && !packet.patternMatches)) ++totals.integrityFailures;
    if (packet.error) Serial.printf("REJECT test reason=%s\n", packet.error);
    return;
  }

  ++totals.valid;
  observeSlot(packet.burst, packet.sequence, packet.sequence == TEST_PACKET_COUNT, rx.receivedUs);
}

void inspectStream(const Reception& rx, bool badHardwareCrc) {
  const StreamPacket packet = inspectStreamPacket(rx.bytes, rx.length);
  if (packet.hasHeader) {
    Serial.printf("STREAM session=%04X slot=%u first_frame=%u flags=0x%02X type=%s codec=700C "
                  "frames=%u payload_bytes=%u expected_payload_bytes=%u%s\n",
                  unsigned(packet.session), packet.packetSlot, unsigned(packet.firstFrame),
                  unsigned(packet.flags), packet.flags & ~(STREAM_START | STREAM_END) ? "unknown" : "audio",
                  unsigned(packet.frames), rx.length - STREAM_HEADER_BYTES, packet.expectedPayload,
                  packet.shortPacket ? " short_slot_possible_aborted_capture" : "");
  }
  if (badHardwareCrc || packet.error) {
    ++totals.invalid;
    if (badHardwareCrc) ++totals.integrityFailures;
    if (packet.error) Serial.printf("REJECT stream reason=%s\n", packet.error);
    return;
  }

  const StreamContent content = inspectStreamContent(rx.bytes + STREAM_HEADER_BYTES, packet.frames);
  Serial.printf("AUDIO content=%s frames_with_nonzero_padding=%u\n", content.kind, content.nonzeroPaddingFrames);
  if (strcmp(content.kind, "all_zero") == 0) ++totals.zeroPackets;
  if (strcmp(content.kind, "repeated_identical_frames") == 0) ++totals.repeatedPackets;
  totals.paddingFrames += content.nonzeroPaddingFrames;
  ++totals.valid;
  observeSlot(packet.session, packet.packetSlot, (packet.flags & STREAM_END) != 0, rx.receivedUs);
}

void printReception(const Reception& rx) {
  ++totals.inspected;
  Serial.printf("RX rx_us=%" PRId64 " packet_bytes=%u rssi_dbm=%d snr_db=%.2f hw_crc=%s\n",
                rx.receivedUs, rx.length, rx.rssi, rx.snr,
                rx.crcError ? "error" : rx.crcPresent ? "ok" : "absent");
  printHex("packet_hex", rx.bytes, rx.length);

  const bool badHardwareCrc = rx.crcError || (LORA_CRC_ENABLED && !rx.crcPresent);
  if (badHardwareCrc) Serial.printf("REJECT radio reason=%s\n", rx.crcError ? "hardware CRC mismatch" : "hardware CRC absent");
  if constexpr (MODE == LORA_STREAM_INSPECT_RX) inspectStream(rx, badHardwareCrc);
  else inspectTest(rx, badHardwareCrc);
  printTotals();
}
}  // namespace

bool setupRadio() {
  if (!configureRadio()) {
    Serial.println("# LoRa initialization failed. Check SPI, reset and module power.");
    return false;
  }
  Serial.printf("# frequency_hz=%ld bw_hz=%ld sf=%d cr=4/%d power_dbm=%d preamble=%ld "
                "sync=0x%02X crc=%s ldo=%s header=explicit\n",
                LORA_FREQUENCY, LORA_BW, LORA_SF, LORA_CR, LORA_TX_POWER, LORA_PREAMBLE_LENGTH,
                unsigned(LORA_SYNC_WORD), LORA_CRC_ENABLED ? "on" : "off", LDO_ENABLED ? "on" : "off");
  if constexpr (MODE == LORA_TEST_TX) {
    txBurst = uint16_t(esp_random());
    Serial.printf("# LORA_TEST_TX armed. Press Button 1 for %u packets of %u bytes.\n", TEST_PACKET_COUNT, TEST_PACKET_BYTES);
  } else {
    receivedPackets = xQueueCreate(RX_QUEUE_SLOTS, sizeof(Reception));
    if (!receivedPackets || xTaskCreatePinnedToCore(receptionTask, "lora_rx", 4096, nullptr, 4, nullptr, 0) != pdPASS) {
      Serial.println("# Radio receive queue or task allocation failed");
      return false;
    }
    if constexpr (MODE == LORA_STREAM_INSPECT_RX) {
      Serial.printf("# LORA_STREAM_INSPECT_RX listening, codec=700C frames_per_packet=%u session_frames=%u\n",
                    STREAM_FRAMES_PER_PACKET, STREAM_SESSION_FRAMES);
    } else {
      Serial.printf("# LORA_TEST_RX listening, test_packets_per_burst=%u test_packet_bytes=%u\n",
                    TEST_PACKET_COUNT, TEST_PACKET_BYTES);
    }
  }
  return true;
}

void serviceRadio(bool pressed) {
  if constexpr (MODE == LORA_TEST_TX) {
    if (pressed) transmitBurst();
  } else {
    Reception rx;
    if (xQueueReceive(receivedPackets, &rx, 0) == pdPASS) printReception(rx);
    else checkReceptionTimeout();
    const unsigned dropped = queueDrops.load();
    if (dropped != reportedQueueDrops) {
      reportedQueueDrops = dropped;
      Serial.printf("# RX queue overflow, cumulative queue_drops=%u\n", dropped);
      printTotals();
    }
  }
}

