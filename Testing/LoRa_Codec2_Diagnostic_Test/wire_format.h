#pragma once

#include <stddef.h>
#include <stdint.h>

constexpr uint8_t MIC_MARKER[] = {'M', 'I', 'C', 'P', 'C', 'M', '1', '\n'};
constexpr unsigned MIC_HEADER_BYTES = 32;
constexpr unsigned LORA_PAYLOAD_LIMIT = 255;
constexpr unsigned TEST_HEADER_BYTES = 6;
constexpr unsigned CRC32_BYTES = 4;
constexpr unsigned STREAM_HEADER_BYTES = 6;
constexpr uint8_t TEST_MAGIC[] = {'L', 'D'};
constexpr uint8_t STREAM_START = 0x01;
constexpr uint8_t STREAM_END = 0x02;

constexpr uint16_t readBe16(const uint8_t* bytes) {
  return uint16_t((unsigned(bytes[0]) << 8) | bytes[1]);
}

constexpr void writeBe16(uint8_t* bytes, uint16_t value) {
  bytes[0] = uint8_t(value >> 8);
  bytes[1] = uint8_t(value);
}

constexpr uint32_t readLe32(const uint8_t* bytes) {
  return uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
         (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
}

constexpr void writeLe32(uint8_t* bytes, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) bytes[i] = uint8_t(value >> (8 * i));
}

constexpr void writeLe64(uint8_t* bytes, uint64_t value) {
  writeLe32(bytes, uint32_t(value));
  writeLe32(bytes + 4, uint32_t(value >> 32));
}

// CRC-32/ISO-HDLC, equivalent to zlib.crc32(data).
constexpr uint32_t crc32(const uint8_t* bytes, size_t length) {
  uint32_t crc = UINT32_MAX;
  for (size_t i = 0; i < length; ++i) {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320U : 0U);
    }
  }
  return crc ^ UINT32_MAX;
}

constexpr uint8_t testPayloadByte(unsigned sequence, unsigned index) {
  return uint8_t(0x35 + sequence * 17 + index * 29);
}

