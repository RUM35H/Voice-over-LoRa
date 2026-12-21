#pragma once

#include "config.h"

constexpr uint8_t PACKET_START = 0x01;
constexpr uint8_t PACKET_END = 0x02;


// The diagnostic flag prevents test data from being played as voice.
constexpr uint8_t PACKET_TEST = 0x04;
struct EncodedFrame {
  uint8_t bytes[4];
};

// 700C is MSB first. Two frames share byte 3, high nibble first.
// Pack in increasing frame order, restarting at the beginning of each packet.
constexpr void packFrame(uint8_t* data, unsigned index, const EncodedFrame& frame) {
  uint8_t* p = data + (index / 2) * 7;
  const auto& b = frame.bytes;
  if ((index & 1) == 0) {
    p[0] = b[0];
    p[1] = b[1];
    p[2] = b[2];
    p[3] = b[3] & 0xf0;
  } else {
    p[3] |= b[0] >> 4;
    for (unsigned j = 0; j < 3; ++j) p[4+j] = uint8_t((b[j] << 4) | (b[j+1] >> 4));
  }
}

constexpr EncodedFrame unpackFrame(const uint8_t* data, unsigned index) {
  const uint8_t* p = data + (index / 2) * 7;
  EncodedFrame f{};
  if ((index & 1) == 0) {
    for (unsigned j = 0; j < 3; ++j) f.bytes[j] = p[j];
    f.bytes[3] = p[3] & 0xf0;
  } else {
    for (unsigned j = 0; j < 3; ++j) f.bytes[j] = uint8_t((p[3+j] << 4) | (p[4+j] >> 4));
    f.bytes[3] = uint8_t(p[6] << 4);
  }
  return f;
}

struct PacketHeader {
  uint16_t session;
  uint16_t firstFrame;
  uint8_t count;
  uint8_t flags;
};

constexpr unsigned packetFrameCount(unsigned firstFrame) {
  const unsigned remaining = SESSION_FRAMES - firstFrame;
  return remaining < FRAMES_PER_PACKET ? remaining : FRAMES_PER_PACKET;
}

constexpr void writePacketHeader(uint8_t* bytes, const PacketHeader& header) {
  bytes[0] = header.session >> 8;
  bytes[1] = header.session & 0xFF;
  bytes[2] = header.firstFrame >> 8;
  bytes[3] = header.firstFrame & 0xFF;
  bytes[4] = header.count;
  bytes[5] = header.flags;
}

constexpr uint8_t packetFlags(unsigned first, unsigned count) {
  return (first == 0 ? PACKET_START : 0) | (first + count == SESSION_FRAMES ? PACKET_END : 0) |
         (RADIO_DIAGNOSTIC_MODE ? PACKET_TEST : 0);
}

constexpr uint8_t testByte(uint16_t id, unsigned first, unsigned offset) {
  return uint8_t(id ^ (id >> 8) ^ (first * 37) ^ (offset * 101));
}

constexpr bool parsePacketHeader(const uint8_t* bytes, unsigned length, PacketHeader& header) {
  if (length < PACKET_HEADER_BYTES) return false;
  header.session = uint16_t((unsigned(bytes[0]) << 8) | bytes[1]);
  header.firstFrame = uint16_t((unsigned(bytes[2]) << 8) | bytes[3]);
  header.count = bytes[4];
  header.flags = bytes[5];
  if (header.firstFrame >= SESSION_FRAMES || header.firstFrame % FRAMES_PER_PACKET != 0 ||
      header.count != packetFrameCount(header.firstFrame) || length != wireBytes(header.count) ||
      header.flags != packetFlags(header.firstFrame, header.count)) return false;
  const unsigned used = PACKET_HEADER_BYTES + packedBytes(header.count);
  if ((header.count & 1) && (bytes[used-1] & 0x0f)) return false;
  for (unsigned i = used; i < length; ++i) if (bytes[i]) return false;
  return true;
}

struct RadioReception {
  int64_t receivedUs;
  float rssi;
  long frequencyError;
  float snr;
  unsigned length;
};

enum class ReceiveResult { None, Packet, PayloadCrc, MissingCrc, BadLength };


uint16_t radioHeaderCount();
int idleRssi();
const char* initializeRadio(const ModeConfig& mode);
const char* startRadioReception(const ModeConfig& mode);
ReceiveResult readRadioPacket(uint8_t* payload, RadioReception& reception);
bool sendRadioPacket(const ModeConfig& mode, const uint8_t* payload, unsigned length, int64_t& startUs, int64_t& endUs);
