#pragma once

#include "config.h"
#include "wire_format.h"

#include <string.h>

constexpr unsigned TEST_PACKET_BYTES = TEST_HEADER_BYTES + TEST_PAYLOAD_BYTES + CRC32_BYTES;
constexpr unsigned STREAM_PACKET_COUNT =
    (STREAM_SESSION_FRAMES + STREAM_FRAMES_PER_PACKET - 1) / STREAM_FRAMES_PER_PACKET;
constexpr unsigned STREAM_FULL_PACKET_BYTES =
    STREAM_HEADER_BYTES + STREAM_FRAMES_PER_PACKET * STREAM_FRAME_BYTES;
static_assert(TEST_PACKET_COUNT > 0 && TEST_PACKET_COUNT <= UINT16_MAX);
static_assert(TEST_PAYLOAD_BYTES > 0 && TEST_PACKET_BYTES <= LORA_PAYLOAD_LIMIT);
static_assert(STREAM_FRAMES_PER_PACKET > 0 && STREAM_FULL_PACKET_BYTES <= LORA_PAYLOAD_LIMIT);
static_assert(STREAM_SESSION_FRAMES > 0 && STREAM_SESSION_FRAMES <= UINT16_MAX);
static_assert(STREAM_FRAME_BYTES == 4 && STREAM_FRAME_MS == 40, "Inspector format is Codec2 700C");

struct TestPacket {
  uint16_t burst;
  uint16_t sequence;
  uint32_t receivedCrc;
  uint32_t calculatedCrc;
  bool hasHeader;
  bool hasCrc;
  bool patternMatches;
  const char* error;
};

inline void buildTestPacket(uint8_t* bytes, uint16_t burst, uint16_t sequence) {
  bytes[0] = TEST_MAGIC[0];
  bytes[1] = TEST_MAGIC[1];
  writeBe16(bytes + 2, burst);
  writeBe16(bytes + 4, sequence);
  for (unsigned i = 0; i < TEST_PAYLOAD_BYTES; ++i) {
    bytes[TEST_HEADER_BYTES + i] = testPayloadByte(sequence, i);
  }
  writeLe32(bytes + TEST_PACKET_BYTES - CRC32_BYTES, crc32(bytes, TEST_PACKET_BYTES - CRC32_BYTES));
}

inline TestPacket inspectTestPacket(const uint8_t* bytes, unsigned length) {
  TestPacket packet{};
  packet.hasHeader = length >= TEST_HEADER_BYTES;
  packet.hasCrc = length >= TEST_HEADER_BYTES + CRC32_BYTES;
  if (packet.hasHeader) {
    packet.burst = readBe16(bytes + 2);
    packet.sequence = readBe16(bytes + 4);
  }
  if (packet.hasCrc) {
    packet.receivedCrc = readLe32(bytes + length - CRC32_BYTES);
    packet.calculatedCrc = crc32(bytes, length - CRC32_BYTES);
  }
  const bool correctLength = length == TEST_PACKET_BYTES;
  packet.patternMatches = correctLength;
  if (correctLength) {
    for (unsigned i = 0; i < TEST_PAYLOAD_BYTES; ++i) {
      if (bytes[TEST_HEADER_BYTES + i] != testPayloadByte(packet.sequence, i)) packet.patternMatches = false;
    }
  }

  if (!packet.hasHeader) packet.error = "short test header";
  else if (bytes[0] != TEST_MAGIC[0] || bytes[1] != TEST_MAGIC[1]) packet.error = "unexpected test magic";
  else if (!correctLength) packet.error = "unexpected test length";
  else if (packet.sequence == 0 || packet.sequence > TEST_PACKET_COUNT) packet.error = "sequence out of range";
  else if (packet.receivedCrc != packet.calculatedCrc) packet.error = "application CRC32 mismatch";
  else if (!packet.patternMatches) packet.error = "deterministic payload mismatch";
  return packet;
}

struct StreamPacket {
  uint16_t session;
  uint16_t firstFrame;
  uint8_t frames;
  uint8_t flags;
  unsigned expectedPayload;
  unsigned packetSlot;  // 1-based, derived from the first frame index
  bool hasHeader;
  bool shortPacket;
  const char* error;
};

inline StreamPacket inspectStreamPacket(const uint8_t* bytes, unsigned length) {
  StreamPacket packet{};
  if (length < STREAM_HEADER_BYTES) {
    packet.error = "short stream header";
    return packet;
  }
  packet.hasHeader = true;
  packet.session = readBe16(bytes);
  packet.firstFrame = readBe16(bytes + 2);
  packet.frames = bytes[4];
  packet.flags = bytes[5];
  packet.expectedPayload = packet.frames * STREAM_FRAME_BYTES;
  packet.packetSlot = packet.firstFrame / STREAM_FRAMES_PER_PACKET + 1;

  if (packet.flags & ~(STREAM_START | STREAM_END)) packet.error = "reserved flags set";
  else if (packet.firstFrame >= STREAM_SESSION_FRAMES) packet.error = "first frame out of range";
  else if (packet.firstFrame % STREAM_FRAMES_PER_PACKET != 0) packet.error = "first frame is off the packet boundary";
  else if (packet.frames == 0) packet.error = "zero frame count";
  else if (packet.frames > STREAM_FRAMES_PER_PACKET ||
           unsigned(packet.firstFrame) + packet.frames > STREAM_SESSION_FRAMES) packet.error = "frame count exceeds slot";
  else if (length != STREAM_HEADER_BYTES + packet.expectedPayload) packet.error = "payload length disagrees with frame count";
  else if (bool(packet.flags & STREAM_START) != (packet.firstFrame == 0)) packet.error = "start flag disagrees with frame index";
  else if (bool(packet.flags & STREAM_END) != (unsigned(packet.firstFrame) + packet.frames == STREAM_SESSION_FRAMES)) {
    packet.error = "end flag disagrees with session length";
  }
  packet.shortPacket = !packet.error && packet.frames < STREAM_FRAMES_PER_PACKET && !(packet.flags & STREAM_END);
  return packet;
}

struct StreamContent {
  const char* kind;
  unsigned nonzeroPaddingFrames;
};

inline StreamContent inspectStreamContent(const uint8_t* payload, unsigned frames) {
  bool allZero = true;
  bool allEqual = true;
  unsigned badPadding = 0;
  for (unsigned i = 0; i < frames; ++i) {
    const uint8_t* frame = payload + i * STREAM_FRAME_BYTES;
    for (unsigned byte = 0; byte < STREAM_FRAME_BYTES; ++byte) allZero &= frame[byte] == 0;
    if (i > 0 && memcmp(frame, payload, STREAM_FRAME_BYTES) != 0) allEqual = false;
    // esp32_codec2 700C packs 28 MSB-first bits into four zero-initialized bytes.
    if (frame[3] & 0x0F) ++badPadding;
  }
  const char* kind = allZero ? "all_zero" : frames == 1 ? "single_nonzero_frame" :
                     allEqual ? "repeated_identical_frames" : "varying_frames";
  return {kind, badPadding};
}

