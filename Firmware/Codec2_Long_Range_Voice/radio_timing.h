#pragma once

#include "lora_handler.h"

constexpr unsigned loRaBandwidthCode(const ModeConfig& mode) {
  return mode.bandwidthHz == 125000 ? 7 : 8;
}

constexpr uint8_t loRaModemConfig1(const ModeConfig& mode) {
  return (loRaBandwidthCode(mode) << 4) | ((mode.codingRate - 4) << 1) | (LORA_EXPLICIT_HEADER ? 0 : 1);
}

constexpr uint8_t loRaModemConfig2(const ModeConfig& mode) {
  return (mode.spreadingFactor << 4) | (LORA_CRC_ENABLED ? 0x04 : 0);
}

constexpr bool radioLdoEnabled(const ModeConfig& mode) {
  const bool autoLdo = (1UL << mode.spreadingFactor) * 1000 > 16 * mode.bandwidthHz;
  return LORA_LDO == LdoMode::On || (LORA_LDO == LdoMode::Auto && autoLdo);
}

constexpr uint64_t packetAirtimeUs(const ModeConfig& mode, unsigned payloadBytes) {
  // SX127x airtime formula using quarter-symbols to represent the preamble.
  const int sf = mode.spreadingFactor;
  const int numerator = 8 * int(payloadBytes) - 4 * sf + 28 +
                        (LORA_CRC_ENABLED ? 16 : 0) - (LORA_EXPLICIT_HEADER ? 0 : 20);
  const int denominator = 4 * (sf - (radioLdoEnabled(mode) ? 2 : 0));
  const int groups = numerator > 0 ? (numerator + denominator - 1) / denominator : 0;
  const uint64_t quarterSymbols = 4ULL * (mode.preambleLength + 8 + groups * mode.codingRate) + 17;
  const uint64_t denominatorHz = 4ULL * mode.bandwidthHz;
  return (quarterSymbols * (1ULL << sf) * 1000000 + denominatorHz - 1) / denominatorHz;
}

// The radio may still be waiting for audio when it finishes a packet.
// Predict the remaining pipeline from the last frame that could be ready.
constexpr uint64_t receptionTimeoutUs(const ModeConfig& mode, unsigned nextFrame) {
  uint64_t elapsed = 0;
  const uint64_t previous = packetAirtimeUs(mode, wireBytes(FRAMES_PER_PACKET));
  for (unsigned first = nextFrame; first < SESSION_FRAMES; first += FRAMES_PER_PACKET) {
    const unsigned count = packetFrameCount(first);
    if (!RADIO_DIAGNOSTIC_MODE) {
      const uint64_t capture = uint64_t(first + count - nextFrame) * FRAME_MS * 1000;
      if (capture > previous + elapsed) elapsed = capture - previous;
    }
    elapsed += packetAirtimeUs(mode, wireBytes(count));
  }
  return elapsed + RX_TIMEOUT_MARGIN_MS * 1000ULL;
}
