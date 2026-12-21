#pragma once

#include "audio.h"

enum class StreamState { Idle, Recording, Draining, Complete, Listening, Receiving, Playing, Incomplete, Timeout };

struct StreamStatus {
  StreamState state;
  unsigned packets;
  unsigned encodedQueued;
  unsigned modeIndex;
  bool modePending;
  bool modeFailed;
  bool radioReady;
  bool busy;
  bool recordLed;
  bool radioLed;
  unsigned frames, missingFrames, crcErrors, headers, rxDone;
  float rssi, snr;
  int frequencyError, channelRssi;
  unsigned elapsedMs;
};

struct StartupStatus {
  const char* problem;
  esp_err_t driverError;
};

StartupStatus initializeStreaming();
void serviceStatistics();
void printLogHeader();
void requestRecording();
void requestNextMode();
StreamStatus streamingStatus();
