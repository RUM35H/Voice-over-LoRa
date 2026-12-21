#pragma once

#include <esp_err.h>
#include <stdint.h>

struct CaptureStats {
  int64_t elapsedUs;
  unsigned pcmSamples;
  unsigned adcClips;
  unsigned pcmClips;
  unsigned adcOverflows;
  esp_err_t error;
};

esp_err_t initializeMicrophone();
CaptureStats captureMicrophone(int16_t* pcm);
esp_err_t initializeSpeaker();
esp_err_t playSpeaker(const int16_t* pcm);
