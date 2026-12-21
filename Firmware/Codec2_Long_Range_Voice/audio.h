#pragma once

#include "config.h"

#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

struct PcmFrame {
  int16_t samples[MAX_PCM_FRAME_SAMPLES];
};

struct AcquisitionItem {
  PcmFrame pcm;
  bool last;
};

struct CaptureStats {
  int64_t startUs;
  int64_t stopUs;
  uint32_t pcmSamples;
  uint32_t adcOverflows;
  esp_err_t error;
};

esp_err_t initializeMicrophone();
void captureMicrophone(QueueHandle_t pcmQueue, CaptureStats& stats, unsigned frameSamples);
esp_err_t initializeSpeaker();
bool writeSpeakerBlock(const int16_t* mono);
uint32_t speakerDmaOverflows();
