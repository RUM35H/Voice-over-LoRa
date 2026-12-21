#pragma once

#include <stddef.h>
#include <stdint.h>

enum class TestMode { Direct, Codec2 };
constexpr TestMode DEFAULT_MODE = TestMode::Direct;  // Button 2 switches modes while idle.
constexpr uint32_t RECORD_DURATION_MS = 3000;
constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;
constexpr bool EXPORT_DIRECT_PCM = true;  // Send the Direct PCM buffer over USB after playback.

constexpr int BUTTON1 = 17;
constexpr int BUTTON2 = 16;
constexpr int OLED_SDA = 21;
constexpr int OLED_SCL = 22;
constexpr int OLED_WIDTH = 128;
constexpr int OLED_HEIGHT = 64;
constexpr uint8_t OLED_ADDRESS = 0x3C;

constexpr int MIC_ADC_PIN = 34;
constexpr unsigned ADC_SAMPLE_RATE = 24000;
constexpr unsigned ADC_RESOLUTION = 12;
constexpr float MIC_DIGITAL_GAIN = 1.0f;
constexpr float MIC_DC_CUTOFF_HZ = 45.0f;
constexpr float MIC_LOWPASS_HZ = 2800.0f;
constexpr size_t MIC_FILTER_TAPS = 63;
constexpr unsigned ADC_DMA_CHUNK_MS = 10;
constexpr size_t ADC_DMA_POOL_CHUNKS = 12;
constexpr unsigned ADC_READ_TIMEOUT_MS = 100;

constexpr int I2S_BCLK_PIN = 25;
constexpr int I2S_LRC_PIN = 33;
constexpr int I2S_DOUT_PIN = 32;
constexpr float SPEAKER_VOLUME = 0.25f;
constexpr unsigned I2S_BLOCK_MS = 10;
constexpr unsigned I2S_DMA_BUFFERS = 3;
constexpr unsigned I2S_WRITE_TIMEOUT_MS = 100;

// Codec2 700C geometry at 8 kHz. Both modes share the same PCM buffer.
constexpr unsigned AUDIO_SAMPLE_RATE = 8000;
constexpr unsigned PCM_FRAME_SAMPLES = 320;
constexpr unsigned CODEC_FRAME_BITS = 28;
constexpr unsigned CODEC_FRAME_BYTES = (CODEC_FRAME_BITS + 7) / 8;
constexpr unsigned FRAME_DURATION_MS = PCM_FRAME_SAMPLES * 1000 / AUDIO_SAMPLE_RATE;
constexpr size_t SESSION_FRAMES = RECORD_DURATION_MS / FRAME_DURATION_MS;
constexpr size_t SESSION_PCM_SAMPLES = SESSION_FRAMES * PCM_FRAME_SAMPLES;
constexpr unsigned DECIMATION = ADC_SAMPLE_RATE / AUDIO_SAMPLE_RATE;
constexpr unsigned I2S_BLOCK_SAMPLES = I2S_BLOCK_MS * AUDIO_SAMPLE_RATE / 1000;

static_assert(RECORD_DURATION_MS > 0 && RECORD_DURATION_MS % FRAME_DURATION_MS == 0,
              "Use a recording duration that is a positive multiple of 40 ms");
static_assert(ADC_SAMPLE_RATE >= 20000 && ADC_SAMPLE_RATE <= 2000000 &&
              ADC_SAMPLE_RATE % AUDIO_SAMPLE_RATE == 0 && ADC_RESOLUTION == 12);
static_assert(ADC_DMA_CHUNK_MS > 0 && ADC_DMA_POOL_CHUNKS > 1);
static_assert(MIC_FILTER_TAPS >= 3 && MIC_FILTER_TAPS % 2 == 1 &&
              MIC_LOWPASS_HZ > 0 && MIC_LOWPASS_HZ < AUDIO_SAMPLE_RATE / 2 && MIC_DC_CUTOFF_HZ > 0);
static_assert(MIC_DIGITAL_GAIN >= 0 && SPEAKER_VOLUME >= 0 && SPEAKER_VOLUME <= 1);
static_assert(I2S_BLOCK_SAMPLES > 0 && PCM_FRAME_SAMPLES % I2S_BLOCK_SAMPLES == 0 && I2S_DMA_BUFFERS >= 2);
