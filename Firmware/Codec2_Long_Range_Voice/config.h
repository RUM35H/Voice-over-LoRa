#pragma once

#include <codec2.h>
#include <stddef.h>
#include <stdint.h>

enum class DeviceMode { Tx, Rx };
constexpr DeviceMode DEVICE_MODE = DeviceMode::Tx;

// Experiment settings. Match both boards except for DEVICE_MODE.
constexpr uint32_t RECORDING_DURATION_MS = 3000;
constexpr unsigned FRAMES_PER_PACKET = 25;
constexpr unsigned START_MODE = 7;  // Zero-based. OLED 8 = SF12, 250 kHz, 4/6.
constexpr bool INSERT_SILENCE_FOR_LOST_FRAMES = true;
constexpr bool RADIO_DIAGNOSTIC_MODE = false;
constexpr unsigned DIAGNOSTIC_PACKETS = 20;
constexpr bool ENABLE_CSV_LOGGING = true;
constexpr bool ENABLE_PACKET_LOGGING = false;
constexpr uint32_t RX_TIMEOUT_MARGIN_MS = 250;
constexpr uint32_t RADIO_REPORT_MS = 5000;

constexpr long LORA_FREQUENCY = 433000000;
constexpr int LORA_TX_POWER = 17;         // dBm on the standard PA_BOOST range
constexpr long LORA_PREAMBLE_LENGTH = 16;  // Shared by all presets.
constexpr int LORA_SYNC_WORD = 0x12;
constexpr bool LORA_CRC_ENABLED = true;
constexpr bool LORA_EXPLICIT_HEADER = true;
enum class LdoMode { Auto, On, Off };
constexpr LdoMode LORA_LDO = LdoMode::Auto;

struct ModeConfig {
  unsigned spreadingFactor;
  uint32_t bandwidthHz;
  unsigned codingRate;  // Denominator of 4/5 or 4/6
  long preambleLength = LORA_PREAMBLE_LENGTH;  // Optional fourth entry in MODES
};

// All presets inherit 16 symbols. For a single override use e.g. {12, 250000, 6, 24}.
constexpr ModeConfig MODES[] = {
    {11, 125000, 5}, {11, 125000, 6},
    {11, 250000, 5}, {11, 250000, 6},
    {12, 125000, 5}, {12, 125000, 6},
    {12, 250000, 5}, {12, 250000, 6},
};
constexpr unsigned MODE_COUNT = sizeof(MODES) / sizeof(MODES[0]);

// Original DevKit board and audio settings
constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr size_t SERIAL_TX_BUFFER_BYTES = 2048;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;
constexpr uint32_t OLED_UPDATE_INTERVAL_MS = 250;
constexpr uint32_t TX_COMPLETE_DISPLAY_MS = 1000;
constexpr uint32_t RX_LED_FLASH_MS = 80;
constexpr int BUTTON1 = 17;
constexpr int BUTTON2 = 16;  // Active-low preset button on both roles.
constexpr int LED1 = 13;
constexpr int LED2 = 27;
constexpr int OLED_SDA = 21;
constexpr int OLED_SCL = 22;
constexpr int OLED_WIDTH = 128;
constexpr int OLED_HEIGHT = 64;
constexpr int OLED_ADDRESS = 0x3C;

constexpr int MIC_ADC_PIN = 34;
constexpr uint32_t ADC_SAMPLE_RATE = 24000;
constexpr uint32_t AUDIO_SAMPLE_RATE = 8000;
constexpr int ADC_RESOLUTION = 12;
constexpr float MIC_DIGITAL_GAIN = 1.0f;
constexpr float MIC_DC_CUTOFF_HZ = 45.0f;
constexpr float MIC_LOWPASS_HZ = 2800.0f;
constexpr size_t MIC_FILTER_TAPS = 63;
constexpr uint32_t ADC_DMA_CHUNK_MS = 10;
constexpr size_t ADC_DMA_POOL_CHUNKS = 12;
constexpr uint32_t ADC_READ_TIMEOUT_MS = 100;
constexpr float SPEAKER_VOLUME = 0.25f;
constexpr int I2S_BCLK_PIN = 25;
constexpr int I2S_LRC_PIN = 33;
constexpr int I2S_DOUT_PIN = 32;
constexpr uint32_t I2S_BLOCK_MS = 10;
constexpr size_t I2S_DMA_BUFFERS = 3;
constexpr uint32_t I2S_WRITE_TIMEOUT_MS = 100;

constexpr size_t TX_PCM_QUEUE_FRAMES = 8;
constexpr uint32_t CODEC_TASK_STACK_BYTES = 40 * 1024;
constexpr uint32_t AUDIO_TASK_STACK_BYTES = 4096;
constexpr uint32_t RADIO_TASK_STACK_BYTES = 6144;

constexpr int LORA_SCK = 18;
constexpr int LORA_MISO = 19;
constexpr int LORA_MOSI = 23;
constexpr int LORA_NSS = 5;
constexpr int LORA_RST = 14;
constexpr int LORA_DIO0 = 26;
constexpr uint32_t RADIO_SPI_CLOCK = 1000000;  // Conservative clock for jumper wiring.
constexpr uint32_t TX_DONE_MARGIN_MS = 100;
constexpr size_t RX_RECENT_SESSIONS = 16;

constexpr unsigned MAX_PCM_FRAME_SAMPLES = 320;
constexpr unsigned FRAME_MS = 40;
constexpr unsigned PACKET_HEADER_BYTES = 6;
constexpr unsigned DECIMATION = ADC_SAMPLE_RATE / AUDIO_SAMPLE_RATE;
constexpr unsigned I2S_BLOCK_SAMPLES = I2S_BLOCK_MS * AUDIO_SAMPLE_RATE / 1000;
constexpr uint64_t SESSION_PCM_SAMPLES = uint64_t(RECORDING_DURATION_MS) * AUDIO_SAMPLE_RATE / 1000;
constexpr unsigned VOICE_FRAMES = 1 + (RECORDING_DURATION_MS - 1) / FRAME_MS;
constexpr unsigned SESSION_FRAMES = RADIO_DIAGNOSTIC_MODE ? DIAGNOSTIC_PACKETS * FRAMES_PER_PACKET : VOICE_FRAMES;
constexpr unsigned PACKET_COUNT = (SESSION_FRAMES + FRAMES_PER_PACKET - 1) / FRAMES_PER_PACKET;
constexpr unsigned packedBytes(unsigned count) { return (count * 28 + 7) / 8; }
constexpr unsigned wireBytes(unsigned count) {
  return PACKET_HEADER_BYTES + packedBytes(LORA_EXPLICIT_HEADER ? count : FRAMES_PER_PACKET);
}
constexpr unsigned MAX_PACKET_BYTES = wireBytes(FRAMES_PER_PACKET);

constexpr bool validModes() {
  for (const auto& m : MODES) {
    if (m.preambleLength < 6 || m.preambleLength > 65535 ||
        (m.spreadingFactor != 11 && m.spreadingFactor != 12) ||
        (m.bandwidthHz != 125000 && m.bandwidthHz != 250000) ||
        (m.codingRate != 5 && m.codingRate != 6)) return false;
  }
  return true;
}
static_assert(START_MODE < MODE_COUNT && validModes());
static_assert(RECORDING_DURATION_MS > 0 && VOICE_FRAMES <= UINT16_MAX);
static_assert(FRAMES_PER_PACKET > 0 && FRAMES_PER_PACKET <= 71 && MAX_PACKET_BYTES <= 255);
static_assert(!RADIO_DIAGNOSTIC_MODE ||
              (DIAGNOSTIC_PACKETS && uint64_t(DIAGNOSTIC_PACKETS) * FRAMES_PER_PACKET <= UINT16_MAX));
static_assert(AUDIO_SAMPLE_RATE == 8000 && I2S_BLOCK_SAMPLES && MAX_PCM_FRAME_SAMPLES % I2S_BLOCK_SAMPLES == 0);
static_assert(ADC_SAMPLE_RATE >= 20000 && ADC_SAMPLE_RATE <= 2000000 &&
              ADC_SAMPLE_RATE % AUDIO_SAMPLE_RATE == 0, "Use an ESP32 DMA ADC rate that is a multiple of 8 kHz");
static_assert(ADC_RESOLUTION == 12, "ESP32 continuous ADC uses 12-bit results");
static_assert(ADC_DMA_CHUNK_MS != 0 && ADC_DMA_POOL_CHUNKS > 1 && TX_PCM_QUEUE_FRAMES > 0);
static_assert(MIC_FILTER_TAPS >= 3 && MIC_FILTER_TAPS % 2 == 1 && MIC_LOWPASS_HZ > 0 &&
              MIC_LOWPASS_HZ < AUDIO_SAMPLE_RATE / 2 && MIC_DC_CUTOFF_HZ > 0);
static_assert(MIC_DIGITAL_GAIN >= 0 && SPEAKER_VOLUME >= 0 && SPEAKER_VOLUME <= 1);
static_assert(I2S_DMA_BUFFERS >= 2);
static_assert(RX_RECENT_SESSIONS > 0);
