#pragma once

#include <stddef.h>
#include <stdint.h>

enum DiagnosticMode {
  MIC_SIGNAL_TEST,
  MIC_AUDIO_CAPTURE,
  LORA_TEST_TX,
  LORA_TEST_RX,
  LORA_STREAM_INSPECT_RX
};

constexpr DiagnosticMode MODE = MIC_AUDIO_CAPTURE;
constexpr unsigned SERIAL_BAUD = 115200;
constexpr unsigned BUTTON_DEBOUNCE_MS = 50;

// Microphone defaults match LoRa_Codec2_Streaming_Test.
constexpr unsigned MIC_SAMPLE_RATE = 8000;  // PCM rate
constexpr unsigned ADC_SAMPLE_RATE = 24000; // Raw ADC1 DMA rate
constexpr unsigned ADC_DMA_CHUNK_MS = 8;    // Buzz comparison. Use 10 to match streaming.
constexpr unsigned MIC_CAPTURE_SECONDS = 5;
constexpr float ADC_ATTENUATION_DB = 12.0f; // 0, 2.5, 6 or 12
constexpr float MIC_DIGITAL_GAIN = 1.0f;
constexpr bool MIC_SERIAL_PLOTTER = true;
enum class MicPlotStyle { Levels, Waveform };
constexpr MicPlotStyle MIC_PLOT_STYLE = MicPlotStyle::Levels;
constexpr unsigned MIC_LEVEL_WINDOW_MS = 50;
constexpr unsigned MIC_PLOT_HZ = 250; // Preview rate for Waveform only.

enum class MicConversion { StreamingOriginal, FixedDc };
constexpr MicConversion MIC_CONVERSION = MicConversion::StreamingOriginal;
constexpr float MIC_FIXED_DC_COUNTS = 2048.0f; // Set from a quiet raw_adc_mean for FixedDc.
constexpr float MIC_DC_CUTOFF_HZ = 45.0f;
constexpr float MIC_LOWPASS_HZ = 3300.0f;
constexpr unsigned MIC_FILTER_TAPS = 63;

// Match these settings to the peer. Inspection uses the original TX settings.
constexpr long LORA_FREQUENCY = 433000000;
constexpr long LORA_BW = 125000;
constexpr int LORA_SF = 7;
constexpr int LORA_CR = 5;                    // 4/5
constexpr int LORA_TX_POWER = 20;             // dBm, PA_BOOST
constexpr long LORA_PREAMBLE_LENGTH = 8;
constexpr int LORA_SYNC_WORD = 0x12;
constexpr bool LORA_CRC_ENABLED = true;
enum class LdoMode { Auto, On, Off };
constexpr LdoMode LORA_LDO = LdoMode::Auto;

constexpr unsigned TEST_PACKET_COUNT = 10;
constexpr unsigned TEST_PAYLOAD_BYTES = 20;   // Same data length as five 700C frames.
constexpr unsigned TEST_PACKET_INTERVAL_MS = 200; // Minimum start-to-start interval.

// Packetization of the existing TX. Match these if its config.h was edited.
constexpr unsigned STREAM_FRAMES_PER_PACKET = 5;
constexpr unsigned STREAM_SESSION_FRAMES = 75;
constexpr unsigned STREAM_FRAME_MS = 40;
constexpr unsigned STREAM_FRAME_BYTES = 4;   // Codec2 700C, 28 bits stored in 4 bytes.

// Existing pin assignments.
constexpr int MIC_ADC_PIN = 34;
constexpr int BUTTON1_PIN = 17;
constexpr int LORA_SCK = 18;
constexpr int LORA_MISO = 19;
constexpr int LORA_MOSI = 23;
constexpr int LORA_NSS = 5;
constexpr int LORA_RST = 14;
constexpr int LORA_DIO0 = 26;

constexpr bool MIC_MODE = MODE == MIC_SIGNAL_TEST || MODE == MIC_AUDIO_CAPTURE;
constexpr bool RADIO_TEST_MODE = MODE == LORA_TEST_TX || MODE == LORA_TEST_RX;
constexpr bool BUTTON_MODE = MODE == MIC_AUDIO_CAPTURE || MODE == LORA_TEST_TX;

static_assert(MODE >= MIC_SIGNAL_TEST && MODE <= LORA_STREAM_INSPECT_RX);
static_assert(!RADIO_TEST_MODE || LORA_CRC_ENABLED, "Enable LoRa hardware CRC for both test-packet modes");

