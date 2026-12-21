# Voice-over-LoRa
LoRa Based SOS

In this project, the device sends or recieves three-second voice messages using Ra-02 (SX1278) LoRa modules. The transmitter device will first compress speech using [Codec2 700C](https://github.com/drowe67/codec2) to reduce the amount of data sent over the air. The receiver decodes the message and plays it through a speaker.

This project is in the prototyping stage currently.

## Hardware Used

| Component | Use |
| --- | --- |
| DOIT ESP32 DEVKIT V1 | Main DevBoard module used for processing. |
| Ai-Thinker Ra-02 (SX1278) LoRa module | Dedicated LoRa radio chip for TX and RX at 433 MHz band communications. |
| SSD1306 OLED Screen (128 × 64) | OLED Screen displaying status messages, mode selection options, and diagnostics when testing. |
| Button 1 | Start recording. |
| Button 2 | Select radio preset used. |
| Audio and radio status LEDs | Indicates audio recording/playback and radio TX/RX. |
| MAX4466 analog microphone module | Analog audio input device. |
| MAX98357A I²S amplifier | Speaker Amplifier module. |
| Speaker | Conventional 3W 8Ω. |

## Code Files 
### Firmware 
[Codec2_Long_Range_Voice](./Codec2_Long_Range_Voice/) - Records, transmits and plays back voice messages. Selectable radio presets let you compare range and delay.

This is the main firmware version maintained. It supports near real-time voice over LoRa transmission within a permitted delay in 8 to 10 seconds range. 

The transmitter samples the microphone at 24 kHz, filters the signal and reduces it to 8 kHz. Codec2 700C compresses each 40 ms of speech into 28 bits. The radio can start sending as soon as the first 25 frames are ready, while the microphone continues recording. LED 1 indicates recording or playback. LED 2 indicates radio activity.

The receiver checks packets, places frames in order and tracks duplicates and gaps. **Playback only starts after the receiver closes the message.** A complete message closes when all packets arrive. An end marker, a new session or a timeout can also close a partial message. The receiver can collect a second message while the first plays.

For voice messaging, we have to set `DEVICE_MODE` in `Codec2_Long_Range_Voice/config.h` to `DeviceMode::Rx` and upload to the RX device. Similarly, we must set it to `DeviceMode::Tx` and upload to the TX device. Once we select the same radio preset on both boards with Button 2, we can press Button 1 on the transmitter and speak for three seconds to hear it in real-time on the receiver device.

### Configuration

We can configure different parameters in the firmware, so long as the configurations are common between the communicating devices. 

| Setting | Default | What it controls |
| --- | --- | --- |
| `RECORDING_DURATION_MS` | `3000` | Recorded clip duration in milliseconds. |
| `FRAMES_PER_PACKET` | `25` | Frames sent per packet transmitted. At 25 frames, one full packet represents one second of speech. |
| `LORA_FREQUENCY`, `LORA_TX_POWER` | 433 MHz, 17 dBm | Sets the carrier frequency in Hz and transmitter power in dBm. (These are the defaults for SL region). |
| `LORA_PREAMBLE_LENGTH`, `LORA_SYNC_WORD` | 16 symbols, `0x12` | Sets the default preamble length and sync word. We can use different sync words to represent different device users. |
| `INSERT_SILENCE_FOR_LOST_FRAMES` | `true` | Preserves missing speech intervals as silence. Set to `false` to skip gaps. |

In addition to the global parameters set above, we can define `MODES` which set the spreading factor (SF), bandwidth in Hz and coding rate denominator used. For example, `{12, 250000, 6}` selects SF12, 250 kHz and 4/6. 

- **Spreading factor** — Higher SF improves receiver sensitivity but takes longer to transmit.
- **Bandwidth** — Higher Bandwidth sends packets faster but reduces receiver sensitivity.
- **Coding rate** — Higher Coding rate adds more error correction but increases airtime.


### Testing Codes
[LoRa_Codec2_Local_Audio_Test](./LoRa_Codec2_Local_Audio_Test/) - Compares direct PCM playback with Codec2 playback on one board to check how compression affects speech quality. No LoRa used.
[LoRa_Range_Test](./LoRa_Range_Test/) - Sends 100 numbered packets by default to check packet loss and signal quality at different distances without transmitting audio.
[LoRa_Codec2_Diagnostic_Test](./LoRa_Codec2_Diagnostic_Test/) - Checks microphone sampling, the radio link and test packet integrity. The included Python script saves microphone audio as a WAV file over USB to playback over speakers.


### Current limitations

- **One-way messages only.** The boards cannot switch roles with a button or support a two-way conversation without changing the firmware configuration.
- **No live listening** The receiver buffers the message before playback.
- **No delivery acknowledgement or automatic retries.** Missing speech cannot be recovered. A message lost entirely produces no RX session entry.
