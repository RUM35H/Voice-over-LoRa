# **Initial Testing:**

| Test or change | Observed result |
| :---- | :---- |
| **Codec2 startup** | The ESP32 reported a stack canary error and rebooted during initialization. |
| **Standalone I2S speaker** | The speaker played the test tune correctly. |
| **Microphone capture** | One ESP32 recorded a loud buzz. Speech became audible after the board was replaced. |
| **Original voice stream** | All 75 frames decoded, but the playback buffer ran empty 14 times, adding 590 ms of silence. |
| **800 ms startup buffer** | Buffer underruns fell to zero. Speech remained choppy and difficult to understand. |
| **WAV decoding on PC** | Speech was easier to hear than through the speaker, but it was still faint and muffled, with a steady buzz. |
| **ATOM Echo range test** | Unstable SPI communication prevented the first counter packet from being sent. |
| **ATOM Echo voice test** | Audio was noisy in both directions between the Echo and the DevKit. Local playback was clear. |
| **Two ESP32 DevKits** | Voice transmission worked after both ends used DevKits. Some noise was still reported at SF12. |
| **SF12 at 500 kHz** | Only 11 of 15 voice packets arrived from floor 9 to floor 3\. Two other distant runs received 1/15 and 4/15. |
| **SF12 at 125 and 250 kHz** | Both settings delivered 15/15 packets to floor 3\. From floor 9 to floor 1, they delivered 15/15 and 14/15, respectively. |
| **Real-time streaming** | SF7 supported live voice with a two-frame buffer. SF12 did not sustain live playback in the trial. |
| **Imported LoRaDV** | The receiver produced only noise during the one-way voice test with default settings. |
| **Packed Codec2 voice** | All 25 recorded messages completed successfully. |

The significant findings from the above testing was:

1. Speech quality through Codec2 is very poor and requires a higher power speaker to maintain audibility at Codec700C compression rates  
2. Usage of the external ATOM Echo module did not have significant improvements over the direct hardware setup used   
3. True real-time voice streaming is only possible at SF7 and SF	10 on short ranges, extending to near real-time within a permitted 10 second latency allows for SF12   
4. Usage of the Analog microphone module introduces unavoidable noise in the audio  
5. Use of the 500KHz bandwidth lead to significant packet loss and failure during the building testing attempts

# **Codec2\_Long\_Range\_Voice test results**

On 17th December, we tested the receiver and it decoded all 75 frames in each of 25 recorded messages. Six of the eight radio settings met the 10-second playback-start target at all three test locations.

## **Test setup**

| Parameter | Setting |
| :---- | :---- |
| **Radio** | 433 MHz, 17 dBm transmit power, 16-symbol preamble, explicit header, CRC enabled and sync word 0x12 |
| **Voice recording** | 3 s of Codec2 700C at 8 kHz, with 75 frames of 40 ms each |
| **Packet format** | 25 frames per packet. Each 94-byte packet carried 88 bytes of packed speech and a 6-byte header. |
| **Transmission and playback** | The transmitter sent each packet as it filled. The receiver waited for the complete message before playing it. |

## **Packet delivery by location**

| Location | Messages | Packets received | Frames decoded | Started under 10 s | Finished under 10 s |
| :---- | ----: | ----: | ----: | ----: | ----: |
| **Short range (≈15cm)** | 9 | 27 / 27 | 675 | 7 / 9 | 2 / 9 |
| **Floor 9 to floor 1** | 8 | 24 / 24 | 600 | 6 / 8 | 2 / 8 |
| **Outdoors (77 m)** | 8 | 24 / 24 | 600 | 6 / 8 | 2 / 8 |
| **Total** | 25 | 75 / 75 | 1,875 | 19 / 25 | 6 / 25 |

## **Estimated time from recording start to playback start**

| SF | BW (kHz) | CR | Short range (s) | Floors 9–1 (s) | 77 m (s) | Under 10 s |
| ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| 11 | 125 | 4/5 | 7.64 | 7.63 | 7.61 | Yes |
| 11 | 125 | 4/6 | 8.67 | 8.67 | 8.64 | Yes |
| 11 | 250 | 4/5 | 4.05 | 4.05 | 4.01 | Yes |
| 11 | 250 | 4/6 | 4.43 | 4.43 | 4.42 | Yes |
| 12 | 125 | 4/5 | 13.21 | 13.20 | 13.18 | No |
| 12 | 125 | 4/6 | 15.08 | 15.08 | 15.05 | No |
| 12 | 250 | 4/5 | 7.15 | 7.15 | 7.12 | Yes |
| 12 | 250 | 4/6 | 8.08 | 8.08 | 8.05 | Yes |

## 

## 

## **Average received signal strength and SNR by mode**

| Short RSSI (dBm) | Short SNR (dB) | Floors 9–1 RSSI (dBm) | Floors 9–1 SNR (dB) | 77 m RSSI (dBm) | 77 m SNR (dB) |
| ----: | ----: | ----: | ----: | ----: | ----: |
| −36.33 | 8.67 | −115.58 | −8.58 | −102.33 | 0.75 |
| −38.00 | 11.00 | −122.00 | −12.00 | −97.00 | 4.08 |
| −45.67 | 11.58 | −120.50 | −15.17 | −97.33 | 1.33 |
| −37.33 | 6.83 | −121.42 | −15.42 | −100.67 | −3.67 |
| −34.67 | 10.50 | −120.00 | −11.33 | −106.75 | −3.75 |
| −37.00 | 9.67 | −120.25 | −11.58 | −106.08 | −3.08 |
| −41.33 | 12.58 | −120.75 | −16.08 | −94.33 | 4.33 |
| −37.83 | 11.25 | −122.00 | −16.67 | −96.50 | 0.33 |

## **Estimated time to hear the complete message**

| Short range (s) | Floors 9–1 (s) | 77 m outdoors (s) |
| ----: | ----: | ----: |
| 10.63 | 10.62 | 10.59 |
| 11.66 | 11.65 | 11.63 |
| 7.04 | 7.04 | 7.00 |
| 7.42 | 7.42 | 7.40 |
| 16.20 | 16.19 | 16.16 |
| 18.06 | 18.06 | 18.03 |
| 10.13 | 10.14 | 10.11 |
| 11.07 | 11.06 | 11.04 |

