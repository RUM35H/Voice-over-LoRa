# **Requirements Analysis: Project LoRa**

# **1\. Project Overview & Scope**

* **Objective:** Develop a LoRa-based SOS and push-to-talk communication device.  
* **Communication Modes:**  
  * Text message transfer (selected from a predefined template stored on the device).  
  * Near Real-time voice transfer via Push-to-Talk (PTT).  
* **Transmission Protocol:** Device will communicate using predefined length recorded voice messages.  
* **Primary Optimizations:** Maximizing communication range and achieving a large battery life threshold within a maximum latency of 10 seconds between recording and playback.

# **2\. Hardware & Component Requirements**

* **Microcontroller Unit (MCU):** Must support Direct Memory Access (DMA) for efficient audio buffering, low-power sleep modes, and cryptographic hardware acceleration.  
* **LoRa Module:** Must include an appropriate antenna optimized for range.  
* **Display:** Low-cost, low-power digital display screen.  
* **User Interface (UI):**  
  * Rotary knob menu interaction control (Up, Down, Select).  
  * Dedicated Push-to-Talk (PTT) button.  
  * Membrane Switch Buttons for dedicated SOS message transfer (predefined messages like HELP, OK, etc.)   
  * Three LEDs to indicate TX and RX status and Listening.  
* **Audio Interface:** Voice output via speaker and voice input via microphone.  
* **Power System:**  
  * Direct battery power utilizing rechargeable batteries.  
  * Uninterruptible Power Supply (UPS) system to allow device usage while charging and immediate swap to battery power when unplugged.  
  * Battery Management System (BMS) to oversee battery charging, safety, and health.

# **3\. Firmware & Processing Requirements**

* **Power States & Scheduling:**  
  * Firmware will alternate primarily between deep sleep and an active listening mode.  
  * The device will wake briefly to check for incoming transmissions; if detected, it switches fully to active listening mode.  
  * During transmission, the device will remain awake, defaulting back to a low-power state immediately after.  
* **Audio Processing:**  
  * Real-time processing and compression of voice data into packets for LoRa transmission utilizing [Codec2](https://github.com/dudmuck/lora_codec2) or another suitable DSP approach.  
* **Buffer & Data Management:**  
  * RX data must be streamed into a large buffer to avoid loss of real-time voice data.  
  * TX processing must execute and send data to the LoRa module faster than the input buffer fills with sampled audio.  
  * RX processing must execute and send data to the MCU and playback once the entire message is received or timeout occurs.

# **4\. RF & Communication Requirements**

* **Range & Distance:** 1 to 5km range outdoors.  
* **Parameter Optimization:** Firmware and RF configuration will require testing and varying all main LoRa parameters (Spreading Factor, Bandwidth, Coding Rate), alongside custom packet structures and a unique encoding method for the payload.  
* **Data Flow:** Processed data must be sent immediately to the LoRa module for transmission or to the MCU for output/storage.

# **5\. Security & Device Integrity**

* **Communication:** No payload encryption is required for in-flight voice or text communication.  
* **Firmware Protection:** Cryptographic hardware features will be utilized strictly to protect the firmware and bootloader from attackers attempting to access, read, or flash malicious firmware.

# **6\. Environmental & Enclosure Requirements**

* **Enclosure:** Must be designed for SOS/disaster environments.  
* **Ingress Protection:** Must provide adequate protection against elements expected in emergency situations such as IP56 or IP67.

# **7\. Regulatory & Compliance Standards**

* **RF Certification:** Must comply with TRCSL guidelines for Low Power Wide Area Networks (IoT Services).  
* **Frequency Bands & Channel Plans:**  
  * 920-925 MHz (AS923)  
  * 433.05-434.79 MHz (EU433)  
  * 863-868 MHz (EU863-870)  
* **Transmit Power:** Maximum EIRP of 23 dBm (200 mW).

# **8\. System Reliability & Failure Modes**

* **Watchdog Timers (WDT):** Must implement hardware watchdogs to automatically reset the MCU in the event of a firmware freeze, infinite loop, or fatal error.  
* **Brown-Out Detection (BOD):** Required to safely reset or halt the system during unexpected voltage drops (e.g., heavily depleted batteries under high TX load) to prevent memory corruption or unpredictable states.

# **9\. Existing Projects**

* [dudmuck/lora\_codec2](https://github.com/dudmuck/lora_codec2)  
  * Implements voice transmission over LoRa by compressing audio with Codec2.  
  * Built for the STM32F4-discovery MCU board and the SX1262 LoRa transceiver.  
  * Useful reference for Codec2 integration and MCU-to-radio packetization timing.  
* [deulis/ESP32\_Codec2](https://github.com/deulis/ESP32_Codec2)  
  * A port of the Codec2 project specifically adapted for the ESP32 platform.  
  * Proves real-time encoding and decoding feasibility on our target microcontroller architecture.  
  * Can serve as a baseline library for building our audio acquisition and playback pipeline.  
* [LilyGO/T3-S3-MVSR](https://github.com/Xinyuan-LilyGO/T3-S3-MVSRBoard)  
  * LilyGO device github page  
  * Provides real-time walkie talkie functionality with LoRa at 2.4GHz and FSK at 868/915 MHz