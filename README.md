Here are a few repository title options, followed by a comprehensive `README.md` file that omits the specific project name and integrates the radial testing files as requested.

### Suggested GitHub Repository Titles

* `UWB-RTLS-ESP32`
* `ESP32-DWM3000-2D-Positioning`
* `UWB-Real-Time-Localization-System`

---

### `README.md` Draft

```markdown
# UWB-Based Real-Time Object Localization & Tracking System

## 📖 Overview
This repository contains the firmware and architectural documentation for a real-time 2D spatial positioning system built using Ultra-Wideband (UWB) Time-of-Flight (ToF) radio technology[cite: 2]. Designed to track a moving target within a 40+ meter range envelope, the system provides sub-30 cm positional accuracy at a 1 Hz display refresh rate[cite: 2]. By relying on physical signal propagation time rather than Received Signal Strength Indication (RSSI), it is immune to ambient lighting conditions and can maintain tracking through soft Non-Line-of-Sight (NLoS) barriers[cite: 2].

## ✨ Key Features
* **Double-Sided Two-Way Ranging (DS-TWR):** Implements a highly precise 4-frame UWB handshake (Poll → Response → Final → RTInfo) to structurally eliminate crystal frequency offset (CFO) errors between asynchronous clocks[cite: 2].
* **Wireless Data Fusion:** Employs Espressif's connectionless ESP-NOW protocol to transmit radial distances between network anchors with sub-5 millisecond latency[cite: 2].
* **Real-Time 2D Triangulation:** Resolves intersecting radii over a fixed baseline to continuously calculate exact (X, Y) Cartesian coordinates[cite: 2].
* **Asynchronous OLED Rendering:** Leverages the ESP32's dual-core architecture, pinning the time-sensitive UWB RF stack to Core 1 and offloading slow I2C display drawing to Core 0[cite: 2].
* **Automated Radio Recovery:** Features a robust watchdog timeout mechanism that triggers a hardware reset via the DWM3000 RST pin if the radio state machine freezes, allowing recovery in under 200 ms without rebooting the ESP32[cite: 2].

## 🛠️ Hardware Requirements
* 3x **ESP32 WROOM-32** Microcontrollers (Dual-core, 240 MHz)[cite: 2].
* 3x **Qorvo DWM3000EVB** UWB Transceivers[cite: 2].
* 1x **SSD1306 OLED Display** (0.96 inch, 128x64 resolution, I2C)[cite: 2].
* 1x **18650 Li-ion Battery** (3.6V, 2600 mAh) paired with a **134N3P Boost/Charge Module** for mobile, untethered power[cite: 2].

## 🔌 Pin Configuration

### ESP32 to DWM3000 (SPI Bus)
| DWM3000 Pin | ESP32 Pin | Function |
| :--- | :--- | :--- |
| **VCC** | 3.3V | Power Supply[cite: 2] |
| **GND** | GND | Ground[cite: 2] |
| **SPICLK** | GPIO 18 | SPI Clock[cite: 2] |
| **SPIMOSI**| GPIO 23 | Master-Out-Slave-In (MOSI)[cite: 2] |
| **SPIMISO**| GPIO 19 | Master-In-Slave-Out (MISO)[cite: 2] |
| **SPICS**  | GPIO 4  | SPI Chip Select (Active Low)[cite: 2] |
| **NRST**   | GPIO 27 | Hardware UWB Reset[cite: 2] |

### ESP32 to OLED (I2C Bus)
| OLED Pin | ESP32 Pin | Function |
| :--- | :--- | :--- |
| **SDA** | GPIO 21 | I2C Data[cite: 2] |
| **SCL** | GPIO 22 | I2C Clock[cite: 2] |

## 📁 Repository Structure & Firmware Profiles

This project is divided into distinct operational profiles depending on the deployment scale:

### 1. Multi-Anchor 2D Tracking System (Production)
* **`tag_XY.ino`**: Firmware for the mobile Tag. Manages a non-blocking state machine that polls multiple anchors sequentially in a rapid round-robin cycle[cite: 2].
* **`anchor1_XY.ino`**: The primary coordinator. Executes DS-TWR ranging, ingests ESP-NOW distance payloads from secondary anchors, computes the geometric intersection for (X, Y) coordinates, and handles the OLED UI state management[cite: 2].
* **`anchor2_XY.ino`**: The secondary anchor. Executes native DS-TWR ranging with the Tag and broadcasts its calculated distance over the 2.4 GHz ESP-NOW band[cite: 2].

### 2. Single-Anchor Radial Distance System (Baseline & Diagnostics)
* **`tag_radial.ino`**: Baseline Tag reference firmware configured to repeatedly poll a single target anchor[cite: 2]. 
* **`anchor_radial.ino`**: Baseline Anchor reference firmware configured to respond to a single tag and output purely 1D radial distance to the serial monitor[cite: 2]. 
* **Uses for Radial Files:** These files are critical for initial hardware validation, antenna delay calibration, and 1D proximity detection[cite: 2]. They bypass the complex multi-node Wi-Fi fusion and coordinate math, allowing developers to isolate and verify raw UWB transceiver performance, signal attenuation, and maximum Line-of-Sight tracking range.

### 3. Core Driver
* **`DWM3000Class`**: A custom monolithic SPI driver written from scratch that encapsulates all low-level DW3000 register operations, OTP calibrations, and frame handling, ensuring identical RF behavior across all node types[cite: 2].

## 📐 Triangulation Geometry
The system uses the following coordinate math to determine the position of the Tag relative to a centered baseline origin $(0,0)$. For an anchor separation baseline of **2.10m**[cite: 2]:

X = \frac{d_1^2 - d_2^2}{4.2}

Y = \sqrt{d_1^2 - (X + 1.05)^2}

If signal noise forces a mathematically invalid triangle, the firmware applies a clamping guard to gracefully handle the failure without crashing the microcontroller[cite: 2].

## 🚀 Performance Metrics
* **Max Range:** 40+ metres demonstrated in clear outdoor Line-of-Sight (LoS)[cite: 2].
* **Distance Accuracy:** ±5–20 cm (Anchor 1) and ±10–42 cm (Anchor 2)[cite: 2].
* **Over-The-Air (OTA) Rate:** 15 to 20 Hz per anchor[cite: 2].
* **Display Update Rate:** 1 Hz[cite: 2].
* **Radio Configuration:** Channel 5 (6.5 GHz), 6.8 Mbps Data Rate, 128-symbol Preamble, PAC8, Code 9[cite: 2].

```