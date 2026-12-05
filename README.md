<h1 align="center">🤟 SilentSpeak</h1>
 
<h3 align="center">Small gestures. Meaningful communication.</h3>
 
<p align="center">
A wearable, offline <b>gesture-to-voice</b> assistive device that turns simple wrist tilts into spoken sentences, for people who find it hard to speak.
</p>
<p align="center">
  <img src="https://img.shields.io/badge/Platform-ESP32--S3-blue" alt="Platform">
  <img src="https://img.shields.io/badge/Framework-Arduino-00979D" alt="Framework">
  <img src="https://img.shields.io/badge/Language-C%2B%2B-blue" alt="Language">
  <img src="https://img.shields.io/badge/RTOS-FreeRTOS-orange" alt="RTOS">
  <img src="https://img.shields.io/badge/Operation-100%25%20Offline-green" alt="Offline">
  <img src="https://img.shields.io/badge/Status-Prototype-yellow" alt="Status">
</p>
---
 
## 📖 Table of Contents
 
- [About the Project](#-about-the-project)
- [Demo](#-demo)
- [Features](#-features)
- [How It Works](#-how-it-works)
- [Gesture Mapping](#-gesture-mapping)
- [Hardware Required](#-hardware-required)
- [Wiring](#-wiring)
- [Software Setup](#-software-setup)
- [Preparing the Audio Files](#-preparing-the-audio-files)
- [Using the Device](#-using-the-device)
- [Configuration](#-configuration)
- [Serial Commands](#-serial-commands)
- [Troubleshooting](#-troubleshooting)
- [Project Structure](#-project-structure)
- [Limitations](#-limitations)
- [Future Scope](#-future-scope)
- [Author](#-author)
---
 
## 💡 About the Project
 
Many people who cannot speak clearly know exactly what they want to say. What they lack is a quick and dependable way to say it. Most communication aids are expensive, need good finger control, or depend on staring at a screen.
 
**SilentSpeak** is a small wrist-worn prototype that tries a simpler idea: tilt your wrist, and the device speaks for you. Built around the **Seeed Studio XIAO ESP32-S3**, it reads wrist orientation from an IMU, recognises four deliberate tilt gestures, and plays a stored voice phrase through a speaker. A separate long-press on a touch pad raises a loud **emergency alert**.
 
Everything runs **on the device**. There is no internet, no cloud, no phone and no machine-learning model.
 
---

 
## ✨ Features
 
- **4 wrist gestures + SOS**: right, left, forward, backward, and a 3-second long press for emergency.
- **Auto calibration**: learns the user's own neutral wrist position and gyroscope bias at start-up.
- **Smooth, stable sensing**: 100 Hz IMU sampling with a complementary filter that becomes more cautious when the hand is shaken.
- **Smart gesture rules**: neutral-position arming, hysteresis, diagonal-tilt rejection and a 500 ms hold confirmation prevent accidental messages.
- **Offline voice**: WAV phrases stored in LittleFS and streamed over I2S by a dedicated **FreeRTOS audio task**, so the touch pad is never blocked while speaking.
- **Clear OLED feedback**: boot, calibration, standby, detection, message, emergency and error screens with a live tilt indicator and progress bar.
- **Priority SOS**: the emergency interrupts any message already playing and is never hidden by an error screen.
- **Self-checking**: sensor auto-detection and reconnection, audio file validation, and clear on-screen error messages.
- **Easy to tune**: thresholds, timings, axis mapping and volume are named constants at the top of the file.
- **Single-file firmware**: one `.ino` sketch.
---
 
## ⚙️ How It Works
 
```mermaid
flowchart TD
    A[MPU IMU] --> B[Calibration and filtering]
    C[TTP223 touch pad] --> D[State machine]
    B --> D
    D --> E[Gesture classification and confirmation]
    E --> F[Message selection]
    D -->|3 s hold = SOS| F
    F --> G[OLED display]
    F --> H[FreeRTOS audio task]
    I[LittleFS WAV files] --> H
    H --> J[MAX98357A I2S amplifier]
    J --> K[Speaker]
```
 
**Interaction flow**
 
```
Tap pad  →  return wrist to neutral  →  tilt wrist  →  hold 0.5 s  →  device speaks
```
 
The device has eight states: `BOOT → CALIBRATION → STANDBY → GESTURE_DETECTION → GESTURE_CONFIRMATION → MESSAGE_PLAYBACK`, plus `EMERGENCY` and `ERROR`.
 
**Orientation filter**
 
```
theta(k) = alpha * ( theta(k-1) + (gyro - bias) * dt ) + (1 - alpha) * theta_accel(k)
```
 
`alpha = 0.96` normally, and `0.995` when the accelerometer reading is disturbed (shake guard).
 
---
 
## 🖐️ Gesture Mapping
 
| Action | Spoken and shown message | Audio file |
|---|---|---|
| Tilt **right** | I need water | `water.wav` |
| Tilt **left** | I need food | `food.wav` |
| Tilt **forward** | I need help | `help.wav` |
| Tilt **backward** | I need medicine | `medicine.wav` |
| Hold touch pad **3 seconds** | Emergency! Please help me | `emergency.wav` |
 
---
 
## 🔧 Hardware Required
 
| Component | Purpose |
|---|---|
| Seeed Studio **XIAO ESP32-S3** | Main controller |
| **MPU6050** / MPU6500 / MPU9250 / MPU9255 | Wrist orientation sensing (auto-detected) |
| **SSD1306** 128×64 I2C OLED | Visual feedback |
| **TTP223** capacitive touch module | Activation and SOS |
| **MAX98357A** I2S amplifier | Audio output |
| Small speaker | Spoken messages |
| Power supply, wires, wrist strap | Power and mounting |
 
---
 
## 🔌 Wiring
 
| Module | Signal | XIAO pin | GPIO |
|---|---|---|---|
| IMU + OLED | SDA | D4 | 5 |
| IMU + OLED | SCL | D5 | 6 |
| TTP223 | OUT | D0 | 1 |
| MAX98357A | DIN | D2 | 3 |
| MAX98357A | BCLK | D8 | 7 |
| MAX98357A | LRC / WS | D9 | 8 |
 
Connect all grounds together. Connect the speaker to the amplifier's speaker terminals, **never** directly to a GPIO.
 
> ⚠️ **GPIO3 is an ESP32-S3 strapping pin.** Do not add strong pull-up or pull-down resistors on the DIN line. If the board fails to boot with the amplifier attached, disconnect DIN while resetting.
>
> ⚠️ Leave the TTP223 jumper pads open (momentary, active HIGH) and **do not touch the pad while powering on**: it self-calibrates for about 0.5 s.
 
---
 
## 💻 Software Setup
 
1. Install **Arduino IDE 2.x**.
2. Install the **esp32 by Espressif Systems** board package, **version 3.x** (the sketch stops with an error on 2.x).
3. Install the **U8g2** library from the Library Manager. Wire, FS, LittleFS, FreeRTOS and the I2S driver come with the ESP32 core.
4. Open `SilentSpeak.ino`.
5. Select board **XIAO_ESP32S3**.
6. Set **USB CDC On Boot → Enabled** (needed for Serial Monitor output).
7. Choose a partition scheme with a filesystem area, for example **Default 8MB with spiffs**.
8. Install a LittleFS upload plugin for Arduino IDE 2.x, such as [`arduino-littlefs-upload`](https://github.com/earlephilhower/arduino-littlefs-upload).
9. Upload the `data/` folder to the board (close Serial Monitor first), then upload the sketch.
10. Open Serial Monitor at **115200 baud**.
---
 
## 🔊 Preparing the Audio Files
 
Place these five files in the `data/` folder:
 
```
data/
├── water.wav
├── food.wav
├── help.wav
├── medicine.wav
└── emergency.wav
```
 
**Required format:** WAV, signed PCM, **16-bit**, **16 000 Hz**, **mono** recommended.
 
Convert any audio with FFmpeg:
 
```bash
ffmpeg -i input.mp3 -ar 16000 -ac 1 -c:a pcm_s16le water.wav
```
 
Repeat for each phrase. Trim silence at the start and end so the voice starts quickly. The firmware checks every file at boot and shows a clear error if one is missing or invalid. It never formats LittleFS automatically.
 
---
 
## ▶️ Using the Device
 
1. **Power on** and keep your wrist steady in a comfortable position until calibration finishes (about 2 seconds).
2. **Tap and release** the touch pad. A 15-second detection window opens.
3. **Return to neutral**, then **tilt your wrist** in the direction you want and **hold for about 0.5 s**.
4. The message appears on the OLED and is **spoken**.
5. The device returns to standby. Tap again for another message, or tap during detection to cancel.
6. **Emergency:** hold the pad for **3 seconds**. The screen flashes and the phrase is spoken twice.
---
 
## 🎛️ Configuration
 
All values are constants near the top of `SilentSpeak.ino`.
 
| Parameter | Default |
|---|---|
| IMU sampling rate | 100 Hz |
| Calibration samples | 150 |
| Gesture threshold | 25° |
| Neutral zone | 15° |
| Cross-axis limit | 20° |
| Hysteresis | 5° |
| Gesture confirmation | 500 ms |
| Detection window | 15 s |
| SOS hold time | 3 s |
| Emergency repeats | 2 |
| Default volume | 60 % |
 
If gesture directions come out reversed or swapped because of how the sensor is mounted, change `INVERT_PITCH`, `INVERT_ROLL` or `SWAP_PITCH_ROLL`.
 
---
 
## ⌨️ Serial Commands
 
| Key | Function |
|---|---|
| `d` | Toggle live pitch/roll debug stream |
| `+` | Volume up by 10 % |
| `-` | Volume down by 10 % |
| `h` | Print hardware, audio and memory status |
 
---
 
## 🛠️ Troubleshooting
 
| Problem | What to check |
|---|---|
| IMU not detected | I2C wiring, address `0x68` / `0x69` |
| OLED blank | Wiring, address `0x3C` / `0x3D` |
| Calibration keeps restarting | Keep the wrist completely still |
| "Filesystem error" | Partition scheme, and upload the `data/` folder |
| "Missing audio file" | File names, format (16-bit, 16 kHz), upload again |
| No sound | Amplifier power, I2S wiring, speaker connection, volume (`+`) |
| Wrong gesture direction | `INVERT_PITCH`, `INVERT_ROLL`, `SWAP_PITCH_ROLL` |
| Board will not boot with amplifier | Disconnect DIN (GPIO3) while resetting |
 
---
 
## 📁 Project Structure
 
```
SilentSpeak/
├── SilentSpeak.ino      # complete firmware
├── README.md
├── data/                # WAV phrases uploaded to LittleFS
│   ├── water.wav
│   ├── food.wav
│   ├── help.wav
│   ├── medicine.wav
│   └── emergency.wav
└── docs/                # (optional) photos, GIFs, project report
```
 
---
 
## ⚠️ Limitations
 
SilentSpeak is a **student prototype**, not a clinically validated medical device and not a sign-language translator.
 
- Fixed vocabulary of five phrases.
- Rule-based recognition (angle thresholds), no machine learning.
- The SOS is a **local** sound and light alert. It does not contact anyone remotely.
- Do **not** rely on it as the only way to call for help.
---
 
## 🚀 Future Scope
 
- Learned gesture classifier (TinyML) that adapts to each user
- Guided personal calibration and more messages
- Multilingual voice packs (English, Hindi, Bengali)
- Bluetooth / Wi-Fi alert to a caregiver's phone
- Battery monitoring and sleep mode
- 3D-printed wearable enclosure and real-world accessibility testing
---
 
## 👩‍💻 Author
 
**Suhita Dandapat**
B.Tech, Computer Science and Engineering (Artificial Intelligence)
Institute of Engineering & Management / University of Engineering and Management, Kolkata
 
Project guide: **Prof. Rittika Chakraborty**
 
---
 
## 🤝 Contributing
 
Suggestions, bug reports and pull requests are welcome. When reporting an issue, please include your hardware setup, firmware version and the Serial Monitor log.
 
## 📄 License
 
No license has been chosen yet. Add a `LICENSE` file (for example MIT) before allowing others to reuse or redistribute the code.
 
---
 
<p align="center"><b>SilentSpeak: giving everyday needs a voice.</b></p>
 
