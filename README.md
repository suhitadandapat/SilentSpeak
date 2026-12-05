# SilentSpeak

**Giving everyday needs a voice through simple wrist gestures.**

![Platform](https://img.shields.io/badge/Platform-ESP32--S3-blue)
![Framework](https://img.shields.io/badge/Framework-Arduino-00979D)
![Language](https://img.shields.io/badge/Language-C%2B%2B-blue)
![Connectivity](https://img.shields.io/badge/Operation-Offline-green)

## Overview

SilentSpeak is a wearable gesture-to-voice assistive communication prototype designed to help people with speech difficulties communicate essential everyday needs. Built around the Seeed Studio XIAO ESP32-S3, it translates wrist movements into predefined spoken messages using an IMU, a capacitive touch sensor, an OLED display and an I2S audio amplifier.

All gesture processing and audio playback take place locally, without an internet connection, cloud service or machine learning model.

## Features

- Four directional wrist gestures and a dedicated emergency SOS action.
- Automatic neutral-position calibration and gyroscope bias compensation.
- 100 Hz IMU sampling with complementary filtering and shake-aware weighting.
- Rule-based gesture recognition with neutral-position arming, hysteresis, ambiguity rejection and hold confirmation.
- Touch-controlled activation and cancellation.
- Offline WAV playback from LittleFS using a dedicated FreeRTOS audio task.
- OLED status screens, directional icons, confirmation progress and emergency alerts.
- Priority SOS playback that interrupts ordinary messages.
- Sensor reconnection attempts, audio-file validation and serial diagnostics.
- Configurable thresholds, orientation mapping and audio volume.
- Single-file Arduino firmware.

## Hardware requirements

| Component | Purpose |
|---|---|
| Seeed Studio XIAO ESP32-S3 | Main controller |
| MPU6050 / MPU6500 / MPU9250 / MPU9255 | Wrist orientation sensing (firmware-supported models) |
| SSD1306 128×64 I2C OLED | Visual feedback |
| TTP223 capacitive touch module | Gesture activation and SOS |
| MAX98357A I2S amplifier | Audio output |
| Compatible speaker | Spoken messages |
| Suitable power supply and connecting wires | Power and interconnection |

## Wiring

| Module | Signal | XIAO pin | GPIO |
|---|---|---|---|
| IMU and OLED | SDA | D4 | 5 |
| IMU and OLED | SCL | D5 | 6 |
| TTP223 | OUT | D0 | 1 |
| MAX98357A | DIN | D2 | 3 |
| MAX98357A | BCLK | D8 | 7 |
| MAX98357A | LRC / WS | D9 | 8 |

Connect all grounds together. Use appropriate supply voltages for the modules and 3.3 V-compatible logic signals. Connect the speaker to the amplifier's speaker output, not directly to an ESP32 GPIO.

> GPIO3 is an ESP32-S3 strapping pin. Avoid strong pull-up or pull-down resistors on this signal. If boot fails with the amplifier connected, disconnect DIN during reset. Leave the TTP223 configuration jumpers open for momentary, active-HIGH operation and avoid touching the pad during power-up.

## Gesture mapping

| Action | Spoken message | Audio file |
|---|---|---|
| Right tilt | I need water | `water.wav` |
| Left tilt | I need food | `food.wav` |
| Forward tilt | I need help | `help.wav` |
| Backward tilt | I need medicine | `medicine.wav` |
| Hold touch pad for 3 seconds | Emergency! Please help me | `emergency.wav` |

## System architecture

```mermaid
flowchart TD
    A[MPU IMU] --> B[ESP32-S3: calibration and filtering]
    C[TTP223 touch sensor] --> D[State machine]
    B --> D
    D --> E[Gesture classification and confirmation]
    E --> F[Message selection]
    D -->|SOS| F
    F --> G[OLED feedback]
    F --> H[FreeRTOS audio task]
    I[LittleFS WAV files] --> H
    H --> J[MAX98357A I2S amplifier]
    J --> K[Speaker]
```

## Repository structure

Recommended layout for uploading the firmware and audio assets:

```text
SilentSpeak/
├── SilentSpeak.ino
├── README.md
└── data/
    ├── water.wav
    ├── food.wav
    ├── help.wav
    ├── medicine.wav
    └── emergency.wav
```

## Installation

1. Install Arduino IDE 2.x and the Espressif Arduino-ESP32 board package (3.x).
2. Install **U8g2** using the Arduino Library Manager. Wire, FS, LittleFS, FreeRTOS and the ESP-IDF I2S driver are provided by the ESP32 core.
3. Save the firmware as `SilentSpeak.ino` inside the `SilentSpeak` sketch folder and open it in Arduino IDE.
4. Select the XIAO ESP32-S3 board, enable **USB CDC On Boot**, and choose a partition scheme with a filesystem area, such as the default 8 MB scheme with SPIFFS where available.
5. Prepare the five WAV files in the `data/` folder using the audio format below.
6. Install a compatible Arduino IDE 2.x LittleFS upload plugin (such as `arduino-littlefs-upload`) and upload the data folder to the board. Close Serial Monitor before uploading.
7. Upload the sketch and open Serial Monitor at **115200 baud**.

### Audio format

- WAV (signed PCM)
- 16-bit sample depth
- 16,000 Hz sample rate
- Mono recommended (the firmware also handles supported stereo files)

Optional conversion with FFmpeg:

```bash
ffmpeg -i input.mp3 -ar 16000 -ac 1 -c:a pcm_s16le water.wav
```

Repeat for the other messages using the required filenames. The firmware does not automatically format LittleFS when mounting fails.

## How to use

1. Power on the device and keep your wrist steady in a comfortable neutral position until calibration completes.
2. Briefly tap and release the touch pad to activate gesture detection.
3. Start from the neutral position, tilt your wrist in the desired direction and hold the gesture for approximately 500 ms.
4. The selected message appears on the OLED and plays through the speaker if its audio file is available.
5. The system returns to standby after playback. Tap again to initiate another gesture, or tap during detection to cancel it.
6. Hold the touch pad for at least three seconds to activate the local emergency alert. The firmware attempts to play the emergency phrase twice and displays an emergency screen.

## Default configuration

| Parameter | Default |
|---|---|
| IMU sampling rate | 100 Hz |
| Calibration samples | 150 |
| Gesture threshold | 25° |
| Neutral threshold | 15° |
| Gesture confirmation | 500 ms |
| Detection timeout | 15 seconds |
| SOS hold duration | 3 seconds |
| Audio volume | 60% |
| Serial baud rate | 115200 |

Adjust the constants near the top of `SilentSpeak.ino` to suit the physical mounting and user mobility. Use `SWAP_PITCH_ROLL`, `INVERT_PITCH` and `INVERT_ROLL` if gesture directions are reversed.

## Serial commands

| Command | Function |
|---|---|
| `d` | Toggle live IMU debug stream |
| `+` | Increase volume by 10 percentage points |
| `-` | Decrease volume by 10 percentage points |
| `h` | Print hardware, audio and memory status |

## Troubleshooting

- **IMU not detected:** Check I2C wiring and addresses `0x68` / `0x69`.
- **OLED not detected:** Check wiring and addresses `0x3C` / `0x3D`.
- **Calibration keeps restarting:** Keep the wrist still until calibration finishes.
- **LittleFS mount failed:** Verify the partition scheme and upload the audio data folder.
- **No audio:** Check WAV filenames, encoding, amplifier power, I2S wiring and speaker connections.
- **Incorrect gesture direction:** Adjust the orientation mapping constants.

## Limitations and project status

SilentSpeak is an assistive technology prototype, not a general sign-language translator or a clinically validated medical device. It recognizes predefined wrist tilts rather than arbitrary signs or speech. The SOS feature provides a local audible and visual alert; it does not contact emergency services or send remote notifications. Do not rely on it as the sole means of emergency communication.

Hardware performance, recognition accuracy and accessibility require further real-world validation.

## Future improvements

- Personalized gesture thresholds and additional messages.
- Multilingual audio packs.
- Battery monitoring and improved power management.
- Ergonomic wearable enclosure and accessibility testing.

## Contributing

Suggestions, bug reports and pull requests are welcome. Include your hardware configuration, firmware version and relevant serial logs when reporting an issue.

## License

A license has not yet been specified. The repository owner should select and add a LICENSE file before granting reuse or redistribution permissions.

---

**SilentSpeak — Small gestures. Meaningful communication.**
