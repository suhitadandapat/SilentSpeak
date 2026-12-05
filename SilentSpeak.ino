/*
 * ============================================================================
 *  SilentSpeak - Wearable Gesture-to-Voice Assistive Communication System
 *  Single-file firmware for Seeed Studio XIAO ESP32-S3
 * ============================================================================
 *  Target : Arduino IDE 2.x, Arduino-ESP32 Core 3.x, board "XIAO_ESP32S3"
 *  Libs   : U8g2. IMU uses Wire directly.
 *           Wire, FS, LittleFS and I2S ship with the ESP32 core.
 *
 *  HOW TO USE
 *   1. Tools > Board: XIAO_ESP32S3. Tools > USB CDC On Boot: "Enabled"
 *      (needed to see Serial Monitor output on the XIAO ESP32-S3).
 *   2. Tools > Partition Scheme: choose one that has a SPIFFS/LittleFS area
 *      (e.g. "Default 8MB with spiffs (3MB APP/1.5MB SPIFFS)").
 *   3. Put water.wav, food.wav, help.wav, medicine.wav, emergency.wav in the
 *      sketch's data/ folder and upload them with a LittleFS upload tool
 *      (Arduino IDE 2.x needs the "arduino-littlefs-upload" plugin).
 *      Audio format: 16-bit signed PCM, 16000 Hz, mono, WAV.
 *   4. Upload the sketch, open Serial Monitor at 115200 baud.
 *
 *  GPIO REVIEW (XIAO ESP32-S3)
 *   - D4/GPIO5 (SDA), D5/GPIO6 (SCL): normal GPIOs, fine for I2C.
 *   - D0/GPIO1: single TTP223 OUT, active HIGH; tap = gesture, hold 3s = SOS.
 *   - D1/GPIO2: unused.
 *   - D8/GPIO7 (BCLK), D9/GPIO8 (LRC): normal GPIOs, fine for I2S.
 *   - D2/GPIO3 (I2S DIN): *** GPIO3 is an ESP32-S3 STRAPPING pin *** (it selects
 *     the JTAG signal source at reset). MAX98357A DIN is a high-impedance input
 *     that does not drive the pin, so boot is normally unaffected. If the board
 *     ever fails to boot with the amplifier connected, disconnect DIN while
 *     resetting. Do not add a strong pull-up/pull-down on this line.
 *   - Do NOT touch the TTP223 pad during power-up (the chip self-calibrates
 *     for about 0.5 s after power on).
 *   - Leave the TTP223 jumper pads A and B open (default = momentary, active HIGH).
 *   - Gesture direction signs depend on how the IMU is mounted on the wrist.
 *     Use SWAP_PITCH_ROLL / INVERT_PITCH / INVERT_ROLL below to fix them.
 *   - IMU auto-detection: MPU6050/6500/9250/9255 at 0x68 or 0x69.
 *
 *  Serial commands (debug): 'd' toggle IMU stream, '+'/'-' volume, 'h' heap.
 * ============================================================================
 */

// ============================================================================
// 1. LIBRARY IMPORTS
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <FS.h>
#include <LittleFS.h>
// I2S: ESP-IDF 5 "standard mode" driver, shipped with Arduino-ESP32 Core 3.x.
// (Used directly instead of the ESP_I2S wrapper class, which is not available on every setup.)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR < 3)
#error "SilentSpeak needs Arduino-ESP32 Core 3.x (Tools > Board > Boards Manager > esp32 by Espressif Systems, 3.x)"
#endif
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ============================================================================
// 2. GPIO CONFIGURATION (fixed by existing hardware wiring)
// ============================================================================
const uint8_t PIN_I2C_SDA       = 5;  // D4
const uint8_t PIN_I2C_SCL       = 6;  // D5
const uint8_t PIN_I2S_DIN       = 3;  // D2  (strapping pin, see header notes)
const uint8_t PIN_I2S_BCLK      = 7;  // D8
const uint8_t PIN_I2S_LRC       = 8;  // D9  (word select)
const uint8_t PIN_TOUCH_GESTURE = 1;  // D0  single TTP223 OUT, active high

uint8_t IMU_ADDR = 0x68;
uint8_t OLED_ADDR = 0x3C;


// ============================================================================
// 3. SYSTEM CONSTANTS (change behaviour here, not in the code below)
// ============================================================================
// --- Serial / debug ---
const uint32_t SERIAL_BAUD              = 115200;
const uint32_t SERIAL_WAIT_MS           = 1500;
const bool     DEBUG_STREAM_DEFAULT     = true;    // continuous pitch/roll output
const uint32_t DEBUG_STREAM_INTERVAL_MS = 250;
const uint32_t HEAP_PRINT_INTERVAL_MS   = 10000;

// --- I2C ---
const uint32_t I2C_CLOCK_HZ = 100000;
const uint16_t I2C_TIMEOUT_MS = 50;

// --- Display ---
const uint8_t  SCREEN_WIDTH  = 128;
const uint8_t  SCREEN_HEIGHT = 64;
const uint32_t DRAW_INTERVAL_STANDBY_MS = 500;
const uint32_t DRAW_INTERVAL_CALIB_MS   = 100;
const uint32_t DRAW_INTERVAL_FAST_MS    = 80;   // detection, message, emergency
const uint32_t DRAW_INTERVAL_ERROR_MS   = 500;
const uint32_t EMERGENCY_FLASH_MS       = 400;

// --- Touch pads ---
const uint32_t BUTTON_DEBOUNCE_MS = 30;
const uint32_t SOS_HOLD_MS        = 3000;  // single pad long press

// --- Sensor / filter ---
const uint32_t SENSOR_INTERVAL_MS       = 10;     // 100 Hz
const float    FILTER_ALPHA             = 0.96f;  // gyro weight (complementary filter)
const float    FILTER_ALPHA_SHAKE       = 0.995f; // used while accel is disturbed
const float    SHAKE_ACCEL_TOLERANCE    = 3.0f;   // m/s^2 away from 1 g
const float    SENSOR_MAX_GAP_S         = 0.5f;   // longer gap -> re-seed filter
const float    SENSOR_MIN_VALID_ACCEL   = 2.0f;   // m/s^2 magnitude; below = bad read
const uint8_t  SENSOR_MAX_BAD_READS     = 50;     // consecutive bad samples -> error
const uint32_t SENSOR_GESTURE_FRESH_MS  = 100;    // stale orientation must not confirm a gesture
const uint32_t SENSOR_PING_INTERVAL_MS  = 500;
const uint8_t  SENSOR_MAX_PING_FAILS    = 3;
const uint32_t SENSOR_RETRY_MS          = 2000;

// --- Orientation mapping (adapt to how the sensor is mounted) ---
const bool  SWAP_PITCH_ROLL = false;  // true: exchange the two axes
const bool  INVERT_PITCH    = false;  // true: flip forward/backward
const bool  INVERT_ROLL     = false;  // true: flip left/right

// --- Calibration / neutral wrist orientation ---
const bool     USE_AUTO_CALIBRATION      = true;  // false: use only the manual offsets
const float    NEUTRAL_PITCH_OFFSET_DEG  = 0.0f;  // added to calibrated neutral (or absolute if auto off)
const float    NEUTRAL_ROLL_OFFSET_DEG   = 0.0f;
const uint32_t CAL_SETTLE_MS             = 600;
const uint16_t CAL_SAMPLES               = 150;
const float    CAL_MAX_STDDEV_DEG        = 3.0f;  // reject if hand moved
const float    CAL_MAX_GYRO_BIAS_DPS     = 10.0f;

// --- Gesture detection ---
const float    GESTURE_THRESHOLD_DEG      = 25.0f;
const float    NEUTRAL_THRESHOLD_DEG      = 15.0f;
const float    GESTURE_CROSS_AXIS_MAX_DEG = 20.0f;
const float    GESTURE_HYSTERESIS_DEG     = 5.0f;
const uint32_t GESTURE_CONFIRM_MS         = 500;
const uint32_t GESTURE_TIMEOUT_MS         = 15000;
// --- Message / emergency timing ---
const uint32_t MESSAGE_MIN_DISPLAY_MS      = 2500;
const uint32_t MESSAGE_HOLD_AFTER_AUDIO_MS = 800;
const uint32_t EMERGENCY_MIN_DISPLAY_MS    = 6000;
const uint32_t EMERGENCY_RETRIGGER_LOCK_MS = 1000;
const uint8_t  EMERGENCY_PLAY_COUNT        = 2;     // times the SOS phrase is spoken
const uint32_t EMERGENCY_REPEAT_GAP_MS     = 800;
const uint32_t ERROR_NOTICE_MS             = 5000;  // temporary (non-fatal) error screen
const uint32_t BOOT_MIN_MS                 = 1500;

// --- Audio ---
const uint32_t AUDIO_SAMPLE_RATE           = 16000;
const uint8_t  AUDIO_VOLUME_PERCENT_DEFAULT = 60;   // 0..100
const uint8_t  AUDIO_VOLUME_STEP           = 10;
const uint16_t AUDIO_CHUNK_SAMPLES         = 256;   // 16-bit samples read per pass (512 bytes)
const uint16_t AUDIO_LEAD_SILENCE_MS       = 30;
const uint16_t AUDIO_TAIL_SILENCE_MS       = 60;
const uint32_t AUDIO_TASK_STACK            = 6144;
const UBaseType_t AUDIO_TASK_PRIORITY      = 3;
const BaseType_t  AUDIO_TASK_CORE          = 0;
const size_t   AUDIO_PATH_MAX              = 24;

// --- Message tables (index order matches Gesture-1 and MSG_EMERGENCY) ---
const uint8_t NUM_MESSAGES = 5;
const uint8_t MSG_EMERGENCY = 4;
const char* const MESSAGE_TEXT[NUM_MESSAGES] = {
  "I need water", "I need food", "I need help", "I need medicine", "Emergency! Please help me"
};
const char* const AUDIO_PATHS[NUM_MESSAGES] = {
  "/water.wav", "/food.wav", "/help.wav", "/medicine.wav", "/emergency.wav"
};
const char* const GESTURE_LABELS[NUM_MESSAGES] = {
  "RIGHT", "LEFT", "FORWARD", "BACKWARD", "SOS"
};

// --- Types ---
enum SystemState : uint8_t {
  ST_BOOT, ST_CALIBRATION, ST_STANDBY, ST_GESTURE_DETECTION,
  ST_GESTURE_CONFIRMATION, ST_MESSAGE_PLAYBACK, ST_EMERGENCY, ST_ERROR
};
enum ErrorCode : uint8_t {
  ERR_NONE, ERR_SENSOR, ERR_FILESYSTEM, ERR_AUDIO_MISSING, ERR_AUDIO_INIT
};
enum Gesture : uint8_t {
  G_NONE, G_RIGHT, G_LEFT, G_FORWARD, G_BACKWARD, G_AMBIGUOUS
};
enum AudioCmd : uint8_t { AC_NONE, AC_PLAY, AC_STOP };
enum AudioResult : uint8_t {
  AR_NONE, AR_OK, AR_INTERRUPTED, AR_NOT_FOUND, AR_INVALID, AR_I2S_FAIL
};
enum WavResult : uint8_t {
  WAV_OK, WAV_BAD_HEADER, WAV_UNSUPPORTED, WAV_NO_DATA
};

struct WavInfo {
  uint32_t dataStart;
  uint32_t dataBytes;
  uint16_t channels;
};

struct DebouncedButton {
  uint8_t  pin;
  uint8_t  activeLevel;
  bool     stableLevel;
  bool     lastReading;
  uint32_t lastChangeMs;
  bool     pressedEvent;
  bool     releasedEvent;
};

// ============================================================================
// 4. GLOBAL VARIABLES
// ============================================================================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE, PIN_I2C_SCL, PIN_I2C_SDA);

i2s_chan_handle_t gI2sTx = nullptr;   // I2S transmit channel (owned by the audio task after init)

// Hardware status flags
bool gOledOk = false, gSensorOk = false, gFsOk = false, gAudioReady = false;
bool gFileOk[NUM_MESSAGES] = {false, false, false, false, false};
uint8_t gMissingCount = 0;
char    gMissingDetail[32] = "";

// State machine
SystemState gState = ST_BOOT;
uint32_t    gStateEnterMs = 0;
ErrorCode   gShownError = ERR_NONE;      // error currently displayed
ErrorCode   gPersistentError = ERR_NONE; // error that needs fixing (survives SOS)
uint32_t    gLastSensorRetryMs = 0;

// Touch pads
DebouncedButton gBtnGesture;
bool     gSosHoldArmed   = false;   // single pad pressed, waiting for hold time
uint32_t gSosHoldStartMs = 0;

// Sensor / orientation
float    gFiltPitch = 0, gFiltRoll = 0;      // filtered, sensor frame
float    gPitch = 0, gRoll = 0;              // mapped, neutral-relative (degrees)
float    gGyroBiasX = 0, gGyroBiasY = 0;     // deg/s
float    gNeutralPitch = 0, gNeutralRoll = 0;
bool     gFilterInit = false;
bool     gCalibrated = false;
uint32_t gLastSensorMs = 0, gLastSensorUs = 0, gLastPingMs = 0;
uint32_t gLastGoodSensorMs = 0;
uint8_t  gBadReads = 0, gPingFails = 0;

// Calibration accumulators
uint16_t gCalCount = 0;
uint32_t gCalStartMs = 0;
float    gCalRefP = 0, gCalRefR = 0;
float    gCalSumP = 0, gCalSumR = 0, gCalSumPP = 0, gCalSumRR = 0, gCalSumGx = 0, gCalSumGy = 0;
uint8_t  gCalRetries = 0;

// Gesture detection
uint32_t gDetectStartMs = 0, gConfirmStartMs = 0;
bool     gArmed = false;
Gesture  gCandidate = G_NONE, gLiveGesture = G_NONE;
uint8_t  gConfirmPercent = 0;

// Message playback
uint8_t  gMsgIndex = 0;
bool     gMsgPlaying = false, gMsgAudioFail = false;
uint32_t gMsgEndMs = 0;

// Emergency
uint32_t gEmergStartMs = 0, gEmergAudioEndMs = 0;
uint8_t  gEmergPlaysLeft = 0;
bool     gEmergPlaying = false;

// Display scheduling
bool     gDirty = true;
uint32_t gLastDrawMs = 0;
uint8_t  gBootPercent = 0;

// Audio (shared with audio task; guarded by gAudioMutex)
SemaphoreHandle_t gAudioMutex = nullptr;
TaskHandle_t      gAudioTaskHandle = nullptr;
volatile AudioCmd    gAudioCmd = AC_NONE;
volatile bool        gAudioActive = false;
volatile AudioResult gAudioResult = AR_NONE;
char                 gAudioReqPath[AUDIO_PATH_MAX] = "";
volatile uint16_t    gVolumeQ8 = (AUDIO_VOLUME_PERCENT_DEFAULT * 256) / 100;
uint8_t              gVolumePercent = AUDIO_VOLUME_PERCENT_DEFAULT;

// Serial diagnostics
bool     gDebugStream = DEBUG_STREAM_DEFAULT;
uint32_t gLastDebugMs = 0, gLastHeapMs = 0;

// ---------------------------------------------------------------------------
// Function prototypes (explicit, so declaration order never matters)
// ---------------------------------------------------------------------------
const char* stateName(SystemState s);
void enterState(SystemState s);
SystemState returnStateAfterInterrupt();
void stateMachineUpdate(uint32_t now, bool gesturePress);
void buttonInit(DebouncedButton& b, uint8_t pin, uint8_t mode, uint8_t activeLevel);
void buttonUpdate(DebouncedButton& b, uint32_t now);
bool buttonTakePress(DebouncedButton& b);
bool buttonTakeRelease(DebouncedButton& b);
bool buttonIsActive(const DebouncedButton& b);
bool i2cDevicePresent(uint8_t addr);
bool sensorBegin();
void sensorFailed();
void sensorUpdate(uint32_t now);
float wrap180(float a);
void mapAngles(float pIn, float rIn, float& pOut, float& rOut);
void calibrationReset(uint32_t now);
void calibrationAddSample(float mp, float mr, float gxDps, float gyDps);
Gesture classifyGesture(float p, float r, float threshold);
bool isNeutral(float p, float r);
void startGestureDetection(uint32_t now);
void gestureUpdate(uint32_t now, bool gesturePress);
void startMessage(uint8_t msgIndex, uint32_t now);
void messageUpdate(uint32_t now);
bool fsMount();
bool fsCheckAudioFile(uint8_t index);
void fsCheckAllAudio();
uint16_t le16(const uint8_t* p);
uint32_t le32(const uint8_t* p);
WavResult wavParse(File& f, WavInfo& info);
const char* wavResultName(WavResult r);
bool i2sBegin();
size_t i2sWrite(const uint8_t* data, size_t len);
bool audioInit();
bool audioRequest(const char* path);
void audioCancel();
bool audioBusy();
AudioResult audioLastResult();
void audioSetVolume(int percent);
void audioWriteSilence(uint16_t ms);
AudioResult audioPlayFile(const char* path);
void audioFinish(AudioResult r);
void audioTask(void* arg);
bool oledInit();
void drawTextCentered(const char* s, int16_t y, uint8_t size);
void drawProgressBar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t percent);
void drawArrow(int16_t cx, int16_t cy, int8_t dx, int8_t dy, int16_t s);
void drawGestureIcon(Gesture g, int16_t cx, int16_t cy, int16_t s);
void drawWarningIcon(int16_t x, int16_t y, int16_t s, bool filled);
void drawEqualizer(int16_t x, int16_t y, int16_t h, uint32_t now, bool active);
uint8_t wrapText(const char* text, uint8_t maxChars, char lines[][22], uint8_t maxLines);
void drawWrappedCentered(const char* text, uint8_t size, int16_t yTop, int16_t lineStep, uint8_t maxLines);
void drawBootScreen();
void drawCalibrationScreen();
void drawStandbyScreen(uint32_t now);
void drawDetectionScreen(uint32_t now);
void drawMessageScreen(uint32_t now);
void drawEmergencyScreen(uint32_t now);
void drawErrorScreen();
void displayUpdate(uint32_t now);
void bootProgress(uint8_t percent, const char* msg);
void triggerEmergency(uint32_t now);
void emergencyUpdate(uint32_t now);
void setError(ErrorCode code, bool persistent);
void errorUpdate(uint32_t now);
void serialUpdate(uint32_t now);
void printStatusSummary();

// ============================================================================
// 5. STATE MACHINE
// ============================================================================
const char* stateName(SystemState s) {
  switch (s) {
    case ST_BOOT:                 return "BOOT";
    case ST_CALIBRATION:          return "CALIBRATION";
    case ST_STANDBY:              return "STANDBY";
    case ST_GESTURE_DETECTION:    return "GESTURE_DETECTION";
    case ST_GESTURE_CONFIRMATION: return "GESTURE_CONFIRMATION";
    case ST_MESSAGE_PLAYBACK:     return "MESSAGE_PLAYBACK";
    case ST_EMERGENCY:            return "EMERGENCY";
    case ST_ERROR:                return "ERROR";
  }
  return "?";
}

// Change state (entry actions that need no parameters live here).
void enterState(SystemState s) {
  if (s == gState) { gDirty = true; return; }
  Serial.printf("[STATE] %s -> %s\n", stateName(gState), stateName(s));
  gState = s;
  gStateEnterMs = millis();
  gDirty = true;
  if (s == ST_CALIBRATION) calibrationReset(gStateEnterMs);
}

// Where to go after an emergency (or other interruption) is over.
SystemState returnStateAfterInterrupt() {
  if (gPersistentError != ERR_NONE) { gShownError = gPersistentError; return ST_ERROR; }
  if (!gCalibrated) return ST_CALIBRATION;
  return ST_STANDBY;
}

void stateMachineUpdate(uint32_t now, bool gesturePress) {
  switch (gState) {
    case ST_BOOT:        break;                       // handled in setup()
    case ST_CALIBRATION: break;                       // driven by sensorUpdate()
    case ST_STANDBY:
      if (gesturePress) startGestureDetection(now);
      break;
    case ST_GESTURE_DETECTION:
    case ST_GESTURE_CONFIRMATION:
      gestureUpdate(now, gesturePress);
      break;
    case ST_MESSAGE_PLAYBACK: messageUpdate(now);   break;
    case ST_EMERGENCY:        emergencyUpdate(now); break;
    case ST_ERROR:            errorUpdate(now);     break;
  }
}

// ============================================================================
// 6. TOUCH PAD HANDLING (non-blocking debounce, TTP223 = active HIGH)
// ============================================================================
void buttonInit(DebouncedButton& b, uint8_t pin, uint8_t mode, uint8_t activeLevel) {
  pinMode(pin, mode);
  b.pin = pin;
  b.activeLevel = activeLevel;
  b.stableLevel = digitalRead(pin);   // a pad touched at power-up gives no event
  b.lastReading = b.stableLevel;
  b.lastChangeMs = millis();
  b.pressedEvent = false;
  b.releasedEvent = false;
}

void buttonUpdate(DebouncedButton& b, uint32_t now) {
  bool reading = digitalRead(b.pin);
  if (reading != b.lastReading) { b.lastReading = reading; b.lastChangeMs = now; }
  if ((now - b.lastChangeMs) >= BUTTON_DEBOUNCE_MS && reading != b.stableLevel) {
    b.stableLevel = reading;
    if (reading == b.activeLevel) b.pressedEvent = true; else b.releasedEvent = true;
  }
}

bool buttonTakePress(DebouncedButton& b)   { bool e = b.pressedEvent;  b.pressedEvent = false;  return e; }
bool buttonTakeRelease(DebouncedButton& b) { bool e = b.releasedEvent; b.releasedEvent = false; return e; }
bool buttonIsActive(const DebouncedButton& b) { return b.stableLevel == (bool)b.activeLevel; }

// ============================================================================
// 7. MPU FAMILY INITIALISATION
// ============================================================================
bool i2cDevicePresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool imuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, n) != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i=0; i<n; i++) buf[i] = Wire.read();
  return true;
}
int16_t imuWord(const uint8_t* p) {
  return (int16_t)((uint16_t(p[0]) << 8) | p[1]);
}
bool sensorBegin() {
  uint8_t id = 0;
  const char* model = nullptr;
  for (uint8_t addr = 0x68; addr <= 0x69; addr++) {
    IMU_ADDR = addr;
    if (!imuRead(0x75, &id, 1)) continue;
    Serial.printf("[SENSOR] Address 0x%02X WHO_AM_I=0x%02X\n", addr, id);
    switch (id) {
      case 0x68: model = "MPU6050"; break;
      case 0x70: model = "MPU6500"; break;
      case 0x71: model = "MPU9250"; break;
      case 0x73: model = "MPU9255"; break;
    }
    if (model) break;
  }
  if (!model) { Serial.println("[SENSOR] No supported MPU detected"); return false; }
  if (!imuWrite(0x6B, 0x80)) return false;
  delay(100);
  if (!imuWrite(0x6B, 0x01) || !imuWrite(0x6C, 0x00)) return false;
  delay(30);
  // 100 Hz, gyro +/-500 dps, accel +/-8g, low-pass filter.
  if (!imuWrite(0x1A, 0x04) || !imuWrite(0x19, 9) ||
      !imuWrite(0x1B, 0x08) || !imuWrite(0x1C, 0x10)) return false;
  if (id != 0x68 && !imuWrite(0x1D, 0x04)) return false;
  gFilterInit = false;
  gBadReads = 0; gPingFails = 0; gLastGoodSensorMs = 0;
  gLastSensorUs = micros();
  Serial.printf("[SENSOR] %s OK\n", model);
  return true;
}

void sensorFailed() {
  Serial.println("[SENSOR] Connection lost");
  gSensorOk = false;
  gCalibrated = false;
  setError(ERR_SENSOR, true);
}

// ============================================================================
// 9. ORIENTATION CALCULATION (complementary filter)
// ============================================================================
float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Apply axis swap and direction inversion (configurable at top of file).
void mapAngles(float pIn, float rIn, float& pOut, float& rOut) {
  float p = SWAP_PITCH_ROLL ? rIn : pIn;
  float r = SWAP_PITCH_ROLL ? pIn : rIn;
  if (INVERT_PITCH) p = -p;
  if (INVERT_ROLL)  r = -r;
  pOut = p; rOut = r;
}

// Called every SENSOR_INTERVAL_MS while the sensor is in use.
void sensorUpdate(uint32_t now) {
  if (!gSensorOk) return;
  if (gState == ST_BOOT || gState == ST_ERROR || gState == ST_EMERGENCY) return;
  if (now - gLastSensorMs < SENSOR_INTERVAL_MS) return;
  gLastSensorMs = now;

  // Periodic presence check so a unplugged sensor is noticed reliably.
  if (now - gLastPingMs >= SENSOR_PING_INTERVAL_MS) {
    gLastPingMs = now;
    if (i2cDevicePresent(IMU_ADDR)) gPingFails = 0; else gPingFails++;
    if (gPingFails >= SENSOR_MAX_PING_FAILS) { sensorFailed(); return; }
  }

  uint8_t raw[14];
  if (!imuRead(0x3B, raw, sizeof(raw))) {
    if (++gBadReads >= SENSOR_MAX_BAD_READS) sensorFailed();
    return;
  }
  const float accelScale = 9.80665f / 4096.0f;
  float ax = imuWord(raw)*accelScale;
  float ay = imuWord(raw+2)*accelScale;
  float az = imuWord(raw+4)*accelScale;
  float mag = sqrtf(ax*ax + ay*ay + az*az);
  if (!isfinite(mag) || mag < SENSOR_MIN_VALID_ACCEL) {
    if (++gBadReads >= SENSOR_MAX_BAD_READS) sensorFailed();
    return;
  }
  gBadReads = 0;
  gLastGoodSensorMs = now;

  uint32_t nowUs = micros();
  float dt = (nowUs - gLastSensorUs) / 1000000.0f;
  gLastSensorUs = nowUs;
  if (dt > SENSOR_MAX_GAP_S) { gFilterInit = false; }
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.1f)   dt = 0.1f;

  const float RAD2DEG = 57.29578f;
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
  float accRoll  = atan2f(ay, az) * RAD2DEG;
  float rawGx = imuWord(raw+8) / 65.5f;   // roll rate
  float rawGy = imuWord(raw+10) / 65.5f;   // pitch rate

  if (!gFilterInit) {
    gFiltPitch = accPitch; gFiltRoll = accRoll; gFilterInit = true;
  } else {
    float alpha = (fabsf(mag - 9.80665f) > SHAKE_ACCEL_TOLERANCE) ? FILTER_ALPHA_SHAKE : FILTER_ALPHA;
    gFiltPitch += (rawGy - gGyroBiasY) * dt;
    gFiltRoll  += (rawGx - gGyroBiasX) * dt;
    gFiltPitch += (1.0f - alpha) * wrap180(accPitch - gFiltPitch);
    gFiltRoll  += (1.0f - alpha) * wrap180(accRoll  - gFiltRoll);
    gFiltPitch = wrap180(gFiltPitch);
    gFiltRoll  = wrap180(gFiltRoll);
  }

  float mp, mr;
  mapAngles(gFiltPitch, gFiltRoll, mp, mr);
  gPitch = wrap180(mp - gNeutralPitch);
  gRoll  = wrap180(mr - gNeutralRoll);

  if (gState == ST_CALIBRATION) {
    float ap, ar;
    mapAngles(accPitch, accRoll, ap, ar);
    calibrationAddSample(ap, ar, rawGx, rawGy);
  }
}

// ============================================================================
// 8. SENSOR CALIBRATION (non-blocking, runs inside sensorUpdate)
// ============================================================================
void calibrationReset(uint32_t now) {
  gCalCount = 0;
  gCalStartMs = now;
  gCalSumP = gCalSumR = gCalSumPP = gCalSumRR = gCalSumGx = gCalSumGy = 0;
  gCalRefP = gCalRefR = 0;
  gCalibrated = false;
  gFilterInit = false;
  Serial.println("[CAL] Calibration started - keep hand steady");
}

void calibrationAddSample(float mp, float mr, float gxDps, float gyDps) {
  if (millis() - gCalStartMs < CAL_SETTLE_MS) return;
  if (gCalCount == 0) { gCalRefP = mp; gCalRefR = mr; }
  float dp = wrap180(mp - gCalRefP);   // offsets from first sample avoid wrap problems
  float dr = wrap180(mr - gCalRefR);
  gCalSumP += dp; gCalSumPP += dp * dp;
  gCalSumR += dr; gCalSumRR += dr * dr;
  gCalSumGx += gxDps; gCalSumGy += gyDps;
  gCalCount++;
  if (gCalCount % 30 == 0) Serial.printf("[CAL] %u%%\n", (unsigned)(gCalCount * 100 / CAL_SAMPLES));
  if (gCalCount < CAL_SAMPLES) return;

  float n = (float)CAL_SAMPLES;
  float meanP = gCalSumP / n, meanR = gCalSumR / n;
  float varP = gCalSumPP / n - meanP * meanP, varR = gCalSumRR / n - meanR * meanR;
  float sdP = sqrtf(varP > 0 ? varP : 0), sdR = sqrtf(varR > 0 ? varR : 0);
  float biasX = gCalSumGx / n, biasY = gCalSumGy / n;

  if (sdP > CAL_MAX_STDDEV_DEG || sdR > CAL_MAX_STDDEV_DEG ||
      fabsf(biasX) > CAL_MAX_GYRO_BIAS_DPS || fabsf(biasY) > CAL_MAX_GYRO_BIAS_DPS) {
    gCalRetries++;
    Serial.printf("[CAL] Hand moved (sd P=%.2f R=%.2f). Retry #%u\n", sdP, sdR, (unsigned)gCalRetries);
    calibrationReset(millis());
    return;
  }

  gGyroBiasX = biasX; gGyroBiasY = biasY;
  float absP = wrap180(gCalRefP + meanP), absR = wrap180(gCalRefR + meanR);
  gNeutralPitch = (USE_AUTO_CALIBRATION ? absP : 0.0f) + NEUTRAL_PITCH_OFFSET_DEG;
  gNeutralRoll  = (USE_AUTO_CALIBRATION ? absR : 0.0f) + NEUTRAL_ROLL_OFFSET_DEG;
  gCalibrated = true;
  gCalRetries = 0;
  gFilterInit = false;   // re-seed with the new bias/neutral
  Serial.printf("[CAL] Done. neutral P=%.2f R=%.2f  gyroBias X=%.3f Y=%.3f deg/s\n",
                gNeutralPitch, gNeutralRoll, gGyroBiasX, gGyroBiasY);
  enterState(ST_STANDBY);
}

// ============================================================================
// 10. GESTURE RECOGNITION
// ============================================================================
// Pure geometry, no machine learning. Positive roll = RIGHT, positive pitch =
// FORWARD (flip with INVERT_* / SWAP_* if your mounting differs).
Gesture classifyGesture(float p, float r, float threshold) {
  float ap = fabsf(p), ar = fabsf(r);
  bool pOver = ap >= threshold, rOver = ar >= threshold;
  if (!pOver && !rOver) return G_NONE;
  if (pOver && rOver)   return G_AMBIGUOUS;                 // diagonal
  if (pOver) {
    if (ar > GESTURE_CROSS_AXIS_MAX_DEG) return G_AMBIGUOUS; // leaning sideways too
    return (p > 0) ? G_FORWARD : G_BACKWARD;
  }
  if (ap > GESTURE_CROSS_AXIS_MAX_DEG) return G_AMBIGUOUS;
  return (r > 0) ? G_RIGHT : G_LEFT;
}

bool isNeutral(float p, float r) {
  return fabsf(p) < NEUTRAL_THRESHOLD_DEG && fabsf(r) < NEUTRAL_THRESHOLD_DEG;
}

void startGestureDetection(uint32_t now) {
  gDetectStartMs = now;
  gArmed = false;            // wrist must be neutral before a gesture counts
  gCandidate = G_NONE;
  gLiveGesture = G_NONE;
  gConfirmPercent = 0;
  Serial.println("[GESTURE] Detection activated (10 s window)");
  enterState(ST_GESTURE_DETECTION);
}

void gestureUpdate(uint32_t now, bool gesturePress) {
  if (gesturePress) {
    Serial.println("[GESTURE] Cancelled by touch");
    enterState(ST_STANDBY);
    return;
  }
  if (now - gDetectStartMs >= GESTURE_TIMEOUT_MS) {
    Serial.println("[GESTURE] Timeout - back to standby");
    enterState(ST_STANDBY);
    return;
  }

  // A failed I2C read can leave the last filtered angle unchanged. Never let
  // that old angle arm or finish a gesture while the sensor is recovering.
  if (gLastGoodSensorMs == 0 || now - gLastGoodSensorMs > SENSOR_GESTURE_FRESH_MS) {
    gArmed = false;
    gCandidate = G_NONE;
    gLiveGesture = G_NONE;
    gConfirmPercent = 0;
    if (gState == ST_GESTURE_CONFIRMATION) enterState(ST_GESTURE_DETECTION);
    return;
  }

  if (gState == ST_GESTURE_DETECTION) {
    if (!gArmed) {
      if (isNeutral(gPitch, gRoll)) { gArmed = true; Serial.println("[GESTURE] Neutral reached - armed"); }
      gLiveGesture = G_NONE;
    } else {
      Gesture g = classifyGesture(gPitch, gRoll, GESTURE_THRESHOLD_DEG);
      gLiveGesture = g;
      if (g >= G_RIGHT && g <= G_BACKWARD) {
        gCandidate = g;
        gConfirmStartMs = now;
        gConfirmPercent = 0;
        enterState(ST_GESTURE_CONFIRMATION);
      }
    }
  } else {  // ST_GESTURE_CONFIRMATION
    Gesture g = classifyGesture(gPitch, gRoll, GESTURE_THRESHOLD_DEG - GESTURE_HYSTERESIS_DEG);
    if (g != gCandidate) {
      gCandidate = G_NONE;
      gConfirmPercent = 0;
      enterState(ST_GESTURE_DETECTION);
      return;
    }
    uint32_t held = now - gConfirmStartMs;
    gConfirmPercent = (held >= GESTURE_CONFIRM_MS) ? 100 : (uint8_t)(held * 100 / GESTURE_CONFIRM_MS);
    if (held >= GESTURE_CONFIRM_MS) {
      Serial.printf("[GESTURE] Recognised: %s\n", GESTURE_LABELS[gCandidate - 1]);
      startMessage(gCandidate - 1, now);
    }
  }
}

// ----- Message playback -----
void startMessage(uint8_t msgIndex, uint32_t now) {
  gMsgIndex = msgIndex;
  gMsgAudioFail = false;
  gMsgPlaying = false;
  gMsgEndMs = now;
  Serial.printf("[MSG] \"%s\"\n", MESSAGE_TEXT[msgIndex]);
  if (gAudioReady && gFileOk[msgIndex] && audioRequest(AUDIO_PATHS[msgIndex])) {
    gMsgPlaying = true;
  } else {
    gMsgAudioFail = true;
    Serial.printf("[AUDIO] Cannot play %s (missing/invalid or audio not ready)\n", AUDIO_PATHS[msgIndex]);
  }
  enterState(ST_MESSAGE_PLAYBACK);
}

void messageUpdate(uint32_t now) {
  if (gMsgPlaying && !audioBusy()) {
    gMsgPlaying = false;
    gMsgEndMs = now;
    if (audioLastResult() != AR_OK) gMsgAudioFail = true;
    Serial.println("[AUDIO] Message playback finished");
  }
  if (!gMsgPlaying &&
      now - gStateEnterMs >= MESSAGE_MIN_DISPLAY_MS &&
      now - gMsgEndMs >= MESSAGE_HOLD_AFTER_AUDIO_MS) {
    enterState(ST_STANDBY);   // one gesture per activation -> no repeats
  }
}

// ============================================================================
// 11. LITTLEFS MANAGEMENT
// ============================================================================
bool fsMount() {
  // false = never format automatically if mounting fails.
  if (!LittleFS.begin(false)) {
    Serial.println("[FS] LittleFS mount FAILED (not formatted, upload data folder)");
    return false;
  }
  Serial.printf("[FS] LittleFS mounted: %u / %u bytes used\n",
                (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
  return true;
}

// Checks that the file exists AND has a usable WAV header.
bool fsCheckAudioFile(uint8_t index) {
  const char* path = AUDIO_PATHS[index];
  if (!LittleFS.exists(path)) {
    Serial.printf("[FS] MISSING  %s\n", path);
    return false;
  }
  File f = LittleFS.open(path, "r");
  if (!f || f.isDirectory()) {
    Serial.printf("[FS] CANNOT OPEN %s\n", path);
    return false;
  }
  WavInfo info;
  WavResult r = wavParse(f, info);
  uint32_t size = f.size();
  f.close();
  if (r != WAV_OK) {
    Serial.printf("[FS] INVALID  %s (%s)\n", path, wavResultName(r));
    return false;
  }
  Serial.printf("[FS] OK       %s  %u bytes, data %u bytes, %u ch\n",
                path, (unsigned)size, (unsigned)info.dataBytes, (unsigned)info.channels);
  return true;
}

void fsCheckAllAudio() {
  gMissingCount = 0;
  gMissingDetail[0] = 0;
  char first[20] = "";
  for (uint8_t i = 0; i < NUM_MESSAGES; i++) {
    gFileOk[i] = fsCheckAudioFile(i);
    if (!gFileOk[i]) {
      if (gMissingCount == 0) strlcpy(first, AUDIO_PATHS[i] + 1, sizeof(first));  // skip '/'
      gMissingCount++;
    }
  }
  if (gMissingCount == 1) snprintf(gMissingDetail, sizeof(gMissingDetail), "%s", first);
  else if (gMissingCount > 1) snprintf(gMissingDetail, sizeof(gMissingDetail), "%s +%u more", first, (unsigned)(gMissingCount - 1));
}

// ============================================================================
// 12. WAV PARSING (RIFF, tolerant of extra chunks such as LIST)
// ============================================================================
uint16_t le16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t le32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

const char* wavResultName(WavResult r) {
  switch (r) {
    case WAV_OK:          return "ok";
    case WAV_BAD_HEADER:  return "bad RIFF/WAVE header";
    case WAV_UNSUPPORTED: return "need 16-bit PCM, 16000 Hz, mono";
    case WAV_NO_DATA:     return "no audio data";
  }
  return "?";
}

// On success the file position is undefined; caller seeks to info.dataStart.
WavResult wavParse(File& f, WavInfo& info) {
  uint8_t hdr[12];
  if (f.read(hdr, 12) != 12) return WAV_BAD_HEADER;
  if (memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) return WAV_BAD_HEADER;

  uint32_t fileSize = f.size();
  bool haveFmt = false;
  uint16_t channels = 0;

  while ((uint64_t)f.position() + 8 <= fileSize) {
    uint8_t ch[8];
    if (f.read(ch, 8) != 8) break;
    uint32_t csize = le32(ch + 4);
    uint32_t body = f.position();

    if (memcmp(ch, "fmt ", 4) == 0) {
      uint8_t fmt[16];
      if (csize < 16 || f.read(fmt, 16) != 16) return WAV_BAD_HEADER;
      uint16_t format = le16(fmt), bits = le16(fmt + 14);
      channels = le16(fmt + 2);
      uint32_t rate = le32(fmt + 4);
      // 0xFFFE = WAVE_FORMAT_EXTENSIBLE (still PCM for 16-bit files from many tools)
      if ((format != 1 && format != 0xFFFE) || bits != 16 ||
          channels < 1 || channels > 2 || rate != AUDIO_SAMPLE_RATE) return WAV_UNSUPPORTED;
      haveFmt = true;
    } else if (memcmp(ch, "data", 4) == 0) {
      if (!haveFmt) return WAV_BAD_HEADER;
      uint32_t avail = fileSize - body;
      if (csize == 0 || csize > avail) csize = avail;   // streamed/odd headers
      info.dataStart = body;
      info.dataBytes = csize - (csize % (channels * 2));
      info.channels = channels;
      return info.dataBytes ? WAV_OK : WAV_NO_DATA;
    }
    uint64_t next = (uint64_t)body + csize + (csize & 1);  // chunks are word aligned
    if (next > fileSize) break;
    f.seek((uint32_t)next);
  }
  return haveFmt ? WAV_NO_DATA : WAV_BAD_HEADER;
}

// Creates and starts the I2S TX channel: 16 kHz, 16-bit, Philips format, stereo.
bool i2sBegin() {
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chanCfg.auto_clear = true;                 // output silence on underrun instead of repeating data
  if (i2s_new_channel(&chanCfg, &gI2sTx, nullptr) != ESP_OK) return false;

  i2s_std_config_t cfg = {};
  cfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE);
  cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  cfg.gpio_cfg.bclk = (gpio_num_t)PIN_I2S_BCLK;
  cfg.gpio_cfg.ws   = (gpio_num_t)PIN_I2S_LRC;
  cfg.gpio_cfg.dout = (gpio_num_t)PIN_I2S_DIN;
  cfg.gpio_cfg.din  = I2S_GPIO_UNUSED;
  cfg.gpio_cfg.invert_flags.mclk_inv = false;
  cfg.gpio_cfg.invert_flags.bclk_inv = false;
  cfg.gpio_cfg.invert_flags.ws_inv   = false;

  if (i2s_channel_init_std_mode(gI2sTx, &cfg) != ESP_OK) return false;
  if (i2s_channel_enable(gI2sTx) != ESP_OK) return false;
  return true;
}

// Blocking write (waits for DMA space). Returns bytes written, 0 on error/timeout.
size_t i2sWrite(const uint8_t* data, size_t len) {
  size_t written = 0;
  if (i2s_channel_write(gI2sTx, data, len, &written, 1000) != ESP_OK) return 0;
  return written;
}

// ============================================================================
// 13. I2S AUDIO PLAYBACK (Arduino-ESP32 Core 3.x IDF I2S driver, streamed by a task)
// ============================================================================
// The audio task owns the I2S driver and the open file. The main loop only
// sends requests (play / stop) through a mutex-protected command, so touch
// handling is never blocked by audio.
bool audioInit() {
  // Stereo slots: each mono sample is duplicated into L and R so the
  // MAX98357A outputs full level whatever its SD_MODE strapping is.
  if (!i2sBegin()) {
    Serial.println("[AUDIO] I2S begin FAILED");
    return false;
  }
  gAudioMutex = xSemaphoreCreateMutex();
  if (gAudioMutex == nullptr) { Serial.println("[AUDIO] mutex failed"); return false; }
  if (xTaskCreatePinnedToCore(audioTask, "audio", AUDIO_TASK_STACK, nullptr,
                              AUDIO_TASK_PRIORITY, &gAudioTaskHandle, AUDIO_TASK_CORE) != pdPASS) {
    Serial.println("[AUDIO] task creation failed");
    return false;
  }
  Serial.println("[AUDIO] I2S + audio task ready (16 kHz, 16-bit)");
  return true;
}

// Ask the audio task to play a file (interrupts whatever is playing).
bool audioRequest(const char* path) {
  if (!gAudioReady) return false;
  xSemaphoreTake(gAudioMutex, portMAX_DELAY);
  strlcpy(gAudioReqPath, path, sizeof(gAudioReqPath));
  gAudioCmd = AC_PLAY;
  gAudioActive = true;
  gAudioResult = AR_NONE;
  xSemaphoreGive(gAudioMutex);
  return true;
}

void audioCancel() {
  if (!gAudioReady) return;
  xSemaphoreTake(gAudioMutex, portMAX_DELAY);
  gAudioCmd = AC_STOP;
  gAudioActive = false;
  xSemaphoreGive(gAudioMutex);
}

bool audioBusy() { return gAudioActive; }
AudioResult audioLastResult() { return gAudioResult; }

void audioSetVolume(int percent) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  gVolumePercent = (uint8_t)percent;
  gVolumeQ8 = (uint16_t)((percent * 256) / 100);
  Serial.printf("[AUDIO] Volume %u%%\n", (unsigned)gVolumePercent);
}

// Called only from the audio task.
void audioWriteSilence(uint16_t ms) {
  int16_t zeros[128];
  memset(zeros, 0, sizeof(zeros));
  uint32_t frames = (AUDIO_SAMPLE_RATE * (uint32_t)ms) / 1000;
  while (frames > 0) {
    uint32_t n = frames > 64 ? 64 : frames;     // 64 stereo frames = 256 bytes
    i2sWrite((const uint8_t*)zeros, n * 4);
    frames -= n;
  }
}

void audioFinish(AudioResult r) {
  xSemaphoreTake(gAudioMutex, portMAX_DELAY);
  if (gAudioCmd == AC_NONE) {      // not superseded by a newer request
    gAudioResult = r;
    gAudioActive = false;
  }
  xSemaphoreGive(gAudioMutex);
}

// Streams one WAV file. Small stack buffers only; never loads the whole file.
AudioResult audioPlayFile(const char* path) {
  File f = LittleFS.open(path, "r");
  if (!f || f.isDirectory()) {
    Serial.printf("[AUDIO] File not found: %s\n", path);
    return AR_NOT_FOUND;
  }
  WavInfo info;
  WavResult wr = wavParse(f, info);
  if (wr != WAV_OK) {
    Serial.printf("[AUDIO] Invalid WAV %s: %s\n", path, wavResultName(wr));
    f.close();
    return AR_INVALID;
  }
  f.seek(info.dataStart);
  Serial.printf("[AUDIO] Playing %s (%u bytes)\n", path, (unsigned)info.dataBytes);

  int16_t inBuf[AUDIO_CHUNK_SAMPLES];
  int16_t outBuf[AUDIO_CHUNK_SAMPLES * 2];   // worst case mono -> stereo
  const uint8_t frameBytes = info.channels * 2;
  uint32_t remaining = info.dataBytes;
  AudioResult result = AR_OK;

  audioWriteSilence(AUDIO_LEAD_SILENCE_MS);
  while (remaining > 0) {
    if (gAudioCmd != AC_NONE) { result = AR_INTERRUPTED; break; }  // SOS / stop request
    size_t want = (remaining < sizeof(inBuf)) ? remaining : sizeof(inBuf);
    want -= want % frameBytes;
    size_t got = f.read((uint8_t*)inBuf, want);
    if (got != want) { result = AR_INVALID; break; } // truncated or failed read
    uint32_t frames = got / frameBytes;
    int32_t vol = gVolumeQ8;
    for (uint32_t i = 0; i < frames; i++) {
      int16_t l, r;
      if (info.channels == 1) { l = r = (int16_t)(((int32_t)inBuf[i] * vol) >> 8); }
      else { l = (int16_t)(((int32_t)inBuf[2 * i] * vol) >> 8); r = (int16_t)(((int32_t)inBuf[2 * i + 1] * vol) >> 8); }
      outBuf[2 * i] = l;
      outBuf[2 * i + 1] = r;
    }
    size_t outBytes = frames * 4;
    if (i2sWrite((const uint8_t*)outBuf, outBytes) != outBytes) { result = AR_I2S_FAIL; break; }
    remaining -= got;
  }
  audioWriteSilence(AUDIO_TAIL_SILENCE_MS);   // flush DMA with silence, avoids a pop
  f.close();
  if (result == AR_I2S_FAIL) Serial.println("[AUDIO] I2S write failed");
  else if (result == AR_INVALID) Serial.println("[AUDIO] WAV ended before its data chunk was complete");
  else if (result == AR_INTERRUPTED) Serial.println("[AUDIO] Playback interrupted");
  return result;
}

void audioTask(void* arg) {
  (void)arg;
  for (;;) {
    AudioCmd cmd;
    char path[AUDIO_PATH_MAX];
    xSemaphoreTake(gAudioMutex, portMAX_DELAY);
    cmd = gAudioCmd;
    strlcpy(path, gAudioReqPath, sizeof(path));
    gAudioCmd = AC_NONE;
    xSemaphoreGive(gAudioMutex);

    if (cmd == AC_PLAY) audioFinish(audioPlayFile(path));
    else vTaskDelay(pdMS_TO_TICKS(5));          // idle; lets the idle task feed the watchdog
  }
}

// ============================================================================
// 14. OLED INTERFACE (128x64 monochrome)
// ============================================================================
bool oledInit() {
  if (!i2cDevicePresent(OLED_ADDR)) OLED_ADDR = 0x3D;
  if (!i2cDevicePresent(OLED_ADDR)) { Serial.println("[OLED] Not found at 0x3C or 0x3D"); return false; }
  display.setI2CAddress(OLED_ADDR << 1);
  display.setBusClock(I2C_CLOCK_HZ);
  display.begin();
  display.setFontMode(1);
  display.setFontPosTop();
  display.setFont(u8g2_font_6x10_mf);
  display.clearBuffer();
  display.sendBuffer();
  Serial.println("[OLED] OK");
  return true;
}

void drawTextCentered(const char* s, int16_t y, uint8_t size) {
  display.setFont(size == 2 ? u8g2_font_10x20_mf : u8g2_font_6x10_mf);
  int16_t w = (int16_t)display.getStrWidth(s);
  int16_t x = (SCREEN_WIDTH - w) / 2;
  if (x < 0) x = 0;
  display.setCursor(x, y);
  display.print(s);
}

void drawProgressBar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t percent) {
  if (percent > 100) percent = 100;
  { display.setDrawColor(1); display.drawFrame(x, y, w, h); }
  int16_t fill = ((w - 4) * percent) / 100;
  if (fill > 0) { display.setDrawColor(1); display.drawBox(x + 2, y + 2, fill, h - 4); }
}

// Arrow pointing in direction (dx,dy), each in {-1,0,1}. s = half length.
void drawArrow(int16_t cx, int16_t cy, int8_t dx, int8_t dy, int16_t s) {
  int16_t tx = cx + dx * s, ty = cy + dy * s;                   // tip
  int16_t bx = cx - dx * (s / 3), by = cy - dy * (s / 3);       // head base
  int16_t px = -dy * (s * 2 / 3), py = dx * (s * 2 / 3);        // head half-width
  { display.setDrawColor(1); display.drawTriangle(tx, ty, bx + px, by + py, bx - px, by - py); }
  int16_t sx = cx - dx * s, sy = cy - dy * s;                   // shaft start
  int16_t qx = -dy, qy = dx;
  { display.setDrawColor(1); display.drawLine(sx, sy, bx, by); }
  { display.setDrawColor(1); display.drawLine(sx + qx, sy + qy, bx + qx, by + qy); }
  { display.setDrawColor(1); display.drawLine(sx - qx, sy - qy, bx - qx, by - qy); }
}

void drawGestureIcon(Gesture g, int16_t cx, int16_t cy, int16_t s) {
  switch (g) {
    case G_RIGHT:    drawArrow(cx, cy,  1,  0, s); break;
    case G_LEFT:     drawArrow(cx, cy, -1,  0, s); break;
    case G_FORWARD:  drawArrow(cx, cy,  0, -1, s); break;
    case G_BACKWARD: drawArrow(cx, cy,  0,  1, s); break;
    default: break;
  }
}

void drawWarningIcon(int16_t x, int16_t y, int16_t s, bool filled) {
  int16_t mx = x + s / 2;
  if (filled) {
    { display.setDrawColor(1); display.drawTriangle(mx, y, x, y + s, x + s, y + s); }
    { display.setDrawColor(0); display.drawBox(mx - 1, y + s / 3, 3, s / 3); }
    { display.setDrawColor(0); display.drawBox(mx - 1, y + s * 2 / 3 + 2, 3, 3); }
  } else {
    { display.setDrawColor(1); display.drawLine(mx, y, x, y + s); display.drawLine(x, y + s, x + s, y + s); display.drawLine(x + s, y + s, mx, y); }
    { display.setDrawColor(1); display.drawBox(mx - 1, y + s / 3, 3, s / 3); }
    { display.setDrawColor(1); display.drawBox(mx - 1, y + s * 2 / 3 + 2, 3, 3); }
  }
}

// Animated "speaker is talking" bars.
void drawEqualizer(int16_t x, int16_t y, int16_t h, uint32_t now, bool active) {
  for (uint8_t i = 0; i < 5; i++) {
    uint8_t ph = (uint8_t)((now / 90 + i * 2) % 8);
    uint8_t tri = (ph <= 4) ? ph : (8 - ph);           // 0..4 triangle wave
    int16_t bh = active ? (2 + (tri * (h - 2)) / 4) : 2;
    { display.setDrawColor(1); display.drawBox(x + i * 6, y + h - bh, 4, bh); }
  }
}

// Greedy word wrap into fixed buffers (no heap). Returns number of lines.
uint8_t wrapText(const char* text, uint8_t maxChars, char lines[][22], uint8_t maxLines) {
  if (maxChars > 21) maxChars = 21;
  uint8_t n = 0;
  size_t len = 0;
  lines[0][0] = 0;
  const char* p = text;
  while (*p) {
    while (*p == ' ') p++;
    if (!*p) break;
    const char* w = p;
    size_t wl = 0;
    while (w[wl] && w[wl] != ' ') wl++;
    p = w + wl;
    while (wl > 0) {
      size_t chunk = (wl > maxChars) ? maxChars : wl;
      size_t need = chunk + (len ? 1 : 0);
      if (len + need > maxChars) {
        n++;
        if (n >= maxLines) return maxLines;
        len = 0;
        lines[n][0] = 0;
        need = chunk;
      }
      if (len) lines[n][len++] = ' ';
      memcpy(&lines[n][len], w, chunk);
      len += chunk;
      lines[n][len] = 0;
      w += chunk;
      wl -= chunk;
    }
  }
  return (len > 0) ? (uint8_t)(n + 1) : n;
}

void drawWrappedCentered(const char* text, uint8_t size, int16_t yTop, int16_t lineStep, uint8_t maxLines) {
  char lines[6][22];
  if (maxLines > 6) maxLines = 6;
  uint8_t maxChars = SCREEN_WIDTH / (6 * size);
  uint8_t n = wrapText(text, maxChars, lines, maxLines);
  for (uint8_t i = 0; i < n; i++) drawTextCentered(lines[i], yTop + i * lineStep, size);
}

// ---- Screens ----
void drawBootScreen() {
  display.clearBuffer();
  display.setDrawColor(1);
  drawTextCentered("Silent", 2, 2);
  drawTextCentered("Speak", 19, 2);
  drawTextCentered("Gesture-to-Voice", 39, 1);
  drawProgressBar(10, 52, 108, 10, gBootPercent);
  display.sendBuffer();
}

void drawCalibrationScreen() {
  display.clearBuffer();
  display.setDrawColor(1);
  drawTextCentered("Calibrating...", 2, 1);
  { display.setDrawColor(1); display.drawHLine(0, 12, SCREEN_WIDTH); }
  drawTextCentered("Keep hand", 18, 2);
  drawTextCentered("steady", 35, 2);
  drawProgressBar(4, 54, 120, 9, (uint8_t)((uint32_t)gCalCount * 100 / CAL_SAMPLES));
  display.sendBuffer();
}

void drawStandbyScreen(uint32_t now) {
  display.clearBuffer();
  { display.setDrawColor(1); display.drawBox(0, 0, SCREEN_WIDTH, 11); }
  display.setDrawColor(0);
  drawTextCentered("SilentSpeak", 2, 1);
  display.setDrawColor(1);
  drawTextCentered("System", 15, 2);
  drawTextCentered("Ready", 33, 2);
  drawTextCentered("Touch to Activate", 54, 1);
  if ((now / 1000) % 2 == 0) { display.setDrawColor(0); display.drawDisc(121, 6, 2); }  // heartbeat
  display.sendBuffer();
}

void drawDetectionScreen(uint32_t now) {
  char buf[28];
  display.clearBuffer();
  display.setDrawColor(1);
  display.setFont(u8g2_font_6x10_mf);
  display.setCursor(0, 0);
  display.print("Detecting Gesture");
  uint32_t el = now - gDetectStartMs;
  uint32_t remain = (GESTURE_TIMEOUT_MS > el) ? (GESTURE_TIMEOUT_MS - el + 999) / 1000 : 0;
  snprintf(buf, sizeof(buf), "%us", (unsigned)remain);
  display.setCursor(SCREEN_WIDTH - (int16_t)strlen(buf) * 6, 0);
  display.print(buf);
  { display.setDrawColor(1); display.drawHLine(0, 9, SCREEN_WIDTH); }

  snprintf(buf, sizeof(buf), "P%+6.1f R%+6.1f", gPitch, gRoll);
  display.setCursor(0, 12);
  display.print(buf);

  // Tilt indicator box: dot = live wrist tilt, filled edge = recognised direction.
  const int16_t cx = 30, cy = 37, half = 15;
  { display.setDrawColor(1); display.drawFrame(cx - half, cy - half, 2 * half + 1, 2 * half + 1); }
  { display.setDrawColor(1); display.drawHLine(cx - 4, cy, 9); }
  { display.setDrawColor(1); display.drawVLine(cx, cy - 4, 9); }
  float scale = 12.0f / (GESTURE_THRESHOLD_DEG * 1.3f);
  int16_t dx = (int16_t)constrain(gRoll * scale, -12.0f, 12.0f);
  int16_t dy = (int16_t)constrain(-gPitch * scale, -12.0f, 12.0f);
  { display.setDrawColor(1); display.drawDisc(cx + dx, cy + dy, 3); }
  Gesture hi = (gState == ST_GESTURE_CONFIRMATION) ? gCandidate : gLiveGesture;
  switch (hi) {
    case G_FORWARD:  { display.setDrawColor(1); display.drawBox(cx - 8, cy - half, 17, 3); } break;
    case G_BACKWARD: { display.setDrawColor(1); display.drawBox(cx - 8, cy + half - 2, 17, 3); } break;
    case G_LEFT:     { display.setDrawColor(1); display.drawBox(cx - half, cy - 8, 3, 17); } break;
    case G_RIGHT:    { display.setDrawColor(1); display.drawBox(cx + half - 2, cy - 8, 3, 17); } break;
    default: break;
  }

  // Right-hand status text
  display.setCursor(62, 22);
  if (gState == ST_GESTURE_CONFIRMATION) {
    display.print("Hold...");
    display.setCursor(62, 34);
    display.print(GESTURE_LABELS[gCandidate - 1]);
    drawGestureIcon(gCandidate, 108, 42, 7);
  } else if (!gArmed) {
    display.print("Return wrist");
    display.setCursor(62, 32);
    display.print("to neutral");
  } else if (gLiveGesture == G_AMBIGUOUS) {
    display.print("Unclear tilt");
    display.setCursor(62, 32);
    display.print("Tilt straight");
  } else {
    display.print("Tilt wrist");
    display.setCursor(62, 32);
    display.print("to choose");
  }

  drawProgressBar(0, 55, SCREEN_WIDTH, 9, (gState == ST_GESTURE_CONFIRMATION) ? gConfirmPercent : 0);
  display.sendBuffer();
}

void drawMessageScreen(uint32_t now) {
  display.clearBuffer();
  display.setDrawColor(1);
  drawGestureIcon((Gesture)(gMsgIndex + 1), 10, 8, 6);
  display.setFont(u8g2_font_6x10_mf);
  display.setCursor(24, 4);
  display.print(gMsgAudioFail && !gMsgPlaying ? "NO AUDIO" : "SPEAKING");
  drawEqualizer(94, 1, 14, now, gMsgPlaying);
  { display.setDrawColor(1); display.drawHLine(0, 17, SCREEN_WIDTH); }
  drawWrappedCentered(MESSAGE_TEXT[gMsgIndex], 2, 24, 19, 2);
  display.sendBuffer();
}

void drawEmergencyScreen(uint32_t now) {
  bool on = ((now - gEmergStartMs) / EMERGENCY_FLASH_MS) % 2 == 0;
  display.clearBuffer();
  if (on) {
    { display.setDrawColor(1); display.drawBox(0, 0, SCREEN_WIDTH, 19); }
    display.setDrawColor(0);
  } else {
    { display.setDrawColor(1); display.drawFrame(0, 0, SCREEN_WIDTH, 19); }
    display.setDrawColor(1);
  }
  drawTextCentered("EMERGENCY", 2, 2);
  display.setDrawColor(1);
  drawWarningIcon(4, 25, 28, on);
  display.setFont(u8g2_font_10x20_mf);
  display.setCursor(38, 25);
  display.print("PLEASE");
  display.setCursor(38, 44);
  display.print("HELP ME");
  display.sendBuffer();
}

void drawErrorScreen() {
  const char* head = "";
  const char* detail = "";
  switch (gShownError) {
    case ERR_SENSOR:        head = "Sensor connection failure"; detail = "Check IMU wiring. Retrying..."; break;
    case ERR_FILESYSTEM:    head = "Filesystem error";          detail = "LittleFS mount failed. Upload data folder and restart."; break;
    case ERR_AUDIO_MISSING: head = "Missing audio file";        detail = gMissingDetail; break;
    case ERR_AUDIO_INIT:    head = "Audio initialization error"; detail = "Check MAX98357A wiring. Restart."; break;
    default: break;
  }
  display.clearBuffer();
  { display.setDrawColor(1); display.drawBox(0, 0, SCREEN_WIDTH, 12); }
  display.setDrawColor(0);
  drawTextCentered("! ERROR !", 2, 1);
  display.setDrawColor(1);
  char lines[5][22];
  uint8_t n = wrapText(head, 21, lines, 2);
  int16_t y = 16;
  for (uint8_t i = 0; i < n; i++, y += 10) { display.setCursor(0, y); display.print(lines[i]); }
  y += 4;
  uint8_t m = wrapText(detail, 21, lines, 3);
  for (uint8_t i = 0; i < m && y < 60; i++, y += 10) { display.setCursor(0, y); display.print(lines[i]); }
  display.sendBuffer();
}

// Redraws only when something changed or the per-state interval elapsed.
void displayUpdate(uint32_t now) {
  uint32_t interval;
  switch (gState) {
    case ST_BOOT:                 interval = 100000UL; break;   // redrawn explicitly
    case ST_CALIBRATION:          interval = DRAW_INTERVAL_CALIB_MS; break;
    case ST_STANDBY:              interval = DRAW_INTERVAL_STANDBY_MS; break;
    case ST_ERROR:                interval = DRAW_INTERVAL_ERROR_MS; break;
    default:                      interval = DRAW_INTERVAL_FAST_MS; break;
  }
  if (!gDirty && (now - gLastDrawMs) < interval) return;
  gDirty = false;
  gLastDrawMs = now;
  if (!gOledOk) return;
  switch (gState) {
    case ST_BOOT:                 drawBootScreen(); break;
    case ST_CALIBRATION:          drawCalibrationScreen(); break;
    case ST_STANDBY:              drawStandbyScreen(now); break;
    case ST_GESTURE_DETECTION:
    case ST_GESTURE_CONFIRMATION: drawDetectionScreen(now); break;
    case ST_MESSAGE_PLAYBACK:     drawMessageScreen(now); break;
    case ST_EMERGENCY:            drawEmergencyScreen(now); break;
    case ST_ERROR:                drawErrorScreen(); break;
  }
}

void bootProgress(uint8_t percent, const char* msg) {
  gBootPercent = percent;
  Serial.printf("[BOOT] %3u%%  %s\n", (unsigned)percent, msg);
  if (gOledOk) drawBootScreen();
}

// ============================================================================
// 15. EMERGENCY HANDLING (SOS overrides every other state)
// ============================================================================
void triggerEmergency(uint32_t now) {
  Serial.println("[SOS] *** EMERGENCY ACTIVATED ***");
  gEmergStartMs = now;
  gEmergAudioEndMs = now;
  gEmergPlaysLeft = EMERGENCY_PLAY_COUNT;
  gEmergPlaying = false;
  if (gAudioReady && gFileOk[MSG_EMERGENCY] && audioRequest(AUDIO_PATHS[MSG_EMERGENCY])) {
    gEmergPlaying = true;       // audioRequest() interrupts any normal message
    gEmergPlaysLeft--;
  } else {
    gEmergPlaysLeft = 0;
    Serial.println("[SOS] No emergency audio available - visual alert only");
  }
  enterState(ST_EMERGENCY);     // no-op transition (just a redraw) if already in EMERGENCY
}

void emergencyUpdate(uint32_t now) {
  if (audioBusy()) return;
  if (gEmergPlaying) {
    gEmergPlaying = false;
    gEmergAudioEndMs = now;
    if (audioLastResult() != AR_OK) gEmergPlaysLeft = 0;
  }
  if (gEmergPlaysLeft > 0) {
    if (now - gEmergAudioEndMs >= EMERGENCY_REPEAT_GAP_MS && audioRequest(AUDIO_PATHS[MSG_EMERGENCY])) {
      gEmergPlaysLeft--;
      gEmergPlaying = true;
    }
  } else if (now - gEmergStartMs >= EMERGENCY_MIN_DISPLAY_MS) {
    Serial.println("[SOS] Emergency sequence finished");
    enterState(returnStateAfterInterrupt());
  }
}

// ============================================================================
// 16. ERROR HANDLING
// ============================================================================
void setError(ErrorCode code, bool persistent) {
  gShownError = code;
  if (persistent) gPersistentError = code;
  Serial.printf("[ERROR] code=%u (%s)\n", (unsigned)code, persistent ? "persistent" : "notice");
  if (gState == ST_EMERGENCY) return;   // never hide an active emergency; shown afterwards
  audioCancel();
  enterState(ST_ERROR);
}

void errorUpdate(uint32_t now) {
  if (gShownError == ERR_SENSOR && gPersistentError == ERR_SENSOR) {
    // Keep trying to reconnect the sensor.
    if (now - gLastSensorRetryMs >= SENSOR_RETRY_MS) {
      gLastSensorRetryMs = now;
      if (sensorBegin()) {
        gSensorOk = true;
        gPersistentError = ERR_NONE;
        gShownError = ERR_NONE;
        Serial.println("[ERROR] Sensor recovered - recalibrating");
        enterState(ST_CALIBRATION);
      }
    }
    return;
  }
  if (gPersistentError == ERR_NONE && now - gStateEnterMs >= ERROR_NOTICE_MS) {
    gShownError = ERR_NONE;
    enterState(gCalibrated ? ST_STANDBY : ST_CALIBRATION);
  }
}

// ============================================================================
// 17. SERIAL DIAGNOSTICS
// ============================================================================
void printStatusSummary() {
  Serial.println("------------- SilentSpeak status -------------");
  Serial.printf("OLED: %s | IMU: %s | LittleFS: %s | Audio: %s\n",
                gOledOk ? "OK" : "FAIL", gSensorOk ? "OK" : "FAIL",
                gFsOk ? "OK" : "FAIL", gAudioReady ? "OK" : "FAIL");
  for (uint8_t i = 0; i < NUM_MESSAGES; i++)
    Serial.printf("  %-14s %s\n", AUDIO_PATHS[i], gFileOk[i] ? "available" : "NOT USABLE");
  Serial.printf("Volume: %u%% | Free heap: %u bytes\n", (unsigned)gVolumePercent, (unsigned)ESP.getFreeHeap());
  Serial.println("----------------------------------------------");
}

void serialUpdate(uint32_t now) {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'd') { gDebugStream = !gDebugStream; Serial.printf("[DEBUG] IMU stream %s\n", gDebugStream ? "ON" : "OFF"); }
    else if (c == '+') audioSetVolume(gVolumePercent + AUDIO_VOLUME_STEP);
    else if (c == '-') audioSetVolume((int)gVolumePercent - AUDIO_VOLUME_STEP);
    else if (c == 'h') printStatusSummary();
  }
  if (gDebugStream && gSensorOk && gFilterInit && (now - gLastDebugMs) >= DEBUG_STREAM_INTERVAL_MS) {
    gLastDebugMs = now;
    Serial.printf("[IMU] %-22s pitch=%+7.2f roll=%+7.2f\n", stateName(gState), gPitch, gRoll);
  }
  if (now - gLastHeapMs >= HEAP_PRINT_INTERVAL_MS) {
    gLastHeapMs = now;
    Serial.printf("[HEAP] free=%u min=%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap());
  }
}

// ============================================================================
// 18. setup()
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < SERIAL_WAIT_MS) delay(10);
  Serial.println();
  Serial.println("=== SilentSpeak - Gesture-to-Voice (XIAO ESP32-S3) ===");

  // The single pad is a TTP223 module: push-pull output, HIGH when touched.
  // Plain INPUT (no internal pull) is correct for them.
  buttonInit(gBtnGesture, PIN_TOUCH_GESTURE, INPUT, HIGH);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  gState = ST_BOOT;
  uint32_t bootStart = millis();

  gOledOk = oledInit();
  bootProgress(10, "Display ready");

  gSensorOk = sensorBegin();
  bootProgress(30, gSensorOk ? "Sensor OK" : "Sensor FAILED");

  gFsOk = fsMount();
  bootProgress(50, gFsOk ? "Filesystem OK" : "Filesystem FAILED");

  if (gFsOk) fsCheckAllAudio();
  bootProgress(70, "Audio files checked");

  if (gFsOk) gAudioReady = audioInit();
  bootProgress(90, gAudioReady ? "Audio OK" : "Audio unavailable");

  bootProgress(100, "Boot complete");
  printStatusSummary();
  while (millis() - bootStart < BOOT_MIN_MS) delay(10);   // keep splash visible

  // Decide first real state. Most severe problem is shown first.
  gLastSensorRetryMs = millis();
  if (!gFsOk)                      setError(ERR_FILESYSTEM, true);
  else if (!gAudioReady)           setError(ERR_AUDIO_INIT, true);
  else if (!gSensorOk)             setError(ERR_SENSOR, true);
  else if (gMissingCount > 0)      { setError(ERR_AUDIO_MISSING, false); }
  else                             enterState(ST_CALIBRATION);

  Serial.println("[SYS] Setup complete. Serial: 'd' debug, '+'/'-' volume, 'h' status");
}

// ============================================================================
// 19. loop()  (never blocks for long; SOS is polled every pass)
// ============================================================================
void loop() {
  uint32_t now = millis();

  buttonUpdate(gBtnGesture, now);
  bool gesturePress = false;
  if (buttonTakePress(gBtnGesture)) {
    gSosHoldArmed = true;
    gSosHoldStartMs = now;
    Serial.println("[TOUCH] Pressed");
  }
  bool released = buttonTakeRelease(gBtnGesture);
  if (gSosHoldArmed && (buttonIsActive(gBtnGesture) || released)
      && now - gSosHoldStartMs >= SOS_HOLD_MS) {
    gSosHoldArmed = false;
    if (gState != ST_BOOT && gState != ST_EMERGENCY) triggerEmergency(now);
  }
  if (released && gSosHoldArmed) {
    gSosHoldArmed = false;
    gesturePress = true;
    Serial.println("[TOUCH] Short tap");
  }

  sensorUpdate(now);
  stateMachineUpdate(now, gesturePress);
  displayUpdate(now);
  serialUpdate(now);
  delay(1);   // yield to idle task / watchdog
}