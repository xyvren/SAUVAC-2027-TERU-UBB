#pragma once

#include <Arduino.h>
#include <EEPROM.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <string.h>

namespace Config {

constexpr uint32_t CONFIG_MAGIC = 0x41555631;  // 'AUV1'
constexpr uint8_t CONFIG_VERSION = 9;
constexpr size_t THRUSTER_COUNT = 6;
constexpr size_t AXIS_COUNT = 6;  // Surge, Sway, Heave, Yaw, Pitch, Roll

// Hardware Pins
constexpr uint8_t DEFAULT_THRUSTER_PINS[THRUSTER_COUNT] = {2, 3, 4, 5, 6, 7};
constexpr uint8_t I2C_SDA_PIN = 26;
constexpr uint8_t I2C_SCL_PIN = 27;
constexpr uint32_t I2C_CLOCK_HZ = 100000;

// Pulse Spectrum & Polarity (Standard Marine ESC: 1000-1500-2000 us)
constexpr uint16_t DEFAULT_PULSE_MIN_US = 1000;
constexpr uint16_t DEFAULT_PULSE_NEUTRAL_US = 1500;
constexpr uint16_t DEFAULT_PULSE_MAX_US = 2000;

// Direction Polarity: T1, T2 (CW) = 1; T3, T4 (CCW) = 0; T5 (CW dive) = 0; T6 (CCW dive) = 1
constexpr uint8_t DEFAULT_THRUSTER_REVERSE[THRUSTER_COUNT] = {1, 1, 0, 0, 0, 1};
constexpr float DEFAULT_THRUSTER_TRIM[THRUSTER_COUNT] = {1.00f, 1.00f, 1.00f, 1.00f, 1.00f, 1.00f};

// Safety Limits & ESC Deadband
constexpr uint8_t DEFAULT_POWER_LIMIT_PERCENT = 25;  // Default 25% safety cap for bench testing
constexpr uint16_t DEFAULT_ESC_DEADBAND_US = 25;    // ESC deadband in microseconds (0-80)
constexpr float DEFAULT_DIFF_HORIZ_TRIM = 0.0f;     // Differential trim Port (T1, T3) vs Starboard (T2, T4) (-20 to +20%)
constexpr float DEFAULT_DIFF_VERT_TRIM = 0.0f;      // Differential trim T5 vs T6 (-20 to +20%)

// Auto-Run Timing Defaults
constexpr uint8_t DEFAULT_AUTORUN_TARE_SEC = 3;     // Surface depth tare (seconds before launch)
constexpr uint8_t DEFAULT_AUTORUN_LEVEL_SEC = 2;    // IMU level tare (seconds before launch)

// Sensor Addresses
constexpr uint8_t MPU6050_ADDR_PRIMARY = 0x68;
constexpr uint8_t MPU6050_ADDR_SECONDARY = 0x69;
constexpr uint8_t MS5803_ADDR_HIGH = 0x76;
constexpr uint8_t MS5803_ADDR_LOW = 0x77;

// Default PID Parameters (Responsive gains to break ESC deadband)
constexpr float DEFAULT_PID_DEPTH_KP = 0.60f;
constexpr float DEFAULT_PID_DEPTH_KI = 0.000f;
constexpr float DEFAULT_PID_DEPTH_KD = 0.015f;

constexpr float DEFAULT_PID_ROLL_KP = 0.80f;
constexpr float DEFAULT_PID_ROLL_KI = 0.000f;
constexpr float DEFAULT_PID_ROLL_KD = 0.008f;

constexpr float DEFAULT_PID_PITCH_KP = 0.80f;
constexpr float DEFAULT_PID_PITCH_KI = 0.000f;
constexpr float DEFAULT_PID_PITCH_KD = 0.008f;

// Mixer Matrix for 6-Thruster Vector Layout
// Row: T1 (Rear-Left), T2 (Front-Right), T3 (Front-Left), T4 (Rear-Right), T5 (Mid-Right Vert), T6 (Mid-Left Vert)
// Col: Surge, Sway, Heave, Yaw, Pitch, Roll
constexpr float DEFAULT_MIXER[THRUSTER_COUNT][AXIS_COUNT] = {
    { 1.0f, -1.0f,  0.0f, -1.0f,  0.0f,  0.0f}, // T1
    { 1.0f, -1.0f,  0.0f,  1.0f,  0.0f,  0.0f}, // T2
    { 1.0f,  1.0f,  0.0f, -1.0f,  0.0f,  0.0f}, // T3
    { 1.0f,  1.0f,  0.0f,  1.0f,  0.0f,  0.0f}, // T4
    { 0.0f,  0.0f,  1.0f,  0.0f,  0.0f,  1.0f}, // T5 (Right vertical)
    { 0.0f,  0.0f,  1.0f,  0.0f,  0.0f, -1.0f}  // T6 (Left vertical)
};

struct ThrusterConfig {
  uint8_t pin;
  uint16_t pulseMin;
  uint16_t pulseNeutral;
  uint16_t pulseMax;
  uint8_t reverse;
  float trim;
};

struct PidGains {
  float kp;
  float ki;
  float kd;
};

struct Settings {
  uint32_t magic;
  uint8_t version;
  uint8_t powerLimitPercent;

  ThrusterConfig thrusters[THRUSTER_COUNT];

  // PID Parameters
  PidGains pidDepth;
  PidGains pidRoll;
  PidGains pidPitch;

  // Calibration Offsets
  float pitchOffset;
  float rollOffset;
  float depthZeroPressureMbar;
  uint8_t depthZeroCalibrated;
  float waterDensity;  // kg/m3

  // Auto-Run Configuration
  uint8_t autoRunEnabled;   // 0 = disabled, 1 = enabled on boot
  uint8_t autoRunDelaySec;  // Countdown delay (3 to 60 seconds, default 10)
  uint8_t autoRunTareSec;   // Surface depth tare (default: 3)
  uint8_t autoRunLevelSec;  // IMU level tare (default: 2)

  // Actuator Trims & Deadband
  uint16_t escDeadbandUs;   // ESC deadband in microseconds (0-80, default 25)
  float diffHorizTrim;      // Differential trim Port (T1, T3) vs Starboard (T2, T4) (-20.0 to +20.0, default 0.0)
  float diffVertTrim;       // Differential trim T5 vs T6 (-20.0 to +20.0, default 0.0)

  uint8_t autoDepthTareOnBoot;  // Capture surface pressure at startup
  uint8_t autoImuLevelOnBoot;   // Capture level IMU offsets at startup

  // --- v9: Bluetooth service mode, failsafe, and team parameters ---
  char robotName[16];           // Advertised as SAUVAC-<robotName>
  char blePin[8];               // 4 digits remembered by members, e.g. "0000"
  uint8_t escBeepEnabled;       // ESC beep on pairing/disconnect/abort
  uint8_t telemetryHz;          // BLE telemetry rate 1..20
  uint8_t logHz;                // Black-box log rate 1..20

  float maxDepthCm;             // Abort depth limit
  float maxTiltDeg;             // Abort tilt limit (roll/pitch)
  uint16_t maxMissionSec;       // Abort total mission duration
  float batteryMinV;            // 0 = battery check off until wiring verified
  uint8_t abortAction;          // 0 = surface, 1 = stop all
  float poolDepthCm;            // Location pool depth for mission validation

  float yawDampKp;              // Yaw-rate damping from gyro Z (no compass)
  float yawRateMaxDps;          // Soft yaw-rate limit
  float buoyancyBiasPercent;    // Heave feed-forward against residual buoyancy
  float depthToleranceCm;       // Target reached tolerance
  float surfaceThresholdCm;     // Below this (stable) = at surface
  float diveThresholdCm;        // Above this (stable) = submerged
  float rampPercentPerSec;      // Thruster slew-rate limit, 0 = off
  float integralLimitDepth;
  float integralLimitRoll;
  float pidOutputDeadband;      // Percent; kills limit cycle near level

  float attitudeTauSec;         // Complementary filter time constant
  float pressureTauSec;         // Pressure low-pass time constant, 0 = off
  float gyroBiasDps[3];         // Calibrated gyro bias
  uint8_t gyroBiasCalibrated;
  uint8_t ms5803Variant;        // 0=01BA 1=02BA 2=05BA (verify physically)
  float depthSensorOffsetCm;    // Sensor depth below surface while floating
  float rollTrimTargetDeg;
  float pitchTrimTargetDeg;

  uint8_t testPowerPercent;     // Mode Tes bench power cap
  uint16_t testDurationMs;      // Mode Tes max duration, hard cap 2000

  uint32_t checksum;
};

inline bool validPidGains(const PidGains& gains) {
  constexpr float MAX_PID_GAIN = 100.0f;
  return isfinite(gains.kp) && isfinite(gains.ki) && isfinite(gains.kd) &&
      gains.kp >= 0.0f && gains.kp <= MAX_PID_GAIN &&
      gains.ki >= 0.0f && gains.ki <= MAX_PID_GAIN &&
      gains.kd >= 0.0f && gains.kd <= MAX_PID_GAIN;
}

inline bool validSettings(const Settings& s) {
  if (s.powerLimitPercent < 1 || s.powerLimitPercent > 100 ||
      !isfinite(s.waterDensity) || s.waterDensity < 800.0f || s.waterDensity > 1200.0f ||
      !isfinite(s.pitchOffset) || fabsf(s.pitchOffset) > 90.0f ||
      !isfinite(s.rollOffset) || fabsf(s.rollOffset) > 90.0f ||
      !isfinite(s.depthZeroPressureMbar) || s.depthZeroPressureMbar < 500.0f ||
      s.depthZeroPressureMbar > 2000.0f || s.depthZeroCalibrated > 1 ||
      s.autoRunEnabled > 1 || s.autoRunDelaySec < 3 || s.autoRunDelaySec > 60 ||
      s.autoRunTareSec < 1 || s.autoRunTareSec > s.autoRunDelaySec ||
      s.autoRunLevelSec < 1 || s.autoRunLevelSec > s.autoRunDelaySec ||
      s.autoDepthTareOnBoot > 1 || s.autoImuLevelOnBoot > 1 ||
      s.escDeadbandUs > 80 || !isfinite(s.diffHorizTrim) ||
      fabsf(s.diffHorizTrim) > 20.0f || !isfinite(s.diffVertTrim) ||
      fabsf(s.diffVertTrim) > 20.0f ||
      s.escBeepEnabled > 1 || s.telemetryHz < 1 || s.telemetryHz > 20 ||
      s.logHz < 1 || s.logHz > 20 ||
      !isfinite(s.maxDepthCm) || s.maxDepthCm < 20.0f || s.maxDepthCm > 1000.0f ||
      !isfinite(s.maxTiltDeg) || s.maxTiltDeg < 15.0f || s.maxTiltDeg > 85.0f ||
      s.maxMissionSec < 10 || s.maxMissionSec > 3600 ||
      !isfinite(s.batteryMinV) || s.batteryMinV < 0.0f || s.batteryMinV > 30.0f ||
      s.abortAction > 1 ||
      !isfinite(s.poolDepthCm) || s.poolDepthCm < 20.0f || s.poolDepthCm > 1000.0f ||
      !isfinite(s.yawDampKp) || s.yawDampKp < 0.0f || s.yawDampKp > 5.0f ||
      !isfinite(s.yawRateMaxDps) || s.yawRateMaxDps < 5.0f || s.yawRateMaxDps > 360.0f ||
      !isfinite(s.buoyancyBiasPercent) || fabsf(s.buoyancyBiasPercent) > 50.0f ||
      !isfinite(s.depthToleranceCm) || s.depthToleranceCm < 1.0f || s.depthToleranceCm > 50.0f ||
      !isfinite(s.surfaceThresholdCm) || s.surfaceThresholdCm < 2.0f || s.surfaceThresholdCm > 100.0f ||
      !isfinite(s.diveThresholdCm) || s.diveThresholdCm <= s.surfaceThresholdCm ||
      s.diveThresholdCm > 200.0f ||
      !isfinite(s.rampPercentPerSec) || s.rampPercentPerSec < 0.0f || s.rampPercentPerSec > 1000.0f ||
      !isfinite(s.integralLimitDepth) || s.integralLimitDepth < 0.0f || s.integralLimitDepth > 500.0f ||
      !isfinite(s.integralLimitRoll) || s.integralLimitRoll < 0.0f || s.integralLimitRoll > 500.0f ||
      !isfinite(s.pidOutputDeadband) || s.pidOutputDeadband < 0.0f || s.pidOutputDeadband > 10.0f ||
      !isfinite(s.attitudeTauSec) || s.attitudeTauSec < 0.05f || s.attitudeTauSec > 5.0f ||
      !isfinite(s.pressureTauSec) || s.pressureTauSec < 0.0f || s.pressureTauSec > 5.0f ||
      s.gyroBiasCalibrated > 1 || s.ms5803Variant > 2 ||
      !isfinite(s.depthSensorOffsetCm) || fabsf(s.depthSensorOffsetCm) > 50.0f ||
      !isfinite(s.rollTrimTargetDeg) || fabsf(s.rollTrimTargetDeg) > 30.0f ||
      !isfinite(s.pitchTrimTargetDeg) || fabsf(s.pitchTrimTargetDeg) > 30.0f ||
      s.testPowerPercent < 1 || s.testPowerPercent > 50 ||
      s.testDurationMs < 100 || s.testDurationMs > 2000 ||
      !validPidGains(s.pidDepth) || !validPidGains(s.pidRoll) ||
      !validPidGains(s.pidPitch)) {
    return false;
  }

  for (size_t i = 0; i < 3; ++i) {
    if (!isfinite(s.gyroBiasDps[i]) || fabsf(s.gyroBiasDps[i]) > 50.0f) return false;
  }
  if (s.robotName[0] == '\0' || s.blePin[0] == '\0') return false;
  for (size_t i = 0; i < THRUSTER_COUNT; ++i) {
    const ThrusterConfig& t = s.thrusters[i];
    if (t.pin < 2 || t.pin > 22 ||
        t.pulseMin < 800 || t.pulseMin > 1400 ||
        t.pulseNeutral < 1400 || t.pulseNeutral > 1600 ||
        t.pulseMax < 1600 || t.pulseMax > 2200 ||
        t.pulseMin >= t.pulseNeutral || t.pulseNeutral >= t.pulseMax ||
        t.reverse > 1 || !isfinite(t.trim) || t.trim < 0.1f || t.trim > 2.5f) {
      return false;
    }
    for (size_t j = 0; j < i; ++j) {
      if (s.thrusters[j].pin == t.pin) {
        return false;
      }
    }
  }
  return true;
}

inline uint32_t calculateChecksum(const Settings& s) {
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&s);
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < offsetof(Settings, checksum); ++i) {
    hash = (hash ^ bytes[i]) * 16777619u;
  }
  return hash;
}

inline void loadDefaults(Settings& s) {
  memset(&s, 0, sizeof(s));
  s.magic = CONFIG_MAGIC;
  s.version = CONFIG_VERSION;
  s.powerLimitPercent = DEFAULT_POWER_LIMIT_PERCENT;

  for (size_t i = 0; i < THRUSTER_COUNT; ++i) {
    s.thrusters[i].pin = DEFAULT_THRUSTER_PINS[i];
    s.thrusters[i].pulseMin = DEFAULT_PULSE_MIN_US;
    s.thrusters[i].pulseNeutral = DEFAULT_PULSE_NEUTRAL_US;
    s.thrusters[i].pulseMax = DEFAULT_PULSE_MAX_US;
    s.thrusters[i].reverse = DEFAULT_THRUSTER_REVERSE[i];
    s.thrusters[i].trim = DEFAULT_THRUSTER_TRIM[i];
  }

  s.pidDepth.kp = DEFAULT_PID_DEPTH_KP;
  s.pidDepth.ki = DEFAULT_PID_DEPTH_KI;
  s.pidDepth.kd = DEFAULT_PID_DEPTH_KD;

  s.pidRoll.kp = DEFAULT_PID_ROLL_KP;
  s.pidRoll.ki = DEFAULT_PID_ROLL_KI;
  s.pidRoll.kd = DEFAULT_PID_ROLL_KD;

  s.pidPitch.kp = DEFAULT_PID_PITCH_KP;
  s.pidPitch.ki = DEFAULT_PID_PITCH_KI;
  s.pidPitch.kd = DEFAULT_PID_PITCH_KD;

  s.pitchOffset = 0.0f;
  s.rollOffset = 0.0f;
  s.depthZeroPressureMbar = 1013.25f;
  s.depthZeroCalibrated = 0;
  s.waterDensity = 1000.0f;

  s.autoRunEnabled = 0;
  s.autoRunDelaySec = 10;
  s.autoRunTareSec = DEFAULT_AUTORUN_TARE_SEC;
  s.autoRunLevelSec = DEFAULT_AUTORUN_LEVEL_SEC;
  s.autoDepthTareOnBoot = 0;
  s.autoImuLevelOnBoot = 0;

  s.escDeadbandUs = DEFAULT_ESC_DEADBAND_US;
  s.diffHorizTrim = DEFAULT_DIFF_HORIZ_TRIM;
  s.diffVertTrim = DEFAULT_DIFF_VERT_TRIM;

  strncpy(s.robotName, "TERU01", sizeof(s.robotName) - 1);
  strncpy(s.blePin, "0000", sizeof(s.blePin) - 1);
  s.escBeepEnabled = 1;
  s.telemetryHz = 5;
  s.logHz = 10;
  s.maxDepthCm = 200.0f;
  s.maxTiltDeg = 60.0f;
  s.maxMissionSec = 600;
  s.batteryMinV = 0.0f;
  s.abortAction = 0;
  s.poolDepthCm = 200.0f;
  s.yawDampKp = 0.30f;
  s.yawRateMaxDps = 60.0f;
  s.buoyancyBiasPercent = 0.0f;
  s.depthToleranceCm = 5.0f;
  s.surfaceThresholdCm = 10.0f;
  s.diveThresholdCm = 20.0f;
  s.rampPercentPerSec = 120.0f;
  s.integralLimitDepth = 50.0f;
  s.integralLimitRoll = 30.0f;
  s.pidOutputDeadband = 0.5f;
  s.attitudeTauSec = 0.5f;
  s.pressureTauSec = 0.15f;
  s.gyroBiasDps[0] = s.gyroBiasDps[1] = s.gyroBiasDps[2] = 0.0f;
  s.gyroBiasCalibrated = 0;
  s.ms5803Variant = 0;
  s.depthSensorOffsetCm = 0.0f;
  s.rollTrimTargetDeg = 0.0f;
  s.pitchTrimTargetDeg = 0.0f;
  s.testPowerPercent = 15;
  s.testDurationMs = 2000;

  s.checksum = calculateChecksum(s);
}

inline bool saveSettings(Settings& s) {
  if (!validSettings(s)) {
    return false;
  }
  s.magic = CONFIG_MAGIC;
  s.version = CONFIG_VERSION;
  s.checksum = calculateChecksum(s);
  EEPROM.begin(sizeof(Settings));
  EEPROM.put(0, s);
  return EEPROM.commit();
}

// Layout EEPROM versi 8 persis seperti firmware lama, untuk migrasi aman.
struct SettingsV8 {
  uint32_t magic;
  uint8_t version;
  uint8_t powerLimitPercent;
  ThrusterConfig thrusters[THRUSTER_COUNT];
  PidGains pidDepth;
  PidGains pidRoll;
  PidGains pidPitch;
  float pitchOffset;
  float rollOffset;
  float depthZeroPressureMbar;
  uint8_t depthZeroCalibrated;
  float waterDensity;
  uint8_t autoRunEnabled;
  uint8_t autoRunDelaySec;
  uint8_t autoRunTareSec;
  uint8_t autoRunLevelSec;
  uint16_t escDeadbandUs;
  float diffHorizTrim;
  float diffVertTrim;
  uint8_t autoDepthTareOnBoot;
  uint8_t autoImuLevelOnBoot;
  uint32_t checksum;
};

inline uint32_t checksumBytes(const void* data, size_t length) {
  const uint8_t* bytes = static_cast<const uint8_t*>(data);
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < length; ++i) {
    hash = (hash ^ bytes[i]) * 16777619u;
  }
  return hash;
}

inline bool loadSettings(Settings& s) {
  EEPROM.begin(sizeof(Settings));
  EEPROM.get(0, s);
  if (s.magic == CONFIG_MAGIC && s.version == CONFIG_VERSION &&
      s.checksum == calculateChecksum(s)) {
    if (!validSettings(s)) {
      loadDefaults(s);
      return false;
    }
    return true;
  }

  // Migrasi v8 -> v9: verifikasi checksum lama dulu, salin field per field.
  SettingsV8 old{};
  EEPROM.get(0, old);
  if (old.magic == CONFIG_MAGIC && old.version == 8 &&
      old.checksum == checksumBytes(&old, offsetof(SettingsV8, checksum))) {
    Settings migrated{};
    loadDefaults(migrated);
    migrated.powerLimitPercent = old.powerLimitPercent;
    for (size_t i = 0; i < THRUSTER_COUNT; ++i) migrated.thrusters[i] = old.thrusters[i];
    migrated.pidDepth = old.pidDepth;
    migrated.pidRoll = old.pidRoll;
    migrated.pidPitch = old.pidPitch;
    migrated.pitchOffset = old.pitchOffset;
    migrated.rollOffset = old.rollOffset;
    migrated.depthZeroPressureMbar = old.depthZeroPressureMbar;
    migrated.depthZeroCalibrated = old.depthZeroCalibrated;
    migrated.waterDensity = old.waterDensity;
    migrated.autoRunEnabled = old.autoRunEnabled;
    migrated.autoRunDelaySec = old.autoRunDelaySec;
    migrated.autoRunTareSec = old.autoRunTareSec;
    migrated.autoRunLevelSec = old.autoRunLevelSec;
    migrated.escDeadbandUs = old.escDeadbandUs;
    migrated.diffHorizTrim = old.diffHorizTrim;
    migrated.diffVertTrim = old.diffVertTrim;
    migrated.autoDepthTareOnBoot = old.autoDepthTareOnBoot;
    migrated.autoImuLevelOnBoot = old.autoImuLevelOnBoot;
    if (!validSettings(migrated)) {
      loadDefaults(s);
      return false;
    }
    s = migrated;
    return saveSettings(s);
  }

  // Versi lebih lama dari v8 tidak dimigrasi membabi buta: layout-nya tidak
  // terverifikasi. Pakai bawaan aman dan laporkan gagal agar terlihat.
  loadDefaults(s);
  return false;
}

}  // namespace Config
