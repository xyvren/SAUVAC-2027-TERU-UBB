#pragma once

#include <Arduino.h>
#include <stdint.h>
#include "config.h"

namespace Sensors {

struct SensorData {
  bool i2cReady;
  bool imuReady;
  bool pressureReady;

  float accelG[3];
  float gyroDps[3];
  float rawPitch;
  float rawRoll;
  float pitch;        // Level-compensated pitch (deg)
  float roll;         // Level-compensated roll (deg)

  float pressureMbar;
  float temperatureC;
  float depthCm;

  uint32_t lastUpdateMs;      // Terakhir ada sampel sensor apa pun yang berhasil
  uint32_t imuLastMs;         // Sampel IMU berhasil terakhir
  uint32_t pressureLastMs;    // Sampel tekanan berhasil terakhir
  uint32_t sampleCount;
  uint32_t imuSampleCount;
  uint32_t pressureSampleCount;
  bool submerged;             // Histeresis ambang selam/permukaan
};

void begin();
void update(const Config::Settings& settings);
void snapshot(SensorData& dest);
// Kalibrasi stabil: rata-rata banyak sampel, menolak bila robot bergerak.
// Mengembalikan false tanpa mengubah settings bila tidak stabil.
bool calibrateDepthZeroStable(Config::Settings& settings, uint32_t timeoutMs = 4000);
bool calibrateImuLevelStable(Config::Settings& settings, uint32_t timeoutMs = 4000);
bool calibrateGyroBiasStable(Config::Settings& settings, uint32_t timeoutMs = 4000);
bool robotStableForCalibration(const SensorData& s);

}  // namespace Sensors
