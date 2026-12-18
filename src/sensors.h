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
  float pitch;
  float roll;

  float pressureMbar;
  float temperatureC;
  float depthCm;

  uint32_t lastUpdateMs;
  uint32_t imuLastMs;
  uint32_t pressureLastMs;
  uint32_t sampleCount;
  uint32_t imuSampleCount;
  uint32_t pressureSampleCount;
  bool submerged;
};

void begin();
void update(const Config::Settings& settings);
void snapshot(SensorData& dest);

bool calibrateDepthZeroStable(Config::Settings& settings, uint32_t timeoutMs = 4000);
bool calibrateImuLevelStable(Config::Settings& settings, uint32_t timeoutMs = 4000);
bool calibrateGyroBiasStable(Config::Settings& settings, uint32_t timeoutMs = 4000);
bool robotStableForCalibration(const SensorData& s);

}
