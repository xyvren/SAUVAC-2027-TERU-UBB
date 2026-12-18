#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>

namespace Mission {

enum class Action {
  DIVE,
  FORWARD,
  BACKWARD,
  TURN,
  SWAY_LEFT,
  SWAY_RIGHT,
  HOVER,
  SURFACE,
  MOTOR_1,
  MOTOR_2,
  MOTOR_3,
  MOTOR_4,
  MOTOR_5,
  MOTOR_6,
  ALL_MOTORS,
  UNKNOWN
};

struct StepOverrides {
  uint8_t mask;
  float pidDepthKp;
  float pidDepthKi;
  float pidDepthKd;
  float buoyancyBiasPercent;
  float yawDampKp;
};

struct Step {
  uint16_t stepNum;
  char name[36];
  Action action;
  float power;
  float durationSec;
  float targetCm;
  uint8_t motorMask;
  StepOverrides overrides;
};

constexpr size_t MAX_STEPS = 32;
constexpr const char* JALUR_FILE = "/jalur.json";

bool begin();
bool loadFromFile(const char* path = JALUR_FILE);
bool saveDefaultFile(const char* path = JALUR_FILE);
bool saveJsonString(const String& jsonStr, String& errMessage);

size_t getStepCount();
const Step* getStep(size_t index);
float getTotalDurationSec();
float getMaxPowerPercent();

const char* actionToString(Action act);
Action stringToAction(const String& str);
uint8_t getDefaultMotorMask(Action act, float targetCm = 0.0f);
void maskToString(uint8_t mask, char* out, size_t outSize);
String toJsonString();

}
