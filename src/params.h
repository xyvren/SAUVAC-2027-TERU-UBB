#pragma once

#include <Arduino.h>
#include "config.h"

namespace Params {

enum class Apply : uint8_t { LIVE, IDLE_ONLY, REBOOT, READONLY };

struct Def {
  const char* name;
  const char* label;
  const char* group;
  const char* type;
  const char* unit;
  float minValue;
  float maxValue;
  float defaultValue;
  Apply apply;
  const char* help;
  const char* options;
  size_t offset;
  uint8_t kind;
};

const Def* table(size_t& count);
const Def* find(const char* name);
float getValue(const Def& def, const Config::Settings& s);
bool setValue(const Def& def, Config::Settings& s, float value);
const char* applyName(Apply apply);

String listJson(const Config::Settings& active, const Config::Settings& pending);
String oneJson(const Def& def, const Config::Settings& active,
               const Config::Settings& pending);

}
