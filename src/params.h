#pragma once

#include <Arduino.h>
#include "config.h"

// Registry parameter: satu-satunya sumber daftar parameter untuk aplikasi.
// Aplikasi membangun halaman parameter dari param.list, jadi menambah
// parameter di sini otomatis menampilkannya di HP.
namespace Params {

enum class Apply : uint8_t { LIVE, IDLE_ONLY, REBOOT, READONLY };

struct Def {
  const char* name;
  const char* label;
  const char* group;
  const char* type;  // float, int, bool, enum
  const char* unit;
  float minValue;
  float maxValue;
  float defaultValue;
  Apply apply;
  const char* help;
  const char* options;  // enum: pilihan dipisah koma
  size_t offset;        // offset field di Settings, SIZE_MAX = khusus
  uint8_t kind;         // 0 float, 1 uint8, 2 uint16, 3 bool, 4 enum, 5 pin
};

const Def* table(size_t& count);
const Def* find(const char* name);
float getValue(const Def& def, const Config::Settings& s);
bool setValue(const Def& def, Config::Settings& s, float value);
const char* applyName(Apply apply);
// JSON param.list lengkap (value dari aktif, pending dari pending).
String listJson(const Config::Settings& active, const Config::Settings& pending);
String oneJson(const Def& def, const Config::Settings& active,
               const Config::Settings& pending);

}  // namespace Params
