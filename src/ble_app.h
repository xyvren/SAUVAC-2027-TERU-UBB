#pragma once

#include <Arduino.h>

namespace BleApp {

constexpr const char* PROTOCOL_VERSION = "1.0";
constexpr const char* FIRMWARE_VERSION = "0.2.0-bluetooth";

void begin();
void update();
bool connected();

void setRadioEnabled(bool enabled);
bool radioEnabled();
void notifyTelemetry(const String& json);

}
