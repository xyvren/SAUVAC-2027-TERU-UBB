#pragma once

#include <Arduino.h>
#include "config.h"

// Jembatan antara modul Bluetooth dan inti kontrol di main.cpp.
namespace App {

Config::Settings& settings();
Config::Settings& pendingSettings();
bool pendingDirty();
void markPendingDirty();

const char* modeName();  // servis, hitung_mundur, misi, abort, selesai
bool isDisarmed();
bool isBusy();  // misi/hitung mundur/abort berjalan
int countdownRemainingSec();
const char* abortReason();

void emergencyStop(const char* reason);
bool startTestMotor(int motorId, float powerPercent, String& message);
bool startTestDirection(const char* direction, float powerPercent, String& message);
void stopTest();
bool armAutorun(String& message);
bool calibrate(const char* kind, String& message);  // depth, level, gyro

bool applyPending(String& message);
bool savePending(String& message);
void discardPending();
bool defaultsPending(const char* group, String& message);

// Isi status tanpa kurung kurawal, untuk status.get dan telemetri.
String statusFieldsJson();

void onBleConnected();
void onBleDisconnected();

}  // namespace App
