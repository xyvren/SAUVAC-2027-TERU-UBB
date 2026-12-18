#pragma once

#include <Arduino.h>
#include "config.h"

namespace App {

Config::Settings& settings();
Config::Settings& pendingSettings();
bool pendingDirty();
void markPendingDirty();

const char* modeName();
bool isDisarmed();
bool isBusy();
int countdownRemainingSec();
const char* abortReason();

void emergencyStop(const char* reason);
bool startTestMotor(int motorId, float powerPercent, String& message);
bool startTestDirection(const char* direction, float powerPercent, String& message);
void stopTest();
bool armAutorun(String& message);
bool calibrate(const char* kind, String& message);

bool applyPending(String& message);
bool savePending(String& message);
void discardPending();
bool defaultsPending(const char* group, String& message);

String statusFieldsJson();

void onBleConnected();
void onBleDisconnected();

}
