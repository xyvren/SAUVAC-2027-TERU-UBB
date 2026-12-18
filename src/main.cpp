#include <Arduino.h>
#include <Servo.h>
#include <hardware/watchdog.h>
#include <math.h>
#include <string.h>

#include "app.h"
#include "blackbox.h"
#include "ble_app.h"
#include "config.h"
#include "mission.h"
#include "params.h"
#include "sensors.h"

// Firmware SAUVAC mode servis Bluetooth.
// Wi-Fi, simulator/HIL, injeksi sensor, dan CLI perintah bebas sudah dihapus.
// Serial hanya keluaran log, bukan jalur perintah.

namespace {

Config::Settings settings{};
Config::Settings pending{};
bool pendingIsDirty = false;
Servo thrusters[Config::THRUSTER_COUNT];
uint16_t currentPulse[Config::THRUSTER_COUNT];
float currentPercent[Config::THRUSTER_COUNT] = {};
bool outputsReady = false;

enum class Mode { SERVICE, COUNTDOWN, MISSION, ABORT_SURFACE };
Mode mode = Mode::SERVICE;
char abortReasonText[64] = "-";
uint32_t missionStartedMs = 0;
uint32_t abortStartedMs = 0;
size_t currentStepIndex = 0;
uint32_t stepStartedMs = 0;
uint32_t stepTargetStableSinceMs = 0;
float lockedDepthCm = 0.0f;
float depthIntegral = 0.0f;
float rollIntegral = 0.0f;
float previousDepthCm = 0.0f;
float depthRateFiltered = 0.0f;
uint32_t lastLogMs = 0;
uint32_t lastTelemetryMs = 0;
uint32_t lastOutputMs = 0;

// Hitung mundur autorun
uint32_t countdownStartedMs = 0;
bool countdownCalibrated = false;
float countdownStartPressure = 0.0f;

// Mode Tes: sesi keras maksimum durasi parameter, tidak bisa diperpanjang
// dengan mengirim perintah berulang.
uint32_t testStartedMs = 0;
uint32_t testUntilMs = 0;
int testMotorId = 0;  // 1..6, 0 = arah gerakan
float testAxes[Config::AXIS_COUNT] = {};
uint16_t testPulse = 1500;
bool testNeedsRelease = false;

// Bunyi ESC pola beep, hanya disarmed dan pulsa netral.
int beepRemaining = 0;
uint32_t beepPhaseUntilMs = 0;
bool beepDetached = false;

constexpr uint32_t OUTPUT_INTERVAL_MS = 20;  // loop kontrol 50 Hz
constexpr uint32_t SENSOR_STALE_MS = 500;

void logLine(const char* tag, const String& message) {
  Serial.print("[");
  Serial.print(tag);
  Serial.print("] ");
  Serial.println(message);
}

void stopAllThrusters() {
  for (size_t i = 0; i < Config::THRUSTER_COUNT; ++i) {
    if (thrusters[i].attached()) {
      thrusters[i].writeMicroseconds(settings.thrusters[i].pulseNeutral);
    }
    currentPulse[i] = settings.thrusters[i].pulseNeutral;
    currentPercent[i] = 0.0f;
  }
}

bool attachThrusters() {
  for (size_t i = 0; i < Config::THRUSTER_COUNT; ++i) {
    const auto& t = settings.thrusters[i];
    if (thrusters[i].attach(t.pin, 750, 2250, t.pulseNeutral) < 0) {
      for (size_t j = 0; j < i; ++j) thrusters[j].detach();
      outputsReady = false;
      return false;
    }
    thrusters[i].writeMicroseconds(t.pulseNeutral);
    currentPulse[i] = t.pulseNeutral;
  }
  outputsReady = true;
  return true;
}

// Trim diterapkan SEBELUM jepitan akhir limit daya (perbaikan F5):
// hasil akhir tidak pernah melewati powerLimitPercent.
uint16_t calculateTargetPulse(size_t index, float powerPercent) {
  const auto& t = settings.thrusters[index];
  const float limit = static_cast<float>(settings.powerLimitPercent);
  float frac = (powerPercent / 100.0f) * t.trim;
  frac = constrain(frac, -limit / 100.0f, limit / 100.0f);
  if (fabsf(frac) < 0.0001f) return t.pulseNeutral;
  if (t.reverse) frac = -frac;

  const uint16_t deadband = min(settings.escDeadbandUs, static_cast<uint16_t>(80));
  int32_t delta = 0;
  if (frac > 0.0f) {
    const int32_t span = static_cast<int32_t>(t.pulseMax) - t.pulseNeutral;
    delta = span > deadband
                ? static_cast<int32_t>(deadband) + lroundf(frac * (span - deadband))
                : lroundf(frac * span);
  } else {
    const int32_t span = static_cast<int32_t>(t.pulseNeutral) - t.pulseMin;
    delta = span > deadband
                ? -static_cast<int32_t>(deadband) + lroundf(frac * (span - deadband))
                : lroundf(frac * span);
  }
  const int32_t pulse = static_cast<int32_t>(t.pulseNeutral) + delta;
  return static_cast<uint16_t>(
      constrain(pulse, static_cast<int32_t>(t.pulseMin),
                static_cast<int32_t>(t.pulseMax)));
}

// Mixer dengan normalisasi saturasi (prioritas terjaga karena semua sumbu
// diskala bersama) dan ramp per thruster (perbaikan F6).
void updateThrusters(const float axes[Config::AXIS_COUNT], float dt,
                     uint8_t motorMask = 0x3F) {
  const float cap = static_cast<float>(settings.powerLimitPercent);
  const float portMult = 1.0f + settings.diffHorizTrim * 0.01f;
  const float stbdMult = 1.0f - settings.diffHorizTrim * 0.01f;
  const float t5Mult = 1.0f + settings.diffVertTrim * 0.01f;
  const float t6Mult = 1.0f - settings.diffVertTrim * 0.01f;
  const float mult[Config::THRUSTER_COUNT] = {portMult, stbdMult, portMult,
                                              stbdMult, t5Mult, t6Mult};

  float net[Config::THRUSTER_COUNT];
  float peak = 0.0f;
  for (size_t i = 0; i < Config::THRUSTER_COUNT; ++i) {
    net[i] = 0.0f;
    if (motorMask & (1U << i)) {
      for (size_t a = 0; a < Config::AXIS_COUNT; ++a) {
        net[i] += Config::DEFAULT_MIXER[i][a] * axes[a];
      }
      net[i] *= mult[i];
    }
    peak = max(peak, fabsf(net[i]));
  }
  if (peak > cap && peak > 0.0f) {
    const float scale = cap / peak;
    for (float& value : net) value *= scale;
  }

  const float maxStep = settings.rampPercentPerSec > 0.0f
                            ? settings.rampPercentPerSec * dt
                            : 1000.0f;
  for (size_t i = 0; i < Config::THRUSTER_COUNT; ++i) {
    float target = constrain(net[i], -cap, cap);
    float next = currentPercent[i] +
                 constrain(target - currentPercent[i], -maxStep, maxStep);
    currentPercent[i] = next;
    const uint16_t pulse = calculateTargetPulse(i, next);
    thrusters[i].writeMicroseconds(pulse);
    currentPulse[i] = pulse;
  }
}

bool sensorsFresh(const Sensors::SensorData& s, uint32_t now) {
  return s.imuReady && s.pressureReady && s.imuSampleCount > 0 &&
         s.pressureSampleCount > 0 && now - s.imuLastMs <= SENSOR_STALE_MS &&
         now - s.pressureLastMs <= SENSOR_STALE_MS;
}

void requestBeep(int count) {
  if (!settings.escBeepEnabled || !outputsReady || mode != Mode::SERVICE) return;
  beepRemaining = count;
  beepPhaseUntilMs = 0;
  beepDetached = false;
}

// ESC berbunyi dari urutan inisialisasi pada pulsa netral: lepas sinyal
// sebentar lalu pasang lagi di netral. Tidak pernah perintah throttle.
// Kemampuan bunyi bergantung firmware ESC, wajib diuji di meja.
void updateBeep(uint32_t now) {
  if (beepRemaining <= 0) return;
  if (mode != Mode::SERVICE) {
    beepRemaining = 0;
    if (beepDetached) {
      attachThrusters();
      beepDetached = false;
    }
    return;
  }
  if (now < beepPhaseUntilMs) return;
  if (!beepDetached) {
    stopAllThrusters();
    for (auto& servo : thrusters) servo.detach();
    beepDetached = true;
    beepPhaseUntilMs = now + 150;
  } else {
    attachThrusters();
    stopAllThrusters();
    beepDetached = false;
    beepRemaining--;
    beepPhaseUntilMs = now + 250;
  }
}

void finishToService(const char* reason, bool aborted) {
  BlackBox::finish(reason);
  stopAllThrusters();
  mode = Mode::SERVICE;
  testUntilMs = 0;
  BleApp::setRadioEnabled(true);
  logLine(aborted ? "ABORT" : "SELESAI", reason);
  if (aborted) requestBeep(3);
}

void abortMission(const char* reason, uint32_t now) {
  strncpy(abortReasonText, reason, sizeof(abortReasonText) - 1);
  BlackBox::event(now - missionStartedMs, reason);
  if (settings.abortAction == 0 && mode == Mode::MISSION) {
    mode = Mode::ABORT_SURFACE;
    abortStartedMs = now;
    logLine("ABORT", String(reason) + " - naik ke permukaan");
  } else {
    finishToService(reason, true);
  }
}

float depthHoldHeave(const Sensors::SensorData& sensor, float targetCm,
                     float dt, const Mission::Step* step) {
  float kp = settings.pidDepth.kp;
  float ki = settings.pidDepth.ki;
  float kd = settings.pidDepth.kd;
  float bias = settings.buoyancyBiasPercent;
  if (step) {
    if (step->overrides.mask & 1) kp = step->overrides.pidDepthKp;
    if (step->overrides.mask & 2) ki = step->overrides.pidDepthKi;
    if (step->overrides.mask & 4) kd = step->overrides.pidDepthKd;
    if (step->overrides.mask & 8) bias = step->overrides.buoyancyBiasPercent;
  }
  const float error = targetCm - sensor.depthCm;
  depthIntegral = constrain(depthIntegral + error * dt,
                            -settings.integralLimitDepth,
                            settings.integralLimitDepth);
  const float rawRate = dt > 0.001f ? (sensor.depthCm - previousDepthCm) / dt : 0.0f;
  depthRateFiltered += 0.2f * (rawRate - depthRateFiltered);
  previousDepthCm = sensor.depthCm;
  float output = kp * error + ki * depthIntegral - kd * depthRateFiltered + bias;
  if (fabsf(output - bias) < settings.pidOutputDeadband) output = bias;
  return output;
}

float rollOutput(const Sensors::SensorData& sensor, float dt) {
  const float error = settings.rollTrimTargetDeg - sensor.roll;
  rollIntegral = constrain(rollIntegral + error * dt,
                           -settings.integralLimitRoll,
                           settings.integralLimitRoll);
  float output = settings.pidRoll.kp * error + settings.pidRoll.ki * rollIntegral -
                 settings.pidRoll.kd * sensor.gyroDps[0];
  if (fabsf(output) < settings.pidOutputDeadband) output = 0.0f;
  return output;
}

float yawDamping(const Sensors::SensorData& sensor, const Mission::Step* step) {
  float kp = settings.yawDampKp;
  if (step && (step->overrides.mask & 16)) kp = step->overrides.yawDampKp;
  float output = -kp * sensor.gyroDps[2];
  if (fabsf(sensor.gyroDps[2]) > settings.yawRateMaxDps) output *= 2.0f;
  return output;
}

void startMissionNow(uint32_t now) {
  mode = Mode::MISSION;
  missionStartedMs = now;
  currentStepIndex = 0;
  stepStartedMs = now;
  stepTargetStableSinceMs = 0;
  depthIntegral = 0.0f;
  rollIntegral = 0.0f;
  Sensors::SensorData sensor{};
  Sensors::snapshot(sensor);
  previousDepthCm = sensor.depthCm;
  depthRateFiltered = 0.0f;
  const Mission::Step* step = Mission::getStep(0);
  lockedDepthCm = step && step->targetCm > 0.0f ? step->targetCm : 0.0f;
  // Radio mati selama misi, log kotak hitam mulai merekam.
  BleApp::setRadioEnabled(false);
  BlackBox::startMission(Params::listJson(settings, settings),
                         Mission::toJsonString());
  BlackBox::event(0, "misi mulai");
  logLine("MISI", "Bluetooth mati, misi otonom berjalan");
}

void updateCountdown(uint32_t now) {
  stopAllThrusters();
  Sensors::SensorData sensor{};
  Sensors::snapshot(sensor);
  const uint32_t elapsedSec = (now - countdownStartedMs) / 1000;
  const int remaining = static_cast<int>(settings.autoRunDelaySec) -
                        static_cast<int>(elapsedSec);

  // Batal bila robot diangkat atau dimiringkan ekstrem selama hitung mundur.
  if (sensor.imuReady &&
      (fabsf(sensor.roll) > settings.maxTiltDeg ||
       fabsf(sensor.pitch) > settings.maxTiltDeg)) {
    strncpy(abortReasonText, "autorun batal: robot miring ekstrem",
            sizeof(abortReasonText) - 1);
    finishToService(abortReasonText, true);
    return;
  }
  if (countdownStartPressure > 0.0f && sensor.pressureReady &&
      countdownStartPressure - sensor.pressureMbar > 8.0f) {
    strncpy(abortReasonText, "autorun batal: robot diangkat dari air",
            sizeof(abortReasonText) - 1);
    finishToService(abortReasonText, true);
    return;
  }

  if (!countdownCalibrated && remaining <= settings.autoRunTareSec) {
    // Tare stabil di akhir jeda (Bab 8B): robot mengapung bebas, bacaan
    // dirata-rata, bukan reset membabi buta saat power menyala.
    Config::Settings calibrated = settings;
    const bool depthOk = Sensors::calibrateDepthZeroStable(calibrated, 3500);
    const bool levelOk = depthOk && Sensors::calibrateImuLevelStable(calibrated, 3500);
    const bool gyroOk = levelOk && Sensors::calibrateGyroBiasStable(calibrated, 3500);
    if (!depthOk || !levelOk || !gyroOk || !Config::saveSettings(calibrated)) {
      strncpy(abortReasonText, "autorun batal: kalibrasi permukaan tidak stabil",
              sizeof(abortReasonText) - 1);
      finishToService(abortReasonText, true);
      return;
    }
    settings = calibrated;
    pending = settings;
    pendingIsDirty = false;
    countdownCalibrated = true;
    logLine("AUTORUN", "Tare kedalaman, level, dan bias gyro selesai");
  }

  if (remaining <= 0) {
    Sensors::snapshot(sensor);
    if (!countdownCalibrated || Mission::getStepCount() == 0 || !outputsReady ||
        !sensorsFresh(sensor, now) || !settings.depthZeroCalibrated ||
        Mission::getTotalDurationSec() > settings.maxMissionSec) {
      strncpy(abortReasonText, "autorun batal: preflight gagal",
              sizeof(abortReasonText) - 1);
      finishToService(abortReasonText, true);
      return;
    }
    for (size_t i = 0; i < Mission::getStepCount(); ++i) {
      const Mission::Step* step = Mission::getStep(i);
      if (step->targetCm > settings.poolDepthCm) {
        strncpy(abortReasonText, "autorun batal: target melewati kedalaman kolam",
                sizeof(abortReasonText) - 1);
        finishToService(abortReasonText, true);
        return;
      }
    }
    startMissionNow(now);
  }
}

void updateMission(float dt, uint32_t now) {
  Sensors::SensorData sensor{};
  Sensors::snapshot(sensor);
  const uint32_t missionElapsedMs = now - missionStartedMs;

  if (!outputsReady || !sensorsFresh(sensor, now) ||
      !settings.depthZeroCalibrated) {
    abortMission("abort: sensor tidak segar atau keluaran tidak siap", now);
    return;
  }
  if (sensor.depthCm > settings.maxDepthCm) {
    abortMission("abort: melewati batas kedalaman", now);
    return;
  }
  if (fabsf(sensor.roll) > settings.maxTiltDeg ||
      fabsf(sensor.pitch) > settings.maxTiltDeg) {
    abortMission("abort: melewati batas kemiringan", now);
    return;
  }
  if (missionElapsedMs > static_cast<uint32_t>(settings.maxMissionSec) * 1000UL) {
    abortMission("abort: melewati batas total durasi misi", now);
    return;
  }
  if (currentStepIndex >= Mission::getStepCount()) {
    finishToService("semua langkah misi selesai", false);
    return;
  }

  const Mission::Step* step = Mission::getStep(currentStepIndex);
  const uint32_t stepElapsedMs = now - stepStartedMs;
  bool stepDone = stepElapsedMs >= static_cast<uint32_t>(step->durationSec * 1000.0f);
  // Syarat selesai nyata untuk menyelam/naik, bukan hanya waktu (F9).
  if (!stepDone && step->action == Mission::Action::DIVE && step->targetCm > 0.0f &&
      fabsf(sensor.depthCm - step->targetCm) <= settings.depthToleranceCm) {
    if (stepTargetStableSinceMs == 0) stepTargetStableSinceMs = now;
    stepDone = now - stepTargetStableSinceMs >= 1000;
  } else if (!stepDone && step->action == Mission::Action::SURFACE &&
             sensor.depthCm < settings.surfaceThresholdCm && stepElapsedMs > 1000) {
    stepDone = true;
  } else if (step->action != Mission::Action::DIVE) {
    stepTargetStableSinceMs = 0;
  }

  if (stepDone) {
    char eventText[96];
    snprintf(eventText, sizeof(eventText), "langkah %u selesai: %s",
             static_cast<unsigned>(currentStepIndex + 1), step->name);
    BlackBox::event(missionElapsedMs, eventText);
    currentStepIndex++;
    stepStartedMs = now;
    stepTargetStableSinceMs = 0;
    depthIntegral = 0.0f;
    if (currentStepIndex >= Mission::getStepCount()) {
      finishToService("semua langkah misi selesai", false);
      return;
    }
    step = Mission::getStep(currentStepIndex);
    if (step->targetCm > 0.0f) lockedDepthCm = step->targetCm;
  }

  const float cap = static_cast<float>(settings.powerLimitPercent);
  const float power = constrain(step->power, 0.0f, cap);
  float surge = 0.0f, sway = 0.0f, heave = 0.0f, yaw = 0.0f;
  const bool holdDepth = lockedDepthCm > 0.0f &&
                         step->action != Mission::Action::SURFACE;
  switch (step->action) {
    case Mission::Action::DIVE:
      heave = holdDepth ? depthHoldHeave(sensor, lockedDepthCm, dt, step) : power;
      break;
    case Mission::Action::FORWARD: surge = power; break;
    case Mission::Action::BACKWARD: surge = -power; break;
    case Mission::Action::TURN: yaw = power; break;
    case Mission::Action::SWAY_LEFT: sway = -power; break;
    case Mission::Action::SWAY_RIGHT: sway = power; break;
    case Mission::Action::SURFACE:
      lockedDepthCm = 0.0f;
      heave = -power;
      break;
    case Mission::Action::HOVER:
    default: break;
  }
  if (holdDepth && step->action != Mission::Action::DIVE) {
    heave = depthHoldHeave(sensor, lockedDepthCm, dt, step);
  }
  if (step->action != Mission::Action::TURN) yaw += yawDamping(sensor, step);

  const float axes[Config::AXIS_COUNT] = {surge, sway, heave, yaw, 0.0f,
                                          rollOutput(sensor, dt)};
  // Langkah tes motor di dalam misi tidak dibuka lagi: motor mask saja.
  updateThrusters(axes, dt, step->motorMask);

  if (now - lastLogMs >= 1000UL / max<uint8_t>(settings.logHz, 1)) {
    lastLogMs = now;
    BlackBox::sample(missionElapsedMs, sensor.depthCm, lockedDepthCm,
                     sensor.roll, sensor.pitch, sensor.gyroDps[2],
                     static_cast<int>(currentStepIndex), currentPulse, 0.0f);
  }
}

void updateAbortSurface(float dt, uint32_t now) {
  Sensors::SensorData sensor{};
  Sensors::snapshot(sensor);
  const float axes[Config::AXIS_COUNT] = {
      0.0f, 0.0f, -static_cast<float>(settings.powerLimitPercent) * 0.6f,
      0.0f, 0.0f, 0.0f};
  updateThrusters(axes, dt);
  if ((sensor.pressureReady && sensor.depthCm < settings.surfaceThresholdCm) ||
      now - abortStartedMs > 15000) {
    finishToService(abortReasonText, true);
  }
}

void updateTest(float dt, uint32_t now) {
  if (testUntilMs == 0) return;
  if (now >= testUntilMs) {
    testUntilMs = 0;
    testNeedsRelease = true;
    stopAllThrusters();
    return;
  }
  if (testMotorId >= 1 && testMotorId <= 6) {
    for (size_t i = 0; i < Config::THRUSTER_COUNT; ++i) {
      const uint16_t pulse = static_cast<int>(i) == testMotorId - 1
                                 ? testPulse
                                 : settings.thrusters[i].pulseNeutral;
      thrusters[i].writeMicroseconds(pulse);
      currentPulse[i] = pulse;
    }
  } else {
    updateThrusters(testAxes, dt);
  }
}

bool startTestCommon(String& message) {
  if (!outputsReady) {
    message = "Keluaran thruster belum siap";
    return false;
  }
  if (mode != Mode::SERVICE) {
    message = "Mode Tes hanya di mode servis saat disarmed";
    return false;
  }
  if (testNeedsRelease) {
    message = "Lepas tombol tes dulu sebelum tes berikutnya";
    return false;
  }
  if (testUntilMs == 0) {
    testStartedMs = millis();
    const uint32_t duration = min<uint32_t>(settings.testDurationMs, 2000);
    testUntilMs = testStartedMs + duration;
  }
  return true;
}

}  // namespace

namespace App {

Config::Settings& settings() { return ::settings; }
Config::Settings& pendingSettings() { return ::pending; }
bool pendingDirty() { return pendingIsDirty; }
void markPendingDirty() { pendingIsDirty = true; }

const char* modeName() {
  switch (mode) {
    case Mode::COUNTDOWN: return "hitung_mundur";
    case Mode::MISSION: return "misi";
    case Mode::ABORT_SURFACE: return "abort";
    default: return "servis";
  }
}
bool isDisarmed() { return mode == Mode::SERVICE && testUntilMs == 0; }
bool isBusy() { return mode != Mode::SERVICE; }
int countdownRemainingSec() {
  if (mode != Mode::COUNTDOWN) return 0;
  const int elapsed = static_cast<int>((millis() - countdownStartedMs) / 1000);
  const int remaining = static_cast<int>(::settings.autoRunDelaySec) - elapsed;
  return remaining < 0 ? 0 : remaining;
}
const char* abortReason() { return abortReasonText; }

void emergencyStop(const char* reason) {
  strncpy(abortReasonText, reason, sizeof(abortReasonText) - 1);
  testUntilMs = 0;
  testNeedsRelease = false;
  if (mode == Mode::MISSION || mode == Mode::ABORT_SURFACE ||
      mode == Mode::COUNTDOWN) {
    finishToService(reason, true);
  } else {
    stopAllThrusters();
    mode = Mode::SERVICE;
  }
}

bool startTestMotor(int motorId, float powerPercent, String& message) {
  if (motorId < 1 || motorId > 6 || !isfinite(powerPercent)) {
    message = "Motor harus 1-6 dan daya harus angka";
    return false;
  }
  if (!startTestCommon(message)) return false;
  const float cap = min<float>(::settings.testPowerPercent,
                               ::settings.powerLimitPercent);
  const float power = constrain(powerPercent, -cap, cap);
  testMotorId = motorId;
  testPulse = calculateTargetPulse(static_cast<size_t>(motorId - 1), power);
  message = String("Tes T") + motorId + " berjalan, lepas tombol untuk berhenti";
  return true;
}

bool startTestDirection(const char* direction, float powerPercent,
                        String& message) {
  if (!isfinite(powerPercent)) {
    message = "Daya harus angka";
    return false;
  }
  float axes[Config::AXIS_COUNT] = {};
  const float cap = min<float>(::settings.testPowerPercent,
                               ::settings.powerLimitPercent);
  const float power = constrain(fabsf(powerPercent), 0.0f, cap);
  if (strcmp(direction, "menyelam") == 0) axes[2] = power;
  else if (strcmp(direction, "naik") == 0) axes[2] = -power;
  else if (strcmp(direction, "maju") == 0) axes[0] = power;
  else if (strcmp(direction, "mundur") == 0) axes[0] = -power;
  else if (strcmp(direction, "geser_kiri") == 0) axes[1] = -power;
  else if (strcmp(direction, "geser_kanan") == 0) axes[1] = power;
  else if (strcmp(direction, "putar_kiri") == 0) axes[3] = -power;
  else if (strcmp(direction, "putar_kanan") == 0) axes[3] = power;
  else {
    message = "Arah tes tidak dikenal";
    return false;
  }
  if (!startTestCommon(message)) return false;
  testMotorId = 0;
  memcpy(testAxes, axes, sizeof(testAxes));
  message = String("Tes arah ") + direction + " berjalan";
  return true;
}

void stopTest() {
  testUntilMs = 0;
  testNeedsRelease = false;
  if (mode == Mode::SERVICE) stopAllThrusters();
}

bool armAutorun(String& message) {
  if (mode != Mode::SERVICE || testUntilMs != 0) {
    message = "Robot tidak dalam mode servis disarmed";
    return false;
  }
  if (!outputsReady || Mission::getStepCount() == 0) {
    message = "Keluaran belum siap atau misi kosong";
    return false;
  }
  Sensors::SensorData sensor{};
  Sensors::snapshot(sensor);
  if (!sensorsFresh(sensor, millis())) {
    message = "Sensor IMU dan kedalaman belum segar";
    return false;
  }
  if (Mission::getTotalDurationSec() > ::settings.maxMissionSec) {
    message = "Total durasi misi melewati batas keselamatan";
    return false;
  }
  mode = Mode::COUNTDOWN;
  countdownStartedMs = millis();
  countdownCalibrated = false;
  countdownStartPressure = sensor.pressureMbar;
  message = String("Hitung mundur ") + ::settings.autoRunDelaySec +
            " detik, letakkan robot mengapung lalu lepas";
  return true;
}

bool calibrate(const char* kind, String& message) {
  if (!isDisarmed()) {
    message = "Kalibrasi hanya saat disarmed di mode servis";
    return false;
  }
  Config::Settings calibrated = ::settings;
  bool ok = false;
  if (strcmp(kind, "depth") == 0) ok = Sensors::calibrateDepthZeroStable(calibrated);
  else if (strcmp(kind, "level") == 0) ok = Sensors::calibrateImuLevelStable(calibrated);
  else if (strcmp(kind, "gyro") == 0) ok = Sensors::calibrateGyroBiasStable(calibrated);
  else {
    message = "Jenis kalibrasi tidak dikenal";
    return false;
  }
  if (!ok) {
    message = "Bacaan tidak stabil. Letakkan robot mengapung, lepas tangan, coba lagi";
    return false;
  }
  if (!Config::saveSettings(calibrated)) {
    message = "Gagal menyimpan kalibrasi ke EEPROM";
    return false;
  }
  ::settings = calibrated;
  ::pending = ::settings;
  pendingIsDirty = false;
  message = "Kalibrasi selesai dan tersimpan";
  requestBeep(1);
  return true;
}

bool applyPending(String& message) {
  if (!Config::validSettings(::pending)) {
    message = "Kumpulan parameter pending tidak sah";
    return false;
  }
  // Parameter reboot tetap pending sampai restart; sisanya diterapkan.
  Config::Settings next = ::pending;
  size_t count = 0;
  const Params::Def* defs = Params::table(count);
  for (size_t i = 0; i < count; ++i) {
    if (defs[i].apply == Params::Apply::REBOOT) {
      Params::setValue(defs[i], next, Params::getValue(defs[i], ::settings));
    }
  }
  ::settings = next;
  depthIntegral = 0.0f;
  rollIntegral = 0.0f;
  message = "Parameter diterapkan";
  return true;
}

bool savePending(String& message) {
  if (!applyPending(message)) return false;
  if (!Config::saveSettings(::settings)) {
    message = "Gagal menyimpan parameter ke EEPROM";
    return false;
  }
  ::pending = ::settings;
  pendingIsDirty = false;
  message = "Parameter diterapkan dan tersimpan";
  return true;
}

void discardPending() {
  ::pending = ::settings;
  pendingIsDirty = false;
}

bool defaultsPending(const char* group, String& message) {
  if (!isDisarmed()) {
    message = "Kembali ke bawaan hanya saat disarmed";
    return false;
  }
  Config::Settings defaults{};
  Config::loadDefaults(defaults);
  size_t count = 0;
  const Params::Def* defs = Params::table(count);
  bool any = false;
  for (size_t i = 0; i < count; ++i) {
    if (group[0] != '\0' && strcmp(defs[i].group, group) != 0) continue;
    if (defs[i].apply == Params::Apply::READONLY) continue;
    Params::setValue(defs[i], ::pending, defs[i].defaultValue);
    any = true;
  }
  if (!any) {
    message = "Kelompok parameter tidak ditemukan";
    return false;
  }
  pendingIsDirty = true;
  message = "Nilai bawaan masuk pending, tekan Simpan untuk memakai";
  return true;
}

String statusFieldsJson() {
  Sensors::SensorData sensor{};
  Sensors::snapshot(sensor);
  const uint32_t now = millis();
  char buffer[640];
  snprintf(buffer, sizeof(buffer),
           "\"mode\":\"%s\",\"disarmed\":%s,\"countdown_sec\":%d,"
           "\"depth_cm\":%.1f,\"target_cm\":%.1f,\"roll_deg\":%.2f,"
           "\"pitch_deg\":%.2f,\"yaw_rate_dps\":%.2f,\"submerged\":%s,"
           "\"imu_ready\":%s,\"pressure_ready\":%s,\"imu_age_ms\":%lu,"
           "\"pressure_age_ms\":%lu,\"battery_v\":0,\"battery_known\":false,"
           "\"abort_reason\":\"%s\",\"pending_dirty\":%s,"
           "\"mission_steps\":%u,\"step_index\":%u,"
           "\"pulses_us\":[%u,%u,%u,%u,%u,%u]",
           modeName(), isDisarmed() ? "true" : "false",
           countdownRemainingSec(), sensor.depthCm, lockedDepthCm,
           sensor.roll, sensor.pitch, sensor.gyroDps[2],
           sensor.submerged ? "true" : "false",
           sensor.imuReady ? "true" : "false",
           sensor.pressureReady ? "true" : "false",
           static_cast<unsigned long>(now - sensor.imuLastMs),
           static_cast<unsigned long>(now - sensor.pressureLastMs),
           abortReasonText, pendingIsDirty ? "true" : "false",
           static_cast<unsigned>(Mission::getStepCount()),
           static_cast<unsigned>(currentStepIndex), currentPulse[0],
           currentPulse[1], currentPulse[2], currentPulse[3], currentPulse[4],
           currentPulse[5]);
  return String(buffer);
}

void onBleConnected() {
  logLine("BLE", "HP tersambung");
  requestBeep(1);
}

void onBleDisconnected() {
  logLine("BLE", "HP terputus, Mode Tes dihentikan");
  stopTest();
  requestBeep(2);
}

}  // namespace App

void setup() {
  Serial.begin(115200);
  if (!Config::loadSettings(settings)) {
    logLine("EEPROM", "Bawaan aman dimuat, menyimpan versi 9");
    Config::saveSettings(settings);
  }
  pending = settings;
  attachThrusters();
  stopAllThrusters();
  Sensors::begin();
  if (!Mission::begin()) {
    logLine("MISI", "Penyimpanan misi belum siap, autorun ditolak");
  }
  BlackBox::begin();
  BleApp::begin();

  // Hardware watchdog (F4): loop macet = reset, PWM terakhir tidak abadi.
  watchdog_enable(1000, true);

  if (settings.autoRunEnabled) {
    String message;
    // Beri sensor waktu bangun sebelum preflight autorun boot.
    const uint32_t started = millis();
    while (millis() - started < 1500) {
      watchdog_update();
      Sensors::update(settings);
      BleApp::update();
      delay(10);
    }
    if (!App::armAutorun(message)) {
      logLine("AUTORUN", message);
    }
  }
  logLine("SAUVAC", "Mode servis Bluetooth siap, PIN pairing dari parameter");
}

void loop() {
  watchdog_update();
  const uint32_t now = millis();
  // Serial hanya log keluar. Masukan serial dibuang, bukan perintah.
  while (Serial.available() > 0) Serial.read();

  BleApp::update();
  Sensors::update(settings);
  updateBeep(now);

  if (now - lastOutputMs >= OUTPUT_INTERVAL_MS) {
    const float dt = lastOutputMs == 0
                         ? 0.02f
                         : min((now - lastOutputMs) / 1000.0f, 0.05f);
    lastOutputMs = now;
    switch (mode) {
      case Mode::COUNTDOWN: updateCountdown(now); break;
      case Mode::MISSION: updateMission(dt, now); break;
      case Mode::ABORT_SURFACE: updateAbortSurface(dt, now); break;
      case Mode::SERVICE:
        updateTest(dt, now);
        break;
    }
  }

  if (BleApp::connected() && mode != Mode::MISSION &&
      now - lastTelemetryMs >= 1000UL / max<uint8_t>(settings.telemetryHz, 1)) {
    lastTelemetryMs = now;
    BleApp::notifyTelemetry(String("{\"telemetry\":true,") +
                            App::statusFieldsJson() + "}");
  }
}
