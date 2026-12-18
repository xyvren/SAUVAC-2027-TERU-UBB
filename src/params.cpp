#include "params.h"
#include <math.h>
#include <string.h>

namespace Params {
namespace {
using S = Config::Settings;
#define OFF(field) offsetof(S, field)

const Def kTable[] = {
    {"power_limit", "Limit Daya", "Keselamatan", "int", "%", 1.0f, 100.0f, 25.0f, Apply::LIVE, "Batas daya maksimum semua thruster.", "", OFF(powerLimitPercent), 1},
    {"max_depth_cm", "Batas Kedalaman Abort", "Keselamatan", "float", "cm", 20.0f, 1000.0f, 200.0f, Apply::IDLE_ONLY, "Robot abort bila lebih dalam dari ini.", "", OFF(maxDepthCm), 0},
    {"max_tilt_deg", "Batas Kemiringan Abort", "Keselamatan", "float", "deg", 15.0f, 85.0f, 60.0f, Apply::IDLE_ONLY, "Robot abort bila miring melewati ini.", "", OFF(maxTiltDeg), 0},
    {"max_mission_sec", "Batas Total Misi", "Keselamatan", "int", "detik", 10.0f, 3600.0f, 600.0f, Apply::IDLE_ONLY, "Misi abort bila berjalan lebih lama dari ini.", "", OFF(maxMissionSec), 2},
    {"battery_min_v", "Tegangan Baterai Minimum", "Keselamatan", "float", "V", 0.0f, 30.0f, 0.0f, Apply::IDLE_ONLY, "0 berarti cek baterai mati sampai jalur ukurnya terverifikasi.", "", OFF(batteryMinV), 0},
    {"abort_action", "Aksi Saat Abort", "Keselamatan", "enum", "", 0.0f, 1.0f, 0.0f, Apply::IDLE_ONLY, "Yang dilakukan robot sesudah abort.", "Naik ke permukaan,Berhenti total", OFF(abortAction), 4},
    {"pool_depth_cm", "Kedalaman Kolam Lokasi", "Keselamatan", "float", "cm", 20.0f, 1000.0f, 200.0f, Apply::IDLE_ONLY, "Target misi tidak boleh melewati kedalaman kolam.", "", OFF(poolDepthCm), 0},
    {"pid_depth_kp", "Kp Kedalaman", "PID Kedalaman", "float", "", 0.0f, 5.0f, 0.6f, Apply::LIVE, "Koreksi dari error kedalaman sekarang.", "", OFF(pidDepth.kp), 0},
    {"pid_depth_ki", "Ki Kedalaman", "PID Kedalaman", "float", "", 0.0f, 5.0f, 0.0f, Apply::LIVE, "Tabungan error kedalaman lama.", "", OFF(pidDepth.ki), 0},
    {"pid_depth_kd", "Kd Kedalaman", "PID Kedalaman", "float", "", 0.0f, 5.0f, 0.015f, Apply::LIVE, "Rem antisipasi perubahan kedalaman.", "", OFF(pidDepth.kd), 0},
    {"pid_roll_kp", "Kp Roll", "PID Roll", "float", "", 0.0f, 5.0f, 0.8f, Apply::LIVE, "Koreksi dari error roll sekarang.", "", OFF(pidRoll.kp), 0},
    {"pid_roll_ki", "Ki Roll", "PID Roll", "float", "", 0.0f, 5.0f, 0.0f, Apply::LIVE, "Tabungan error roll lama.", "", OFF(pidRoll.ki), 0},
    {"pid_roll_kd", "Kd Roll", "PID Roll", "float", "", 0.0f, 5.0f, 0.008f, Apply::LIVE, "Rem antisipasi perubahan roll.", "", OFF(pidRoll.kd), 0},
    {"pid_pitch_kp", "Kp Pitch", "PID Pitch", "float", "", 0.0f, 5.0f, 0.8f, Apply::READONLY, "Koreksi dari error pitch sekarang. Pitch hanya-baca sampai otoritas thruster terverifikasi fisik.", "", OFF(pidPitch.kp), 0},
    {"pid_pitch_ki", "Ki Pitch", "PID Pitch", "float", "", 0.0f, 5.0f, 0.0f, Apply::READONLY, "Tabungan error pitch lama. Pitch hanya-baca sampai otoritas thruster terverifikasi fisik.", "", OFF(pidPitch.ki), 0},
    {"pid_pitch_kd", "Kd Pitch", "PID Pitch", "float", "", 0.0f, 5.0f, 0.008f, Apply::READONLY, "Rem antisipasi perubahan pitch. Pitch hanya-baca sampai otoritas thruster terverifikasi fisik.", "", OFF(pidPitch.kd), 0},
    {"yaw_damp_kp", "Redaman Putar (Gyro Z)", "Gerak", "float", "", 0.0f, 5.0f, 0.3f, Apply::LIVE, "Meredam putaran liar. Bukan penahan arah, robot belum punya kompas.", "", OFF(yawDampKp), 0},
    {"yaw_rate_max", "Batas Laju Putar", "Gerak", "float", "deg/detik", 5.0f, 360.0f, 60.0f, Apply::LIVE, "Laju putar lunak maksimum.", "", OFF(yawRateMaxDps), 0},
    {"buoyancy_bias", "Bias Daya Apung", "Gerak", "float", "%", -50.0f, 50.0f, 0.0f, Apply::LIVE, "Daya heave tetap melawan sisa berat atau apung robot.", "", OFF(buoyancyBiasPercent), 0},
    {"depth_tolerance_cm", "Toleransi Target Kedalaman", "Gerak", "float", "cm", 1.0f, 50.0f, 5.0f, Apply::LIVE, "Target dianggap tercapai dalam jarak ini.", "", OFF(depthToleranceCm), 0},
    {"ramp_percent_sec", "Ramp Thruster", "Gerak", "float", "%/detik", 0.0f, 1000.0f, 120.0f, Apply::LIVE, "Kecepatan perubahan daya thruster. 0 berarti tanpa ramp.", "", OFF(rampPercentPerSec), 0},
    {"integral_limit_depth", "Batas Integral Kedalaman", "Gerak", "float", "", 0.0f, 500.0f, 50.0f, Apply::LIVE, "Anti-windup integral PID kedalaman.", "", OFF(integralLimitDepth), 0},
    {"integral_limit_roll", "Batas Integral Roll", "Gerak", "float", "", 0.0f, 500.0f, 30.0f, Apply::LIVE, "Anti-windup integral PID roll.", "", OFF(integralLimitRoll), 0},
    {"pid_deadband", "Zona Mati Keluaran PID", "Gerak", "float", "%", 0.0f, 10.0f, 0.5f, Apply::LIVE, "Keluaran PID sekecil ini dianggap nol agar tidak berosilasi.", "", OFF(pidOutputDeadband), 0},
    {"roll_trim_target", "Target Trim Roll", "Gerak", "float", "deg", -30.0f, 30.0f, 0.0f, Apply::LIVE, "Kemiringan roll yang dijaga PID.", "", OFF(rollTrimTargetDeg), 0},
    {"pitch_trim_target", "Target Trim Pitch", "Gerak", "float", "deg", -30.0f, 30.0f, 0.0f, Apply::READONLY, "Hanya-baca sampai pitch terverifikasi fisik.", "", OFF(pitchTrimTargetDeg), 0},
    {"t1_pin", "Pin T1", "Thruster T1", "int", "GP", 2.0f, 22.0f, 2.0f, Apply::REBOOT, "Pin PWM thruster. Berlaku setelah restart.", "", OFF(thrusters[0].pin), 1},
    {"t1_pulse_min", "Pulsa Min T1", "Thruster T1", "int", "us", 800.0f, 1400.0f, 1000.0f, Apply::IDLE_ONLY, "Pulsa ESC minimum.", "", OFF(thrusters[0].pulseMin), 2},
    {"t1_pulse_neutral", "Pulsa Netral T1", "Thruster T1", "int", "us", 1400.0f, 1600.0f, 1500.0f, Apply::IDLE_ONLY, "Pulsa ESC netral atau berhenti.", "", OFF(thrusters[0].pulseNeutral), 2},
    {"t1_pulse_max", "Pulsa Max T1", "Thruster T1", "int", "us", 1600.0f, 2200.0f, 2000.0f, Apply::IDLE_ONLY, "Pulsa ESC maksimum.", "", OFF(thrusters[0].pulseMax), 2},
    {"t1_reverse", "Reverse T1", "Thruster T1", "bool", "", 0.0f, 1.0f, 1.0f, Apply::IDLE_ONLY, "Balik arah putar thruster ini.", "", OFF(thrusters[0].reverse), 3},
    {"t1_trim", "Trim T1", "Thruster T1", "float", "x", 0.1f, 2.5f, 1.0f, Apply::IDLE_ONLY, "Pengali kekuatan thruster ini, tetap dijepit limit daya.", "", OFF(thrusters[0].trim), 0},
    {"t2_pin", "Pin T2", "Thruster T2", "int", "GP", 2.0f, 22.0f, 3.0f, Apply::REBOOT, "Pin PWM thruster. Berlaku setelah restart.", "", OFF(thrusters[1].pin), 1},
    {"t2_pulse_min", "Pulsa Min T2", "Thruster T2", "int", "us", 800.0f, 1400.0f, 1000.0f, Apply::IDLE_ONLY, "Pulsa ESC minimum.", "", OFF(thrusters[1].pulseMin), 2},
    {"t2_pulse_neutral", "Pulsa Netral T2", "Thruster T2", "int", "us", 1400.0f, 1600.0f, 1500.0f, Apply::IDLE_ONLY, "Pulsa ESC netral atau berhenti.", "", OFF(thrusters[1].pulseNeutral), 2},
    {"t2_pulse_max", "Pulsa Max T2", "Thruster T2", "int", "us", 1600.0f, 2200.0f, 2000.0f, Apply::IDLE_ONLY, "Pulsa ESC maksimum.", "", OFF(thrusters[1].pulseMax), 2},
    {"t2_reverse", "Reverse T2", "Thruster T2", "bool", "", 0.0f, 1.0f, 1.0f, Apply::IDLE_ONLY, "Balik arah putar thruster ini.", "", OFF(thrusters[1].reverse), 3},
    {"t2_trim", "Trim T2", "Thruster T2", "float", "x", 0.1f, 2.5f, 1.0f, Apply::IDLE_ONLY, "Pengali kekuatan thruster ini, tetap dijepit limit daya.", "", OFF(thrusters[1].trim), 0},
    {"t3_pin", "Pin T3", "Thruster T3", "int", "GP", 2.0f, 22.0f, 4.0f, Apply::REBOOT, "Pin PWM thruster. Berlaku setelah restart.", "", OFF(thrusters[2].pin), 1},
    {"t3_pulse_min", "Pulsa Min T3", "Thruster T3", "int", "us", 800.0f, 1400.0f, 1000.0f, Apply::IDLE_ONLY, "Pulsa ESC minimum.", "", OFF(thrusters[2].pulseMin), 2},
    {"t3_pulse_neutral", "Pulsa Netral T3", "Thruster T3", "int", "us", 1400.0f, 1600.0f, 1500.0f, Apply::IDLE_ONLY, "Pulsa ESC netral atau berhenti.", "", OFF(thrusters[2].pulseNeutral), 2},
    {"t3_pulse_max", "Pulsa Max T3", "Thruster T3", "int", "us", 1600.0f, 2200.0f, 2000.0f, Apply::IDLE_ONLY, "Pulsa ESC maksimum.", "", OFF(thrusters[2].pulseMax), 2},
    {"t3_reverse", "Reverse T3", "Thruster T3", "bool", "", 0.0f, 1.0f, 0.0f, Apply::IDLE_ONLY, "Balik arah putar thruster ini.", "", OFF(thrusters[2].reverse), 3},
    {"t3_trim", "Trim T3", "Thruster T3", "float", "x", 0.1f, 2.5f, 1.0f, Apply::IDLE_ONLY, "Pengali kekuatan thruster ini, tetap dijepit limit daya.", "", OFF(thrusters[2].trim), 0},
    {"t4_pin", "Pin T4", "Thruster T4", "int", "GP", 2.0f, 22.0f, 5.0f, Apply::REBOOT, "Pin PWM thruster. Berlaku setelah restart.", "", OFF(thrusters[3].pin), 1},
    {"t4_pulse_min", "Pulsa Min T4", "Thruster T4", "int", "us", 800.0f, 1400.0f, 1000.0f, Apply::IDLE_ONLY, "Pulsa ESC minimum.", "", OFF(thrusters[3].pulseMin), 2},
    {"t4_pulse_neutral", "Pulsa Netral T4", "Thruster T4", "int", "us", 1400.0f, 1600.0f, 1500.0f, Apply::IDLE_ONLY, "Pulsa ESC netral atau berhenti.", "", OFF(thrusters[3].pulseNeutral), 2},
    {"t4_pulse_max", "Pulsa Max T4", "Thruster T4", "int", "us", 1600.0f, 2200.0f, 2000.0f, Apply::IDLE_ONLY, "Pulsa ESC maksimum.", "", OFF(thrusters[3].pulseMax), 2},
    {"t4_reverse", "Reverse T4", "Thruster T4", "bool", "", 0.0f, 1.0f, 0.0f, Apply::IDLE_ONLY, "Balik arah putar thruster ini.", "", OFF(thrusters[3].reverse), 3},
    {"t4_trim", "Trim T4", "Thruster T4", "float", "x", 0.1f, 2.5f, 1.0f, Apply::IDLE_ONLY, "Pengali kekuatan thruster ini, tetap dijepit limit daya.", "", OFF(thrusters[3].trim), 0},
    {"t5_pin", "Pin T5", "Thruster T5", "int", "GP", 2.0f, 22.0f, 6.0f, Apply::REBOOT, "Pin PWM thruster. Berlaku setelah restart.", "", OFF(thrusters[4].pin), 1},
    {"t5_pulse_min", "Pulsa Min T5", "Thruster T5", "int", "us", 800.0f, 1400.0f, 1000.0f, Apply::IDLE_ONLY, "Pulsa ESC minimum.", "", OFF(thrusters[4].pulseMin), 2},
    {"t5_pulse_neutral", "Pulsa Netral T5", "Thruster T5", "int", "us", 1400.0f, 1600.0f, 1500.0f, Apply::IDLE_ONLY, "Pulsa ESC netral atau berhenti.", "", OFF(thrusters[4].pulseNeutral), 2},
    {"t5_pulse_max", "Pulsa Max T5", "Thruster T5", "int", "us", 1600.0f, 2200.0f, 2000.0f, Apply::IDLE_ONLY, "Pulsa ESC maksimum.", "", OFF(thrusters[4].pulseMax), 2},
    {"t5_reverse", "Reverse T5", "Thruster T5", "bool", "", 0.0f, 1.0f, 0.0f, Apply::IDLE_ONLY, "Balik arah putar thruster ini.", "", OFF(thrusters[4].reverse), 3},
    {"t5_trim", "Trim T5", "Thruster T5", "float", "x", 0.1f, 2.5f, 1.0f, Apply::IDLE_ONLY, "Pengali kekuatan thruster ini, tetap dijepit limit daya.", "", OFF(thrusters[4].trim), 0},
    {"t6_pin", "Pin T6", "Thruster T6", "int", "GP", 2.0f, 22.0f, 7.0f, Apply::REBOOT, "Pin PWM thruster. Berlaku setelah restart.", "", OFF(thrusters[5].pin), 1},
    {"t6_pulse_min", "Pulsa Min T6", "Thruster T6", "int", "us", 800.0f, 1400.0f, 1000.0f, Apply::IDLE_ONLY, "Pulsa ESC minimum.", "", OFF(thrusters[5].pulseMin), 2},
    {"t6_pulse_neutral", "Pulsa Netral T6", "Thruster T6", "int", "us", 1400.0f, 1600.0f, 1500.0f, Apply::IDLE_ONLY, "Pulsa ESC netral atau berhenti.", "", OFF(thrusters[5].pulseNeutral), 2},
    {"t6_pulse_max", "Pulsa Max T6", "Thruster T6", "int", "us", 1600.0f, 2200.0f, 2000.0f, Apply::IDLE_ONLY, "Pulsa ESC maksimum.", "", OFF(thrusters[5].pulseMax), 2},
    {"t6_reverse", "Reverse T6", "Thruster T6", "bool", "", 0.0f, 1.0f, 1.0f, Apply::IDLE_ONLY, "Balik arah putar thruster ini.", "", OFF(thrusters[5].reverse), 3},
    {"t6_trim", "Trim T6", "Thruster T6", "float", "x", 0.1f, 2.5f, 1.0f, Apply::IDLE_ONLY, "Pengali kekuatan thruster ini, tetap dijepit limit daya.", "", OFF(thrusters[5].trim), 0},
    {"esc_deadband_us", "Deadband ESC", "ESC", "int", "us", 0.0f, 80.0f, 25.0f, Apply::IDLE_ONLY, "Lebar zona mati ESC di sekitar netral.", "", OFF(escDeadbandUs), 2},
    {"diff_horiz_trim", "Trim Horizontal Kiri-Kanan", "Trim Pasangan", "float", "%", -20.0f, 20.0f, 0.0f, Apply::LIVE, "Keseimbangan thruster kiri lawan kanan.", "", OFF(diffHorizTrim), 0},
    {"diff_vert_trim", "Trim Vertikal T5-T6", "Trim Pasangan", "float", "%", -20.0f, 20.0f, 0.0f, Apply::LIVE, "Keseimbangan thruster vertikal T5 lawan T6.", "", OFF(diffVertTrim), 0},
    {"pitch_offset", "Offset Pitch", "Kalibrasi", "float", "deg", -90.0f, 90.0f, 0.0f, Apply::READONLY, "Hasil kalibrasi level, diubah lewat tombol kalibrasi.", "", OFF(pitchOffset), 0},
    {"roll_offset", "Offset Roll", "Kalibrasi", "float", "deg", -90.0f, 90.0f, 0.0f, Apply::READONLY, "Hasil kalibrasi level, diubah lewat tombol kalibrasi.", "", OFF(rollOffset), 0},
    {"depth_zero_mbar", "Tekanan Nol Kedalaman", "Kalibrasi", "float", "mbar", 500.0f, 2000.0f, 1013.25f, Apply::READONLY, "Hasil tare permukaan, diubah lewat tombol kalibrasi.", "", OFF(depthZeroPressureMbar), 0},
    {"water_density", "Densitas Air", "Kalibrasi", "float", "kg/m3", 800.0f, 1200.0f, 1000.0f, Apply::IDLE_ONLY, "Air tawar 1000, air laut sekitar 1025.", "", OFF(waterDensity), 0},
    {"depth_sensor_offset_cm", "Offset Posisi Sensor Kedalaman", "Kalibrasi", "float", "cm", -50.0f, 50.0f, 0.0f, Apply::IDLE_ONLY, "Kedalaman sensor saat robot mengapung.", "", OFF(depthSensorOffsetCm), 0},
    {"autorun_enabled", "Autorun", "Autorun", "bool", "", 0.0f, 1.0f, 0.0f, Apply::IDLE_ONLY, "Misi jalan sendiri sesudah robot diletakkan mengapung.", "", OFF(autoRunEnabled), 3},
    {"autorun_delay_sec", "Jeda Hitung Mundur", "Autorun", "int", "detik", 3.0f, 60.0f, 10.0f, Apply::IDLE_ONLY, "Waktu melepas robot sebelum tare dan misi.", "", OFF(autoRunDelaySec), 1},
    {"autorun_tare_sec", "Waktu Tare Kedalaman", "Autorun", "int", "detik", 1.0f, 60.0f, 3.0f, Apply::IDLE_ONLY, "Tare dilakukan pada sisa hitung mundur ini.", "", OFF(autoRunTareSec), 1},
    {"autorun_level_sec", "Waktu Tare Level", "Autorun", "int", "detik", 1.0f, 60.0f, 2.0f, Apply::IDLE_ONLY, "Level IMU dilakukan pada sisa hitung mundur ini.", "", OFF(autoRunLevelSec), 1},
    {"auto_depth_tare_boot", "Tare Kedalaman Saat Hidup", "Autorun", "bool", "", 0.0f, 1.0f, 0.0f, Apply::IDLE_ONLY, "Tare stabil otomatis sesudah robot dihidupkan.", "", OFF(autoDepthTareOnBoot), 3},
    {"auto_imu_level_boot", "Level IMU Saat Hidup", "Autorun", "bool", "", 0.0f, 1.0f, 0.0f, Apply::IDLE_ONLY, "Level stabil otomatis sesudah robot dihidupkan.", "", OFF(autoImuLevelOnBoot), 3},
    {"attitude_tau_sec", "Tau Filter Sikap", "Sensor", "float", "detik", 0.05f, 5.0f, 0.5f, Apply::LIVE, "Konstanta waktu complementary filter MPU-6050.", "", OFF(attitudeTauSec), 0},
    {"pressure_tau_sec", "Tau Filter Tekanan", "Sensor", "float", "detik", 0.0f, 5.0f, 0.15f, Apply::LIVE, "Konstanta waktu filter tekanan MS5803. 0 berarti mati.", "", OFF(pressureTauSec), 0},
    {"ms5803_variant", "Varian MS5803", "Sensor", "enum", "", 0.0f, 2.0f, 0.0f, Apply::REBOOT, "Wajib cocok dengan modul fisik tim.", "01BA,02BA,05BA", OFF(ms5803Variant), 4},
    {"surface_threshold_cm", "Ambang Permukaan", "Sensor", "float", "cm", 2.0f, 100.0f, 10.0f, Apply::IDLE_ONLY, "Di bawah ini robot dianggap di permukaan.", "", OFF(surfaceThresholdCm), 0},
    {"dive_threshold_cm", "Ambang Menyelam", "Sensor", "float", "cm", 3.0f, 200.0f, 20.0f, Apply::IDLE_ONLY, "Di atas ini robot dianggap menyelam.", "", OFF(diveThresholdCm), 0},
    {"test_power_percent", "Daya Mode Tes", "Mode Tes", "int", "%", 1.0f, 50.0f, 15.0f, Apply::IDLE_ONLY, "Batas daya tes motor di aplikasi.", "", OFF(testPowerPercent), 1},
    {"test_duration_ms", "Durasi Mode Tes", "Mode Tes", "int", "ms", 100.0f, 2000.0f, 2000.0f, Apply::IDLE_ONLY, "Durasi maksimum satu tes motor.", "", OFF(testDurationMs), 2},
    {"ble_pin", "PIN Pairing Bluetooth", "Pairing", "int", "", 0.0f, 9999.0f, 0.0f, Apply::IDLE_ONLY, "Empat digit yang diingat anggota. Bawaan 0000.", "", SIZE_MAX, 5},
    {"esc_beep_enabled", "Bunyi ESC Pairing", "Pairing", "bool", "", 0.0f, 1.0f, 1.0f, Apply::IDLE_ONLY, "ESC berbunyi saat pairing, putus, dan abort.", "", OFF(escBeepEnabled), 3},
    {"telemetry_hz", "Laju Telemetri", "Pairing", "int", "Hz", 1.0f, 20.0f, 5.0f, Apply::LIVE, "Laju kirim telemetri ke aplikasi.", "", OFF(telemetryHz), 1},
    {"log_hz", "Laju Catat Log", "Pairing", "int", "Hz", 1.0f, 20.0f, 10.0f, Apply::IDLE_ONLY, "Laju perekaman log kotak hitam saat misi.", "", OFF(logHz), 1},
};
}  // namespace


const Def* table(size_t& count) {
  count = sizeof(kTable) / sizeof(kTable[0]);
  return kTable;
}

const Def* find(const char* name) {
  size_t count = 0;
  const Def* defs = table(count);
  for (size_t i = 0; i < count; ++i) {
    if (strcmp(defs[i].name, name) == 0) return &defs[i];
  }
  return nullptr;
}

float getValue(const Def& def, const Config::Settings& s) {
  if (def.kind == 5) return static_cast<float>(atoi(s.blePin));
  const uint8_t* base = reinterpret_cast<const uint8_t*>(&s) + def.offset;
  switch (def.kind) {
    case 0: { float v; memcpy(&v, base, sizeof(v)); return v; }
    case 2: { uint16_t v; memcpy(&v, base, sizeof(v)); return v; }
    default: return *base;
  }
}

bool setValue(const Def& def, Config::Settings& s, float value) {
  if (!isfinite(value) || value < def.minValue || value > def.maxValue) return false;
  if (def.kind == 5) {
    snprintf(s.blePin, sizeof(s.blePin), "%04d", static_cast<int>(value));
    return true;
  }
  uint8_t* base = reinterpret_cast<uint8_t*>(&s) + def.offset;
  switch (def.kind) {
    case 0: memcpy(base, &value, sizeof(value)); break;
    case 2: { uint16_t v = static_cast<uint16_t>(lroundf(value)); memcpy(base, &v, sizeof(v)); } break;
    default: *base = static_cast<uint8_t>(lroundf(value)); break;
  }
  return true;
}

const char* applyName(Apply apply) {
  switch (apply) {
    case Apply::LIVE: return "live";
    case Apply::IDLE_ONLY: return "idle_only";
    case Apply::REBOOT: return "reboot";
    default: return "readonly";
  }
}

namespace {
String num(float v) {
  char buf[24];
  if (v == floorf(v) && fabsf(v) < 100000.0f) {
    snprintf(buf, sizeof(buf), "%d", static_cast<int>(v));
  } else {
    snprintf(buf, sizeof(buf), "%.4g", static_cast<double>(v));
  }
  return String(buf);
}
}  // namespace

String oneJson(const Def& def, const Config::Settings& active,
               const Config::Settings& pending) {
  String out;
  out.reserve(320);
  out += "{\"name\":\""; out += def.name;
  out += "\",\"label\":\""; out += def.label;
  out += "\",\"group\":\""; out += def.group;
  out += "\",\"type\":\""; out += def.type;
  out += "\",\"unit\":\""; out += def.unit;
  out += "\",\"min\":"; out += num(def.minValue);
  out += ",\"max\":"; out += num(def.maxValue);
  out += ",\"default\":"; out += num(def.defaultValue);
  out += ",\"value\":"; out += num(getValue(def, active));
  out += ",\"pending\":"; out += num(getValue(def, pending));
  out += ",\"apply\":\""; out += applyName(def.apply);
  out += "\",\"help\":\""; out += def.help; out += "\"";
  if (def.options[0] != '\0') {
    out += ",\"options\":[\"";
    String opts(def.options);
    opts.replace(",", "\",\"");
    out += opts;
    out += "\"]";
  }
  out += "}";
  return out;
}

String listJson(const Config::Settings& active, const Config::Settings& pending) {
  size_t count = 0;
  const Def* defs = table(count);
  String out;
  out.reserve(count * 300);
  out += "[";
  for (size_t i = 0; i < count; ++i) {
    if (i) out += ",";
    out += oneJson(defs[i], active, pending);
  }
  out += "]";
  return out;
}

}  // namespace Params
