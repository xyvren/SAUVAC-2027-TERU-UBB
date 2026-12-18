#pragma once

#include <Arduino.h>

// Bluetooth LE mode servis sesuai kontrak prompt aplikasi:
// service 7c9e0001-..., telemetri/perintah/respons/berkas 7c9e0002..0005,
// PIN anggota 0000 (passkey BLE 000000), satu koneksi, daftar putih operasi.
namespace BleApp {

constexpr const char* PROTOCOL_VERSION = "1.0";
constexpr const char* FIRMWARE_VERSION = "0.2.0-bluetooth";

void begin();
void update();
bool connected();
// Radio hanya menyala di mode servis/hitung mundur. Saat misi dimatikan.
void setRadioEnabled(bool enabled);
bool radioEnabled();
void notifyTelemetry(const String& json);

}  // namespace BleApp
