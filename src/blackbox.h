#pragma once

#include <Arduino.h>
#include <stdint.h>

// Log kotak hitam di LittleFS. Saat menyelam Bluetooth mati, data direkam
// di sini lalu diunduh aplikasi sesudah robot naik ke permukaan.
namespace BlackBox {

bool begin();
// Mulai log misi baru. Header memuat salinan parameter dan misi yang dipakai.
bool startMission(const String& paramsJson, const String& missionJson);
void sample(uint32_t elapsedMs, float depthCm, float targetCm, float roll,
            float pitch, float yawRateDps, int stepIndex,
            const uint16_t pulses[6], float batteryV);
void event(uint32_t elapsedMs, const char* message);
void finish(const char* reason);
// Daftar log sebagai JSON array [{name,size,crc32}].
String listJson();
bool fileInfo(const char* name, uint32_t& size, uint32_t& crc32);
// Baca potongan berkas. Mengembalikan byte terbaca, 0 bila gagal/selesai.
size_t readChunk(const char* name, uint32_t offset, uint8_t* buffer, size_t capacity);
bool remove(const char* name);
uint32_t crc32(const uint8_t* data, size_t length, uint32_t crc = 0);

}  // namespace BlackBox
