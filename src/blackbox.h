#pragma once

#include <Arduino.h>
#include <stdint.h>

namespace BlackBox {

bool begin();

bool startMission(const String& paramsJson, const String& missionJson);
void sample(uint32_t elapsedMs, float depthCm, float targetCm, float roll,
            float pitch, float yawRateDps, int stepIndex,
            const uint16_t pulses[6], float batteryV);
void event(uint32_t elapsedMs, const char* message);
void finish(const char* reason);

String listJson();
bool fileInfo(const char* name, uint32_t& size, uint32_t& crc32);

size_t readChunk(const char* name, uint32_t offset, uint8_t* buffer, size_t capacity);
bool remove(const char* name);
uint32_t crc32(const uint8_t* data, size_t length, uint32_t crc = 0);

}
