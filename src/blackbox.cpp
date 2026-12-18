#include "blackbox.h"

#include <LittleFS.h>
#include <string.h>

namespace BlackBox {
namespace {

constexpr const char* kDir = "/log";
constexpr size_t kMaxLogs = 8;
File activeFile;
char activePath[48] = "";
uint32_t sequence = 0;
// Buffer RAM agar penulisan flash tidak mengganggu loop kontrol 50 Hz.
char writeBuffer[1024];
size_t writeLength = 0;

void flushBuffer() {
  if (activeFile && writeLength > 0) {
    activeFile.write(reinterpret_cast<const uint8_t*>(writeBuffer), writeLength);
    writeLength = 0;
  }
}

void appendLine(const char* line) {
  const size_t len = strlen(line);
  if (len >= sizeof(writeBuffer)) {
    flushBuffer();
    if (activeFile) activeFile.write(reinterpret_cast<const uint8_t*>(line), len);
    return;
  }
  if (writeLength + len > sizeof(writeBuffer)) flushBuffer();
  memcpy(writeBuffer + writeLength, line, len);
  writeLength += len;
}

bool validLogName(const char* name) {
  if (!name || strncmp(name, "misi-", 5) != 0) return false;
  const size_t len = strlen(name);
  if (len < 10 || len > 24) return false;
  for (size_t i = 0; i < len; ++i) {
    const char c = name[i];
    const bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
                    c == '-' || c == '.';
    if (!ok) return false;
  }
  return strcmp(name + len - 4, ".csv") == 0;
}

String pathFor(const char* name) { return String(kDir) + "/" + name; }

// Hapus log terlama bila melebihi batas, kecuali log yang baru selesai.
void rotate() {
  String names[kMaxLogs + 4];
  size_t count = 0;
  Dir dir = LittleFS.openDir(kDir);
  while (dir.next() && count < kMaxLogs + 4) {
    if (dir.isFile()) names[count++] = dir.fileName();
  }
  while (count > kMaxLogs) {
    size_t oldest = 0;
    for (size_t i = 1; i < count; ++i) {
      if (names[i] < names[oldest]) oldest = i;
    }
    LittleFS.remove(pathFor(names[oldest].c_str()));
    names[oldest] = names[--count];
  }
}

}  // namespace

uint32_t crc32(const uint8_t* data, size_t length, uint32_t crc) {
  crc = ~crc;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return ~crc;
}

bool begin() {
  if (!LittleFS.begin()) return false;
  if (!LittleFS.exists(kDir)) LittleFS.mkdir(kDir);
  // Nomor urut lanjut dari log terbesar yang ada agar nama tidak tertimpa.
  Dir dir = LittleFS.openDir(kDir);
  while (dir.next()) {
    const String name = dir.fileName();
    if (name.startsWith("misi-")) {
      const uint32_t n = static_cast<uint32_t>(name.substring(5).toInt());
      if (n > sequence) sequence = n;
    }
  }
  return true;
}

bool startMission(const String& paramsJson, const String& missionJson) {
  if (activeFile) finish("diganti misi baru");
  if (!LittleFS.exists(kDir)) LittleFS.mkdir(kDir);
  sequence++;
  snprintf(activePath, sizeof(activePath), "%s/misi-%04lu.csv", kDir,
           static_cast<unsigned long>(sequence));
  activeFile = LittleFS.open(activePath, "w");
  if (!activeFile) return false;
  writeLength = 0;
  String header = "# SAUVAC log kotak hitam\n# parameter=";
  header += paramsJson;
  header += "\n# misi=";
  header += missionJson;
  header += "\nwaktu_ms,kedalaman_cm,target_cm,roll_deg,pitch_deg,yaw_dps,"
            "langkah,t1_us,t2_us,t3_us,t4_us,t5_us,t6_us,baterai_v,kejadian\n";
  activeFile.write(reinterpret_cast<const uint8_t*>(header.c_str()),
                   header.length());
  return true;
}

void sample(uint32_t elapsedMs, float depthCm, float targetCm, float roll,
            float pitch, float yawRateDps, int stepIndex,
            const uint16_t pulses[6], float batteryV) {
  if (!activeFile) return;
  char line[192];
  snprintf(line, sizeof(line),
           "%lu,%.1f,%.1f,%.2f,%.2f,%.2f,%d,%u,%u,%u,%u,%u,%u,%.2f,\n",
           static_cast<unsigned long>(elapsedMs), depthCm, targetCm, roll,
           pitch, yawRateDps, stepIndex + 1, pulses[0], pulses[1], pulses[2],
           pulses[3], pulses[4], pulses[5], batteryV);
  appendLine(line);
}

void event(uint32_t elapsedMs, const char* message) {
  if (!activeFile) return;
  char line[192];
  snprintf(line, sizeof(line), "%lu,,,,,,0,,,,,,,0,%s\n",
           static_cast<unsigned long>(elapsedMs), message);
  appendLine(line);
  flushBuffer();
}

void finish(const char* reason) {
  if (!activeFile) return;
  char line[128];
  snprintf(line, sizeof(line), "# selesai: %s\n", reason);
  appendLine(line);
  flushBuffer();
  activeFile.flush();
  activeFile.close();
  rotate();
}

String listJson() {
  String out = "[";
  bool first = true;
  Dir dir = LittleFS.openDir(kDir);
  while (dir.next()) {
    if (!dir.isFile()) continue;
    const String name = dir.fileName();
    uint32_t size = 0;
    uint32_t crc = 0;
    if (!fileInfo(name.c_str(), size, crc)) continue;
    if (!first) out += ",";
    first = false;
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"name\":\"%s\",\"size\":%lu,\"crc32\":%lu}",
             name.c_str(), static_cast<unsigned long>(size),
             static_cast<unsigned long>(crc));
    out += buf;
  }
  out += "]";
  return out;
}

bool fileInfo(const char* name, uint32_t& size, uint32_t& crc) {
  if (!validLogName(name)) return false;
  File f = LittleFS.open(pathFor(name), "r");
  if (!f) return false;
  size = f.size();
  crc = 0;
  uint8_t buffer[256];
  while (f.available()) {
    const size_t n = f.read(buffer, sizeof(buffer));
    if (n == 0) break;
    crc = crc32(buffer, n, crc);
  }
  f.close();
  return true;
}

size_t readChunk(const char* name, uint32_t offset, uint8_t* buffer,
                 size_t capacity) {
  if (!validLogName(name) || !buffer) return 0;
  File f = LittleFS.open(pathFor(name), "r");
  if (!f) return 0;
  if (!f.seek(offset)) {
    f.close();
    return 0;
  }
  const size_t n = f.read(buffer, capacity);
  f.close();
  return n;
}

bool remove(const char* name) {
  if (!validLogName(name)) return false;
  if (activeFile && pathFor(name) == activePath) return false;
  return LittleFS.remove(pathFor(name));
}

}  // namespace BlackBox
