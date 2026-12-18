#include "ble_app.h"

#include <ArduinoJson.h>
#include <string.h>
#include <vector>

#include "app.h"
#include "blackbox.h"
#include "mission.h"
#include "params.h"

// BTstack Arduino-Pico (earlephilhower). UUID persis kontrak prompt.
#include <BTstackLib.h>
#include <ble/att_server.h>
#include <ble/sm.h>
#include <btstack.h>

namespace BleApp {
namespace {

constexpr const char* kServiceUuid = "7c9e0001-5a4f-4c55-9a75-766163323037";
constexpr const char* kTelemetryUuid = "7c9e0002-5a4f-4c55-9a75-766163323037";
constexpr const char* kCommandUuid = "7c9e0003-5a4f-4c55-9a75-766163323037";
constexpr const char* kResponseUuid = "7c9e0004-5a4f-4c55-9a75-766163323037";
constexpr const char* kFileUuid = "7c9e0005-5a4f-4c55-9a75-766163323037";

uint16_t telemetryHandle = 0;
uint16_t commandHandle = 0;
uint16_t responseHandle = 0;
uint16_t fileHandle = 0;
uint16_t connectionHandle = 0;
bool isConnected = false;
bool radioOn = false;
bool stackStarted = false;

String commandAssembly;
String fileAssembly;  // isi berkas misi yang sedang diterima (maks 3500)
bool receivingMission = false;
uint32_t missionExpectedSize = 0;
uint32_t missionExpectedCrc = 0;

struct Outgoing {
  uint16_t handle;
  String payload;
  size_t offset = 0;
  uint8_t sequence = 0;
};
std::vector<Outgoing> outQueue;
size_t chunkPayload = 480;  // MTU aplikasi 517; mengecil bila ditolak

void queueMessage(uint16_t handle, const String& payload) {
  if (!isConnected) return;
  outQueue.push_back(Outgoing{handle, payload, 0, 0});
}

String okJson(long id, const String& extra = "") {
  String out = "{\"id\":";
  out += id;
  out += ",\"ok\":true";
  if (extra.length()) {
    out += ",";
    out += extra;
  }
  out += "}";
  return out;
}

String errorJson(long id, const char* code, const String& message) {
  String out = "{\"id\":";
  out += id;
  out += ",\"ok\":false,\"error\":\"";
  out += code;
  out += "\",\"message\":\"";
  out += message;
  out += "\"}";
  return out;
}

void sendResponse(const String& json) { queueMessage(responseHandle, json); }

String quoted(const char* text) {
  String out = "\"";
  out += text;
  out += "\"";
  return out;
}

void handleCommand(const String& json) {
  DynamicJsonDocument doc(8192);
  if (deserializeJson(doc, json) != DeserializationError::Ok) {
    sendResponse(errorJson(0, "bad_json", "Pesan bukan JSON yang sah"));
    return;
  }
  const long id = doc["id"] | 0;
  const char* op = doc["op"] | "";

  if (strcmp(op, "hello") == 0) {
    String extra = "\"protocol\":";
    extra += quoted(PROTOCOL_VERSION);
    extra += ",\"protocol_version\":\"1.0\"";
    extra += ",\"firmware\":";
    extra += quoted(FIRMWARE_VERSION);
    extra += ",\"robot\":";
    extra += quoted(App::settings().robotName);
    extra += ",\"mode\":";
    extra += quoted(App::modeName());
    sendResponse(okJson(id, extra));
    return;
  }
  if (strcmp(op, "status.get") == 0) {
    sendResponse(okJson(id, App::statusFieldsJson()));
    return;
  }
  if (strcmp(op, "param.list") == 0) {
    String extra = "\"params\":";
    extra += Params::listJson(App::settings(), App::pendingSettings());
    sendResponse(okJson(id, extra));
    return;
  }
  if (strcmp(op, "param.get") == 0) {
    const Params::Def* def = Params::find(doc["name"] | "");
    if (!def) {
      sendResponse(errorJson(id, "unknown_param", "Parameter tidak dikenal"));
      return;
    }
    sendResponse(okJson(id, "\"param\":" +
                                Params::oneJson(*def, App::settings(),
                                                App::pendingSettings())));
    return;
  }
  if (strcmp(op, "param.set") == 0) {
    const Params::Def* def = Params::find(doc["name"] | "");
    if (!def) {
      sendResponse(errorJson(id, "unknown_param", "Parameter tidak dikenal"));
      return;
    }
    if (def->apply == Params::Apply::READONLY) {
      sendResponse(errorJson(id, "readonly",
                             "Parameter ini hanya-baca, diubah lewat kalibrasi"));
      return;
    }
    if (def->apply != Params::Apply::LIVE && !App::isDisarmed()) {
      sendResponse(errorJson(id, "not_disarmed",
                             "Parameter ini hanya bisa diubah saat robot disarmed"));
      return;
    }
    if (!doc.containsKey("value") || doc["value"].isNull() ||
        doc["value"].is<const char*>() || doc["value"].is<bool>()) {
      sendResponse(errorJson(id, "bad_value", "Nilai harus angka"));
      return;
    }
    const float value = doc["value"].as<float>();
    if (!Params::setValue(*def, App::pendingSettings(), value)) {
      sendResponse(errorJson(id, "out_of_range", "Nilai di luar rentang aman"));
      return;
    }
    App::markPendingDirty();
    String extra = "\"name\":";
    extra += quoted(def->name);
    extra += ",\"value\":";
    extra += String(Params::getValue(*def, App::pendingSettings()), 4);
    extra += ",\"applied\":";
    extra += quoted(Params::applyName(def->apply));
    extra += ",\"pending\":true";
    sendResponse(okJson(id, extra));
    return;
  }
  if (strcmp(op, "param.apply") == 0 || strcmp(op, "param.save") == 0) {
    String message;
    const bool saved = strcmp(op, "param.save") == 0;
    const bool done = saved ? App::savePending(message)
                            : App::applyPending(message);
    if (!done) {
      sendResponse(errorJson(id, "apply_failed", message));
      return;
    }
    String extra = "\"saved\":";
    extra += saved ? "true" : "false";
    extra += ",\"params\":";
    extra += Params::listJson(App::settings(), App::pendingSettings());
    sendResponse(okJson(id, extra));
    return;
  }
  if (strcmp(op, "param.discard") == 0) {
    App::discardPending();
    sendResponse(okJson(id, "\"params\":" + Params::listJson(
                                                App::settings(),
                                                App::pendingSettings())));
    return;
  }
  if (strcmp(op, "param.defaults") == 0) {
    String message;
    if (!App::defaultsPending(doc["group"] | "", message)) {
      sendResponse(errorJson(id, "defaults_failed", message));
      return;
    }
    sendResponse(okJson(id, "\"pending\":true"));
    return;
  }
  if (strcmp(op, "mission.get") == 0) {
    sendResponse(okJson(id, "\"mission\":" + Mission::toJsonString()));
    return;
  }
  if (strcmp(op, "mission.put") == 0) {
    if (!App::isDisarmed()) {
      sendResponse(errorJson(id, "not_disarmed",
                             "Misi hanya bisa diganti saat robot disarmed"));
      return;
    }
    if (doc.containsKey("mission")) {
      String missionJson;
      serializeJson(doc["mission"], missionJson);
      String err;
      if (!Mission::saveJsonString(missionJson, err)) {
        sendResponse(errorJson(id, "mission_invalid", err));
        return;
      }
      sendResponse(okJson(id, "\"mission\":" + Mission::toJsonString()));
      return;
    }
    // Transfer berkas: ukuran + CRC dulu, isi lewat karakteristik Berkas.
    missionExpectedSize = doc["size"] | 0;
    missionExpectedCrc = doc["crc32"] | 0;
    if (missionExpectedSize == 0 || missionExpectedSize > 3500) {
      sendResponse(errorJson(id, "bad_size", "Ukuran misi harus 1-3500 byte"));
      return;
    }
    fileAssembly = "";
    receivingMission = true;
    sendResponse(okJson(id, "\"ready\":true"));
    return;
  }
  if (strcmp(op, "calib.depth") == 0 || strcmp(op, "calib.level") == 0 ||
      strcmp(op, "calib.gyro") == 0) {
    String message;
    const char* kind = op + 6;
    if (!App::calibrate(kind, message)) {
      sendResponse(errorJson(id, "calib_failed", message));
      return;
    }
    sendResponse(okJson(id, "\"message\":" + quoted(message.c_str())));
    return;
  }
  if (strcmp(op, "test.motor") == 0) {
    String message;
    const int motor = doc["motor"] | 0;
    const float power = doc["power"] | 0.0f;
    if (!App::startTestMotor(motor, power, message)) {
      sendResponse(errorJson(id, "test_rejected", message));
      return;
    }
    sendResponse(okJson(id, "\"message\":" + quoted(message.c_str())));
    return;
  }
  if (strcmp(op, "test.direction") == 0) {
    String message;
    const float power = doc["power"] | 0.0f;
    if (!App::startTestDirection(doc["direction"] | "", power, message)) {
      sendResponse(errorJson(id, "test_rejected", message));
      return;
    }
    sendResponse(okJson(id, "\"message\":" + quoted(message.c_str())));
    return;
  }
  if (strcmp(op, "test.stop") == 0) {
    App::stopTest();
    sendResponse(okJson(id));
    return;
  }
  if (strcmp(op, "autorun.arm") == 0) {
    String message;
    if (!App::armAutorun(message)) {
      sendResponse(errorJson(id, "arm_rejected", message));
      return;
    }
    sendResponse(okJson(id, "\"message\":" + quoted(message.c_str())));
    return;
  }
  if (strcmp(op, "stop") == 0) {
    App::emergencyStop("stop dari aplikasi");
    sendResponse(okJson(id));
    return;
  }
  if (strcmp(op, "log.list") == 0) {
    sendResponse(okJson(id, "\"logs\":" + BlackBox::listJson()));
    return;
  }
  if (strcmp(op, "log.get") == 0) {
    const char* name = doc["name"] | "";
    uint32_t size = 0;
    uint32_t crc = 0;
    if (!BlackBox::fileInfo(name, size, crc)) {
      sendResponse(errorJson(id, "log_not_found", "Log tidak ditemukan"));
      return;
    }
    const uint32_t offset = doc["offset"] | 0;
    if (!doc.containsKey("offset")) {
      char extra[128];
      snprintf(extra, sizeof(extra),
               "\"name\":\"%s\",\"size\":%lu,\"crc32\":%lu", name,
               static_cast<unsigned long>(size),
               static_cast<unsigned long>(crc));
      sendResponse(okJson(id, extra));
      return;
    }
    uint8_t buffer[512];
    const size_t sent = BlackBox::readChunk(name, offset, buffer, sizeof(buffer));
    String chunk(reinterpret_cast<const char*>(buffer), sent);
    queueMessage(fileHandle, chunk);
    char extra[160];
    snprintf(extra, sizeof(extra),
             "\"name\":\"%s\",\"offset\":%lu,\"sent\":%u,\"size\":%lu,\"crc32\":%lu",
             name, static_cast<unsigned long>(offset),
             static_cast<unsigned>(sent), static_cast<unsigned long>(size),
             static_cast<unsigned long>(crc));
    sendResponse(okJson(id, extra));
    return;
  }
  if (strcmp(op, "log.delete") == 0) {
    if (!BlackBox::remove(doc["name"] | "")) {
      sendResponse(errorJson(id, "log_delete_failed", "Log tidak bisa dihapus"));
      return;
    }
    sendResponse(okJson(id));
    return;
  }
  if (strncmp(op, "firmware.", 9) == 0) {
    // Tahap akhir menurut dokumen: jangan pura-pura berhasil.
    sendResponse(errorJson(
        id, "not_implemented",
        "Ganti firmware lewat Bluetooth belum diimplementasikan pada tahap ini"));
    return;
  }
  sendResponse(errorJson(id, "unknown_op", "Operasi tidak ada di daftar putih"));
}

void handleFileChunk(const uint8_t* data, size_t length) {
  if (!receivingMission) return;
  fileAssembly.concat(reinterpret_cast<const char*>(data), length);
  char ack[64];
  snprintf(ack, sizeof(ack),
           "{\"id\":0,\"ok\":true,\"ack\":%u,\"received\":%u}",
           static_cast<unsigned>(fileAssembly.length()),
           static_cast<unsigned>(fileAssembly.length()));
  sendResponse(ack);
  if (fileAssembly.length() < missionExpectedSize) return;
  receivingMission = false;
  const uint32_t crc = BlackBox::crc32(
      reinterpret_cast<const uint8_t*>(fileAssembly.c_str()),
      fileAssembly.length());
  if (fileAssembly.length() != missionExpectedSize || crc != missionExpectedCrc) {
    sendResponse(errorJson(0, "crc_mismatch",
                           "Transfer misi rusak, berkas lama tetap utuh"));
    fileAssembly = "";
    return;
  }
  String err;
  if (!Mission::saveJsonString(fileAssembly, err)) {
    sendResponse(errorJson(0, "mission_invalid", err));
  } else {
    sendResponse(okJson(0, "\"mission_saved\":true,\"mission\":" +
                               Mission::toJsonString()));
  }
  fileAssembly = "";
}

// Bingkai potongan: byte0 nomor urut, byte1 = 1 bila potongan terakhir.
// characteristic_id yang kita tetapkan saat addGATTCharacteristicDynamic.
constexpr uint16_t kIdTelemetry = 1;
constexpr uint16_t kIdCommand = 2;
constexpr uint16_t kIdResponse = 3;
constexpr uint16_t kIdFile = 4;

void onFramedWrite(uint16_t attHandle, const uint8_t* data, uint16_t length) {
  if (length < 2) return;
  // BTstackLib mengabaikan characteristic_id dan meneruskan ATT handle
  // asli ke callback, jadi bandingkan dengan handle hasil pendaftaran.
  // Tulis CCCD (mengaktifkan notify) handle-nya berbeda dan diabaikan.
  const bool last = data[1] == 1;
  if (attHandle == commandHandle) {
    if (data[0] == '{') {
      // Toleransi: aplikasi yang mengirim JSON mentah tanpa bingkai.
      handleCommand(String(reinterpret_cast<const char*>(data), length));
      return;
    }
    commandAssembly.concat(reinterpret_cast<const char*>(data + 2), length - 2);
    if (commandAssembly.length() > 8192) commandAssembly = "";
    if (last) {
      String json = commandAssembly;
      commandAssembly = "";
      handleCommand(json);
    }
  } else if (attHandle == fileHandle) {
    handleFileChunk(data + 2, length - 2);
  }
}

int gattWriteCallback(uint16_t valueHandle, uint8_t* buffer, uint16_t size) {
  onFramedWrite(valueHandle, buffer, size);
  return 0;
}

uint16_t gattReadCallback(uint16_t /*valueHandle*/, uint8_t* /*buffer*/,
                          uint16_t /*bufferSize*/) {
  return 0;
}

void deviceConnectedCallback(BLEStatus status, BLEDevice* device) {
  if (status != BLE_STATUS_OK || !device) return;
  isConnected = true;
  connectionHandle = device->getHandle();
  App::onBleConnected();
}

void deviceDisconnectedCallback(BLEDevice* /*device*/) {
  isConnected = false;
  connectionHandle = 0;
  outQueue.clear();
  commandAssembly = "";
  receivingMission = false;
  App::onBleDisconnected();  // termasuk menghentikan Mode Tes
  if (radioOn) BTstack.startAdvertising();
}

void pumpOutgoing() {
  if (!isConnected || outQueue.empty()) return;
  Outgoing& msg = outQueue.front();
  const size_t remaining = msg.payload.length() - msg.offset;
  const size_t take = remaining < chunkPayload ? remaining : chunkPayload;
  const bool last = msg.offset + take >= msg.payload.length();
  uint8_t frame[2 + 512];
  frame[0] = msg.sequence;
  frame[1] = last ? 1 : 0;
  memcpy(frame + 2, msg.payload.c_str() + msg.offset, take);
  if (!att_server_can_send_packet_now(connectionHandle)) {
    att_server_request_can_send_now_event(connectionHandle);
    return;
  }
  const uint8_t status =
      att_server_notify(connectionHandle, msg.handle, frame, take + 2);
  if (status != 0) {
    // MTU mungkin lebih kecil: perkecil potongan dan coba lagi nanti.
    if (chunkPayload > 160) chunkPayload = chunkPayload / 2;
    att_server_request_can_send_now_event(connectionHandle);
    return;
  }
  msg.offset += take;
  msg.sequence++;
  if (last) outQueue.erase(outQueue.begin());
}

}  // namespace

void begin() {
  BTstack.setBLEDeviceConnectedCallback(deviceConnectedCallback);
  BTstack.setBLEDeviceDisconnectedCallback(deviceDisconnectedCallback);
  BTstack.setGATTCharacteristicRead(gattReadCallback);
  BTstack.setGATTCharacteristicWrite(gattWriteCallback);

  BTstack.addGATTService(new UUID(kServiceUuid));
  telemetryHandle = BTstack.addGATTCharacteristicDynamic(
      new UUID(kTelemetryUuid), ATT_PROPERTY_NOTIFY, kIdTelemetry);
  commandHandle = BTstack.addGATTCharacteristicDynamic(
      new UUID(kCommandUuid), ATT_PROPERTY_WRITE, kIdCommand);
  responseHandle = BTstack.addGATTCharacteristicDynamic(
      new UUID(kResponseUuid), ATT_PROPERTY_NOTIFY, kIdResponse);
  fileHandle = BTstack.addGATTCharacteristicDynamic(
      new UUID(kFileUuid), ATT_PROPERTY_WRITE | ATT_PROPERTY_NOTIFY, kIdFile);

  // Pairing: passkey tetap dari parameter (bawaan 0000 -> BLE 000000),
  // bonding wajib, satu koneksi aktif.
  const int pin = atoi(App::settings().blePin);
  sm_set_io_capabilities(IO_CAPABILITY_DISPLAY_ONLY);
  sm_set_authentication_requirements(SM_AUTHREQ_BONDING |
                                     SM_AUTHREQ_MITM_PROTECTION |
                                     SM_AUTHREQ_SECURE_CONNECTION);
  sm_use_fixed_passkey_in_display_role(static_cast<uint32_t>(pin));

  String name = "SAUVAC-";
  name += App::settings().robotName;
  BTstack.setup(name.c_str());
  stackStarted = true;
  radioOn = true;
  BTstack.startAdvertising();
}

void update() {
  if (!stackStarted) return;
  BTstack.loop();
  // Kirim beberapa potongan per putaran agar loop kontrol tidak tersendat.
  for (int i = 0; i < 16; ++i) pumpOutgoing();
}

bool connected() { return isConnected; }

void setRadioEnabled(bool enabled) {
  if (!stackStarted || enabled == radioOn) return;
  radioOn = enabled;
  if (enabled) {
    BTstack.startAdvertising();
  } else {
    // Berhenti mengiklankan dan putuskan koneksi: radio servis mati
    // selama misi. Chip CYW43 tidak dimatikan total pada tahap ini.
    BTstack.stopAdvertising();
    if (isConnected && connectionHandle != 0) {
      gap_disconnect(connectionHandle);
    }
    outQueue.clear();
  }
}

bool radioEnabled() { return radioOn; }

void notifyTelemetry(const String& json) {
  if (!isConnected) return;
  // Telemetri lama tidak menumpuk: hanya satu antrean telemetri.
  for (auto it = outQueue.begin(); it != outQueue.end(); ++it) {
    if (it->handle == telemetryHandle) {
      outQueue.erase(it);
      break;
    }
  }
  queueMessage(telemetryHandle, json);
}

}  // namespace BleApp
