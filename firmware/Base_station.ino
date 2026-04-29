/*
  BASE STATION (RECEIVER + FIREBASE GATEWAY)

  - Receives JSON via LoRa from field station
  - Uploads JSON to Firebase at /fieldData
  - Polls Firebase every 10 s:
      /esp32_commands/esp32_field_001
        {
          "command": "START"/"STOP",
          "status": "...",
          "timestamp": 17643.....,
          ...
        }

  - If timestamp is NEWER than the last processed one:
      START -> sends "P1" (pump ON) [spread over ~10 s]
      STOP  -> sends "P0" (pump OFF) [spread over ~10 s]
      updates:
        /esp32_commands/esp32_field_001/status
        /esp32_status/esp32_field_001
*/

#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <LoRa.h>
#include <stdint.h>

// -------- WiFi + Firebase ----------
#define WIFI_SSID      "vivo Y28 5G"
#define WIFI_PASSWORD  "Div89228847"
#define FIREBASE_HOST  "my-smart-farm-954f2-default-rtdb.asia-southeast1.firebasedatabase.app"

const char* DEVICE_ID = "esp32_field_001";

// -------- LoRa pins ----------
#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 26
#define LORA_FREQ 433E6

#define SCK   18
#define MISO  19
#define MOSI  23

// -------- timing ----------
unsigned long lastCmdCheck = 0;
const unsigned long CMD_CHECK_INTERVAL = 10000;  // 10 s

// last processed command timestamp (from Firebase)
uint64_t lastCommandTimestamp = 0;

// -------- helper: upload sensor JSON ----------
void uploadSensorData(const String& json) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("⚠ WiFi not connected, skip upload.");
    return;
  }

  HTTPClient http;
  String url = "https://" + String(FIREBASE_HOST) + "/fieldData.json";

  http.begin(url);
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(json);

  Serial.print("📡 Firebase Upload Status: ");
  Serial.println(code);

  http.end();
}

// -------- helper: send pump command over LoRa (spread over ~10s) ----------
void sendLoRaPumpCommand(bool on) {
  const char* cmd = on ? "P1" : "P0";
  Serial.print(on ? "🚰 Scheduling LoRa → P1" : "🛑 Scheduling LoRa → P0");
  Serial.println(" x10 over ~10s");

  for (int i = 0; i < 10; i++) {
    LoRa.beginPacket();
    LoRa.print(cmd);
    LoRa.endPacket();

    Serial.print("   ↳ burst ");
    Serial.print(i + 1);
    Serial.print("/10 sent: ");
    Serial.println(cmd);

    delay(1000); // 1 second between bursts
  }
}

// -------- helper: update /esp32_commands/<id>/status ----------
void setCommandStatus(const String& status) {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  String url = "https://" + String(FIREBASE_HOST)
               + "/esp32_commands/" + DEVICE_ID + "/status.json";

  http.begin(url);
  http.addHeader("Content-Type", "application/json");

  String body = "\"" + status + "\"";
  int code = http.PUT(body);

  Serial.print("📡 Command status update → ");
  Serial.print(status);
  Serial.print(" (HTTP ");
  Serial.print(code);
  Serial.println(")");

  http.end();
}

// -------- helper: update /esp32_status/<id> ----------
void updateEspStatus(const String& statusText, bool pumpRunning) {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  String url = "https://" + String(FIREBASE_HOST)
               + "/esp32_status/" + DEVICE_ID + ".json";

  http.begin(url);
  http.addHeader("Content-Type", "application/json");

  unsigned long nowMs = millis();
  String body = "{";
  body += "\"online\":true,";
  body += "\"pump_running\":" + String(pumpRunning ? "true" : "false") + ",";
  body += "\"irrigation_status\":\"" + statusText + "\",";
  body += "\"last_seen\":" + String(nowMs);
  body += "}";

  int code = http.PUT(body);

  Serial.print("📡 ESP status update HTTP: ");
  Serial.println(code);

  http.end();
}

// -------- check Firebase for command at /esp32_commands/<id> ----------
void checkFirebaseCommand() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("⚠ WiFi not connected, skip command check.");
    return;
  }

  HTTPClient http;
  String url = "https://" + String(FIREBASE_HOST)
               + "/esp32_commands/" + DEVICE_ID + ".json";

  Serial.print("\n🔍 Checking Firebase command at: ");
  Serial.println(url);

  http.begin(url);
  int code = http.GET();
  Serial.print("📡 Firebase GET → ");
  Serial.println(code);

  if (code != 200) {
    Serial.println("⚠ Non-200, skip.");
    http.end();
    return;
  }

  String body = http.getString();
  http.end();

  Serial.println("📥 Received JSON:");
  Serial.println(body);

  body.trim();
  if (body == "null" || body.length() < 3) {
    Serial.println("⏳ No command found here.");
    return;
  }

  DynamicJsonDocument doc(1024);
  DeserializationError err = deserializeJson(doc, body);
  if (err) {
    Serial.print("❌ JSON parse error: ");
    Serial.println(err.c_str());
    return;
  }

  String command  = doc["command"]  | "";
  String status   = doc["status"]   | "";
  uint64_t ts     = doc["timestamp"] | (uint64_t)0;

  if (command == "") {
    Serial.println("⚠ No 'command' field, ignoring.");
    return;
  }

  Serial.print("🔔 Command = ");
  Serial.print(command);
  Serial.print(" | status = ");
  Serial.print(status);
  Serial.print(" | timestamp = ");
  Serial.println((unsigned long)(ts & 0xFFFFFFFF)); // low 32 bits for log

  // Only process if this timestamp is newer
  if (ts <= lastCommandTimestamp) {
    Serial.println("ℹ Old command (timestamp not newer), ignoring.");
    return;
  }

  // Mark this command as processed
  lastCommandTimestamp = ts;

  if (command == "START") {
    Serial.println("🔥 NEW Firebase command: START → Pump ON");
    sendLoRaPumpCommand(true);
    setCommandStatus("RUNNING");
    updateEspStatus("RUNNING", true);

  } else if (command == "STOP") {
    Serial.println("🛑 NEW Firebase command: STOP → Pump OFF");
    sendLoRaPumpCommand(false);
    setCommandStatus("STOPPED");
    updateEspStatus("STOPPED", false);

  } else {
    Serial.print("⚠ Unknown command value: ");
    Serial.println(command);
  }
}

// -------- setup ----------
void setup() {
  Serial.begin(115200);
  delay(500);

  // WiFi
  Serial.print("📶 Connecting WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(400);
  }
  Serial.println("\n✔ WiFi connected!");

  // LoRa
  SPI.begin(SCK, MISO, MOSI);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("❌ LoRa init failed");
    while (1) delay(1000);
  }

  LoRa.setSpreadingFactor(12);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  Serial.println("📡 LoRa RX ready (Base station)");
}

// -------- loop ----------
void loop() {
  // 1) Receive sensor data from field
  int packetSize = LoRa.parsePacket();
  if (packetSize > 0) {
    String payload;
    while (LoRa.available()) payload += char(LoRa.read());

    Serial.println("\n📩 LoRa DATA RECEIVED:");
    Serial.println(payload);

    uploadSensorData(payload);
  }

  // 2) Periodically check Firebase for pump command
  unsigned long now = millis();
  if (now - lastCmdCheck > CMD_CHECK_INTERVAL) {
    lastCmdCheck = now;
    checkFirebaseCommand();
  }

  delay(5);
}