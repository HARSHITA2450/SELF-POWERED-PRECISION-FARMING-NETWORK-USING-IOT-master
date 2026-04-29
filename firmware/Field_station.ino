/*
  FIELD STATION (TRANSMITTER)
  ESP32 + MAX485 (NPK sensor) + SX1278 LoRa + DHT22 + Pump driver

  - Sends sensor data every 10s via LoRa as JSON
  - Always listens for LoRa commands from base station:
      "P1" -> pump ON
      "P0" -> pump OFF
*/

#include <HardwareSerial.h>
#include <SPI.h>
#include <LoRa.h>
#include <DHT.h>

// -------- DHT22 ----------
#define DHTPIN 15
#define DHTTYPE DHT22
DHT dht(DHTPIN, DHTTYPE);

// -------- Pump driver ----------
#define PUMP_PIN 25    // driver SIG here

// -------- RS485 / Modbus (NPK sensor) ----------
HardwareSerial RS485(2);
const int TX_PIN    = 17;
const int RX_PIN    = 16;
const int DE_RE_PIN = 27;

static const uint8_t  SLAVE_ADDR = 1;
static const uint32_t BAUD       = 4800;
static const uint32_t UART_CFG   = SERIAL_8N1;
static const uint16_t START_REG  = 0x0000;
static const uint16_t NUM_REGS   = 7;       // moisture, temp, EC, pH, N, P, K
static const uint8_t  MAX_RETRY  = 3;

// -------- LoRa ----------
const long LORA_FREQ = 433E6;
const int  LORA_SS   = 5;
const int  LORA_RST  = -1;   // RST not wired to ESP32
const int  LORA_DIO0 = 26;

// -------- timing ----------
unsigned long lastSendTime = 0;
const unsigned long SEND_INTERVAL = 10000;   // 10 seconds

// -------- Modbus CRC ----------
uint16_t modbusCRC(const uint8_t* buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
    }
  }
  return crc;
}

inline void rs485TxBegin() {
  digitalWrite(DE_RE_PIN, HIGH);
  delayMicroseconds(200);
}

inline void rs485TxEnd() {
  RS485.flush();
  delayMicroseconds(3000);
  digitalWrite(DE_RE_PIN, LOW);
  delayMicroseconds(3000);
}

bool modbusReadHolding(uint8_t addr, uint16_t startReg, uint16_t qty,
                       uint8_t* resp, size_t& respLen,
                       uint32_t timeoutMs = 800) {
  uint8_t req[8] = {
    addr,
    0x03,
    uint8_t(startReg >> 8),
    uint8_t(startReg),
    uint8_t(qty >> 8),
    uint8_t(qty),
    0,
    0
  };

  uint16_t crc = modbusCRC(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  while (RS485.available()) RS485.read();

  rs485TxBegin();
  RS485.write(req, 8);
  rs485TxEnd();

  uint32_t t0 = millis();
  size_t i = 0;
  while ((millis() - t0) < timeoutMs && i < 64) {
    while (RS485.available() && i < 64) {
      resp[i++] = RS485.read();
    }
  }

  respLen = i;
  if (i < 5) return false;
  if (resp[0] != addr) return false;
  if (resp[1] != 0x03) return false;

  uint16_t rcrc = resp[i - 2] | (uint16_t(resp[i - 1]) << 8);
  if (modbusCRC(resp, i - 2) != rcrc) return false;

  return true;
}

bool readSoil(uint16_t &moist, int16_t &temp10,
              uint16_t &ec, uint16_t &ph10,
              uint16_t &N, uint16_t &P, uint16_t &K) {
  uint8_t resp[64];
  size_t rlen = 0;

  for (uint8_t attempt = 0; attempt < MAX_RETRY; ++attempt) {
    if (!modbusReadHolding(SLAVE_ADDR, START_REG, NUM_REGS, resp, rlen)) {
      continue;
    }
    if (rlen < 3 + 2 * NUM_REGS + 2) continue;

    moist  = (resp[3]  << 8) | resp[4];
    temp10 = int16_t((resp[5]  << 8) | resp[6]);
    ec     = (resp[7]  << 8) | resp[8];
    ph10   = (resp[9]  << 8) | resp[10];
    N      = (resp[11] << 8) | resp[12];
    P      = (resp[13] << 8) | resp[14];
    K      = (resp[15] << 8) | resp[16];
    return true;
  }
  return false;
}

// -------- LoRa init ----------
void loraInit() {
  SPI.begin(18, 19, 23);   // SCK, MISO, MOSI
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa init failed. Check wiring/antenna.");
    while (1) delay(1000);
  }

  LoRa.setSpreadingFactor(12);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  Serial.println("LoRa OK (Field station)");
}

// -------- handle incoming pump command from base ----------
void handlePumpCommand() {
  int packetSize = LoRa.parsePacket();
  if (packetSize <= 0) return;

  String cmd;
  while (LoRa.available()) cmd += char(LoRa.read());
  cmd.trim();

  Serial.print("📥 LoRa CMD: ");
  Serial.println(cmd);

  if (cmd == "P1") {
    digitalWrite(PUMP_PIN, HIGH);
    Serial.println("🚰 Pump ON (GPIO25 = HIGH)");
  } else if (cmd == "P0") {
    digitalWrite(PUMP_PIN, LOW);
    Serial.println("🛑 Pump OFF (GPIO25 = LOW)");
  } else {
    Serial.println("Unknown command");
  }

  Serial.print("   -> digitalRead(PUMP_PIN) = ");
  Serial.println(digitalRead(PUMP_PIN));
}

// -------- setup ----------
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(DE_RE_PIN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);
  RS485.begin(BAUD, UART_CFG, RX_PIN, TX_PIN);
  RS485.setTimeout(1000);

  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);

  dht.begin();
  loraInit();

  Serial.println("\n=== FIELD STATION STARTED ===");
}

// -------- loop ----------
void loop() {
  // 1) Always listen for pump commands
  handlePumpCommand();

  // 2) Send sensor data every 10 seconds
  if (millis() - lastSendTime >= SEND_INTERVAL) {
    lastSendTime = millis();

    uint16_t moist = 0, ec = 0, ph10 = 0, N = 0, P = 0, K = 0;
    int16_t temp10 = 0;
    bool soilOK = readSoil(moist, temp10, ec, ph10, N, P, K);

    float soilMoist = soilOK ? moist  / 10.0f : 0.0f;
    float soilTemp  = soilOK ? temp10 / 10.0f : 0.0f;
    float soilpH    = soilOK ? ph10   / 10.0f : 0.0f;

    float airTemp = dht.readTemperature();
    float airHum  = dht.readHumidity();
    if (isnan(airTemp)) airTemp = 0;
    if (isnan(airHum))  airHum  = 0;

    char json[350];
    snprintf(json, sizeof(json),
      "{\"air_temp\":%.1f,\"air_hum\":%.1f,"
      "\"soil_moist\":%.1f,\"soil_temp\":%.1f,"
      "\"ec\":%u,\"ph\":%.1f,"
      "\"n\":%u,\"p\":%u,\"k\":%u,"
      "\"pump\":\"%s\",\"soil_ok\":%s}",
      airTemp, airHum,
      soilMoist, soilTemp,
      ec, soilpH,
      N, P, K,
      digitalRead(PUMP_PIN) ? "ON" : "OFF",
      soilOK ? "true" : "false"
    );

    LoRa.beginPacket();
    LoRa.print(json);
    LoRa.endPacket();

    Serial.println("\n📤 Sent to base:");
    Serial.println(json);
  }

  delay(3);  // tiny delay to keep CPU happy
}