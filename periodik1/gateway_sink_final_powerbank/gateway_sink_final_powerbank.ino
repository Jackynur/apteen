#define BLYNK_TEMPLATE_ID   "YOUR_BLYNK_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "IOT GURAME"
#define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_AUTH_TOKEN"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <BlynkSimpleEsp32.h>
#include <SPI.h>
#include <LoRa.h>
#include <time.h>
#include <esp_system.h>

// =====================================================================
// WIFI DAN HOSTING
// =====================================================================
const char WIFI_SSID[] = "YOUR_WIFI_SSID";
const char WIFI_PASS[] = "YOUR_WIFI_PASSWORD";

const char HOST_INGEST_URL[] =
  "YOUR_HOSTING_ENDPOINT";

// =====================================================================
// NTP / WAKTU WIB GATEWAY
// Tidak mengubah timestamp node; timestamp node berasal dari RTC DS3231.
// =====================================================================
#define GMT_OFFSET_SEC             25200L
#define DAYLIGHT_OFFSET_SEC        0

const char NTP_SERVER_1[] = "pool.ntp.org";
const char NTP_SERVER_2[] = "time.google.com";
const char NTP_SERVER_3[] = "time.cloudflare.com";

#define NTP_START_TIMEOUT_MS       12000UL
#define NTP_RETRY_INTERVAL_MS      60000UL

bool ntpReady = false;
unsigned long lastNtpAttemptMs = 0;

// =====================================================================
// LORA RFM95W
// =====================================================================
#define LORA_SS                    5
#define LORA_RST                   14
#define LORA_DIO0                  2
#define LORA_FREQUENCY             915E6

// Frekuensi dan CRC harus sama pada gateway dan seluruh node.
// SF, bandwidth, coding rate, dan TX power memakai bawaan LoRa.h.

#define EXPECTED_FIELDS            16
#define MAX_PACKET_LEN             255

// Tunggu sebentar sebelum sink membalas TIME.
// Node langsung masuk mode receive setelah mengirim.
#define TIME_REPLY_DELAY_MS        80UL

// =====================================================================
// INTERVAL KONEKSI
// =====================================================================
#define WIFI_RETRY_MS              15000UL
#define BLYNK_RETRY_MS             30000UL
#define BLYNK_TIMEOUT_MS           1000UL
#define HOST_RETRY_MS              15000UL

#define HTTP_TIMEOUT_MS            12000
#define HTTP_MAX_RETRY             3
#define HTTP_RETRY_DELAY_MS        3000UL

// =====================================================================
// POWERBANK KEEP-ALIVE OPSIONAL
//
// Default 0: tanpa rangkaian beban tambahan.
// Ubah menjadi 1 hanya jika sudah memasang:
// GPIO 27 -> resistor 220 ohm -> gate MOSFET logic-level
// gate -> resistor 10k -> GND
// drain MOSFET -> resistor beban 100 ohm / minimal 1 watt -> 5 V
// source MOSFET -> GND
//
// Jangan pasang resistor beban langsung ke GPIO.
// =====================================================================
#define USE_POWERBANK_KEEP_ALIVE   0
#define POWERBANK_KEEP_ALIVE_PIN   27
#define KEEP_ALIVE_INTERVAL_MS     15000UL
#define KEEP_ALIVE_PULSE_MS        1800UL

bool keepAlivePulseActive = false;
unsigned long keepAliveLastPulseMs = 0;
unsigned long keepAlivePulseStartMs = 0;

// =====================================================================
// DATA NODE
// =====================================================================
struct NodeData {
  bool valid;
  bool pendingBlynk;
  bool pendingHosting;

  int nodeId;
  String timestamp;

  float batteryVoltage;
  float currentMa;
  int adc;
  float turbidityVoltage;
  float ntu;

  float energyMWh;
  float intervalSec;
  float usedMah;
  float totalUsedMah;
  float batteryPercent;
  float remainingMah;

  String reason;
  String status;
  String scenario;

  int rssi;
  float snr;

  unsigned long lastHostAttemptMs;
};

NodeData node1Data;
NodeData node2Data;

bool loraOK = false;

unsigned long lastWifiAttemptMs = 0;
unsigned long lastBlynkAttemptMs = 0;

bool previousWifiConnected = false;
bool previousBlynkConnected = false;

// =====================================================================
// UTILITAS
// =====================================================================
void clearNodeData(NodeData &data) {
  data.valid = false;
  data.pendingBlynk = false;
  data.pendingHosting = false;

  data.nodeId = 0;
  data.timestamp = "";

  data.batteryVoltage = 0.0f;
  data.currentMa = 0.0f;
  data.adc = 0;
  data.turbidityVoltage = 0.0f;
  data.ntu = 0.0f;

  data.energyMWh = 0.0f;
  data.intervalSec = 0.0f;
  data.usedMah = 0.0f;
  data.totalUsedMah = 0.0f;
  data.batteryPercent = -1.0f;
  data.remainingMah = -1.0f;

  data.reason = "";
  data.status = "";
  data.scenario = "";

  data.rssi = 0;
  data.snr = 0.0f;

  data.lastHostAttemptMs = 0;
}

String jsonEscape(const String &value) {
  String escaped;
  escaped.reserve(value.length() + 16);

  for (size_t i = 0; i < value.length(); i++) {
    char c = value.charAt(i);

    switch (c) {
      case '"':  escaped += "\\\""; break;
      case '\\': escaped += "\\\\"; break;
      case '\b': escaped += "\\b";  break;
      case '\f': escaped += "\\f";  break;
      case '\n': escaped += "\\n";  break;
      case '\r': escaped += "\\r";  break;
      case '\t': escaped += "\\t";  break;

      default:
        if ((uint8_t)c >= 0x20) {
          escaped += c;
        }
        break;
    }
  }

  return escaped;
}

void printResetReason() {
  esp_reset_reason_t reason = esp_reset_reason();

  Serial.printf("[reset] kode=%d | ", (int)reason);

  switch (reason) {
    case ESP_RST_POWERON:
      Serial.println("POWER_ON");
      break;

    case ESP_RST_EXT:
      Serial.println("EXTERNAL_RESET");
      break;

    case ESP_RST_SW:
      Serial.println("SOFTWARE_RESET");
      break;

    case ESP_RST_PANIC:
      Serial.println("PANIC/CRASH");
      break;

    case ESP_RST_INT_WDT:
      Serial.println("INTERRUPT_WATCHDOG");
      break;

    case ESP_RST_TASK_WDT:
      Serial.println("TASK_WATCHDOG");
      break;

    case ESP_RST_WDT:
      Serial.println("WATCHDOG");
      break;

    case ESP_RST_BROWNOUT:
      Serial.println("BROWNOUT/TEGANGAN_TURUN");
      break;

    default:
      Serial.println("LAINNYA");
      break;
  }
}

// =====================================================================
// POWERBANK KEEP-ALIVE
// =====================================================================
void initializePowerbankKeepAlive() {
#if USE_POWERBANK_KEEP_ALIVE
  pinMode(POWERBANK_KEEP_ALIVE_PIN, OUTPUT);
  digitalWrite(POWERBANK_KEEP_ALIVE_PIN, LOW);

  keepAlivePulseActive = false;
  keepAliveLastPulseMs = millis();

  Serial.println(
    "[powerbank] Keep-alive hardware AKTIF pada GPIO 27"
  );
#else
  Serial.println(
    "[powerbank] Keep-alive hardware NONAKTIF; Wi-Fi sleep dimatikan"
  );
#endif
}

void servicePowerbankKeepAlive() {
#if USE_POWERBANK_KEEP_ALIVE
  unsigned long nowMs = millis();

  if (!keepAlivePulseActive &&
      nowMs - keepAliveLastPulseMs >= KEEP_ALIVE_INTERVAL_MS) {

    digitalWrite(POWERBANK_KEEP_ALIVE_PIN, HIGH);

    keepAlivePulseActive = true;
    keepAlivePulseStartMs = nowMs;

    Serial.println("[powerbank] Pulsa beban ON");
  }

  if (keepAlivePulseActive &&
      nowMs - keepAlivePulseStartMs >= KEEP_ALIVE_PULSE_MS) {

    digitalWrite(POWERBANK_KEEP_ALIVE_PIN, LOW);

    keepAlivePulseActive = false;
    keepAliveLastPulseMs = nowMs;

    Serial.println("[powerbank] Pulsa beban OFF");
  }
#endif
}

// =====================================================================
// NTP
// =====================================================================
bool readLocalTimeWib(
  struct tm &timeInfo,
  uint32_t timeoutMs
) {
  return getLocalTime(&timeInfo, timeoutMs);
}

bool synchronizeNtp(uint32_t timeoutMs) {
  if (WiFi.status() != WL_CONNECTED) {
    ntpReady = false;
    return false;
  }

  lastNtpAttemptMs = millis();

  configTime(
    GMT_OFFSET_SEC,
    DAYLIGHT_OFFSET_SEC,
    NTP_SERVER_1,
    NTP_SERVER_2,
    NTP_SERVER_3
  );

  Serial.print("[ntp] Sinkronisasi WIB");

  unsigned long startedMs = millis();
  struct tm timeInfo;

  while (millis() - startedMs < timeoutMs) {
    if (readLocalTimeWib(timeInfo, 500)) {
      ntpReady = true;

      Serial.println();

      Serial.printf(
        "[ntp] WIB %04d-%02d-%02d %02d:%02d:%02d\n",
        timeInfo.tm_year + 1900,
        timeInfo.tm_mon + 1,
        timeInfo.tm_mday,
        timeInfo.tm_hour,
        timeInfo.tm_min,
        timeInfo.tm_sec
      );

      return true;
    }

    Serial.print(".");
    servicePowerbankKeepAlive();
    delay(100);
  }

  Serial.println();
  Serial.println("[ntp] Belum berhasil");

  ntpReady = false;
  return false;
}

void maintainNtp() {
  if (ntpReady) {
    struct tm timeInfo;

    if (readLocalTimeWib(timeInfo, 10)) {
      return;
    }

    ntpReady = false;
  }

  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (millis() - lastNtpAttemptMs >= NTP_RETRY_INTERVAL_MS) {
    synchronizeNtp(5000UL);
  }
}

// =====================================================================
// BLYNK
// =====================================================================
BLYNK_CONNECTED() {
  Serial.println("[blynk] ONLINE");

  if (node1Data.valid) {
    node1Data.pendingBlynk = true;
  }

  if (node2Data.valid) {
    node2Data.pendingBlynk = true;
  }
}

// =====================================================================
// WIFI
// =====================================================================
void initializeNetwork() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  // Menonaktifkan power-save Wi-Fi:
  // koneksi lebih stabil dan arus sink tidak terlalu rendah.
  WiFi.setSleep(false);

  Serial.printf(
    "[wifi] Menghubungkan ke %s\n",
    WIFI_SSID
  );

  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Blynk.config(BLYNK_AUTH_TOKEN);
}

void maintainNetwork() {
  bool wifiConnected =
    WiFi.status() == WL_CONNECTED;

  if (wifiConnected != previousWifiConnected) {
    previousWifiConnected = wifiConnected;

    if (wifiConnected) {
      Serial.printf(
        "[wifi] ONLINE | IP=%s | RSSI=%d dBm\n",
        WiFi.localIP().toString().c_str(),
        WiFi.RSSI()
      );

      // Setelah koneksi baru terbentuk, coba sinkronisasi NTP.
      ntpReady = false;
      lastNtpAttemptMs = 0;
    } else {
      Serial.println("[wifi] OFFLINE");
      ntpReady = false;
    }
  }

  if (!wifiConnected) {
    if (millis() - lastWifiAttemptMs >= WIFI_RETRY_MS) {
      lastWifiAttemptMs = millis();

      Serial.println("[wifi] Mencoba koneksi ulang...");

      // Tidak melakukan disconnect berulang agar koneksi tidak di-reset terus.
      WiFi.reconnect();
    }

    previousBlynkConnected = false;
    return;
  }

  // Timeout pendek agar sink tidak terlalu lama berhenti menerima LoRa.
  if (!Blynk.connected()) {
    if (millis() - lastBlynkAttemptMs >= BLYNK_RETRY_MS) {
      lastBlynkAttemptMs = millis();

      Serial.print("[blynk] Connecting... ");

      bool connected =
        Blynk.connect(BLYNK_TIMEOUT_MS);

      Serial.println(
        connected ? "OK" : "belum terhubung"
      );
    }

    previousBlynkConnected = false;
    return;
  }

  if (!previousBlynkConnected) {
    previousBlynkConnected = true;
    Serial.println("[blynk] Device terhubung");
  }

  Blynk.run();
}

// =====================================================================
// LORA
// =====================================================================
bool initializeLoRa() {
  SPI.begin(18, 19, 23, LORA_SS);

  LoRa.setPins(
    LORA_SS,
    LORA_RST,
    LORA_DIO0
  );

  if (!LoRa.begin(LORA_FREQUENCY)) {
    Serial.println("[lora] GAGAL");
    loraOK = false;
    return false;
  }
  LoRa.enableCrc();

  LoRa.receive();

  loraOK = true;

  Serial.println(
    "[lora] RECEIVER 915 MHz | parameter default library | CRC aktif"
  );

  return true;
}

bool sendTimeSyncToNode(int targetNodeId) {
  if (!loraOK) {
    return false;
  }

  struct tm timeInfo;

  // Sesudah sinkronisasi pertama, waktu sistem tetap berjalan.
  if (!readLocalTimeWib(timeInfo, 100)) {
    Serial.println(
      "[time-sync] Waktu NTP belum tersedia"
    );

    LoRa.receive();
    return false;
  }

  ntpReady = true;

  char packet[80];

  snprintf(
    packet,
    sizeof(packet),
    "TIME,%d,%04d,%02d,%02d,%02d,%02d,%02d",
    targetNodeId,
    timeInfo.tm_year + 1900,
    timeInfo.tm_mon + 1,
    timeInfo.tm_mday,
    timeInfo.tm_hour,
    timeInfo.tm_min,
    timeInfo.tm_sec
  );

  LoRa.idle();
  delay(TIME_REPLY_DELAY_MS);

  if (LoRa.beginPacket() != 1) {
    Serial.println(
      "[time-sync] Gagal memulai balasan"
    );

    LoRa.receive();
    return false;
  }

  LoRa.print(packet);

  int result = LoRa.endPacket();

  LoRa.receive();

  if (result == 1) {
    Serial.printf(
      "[time-sync] Dikirim ke Node %d | %s\n",
      targetNodeId,
      packet
    );

    return true;
  }

  Serial.printf(
    "[time-sync] Gagal dikirim ke Node %d\n",
    targetNodeId
  );

  return false;
}

// =====================================================================
// PARSER CSV
// =====================================================================
bool splitCsvPayload(
  const String &payload,
  String fields[],
  int expectedFields
) {
  int fieldIndex = 0;
  int startIndex = 0;

  for (int i = 0; i <= payload.length(); i++) {
    bool separator =
      i == payload.length() ||
      payload.charAt(i) == ',';

    if (!separator) continue;

    if (fieldIndex >= expectedFields) {
      return false;
    }

    fields[fieldIndex] =
      payload.substring(startIndex, i);

    fields[fieldIndex].trim();

    fieldIndex++;
    startIndex = i + 1;
  }

  return fieldIndex == expectedFields;
}

bool parseNodePayload(
  const String &payload,
  int packetRssi,
  float packetSnr,
  NodeData &result
) {
  String fields[EXPECTED_FIELDS];

  if (!splitCsvPayload(
        payload,
        fields,
        EXPECTED_FIELDS
      )) {
    Serial.println(
      "[parse] GAGAL: payload harus 16 field"
    );

    return false;
  }

  int nodeId = fields[0].toInt();

  if (nodeId != 1 && nodeId != 2) {
    Serial.printf(
      "[parse] NODE_ID %d tidak valid\n",
      nodeId
    );

    return false;
  }

  result.valid = true;
  result.pendingBlynk = true;
  result.pendingHosting = true;

  result.nodeId = nodeId;
  result.timestamp = fields[1];

  result.batteryVoltage = fields[2].toFloat();
  result.currentMa = fields[3].toFloat();
  result.adc = fields[4].toInt();
  result.turbidityVoltage = fields[5].toFloat();
  result.ntu = fields[6].toFloat();

  result.energyMWh = fields[7].toFloat();
  result.intervalSec = fields[8].toFloat();
  result.usedMah = fields[9].toFloat();
  result.totalUsedMah = fields[10].toFloat();
  result.batteryPercent = fields[11].toFloat();
  result.remainingMah = fields[12].toFloat();

  result.reason = fields[13];
  result.status = fields[14];
  result.scenario = fields[15];

  result.rssi = packetRssi;
  result.snr = packetSnr;

  result.lastHostAttemptMs = 0;

  return true;
}

// =====================================================================
// SERIAL MONITOR
// =====================================================================
void printNodeData(
  const NodeData &data,
  const String &rawPayload
) {
  Serial.println();

  Serial.println(
    "============================================================"
  );

  Serial.printf(
    "[rx] NODE %d | RSSI=%d dBm | SNR=%.2f dB\n",
    data.nodeId,
    data.rssi,
    data.snr
  );

  Serial.printf(
    "Waktu            : %s\n",
    data.timestamp.c_str()
  );

  Serial.printf(
    "NTU              : %.2f\n",
    data.ntu
  );

  Serial.printf(
    "Status           : %s\n",
    data.status.c_str()
  );

  Serial.printf(
    "Reason           : %s\n",
    data.reason.c_str()
  );

  Serial.printf(
    "Baterai          : %.2f %%\n",
    data.batteryPercent
  );

  Serial.printf(
    "Tegangan         : %.3f V\n",
    data.batteryVoltage
  );

  Serial.printf(
    "Arus             : %.3f mA\n",
    data.currentMa
  );

  Serial.printf(
    "Energi           : %.4f mWh\n",
    data.energyMWh
  );

  Serial.printf(
    "Interval TX      : %.1f detik\n",
    data.intervalSec
  );

  Serial.printf(
    "ADC / Sensor V   : %d / %.3f V\n",
    data.adc,
    data.turbidityVoltage
  );

  Serial.printf(
    "Scenario         : %s\n",
    data.scenario.c_str()
  );

  Serial.println("[raw]");
  Serial.println(rawPayload);

  Serial.println(
    "============================================================"
  );
}

// =====================================================================
// BLYNK
// =====================================================================
void publishNode1ToBlynk(const NodeData &data) {
  Blynk.virtualWrite(V0, data.ntu);
  Blynk.virtualWrite(V1, data.status);
  Blynk.virtualWrite(V2, data.batteryPercent);
  Blynk.virtualWrite(V3, data.batteryVoltage);
  Blynk.virtualWrite(V4, data.currentMa);
  Blynk.virtualWrite(V5, data.energyMWh);
  Blynk.virtualWrite(V6, data.rssi);
  Blynk.virtualWrite(V7, data.reason);
  Blynk.virtualWrite(V8, data.timestamp);
  Blynk.virtualWrite(V9, data.snr);
}

void publishNode2ToBlynk(const NodeData &data) {
  Blynk.virtualWrite(V10, data.ntu);
  Blynk.virtualWrite(V11, data.status);
  Blynk.virtualWrite(V12, data.batteryPercent);
  Blynk.virtualWrite(V13, data.batteryVoltage);
  Blynk.virtualWrite(V14, data.currentMa);
  Blynk.virtualWrite(V15, data.energyMWh);
  Blynk.virtualWrite(V16, data.rssi);
  Blynk.virtualWrite(V17, data.reason);
  Blynk.virtualWrite(V18, data.timestamp);
  Blynk.virtualWrite(V19, data.snr);
}

void publishPendingBlynk() {
  if (!Blynk.connected()) {
    return;
  }

  if (node1Data.valid &&
      node1Data.pendingBlynk) {

    publishNode1ToBlynk(node1Data);
    node1Data.pendingBlynk = false;

    Serial.println("[blynk] Node 1 dikirim");
  }

  if (node2Data.valid &&
      node2Data.pendingBlynk) {

    publishNode2ToBlynk(node2Data);
    node2Data.pendingBlynk = false;

    Serial.println("[blynk] Node 2 dikirim");
  }
}

// =====================================================================
// JSON HOSTING
// =====================================================================
String buildHostingJson(const NodeData &data) {
  String json;
  json.reserve(700);

  json += "{";
  json += "\"node_id\":" + String(data.nodeId);
  json += ",\"timestamp\":\"" + jsonEscape(data.timestamp) + "\"";
  json += ",\"batt_v\":" + String(data.batteryVoltage, 3);
  json += ",\"curr_ma\":" + String(data.currentMa, 3);
  json += ",\"adc\":" + String(data.adc);
  json += ",\"turb_v\":" + String(data.turbidityVoltage, 3);
  json += ",\"turb_ntu\":" + String(data.ntu, 2);
  json += ",\"energy_mwh\":" + String(data.energyMWh, 6);
  json += ",\"interval_sec\":" + String(data.intervalSec, 1);
  json += ",\"used_mah\":" + String(data.usedMah, 6);
  json += ",\"total_used_mah\":" + String(data.totalUsedMah, 6);
  json += ",\"batt_pct\":" + String(data.batteryPercent, 2);
  json += ",\"remaining_mah\":" + String(data.remainingMah, 2);
  json += ",\"reason\":\"" + jsonEscape(data.reason) + "\"";
  json += ",\"status\":\"" + jsonEscape(data.status) + "\"";
  json += ",\"scenario\":\"" + jsonEscape(data.scenario) + "\"";
  json += ",\"rssi\":" + String(data.rssi);
  json += ",\"snr\":" + String(data.snr, 2);
  json += "}";

  return json;
}

// =====================================================================
// HTTPS HOSTING
// =====================================================================
bool sendToHosting(const NodeData &data) {
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  String payload =
    buildHostingJson(data);

  for (int attempt = 1;
       attempt <= HTTP_MAX_RETRY;
       attempt++) {

    WiFiClientSecure secureClient;
    secureClient.setInsecure();

    HTTPClient http;

    if (!http.begin(
          secureClient,
          HOST_INGEST_URL
        )) {
      Serial.println(
        "[web] Gagal membuka URL"
      );

      return false;
    }

    http.setTimeout(HTTP_TIMEOUT_MS);
    http.setReuse(false);

    http.addHeader(
      "Content-Type",
      "application/json"
    );

    http.addHeader(
      "Accept",
      "application/json"
    );

    http.addHeader(
      "User-Agent",
      "ESP32-Tambak-Powerbank/1.0"
    );

    http.addHeader(
      "Connection",
      "close"
    );

    Serial.printf(
      "[web] Node %d attempt %d/%d...\n",
      data.nodeId,
      attempt,
      HTTP_MAX_RETRY
    );

    int httpCode =
      http.POST(payload);

    String response = "";

    if (httpCode > 0) {
      response = http.getString();
    }

    http.end();

    if (httpCode >= 200 &&
        httpCode < 300) {

      Serial.printf(
        "[web] Node %d tersimpan | HTTP %d | %s\n",
        data.nodeId,
        httpCode,
        response.c_str()
      );

      return true;
    }

    if (httpCode > 0) {
      Serial.printf(
        "[web] Ditolak | HTTP %d | %s\n",
        httpCode,
        response.substring(0, 180).c_str()
      );

      return false;
    }

    Serial.printf(
      "[web] Network error %d\n",
      httpCode
    );

    if (attempt < HTTP_MAX_RETRY) {
      delay(HTTP_RETRY_DELAY_MS);

      if (WiFi.status() != WL_CONNECTED) {
        WiFi.reconnect();
      }
    }
  }

  return false;
}

void publishPendingHosting() {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (node1Data.valid &&
      node1Data.pendingHosting &&
      (node1Data.lastHostAttemptMs == 0 ||
       millis() - node1Data.lastHostAttemptMs >= HOST_RETRY_MS)) {

    node1Data.lastHostAttemptMs = millis();

    if (sendToHosting(node1Data)) {
      node1Data.pendingHosting = false;
    }
  }

  if (node2Data.valid &&
      node2Data.pendingHosting &&
      (node2Data.lastHostAttemptMs == 0 ||
       millis() - node2Data.lastHostAttemptMs >= HOST_RETRY_MS)) {

    node2Data.lastHostAttemptMs = millis();

    if (sendToHosting(node2Data)) {
      node2Data.pendingHosting = false;
    }
  }
}

// =====================================================================
// TERIMA LORA
// =====================================================================
void receiveLoRaPacket() {
  if (!loraOK) {
    return;
  }

  int packetSize =
    LoRa.parsePacket();

  if (packetSize <= 0) {
    return;
  }

  if (packetSize > MAX_PACKET_LEN) {
    Serial.printf(
      "[lora] Paket terlalu panjang: %d\n",
      packetSize
    );

    while (LoRa.available()) {
      LoRa.read();
    }

    LoRa.receive();
    return;
  }

  String payload;
  payload.reserve(packetSize + 1);

  while (LoRa.available()) {
    char c = (char)LoRa.read();

    if (c != '\r' && c != '\n') {
      payload += c;
    }
  }

  payload.trim();

  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  NodeData parsed;
  clearNodeData(parsed);

  if (!parseNodePayload(
        payload,
        rssi,
        snr,
        parsed
      )) {

    Serial.println(
      "[lora] Payload ditolak:"
    );

    Serial.println(payload);

    LoRa.receive();
    return;
  }

  printNodeData(parsed, payload);

  // Node memakai RTC DS3231 yang sudah disetel ke WIB.
  // Paket TIME tidak dikirim karena firmware node saat ini tidak
  // membuka mode receive setelah transmisi.

  if (parsed.nodeId == 1) {
    node1Data = parsed;
  } else {
    node2Data = parsed;
  }

  LoRa.receive();
}

// =====================================================================
// STATUS GATEWAY
// =====================================================================
void printGatewayStatus() {
  static unsigned long lastPrintMs = 0;

  if (millis() - lastPrintMs < 30000UL) {
    return;
  }

  lastPrintMs = millis();

  Serial.printf(
    "[gateway] WiFi=%s | NTP=%s | Blynk=%s | LoRa=%s | Heap=%u\n",
    WiFi.status() == WL_CONNECTED ? "ONLINE" : "OFFLINE",
    ntpReady ? "READY" : "WAIT",
    Blynk.connected() ? "ONLINE" : "OFFLINE",
    loraOK ? "READY" : "ERROR",
    ESP.getFreeHeap()
  );
}

// =====================================================================
// SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(700);

  clearNodeData(node1Data);
  clearNodeData(node2Data);

  Serial.println();

  Serial.println(
    "============================================================"
  );

  Serial.println(
    " SINK IOT GURAME - POWERBANK READY + WIB"
  );

  Serial.println(
    "============================================================"
  );

  printResetReason();
  initializePowerbankKeepAlive();

  initializeNetwork();
  initializeLoRa();

  // Sink tetap dapat menerima LoRa walaupun internet belum siap.
  if (WiFi.status() == WL_CONNECTED) {
    synchronizeNtp(NTP_START_TIMEOUT_MS);
  }

  Serial.println(
    "[sink] Siap menerima Node 1 dan Node 2"
  );
}

// =====================================================================
// LOOP
// Prioritaskan LoRa agar balasan TIME tidak terlambat.
// =====================================================================
void loop() {
  servicePowerbankKeepAlive();

  receiveLoRaPacket();

  publishPendingBlynk();
  publishPendingHosting();

  maintainNetwork();
  maintainNtp();

  printGatewayStatus();

  delay(2);
}