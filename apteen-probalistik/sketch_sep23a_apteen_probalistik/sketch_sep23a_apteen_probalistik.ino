/*
  ============================================================================
  BASE STATION / SINK - APTEEN KLASIK (PASSIVE GATEWAY & NTP TIME AUTHORITY)
  ============================================================================
*/

// ============================================================================
// KONFIGURASI BLYNK
// ============================================================================
#define BLYNK_TEMPLATE_ID "YOUR_BLYNK_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "apteen"
#define BLYNK_AUTH_TOKEN "YOUR_BLYNK_AUTH_TOKEN"
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <SPI.h>
#include <LoRa.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <time.h>

// ============================================================================
// WIFI & HOSTING DATABASE
// ============================================================================
char wifiSsid[] = "YOUR_WIFI_SSID";
char wifiPassword[] = "YOUR_WIFI_PASSWORD";

#define ENABLE_HTTP_POST 1
const char *HOSTING_ENDPOINT = "YOUR_HOSTING_ENDPOINT";

#define DEBUG_ACK 0
const long GMT_OFFSET_SEC = 7L * 3600L; // WIB (UTC+7)
const int DAYLIGHT_OFFSET_SEC = 0;

// ============================================================================
// LORA PINS & PARAMETERS
// ============================================================================
#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 2
#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23

const long LORA_FREQUENCY = 915E6;
const byte LORA_SYNC_WORD = 0x34;

// Struktur Data Penerima
struct GatewayRecord {
  bool valid;
  uint32_t roundId;
  int chId;
  int sourceNodeId;
  String sourceRole;
  uint32_t sequence;
  String measuredAt;
  String receivedAt;
  float batteryVoltage;
  float currentMa;
  int adc;
  float turbidityVoltage;
  float turbidityNtu;
  float energyMWh;
  float intervalSec;
  float usedMah;
  float totalUsedMah;
  float batteryPercent;
  float remainingMah;
  String reason;
  String status;
  String scenario;
  int rssiCmToCh;
  float snrCmToCh;
  int rssiChToSink;
  float snrChToSink;
};

GatewayRecord latestNode1 = {};
GatewayRecord latestNode2 = {};
uint32_t lastSequenceNode1 = 0;
uint32_t lastSequenceNode2 = 0;
uint32_t lastTimeBroadcastEpoch = 0;

int splitCsv(const String &input, String fields[], int maxFields) {
  int count = 0, start = 0;
  for (int i = 0; i <= input.length(); i++) {
    if (i == input.length() || input.charAt(i) == ',') {
      if (count >= maxFields) return count + 1;
      fields[count++] = input.substring(start, i);
      start = i + 1;
    }
  }
  return count;
}

String currentWibTimestamp() {
  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 50)) return "UPTIME " + String(millis() / 1000UL) + " s";
  char buf[24];
  strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &timeInfo);
  return String(buf);
}

bool currentWibEpoch(uint32_t &epochOut) {
  time_t utcNow = time(nullptr);
  if (utcNow < 1704067200) return false;
  epochOut = (uint32_t)(utcNow + GMT_OFFSET_SEC);
  return true;
}

bool initializeLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQUENCY)) return false;
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setPreambleLength(8);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();
  LoRa.receive();
  return true;
}

void broadcastTimeNow() {
  if (WiFi.status() != WL_CONNECTED) return;
  uint32_t epoch = 0;
  if (!currentWibEpoch(epoch)) return;

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print("TIME," + String(epoch));
  LoRa.endPacket();
  LoRa.receive();
  lastTimeBroadcastEpoch = epoch;
  Serial.printf("[TIME] Broadcast jam acuan WIB: %lu\n", (unsigned long)epoch);
}

void publishToBlynk(const GatewayRecord &r) {
  if (!r.valid || !Blynk.connected()) return;
  int rssi = (r.sourceRole == "CM") ? r.rssiCmToCh : r.rssiChToSink;
  float snr = (r.sourceRole == "CM") ? r.snrCmToCh : r.snrChToSink;

  if (r.sourceNodeId == 1) {
    Blynk.virtualWrite(V0, r.turbidityNtu);
    Blynk.virtualWrite(V2, r.status);
    Blynk.virtualWrite(V4, r.batteryPercent);
    Blynk.virtualWrite(V6, r.batteryVoltage);
    Blynk.virtualWrite(V8, r.currentMa);
    Blynk.virtualWrite(V10, r.energyMWh);
    Blynk.virtualWrite(V12, rssi);
    Blynk.virtualWrite(V14, r.reason);
    Blynk.virtualWrite(V16, r.receivedAt);
    Blynk.virtualWrite(V18, snr);
  } else if (r.sourceNodeId == 2) {
    Blynk.virtualWrite(V1, r.turbidityNtu);
    Blynk.virtualWrite(V3, r.status);
    Blynk.virtualWrite(V5, r.batteryPercent);
    Blynk.virtualWrite(V7, r.batteryVoltage);
    Blynk.virtualWrite(V9, r.currentMa);
    Blynk.virtualWrite(V11, r.energyMWh);
    Blynk.virtualWrite(V13, rssi);
    Blynk.virtualWrite(V15, r.reason);
    Blynk.virtualWrite(V17, r.receivedAt);
    Blynk.virtualWrite(V19, snr);
  }
}

void postToHosting(const GatewayRecord &r) {
#if ENABLE_HTTP_POST
  if (WiFi.status() != WL_CONNECTED) return;
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (http.begin(client, HOSTING_ENDPOINT)) {
    http.addHeader("Content-Type", "application/json");
    String json = "{\"node_id\":" + String(r.sourceNodeId) + ",\"ch_id\":" + String(r.chId) +
                  ",\"node_role\":\"" + r.sourceRole + "\",\"measured_at\":\"" + r.measuredAt +
                  "\",\"batt_v\":" + String(r.batteryVoltage, 3) + ",\"curr_ma\":" + String(r.currentMa, 3) +
                  ",\"adc\":" + String(r.adc) + ",\"turb_v\":" + String(r.turbidityVoltage, 3) +
                  ",\"turb_ntu\":" + String(r.turbidityNtu, 2) + ",\"energy_mwh\":" + String(r.energyMWh, 6) +
                  ",\"interval_sec\":" + String(r.intervalSec, 1) + ",\"used_mah\":" + String(r.usedMah, 6) +
                  ",\"total_used_mah\":" + String(r.totalUsedMah, 6) + ",\"batt_pct\":" + String(r.batteryPercent, 2) +
                  ",\"remaining_mah\":" + String(r.remainingMah, 2) + ",\"reason\":\"" + r.reason +
                  "\",\"status\":\"" + r.status + "\",\"scenario\":\"" + r.scenario +
                  "\",\"rssi\":" + String(r.rssiChToSink) + ",\"snr\":" + String(r.snrChToSink, 2) + "}";
    http.POST(json);
    http.end();
  }
#endif
}

void receiveLoRa() {
  int size = LoRa.parsePacket();
  if (size <= 0) return;

  String p;
  while (LoRa.available()) p += (char)LoRa.read();
  if (!p.startsWith("AGG,")) return;

  String f[23];
  if (splitCsv(p, f, 23) != 23) return;

  GatewayRecord r = {};
  r.valid = true;
  r.roundId = strtoul(f[1].c_str(), nullptr, 10);
  r.chId = f[2].toInt();
  r.sourceNodeId = f[3].toInt();
  r.sourceRole = f[4];
  r.sequence = strtoul(f[5].c_str(), nullptr, 10);
  r.measuredAt = f[6];
  r.receivedAt = currentWibTimestamp();
  r.batteryVoltage = f[7].toFloat();
  r.currentMa = fabsf(f[8].toFloat());
  r.adc = f[9].toInt();
  r.turbidityVoltage = f[10].toFloat();
  r.turbidityNtu = f[11].toFloat();
  r.energyMWh = f[12].toFloat();
  r.intervalSec = f[13].toFloat();
  r.usedMah = f[14].toFloat();
  r.totalUsedMah = f[15].toFloat();
  r.batteryPercent = f[16].toFloat();
  r.remainingMah = f[17].toFloat();
  r.reason = f[18];
  r.status = f[19];
  r.scenario = f[20];
  r.rssiCmToCh = f[21].toInt();
  r.snrCmToCh = f[22].toFloat();
  r.rssiChToSink = LoRa.packetRssi();
  r.snrChToSink = LoRa.packetSnr();

  // Kirim ACKS ke CH
  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print("ACKS," + String(r.roundId) + "," + String(r.sourceNodeId) + "," + String(r.sequence));
  LoRa.endPacket();
  LoRa.receive();

  // Filter duplikat
  if (r.sourceNodeId == 1 && lastSequenceNode1 == r.sequence) return;
  if (r.sourceNodeId == 2 && lastSequenceNode2 == r.sequence) return;
  if (r.sourceNodeId == 1) { lastSequenceNode1 = r.sequence; latestNode1 = r; }
  else { lastSequenceNode2 = r.sequence; latestNode2 = r; }

  Serial.println("==================================================");
  Serial.printf("[SINK RX] Node %d (%s) via CH %d | Turbiditas: %.2f NTU (%s)\n",
                r.sourceNodeId, r.sourceRole.c_str(), r.chId, r.turbidityNtu, r.status.c_str());
  Serial.printf("Trigger  : %s | Interval: %.1f dtk | Seq: %lu\n", r.reason.c_str(), r.intervalSec, (unsigned long)r.sequence);
  Serial.printf("Baterai  : %.2f V | %.2f%% | %.2f mAh\n", r.batteryVoltage, r.batteryPercent, r.remainingMah);
  Serial.printf("Sinyal   : RSSI CH->Sink: %d dBm | SNR: %.2f dB\n", r.rssiChToSink, r.snrChToSink);
  Serial.println("==================================================");

  publishToBlynk(r);
  postToHosting(r);
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.begin(wifiSsid, wifiPassword);
  Blynk.config(BLYNK_AUTH_TOKEN);

  while (!initializeLoRa()) {
    Serial.println("[lora] Gagal inisialisasi modul LoRa di Sink!");
    delay(2000);
  }

  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, "pool.ntp.org", "time.google.com");
  Serial.println("[Sink] Base Station APTEEN Klasik Siap.");
}

void loop() {
  receiveLoRa();
  if (Blynk.connected()) Blynk.run();
  else if (WiFi.status() == WL_CONNECTED) Blynk.connect(1000);

  // Broadcast TIME setiap siklus pada detik ke 35-37 untuk sinkronisasi RTC
  uint32_t epoch = 0;
  if (currentWibEpoch(epoch)) {
    uint32_t phase = epoch % 60;
    if ((phase >= 35 && phase <= 37) && (epoch - lastTimeBroadcastEpoch >= 10)) {
      broadcastTimeNow();
    }
  }
  delay(1);
}