#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <RTClib.h>
#include <math.h>
#include <stdlib.h>

// =============================================================
// KONFIGURASI NODE
//
// Upload kode ini ke kedua ESP32.
//
// NODE 1:
// #define NODE_ID 1
//
// NODE 2:
// #define NODE_ID 2
// =============================================================

#define NODE_ID 1

// =============================================================
// KONFIGURASI LORA
// =============================================================

#define LORA_SS    5
#define LORA_RST   14
#define LORA_DIO0  2

#define LORA_FREQ  915E6
#define LORA_SF    7
#define LORA_BW    125E3
#define LORA_CR    5

// =============================================================
// SENSOR TURBIDITY
// =============================================================

#define TURBIDITY_PIN 34

#define ADC_JERNIH 2164.0
#define REG_K      0.09346
#define NTU_MAX    3000.0

#define NTU_BATAS_KERUH         20.0
#define NTU_BATAS_SANGAT_KERUH  80.0

// =============================================================
// INA219
// =============================================================

Adafruit_INA219 ina219;

// =============================================================
// RTC DS3231
// =============================================================

RTC_DS3231 rtc;

bool rtcReady = false;
bool rtcSynced = false;

// Batas tahun untuk validasi RTC.
#define MIN_VALID_YEAR 2024
#define MAX_VALID_YEAR 2099

// =============================================================
// PERIODIK DAN TDMA
// =============================================================

#define PERIODIC_MS 30000UL

#if NODE_ID == 1

  // Node 1 mengirim pada slot awal.
  #define START_OFFSET_MS 0UL

#elif NODE_ID == 2

  // Node 2 mengirim 10 detik setelah Node 1.
  #define START_OFFSET_MS 10000UL

#else

  #error "NODE_ID hanya boleh 1 atau 2"

#endif

// =============================================================
// ACK
// =============================================================

#define ACK_WAIT_MS 3000UL
#define MAX_RETRY 2

#define GATEWAY_ID 100

// =============================================================
// BATTERY
// =============================================================

float energy_left_mWh = 25160.0;

const float BATTERY_CAPACITY_mAh = 6800.0;

float total_used_mAh = 0.0;

unsigned long lastEnergySampleMs = 0;

// =============================================================
// RSSI DAN SNR
// =============================================================

int lastRSSI = -999;
float lastSNR = -999.0;

// =============================================================
// VALIDASI TANGGAL RTC
// =============================================================

bool isLeapYear(int year) {

  return (
    (year % 400 == 0) ||
    ((year % 4 == 0) && (year % 100 != 0))
  );
}

int getDaysInMonth(int month, int year) {

  switch (month) {

    case 1:
    case 3:
    case 5:
    case 7:
    case 8:
    case 10:
    case 12:
      return 31;

    case 4:
    case 6:
    case 9:
    case 11:
      return 30;

    case 2:
      return isLeapYear(year) ? 29 : 28;

    default:
      return 0;
  }
}

bool isTimestampValid(DateTime now) {

  int year = now.year();
  int month = now.month();
  int day = now.day();

  if (year < MIN_VALID_YEAR || year > MAX_VALID_YEAR) {
    return false;
  }

  if (month < 1 || month > 12) {
    return false;
  }

  if (day < 1 || day > getDaysInMonth(month, year)) {
    return false;
  }

  if (now.hour() > 23) {
    return false;
  }

  if (now.minute() > 59) {
    return false;
  }

  if (now.second() > 59) {
    return false;
  }

  return true;
}

// =============================================================
// TIMESTAMP
// =============================================================

String getTimestamp() {

  if (!rtcReady) {
    return "";
  }

  DateTime now = rtc.now();

  if (!isTimestampValid(now)) {

    Serial.println("ERROR: Waktu RTC tidak valid!");

    return "";
  }

  char buffer[25];

  snprintf(
    buffer,
    sizeof(buffer),
    "%04d-%02d-%02d %02d:%02d:%02d",
    now.year(),
    now.month(),
    now.day(),
    now.hour(),
    now.minute(),
    now.second()
  );

  return String(buffer);
}

// =============================================================
// INISIALISASI DAN PEMERIKSAAN RTC
// =============================================================

void initializeRTC() {

  Serial.println();
  Serial.println("Memeriksa RTC DS3231...");

  if (!rtc.begin()) {

    Serial.println("ERROR: RTC DS3231 tidak ditemukan!");

    Serial.println("Periksa koneksi SDA, SCL, VCC, dan GND.");

    while (true) {
      delay(1000);
    }
  }

  rtcReady = true;

  DateTime now = rtc.now();

  bool rtcInvalid = !isTimestampValid(now);

  bool rtcLostPower = rtc.lostPower();

  if (rtcLostPower || rtcInvalid) {

    Serial.println("RTC kehilangan daya atau waktu tidak valid.");

    Serial.println("Mengatur waktu sementara dari waktu kompilasi...");

    rtc.adjust(
      DateTime(F(__DATE__), F(__TIME__))
    );

    delay(100);

    now = rtc.now();

    if (!isTimestampValid(now)) {

      Serial.println("ERROR: Gagal mengatur waktu RTC!");

      while (true) {
        delay(1000);
      }
    }

    Serial.println("Waktu RTC sementara berhasil diatur.");

  } else {

    Serial.println("Waktu RTC masih valid.");
  }

  Serial.print("Timestamp RTC: ");
  Serial.println(getTimestamp());

  Serial.println("RTC siap digunakan.");
}

// =============================================================
// SINKRONISASI RTC DARI ACK GATEWAY
//
// FORMAT ACK:
// ACK|100|NODE_ID|EPOCH
// =============================================================

bool synchronizeRTC(String epochString) {

  epochString.trim();

  if (epochString.length() == 0) {
    Serial.println("Epoch ACK kosong.");
    return false;
  }

  // Pastikan semua karakter epoch berupa angka.
  for (unsigned int i = 0; i < epochString.length(); i++) {

    if (!isDigit(epochString.charAt(i))) {

      Serial.println("Epoch ACK tidak valid.");

      return false;
    }
  }

  unsigned long epoch = strtoul(
    epochString.c_str(),
    NULL,
    10
  );

  // Rentang epoch tahun 2024 sampai sebelum 2100.
  if (
    epoch < 1704067200UL ||
    epoch >= 4102444800UL
  ) {

    Serial.println("Epoch ACK di luar rentang waktu yang valid.");

    return false;
  }

  rtc.adjust(DateTime(epoch));

  delay(100);

  DateTime now = rtc.now();

  if (!isTimestampValid(now)) {

    Serial.println("Sinkronisasi RTC gagal.");

    return false;
  }

  rtcSynced = true;

  Serial.println("RTC berhasil disinkronkan dari Gateway.");

  Serial.print("Waktu RTC terbaru: ");
  Serial.println(getTimestamp());

  return true;
}

// =============================================================
// PEMBACAAN TURBIDITY
// =============================================================

float readNTU(int adcValue) {

  float ntu =
    REG_K * (ADC_JERNIH - adcValue) + 1.0;

  if (ntu < 0) {
    ntu = 0;
  }

  if (ntu > NTU_MAX) {
    ntu = NTU_MAX;
  }

  return ntu;
}

// =============================================================
// STATUS AIR
// =============================================================

String getWaterStatus(float ntu) {

  if (ntu < NTU_BATAS_KERUH) {

    return "JERNIH";

  } else if (ntu < NTU_BATAS_SANGAT_KERUH) {

    return "KERUH";

  } else {

    return "SANGAT_KERUH";
  }
}

// =============================================================
// BATTERY PERCENTAGE
// =============================================================

float getBatteryPercentage() {

  float maxEnergy =
    BATTERY_CAPACITY_mAh * 3.7;

  float percentage =
    (energy_left_mWh / maxEnergy) * 100.0;

  if (percentage < 0) {
    percentage = 0;
  }

  if (percentage > 100) {
    percentage = 100;
  }

  return percentage;
}

// =============================================================
// PEMBACAAN ARUS INA219
// Rata-rata 10 sampel
// =============================================================

float readAverageCurrentRaw_mA() {

  float sum = 0.0;

  const int samples = 10;

  for (int i = 0; i < samples; i++) {

    sum += ina219.getCurrent_mA();

    delay(20);
  }

  return sum / samples;
}

// =============================================================
// PROSES ACK
// =============================================================

bool processACK() {

  int packetSize = LoRa.parsePacket();

  if (!packetSize) {
    return false;
  }

  String packet = "";

  while (LoRa.available()) {

    packet += (char)LoRa.read();
  }

  Serial.print("Paket diterima: ");
  Serial.println(packet);

  if (!packet.startsWith("ACK|")) {

    Serial.println("Paket bukan ACK.");

    return false;
  }

  int p1 = packet.indexOf('|');

  int p2 = packet.indexOf('|', p1 + 1);

  int p3 = packet.indexOf('|', p2 + 1);

  if (p1 == -1 || p2 == -1 || p3 == -1) {

    Serial.println("Format ACK tidak valid.");

    return false;
  }

  String ackType = packet.substring(0, p1);

  int gatewayID = packet.substring(
    p1 + 1,
    p2
  ).toInt();

  int targetNode = packet.substring(
    p2 + 1,
    p3
  ).toInt();

  String epochString = packet.substring(p3 + 1);

  if (ackType != "ACK") {
    return false;
  }

  if (gatewayID != GATEWAY_ID) {

    Serial.println("ACK bukan dari Gateway 100.");

    return false;
  }

  if (targetNode != NODE_ID) {

    Serial.print("ACK ditujukan untuk Node ");
    Serial.println(targetNode);

    return false;
  }

  // ===========================================================
  // ACK VALID
  // ===========================================================

  lastRSSI = LoRa.packetRssi();

  lastSNR = LoRa.packetSnr();

  Serial.println();
  Serial.println("========== ACK VALID ==========");

  Serial.print("Gateway : ");
  Serial.println(gatewayID);

  Serial.print("Node    : ");
  Serial.println(targetNode);

  Serial.print("RSSI    : ");
  Serial.print(lastRSSI);
  Serial.println(" dBm");

  Serial.print("SNR     : ");
  Serial.print(lastSNR, 2);
  Serial.println(" dB");

  // ===========================================================
  // SINKRONISASI RTC
  // ===========================================================

  if (!synchronizeRTC(epochString)) {

    Serial.println("ACK diterima, tetapi sinkronisasi RTC gagal.");

  }

  return true;
}

// =============================================================
// MENUNGGU ACK
// =============================================================

bool waitForACK() {

  unsigned long start = millis();

  while (millis() - start < ACK_WAIT_MS) {

    if (processACK()) {

      return true;
    }

    delay(5);
  }

  return false;
}

// =============================================================
// MEMBENTUK DAN MENGIRIM DATA
// =============================================================

void sendData() {

  Serial.println();
  Serial.println("================================");

  Serial.print("NODE ");
  Serial.print(NODE_ID);
  Serial.println(" - FULL PERIODIK");

  // ===========================================================
  // SENSOR TURBIDITY
  // ===========================================================

  int adcValue = analogRead(TURBIDITY_PIN);

  float sensorVoltage =
    adcValue * (3.3 / 4095.0);

  float ntu = readNTU(adcValue);

  String statusAir = getWaterStatus(ntu);

  // ===========================================================
  // TIMESTAMP RTC
  // ===========================================================

  String timestamp = getTimestamp();

  if (timestamp.length() != 19) {

    Serial.println("PENGIRIMAN DIBATALKAN.");

    Serial.println("Timestamp RTC tidak valid.");

    return;
  }

  // ===========================================================
  // INA219
  // ===========================================================

  float busVoltage = ina219.getBusVoltage_V();

  float currentRaw_mA = readAverageCurrentRaw_mA();

  // Magnitudo arus untuk perhitungan konsumsi.
  float current_mA = fabs(currentRaw_mA);

  // ===========================================================
  // INTERVAL AKTUAL
  // ===========================================================

  unsigned long sampleNow = millis();

  float elapsedSec = 0.0;

  if (lastEnergySampleMs != 0) {

    elapsedSec =
      (sampleNow - lastEnergySampleMs) / 1000.0;
  }

  lastEnergySampleMs = sampleNow;

  int intervalSec = (int)(elapsedSec + 0.5);

  // ===========================================================
  // DAYA LISTRIK
  // P = V x I
  // ===========================================================

  float current_A = current_mA / 1000.0;

  float power_W = busVoltage * current_A;

  float power_mW = power_W * 1000.0;

  // ===========================================================
  // PERHITUNGAN USED mAh
  //
  // used_mAh = current_mA x elapsed_sec / 3600
  // ===========================================================

  float used_mAh =
    (current_mA * elapsedSec) / 3600.0;

  if (used_mAh < 0) {
    used_mAh = 0;
  }

  total_used_mAh += used_mAh;

  if (total_used_mAh < 0) {
    total_used_mAh = 0;
  }

  // ===========================================================
  // SISA ENERGI
  //
  // mAh x Volt = mWh
  // ===========================================================

  energy_left_mWh -= used_mAh * busVoltage;

  if (energy_left_mWh < 0) {
    energy_left_mWh = 0;
  }

  float battPct = getBatteryPercentage();

  float remaining_mAh =
    energy_left_mWh / 3.7;

  // ===========================================================
  // STATUS PENGIRIMAN
  // ===========================================================

  String reason = "PERIODIC";

  String scenario = "FULL_PERIODIC";

  // ===========================================================
  // PAYLOAD 18 FIELD
  //
  // 1  node_id
  // 2  timestamp
  // 3  bus_volt
  // 4  current_ma
  // 5  adc_val
  // 6  sensor_volt
  // 7  ntu_val
  // 8  energy_mwh
  // 9  interval_sec
  // 10 used_mah
  // 11 total_used_mah
  // 12 batt_pct
  // 13 remaining_mah
  // 14 reason
  // 15 status_air
  // 16 scenario
  // 17 node_rssi
  // 18 node_snr
  // ===========================================================

  String payload = "";

  payload += String(NODE_ID);
  payload += "|";

  payload += timestamp;
  payload += "|";

  payload += String(busVoltage, 2);
  payload += "|";

  payload += String(current_mA, 2);
  payload += "|";

  payload += String(adcValue);
  payload += "|";

  payload += String(sensorVoltage, 3);
  payload += "|";

  payload += String(ntu, 2);
  payload += "|";

  payload += String(energy_left_mWh, 2);
  payload += "|";

  payload += String(intervalSec);
  payload += "|";

  payload += String(used_mAh, 6);
  payload += "|";

  payload += String(total_used_mAh, 6);
  payload += "|";

  payload += String(battPct, 2);
  payload += "|";

  payload += String(remaining_mAh, 2);
  payload += "|";

  payload += reason;
  payload += "|";

  payload += statusAir;
  payload += "|";

  payload += scenario;
  payload += "|";

  payload += String(lastRSSI);
  payload += "|";

  payload += String(lastSNR, 2);

  // ===========================================================
  // SERIAL MONITOR
  // ===========================================================

  Serial.println("Data yang akan dikirim:");

  Serial.println(payload);

  Serial.println();

  Serial.print("Timestamp       : ");
  Serial.println(timestamp);

  Serial.print("RTC Synced      : ");
  Serial.println(rtcSynced ? "YA" : "BELUM");

  Serial.print("ADC             : ");
  Serial.println(adcValue);

  Serial.print("Sensor Voltage  : ");
  Serial.print(sensorVoltage, 3);
  Serial.println(" V");

  Serial.print("NTU             : ");
  Serial.println(ntu, 2);

  Serial.print("Status Air      : ");
  Serial.println(statusAir);

  Serial.print("Arus INA219 raw : ");
  Serial.print(currentRaw_mA, 3);
  Serial.println(" mA");

  Serial.print("Arus konsumsi   : ");
  Serial.print(current_mA, 3);
  Serial.println(" mA");

  Serial.print("Interval aktual : ");
  Serial.print(elapsedSec, 3);
  Serial.println(" detik");

  Serial.print("Used mAh        : ");
  Serial.println(used_mAh, 8);

  Serial.print("Total Used mAh  : ");
  Serial.println(total_used_mAh, 8);

  Serial.print("Daya P=VI       : ");
  Serial.print(power_mW, 3);
  Serial.println(" mW");

  Serial.print("Energy Left     : ");
  Serial.print(energy_left_mWh, 2);
  Serial.println(" mWh");

  Serial.print("Remaining       : ");
  Serial.print(remaining_mAh, 2);
  Serial.println(" mAh");

  // ===========================================================
  // PENGIRIMAN LORA + RETRY ACK
  // ===========================================================

  bool ackReceived = false;

  for (int retry = 1; retry <= MAX_RETRY; retry++) {

    Serial.println();
    Serial.print("Percobaan pengiriman: ");
    Serial.println(retry);

    LoRa.idle();

    LoRa.beginPacket();

    LoRa.print(payload);

    int result = LoRa.endPacket();

    if (result == 0) {

      Serial.println("Peringatan: proses pengiriman LoRa gagal.");

    } else {

      Serial.println("Data berhasil dikirim melalui LoRa.");
    }

    LoRa.receive();

    if (waitForACK()) {

      ackReceived = true;

      Serial.println("ACK berhasil diterima.");

      break;
    }

    Serial.println("ACK tidak diterima.");
  }

  if (!ackReceived) {

    Serial.println("GAGAL mendapatkan ACK dari Gateway.");

  } else {

    Serial.println("Pengiriman terkonfirmasi oleh Gateway.");
  }

  LoRa.receive();

  Serial.println("================================");
}

// =============================================================
// SETUP
// =============================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("======================================");

  Serial.print("NODE ");
  Serial.print(NODE_ID);
  Serial.println(" - FULL PERIODIK");

  Serial.println("TDMA + ACK + RTC AUTO SYNC");

  Serial.println("INTERVAL PENGIRIMAN 30 DETIK");

  Serial.println("======================================");

  // ===========================================================
  // I2C
  // ===========================================================

  Wire.begin();

  // ===========================================================
  // INA219
  // ===========================================================

  if (!ina219.begin()) {

    Serial.println("ERROR: INA219 tidak ditemukan.");

    Serial.println("Periksa SDA, SCL, VCC, dan GND.");

    while (true) {
      delay(1000);
    }
  }

  ina219.setCalibration_32V_2A();

  Serial.println("INA219 siap dan terkalibrasi 32V/2A.");

  // ===========================================================
  // RTC
  // ===========================================================

  initializeRTC();

  // ===========================================================
  // LORA
  // ===========================================================

  LoRa.setPins(
    LORA_SS,
    LORA_RST,
    LORA_DIO0
  );

  if (!LoRa.begin(LORA_FREQ)) {

    Serial.println("ERROR: LoRa gagal diinisialisasi.");

    while (true) {
      delay(1000);
    }
  }

  LoRa.setSpreadingFactor(LORA_SF);

  LoRa.setSignalBandwidth(LORA_BW);

  LoRa.setCodingRate4(LORA_CR);

  LoRa.receive();

  Serial.println("LoRa berhasil diinisialisasi.");

  // ===========================================================
  // TDMA OFFSET
  // ===========================================================

  if (START_OFFSET_MS > 0) {

    Serial.print("Node menunggu slot TDMA: ");

    Serial.print(START_OFFSET_MS / 1000);

    Serial.println(" detik.");

    delay(START_OFFSET_MS);
  }

  // ===========================================================
  // PENGUKURAN ENERGI
  // ===========================================================

  lastEnergySampleMs = millis();

  // ===========================================================
  // PENGIRIMAN PERTAMA
  // ===========================================================

  Serial.println();

  Serial.println("Memulai pengiriman data pertama...");

  sendData();
}

// =============================================================
// LOOP
// =============================================================

void loop() {

  static unsigned long nextSend =
    millis() + PERIODIC_MS;

  unsigned long now = millis();

  if ((long)(now - nextSend) >= 0) {

    sendData();

    nextSend += PERIODIC_MS;
  }

  delay(10);
}