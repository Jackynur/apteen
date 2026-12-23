#include <Wire.h>
#include <Adafruit_INA219.h>
#include <RTClib.h>
#include <SPI.h>
#include <LoRa.h>
#include <Preferences.h>
#include <math.h>

// =====================================================================
// IDENTITAS NODE
// =====================================================================
#define NODE_ID                         2
#define KOLAM_NAMA                      "Kolam B"
#define TX_SCENARIO                     "PERIODIK"

// =====================================================================
// I2C ESP32
// =====================================================================
#define I2C_SDA                         21
#define I2C_SCL                         22

// =====================================================================
// SENSOR TURBIDITY SEN0189
// Sesuaikan dengan hasil kalibrasi sensor masing-masing node.
// =====================================================================
#define ADC_PIN                         34
#define ADC_0_NTU                       2164.0f
#define ADC_CAL_NTU                     1629.0f
#define CAL_POINT_NTU                   50.0f
#define NTU_SENSOR_MAX                  3000.0f

#define NTU_GOOD_MAX                    8.0f
#define NTU_LIMIT_MAX                   50.0f

// Klasifikasi air:
// NTU <= 25       = BAIK
// 25 < NTU < 50  = WASPADA
// NTU >= 50       = BURUK

// =====================================================================
// TRANSMISI PERIODIK TANPA DEEP SLEEP
// Sensor dibaca dan dikirim setiap 60 detik.
// =====================================================================
#define SAMPLE_INTERVAL_MS              60000UL
#define SENSOR_STARTUP_MS               1000UL
#define READ_SAMPLE                     100
#define READ_DELAY_MS                   2
#define ENERGY_SAMPLE_INTERVAL_MS       200UL
#define NVS_CHECK_INTERVAL_MS           60000UL

// Estimasi arus saat transmisi LoRa. Validasi dengan pengukuran INA219.
#define LORA_TX_EST_CURRENT_MA          120.0f

// =====================================================================
// BATERAI DAN NVS
// =====================================================================
#define BATT_CAPACITY_MAH               6800.0f
#define BATTERY_NOMINAL_V               3.70f
#define NVS_SAVE_DELTA_MAH              1.0f

/*
  Kondisi normal:
  FORCE_SET_BATTERY_PERCENT = false

  Setelah baterai diisi penuh:
  1. Ubah menjadi true.
  2. Isi FORCE_BATTERY_PERCENT_VALUE = 100.0f.
  3. Upload dan jalankan satu kali.
  4. Kembalikan menjadi false lalu upload ulang.
*/
#define FORCE_SET_BATTERY_PERCENT       false
#define FORCE_BATTERY_PERCENT_VALUE     100.0f

#define BATTERY_VALID_MIN_V             3.00f
#define BATTERY_VALID_MAX_V             4.40f
#define BATTERY_VOLTAGE_SAMPLES         20
#define BATTERY_VOLTAGE_SAMPLE_MS       50

// =====================================================================
// RTC DS3231 - WAKTU LOKAL WIB
//
// RTC DS3231 tidak mengenal zona waktu. Program ini menyimpan waktu WIB
// langsung ke RTC dengan sumber waktu kompilasi dari laptop.
//
// AUTO_SYNC_RTC_ON_UPLOAD = true:
// - Saat firmware baru di-upload, RTC disesuaikan ke waktu kompilasi lokal.
// - Saat ESP32 hanya restart, RTC tidak dikembalikan ke waktu lama.
//
// FORCE_RTC_ADJUST = true hanya jika RTC terlanjur lebih maju/salah.
// Setelah satu kali upload, kembalikan ke false.
// =====================================================================
#define AUTO_SYNC_RTC_ON_UPLOAD         true
#define FORCE_RTC_ADJUST                true

// Arduino IDE Windows umumnya memakai waktu lokal laptop, jadi false.
// Ubah true hanya jika waktu target tertinggal tepat 7 jam.
#define COMPILER_TIME_IS_UTC            false
#define LOCAL_UTC_OFFSET_HOURS          7

// Kompensasi waktu proses compile dan upload ke ESP32.
#define RTC_UPLOAD_COMPENSATION_SEC     10
#define RTC_SYNC_TOLERANCE_SEC          3


// =====================================================================
// LORA RFM95W
// =====================================================================
#define LORA_SS                         5
#define LORA_RST                        14
#define LORA_DIO0                       2
#define LORA_FREQUENCY                  915E6

// Frekuensi harus sama pada Node 1, Node 2, dan gateway.
// SF, bandwidth, coding rate, dan TX power memakai nilai bawaan LoRa.h.
// CRC tetap diaktifkan secara eksplisit.

// TDMA 8 detik: Node 1 fase 0-3, Node 2 fase 4-7.
#define TDMA_SEC                        8
#define SLOT_LEN_SEC                    4

RTC_DS3231 rtc;
Adafruit_INA219 ina219;
Preferences preferences;

// =====================================================================
// STATE PERSISTEN
// =====================================================================
static const uint32_t STATE_MAGIC = 0x50455249;
static const uint16_t STATE_VERSION = 4;

struct PersistState {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;

  float totalUsedMah;
  float periodUsedMah;
  float periodEnergyMWh;
  float lastSentNtu;

  uint32_t lastTxEpoch;
  uint8_t hasSent;
  uint8_t batteryInitialized;
  uint8_t padding[2];
};

PersistState state;

bool rtcOK = false;
bool inaOK = false;
bool loraOK = false;

DateTime compileTime;
uint32_t fallbackEpoch = 0;

unsigned long lastEnergyMs = 0;
unsigned long lastSampleMs = 0;
unsigned long lastNvsCheckMs = 0;

float lastBatteryVoltage = 0.0f;
float lastCurrentMa = 0.0f;
float lastSavedTotalMah = 0.0f;

// =====================================================================
// STATE DAN NVS
// =====================================================================
void initializeState() {
  memset(&state, 0, sizeof(state));

  state.magic = STATE_MAGIC;
  state.version = STATE_VERSION;
  state.totalUsedMah = 0.0f;
  state.periodUsedMah = 0.0f;
  state.periodEnergyMWh = 0.0f;
  state.lastSentNtu = -1.0f;
  state.lastTxEpoch = 0;
  state.hasSent = 0;
  state.batteryInitialized = 0;

  lastSavedTotalMah = 0.0f;
}

bool validState(const PersistState &value) {
  if (value.magic != STATE_MAGIC) return false;
  if (value.version != STATE_VERSION) return false;

  if (!isfinite(value.totalUsedMah) ||
      value.totalUsedMah < 0.0f ||
      value.totalUsedMah > BATT_CAPACITY_MAH) {
    return false;
  }

  if (!isfinite(value.periodUsedMah) || value.periodUsedMah < 0.0f) {
    return false;
  }

  if (!isfinite(value.periodEnergyMWh) || value.periodEnergyMWh < 0.0f) {
    return false;
  }

  if (!isfinite(value.lastSentNtu)) return false;
  if (value.hasSent > 1 || value.batteryInitialized > 1) return false;

  return true;
}

void makePreferenceNamespace(char *output, size_t outputSize) {
  snprintf(output, outputSize, "period_n%d", NODE_ID);
}

bool loadStateFromNvs() {
  char namespaceName[16];
  makePreferenceNamespace(namespaceName, sizeof(namespaceName));

  if (!preferences.begin(namespaceName, true)) return false;

  PersistState loaded;
  memset(&loaded, 0, sizeof(loaded));

  size_t storedLength = preferences.getBytesLength("state");
  bool success = false;

  if (storedLength == sizeof(PersistState)) {
    size_t readLength = preferences.getBytes(
      "state",
      &loaded,
      sizeof(loaded)
    );

    success =
      readLength == sizeof(loaded) &&
      validState(loaded);
  }

  preferences.end();

  if (success) {
    state = loaded;
    lastSavedTotalMah = state.totalUsedMah;
  }

  return success;
}

bool saveStateToNvs(bool forceSave) {
  float deltaMah = fabsf(state.totalUsedMah - lastSavedTotalMah);

  if (!forceSave && deltaMah < NVS_SAVE_DELTA_MAH) {
    return true;
  }

  char namespaceName[16];
  makePreferenceNamespace(namespaceName, sizeof(namespaceName));

  if (!preferences.begin(namespaceName, false)) return false;

  state.magic = STATE_MAGIC;
  state.version = STATE_VERSION;

  size_t written = preferences.putBytes(
    "state",
    &state,
    sizeof(state)
  );

  preferences.end();

  bool success = written == sizeof(state);

  if (success) {
    lastSavedTotalMah = state.totalUsedMah;
  }

  return success;
}

void restorePersistentState() {
  if (loadStateFromNvs()) {
    Serial.println("[state] Dipulihkan dari NVS");
    return;
  }

  initializeState();
  Serial.println("[state] State baru dibuat");
}

void forceSetBatteryIfRequested() {
  if (!FORCE_SET_BATTERY_PERCENT) return;

  char namespaceName[16];
  makePreferenceNamespace(namespaceName, sizeof(namespaceName));

  if (preferences.begin(namespaceName, false)) {
    preferences.clear();
    preferences.end();
  }

  initializeState();

  float percentage = FORCE_BATTERY_PERCENT_VALUE;

  if (percentage < 0.0f) percentage = 0.0f;
  if (percentage > 100.0f) percentage = 100.0f;

  state.totalUsedMah =
    BATT_CAPACITY_MAH *
    (1.0f - percentage / 100.0f);

  state.batteryInitialized = 1;

  bool saved = saveStateToNvs(true);

  Serial.printf(
    "[battery-reset] %.2f%% | NVS=%s\n",
    percentage,
    saved ? "OK" : "GAGAL"
  );
}

// =====================================================================
// BATERAI DAN ENERGI
// =====================================================================
float remainingMah() {
  if (!state.batteryInitialized) return -1.0f;

  float remaining = BATT_CAPACITY_MAH - state.totalUsedMah;

  if (remaining < 0.0f) remaining = 0.0f;
  if (remaining > BATT_CAPACITY_MAH) remaining = BATT_CAPACITY_MAH;

  return remaining;
}

float batteryPercentCapacity() {
  if (!state.batteryInitialized) return -1.0f;

  float percentage =
    (remainingMah() / BATT_CAPACITY_MAH) * 100.0f;

  if (percentage < 0.0f) percentage = 0.0f;
  if (percentage > 100.0f) percentage = 100.0f;

  return percentage;
}

float batteryPercentFromVoltage(float voltage) {
  const float voltagePoints[] = {
    3.20f, 3.40f, 3.50f, 3.60f, 3.70f,
    3.80f, 3.90f, 4.00f, 4.10f, 4.20f
  };

  const float percentPoints[] = {
    0.0f, 10.0f, 20.0f, 30.0f, 45.0f,
    60.0f, 70.0f, 80.0f, 90.0f, 100.0f
  };

  const int count = sizeof(voltagePoints) / sizeof(voltagePoints[0]);

  if (voltage <= voltagePoints[0]) return 0.0f;
  if (voltage >= voltagePoints[count - 1]) return 100.0f;

  for (int i = 1; i < count; i++) {
    if (voltage <= voltagePoints[i]) {
      float ratio =
        (voltage - voltagePoints[i - 1]) /
        (voltagePoints[i] - voltagePoints[i - 1]);

      return
        percentPoints[i - 1] +
        ratio * (percentPoints[i] - percentPoints[i - 1]);
    }
  }

  return 0.0f;
}

void addEnergyUsage(float voltage, float currentMa, float durationSec) {
  if (!isfinite(voltage) ||
      !isfinite(currentMa) ||
      !isfinite(durationSec)) {
    return;
  }

  if (voltage <= 0.0f || currentMa < 0.0f || durationSec <= 0.0f) {
    return;
  }

  float durationHour = durationSec / 3600.0f;
  float usedMah = currentMa * durationHour;
  float energyMWh = voltage * currentMa * durationHour;

  state.periodUsedMah += usedMah;
  state.periodEnergyMWh += energyMWh;

  if (state.batteryInitialized) {
    state.totalUsedMah += usedMah;

    if (state.totalUsedMah > BATT_CAPACITY_MAH) {
      state.totalUsedMah = BATT_CAPACITY_MAH;
    }
  }
}

// =====================================================================
// RTC DS3231
// =====================================================================
bool rtcTimeValid(const DateTime &value) {
  return
    value.year() >= 2024 &&
    value.year() <= 2099 &&
    value.month() >= 1 &&
    value.month() <= 12 &&
    value.day() >= 1 &&
    value.day() <= 31 &&
    value.hour() <= 23 &&
    value.minute() <= 59 &&
    value.second() <= 59;
}

void printDateTime(const char *label, const DateTime &value) {
  Serial.printf(
    "%s %04d-%02d-%02d %02d:%02d:%02d\n",
    label,
    value.year(),
    value.month(),
    value.day(),
    value.hour(),
    value.minute(),
    value.second()
  );
}

DateTime getLocalCompileTime() {
  // __DATE__ dan __TIME__ diambil saat sketch dikompilasi.
  DateTime target(F(__DATE__), F(__TIME__));

  // Tambahkan UTC+7 hanya jika compiler memang menghasilkan UTC.
  if (COMPILER_TIME_IS_UTC) {
    target = target + TimeSpan(
      0,
      LOCAL_UTC_OFFSET_HOURS,
      0,
      0
    );
  }

  // Kompensasi durasi compile dan upload.
  target = target + TimeSpan(
    0,
    0,
    0,
    RTC_UPLOAD_COMPENSATION_SEC
  );

  return target;
}

void initializeRtc() {
  if (!rtc.begin()) {
    rtcOK = false;
    Serial.println(
      "[rtc] GAGAL mendeteksi DS3231; menggunakan waktu fallback"
    );
    return;
  }

  DateTime current = rtc.now();
  DateTime target = compileTime;
  bool lostPower = rtc.lostPower();
  bool currentValid = rtcTimeValid(current);

  printDateTime("[rtc-before]", current);
  printDateTime("[rtc-target]", target);

  bool firmwareTimeIsNewer = false;

  if (currentValid) {
    uint32_t currentEpochRtc = current.unixtime();
    uint32_t targetEpoch = target.unixtime();

    firmwareTimeIsNewer =
      targetEpoch > currentEpochRtc + RTC_SYNC_TOLERANCE_SEC;
  }

  bool mustAdjust =
    FORCE_RTC_ADJUST ||
    lostPower ||
    !currentValid ||
    (AUTO_SYNC_RTC_ON_UPLOAD && firmwareTimeIsNewer);

  if (mustAdjust) {
    Serial.print("[rtc] Sinkronisasi: ");

    if (FORCE_RTC_ADJUST) {
      Serial.println("FORCE_RTC_ADJUST");
    } else if (lostPower) {
      Serial.println("RTC kehilangan daya");
    } else if (!currentValid) {
      Serial.println("waktu RTC tidak valid");
    } else {
      Serial.println("firmware baru terdeteksi");
    }

    rtc.adjust(target);
    delay(250);
    current = rtc.now();
  } else {
    Serial.println(
      "[rtc] Tidak disetel ulang; waktu RTC tetap berjalan"
    );
  }

  rtcOK = rtcTimeValid(current);

  if (rtcOK) {
    printDateTime("[rtc-after]", current);
    Serial.println("[rtc] Zona waktu tersimpan: WIB (UTC+7)");
  } else {
    Serial.println("[rtc] Waktu RTC tetap tidak valid");
  }
}

void prepareFallbackEpoch() {
  fallbackEpoch = compileTime.unixtime();

  if (state.lastTxEpoch > fallbackEpoch) {
    fallbackEpoch = state.lastTxEpoch;
  }
}

uint32_t currentEpoch() {
  if (rtcOK) {
    DateTime current = rtc.now();

    if (rtcTimeValid(current)) {
      return current.unixtime();
    }
  }

  return fallbackEpoch + millis() / 1000UL;
}

void formatTimestamp(char *output, size_t outputSize, uint32_t epoch) {
  DateTime current(epoch);

  snprintf(
    output,
    outputSize,
    "%04d-%02d-%02d %02d:%02d:%02d",
    current.year(),
    current.month(),
    current.day(),
    current.hour(),
    current.minute(),
    current.second()
  );
}

// =====================================================================
// INA219
// =====================================================================
float readBatterySupplyVoltage() {
  if (!inaOK) return NAN;

  float busVoltage = ina219.getBusVoltage_V();
  float shuntVoltage = ina219.getShuntVoltage_mV() / 1000.0f;
  float supplyVoltage = busVoltage + shuntVoltage;

  if (!isfinite(supplyVoltage) || supplyVoltage <= 0.0f) {
    return NAN;
  }

  return supplyVoltage;
}

void initializeIna219() {
  inaOK = ina219.begin();

  if (!inaOK) {
    Serial.println("[ina] GAGAL");
    return;
  }

  delay(100);

  float busVoltage = ina219.getBusVoltage_V();
  float shuntVoltageMv = ina219.getShuntVoltage_mV();
  float supplyVoltage = busVoltage + shuntVoltageMv / 1000.0f;
  float rawCurrentMa = ina219.getCurrent_mA();

  lastBatteryVoltage =
    isfinite(supplyVoltage) ? supplyVoltage : 0.0f;

  lastCurrentMa =
    isfinite(rawCurrentMa) ? fabsf(rawCurrentMa) : 0.0f;

  lastEnergyMs = millis();

  Serial.println("[ina] OK");
  Serial.printf(
    "[ina] bus=%.3f V | shunt=%.3f mV | source=%.3f V | current=%.3f mA\n",
    busVoltage,
    shuntVoltageMv,
    supplyVoltage,
    rawCurrentMa
  );

  if (rawCurrentMa < 0.0f) {
    Serial.println(
      "[ina] PERINGATAN: arus negatif; periksa arah VIN+ dan VIN-"
    );
  }
}

void sampleAwakeEnergy(bool forceSample = false) {
  if (!inaOK) return;

  unsigned long currentMs = millis();

  if (lastEnergyMs == 0) {
    lastEnergyMs = currentMs;
    return;
  }

  unsigned long elapsedMs = currentMs - lastEnergyMs;

  if (!forceSample && elapsedMs < ENERGY_SAMPLE_INTERVAL_MS) {
    return;
  }

  float voltage = readBatterySupplyVoltage();
  float currentMa = fabsf(ina219.getCurrent_mA());
  float durationSec = elapsedMs / 1000.0f;

  if (isfinite(voltage) &&
      isfinite(currentMa) &&
      voltage > 0.0f) {
    addEnergyUsage(voltage, currentMa, durationSec);
    lastBatteryVoltage = voltage;
    lastCurrentMa = currentMa;
  }

  lastEnergyMs = currentMs;
}

float readAverageBatteryVoltage() {
  if (!inaOK) return NAN;

  float totalVoltage = 0.0f;
  int validSamples = 0;

  for (int i = 0; i < BATTERY_VOLTAGE_SAMPLES; i++) {
    float voltage = readBatterySupplyVoltage();

    if (isfinite(voltage) &&
        voltage >= BATTERY_VALID_MIN_V &&
        voltage <= BATTERY_VALID_MAX_V) {
      totalVoltage += voltage;
      validSamples++;
    }

    delay(BATTERY_VOLTAGE_SAMPLE_MS);
    sampleAwakeEnergy(true);
  }

  if (validSamples == 0) return NAN;

  return totalVoltage / validSamples;
}

bool initializeBatteryFromVoltageIfNeeded() {
  if (state.batteryInitialized) return true;

  if (!inaOK) {
    Serial.println("[battery-init] UNKNOWN: INA219 gagal");
    return false;
  }

  float voltage = readAverageBatteryVoltage();

  if (!isfinite(voltage) ||
      voltage < BATTERY_VALID_MIN_V ||
      voltage > BATTERY_VALID_MAX_V) {
    Serial.println(
      "[battery-init] Tegangan tidak valid; baterai tetap UNKNOWN"
    );
    return false;
  }

  float initialPercent = batteryPercentFromVoltage(voltage);

  state.totalUsedMah =
    BATT_CAPACITY_MAH *
    (1.0f - initialPercent / 100.0f);

  state.batteryInitialized = 1;

  bool saved = saveStateToNvs(true);

  Serial.printf(
    "[battery-init] V=%.3f V | estimasi=%.2f%% | NVS=%s\n",
    voltage,
    initialPercent,
    saved ? "OK" : "GAGAL"
  );

  return true;
}

// =====================================================================
// SENSOR TURBIDITY
// =====================================================================
int readAverageAdc() {
  uint32_t total = 0;

  for (int i = 0; i < READ_SAMPLE; i++) {
    total += analogRead(ADC_PIN);
    delay(READ_DELAY_MS);

    if ((i % 20) == 0) {
      sampleAwakeEnergy(true);
    }
  }

  sampleAwakeEnergy(true);

  return (int)(total / READ_SAMPLE);
}

float adcToVoltage(int adcValue) {
  return adcValue * (3.3f / 4095.0f);
}

float adcToNtu(int adcValue) {
  float denominator = ADC_0_NTU - ADC_CAL_NTU;

  if (fabsf(denominator) < 1.0f) return 0.0f;

  float ntu =
    (ADC_0_NTU - (float)adcValue) *
    (CAL_POINT_NTU / denominator);

  if (!isfinite(ntu) || ntu < 0.0f) ntu = 0.0f;
  if (ntu > NTU_SENSOR_MAX) ntu = NTU_SENSOR_MAX;

  return ntu;
}

const char *waterStatus(float ntu) {
  if (ntu >= NTU_LIMIT_MAX) return "BURUK";
  if (ntu > NTU_GOOD_MAX) return "WASPADA";
  return "BAIK";
}

// =====================================================================
// TDMA
// =====================================================================
bool inOwnSlot(uint32_t epoch) {
  uint8_t phase = epoch % TDMA_SEC;

  if (NODE_ID == 1) {
    return phase < SLOT_LEN_SEC;
  }

  return phase >= SLOT_LEN_SEC;
}

void waitForOwnSlot() {
  if (!rtcOK) {
    delay(NODE_ID == 1 ? 200 : 700);
    sampleAwakeEnergy(true);
    return;
  }

  unsigned long waitStartMs = millis();

  while (!inOwnSlot(currentEpoch())) {
    delay(50);
    sampleAwakeEnergy();

    if (millis() - waitStartMs > 9000UL) {
      Serial.println("[tdma] Timeout menunggu slot");
      break;
    }
  }

  delay(80 + random(40, 140));
  sampleAwakeEnergy(true);
}

// =====================================================================
// LORA
// =====================================================================
bool initializeLoRa() {
  SPI.begin(18, 19, 23, LORA_SS);

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQUENCY)) {
    loraOK = false;
    Serial.println("[lora] GAGAL");
    return false;
  }

  LoRa.enableCrc();

  // Radio tidur saat tidak mengirim, tetapi ESP32 tetap aktif.
  LoRa.sleep();

  loraOK = true;
  Serial.println("[lora] OK 915 MHz | parameter default library | CRC aktif");

  return true;
}

bool transmitPayload(const char *payload) {
  if (!loraOK) {
    Serial.println("[lora] Radio belum aktif");
    return false;
  }

  if (payload == nullptr || payload[0] == '\0') {
    Serial.println("[lora] Payload kosong");
    return false;
  }

  sampleAwakeEnergy(true);

  float txVoltage = lastBatteryVoltage;

  if (!isfinite(txVoltage) || txVoltage <= 0.0f) {
    txVoltage = BATTERY_NOMINAL_V;
  }

  unsigned long txStartMs = millis();

  if (LoRa.beginPacket() != 1) {
    Serial.println("[lora] Gagal memulai paket");
    return false;
  }

  size_t bytesWritten = LoRa.print(payload);

  if (bytesWritten == 0) {
    Serial.println("[lora] Gagal menulis payload");
    LoRa.sleep();
    return false;
  }

  // Blocking: tidak memakai LoRa.isTransmitting().
  int result = LoRa.endPacket();

  unsigned long txDurationMs = millis() - txStartMs;

  addEnergyUsage(
    txVoltage,
    LORA_TX_EST_CURRENT_MA,
    txDurationMs / 1000.0f
  );

  // Mencegah durasi TX dihitung dua kali oleh INA219.
  lastEnergyMs = millis();

  LoRa.sleep();

  if (inaOK) {
    float voltage = readBatterySupplyVoltage();
    float currentMa = fabsf(ina219.getCurrent_mA());

    if (isfinite(voltage) && voltage > 0.0f) {
      lastBatteryVoltage = voltage;
    }

    if (isfinite(currentMa)) {
      lastCurrentMa = currentMa;
    }
  }

  if (result == 1) {
    Serial.printf(
      "[lora] Terkirim | %u byte | %lu ms\n",
      (unsigned int)bytesWritten,
      txDurationMs
    );
    return true;
  }

  Serial.println("[lora] Transmisi gagal");
  return false;
}

// =====================================================================
// KIRIM PAYLOAD 16 FIELD
// =====================================================================
bool sendMeasurement(
  int adcValue,
  float sensorVoltage,
  float ntu,
  const char *status,
  const char *reason
) {
  waitForOwnSlot();

  uint32_t txEpoch = currentEpoch();
  float intervalSec = 0.0f;

  if (state.hasSent &&
      state.lastTxEpoch > 0 &&
      txEpoch >= state.lastTxEpoch) {
    intervalSec = (float)(txEpoch - state.lastTxEpoch);
  }

  float payloadPeriodMah = state.periodUsedMah;
  float payloadPeriodMWh = state.periodEnergyMWh;

  float payloadTotalMah =
    state.batteryInitialized ? state.totalUsedMah : -1.0f;

  float payloadRemainingMah = remainingMah();
  float payloadBatteryPercent = batteryPercentCapacity();

  char timestamp[25];
  formatTimestamp(timestamp, sizeof(timestamp), txEpoch);

  char payload[340];

  snprintf(
    payload,
    sizeof(payload),
    "%d,%s,%.2f,%.2f,%d,%.3f,%.2f,%.4f,%.1f,%.6f,%.6f,%.2f,%.2f,%s,%s,%s",
    NODE_ID,
    timestamp,
    lastBatteryVoltage,
    lastCurrentMa,
    adcValue,
    sensorVoltage,
    ntu,
    payloadPeriodMWh,
    intervalSec,
    payloadPeriodMah,
    payloadTotalMah,
    payloadBatteryPercent,
    payloadRemainingMah,
    reason,
    status,
    TX_SCENARIO
  );

  bool sent = transmitPayload(payload);

  float txUsedMah = state.periodUsedMah - payloadPeriodMah;
  float txEnergyMWh = state.periodEnergyMWh - payloadPeriodMWh;

  if (txUsedMah < 0.0f) txUsedMah = 0.0f;
  if (txEnergyMWh < 0.0f) txEnergyMWh = 0.0f;

  if (sent) {
    state.lastSentNtu = ntu;
    state.lastTxEpoch = txEpoch;
    state.hasSent = 1;

    // Energi TX menjadi awal periode berikutnya.
    state.periodUsedMah = txUsedMah;
    state.periodEnergyMWh = txEnergyMWh;
  }

  Serial.println("============================================================");
  Serial.printf(
    "[tx] N%d %s | NTU=%.2f | status=%s | reason=%s\n",
    NODE_ID,
    sent ? "SENT" : "FAILED",
    ntu,
    status,
    reason
  );

  if (state.batteryInitialized) {
    Serial.printf(
      "[battery] %.2f%% | total=%.4f mAh | sisa=%.2f mAh | V=%.3f\n",
      batteryPercentCapacity(),
      state.totalUsedMah,
      remainingMah(),
      lastBatteryVoltage
    );
  } else {
    Serial.printf(
      "[battery] UNKNOWN | period=%.6f mAh | V=%.3f\n",
      state.periodUsedMah,
      lastBatteryVoltage
    );
  }

  Serial.printf(
    "[period] %.6f mAh | %.4f mWh | interval=%.1f s\n",
    payloadPeriodMah,
    payloadPeriodMWh,
    intervalSec
  );

  Serial.println(payload);
  Serial.println("============================================================");

  return sent;
}

// =====================================================================
// SATU SIKLUS SAMPLING DAN TRANSMISI PERIODIK
// =====================================================================
void performMeasurementCycle() {
  sampleAwakeEnergy(true);

  int adcValue = readAverageAdc();
  float sensorVoltage = adcToVoltage(adcValue);
  float ntu = adcToNtu(adcValue);
  const char *status = waterStatus(ntu);
  const char *reason = "PERIODIC_TX";

  Serial.println();
  Serial.printf(
    "[sense] ADC=%d | V=%.3f V | NTU=%.2f | status=%s\n",
    adcValue,
    sensorVoltage,
    ntu,
    status
  );

  Serial.println(
    "[periodik] Setiap hasil sampling langsung dikirim"
  );

  bool sent = sendMeasurement(
    adcValue,
    sensorVoltage,
    ntu,
    status,
    reason
  );

  if (sent) {
    bool saved = saveStateToNvs(true);

    Serial.printf(
      "[nvs] Setelah TX=%s\n",
      saved ? "OK" : "GAGAL"
    );
  }

  if (state.batteryInitialized) {
    Serial.printf(
      "[battery-final] %.2f%% | total=%.4f mAh | sisa=%.2f mAh\n",
      batteryPercentCapacity(),
      state.totalUsedMah,
      remainingMah()
    );
  } else {
    Serial.println(
      "[battery-final] UNKNOWN; cek INA219 dan wiring baterai"
    );
  }
}

// =====================================================================
// SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  compileTime = getLocalCompileTime();

  Serial.println();
  Serial.println("============================================================");
  Serial.println(" NODE PERIODIK GURAME + LORA - TANPA DEEP SLEEP");
  Serial.printf(
    " Node=%d | %s | Sampling dan TX=%lu detik\n",
    NODE_ID,
    KOLAM_NAMA,
    (unsigned long)(SAMPLE_INTERVAL_MS / 1000UL)
  );
  Serial.println("============================================================");

  restorePersistentState();
  forceSetBatteryIfRequested();

  Wire.begin(I2C_SDA, I2C_SCL);

  initializeRtc();
  prepareFallbackEpoch();

  initializeIna219();
  initializeBatteryFromVoltageIfNeeded();

  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  pinMode(ADC_PIN, INPUT);

  delay(SENSOR_STARTUP_MS);

  randomSeed(analogRead(ADC_PIN));
  initializeLoRa();

  lastSampleMs = millis();
  lastNvsCheckMs = millis();

  // Pengukuran pertama langsung dilakukan.
  performMeasurementCycle();
  lastSampleMs = millis();

  Serial.println(
    "[node] Aktif terus; setiap sampling akan langsung dikirim"
  );
}

// =====================================================================
// LOOP TANPA DEEP SLEEP
// =====================================================================
void loop() {
  sampleAwakeEnergy();

  unsigned long currentMs = millis();

  if (currentMs - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = currentMs;
    performMeasurementCycle();
  }

  if (currentMs - lastNvsCheckMs >= NVS_CHECK_INTERVAL_MS) {
    lastNvsCheckMs = currentMs;

    bool saved = saveStateToNvs(false);

    Serial.printf(
      "[nvs-check] %s\n",
      saved ? "OK" : "GAGAL"
    );
  }

  delay(10);
}