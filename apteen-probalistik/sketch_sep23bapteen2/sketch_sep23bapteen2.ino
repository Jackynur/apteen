/*
  ============================================================================
  APTEEN LoRa KLASIK - PROBABILISTIK DISTRIBUSI (NODE 2)
  ============================================================================
*/

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <RTClib.h>
#include <Adafruit_INA219.h>
#include <Preferences.h>
#include <math.h>
#include <esp_sleep.h>
#include <esp_timer.h>

// ============================================================================
// IDENTITAS NODE 2
// ============================================================================
#define NODE_ID 2
#define OTHER_NODE_ID 1
#define NODE_LABEL "Node 2"
#define SCENARIO_NAME "APTEEN_KLASIK"

#define DEBUG_ACK 0

// Kalibrasi Khusus Node 2
const float ADC_0_NTU  = 2164.0f;
const float ADC_50_NTU = 1629.0f;
const float NTU_MAX    = 3000.0f;

// Parameter APTEEN Default
float hardThresholdNtu = 50.0f;
float softThresholdNtu = 8.0f; 
uint32_t countTimeSec = 120;
uint32_t samplePeriodSec = 60;

const uint32_t ROUND_DURATION_SEC = 600;       
const uint32_t SETUP_PHASE_DURATION_SEC = 30;  

// Probabilitas target CH: 1 CH dari 2 Node (P = 0.5)
const float APTEEN_P = 0.5f;
const uint32_t ROTATION_CYCLE_ROUNDS = 2;      

// Penjadwalan Fase Setup
const uint32_t CH_ELECTION_START_SEC   = 1;
const uint32_t ADV_BROADCAST_START_SEC = 3;
const uint32_t ADV_BROADCAST_END_SEC   = 7;
const uint32_t TIE_BREAKER_SEC         = 8;
const uint32_t JOIN_START_SEC          = 10;
const uint32_t JOIN_END_SEC            = 14;
const uint32_t CFG_START_SEC           = 15;
const uint32_t CFG_END_SEC             = 19;
const uint32_t SCHED_START_SEC         = 20;
const uint32_t SCHED_END_SEC           = 25;

// Penjadwalan Slot Waktu TDMA
uint32_t cmTxPhaseStartSec   = 5;
uint32_t cmTxPhaseEndSec     = 9;
uint32_t chOwnTxPhaseSec     = 12;
uint32_t chCmForwardPhaseSec = 18;

// Sleep Management
const bool ENABLE_NO_TX_LIGHT_SLEEP = true;
const uint32_t SLEEP_WAKE_GUARD_MS = 500;
const uint64_t MIN_LIGHT_SLEEP_US = 1500000ULL;
const float LIGHT_SLEEP_CURRENT_MA_ESTIMATE = 1.00f;

// Hardware Pins
#define TURBIDITY_ADC_PIN 34
#define BATTERY_ADC_PIN   32

#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 2
#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23

#define I2C_SDA 21
#define I2C_SCL 22

const long LORA_FREQUENCY = 915E6;
const byte LORA_SYNC_WORD = 0x34;
const int LORA_TX_POWER_DBM = 17;

const uint16_t SENSOR_SAMPLE_COUNT = 100;
const uint16_t SENSOR_SAMPLE_DELAY_MS = 10;
const uint16_t BATTERY_SAMPLE_COUNT = 12;
const uint16_t BATTERY_SAMPLE_DELAY_MS = 10;

const float BATTERY_DIVIDER_RATIO = 2.0f;
const float BATTERY_VALID_MIN_V = 3.00f;
const float BATTERY_VALID_MAX_V = 4.40f;
const float BATTERY_CAPACITY_MAH = 6800.0f;
const float INITIAL_BATTERY_PERCENT = 100.0f;
const uint32_t BATTERY_STATE_VERSION = 3;
const uint32_t MAX_VALID_INTERVAL_SEC = 600UL;
const float NVS_SAVE_DELTA_MAH = 1.0f;
const uint32_t SENSOR_WARMUP_SEC = 60;
const int64_t RTC_DRIFT_CORRECTION_THRESHOLD_SEC = 2;
const int64_t RTC_SCHEDULER_RESET_THRESHOLD_SEC  = 10;

RTC_DS3231 rtc;
Adafruit_INA219 ina219;
Preferences preferences;

bool rtcReady = false, inaReady = false, preferencesReady = false;
uint32_t fallbackEpochBase = 0, fallbackMillisBase = 0;

struct SensorStats {
  float adcAverage; int adcMinimum; int adcMaximum;
  float adcStandardDeviation; float sensorVoltage;
};

struct SensorRecord {
  bool valid; uint32_t roundId; uint32_t cycleId; uint32_t sequence;
  uint32_t measuredEpoch; String timestamp;
  float batteryVoltage; float currentMa; int adc; float turbidityVoltage;
  float turbidityNtu; float energyMWh; float intervalSec;
  float usedMah; float totalUsedMah; float batteryPercent; float remainingMah;
  String reason; String status; String scenario;
};

struct MemberPacket {
  bool valid; SensorRecord record; int rssiCmToCh; float snrCmToCh;
};

SensorRecord pendingLocalRecord = {};
MemberPacket pendingMemberPacket = {};

bool hasSent = false, hardLatched = false;
float lastSentNtu = 0.0f;
uint32_t lastTxEpoch = 0, sequenceNumber = 0;
uint32_t currentRoundId = UINT32_MAX, currentCycleId = UINT32_MAX;

// Logika APTEEN Klasik
int selectedChId = 0;
uint32_t selectedChRound = UINT32_MAX;
bool currentRoleIsCh = false, electionEvaluated = false;
float myRandomNumber = 1.0f, myThresholdTn = 0.0f;
bool isInSetG = true;

bool advSent = false, advReceived = false;
bool joinConfirmed = false, memberJoined = false;
bool cfgReceived = false, scheduleReceived = false;
bool cfgSent = false, scheduleSent = false;
bool cfgAckedByMember = false, scheduleAckedByMember = false;

uint32_t lastCfgBroadcastMs = 0, lastSchedBroadcastMs = 0, lastAdvBroadcastMs = 0;
const uint32_t SETUP_RETRY_INTERVAL_MS = 900;

bool cmAttemptedThisCycle = false, chOwnAttemptedThisCycle = false, chMemberAttemptedThisCycle = false;
bool localNoTxThisCycle = false, sleepDoneThisCycle = false;
uint32_t noTxSleepCount = 0, bootEpoch = 0;

float periodUsedMah = 0.0f, periodEnergyMWh = 0.0f, totalUsedMah = 0.0f, lastSavedTotalUsedMah = 0.0f;
float latestCurrentMa = 0.0f, latestBusVoltage = 0.0f;
uint32_t lastEnergyUpdateMs = 0;

// Prototipe Fungsi
float readBatteryVoltage();
float batteryPercentFromVoltage(float voltage);
float calculateIntervalSec(uint32_t epoch);
void savePersistentState(bool forceSave = false);
void parseTimePacket(const String &packet);

float clampFloat(float value, float minVal, float maxVal) {
  if (value < minVal) return minVal;
  if (value > maxVal) return maxVal;
  return value;
}

uint32_t nowEpoch() {
  if (rtcReady) return rtc.now().unixtime();
  return fallbackEpochBase + ((millis() - fallbackMillisBase) / 1000UL);
}

bool validPseudoEpoch(uint32_t epoch) {
  DateTime value(epoch); return value.year() >= 2024 && value.year() <= 2099;
}

bool applyRtcCorrection(uint32_t authorityEpoch, const char *sourceLabel) {
  if (!validPseudoEpoch(authorityEpoch)) return false;
  uint32_t localEpoch = nowEpoch();
  int64_t drift = (int64_t)authorityEpoch - (int64_t)localEpoch;
  int64_t absoluteDrift = drift < 0 ? -drift : drift;

  if (absoluteDrift < RTC_DRIFT_CORRECTION_THRESHOLD_SEC) return false;

  if (rtcReady) rtc.adjust(DateTime(authorityEpoch));
  else { fallbackEpochBase = authorityEpoch; fallbackMillisBase = millis(); }

  if (absoluteDrift >= RTC_SCHEDULER_RESET_THRESHOLD_SEC) {
    currentRoundId = UINT32_MAX; currentCycleId = UINT32_MAX;
    selectedChId = 0; selectedChRound = UINT32_MAX;
    currentRoleIsCh = false; electionEvaluated = false;
    advSent = false; advReceived = false; joinConfirmed = false; memberJoined = false;
    cfgReceived = false; scheduleReceived = false; cfgSent = false; scheduleSent = false;
    cfgAckedByMember = false; scheduleAckedByMember = false;
    pendingLocalRecord.valid = false; pendingMemberPacket.valid = false;
  }
  savePersistentState(true);
  Serial.printf("[rtc-sync] Drift %lld detik dikoreksi.\n", (long long)drift);
  return true;
}

String formatTimestamp(uint32_t epoch) {
  DateTime dt(epoch); char buffer[24];
  snprintf(buffer, sizeof(buffer), "%04d-%02d-%02d %02d:%02d:%02d",
           dt.year(), dt.month(), dt.day(), dt.hour(), dt.minute(), dt.second());
  return String(buffer);
}

String roleName(bool roleIsCh) { return roleIsCh ? "CH" : "CM"; }
String statusFromNtu(float ntu) {
  if (ntu <= 25.0f) return "BAIK";
  if (ntu < 50.0f) return "WASPADA";
  return "BURUK";
}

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

void savePersistentState(bool forceSave) {
  if (!preferencesReady) return;
  bool energyChanged = fabsf(totalUsedMah - lastSavedTotalUsedMah) >= NVS_SAVE_DELTA_MAH;
  if (!forceSave && !energyChanged) return;

  preferences.putUInt("batVer", BATTERY_STATE_VERSION);
  preferences.putFloat("totMah", totalUsedMah);
  preferences.putFloat("prdMah", periodUsedMah);
  preferences.putFloat("prdMWh", periodEnergyMWh);
  preferences.putBool("hasSent", hasSent);
  preferences.putBool("hard", hardLatched);
  preferences.putFloat("lastNtu", lastSentNtu);
  preferences.putULong("lastTx", lastTxEpoch);
  preferences.putULong("seq", sequenceNumber);
  preferences.putBool("inG", isInSetG);
  lastSavedTotalUsedMah = totalUsedMah;
}

void initializeNewBatteryState() {
  float v = readBatteryVoltage();
  float pct = (isfinite(v) && v >= BATTERY_VALID_MIN_V && v <= BATTERY_VALID_MAX_V) ? batteryPercentFromVoltage(v) : INITIAL_BATTERY_PERCENT;
  pct = clampFloat(pct, 0.0f, 100.0f);
  totalUsedMah = BATTERY_CAPACITY_MAH * (1.0f - pct / 100.0f);
  periodUsedMah = 0.0f; periodEnergyMWh = 0.0f; isInSetG = true;

  preferences.putUInt("batVer", BATTERY_STATE_VERSION);
  preferences.putFloat("totMah", totalUsedMah);
  preferences.putFloat("prdMah", periodUsedMah);
  preferences.putFloat("prdMWh", periodEnergyMWh);
  preferences.putBool("inG", isInSetG);
}

void loadPersistentState() {
  // PENTING: Namespace Node 2 menggunakan apt_c_n2
  preferencesReady = preferences.begin("apt_c_n2", false);
  if (!preferencesReady) return;

  hasSent = preferences.getBool("hasSent", false);
  hardLatched = preferences.getBool("hard", false);
  lastSentNtu = preferences.getFloat("lastNtu", 0.0f);
  lastTxEpoch = preferences.getULong("lastTx", 0UL);
  sequenceNumber = preferences.getULong("seq", 0UL);
  isInSetG = preferences.getBool("inG", true);

  if (preferences.getUInt("batVer", 0UL) == BATTERY_STATE_VERSION) {
    totalUsedMah = preferences.getFloat("totMah", 0.0f);
    periodUsedMah = preferences.getFloat("prdMah", 0.0f);
    periodEnergyMWh = preferences.getFloat("prdMWh", 0.0f);
  } else { initializeNewBatteryState(); }
  totalUsedMah = clampFloat(totalUsedMah, 0.0f, BATTERY_CAPACITY_MAH);
  lastSavedTotalUsedMah = totalUsedMah;
}

void initializeRtc() {
  Wire.begin(I2C_SDA, I2C_SCL); rtcReady = rtc.begin();
  if (rtcReady && (rtc.lostPower() || rtc.now().year() < 2024)) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
  DateTime comp(F(__DATE__), F(__TIME__));
  fallbackEpochBase = comp.unixtime(); fallbackMillisBase = millis();
}

void initializeIna219() {
  inaReady = ina219.begin();
  if (inaReady) {
    ina219.setCalibration_32V_2A(); delay(50);
    latestBusVoltage = ina219.getBusVoltage_V() + (ina219.getShuntVoltage_mV() / 1000.0f);
    latestCurrentMa = fabsf(ina219.getCurrent_mA());
  }
}

bool initializeLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQUENCY)) return false;
  LoRa.setTxPower(LORA_TX_POWER_DBM);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setPreambleLength(8);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();
  LoRa.receive();
  return true;
}

float readDividerBatteryVoltage() {
  uint32_t totalMv = 0;
  for (uint16_t i = 0; i < BATTERY_SAMPLE_COUNT; i++) {
    totalMv += analogReadMilliVolts(BATTERY_ADC_PIN);
    delay(BATTERY_SAMPLE_DELAY_MS);
  }
  return ((totalMv / (float)BATTERY_SAMPLE_COUNT) / 1000.0f) * BATTERY_DIVIDER_RATIO;
}

float readBatteryVoltage() {
  if (inaReady) {
    float total = 0.0f;
    for (int i = 0; i < 4; i++) {
      total += ina219.getBusVoltage_V() + (ina219.getShuntVoltage_mV() / 1000.0f);
      delay(5);
    }
    latestBusVoltage = total / 4.0f;
    if (latestBusVoltage >= BATTERY_VALID_MIN_V && latestBusVoltage <= BATTERY_VALID_MAX_V) return latestBusVoltage;
  }
  return readDividerBatteryVoltage();
}

float batteryPercentFromVoltage(float v) {
  const float volts[] = {3.20f, 3.50f, 3.70f, 3.85f, 4.00f, 4.20f};
  const float pcts[]  = {0.0f,  20.0f, 45.0f, 70.0f, 85.0f, 100.0f};
  if (v <= volts[0]) return 0.0f;
  if (v >= volts[5]) return 100.0f;
  for (int i = 1; i < 6; i++) {
    if (v <= volts[i]) {
      float r = (v - volts[i - 1]) / (volts[i] - volts[i - 1]);
      return pcts[i - 1] + r * (pcts[i] - pcts[i - 1]);
    }
  }
  return 0.0f;
}

void updateEnergy() {
  uint32_t nowMs = millis();
  if (lastEnergyUpdateMs == 0) { lastEnergyUpdateMs = nowMs; return; }
  if (nowMs - lastEnergyUpdateMs < 200UL) return;

  float dtHours = (nowMs - lastEnergyUpdateMs) / 3600000.0f;
  lastEnergyUpdateMs = nowMs;

  if (inaReady) {
    latestCurrentMa = fabsf(ina219.getCurrent_mA());
    latestBusVoltage = ina219.getBusVoltage_V() + (ina219.getShuntVoltage_mV() / 1000.0f);
  }

  float deltaMah = latestCurrentMa * dtHours;
  float deltaMWh = latestBusVoltage * latestCurrentMa * dtHours;

  periodUsedMah += deltaMah; periodEnergyMWh += deltaMWh;
  totalUsedMah += deltaMah;
  savePersistentState(false);
}

void accountEstimatedSleepEnergy(uint64_t sleptUs, float vBefore) {
  if (sleptUs == 0) return;
  float h = ((float)sleptUs) / 3600000000.0f;
  float deltaMah = LIGHT_SLEEP_CURRENT_MA_ESTIMATE * h;
  float deltaMWh = vBefore * LIGHT_SLEEP_CURRENT_MA_ESTIMATE * h;

  periodUsedMah += deltaMah; periodEnergyMWh += deltaMWh;
  totalUsedMah = clampFloat(totalUsedMah + deltaMah, 0.0f, BATTERY_CAPACITY_MAH);
}

bool lightSleepUntilNextSample(const char *reason) {
  if (!ENABLE_NO_TX_LIGHT_SLEEP || samplePeriodSec == 0) return false;

  uint32_t epochBefore = nowEpoch();
  uint32_t secondInCycle = epochBefore % samplePeriodSec;
  uint32_t secondsToNext = samplePeriodSec - secondInCycle;
  if (secondsToNext == 0) secondsToNext = samplePeriodSec;

  uint64_t reqUs = (uint64_t)secondsToNext * 1000000ULL;
  uint64_t guardUs = (uint64_t)SLEEP_WAKE_GUARD_MS * 1000ULL;
  if (reqUs <= guardUs) return false;
  reqUs -= guardUs;
  if (reqUs < MIN_LIGHT_SLEEP_US) return false;

  updateEnergy();
  float vBefore = latestBusVoltage > 0 ? latestBusVoltage : 3.7f;
  Serial.printf("[sleep] NO_TX (%s) | role=%s | durasi=%.2f dtk\n", reason, roleName(currentRoleIsCh).c_str(), reqUs / 1000000.0f);
  Serial.flush();

  LoRa.sleep();
  esp_sleep_enable_timer_wakeup(reqUs);

  uint64_t beforeUs = (uint64_t)esp_timer_get_time();
  esp_light_sleep_start();
  uint64_t actualUs = (uint64_t)esp_timer_get_time() - beforeUs;

  LoRa.idle();
  LoRa.receive();

  accountEstimatedSleepEnergy(actualUs, vBefore);
  lastEnergyUpdateMs = millis();
  noTxSleepCount++;
  savePersistentState(false);
  return true;
}

// Toleransi jika paket Setup CH gagal tertangkap agar CM tetap jalan
bool clusterReady() {
  return (selectedChId != 0 && selectedChRound == currentRoundId);
}

void runNoTxSleepScheduler() {
  if (!ENABLE_NO_TX_LIGHT_SLEEP || sleepDoneThisCycle || !localNoTxThisCycle) return;
  if (pendingLocalRecord.valid || !clusterReady()) return;

  uint32_t epoch = nowEpoch();
  if ((epoch % ROUND_DURATION_SEC) < SETUP_PHASE_DURATION_SEC) return;

  uint32_t sec = epoch % samplePeriodSec;
  if (!currentRoleIsCh) {
    sleepDoneThisCycle = lightSleepUntilNextSample("CM_NO_TX");
    return;
  }
  uint32_t safeAfter = chCmForwardPhaseSec + 5UL;
  if (sec >= safeAfter && chMemberAttemptedThisCycle && !pendingMemberPacket.valid) {
    sleepDoneThisCycle = lightSleepUntilNextSample("CH_NO_TX");
  }
}

SensorStats readSensorStats() {
  uint32_t sum = 0; int minA = 4095, maxA = 0;
  for (uint16_t i = 0; i < SENSOR_SAMPLE_COUNT; i++) {
    int a = analogRead(TURBIDITY_ADC_PIN);
    sum += a;
    if (a < minA) minA = a;
    if (a > maxA) maxA = a;
    updateEnergy();
    delay(SENSOR_SAMPLE_DELAY_MS);
  }
  SensorStats s;
  s.adcAverage = sum / (float)SENSOR_SAMPLE_COUNT;
  s.adcMinimum = minA; s.adcMaximum = maxA;
  s.sensorVoltage = s.adcAverage * (3.3f / 4095.0f);
  return s;
}

float adcToNtu(float adc) {
  float span = ADC_0_NTU - ADC_50_NTU;
  if (fabsf(span) < 1.0f) return 0.0f;
  float ntu = (ADC_0_NTU - adc) * (50.0f / span);
  return clampFloat(ntu, 0.0f, NTU_MAX);
}

String evaluateTransmissionReason(float ntu, uint32_t epoch) {
  if (!hasSent) return "FIRST_TX";
  if (ntu >= hardThresholdNtu && !hardLatched) return "HARD_THRESHOLD";
  if (fabsf(ntu - lastSentNtu) >= softThresholdNtu) return "SOFT_THRESHOLD";
  if (lastTxEpoch == 0 || (epoch - lastTxEpoch) >= countTimeSec) return "COUNT_TIME";
  return "";
}

float calculateIntervalSec(uint32_t epoch) {
  if (!hasSent || lastTxEpoch == 0 || epoch < lastTxEpoch) return 0.0f;
  uint32_t inv = epoch - lastTxEpoch;
  return inv > MAX_VALID_INTERVAL_SEC ? 0.0f : (float)inv;
}

SensorRecord createSensorRecord(uint32_t rId, uint32_t cId) {
  SensorStats st = readSensorStats();
  uint32_t ep = nowEpoch();
  float ntu = adcToNtu(st.adcAverage);
  String reason = evaluateTransmissionReason(ntu, ep);

  SensorRecord r = {};
  r.valid = reason.length() > 0;
  r.roundId = rId; r.cycleId = cId; r.sequence = 0;
  r.measuredEpoch = ep; r.timestamp = formatTimestamp(ep);
  r.batteryVoltage = readBatteryVoltage();
  r.currentMa = latestCurrentMa;
  r.adc = (int)lroundf(st.adcAverage);
  r.turbidityVoltage = st.sensorVoltage;
  r.turbidityNtu = ntu;
  r.energyMWh = periodEnergyMWh;
  r.intervalSec = calculateIntervalSec(ep);
  r.usedMah = periodUsedMah; r.totalUsedMah = totalUsedMah;
  r.batteryPercent = batteryPercentFromVoltage(r.batteryVoltage);
  r.remainingMah = clampFloat(BATTERY_CAPACITY_MAH - totalUsedMah, 0.0f, BATTERY_CAPACITY_MAH);
  r.reason = reason; r.status = statusFromNtu(ntu); r.scenario = SCENARIO_NAME;

  Serial.printf("[sense] Node %d | role=%s | %.2f NTU | status=%s | trigger=%s\n",
                NODE_ID, roleName(currentRoleIsCh).c_str(), ntu, r.status.c_str(),
                reason.length() ? reason.c_str() : "NO_TX");
  return r;
}

void commitLocalTransmission(const SensorRecord &r) {
  hasSent = true;
  lastSentNtu = r.turbidityNtu;
  lastTxEpoch = nowEpoch();
  hardLatched = r.turbidityNtu >= hardThresholdNtu;
  pendingLocalRecord.valid = false;
  periodUsedMah = 0.0f; periodEnergyMWh = 0.0f;
  savePersistentState(true);
}

bool transmitPacket(const String &p) {
  if (p.length() == 0 || p.length() > 250) return false;
  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(p);
  int res = LoRa.endPacket();
  LoRa.receive();
  if (DEBUG_ACK || !p.startsWith("ACK") || res != 1) {
    Serial.printf("[lora] TX %s (%d B): %s\n", res == 1 ? "OK" : "FAIL", p.length(), p.c_str());
  }
  return res == 1;
}

String buildCmPacket(const SensorRecord &r) {
  return "CM," + String(r.roundId) + "," + String(NODE_ID) + "," + String(r.sequence) + "," +
         r.timestamp + "," + String(r.batteryVoltage, 3) + "," + String(r.currentMa, 3) + "," +
         String(r.adc) + "," + String(r.turbidityVoltage, 3) + "," + String(r.turbidityNtu, 2) + "," +
         String(r.energyMWh, 6) + "," + String(r.intervalSec, 1) + "," + String(r.usedMah, 6) + "," +
         String(r.totalUsedMah, 6) + "," + String(r.batteryPercent, 2) + "," +
         String(r.remainingMah, 2) + "," + r.reason + "," + r.status + "," + r.scenario;
}

String buildAggregatePacket(const SensorRecord &r, const String &originRole, int rssi, float snr) {
  return "AGG," + String(r.roundId) + "," + String(NODE_ID) + "," +
         String(originRole == "CH" ? NODE_ID : OTHER_NODE_ID) + "," + originRole + "," +
         String(r.sequence) + "," + r.timestamp + "," + String(r.batteryVoltage, 3) + "," +
         String(r.currentMa, 3) + "," + String(r.adc) + "," + String(r.turbidityVoltage, 3) + "," +
         String(r.turbidityNtu, 2) + "," + String(r.energyMWh, 6) + "," + String(r.intervalSec, 1) + "," +
         String(r.usedMah, 6) + "," + String(r.totalUsedMah, 6) + "," + String(r.batteryPercent, 2) + "," +
         String(r.remainingMah, 2) + "," + r.reason + "," + r.status + "," + r.scenario + "," +
         String(rssi) + "," + String(snr, 2);
}

void evaluateClassicChSelection(uint32_t roundId) {
  if (electionEvaluated) return;
  if ((roundId % ROTATION_CYCLE_ROUNDS) == 0) {
    isInSetG = true;
    Serial.printf("[apteen] Siklus rotasi baru (Round %lu). Himpunan G direset.\n", (unsigned long)roundId);
  }

  if (isInSetG) {
    float rMod = (float)(roundId % ROTATION_CYCLE_ROUNDS);
    myThresholdTn = APTEEN_P / (1.0f - APTEEN_P * rMod);
  } else { myThresholdTn = 0.0f; }

  myRandomNumber = (float)random(0, 10000) / 10000.0f;
  electionEvaluated = true;

  Serial.println("------------------------------------------------------------");
  Serial.printf("[ELECTION] Round=%lu | inG=%s | T(n)=%.4f | RandomRoll=%.4f\n",
                (unsigned long)roundId, isInSetG ? "TRUE" : "FALSE", myThresholdTn, myRandomNumber);

  if (myRandomNumber < myThresholdTn) {
    selectedChId = NODE_ID;
    selectedChRound = roundId;
    currentRoleIsCh = true;
    isInSetG = false; 
    savePersistentState(true);
    Serial.printf("[ELECTION] Node %d TERPILIH SEBAGAI CH (rand < Tn)\n", NODE_ID);
  } else {
    currentRoleIsCh = false;
    Serial.printf("[ELECTION] Node %d bertindak sebagai CM\n", NODE_ID);
  }
  Serial.println("------------------------------------------------------------");
}

void broadcastAdv(uint32_t rId) {
  String p = "ADV," + String(rId) + "," + String(NODE_ID) + "," + String(myRandomNumber, 4);
  if (transmitPacket(p)) {
    advSent = true;
    lastAdvBroadcastMs = millis();
  }
}

void parseAdv(const String &packet) {
  String f[4];
  if (splitCsv(packet, f, 4) < 3 || f[0] != "ADV") return;
  uint32_t rId = strtoul(f[1].c_str(), nullptr, 10);
  int chCand = f[2].toInt();
  float otherRand = (f[3].length() > 0) ? f[3].toFloat() : 0.5f;

  if (rId != currentRoundId || chCand == NODE_ID) return;

  if (currentRoleIsCh) {
    if (otherRand < myRandomNumber) {
      currentRoleIsCh = false;
      selectedChId = chCand;
      selectedChRound = rId;
      isInSetG = true; 
      advReceived = true;
      savePersistentState(true);
      Serial.printf("[conflict] Node %d mengalah menjadi CM.\n", NODE_ID);
      return;
    } else return;
  }
  selectedChRound = rId;
  selectedChId = chCand;
  currentRoleIsCh = false;
  advReceived = true;
  Serial.printf("[setup] ADV diterima: CH round %lu adalah Node %d\n", (unsigned long)rId, chCand);
}

void resolveNoChElected(uint32_t roundId) {
  if (selectedChId != 0) return;
  int fallbackCh = ((roundId % 2) == 0) ? 1 : 2;
  selectedChId = fallbackCh;
  selectedChRound = roundId;
  currentRoleIsCh = (NODE_ID == fallbackCh);
  if (currentRoleIsCh) isInSetG = false;
  Serial.printf("[fallback] Tie-breaker menetapkan Node %d sebagai CH.\n", fallbackCh);
}

bool sendJoinRequest() {
  if (selectedChId != OTHER_NODE_ID || currentRoleIsCh) return false;
  String p = "JOIN," + String(currentRoundId) + "," + String(NODE_ID) + "," + String(selectedChId);
  for (int i = 0; i < 3; i++) {
    if (transmitPacket(p)) {
      uint32_t st = millis();
      while (millis() - st < 800) {
        if (LoRa.parsePacket() > 0) {
          String in;
          while (LoRa.available()) in += (char)LoRa.read();
          String f[4];
          if (splitCsv(in, f, 4) == 4 && f[0] == "ACKJ" && f[2].toInt() == NODE_ID) {
            joinConfirmed = true;
            Serial.println("[setup] JOIN berhasil di-ACK oleh CH.");
            return true;
          }
        }
        delay(5);
      }
    }
    delay(80);
  }
  return false;
}

void parseJoinRequest(const String &p) {
  String f[4];
  if (splitCsv(p, f, 4) == 4 && f[0] == "JOIN" && currentRoleIsCh && f[3].toInt() == NODE_ID) {
    memberJoined = true;
    transmitPacket("ACKJ," + f[1] + "," + f[2] + "," + String(NODE_ID));
  }
}

void broadcastConfiguration(uint32_t rId) {
  String p = "CFG," + String(rId) + "," + String(NODE_ID) + ",TURBIDITY," +
             String(hardThresholdNtu, 2) + "," + String(softThresholdNtu, 2) + "," +
             String(countTimeSec) + "," + String(samplePeriodSec);
  if (transmitPacket(p)) {
    cfgSent = true;
    lastCfgBroadcastMs = millis();
  }
}

void parseConfiguration(const String &p) {
  String f[8];
  if (splitCsv(p, f, 8) == 8 && f[0] == "CFG" && !currentRoleIsCh && f[2].toInt() == selectedChId) {
    hardThresholdNtu = f[4].toFloat();
    softThresholdNtu = f[5].toFloat();
    countTimeSec = strtoul(f[6].c_str(), nullptr, 10);
    samplePeriodSec = strtoul(f[7].c_str(), nullptr, 10);
    cfgReceived = true;
    transmitPacket("ACKCFG," + String(currentRoundId) + "," + String(NODE_ID) + "," + String(selectedChId));
  }
}

void broadcastSchedule(uint32_t rId) {
  String p = "SCHED," + String(rId) + "," + String(NODE_ID) + "," + String(OTHER_NODE_ID) + "," +
             String(cmTxPhaseStartSec) + "," + String(cmTxPhaseEndSec) + "," +
             String(chOwnTxPhaseSec) + "," + String(chCmForwardPhaseSec);
  if (transmitPacket(p)) {
    scheduleSent = true;
    lastSchedBroadcastMs = millis();
  }
}

void parseSchedule(const String &p) {
  String f[8];
  if (splitCsv(p, f, 8) == 8 && f[0] == "SCHED" && !currentRoleIsCh && f[2].toInt() == selectedChId) {
    cmTxPhaseStartSec = strtoul(f[4].c_str(), nullptr, 10);
    cmTxPhaseEndSec = strtoul(f[5].c_str(), nullptr, 10);
    chOwnTxPhaseSec = strtoul(f[6].c_str(), nullptr, 10);
    chCmForwardPhaseSec = strtoul(f[7].c_str(), nullptr, 10);
    scheduleReceived = true;
    transmitPacket("ACKSCH," + String(currentRoundId) + "," + String(NODE_ID) + "," + String(selectedChId));
  }
}

void parseSetupAck(const String &p) {
  String f[4];
  if (splitCsv(p, f, 4) == 4 && currentRoleIsCh && f[3].toInt() == NODE_ID) {
    if (f[0] == "ACKCFG") cfgAckedByMember = true;
    if (f[0] == "ACKSCH") scheduleAckedByMember = true;
  }
}

bool sendPendingAsCm() {
  if (!clusterReady() || currentRoleIsCh || !pendingLocalRecord.valid) return false;
  String p = buildCmPacket(pendingLocalRecord);
  for (int attempt = 1; attempt <= 3; attempt++) {
    if (!transmitPacket(p)) continue;
    uint32_t st = millis();
    while (millis() - st < 1500) {
      if (LoRa.parsePacket() > 0) {
        String in;
        while (LoRa.available()) in += (char)LoRa.read();
        String f[4];
        if (splitCsv(in, f, 4) == 4 && f[0] == "ACKC" && f[2].toInt() == NODE_ID && strtoul(f[3].c_str(), nullptr, 10) == pendingLocalRecord.sequence) {
          commitLocalTransmission(pendingLocalRecord);
          return true;
        }
      }
      delay(5);
    }
  }
  return false;
}

bool parseMemberPacket(const String &packet, int rssi, float snr) {
  String f[19];
  if (splitCsv(packet, f, 19) != 19 || f[0] != "CM" || !currentRoleIsCh) return false;

  SensorRecord r = {};
  r.valid = true;
  r.roundId = strtoul(f[1].c_str(), nullptr, 10);
  r.sequence = strtoul(f[3].c_str(), nullptr, 10);
  r.timestamp = f[4];
  r.batteryVoltage = f[5].toFloat();
  r.currentMa = fabsf(f[6].toFloat());
  r.adc = f[7].toInt();
  r.turbidityVoltage = f[8].toFloat();
  r.turbidityNtu = f[9].toFloat();
  r.energyMWh = f[10].toFloat();
  r.intervalSec = f[11].toFloat();
  r.usedMah = f[12].toFloat();
  r.totalUsedMah = f[13].toFloat();
  r.batteryPercent = f[14].toFloat();
  r.remainingMah = f[15].toFloat();
  r.reason = f[16];
  r.status = f[17];
  r.scenario = f[18];

  pendingMemberPacket.valid = true;
  pendingMemberPacket.record = r;
  pendingMemberPacket.rssiCmToCh = rssi;
  pendingMemberPacket.snrCmToCh = snr;

  transmitPacket("ACKC," + f[1] + "," + f[2] + "," + f[3]);
  Serial.printf("[ch] Terima data CM Node %s: %.2f NTU\n", f[2].c_str(), r.turbidityNtu);
  return true;
}

bool forwardRecordToSink(const SensorRecord &r, const String &role, int rssi, float snr) {
  String p = buildAggregatePacket(r, role, rssi, snr);
  for (int attempt = 1; attempt <= 3; attempt++) {
    if (!transmitPacket(p)) continue;
    uint32_t st = millis();
    while (millis() - st < 1200) {
      if (LoRa.parsePacket() > 0) {
        String in;
        while (LoRa.available()) in += (char)LoRa.read();
        String f[4];
        if (splitCsv(in, f, 4) == 4 && f[0] == "ACKS" && strtoul(f[3].c_str(), nullptr, 10) == r.sequence) return true;
      }
      delay(5);
    }
  }
  return false;
}

void handleIncomingRadio() {
  int size = LoRa.parsePacket();
  if (size <= 0) return;
  String p;
  while (LoRa.available()) p += (char)LoRa.read();
  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  if (p.startsWith("TIME,")) { parseTimePacket(p); return; }
  if (p.startsWith("ADV,"))  { parseAdv(p); return; }
  if (p.startsWith("JOIN,")) { parseJoinRequest(p); return; }
  if (p.startsWith("CFG,"))  { parseConfiguration(p); return; }
  if (p.startsWith("SCHED,")){ parseSchedule(p); return; }
  if (p.startsWith("ACKCFG,") || p.startsWith("ACKSCH,")) { parseSetupAck(p); return; }
  if (currentRoleIsCh && p.startsWith("CM,")) { parseMemberPacket(p, rssi, snr); return; }
}

void parseTimePacket(const String &p) {
  String f[2];
  if (splitCsv(p, f, 2) == 2 && f[0] == "TIME") {
    uint32_t sinkEpoch = strtoul(f[1].c_str(), nullptr, 10);
    applyRtcCorrection(sinkEpoch, "Base Station");
  }
}

void updateRound(uint32_t epoch) {
  uint32_t rId = epoch / ROUND_DURATION_SEC;
  if (rId == currentRoundId) return;

  currentRoundId = rId;
  currentCycleId = UINT32_MAX;
  selectedChId = 0;
  selectedChRound = UINT32_MAX;
  currentRoleIsCh = false;
  electionEvaluated = false;

  advSent = false;
  advReceived = false;
  joinConfirmed = false;
  memberJoined = false;
  cfgReceived = false;
  scheduleReceived = false;
  cfgSent = false;
  scheduleSent = false;
  cfgAckedByMember = false;
  scheduleAckedByMember = false;
  lastAdvBroadcastMs = 0;
  lastCfgBroadcastMs = 0;
  lastSchedBroadcastMs = 0;

  pendingMemberPacket.valid = false;
  if (pendingLocalRecord.valid && pendingLocalRecord.roundId != currentRoundId) pendingLocalRecord.valid = false;
  cmAttemptedThisCycle = false;
  chOwnAttemptedThisCycle = false;
  chMemberAttemptedThisCycle = false;

  Serial.println("============================================================");
  Serial.printf("[round] Masuk Ronde %lu (APTEEN Klasik Probabilistik)\n", (unsigned long)currentRoundId);
}

void updateCycle(uint32_t epoch) {
  uint32_t cId = epoch / samplePeriodSec;
  if (cId == currentCycleId) return;

  currentCycleId = cId;
  cmAttemptedThisCycle = false;
  chOwnAttemptedThisCycle = false;
  chMemberAttemptedThisCycle = false;
  localNoTxThisCycle = false;
  sleepDoneThisCycle = false;

  if ((epoch % ROUND_DURATION_SEC) < SETUP_PHASE_DURATION_SEC || !clusterReady()) return;

  if (!pendingLocalRecord.valid && (epoch - bootEpoch) >= SENSOR_WARMUP_SEC) {
    SensorRecord r = createSensorRecord(currentRoundId, currentCycleId);
    if (r.valid) {
      sequenceNumber++;
      r.sequence = sequenceNumber;
      pendingLocalRecord = r;
      savePersistentState(true);
    } else {
      localNoTxThisCycle = true;
    }
  }
}

void runSetupScheduler(uint32_t epoch) {
  uint32_t sec = epoch % ROUND_DURATION_SEC;
  if (sec >= SETUP_PHASE_DURATION_SEC) return;

  if (sec >= CH_ELECTION_START_SEC && sec < ADV_BROADCAST_START_SEC) {
    evaluateClassicChSelection(currentRoundId);
  }
  if (currentRoleIsCh && !advSent && sec >= ADV_BROADCAST_START_SEC && sec < ADV_BROADCAST_END_SEC) {
    if (lastAdvBroadcastMs == 0 || millis() - lastAdvBroadcastMs >= 1000) broadcastAdv(currentRoundId);
  }
  if (sec >= TIE_BREAKER_SEC && selectedChId == 0) {
    resolveNoChElected(currentRoundId);
  }
  if (!currentRoleIsCh && !joinConfirmed && sec >= JOIN_START_SEC && sec < JOIN_END_SEC) {
    sendJoinRequest();
  }
  if (currentRoleIsCh && !cfgAckedByMember && sec >= CFG_START_SEC && sec < CFG_END_SEC) {
    if (lastCfgBroadcastMs == 0 || millis() - lastCfgBroadcastMs >= SETUP_RETRY_INTERVAL_MS) broadcastConfiguration(currentRoundId);
  }
  if (currentRoleIsCh && !scheduleAckedByMember && sec >= SCHED_START_SEC && sec < SCHED_END_SEC) {
    if (lastSchedBroadcastMs == 0 || millis() - lastSchedBroadcastMs >= SETUP_RETRY_INTERVAL_MS) broadcastSchedule(currentRoundId);
  }
}

void runSteadyStateScheduler(uint32_t epoch) {
  uint32_t secInRound = epoch % ROUND_DURATION_SEC;
  if (secInRound < SETUP_PHASE_DURATION_SEC || !clusterReady()) return;

  uint32_t secInCycle = epoch % samplePeriodSec;

  if (currentRoleIsCh) {
    if (!chOwnAttemptedThisCycle && secInCycle >= chOwnTxPhaseSec && secInCycle < chOwnTxPhaseSec + 4) {
      chOwnAttemptedThisCycle = true;
      if (pendingLocalRecord.valid) {
        if (forwardRecordToSink(pendingLocalRecord, "CH", 0, 0.0f)) commitLocalTransmission(pendingLocalRecord);
      }
    }
    if (!chMemberAttemptedThisCycle && secInCycle >= chCmForwardPhaseSec && secInCycle < chCmForwardPhaseSec + 5) {
      chMemberAttemptedThisCycle = true;
      if (pendingMemberPacket.valid) {
        if (forwardRecordToSink(pendingMemberPacket.record, "CM", pendingMemberPacket.rssiCmToCh, pendingMemberPacket.snrCmToCh)) {
          pendingMemberPacket.valid = false;
        }
      }
    }
  } else {
    if (!cmAttemptedThisCycle && pendingLocalRecord.valid && secInCycle >= cmTxPhaseStartSec && secInCycle < cmTxPhaseEndSec) {
      cmAttemptedThisCycle = true;
      sendPendingAsCm();
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  randomSeed((uint32_t)micros() ^ (uint32_t)analogRead(TURBIDITY_ADC_PIN));

  pinMode(TURBIDITY_ADC_PIN, INPUT);
  pinMode(BATTERY_ADC_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(TURBIDITY_ADC_PIN, ADC_11db);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  initializeRtc();
  initializeIna219();
  loadPersistentState();

  while (!initializeLoRa()) {
    Serial.println("[lora] Inisialisasi modul gagal!");
    delay(2000);
  }

  bootEpoch = nowEpoch();
  lastEnergyUpdateMs = millis();

  Serial.println("============================================================");
  Serial.printf("%s Siap. Protokol APTEEN Klasik Probabilistik Aktif.\n", NODE_LABEL);
  Serial.printf("Parameter: P=%.2f, Siklus Rotasi=%lu round, HT=%.1f, ST=%.1f, CT=%lu\n",
                APTEEN_P, (unsigned long)ROTATION_CYCLE_ROUNDS, hardThresholdNtu, softThresholdNtu, (unsigned long)countTimeSec);
  Serial.println("============================================================");
}

void loop() {
  updateEnergy();
  uint32_t epoch = nowEpoch();

  updateRound(epoch);
  handleIncomingRadio();
  runSetupScheduler(epoch);
  updateCycle(epoch);
  runSteadyStateScheduler(epoch);
  runNoTxSleepScheduler();

  delay(2);
}