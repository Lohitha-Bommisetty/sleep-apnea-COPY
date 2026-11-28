#include <Wire.h>
#include <WiFi.h>
#include <FirebaseESP32.h>
#include <addons/TokenHelper.h>
#include <addons/RTDBHelper.h>
#include <NTPClient.h>
#include <WiFiUdp.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"
#include <MPU6050.h>
#include "secrets.h"

// ========== FIREBASE OBJECTS ==========
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ========== TIME SYNC (NTP) ==========
WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 0, 60000); // UTC time

// ========== PIN DEFINITIONS (PRESERVED) ==========
// SpO2 Sensor (MAX30102) - Custom I2C pins
#define SPO2_SDA 18
#define SPO2_SCL 19

// MPU6050 - Standard I2C pins
#define MPU_SDA 21
#define MPU_SCL 22

// Analog sensors
#define GSR_PIN 34    // GSR sensor
#define ECG_PIN 32    // AD8232 ECG sensor

// Vibration motor pin (GPIO 25; set to -1 if not wired to a GPIO)
#define VIBRATION_MOTOR_PIN 25

// ========== SENSOR OBJECTS ==========
MAX30105 particleSensor;
MPU6050 mpu;

// ========== SPO2 VARIABLES ==========
#define SPO2_BUFFER_LENGTH 100
uint32_t irBuffer[SPO2_BUFFER_LENGTH];
uint32_t redBuffer[SPO2_BUFFER_LENGTH];
int32_t bufferLength = SPO2_BUFFER_LENGTH;
int32_t spo2 = -1;
int8_t validSPO2 = 0;
int32_t heartRate = -1;
int8_t validHeartRate = 0;
uint32_t currentIRValue = 0;
bool spo2Initialized = false;

// ========== MPU6050 VARIABLES ==========
int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
float accelX = 0.0, accelY = 0.0, accelZ = 0.0;
float gyroX = 0.0, gyroY = 0.0, gyroZ = 0.0;
float pitch = 0.0, roll = 0.0;

enum Position {
  UNKNOWN = 0,
  RIGHT_LATERAL = 1,
  LEFT_LATERAL = 2,
  SUPINE = 3,
  PRONE = 4,
  FOWLERS = 5,
  SITTING = 6
};

Position currentPosition = UNKNOWN;
Position previousPosition = UNKNOWN;
bool dangerousPosition = false;
bool motorActive = false;
bool fallDetected = false;
unsigned long motorStartTime = 0;

// ========== GSR VARIABLES ==========
int gsrValue = 0;
float gsrResistance = 0.0;
float gsrConductivity = 0.0;
int gsrAverage = 0;
float referenceRes = 100.0; // Reference resistor in kilo-ohms

// ========== ECG VARIABLES ==========
#define ECG_SAMPLE_RATE 500
#define ECG_BUFFER_SIZE 50
int ecgValue = 0;
int ecgBuffer[ECG_BUFFER_SIZE];
int ecgBufferIndex = 0;
int ecgThreshold = 512;
bool ecgPeakDetected = false;
unsigned long lastEcgPeakTime = 0;
unsigned long currentEcgPeakTime = 0;
int ecgHeartRate = 0;

// Batched ECG waveform buffer for smooth Firebase streaming (25 Hz -> 50 samples per 2s)
#define ECG_TX_BATCH_SIZE 50
#define ECG_TX_SAMPLE_INTERVAL 40 // ms (25 Hz)
int ecgTxBatch[ECG_TX_BATCH_SIZE];
int ecgTxCount = 0;
unsigned long lastEcgTxSample = 0;

// ========== TIMING VARIABLES ==========
unsigned long lastSpo2Read = 0;
unsigned long lastMpuRead = 0;
unsigned long lastGsrRead = 0;
unsigned long lastEcgRead = 0;
unsigned long lastPositionCheck = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastFirebaseLiveUpdate = 0;
unsigned long lastFirebaseHistoryUpdate = 0;
unsigned long lastWifiReconnectAttempt = 0;

// Intervals (in milliseconds)
const unsigned long SPO2_INTERVAL = 1000;
const unsigned long MPU_INTERVAL = 100;
const unsigned long GSR_INTERVAL = 1000;
const unsigned long ECG_INTERVAL = 2;                   // 500 Hz sampling
const unsigned long POSITION_CHECK_INTERVAL = 2000;
const unsigned long DISPLAY_INTERVAL = 3000;
const unsigned long MOTOR_DURATION = 3000;
const unsigned long FIREBASE_LIVE_INTERVAL = 2000;      // Update live node every 2s
const unsigned long FIREBASE_HISTORY_INTERVAL = 30000;  // Push history snapshot every 30s
const unsigned long WIFI_RECONNECT_INTERVAL = 10000;    // Non-blocking reconnect attempt every 10s
const unsigned long ALERT_COOLDOWN_MS = 30000;          // Prevent flooding /alerts

// ========== FIREBASE & ALERT TRACKING ==========
bool firebaseReady = false;
bool wifiConnected = false;

int dailyWarningEvents = 0;
int dailyVibrationCount = 0;
int dailyStressPeaks = 0;
unsigned long supineStartTime = 0;
unsigned long totalSupineTime = 0;
bool inSupinePosition = false;

// Alert cooldown timestamps
unsigned long lastSpO2AlertMs = 0;
unsigned long lastSupineAlertMs = 0;
unsigned long lastPositionAlertMs = 0;
unsigned long lastStressAlertMs = 0;
unsigned long lastFallAlertMs = 0;

// Thresholds
const int LOW_SPO2_THRESHOLD = 90;
const unsigned long PROLONGED_SUPINE_MS = 60000; // 60 seconds
const int GSR_STRESS_THRESHOLD = 600;

void setup() {
  Serial.begin(115200);
  Serial.println("=== OSA Monitor (ESP32 Stage 2) Starting ===");

  // Initialize vibration motor pin if configured
  if (VIBRATION_MOTOR_PIN >= 0) {
    pinMode(VIBRATION_MOTOR_PIN, OUTPUT);
    digitalWrite(VIBRATION_MOTOR_PIN, LOW);
  }

  // Initialize Wi-Fi (bounded startup wait; loop handles non-blocking reconnect)
  initWiFiStartup();

  // Initialize NTP & Firebase
  timeClient.begin();
  if (wifiConnected) {
    timeClient.update();
  }
  initFirebase();

  // Initialize MPU6050 FIRST on standard I2C pins (21, 22)
  Serial.print("Initializing MPU6050... ");
  Wire.begin(MPU_SDA, MPU_SCL);
  delay(100);
  mpu.initialize();
  delay(100);
  if (mpu.testConnection()) {
    Serial.println("OK");
    setupMPU6050();
  } else {
    Serial.println("FAILED");
  }

  // Initialize MAX30102 on custom I2C pins (18, 19)
  Serial.print("Initializing SpO2 sensor... ");
  Wire.end();
  delay(100);
  Wire.begin(SPO2_SDA, SPO2_SCL);
  delay(100);
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("FAILED - MAX30102 not found");
  } else {
    Serial.println("OK");
    setupSpO2Sensor();
  }

  // Initialize analog sensors
  pinMode(GSR_PIN, INPUT);
  pinMode(ECG_PIN, INPUT);

  for (int i = 0; i < ECG_BUFFER_SIZE; i++) {
    ecgBuffer[i] = 0;
  }
  for (int i = 0; i < ECG_TX_BATCH_SIZE; i++) {
    ecgTxBatch[i] = 0;
  }

  Serial.println("=== All sensors initialized ===");
}

void loop() {
  unsigned long currentTime = millis();

  // Non-blocking Wi-Fi status & reconnection
  maintainWiFiConnection(currentTime);

  // Update NTP time non-blockingly when Wi-Fi is active
  if (wifiConnected) {
    timeClient.update();
  }

  // Read SpO2 sensor
  if (currentTime - lastSpo2Read >= SPO2_INTERVAL) {
    readSpO2();
    lastSpo2Read = currentTime;
  }

  // Read MPU6050
  if (currentTime - lastMpuRead >= MPU_INTERVAL) {
    readMPU6050();
    lastMpuRead = currentTime;
  }

  // Read GSR sensor
  if (currentTime - lastGsrRead >= GSR_INTERVAL) {
    readGSR();
    lastGsrRead = currentTime;
  }

  // Read ECG sensor (500 Hz local peak detection + 25 Hz batch capture)
  if (currentTime - lastEcgRead >= ECG_INTERVAL) {
    readECG();
    lastEcgRead = currentTime;
  }

  if (currentTime - lastEcgTxSample >= ECG_TX_SAMPLE_INTERVAL) {
    if (ecgTxCount < ECG_TX_BATCH_SIZE) {
      ecgTxBatch[ecgTxCount++] = ecgValue;
    } else {
      // Shift left if Firebase update was delayed so latest waveform is kept
      for (int i = 1; i < ECG_TX_BATCH_SIZE; i++) {
        ecgTxBatch[i - 1] = ecgTxBatch[i];
      }
      ecgTxBatch[ECG_TX_BATCH_SIZE - 1] = ecgValue;
    }
    lastEcgTxSample = currentTime;
  }

  // Check position and threshold warnings
  if (currentTime - lastPositionCheck >= POSITION_CHECK_INTERVAL) {
    detectPosition();
    trackSupineTime();
    checkDangerousPosition();
    lastPositionCheck = currentTime;
  }

  // Display Serial Monitor output
  if (currentTime - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    displayAllData();
    lastDisplayUpdate = currentTime;
  }

  // Send live telemetry to /OSA_Device/live
  if (firebaseReady && wifiConnected && (currentTime - lastFirebaseLiveUpdate >= FIREBASE_LIVE_INTERVAL)) {
    sendLiveDataToFirebase();
    lastFirebaseLiveUpdate = currentTime;
  }

  // Push historical snapshot to /OSA_Device/history
  if (firebaseReady && wifiConnected && (currentTime - lastFirebaseHistoryUpdate >= FIREBASE_HISTORY_INTERVAL)) {
    sendHistoryToFirebase();
    lastFirebaseHistoryUpdate = currentTime;
  }

  // Handle vibration motor shutoff
  if (motorActive && (currentTime - motorStartTime >= MOTOR_DURATION)) {
    motorActive = false;
    if (VIBRATION_MOTOR_PIN >= 0) {
      digitalWrite(VIBRATION_MOTOR_PIN, LOW);
    }
    Serial.println("Motor OFF");
  }

  delay(1);
}

// ========== WIFI & FIREBASE SETUP ==========
void initWiFiStartup() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(250);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nConnected with IP: " + WiFi.localIP().toString());
    wifiConnected = true;
  } else {
    Serial.println("\nWiFi not yet connected; continuing in non-blocking mode.");
    wifiConnected = false;
    lastWifiReconnectAttempt = millis();
  }
}

void maintainWiFiConnection(unsigned long currentTime) {
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiConnected) {
      wifiConnected = true;
      Serial.println("WiFi reconnected! IP: " + WiFi.localIP().toString());
      timeClient.forceUpdate();
    }
    return;
  }

  if (wifiConnected) {
    wifiConnected = false;
    Serial.println("WiFi connection lost. Reconnecting in background...");
  }

  if (currentTime - lastWifiReconnectAttempt >= WIFI_RECONNECT_INTERVAL) {
    lastWifiReconnectAttempt = currentTime;
    Serial.println("Attempting non-blocking WiFi reconnect...");
    WiFi.disconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void initFirebase() {
  config.api_key = FIREBASE_API_KEY;
  config.database_url = FIREBASE_DATABASE_URL;

  auth.user.email = FIREBASE_USER_EMAIL;
  auth.user.password = FIREBASE_USER_PASSWORD;

  config.token_status_callback = tokenStatusCallback;

  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
}

void tokenStatusCallback(TokenInfo info) {
  if (info.status == token_status_ready) {
    Serial.println("Firebase authentication successful!");
    firebaseReady = true;
  } else {
    Serial.print("Firebase token status code: ");
    Serial.println((int)info.status);
    if (info.status == token_status_error) {
      Serial.print("Firebase auth error: ");
      Serial.println(info.error.message.c_str());
    }
    firebaseReady = false;
  }
}

// ========== FIREBASE TRANSMISSION ==========
bool isNtpValid() {
  return timeClient.getEpochTime() > 1700000000UL;
}

double getEpochTimestampMs() {
  if (!isNtpValid()) {
    return 0.0;
  }
  return (double)timeClient.getEpochTime() * 1000.0;
}

unsigned long getCurrentSupineDurationSec() {
  if (!inSupinePosition) return 0;
  return (millis() - supineStartTime) / 1000UL;
}

void sendLiveDataToFirebase() {
  if (!firebaseReady || !wifiConnected || !Firebase.ready()) return;

  FirebaseJson json;

  // Vitals
  bool hrValid = (heartRate > 0 && heartRate < 220 && validHeartRate == 1);
  bool spo2Valid = (spo2 > 0 && spo2 <= 100 && validSPO2 == 1);

  json.set("heartRate", hrValid ? (int)heartRate : -1);
  json.set("validHeartRate", hrValid);
  json.set("spo2", spo2Valid ? (int)spo2 : (spo2 < 0 ? (int)spo2 : -1));
  json.set("validSPO2", spo2Valid);

  // ECG (latest scalar + ECG HR + batched waveform array)
  json.set("ecg", ecgValue);
  json.set("ecgHeartRate", ecgHeartRate);
  json.set("ecgSampleRateHz", 1000 / (int)ECG_TX_SAMPLE_INTERVAL);

  FirebaseJsonArray ecgArr;
  for (int i = 0; i < ecgTxCount; i++) {
    ecgArr.add(ecgTxBatch[i]);
  }
  json.set("ecgBatch", ecgArr);

  // GSR
  json.set("gsr", gsrAverage);
  json.set("gsrResistance", round(gsrResistance * 100.0) / 100.0);
  json.set("gsrConductivity", round(gsrConductivity * 100.0) / 100.0);

  // Optical contact check (cached from readSpO2 to avoid I2C bus conflict)
  json.set("irValue", (int)currentIRValue);
  json.set("fingerDetected", currentIRValue > 50000);

  // Motion & Orientation (MPU6050)
  json.set("accelX", round(accelX * 100.0) / 100.0);
  json.set("accelY", round(accelY * 100.0) / 100.0);
  json.set("accelZ", round(accelZ * 100.0) / 100.0);
  json.set("gyroX", round(gyroX * 100.0) / 100.0);
  json.set("gyroY", round(gyroY * 100.0) / 100.0);
  json.set("gyroZ", round(gyroZ * 100.0) / 100.0);
  json.set("roll", round(roll * 10.0) / 10.0);
  json.set("pitch", round(pitch * 10.0) / 10.0);

  // Sleep Position & Actuator State
  json.set("sleepPosition", getPositionString(currentPosition));
  json.set("dangerousPosition", dangerousPosition);
  json.set("vibrationMotor", motorActive);
  json.set("fallDetected", fallDetected);
  json.set("supineDurationSec", (int)getCurrentSupineDurationSec());
  json.set("totalSupineMinutes", (int)(totalSupineTime / 60000));

  // Preliminary monitoring threshold flags (NOT clinical diagnoses)
  FirebaseJson alertsJson;
  alertsJson.set("lowSpO2", (spo2Valid && spo2 < LOW_SPO2_THRESHOLD));
  alertsJson.set("prolongedSupine", (inSupinePosition && (millis() - supineStartTime >= PROLONGED_SUPINE_MS)));
  alertsJson.set("dangerousPosition", dangerousPosition);
  alertsJson.set("stressDetected", (gsrAverage > GSR_STRESS_THRESHOLD));
  alertsJson.set("fallDetected", fallDetected);
  json.set("alerts", alertsJson);

  FirebaseJson statsJson;
  statsJson.set("warningEvents", dailyWarningEvents);
  statsJson.set("vibrationCount", dailyVibrationCount);
  statsJson.set("stressPeaks", dailyStressPeaks);
  json.set("dailyStats", statsJson);

  // Connection & Timestamp Metadata
  json.set("deviceStatus", "Connected");
  json.set("uptimeMs", (int)millis());
  if (isNtpValid()) {
    json.set("timestamp", getEpochTimestampMs());
    json.set("isoTimestamp", getISOTimestamp());
  }

  if (Firebase.RTDB.setJSON(&fbdo, "/OSA_Device/live", &json)) {
    ecgTxCount = 0; // Reset batch after successful upload
    Serial.println("Live data sent to /OSA_Device/live");
  } else {
    Serial.print("Firebase /live error: ");
    Serial.println(fbdo.errorReason());
  }
}

void sendHistoryToFirebase() {
  if (!firebaseReady || !wifiConnected || !Firebase.ready() || !isNtpValid()) return;

  FirebaseJson histJson;
  bool hrValid = (heartRate > 0 && heartRate < 220 && validHeartRate == 1);
  bool spo2Valid = (spo2 > 0 && spo2 <= 100 && validSPO2 == 1);

  histJson.set("timestamp", getEpochTimestampMs());
  histJson.set("isoTimestamp", getISOTimestamp());
  histJson.set("heartRate", hrValid ? (int)heartRate : -1);
  histJson.set("spo2", spo2Valid ? (int)spo2 : -1);
  histJson.set("ecg", ecgValue);
  histJson.set("ecgHeartRate", ecgHeartRate);
  histJson.set("gsr", gsrAverage);
  histJson.set("gsrConductivity", round(gsrConductivity * 100.0) / 100.0);
  histJson.set("accelX", round(accelX * 100.0) / 100.0);
  histJson.set("accelY", round(accelY * 100.0) / 100.0);
  histJson.set("accelZ", round(accelZ * 100.0) / 100.0);
  histJson.set("gyroX", round(gyroX * 100.0) / 100.0);
  histJson.set("gyroY", round(gyroY * 100.0) / 100.0);
  histJson.set("gyroZ", round(gyroZ * 100.0) / 100.0);
  histJson.set("roll", round(roll * 10.0) / 10.0);
  histJson.set("pitch", round(pitch * 10.0) / 10.0);
  histJson.set("sleepPosition", getPositionString(currentPosition));
  histJson.set("dangerousPosition", dangerousPosition);
  histJson.set("fingerDetected", currentIRValue > 50000);

  if (Firebase.RTDB.pushJSON(&fbdo, "/OSA_Device/history", &histJson)) {
    Serial.println("History snapshot pushed to /OSA_Device/history");
  } else {
    Serial.print("Firebase /history error: ");
    Serial.println(fbdo.errorReason());
  }
}

void pushAlertToFirebase(const char* alertType, const char* severity, float value, const char* unit, const char* actionTaken, const char* description) {
  if (!firebaseReady || !wifiConnected || !Firebase.ready() || !isNtpValid()) return;

  FirebaseJson alertJson;
  alertJson.set("type", alertType);
  alertJson.set("severity", severity);
  alertJson.set("value", value);
  alertJson.set("unit", unit);
  alertJson.set("position", getPositionString(currentPosition));
  alertJson.set("actionTaken", actionTaken);
  alertJson.set("description", description);
  alertJson.set("timestamp", getEpochTimestampMs());
  alertJson.set("isoTimestamp", getISOTimestamp());

  if (Firebase.RTDB.pushJSON(&fbdo, "/OSA_Device/alerts", &alertJson)) {
    Serial.println(String("Alert pushed to /OSA_Device/alerts: ") + alertType);
  } else {
    Serial.print("Firebase /alerts error: ");
    Serial.println(fbdo.errorReason());
  }
}

// ========== TIME & POSITION HELPERS ==========
void trackSupineTime() {
  unsigned long currentTime = millis();

  if (currentPosition == SUPINE && !inSupinePosition) {
    supineStartTime = currentTime;
    inSupinePosition = true;
  } else if (currentPosition != SUPINE && inSupinePosition) {
    totalSupineTime += (currentTime - supineStartTime);
    inSupinePosition = false;
  }
}

String getISOTimestamp() {
  time_t epochTime = timeClient.getEpochTime();
  struct tm *ptm = gmtime(&epochTime);

  char isoString[25];
  sprintf(isoString, "%04d-%02d-%02dT%02d:%02d:%02dZ",
          ptm->tm_year + 1900, ptm->tm_mon + 1, ptm->tm_mday,
          ptm->tm_hour, ptm->tm_min, ptm->tm_sec);

  return String(isoString);
}

String getPositionString(Position pos) {
  switch (pos) {
    case RIGHT_LATERAL: return "right_lateral";
    case LEFT_LATERAL:  return "left_lateral";
    case SUPINE:        return "supine";
    case PRONE:         return "prone";
    case FOWLERS:       return "fowlers";
    case SITTING:       return "sitting";
    default:            return "unknown";
  }
}

// ========== SENSOR FUNCTIONS (PRESERVED HARDWARE LOGIC) ==========
void setupSpO2Sensor() {
  byte ledBrightness = 60;
  byte sampleAverage = 4;
  byte ledMode = 2;
  byte sampleRate = 100;
  int pulseWidth = 411;
  int adcRange = 4096;

  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);

  Serial.println("SpO2 calibration starting... Keep finger steady for 30 seconds");

  for (byte i = 0; i < bufferLength; i++) {
    while (particleSensor.available() == false) {
      particleSensor.check();
    }

    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample();

    if (i % 25 == 0) Serial.print(".");
  }

  spo2Initialized = true;
  Serial.println("\nSpO2 calibration complete!");
}

void setupMPU6050() {
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);

  Serial.println("MPU6050 calibrating... Keep still");
  delay(2000);
  mpu.CalibrateAccel(6);
  mpu.CalibrateGyro(6);
  Serial.println("MPU6050 calibration complete!");
}

void readSpO2() {
  if (!spo2Initialized) return;

  Wire.end();
  delay(10);
  Wire.begin(SPO2_SDA, SPO2_SCL);
  delay(10);

  currentIRValue = particleSensor.getIR();

  if (currentIRValue < 50000) {
    spo2 = -1;
    heartRate = -1;
    validSPO2 = 0;
    validHeartRate = 0;
    return;
  }

  if (currentIRValue > 500000) {
    spo2 = -2;
    heartRate = -2;
    validSPO2 = 0;
    validHeartRate = 0;
    return;
  }

  for (byte i = 25; i < 100; i++) {
    redBuffer[i - 25] = redBuffer[i];
    irBuffer[i - 25] = irBuffer[i];
  }

  for (byte i = 75; i < 100; i++) {
    while (particleSensor.available() == false) {
      particleSensor.check();
    }

    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample();
  }

  maxim_heart_rate_and_oxygen_saturation(irBuffer, bufferLength, redBuffer, &spo2, &validSPO2, &heartRate, &validHeartRate);
}

void readMPU6050() {
  Wire.end();
  delay(10);
  Wire.begin(MPU_SDA, MPU_SCL);
  delay(10);

  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  accelX = ax / 16384.0;
  accelY = ay / 16384.0;
  accelZ = az / 16384.0;

  // Convert raw gyroscope readings to deg/s (+/- 250 deg/s full scale -> 131 LSB/(deg/s))
  gyroX = gx / 131.0;
  gyroY = gy / 131.0;
  gyroZ = gz / 131.0;

  roll = atan2(accelY, accelZ) * 180.0 / PI;
  pitch = atan2(-accelX, sqrt(accelY * accelY + accelZ * accelZ)) * 180.0 / PI;

  float accelMag = sqrt(accelX * accelX + accelY * accelY + accelZ * accelZ);
  fallDetected = (accelMag > 2.5 || accelMag < 0.5);
}

void readGSR() {
  long sum = 0;
  for (int i = 0; i < 10; i++) {
    gsrValue = analogRead(GSR_PIN);
    sum += gsrValue;
    delay(1);
  }
  gsrAverage = sum / 10;

  if (512 - gsrAverage != 0) {
    gsrResistance = ((1024.0 + (2.0 * gsrAverage)) / (512.0 - gsrAverage)) * referenceRes;
    if (gsrResistance != 0.0) {
      gsrConductivity = 1.0 / (gsrResistance * 0.001);
    }
  }
}

void readECG() {
  ecgValue = analogRead(ECG_PIN);

  ecgBuffer[ecgBufferIndex] = ecgValue;
  ecgBufferIndex = (ecgBufferIndex + 1) % ECG_BUFFER_SIZE;

  int filteredValue = 0;
  for (int i = 0; i < ECG_BUFFER_SIZE; i++) {
    filteredValue += ecgBuffer[i];
  }
  filteredValue /= ECG_BUFFER_SIZE;

  detectECGHeartbeat(filteredValue);
}

void detectECGHeartbeat(int value) {
  if (value > ecgThreshold && !ecgPeakDetected) {
    ecgPeakDetected = true;
    currentEcgPeakTime = millis();

    if (lastEcgPeakTime > 0) {
      unsigned long timeBetweenBeats = currentEcgPeakTime - lastEcgPeakTime;
      if (timeBetweenBeats > 300 && timeBetweenBeats < 2000) {
        ecgHeartRate = 60000 / timeBetweenBeats;
      }
    }

    lastEcgPeakTime = currentEcgPeakTime;
  } else if (value < ecgThreshold - 50) {
    ecgPeakDetected = false;
  }

  if (millis() - lastEcgPeakTime > 3000) {
    ecgHeartRate = 0;
  }
}

void detectPosition() {
  previousPosition = currentPosition;

  if (roll < 0.0 && pitch < 0.0) {
    currentPosition = FOWLERS;
  } else if (roll >= 45.0 && roll <= 135.0 && pitch < 0) {
    currentPosition = LEFT_LATERAL;
  } else if (roll >= 45.0 && roll <= 135.0 && pitch > 0) {
    currentPosition = RIGHT_LATERAL;
  } else if (accelZ < 0.0) {
    currentPosition = PRONE;
  } else if (accelZ > 0.0 && abs(roll) < 45.0) {
    currentPosition = SUPINE;
  } else if (roll < 0.0 && pitch > 0.0) {
    currentPosition = SITTING;
  } else {
    currentPosition = UNKNOWN;
  }
}

void checkDangerousPosition() {
  unsigned long now = millis();
  dangerousPosition = false;

  if (currentPosition == SUPINE) {
    dangerousPosition = true;
  }

  if (abs(roll) > 150.0 || abs(pitch) > 60.0) {
    dangerousPosition = true;
  }

  if (fallDetected) {
    dangerousPosition = true;
  }

  bool spo2Valid = (spo2 > 0 && spo2 <= 100 && validSPO2 == 1);
  bool lowSpO2Warning = (spo2Valid && spo2 < LOW_SPO2_THRESHOLD);
  bool prolongedSupine = (inSupinePosition && (now - supineStartTime >= PROLONGED_SUPINE_MS));

  if (dangerousPosition && !motorActive) {
    motorActive = true;
    motorStartTime = now;
    dailyVibrationCount++;
    if (VIBRATION_MOTOR_PIN >= 0) {
      digitalWrite(VIBRATION_MOTOR_PIN, HIGH);
    }
    Serial.println("ALERT: Motor ON - Positional alert triggered!");

    if (now - lastPositionAlertMs >= ALERT_COOLDOWN_MS) {
      lastPositionAlertMs = now;
      dailyWarningEvents++;
      pushAlertToFirebase(
        "dangerous_position",
        "warning",
        roll,
        "deg",
        "vibration_motor_triggered",
        "Preliminary positional warning: elevated risk posture detected; positional motor activated."
      );
    }
  }

  if (lowSpO2Warning && (now - lastSpO2AlertMs >= ALERT_COOLDOWN_MS)) {
    lastSpO2AlertMs = now;
    dailyWarningEvents++;
    pushAlertToFirebase(
      "low_spo2",
      spo2 < 88 ? "critical" : "warning",
      (float)spo2,
      "%",
      "monitoring_alert",
      "Preliminary threshold alert: SpO2 dropped below 90%. Not a confirmed diagnosis."
    );
  }

  if (prolongedSupine && (now - lastSupineAlertMs >= ALERT_COOLDOWN_MS)) {
    lastSupineAlertMs = now;
    dailyWarningEvents++;
    pushAlertToFirebase(
      "prolonged_supine",
      "warning",
      (float)getCurrentSupineDurationSec(),
      "s",
      "vibration_motor_triggered",
      "Preliminary positional alert: prolonged supine sleeping posture detected."
    );
  }

  if (fallDetected && (now - lastFallAlertMs >= ALERT_COOLDOWN_MS)) {
    lastFallAlertMs = now;
    dailyWarningEvents++;
    pushAlertToFirebase(
      "fall_detected",
      "critical",
      sqrt(accelX * accelX + accelY * accelY + accelZ * accelZ),
      "g",
      "monitoring_alert",
      "Sudden acceleration spike or free-fall threshold crossed on MPU6050."
    );
  }

  if (gsrAverage > GSR_STRESS_THRESHOLD && (now - lastStressAlertMs >= ALERT_COOLDOWN_MS)) {
    lastStressAlertMs = now;
    dailyStressPeaks++;
    pushAlertToFirebase(
      "elevated_gsr",
      "warning",
      (float)gsrAverage,
      "ADC",
      "monitoring_alert",
      "Preliminary arousal alert: GSR reading exceeded configured threshold."
    );
  }
}

void displayAllData() {
  Serial.println("\n========== HEALTH MONITOR DATA ==========");
  Serial.println("WiFi: " + String(wifiConnected ? "Connected" : "Disconnected") +
                 " | Firebase: " + String(firebaseReady ? "Ready" : "Not Ready"));

  Serial.print("SpO2: ");
  if (spo2 == -1) {
    Serial.print("No finger detected");
  } else if (spo2 == -2) {
    Serial.print("Signal too strong");
  } else if (validSPO2 == 1 && spo2 > 70 && spo2 <= 100) {
    Serial.print(spo2);
    Serial.print("%");
  } else {
    Serial.print("Invalid");
  }

  Serial.print(" | Heart Rate (SpO2): ");
  if (heartRate > 0 && validHeartRate == 1 && heartRate > 50 && heartRate < 200) {
    Serial.print(heartRate);
    Serial.print(" bpm");
  } else {
    Serial.print("Invalid");
  }
  Serial.println();

  Serial.print("Position: ");
  printPositionName(currentPosition);
  Serial.print(" | Roll: ");
  Serial.print(roll, 1);
  Serial.print(" deg | Pitch: ");
  Serial.print(pitch, 1);
  Serial.println(" deg");

  Serial.print("Accel (g): X=");
  Serial.print(accelX, 2);
  Serial.print(" Y=");
  Serial.print(accelY, 2);
  Serial.print(" Z=");
  Serial.print(accelZ, 2);
  Serial.print(" | Gyro (deg/s): X=");
  Serial.print(gyroX, 2);
  Serial.print(" Y=");
  Serial.print(gyroY, 2);
  Serial.print(" Z=");
  Serial.println(gyroZ, 2);

  Serial.print("GSR: ");
  Serial.print(gsrAverage);
  Serial.print(" | Resistance: ");
  Serial.print(gsrResistance, 2);
  Serial.print(" kOhm | Conductivity: ");
  Serial.print(gsrConductivity, 2);
  Serial.println(" uS");

  Serial.print("ECG: ");
  Serial.print(ecgValue);
  Serial.print(" | Heart Rate (ECG): ");
  if (ecgHeartRate > 0) {
    Serial.print(ecgHeartRate);
    Serial.print(" bpm");
  } else {
    Serial.print("Calculating...");
  }
  Serial.println();

  Serial.print("Daily Stats - Warnings: ");
  Serial.print(dailyWarningEvents);
  Serial.print(" | Vibrations: ");
  Serial.print(dailyVibrationCount);
  Serial.print(" | Stress Peaks: ");
  Serial.print(dailyStressPeaks);
  Serial.print(" | Supine Time: ");
  Serial.print((int)(totalSupineTime / 60000));
  Serial.println(" min");

  if (fallDetected) Serial.println("WARNING: FALL DETECTED!");
  if (dangerousPosition) Serial.println("WARNING: DANGEROUS POSITION!");
  if (motorActive) Serial.println("MOTOR ACTIVE - ALERTING PATIENT");

  Serial.println("==========================================");
}

void printPositionName(Position pos) {
  switch (pos) {
    case RIGHT_LATERAL: Serial.print("Right Lateral"); break;
    case LEFT_LATERAL:  Serial.print("Left Lateral"); break;
    case SUPINE:        Serial.print("Supine"); break;
    case PRONE:         Serial.print("Prone"); break;
    case FOWLERS:       Serial.print("Fowlers"); break;
    case SITTING:       Serial.print("Sitting"); break;
    default:            Serial.print("Unknown"); break;
  }
}
