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

// ========== FIREBASE CONFIG ==========
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define API_KEY "YOUR_FIREBASE_API_KEY"
#define DATABASE_URL "YOUR_FIREBASE_DATABASE_URL" // https://your-project.firebaseio.com/
#define USER_EMAIL "YOUR_USER_EMAIL"
#define USER_PASSWORD "YOUR_USER_PASSWORD"

// Firebase objects
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// Time sync
WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 0, 60000); // UTC time

// User data
String userId = "";
String patientPath = "";

// ========== PIN DEFINITIONS ==========
// SpO2 Sensor - Custom I2C pins
#define SPO2_SDA 18
#define SPO2_SCL 19

// MPU6050 - Standard I2C pins
#define MPU_SDA 21
#define MPU_SCL 22

// Analog sensors
#define GSR_PIN 34    // GSR sensor
#define ECG_PIN 32    // ECG sensor

// ========== SENSOR OBJECTS ==========
MAX30105 particleSensor;
MPU6050 mpu;

// ========== SPO2 VARIABLES ==========
#define MAX_BRIGHTNESS 255
#define SPO2_BUFFER_LENGTH 100
uint32_t irBuffer[SPO2_BUFFER_LENGTH];
uint32_t redBuffer[SPO2_BUFFER_LENGTH];
int32_t bufferLength = SPO2_BUFFER_LENGTH;
int32_t spo2;
int8_t validSPO2;
int32_t heartRate;
int8_t validHeartRate;
bool spo2Initialized = false;

// ========== MPU6050 VARIABLES ==========
int16_t ax, ay, az, gx, gy, gz;
float accelX, accelY, accelZ;
float pitch = 0, roll = 0;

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
int gsrValue;
float gsrResistance;
float gsrConductivity;
int gsrAverage;
float referenceRes = 100; // Reference resistor in kilo-ohms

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

// ========== TIMING VARIABLES ==========
unsigned long lastSpo2Read = 0;
unsigned long lastMpuRead = 0;
unsigned long lastGsrRead = 0;
unsigned long lastEcgRead = 0;
unsigned long lastPositionCheck = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastFirebaseUpdate = 0;
unsigned long lastLogUpdate = 0;

// Intervals (in milliseconds)
const unsigned long SPO2_INTERVAL = 1000;
const unsigned long MPU_INTERVAL = 100;
const unsigned long GSR_INTERVAL = 1000;
const unsigned long ECG_INTERVAL = 2; // 500Hz sampling
const unsigned long POSITION_CHECK_INTERVAL = 2000;
const unsigned long DISPLAY_INTERVAL = 3000;
const unsigned long MOTOR_DURATION = 3000;
const unsigned long FIREBASE_UPDATE_INTERVAL = 5000; // Send to Firebase every 5 seconds
const unsigned long LOG_UPDATE_INTERVAL = 60000; // Log events every minute

// ========== FIREBASE & LOGGING VARIABLES ==========
bool firebaseReady = false;
bool wifiConnected = false;

// Daily tracking variables
int dailyApneaEvents = 0;
int dailyVibrationCount = 0;
int dailyStressPeaks = 0;
unsigned long supineStartTime = 0;
unsigned long totalSupineTime = 0;
bool inSupinePosition = false;

// Running averages for daily summary
float heartRateSum = 0;
float spo2Sum = 0;
int validReadingsCount = 0;

void setup() {
  Serial.begin(115200);
  Serial.println("=== Integrated Health Monitor with Firebase Starting ===");
  
  // Initialize WiFi
  initWiFi();
  
  // Initialize Firebase
  initFirebase();
  
  // Initialize NTP
  timeClient.begin();
  
  // Initialize MPU6050 FIRST with standard I2C pins
  Serial.print("Initializing MPU6050... ");
  Wire.begin(MPU_SDA, MPU_SCL);
  delay(100); // Give I2C time to initialize
  
  mpu.initialize();
  delay(100);
  
  if (mpu.testConnection()) {
    Serial.println("OK");
    setupMPU6050();
  } else {
    Serial.println("FAILED");
  }
  
  // Now initialize SpO2 sensor with custom I2C
  Serial.print("Initializing SpO2 sensor... ");
  Wire.end(); // End current I2C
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
  
  // Initialize ECG buffer
  for(int i = 0; i < ECG_BUFFER_SIZE; i++) {
    ecgBuffer[i] = 0;
  }
  
  Serial.println("=== All sensors initialized ===");
  Serial.println("Starting measurements in 3 seconds...");
  delay(3000);
}

void loop() {
  unsigned long currentTime = millis();
  
  // Check WiFi connection
  if (WiFi.status() != WL_CONNECTED) {
    wifiConnected = false;
    Serial.println("WiFi disconnected, attempting reconnection...");
    initWiFi();
  } else {
    wifiConnected = true;
  }
  
  // Update time
  timeClient.update();
  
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
  
  // Read ECG sensor
  if (currentTime - lastEcgRead >= ECG_INTERVAL) {
    readECG();
    lastEcgRead = currentTime;
  }
  
  // Check position and safety
  if (currentTime - lastPositionCheck >= POSITION_CHECK_INTERVAL) {
    detectPosition();
    checkDangerousPosition();
    trackSupineTime();
    lastPositionCheck = currentTime;
  }
  
  // Display all data
  if (currentTime - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    displayAllData();
    lastDisplayUpdate = currentTime;
  }
  
  // Send data to Firebase
  if (firebaseReady && wifiConnected && (currentTime - lastFirebaseUpdate >= FIREBASE_UPDATE_INTERVAL)) {
    sendRealtimeDataToFirebase();
    lastFirebaseUpdate = currentTime;
  }
  
  // Update daily logs
  if (firebaseReady && wifiConnected && (currentTime - lastLogUpdate >= LOG_UPDATE_INTERVAL)) {
    updateDailySummary();
    lastLogUpdate = currentTime;
  }
  
  // Handle motor
  if (motorActive && (currentTime - motorStartTime >= MOTOR_DURATION)) {
    motorActive = false;
    Serial.println("Motor OFF");
  }
  
  delay(1);
}

void initWiFi() {
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.print("Connected with IP: ");
    Serial.println(WiFi.localIP());
    wifiConnected = true;
  } else {
    Serial.println();
    Serial.println("WiFi connection failed!");
    wifiConnected = false;
  }
}

void initFirebase() {
  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  
  auth.user.email = USER_EMAIL;
  auth.user.password = USER_PASSWORD;
  
  config.token_status_callback = tokenStatusCallback;
  
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
}

void tokenStatusCallback(TokenInfo info) {
  if (info.status == token_status_ready) {
    Serial.println("Firebase authentication successful!");
    firebaseReady = true;
    userId = auth.token.uid.c_str();
    patientPath = "/patients/" + userId;
    Serial.println("User ID: " + userId);
  } else {
    Serial.println("Firebase authentication failed!");
    firebaseReady = false;
  }
}

void sendRealtimeDataToFirebase() {
  if (!firebaseReady || !wifiConnected) return;
  
  FirebaseJson json;
  
  // Basic sensor data
  json.set("spo2", (spo2 > 0 && spo2 <= 100 && validSPO2 == 1) ? spo2 : -1);
  json.set("heartRate", (heartRate > 0 && heartRate < 200 && validHeartRate == 1) ? heartRate : -1);
  json.set("ecg", ecgValue);
  json.set("gsr", gsrAverage);
  json.set("irValue", particleSensor.getIR());
  json.set("fingerDetected", particleSensor.getIR() > 50000);
  
  // Position data
  FirebaseJson positionJson;
  positionJson.set("status", getPositionString(currentPosition));
  positionJson.set("roll", round(roll * 10) / 10.0);
  positionJson.set("pitch", round(pitch * 10) / 10.0);
  positionJson.set("yaw", 0.0); // Not calculated in current code
  
  FirebaseJson coordsJson;
  coordsJson.set("x", round(accelX * 10) / 10.0);
  coordsJson.set("y", round(accelY * 10) / 10.0);
  coordsJson.set("z", round(accelZ * 10) / 10.0);
  positionJson.set("coordinates", coordsJson);
  
  json.set("position", positionJson);
  
  // Alerts
  FirebaseJson alertsJson;
  alertsJson.set("dangerousPosition", dangerousPosition);
  alertsJson.set("vibrationMotor", motorActive);
  alertsJson.set("apneaEvent", (currentPosition == SUPINE && spo2 > 0 && spo2 < 90));
  alertsJson.set("lowSpO2", (spo2 > 0 && spo2 < 88));
  alertsJson.set("stressDetected", (gsrAverage > 600));
  json.set("alerts", alertsJson);
  
  // Timestamp
  json.set("timestamp", getISOTimestamp());
  
  String path = patientPath + "/realtime_data";
  
  if (Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json)) {
    Serial.println("Realtime data sent to Firebase successfully");
    
    // Update running averages
    if (heartRate > 0 && heartRate < 200 && validHeartRate == 1) {
      heartRateSum += heartRate;
    }
    if (spo2 > 0 && spo2 <= 100 && validSPO2 == 1) {
      spo2Sum += spo2;
    }
    if ((heartRate > 0 && validHeartRate == 1) || (spo2 > 0 && validSPO2 == 1)) {
      validReadingsCount++;
    }
    
  } else {
    Serial.println("Failed to send realtime data to Firebase");
    Serial.println(fbdo.errorReason());
  }
}

void logEventToFirebase(String eventType, FirebaseJson eventData) {
  if (!firebaseReady || !wifiConnected) return;
  
  String currentDate = getCurrentDate();
  String currentTime = getCurrentTime();
  
  eventData.set("time", currentTime);
  eventData.set("type", eventType);
  
  String logPath = patientPath + "/logs/" + currentDate + "/events";
  
  if (Firebase.RTDB.pushJSON(&fbdo, logPath.c_str(), &eventData)) {
    Serial.println("Event logged to Firebase: " + eventType);
  } else {
    Serial.println("Failed to log event to Firebase");
    Serial.println(fbdo.errorReason());
  }
}

void updateDailySummary() {
  if (!firebaseReady || !wifiConnected) return;
  
  String currentDate = getCurrentDate();
  String summaryPath = patientPath + "/logs/" + currentDate + "/summary";
  
  FirebaseJson summaryJson;
  summaryJson.set("apneaEvents", dailyApneaEvents);
  summaryJson.set("vibrationCount", dailyVibrationCount);
  summaryJson.set("stressPeaks", dailyStressPeaks);
  summaryJson.set("supineDurationMinutes", (int)(totalSupineTime / 60000));
  
  if (validReadingsCount > 0) {
    summaryJson.set("avgHeartRate", (int)(heartRateSum / validReadingsCount));
    summaryJson.set("avgSpO2", (int)(spo2Sum / validReadingsCount));
  } else {
    summaryJson.set("avgHeartRate", -1);
    summaryJson.set("avgSpO2", -1);
  }
  
  if (Firebase.RTDB.setJSON(&fbdo, summaryPath.c_str(), &summaryJson)) {
    Serial.println("Daily summary updated");
  } else {
    Serial.println("Failed to update daily summary");
  }
}

void trackSupineTime() {
  unsigned long currentTime = millis();
  
  if (currentPosition == SUPINE && !inSupinePosition) {
    // Started supine position
    supineStartTime = currentTime;
    inSupinePosition = true;
  } else if (currentPosition != SUPINE && inSupinePosition) {
    // Ended supine position
    totalSupineTime += (currentTime - supineStartTime);
    inSupinePosition = false;
  }
}

String getCurrentDate() {
  time_t epochTime = timeClient.getEpochTime();
  struct tm *ptm = gmtime(&epochTime);
  
  char dateString[11];
  sprintf(dateString, "%04d-%02d-%02d", 
          ptm->tm_year + 1900, ptm->tm_mon + 1, ptm->tm_mday);
  
  return String(dateString);
}

String getCurrentTime() {
  time_t epochTime = timeClient.getEpochTime();
  struct tm *ptm = gmtime(&epochTime);
  
  char timeString[9];
  sprintf(timeString, "%02d:%02d:%02d", 
          ptm->tm_hour, ptm->tm_min, ptm->tm_sec);
  
  return String(timeString);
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
    case LEFT_LATERAL: return "left_lateral";
    case SUPINE: return "supine";
    case PRONE: return "prone";
    case FOWLERS: return "fowlers";
    case SITTING: return "sitting";
    default: return "unknown";
  }
}

// ========== SENSOR FUNCTIONS (UNCHANGED) ==========
void setupSpO2Sensor() {
  byte ledBrightness = 60;
  byte sampleAverage = 4;
  byte ledMode = 2;
  byte sampleRate = 100;
  int pulseWidth = 411;
  int adcRange = 4096;
  
  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
  
  Serial.println("SpO2 calibration starting... Keep finger steady for 30 seconds");
  
  // Pre-populate buffer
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
  
  // Switch to SpO2 I2C pins
  Wire.end();
  delay(10);
  Wire.begin(SPO2_SDA, SPO2_SCL);
  delay(10);
  
  uint32_t currentIR = particleSensor.getIR();
  
  if (currentIR < 50000) {
    spo2 = -1; // Invalid reading
    heartRate = -1;
    return;
  }
  
  if (currentIR > 500000) {
    spo2 = -2; // Signal too strong
    heartRate = -2;
    return;
  }
  
  // Shift buffer data
  for (byte i = 25; i < 100; i++) {
    redBuffer[i - 25] = redBuffer[i];
    irBuffer[i - 25] = irBuffer[i];
  }
  
  // Take new samples
  for (byte i = 75; i < 100; i++) {
    while (particleSensor.available() == false) {
      particleSensor.check();
    }
    
    redBuffer[i] = particleSensor.getRed();
    irBuffer[i] = particleSensor.getIR();
    particleSensor.nextSample();
  }
  
  // Calculate SpO2 and heart rate
  maxim_heart_rate_and_oxygen_saturation(irBuffer, bufferLength, redBuffer, &spo2, &validSPO2, &heartRate, &validHeartRate);
}

void readMPU6050() {
  // Switch to MPU I2C pins
  Wire.end();
  delay(10);
  Wire.begin(MPU_SDA, MPU_SCL);
  delay(10);
  
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  
  accelX = ax / 16384.0;
  accelY = ay / 16384.0;
  accelZ = az / 16384.0;
  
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
  
  gsrResistance = ((1024 + (2 * gsrAverage)) / (512 - gsrAverage)) * referenceRes;
  gsrConductivity = 1 / (gsrResistance * 0.001);
}

void readECG() {
  ecgValue = analogRead(ECG_PIN);
  
  ecgBuffer[ecgBufferIndex] = ecgValue;
  ecgBufferIndex = (ecgBufferIndex + 1) % ECG_BUFFER_SIZE;
  
  // Simple moving average filter
  int filteredValue = 0;
  for(int i = 0; i < ECG_BUFFER_SIZE; i++) {
    filteredValue += ecgBuffer[i];
  }
  filteredValue /= ECG_BUFFER_SIZE;
  
  // Peak detection for heart rate
  detectECGHeartbeat(filteredValue);
}

void detectECGHeartbeat(int value) {
  if(value > ecgThreshold && !ecgPeakDetected) {
    ecgPeakDetected = true;
    currentEcgPeakTime = millis();
    
    if(lastEcgPeakTime > 0) {
      unsigned long timeBetweenBeats = currentEcgPeakTime - lastEcgPeakTime;
      if(timeBetweenBeats > 300 && timeBetweenBeats < 2000) {
        ecgHeartRate = 60000 / timeBetweenBeats;
      }
    }
    
    lastEcgPeakTime = currentEcgPeakTime;
  } 
  else if(value < ecgThreshold - 50) {
    ecgPeakDetected = false;
  }
  
  if(millis() - lastEcgPeakTime > 3000) {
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
  bool previousDangerousState = dangerousPosition;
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
  
  // Check for apnea event (supine position + low SpO2)
  bool apneaEvent = (currentPosition == SUPINE && spo2 > 0 && spo2 < 90);
  
  if (dangerousPosition && !motorActive) {
    motorActive = true;
    motorStartTime = millis();
    dailyVibrationCount++;
    Serial.println("ALERT: Motor ON - Dangerous position detected!");
    
    // Log the event to Firebase
    if (firebaseReady && wifiConnected) {
      FirebaseJson eventData;
      eventData.set("position", getPositionString(currentPosition));
      eventData.set("actionTaken", "vibrationMotorTriggered");
      
      if (apneaEvent) {
        eventData.set("spo2", spo2);
        dailyApneaEvents++;
        logEventToFirebase("apneaEvent", eventData);
      } else {
        logEventToFirebase("dangerousPosition", eventData);
      }
    }
  }
  
  // Check for stress detection
  if (gsrAverage > 600 && firebaseReady && wifiConnected) {
    FirebaseJson eventData;
    eventData.set("gsr", gsrAverage);
    dailyStressPeaks++;
    logEventToFirebase("stressDetected", eventData);
  }
}

void displayAllData() {
  Serial.println("\n========== HEALTH MONITOR DATA ==========");
  Serial.println("WiFi: " + String(wifiConnected ? "Connected" : "Disconnected") + 
                 " | Firebase: " + String(firebaseReady ? "Ready" : "Not Ready"));
  
  // SpO2 and Heart Rate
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
  
  // Position and Movement
  Serial.print("Position: ");
  printPositionName(currentPosition);
  Serial.print(" | Roll: ");
  Serial.print(roll, 1);
  Serial.print("° | Pitch: ");
  Serial.print(pitch, 1);
  Serial.println("°");
  
  // GSR
  Serial.print("GSR: ");
  Serial.print(gsrAverage);
  Serial.print(" | Resistance: ");
  Serial.print(gsrResistance, 2);
  Serial.print(" kΩ | Conductivity: ");
  Serial.print(gsrConductivity, 2);
  Serial.println(" µS");
  
  // ECG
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
  
  // Daily stats
  Serial.print("Daily Stats - Apnea Events: ");
  Serial.print(dailyApneaEvents);
  Serial.print(" | Vibrations: ");
  Serial.print(dailyVibrationCount);
  Serial.print(" | Stress Peaks: ");
  Serial.print(dailyStressPeaks);
  Serial.print(" | Supine Time: ");
  Serial.print((int)(totalSupineTime / 60000));
  Serial.println(" min");
  
  // Alerts
  if (fallDetected) Serial.println("⚠ FALL DETECTED!");
  if (dangerousPosition) Serial.println("⚠ DANGEROUS POSITION!");
  if (motorActive) Serial.println("🔔 MOTOR ACTIVE - ALERTING PATIENT");
  
  // Position guidance
  switch (currentPosition) {
    case RIGHT_LATERAL:
    case LEFT_LATERAL:
      Serial.println("✅ GOOD: Lateral position reduces sleep apnea risk");
      break;
    case SUPINE:
      Serial.println("⚠ CAUTION: Supine position may increase apnea episodes");
      break;
    case PRONE:
      Serial.println("ℹ INFO: Prone position detected");
      break;
    case FOWLERS:
      Serial.println("ℹ INFO: Fowler's/Sitting position detected");
      break;
    case UNKNOWN:
      Serial.println("❓ Position unclear - check sensor placement");
      break;
  }
  
  Serial.println("==========================================");
}

void printPositionName(Position pos) {
  switch (pos) {
    case RIGHT_LATERAL: Serial.print("Right Lateral"); break;
    case LEFT_LATERAL: Serial.print("Left Lateral"); break;
    case SUPINE: Serial.print("Supine"); break;
    case PRONE: Serial.print("Prone"); break;
    case FOWLERS: Serial.print("Fowlers"); break;
    case SITTING: Serial.print("Sitting"); break;
    default: Serial.print("Unknown"); break;
  }
}
