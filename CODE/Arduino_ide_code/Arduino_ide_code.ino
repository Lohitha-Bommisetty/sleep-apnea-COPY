#include <Wire.h>
#include <MPU6050.h>
#include <MAX30105.h>
#include <heartRate.h>

// Sensor pins
#define AD8232_OUTPUT 34
#define GSR_PIN 33
#define VIBRATION_MOTOR 25  // PWM pin for vibration motor

// Sensor objects
MPU6050 mpu;
MAX30105 particleSensor;

// Variables for heart rate calculation
const byte RATE_ARRAY = 4;
long rateArray[RATE_ARRAY];
byte rateArrayIndex = 0;
long lastBeat = 0;

// Variables for data storage
float heartRate = 0;
int spo2 = 0;
float temperature = 0;
int gsrValue = 0;
float gsrVoltage = 0;

// Variables for sleep position monitoring
float pitch = 0, roll = 0, yaw = 0;
bool dangerousPosition = false;
bool motorActive = false;
unsigned long motorStartTime = 0;
const float DANGER_ANGLE_THRESHOLD = 45.0;  // Degrees - adjust based on medical requirements
const unsigned long MOTOR_DURATION = 3000;  // 3 seconds vibration
const unsigned long POSITION_CHECK_INTERVAL = 5000; // Check position every 5 seconds
unsigned long lastPositionCheck = 0;

// Sleep apnea dangerous positions (customizable)
bool checkSupinePosition = true;    // Back sleeping
bool checkSideAngle = true;         // Extreme side angles
float maxSafeRoll = 30.0;          // Maximum safe roll angle
float maxSafePitch = 20.0;         // Maximum safe pitch angle

// Timing variables
unsigned long lastSensorRead = 0;
unsigned long lastDisplayUpdate = 0;
const unsigned long SENSOR_INTERVAL = 100; // Read sensors every 100ms
const unsigned long DISPLAY_INTERVAL = 2000; // Display data every 2 seconds

// Placeholder variables
bool fallDetected = false;
float accelMagnitude = 0.0;

void setup() {
  Serial.begin(115200);
  Serial.println("Sleep Apnea Healthcare Monitoring System Starting...");

  // Initialize I2C
  Wire.begin();

  // Initialize vibration motor pin
  pinMode(VIBRATION_MOTOR, OUTPUT);
  digitalWrite(VIBRATION_MOTOR, LOW);

  // Initialize MPU6050
  Serial.print("Initializing MPU6050...");
  mpu.initialize();
  if (mpu.testConnection()) {
    Serial.println("MPU6050 connection successful");
    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);

    // Calibrate MPU6050 (simple offset)
    Serial.println("Calibrating MPU6050... Please keep sensor still");
    delay(2000);
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    Serial.println("MPU6050 calibration complete");
  } 
  else {
    Serial.println("MPU6050 connection failed");
  }

  // Initialize MAX30102
  Serial.print("Initializing MAX30102...");
  if (particleSensor.begin() == false) {
    Serial.println("MAX30102 was not found. Please check wiring/power.");
  }
  else {
    Serial.println("MAX30102 connection successful");
    particleSensor.setup();
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeGreen(0);
  }

  Serial.println("System initialized successfully!");
  Serial.println("Sleep Position Monitoring Active");
  Serial.println("Dangerous Position Thresholds:");
  Serial.println("- Max Safe Roll: " + String(maxSafeRoll) + "°");
  Serial.println("- Max Safe Pitch: " + String(maxSafePitch) + "°");
  Serial.println("===========================================");
  delay(1000);
}

void loop() {
  unsigned long currentTime = millis();

  // Read sensors at specified interval
  if (currentTime - lastSensorRead >= SENSOR_INTERVAL) {
    readAllSensors();
    lastSensorRead = currentTime;
  }

  // Check sleep position more frequently for safety
  if (currentTime - lastPositionCheck >= POSITION_CHECK_INTERVAL) {
    checkSleepPosition();
    lastPositionCheck = currentTime;
  }

  // Handle vibration motor
  handleVibrationMotor();

  // Display data at specified interval
  if (currentTime - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    displaySensorData();
    checkHealthStatus();
    lastDisplayUpdate = currentTime;
  }
}

void readAllSensors() {
  // Read AD8232 ECG
  readECG();

  // Read GSR
  readGSR();

  // Read MPU6050
  readMPU6050();

  // Read MAX30102
  readMAX30102();
}

void readECG() {
  // Read ECG value directly (no lead-off detection)
  int ecgValue = analogRead(AD8232_OUTPUT);
  float ecgVoltage = ecgValue * (3.3 / 4095.0);

  // Placeholder for heart rate calculation from ECG (use MAX30102 for now)
}

void readGSR() {
  gsrValue = analogRead(GSR_PIN);
  gsrVoltage = gsrValue * (3.3 / 4095.0); // Convert to voltage
}

void readMPU6050() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Convert to g values
  float accelX = ax / 16384.0;
  float accelY = ay / 16384.0;
  float accelZ = az / 16384.0;

  // Calculate acceleration magnitude
  accelMagnitude = sqrt(accelX*accelX + accelY*accelY + accelZ*accelZ);

  // Calculate orientation angles (pitch, roll, yaw)
  pitch = atan2(accelY, sqrt(accelX * accelX + accelZ * accelZ)) * 180.0 / PI;
  roll = atan2(-accelX, accelZ) * 180.0 / PI;

  // Yaw calculation requires gyroscope integration (simplified here)
  float gyroZ = gz / 131.0; // Convert to degrees per second
  yaw += gyroZ * (SENSOR_INTERVAL / 1000.0); // Simple integration

  // Keep yaw in -180 to 180 range
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;

  // Placeholder for fall detection logic - set to false
  fallDetected = false;
}

void readMAX30102() {
  long irValue = particleSensor.getIR();

  if (checkForBeat(irValue)) {
    // Calculate time between beats
    long delta = millis() - lastBeat;
    lastBeat = millis();
    // Store valid heart rate in array
    if (delta > 300 && delta < 3000) { // Valid heart rate range
      rateArray[rateArrayIndex++] = (60 / (delta / 1000.0));
      rateArrayIndex %= RATE_ARRAY;

      // Calculate average heart rate
      long total = 0;
      for (byte i = 0; i < RATE_ARRAY; i++) {
        total += rateArray[i];
      }
      heartRate = total / RATE_ARRAY;
    }
  }

  // Read temperature
  temperature = particleSensor.readTemperature();

  // SpO2 calculation (simplified - you may need more sophisticated algorithm)
  long redValue = particleSensor.getRed();
  if (irValue > 50000 && redValue > 50000) {
    float ratio = (float)redValue / (float)irValue;
    spo2 = 110 - 25 * ratio; // Simplified SpO2 calculation
    if (spo2 > 100) spo2 = 100;
    if (spo2 < 70) spo2 = 0; // Invalid reading
  }
}

void checkSleepPosition() {
  dangerousPosition = false;
  String positionDescription = "";

  // Check for supine position (lying on back) - dangerous for sleep apnea
  if (checkSupinePosition && abs(pitch) < 15 && abs(roll) < 15) {
    dangerousPosition = true;
    positionDescription = "SUPINE (Back sleeping) - High risk for sleep apnea";
  }
  // Check for extreme side angles
  else if (checkSideAngle && (abs(roll) > maxSafeRoll || abs(pitch) > maxSafePitch)) {
    dangerousPosition = true;
    positionDescription = "EXTREME ANGLE - Potentially dangerous sleeping position";
  }
  // Determine current position
  else if (abs(roll) > 45) {
    positionDescription = roll > 0 ? "RIGHT SIDE" : "LEFT SIDE";
  }
  else if (pitch > 30) {
    positionDescription = "FACE DOWN";
  }
  else if (pitch < -30) {
    positionDescription = "FACE UP";
  }
  else {
    positionDescription = "STABLE POSITION";
  }

  // Activate vibration motor if dangerous position detected
  if (dangerousPosition && !motorActive) {
    activateVibrationMotor();
    Serial.println("🚨 DANGEROUS SLEEPING POSITION DETECTED!");
    Serial.println("Position: " + positionDescription);
    Serial.println("Activating vibration motor to adjust position...");
  }

  // Log position status
  Serial.println("=== SLEEP POSITION STATUS ===");
  Serial.println("Current Position: " + positionDescription);
  Serial.print("Pitch: "); Serial.print(pitch, 1); Serial.println("°");
  Serial.print("Roll: "); Serial.print(roll, 1); Serial.println("°");
  Serial.print("Yaw: "); Serial.print(yaw, 1); Serial.println("°");
  Serial.println("Status: " + String(dangerousPosition ? "⚠ DANGEROUS" : "✅ SAFE"));
  Serial.println("============================");
}

void activateVibrationMotor() {
  motorActive = true;
  motorStartTime = millis();
  digitalWrite(VIBRATION_MOTOR, HIGH);
  Serial.println("🔄 Vibration motor activated");
}

void handleVibrationMotor() {
  if (motorActive && (millis() - motorStartTime >= MOTOR_DURATION)) {
    // Turn off motor after duration
    digitalWrite(VIBRATION_MOTOR, LOW);
    motorActive = false;
    Serial.println("🔄 Vibration motor deactivated");
  }
}

void displaySensorData() {
  Serial.println("=== HEALTHCARE MONITORING DATA ===");
  Serial.print("Timestamp: ");
  Serial.println(millis());

  // Heart Rate and SpO2
  Serial.print("Heart Rate: ");
  if (heartRate > 0) {
    Serial.print(heartRate, 1);
    Serial.println(" BPM");
  } else {
    Serial.println("No reading");
  }

  Serial.print("SpO2: ");
  if (spo2 > 0) {
    Serial.print(spo2);
    Serial.println("%");
  } else {
    Serial.println("No reading");
  }

  Serial.print("Body Temperature: ");
  Serial.print(temperature, 2);
  Serial.println("°C");

  // GSR Data
  Serial.print("GSR Value: ");
  Serial.print(gsrValue);
  Serial.print(" (");
  Serial.print(gsrVoltage, 3);
  Serial.println("V)");

  // Motion Data
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  Serial.print("Acceleration (g): X=");
  Serial.print(ax / 16384.0, 2);
  Serial.print(", Y=");
  Serial.print(ay / 16384.0, 2);
  Serial.print(", Z=");
  Serial.println(az / 16384.0, 2);

  Serial.print("Gyroscope (°/s): X=");
  Serial.print(gx / 131.0, 2);
  Serial.print(", Y=");
  Serial.print(gy / 131.0, 2);
  Serial.print(", Z=");
  Serial.println(gz / 131.0, 2);

  Serial.print("Acceleration Magnitude: ");
  Serial.print(accelMagnitude, 2);
  Serial.println("g");

  if (fallDetected) {
    Serial.println("⚠  FALL DETECTED!");
  }

  Serial.println("=====================================");
}

void checkHealthStatus() {
  Serial.println("=== SLEEP APNEA HEALTH ANALYSIS ===");

  // Heart Rate Analysis (sleep-specific ranges)
  if (heartRate > 0) {
    if (heartRate < 50) {
      Serial.println("⚠  Bradycardia during sleep - Very low heart rate");
    } else if (heartRate > 80) {
      Serial.println("⚠  Elevated heart rate during sleep - Possible apnea episode");
    } else {
      Serial.println("✅ Sleep heart rate normal");
    }
  }

  // SpO2 Analysis (critical for sleep apnea)
  if (spo2 > 0) {
    if (spo2 < 88) {
      Serial.println("🚨 CRITICAL: Severe oxygen desaturation - SLEEP APNEA EVENT!");
    } else if (spo2 < 92) {
      Serial.println("⚠  Moderate oxygen desaturation - Possible apnea");
    } else if (spo2 < 95) {
      Serial.println("⚠  Mild oxygen desaturation");
    } else {
      Serial.println("✅ Blood oxygen level normal");
    }
  }

  // Temperature Analysis
  if (temperature > 37.5) {
    Serial.println("⚠  Fever detected - may affect sleep quality");
  } else if (temperature < 36.0) {
    Serial.println("⚠  Low body temperature during sleep");
  } else {
    Serial.println("✅ Body temperature normal");
  }

  // GSR Analysis (sleep arousal/stress)
  if (gsrVoltage > 2.0) {
    Serial.println("⚠  High arousal/stress during sleep - Possible apnea awakening");
  } else if (gsrVoltage < 0.3) {
    Serial.println("✅ Deep, relaxed sleep state");
  } else {
    Serial.println("✅ Normal sleep stress level");
  }

  // Position-based sleep apnea risk
  if (dangerousPosition) {
    Serial.println("🚨 HIGH RISK: Current position increases sleep apnea risk");
    Serial.println("   Recommendation: Change to side sleeping position");
  } else {
    Serial.println("✅ Sleep position is safe for apnea prevention");
  }

  // Combined risk assessment
  int riskFactors = 0;
  if (spo2 > 0 && spo2 < 92) riskFactors++;
  if (heartRate > 80) riskFactors++;
  if (dangerousPosition) riskFactors++;
  if (gsrVoltage > 2.0) riskFactors++;

  Serial.print("Sleep Apnea Risk Level: ");
  if (riskFactors >= 3) {
    Serial.println("🚨 HIGH RISK - Multiple indicators present");
  } else if (riskFactors >= 2) {
    Serial.println("⚠  MODERATE RISK - Monitor closely");
  } else if (riskFactors == 1) {
    Serial.println("⚠  LOW RISK - Single indicator");
  } else {
    Serial.println("✅ MINIMAL RISK - All parameters normal");
  }

  Serial.println("==================================");
}
