#include <Wire.h>
#include <VL53L0X.h>
#include <MPU6050.h>

// --- 1. Move Struct Definition to the TOP ---
struct KalmanVars {
  float varProcess = 0.8; 
  float varSensor = 2.0;
  float lastEstimate = 0; 
  float errorEstimate = 1.0;
};

// --- Pin Definitions ---
const int enA = 25; const int in1 = 16; const int in2 = 17; // Exhaust
const int enB = 26; const int in3 = 19; const int in4 = 18; // Inlet
const int inputPin = 33;  // Pressure 1 (Input)
const int springPin = 32; // Pressure 2 (Spring)

// --- Objects ---
VL53L0X sensor;
MPU6050 imu(0x68);

// --- Control Variables ---
float targetHeight = 0.0;
float currentHeight = 0.0;
const float tolerance = 20.0;

// --- Kalman Instances ---
KalmanVars inputK, springK;

// --- Kalman Filter for Height (Simple Version) ---
float QH = 0.5, RH = 2.0, PH = 1.0, XH = 0.0;
float kalmanHeight(float measurement) {
  PH = PH + QH;
  float K = PH / (PH + RH);
  XH = XH + K * (measurement - XH);
  PH = (1 - K) * PH;
  return XH;
}

// --- Function that was causing the error ---
float applyKalman(float measurement, KalmanVars &k) {
  float kalmanGain = k.errorEstimate / (k.errorEstimate + k.varSensor);
  float currentEstimate = k.lastEstimate + kalmanGain * (measurement - k.lastEstimate);
  k.errorEstimate = (1.0 - kalmanGain) * k.errorEstimate + fabs(k.lastEstimate - currentEstimate) * k.varProcess;
  k.lastEstimate = currentEstimate;
  return currentEstimate;
}

// --- Timing ---
unsigned long lastLoopTime = 0;
const unsigned long LOOP_INTERVAL = 50; 

// Valve Control Prototypes
void openExhaust(); void stopExhaust(); void openInlet(); void stopInlet();

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000);

  pinMode(enA, OUTPUT); pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(enB, OUTPUT); pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);
  analogReadResolution(12);

  // Initialize Sensors
  if (!sensor.init()) { Serial.println("ToF Failed"); while (1); }
  sensor.setTimeout(500);
  sensor.startContinuous();
  
  imu.initialize();
  if (!imu.testConnection()) { Serial.println("IMU Failed"); while (1); }
  
  // Header
  Serial.println("TIMESTAMP_MS,TARGET,CURRENT_H,STATUS,P_INPUT,P_SPRING,AX,AY,AZ,GX,GY,GZ");
}

void loop() {
  // 1. Handle Serial Input
  if (Serial.available() > 0) {
    float newTarget = Serial.parseFloat();
    if (newTarget >= 0) targetHeight = newTarget;
    while(Serial.available() > 0) Serial.read(); 
  }

  if (millis() - lastLoopTime >= LOOP_INTERVAL) {
    lastLoopTime = millis();

    // 2. Read Sensors
    uint16_t rawDist = sensor.readRangeContinuousMillimeters();
    currentHeight = kalmanHeight(rawDist);

    float pIn = applyKalman(analogRead(inputPin), inputK);
    float pSp = applyKalman(analogRead(springPin), springK);

    int16_t ax, ay, az, gx, gy, gz;
    imu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    // 3. Bang-Bang Logic
    int statusFlag = 0; 
    if (targetHeight > 0) {
      float error = targetHeight - currentHeight;
      if (error > tolerance) {
        openInlet(); stopExhaust(); statusFlag = 1;
      } else if (error < -tolerance) {
        openExhaust(); stopInlet(); statusFlag = 2;
      } else {
        stopInlet(); stopExhaust(); statusFlag = 0;
      }
    }

    // 4. CSV Output
    Serial.print(millis()); Serial.print(",");
    Serial.print(targetHeight, 0); Serial.print(",");
    Serial.print(currentHeight, 1); Serial.print(",");
    Serial.print(statusFlag); Serial.print(",");
    Serial.print(pIn, 2); Serial.print(",");
    Serial.print(pSp, 2); Serial.print(",");
    Serial.print(ax); Serial.print(",");
    Serial.print(ay); Serial.print(",");
    Serial.print(az); Serial.print(",");
    Serial.print(gx); Serial.print(",");
    Serial.print(gy); Serial.print(",");
    Serial.println(gz);
  }
}

// Valve Helpers
void openExhaust() { digitalWrite(enA, HIGH); digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
void stopExhaust() { digitalWrite(enA, LOW); digitalWrite(in1, LOW); digitalWrite(in2, LOW); }
void openInlet() { digitalWrite(enB, HIGH); digitalWrite(in3, HIGH); digitalWrite(in4, LOW); }
void stopInlet() { digitalWrite(enB, LOW); digitalWrite(in3, LOW); digitalWrite(in4, LOW); }

