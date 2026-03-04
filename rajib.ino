
#include <Wire.h>
#include <VL53L0X.h>
#include <MPU6050.h>


struct KalmanVars {
  float varProcess = 0.8;
  float varSensor = 2.0;
  float lastEstimate = 0;
  float errorEstimate = 1.0;
};


// --- Pin Definitions ---
const int enA = 25; const int in1 = 16; const int in2 = 17; // Exhaust
const int enB = 26; const int in3 = 19; const int in4 = 18; // Inlet
const int inputPin = 33;
const int springPin = 32;


// --- Objects ---
VL53L0X sensor;
MPU6050 imu(0x68);


// --- Control Variables ---
float targetHeight = 0.0;
float currentHeight = 0.0;
const float DEADZONE = 5.0;   // Acceptable error: 5mm


// --- Fuzzy Parameters ---
const unsigned long CYCLE_TIME = 200; // 5Hz pulsing
const float ERR_BIG = 40.0;           // Full speed above 40mm error
const float ERR_SMALL = 6.0;          // Minimum speed starts at 6mm error
const int DC_MIN = 15;                // 15% minimum duty cycle (30ms pulse)
const int DC_MAX = 100;               // 100% duty cycle (Full flow)


// --- Kalman/Timing ---
KalmanVars inputK, springK;
float QH = 0.5, RH = 2.0, PH = 1.0, XH = 0.0;
unsigned long lastLoopTime = 0;
const unsigned long LOOP_INTERVAL = 50;


float kalmanHeight(float measurement) {
  PH = PH + QH;
  float K = PH / (PH + RH);
  XH = XH + K * (measurement - XH);
  PH = (1 - K) * PH;
  return XH;
}


float applyKalman(float measurement, KalmanVars &k) {
  float kalmanGain = k.errorEstimate / (k.errorEstimate + k.varSensor);
  float currentEstimate = k.lastEstimate + kalmanGain * (measurement - k.lastEstimate);
  k.errorEstimate = (1.0 - kalmanGain) * k.errorEstimate + fabs(k.lastEstimate - currentEstimate) * k.varProcess;
  k.lastEstimate = currentEstimate;
  return currentEstimate;
}


void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  pinMode(enA, OUTPUT); pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(enB, OUTPUT); pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);
  analogReadResolution(12);


  if (!sensor.init()) { while (1); }
  sensor.setTimeout(500);
  sensor.startContinuous();
  imu.initialize();
}


void loop() {
  // Handle Serial Input
  if (Serial.available() > 0) {
    float newTarget = Serial.parseFloat();
    if (newTarget >= 0) targetHeight = newTarget;
    while(Serial.available() > 0) Serial.read();
  }


  if (millis() - lastLoopTime >= LOOP_INTERVAL) {
    lastLoopTime = millis();


    // 1. Read Sensors
    uint16_t rawDist = sensor.readRangeContinuousMillimeters();
    currentHeight = kalmanHeight(rawDist);
    float pIn = applyKalman(analogRead(inputPin), inputK);
    float pSp = applyKalman(analogRead(springPin), springK);
    int16_t ax, ay, az, gx, gy, gz;
    imu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);


    // 2. Fuzzy Logic for Duty Cycle
    float error = targetHeight - currentHeight;
    float absError = abs(error);
    int dutyCycle = 0;
    int statusFlag = 0;


    if (absError > DEADZONE) {
      if (absError >= ERR_BIG) {
        dutyCycle = DC_MAX;
      } else if (absError <= ERR_SMALL) {
        dutyCycle = DC_MIN;
      } else {
        // Linear Interpolation: map [ERR_SMALL, ERR_BIG] to [DC_MIN, DC_MAX]
        dutyCycle = DC_MIN + (int)((absError - ERR_SMALL) * (DC_MAX - DC_MIN) / (ERR_BIG - ERR_SMALL));
      }
      statusFlag = (error > 0) ? 1 : 2; // 1 = Inlet, 2 = Exhaust
    } else {
      dutyCycle = 0;
      statusFlag = 0;
    }


    // 3. Physical Valve Control
    runBinaryPulsing(statusFlag, dutyCycle);


    // 4. Standard CSV Data Output
    Serial.print(millis()); Serial.print(",");
    Serial.print(targetHeight, 0); Serial.print(",");
    Serial.print(currentHeight, 1); Serial.print(",");
    Serial.print(statusFlag == 2 ? -dutyCycle : dutyCycle); Serial.print(",");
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


void runBinaryPulsing(int status, int dc) {
  unsigned long elapsed = millis() % CYCLE_TIME;
  unsigned long onTime = (dc * CYCLE_TIME) / 100;
  bool valveOpen = (elapsed < onTime);


  if (status == 1 && valveOpen) { // Filling
    digitalWrite(in3, HIGH); digitalWrite(in4, LOW); digitalWrite(enB, HIGH);
    digitalWrite(enA, LOW);
  } else if (status == 2 && valveOpen) { // Draining
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW); digitalWrite(enA, HIGH);
    digitalWrite(enB, LOW);
  } else { // Idle / Off
    digitalWrite(enA, LOW); digitalWrite(enB, LOW);
    digitalWrite(in1, LOW); digitalWrite(in2, LOW);
    digitalWrite(in3, LOW); digitalWrite(in4, LOW);
  }
}
