#include <Wire.h>
#include <Arduino.h> // RAD_TO_DEG, etc.

// --- I2C Pin Definitions for ESP32 (change if you use other pins) ---
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22

// --- MPU6050 I2C Address and Register Definitions ---
const byte MPU6050_ADDRESS = 0x68;
const byte MPU6050_PWR_MGMT_1 = 0x6B;
const byte MPU6050_CONFIG = 0x1A;
const byte MPU6050_GYRO_CONFIG = 0x1B;
const byte MPU6050_ACCEL_CONFIG = 0x1C;
const byte MPU6050_ACCEL_XOUT_H = 0x3B;
const byte MPU6050_GYRO_XOUT_H = 0x43;

// --- Onboard LED Pin (ESP32 devkits often use GPIO2) ---
#define LED_PIN 2

// --- Global Variables ---
float RateRoll = 0.0f, RatePitch = 0.0f, RateYaw = 0.0f;
float RateCalibrationRoll = 0.0f, RateCalibrationPitch = 0.0f, RateCalibrationYaw = 0.0f;
int RateCalibrationNumber = 0;

float AccX = 0.0f, AccY = 0.0f, AccZ = 0.0f;
float AngleRoll_Acc = 0.0f, AnglePitch_Acc = 0.0f;

float YawAngle = 0.0f; // integrated yaw (degrees)

// Loop timing
uint32_t LoopTimer;

// Kalman 1D variables
float KalmanAngleRoll = 0.0f;
float KalmanUncertaintyAngleRoll = 2 * 2.0f;

float KalmanAnglePitch = 0.0f;
float KalmanUncertaintyAnglePitch = 2 * 2.0f;

// --- Kalman 1D: pass by reference, uses dt ---
void kalman_1d(float &KalmanState, float &KalmanUncertainty, float KalmanInput, float KalmanMeasurement, float dt) {
  // Prediction
  const float Q_angle = 4.0f; // process noise variance (tune)
  KalmanState += dt * KalmanInput;
  KalmanUncertainty += dt * dt * Q_angle;

  // Update
  const float R_measure = 3.0f; // measurement noise variance (tune)
  float K = KalmanUncertainty / (KalmanUncertainty + R_measure);
  KalmanState = KalmanState + K * (KalmanMeasurement - KalmanState);
  KalmanUncertainty = (1.0f - K) * KalmanUncertainty;
}

// --- Read MPU6050 accel + gyro (raw -> scaled) ---
void gyro_signals(void) {
  // Read accel
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDRESS, (size_t)6);

  int16_t AccXLSB = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t AccYLSB = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t AccZLSB = (int16_t)(Wire.read() << 8 | Wire.read());

  // Read gyro
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(MPU6050_GYRO_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDRESS, (size_t)6);

  int16_t GyroX = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t GyroY = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t GyroZ = (int16_t)(Wire.read() << 8 | Wire.read());

  // Scale gyro (FSR +/-500 deg/s => 65.5 LSB/(deg/s))
  RateRoll = (float)GyroX / 65.5f;
  RatePitch = (float)GyroY / 65.5f;
  RateYaw = (float)GyroZ / 65.5f;

  // Scale accel (FSR +/-8g => 4096 LSB/g)
  AccX = (float)AccXLSB / 4096.0f;
  AccY = (float)AccYLSB / 4096.0f;
  AccZ = (float)AccZLSB / 4096.0f;

  // Accel angles (degrees)
  AngleRoll_Acc = atan2(AccY, AccZ) * RAD_TO_DEG;
  AnglePitch_Acc = atan2(-AccX, sqrt(AccY * AccY + AccZ * AccZ)) * RAD_TO_DEG;
}

void setup() {
  Serial.begin(115200);
  delay(50);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  // Init I2C for ESP32
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  delay(250);

  // Wake up MPU6050
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x00);
  byte status = Wire.endTransmission();

  if (status != 0) {
    Serial.print("MPU6050 connection failed! Error code: ");
    Serial.println(status);
    while (true) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(100);
    }
  } else {
    Serial.println("MPU6050 Connected Successfully.");
  }

  // DLPF ~10Hz
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x05);
  Wire.endTransmission();

  // Accel FS +/-8g
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(MPU6050_ACCEL_CONFIG);
  Wire.write(0x10);
  Wire.endTransmission();

  // Gyro FS +/-500 deg/s
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x08);
  Wire.endTransmission();

  // Gyro calibration
  Serial.println("Calibrating Gyroscope... Keep the sensor still.");
  RateCalibrationRoll = RateCalibrationPitch = RateCalibrationYaw = 0.0f;
  for (RateCalibrationNumber = 0; RateCalibrationNumber < 2000; RateCalibrationNumber++) {
    gyro_signals();
    RateCalibrationRoll += RateRoll;
    RateCalibrationPitch += RatePitch;
    RateCalibrationYaw += RateYaw;
    delay(1);
  }
  RateCalibrationRoll /= 2000.0f;
  RateCalibrationPitch /= 2000.0f;
  RateCalibrationYaw /= 2000.0f;

  Serial.println("Calibration Complete.");
  Serial.print("Roll Offset: "); Serial.println(RateCalibrationRoll, 2);
  Serial.print("Pitch Offset: "); Serial.println(RateCalibrationPitch, 2);
  Serial.print("Yaw Offset: "); Serial.println(RateCalibrationYaw, 2);

  digitalWrite(LED_PIN, LOW);
  LoopTimer = micros();

  Serial.println("Ready. Send 'r' over Serial to reset yaw to 0.");
  // Print header (for human/plotter)
  Serial.println("Roll\tPitch\tYaw");
}

void loop() {
  uint32_t t0 = micros();

  gyro_signals();

  uint32_t now = micros();
  float dt = (now - LoopTimer) / 1e6f;
  if (dt <= 0.0f) dt = 0.004f; // fallback

  // Subtract calibration offsets
  RateRoll -= RateCalibrationRoll;
  RatePitch -= RateCalibrationPitch;
  RateYaw -= RateCalibrationYaw;

  // Integrate yaw (deg)
  YawAngle += RateYaw * dt;
  // normalize to [-180,180]
  if (YawAngle > 180.0f) YawAngle -= 360.0f;
  else if (YawAngle < -180.0f) YawAngle += 360.0f;

  // Kalman for roll/pitch
  kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, RateRoll, AngleRoll_Acc, dt);
  kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, RatePitch, AnglePitch_Acc, dt);

  // Print (tab-separated)
  Serial.print(KalmanAngleRoll, 2);
  Serial.print("\t");
  Serial.print(KalmanAnglePitch, 2);
  Serial.print("\t");
  Serial.println(YawAngle, 2);

  // Simple Serial command to reset yaw
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      YawAngle = 0.0f;
      Serial.println("Yaw reset to 0.");
    }
  }

  // Maintain ~4ms loop
  uint32_t elapsed = micros() - t0;
  if (elapsed < 4000u) {
    delayMicroseconds(4000u - elapsed);
  }
  LoopTimer = micros();
}
