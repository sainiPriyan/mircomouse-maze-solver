#include <Wire.h>
#include <Adafruit_VL53L0X.h>

// ====== ToF Sensors ======
Adafruit_VL53L0X loxLeft = Adafruit_VL53L0X();
Adafruit_VL53L0X loxRight = Adafruit_VL53L0X();

#define XSHUT_LEFT  PA_0
#define XSHUT_RIGHT PA6

// ====== Motor Pins (DRV8833/DRV8871 style) ======
#define M1_IN1 PA9
#define M1_IN2 PA8
#define M2_IN1 PA10
#define M2_IN2 PA15
#define M3_IN1 PB8
#define M3_IN2 PB1
#define M4_IN1 PB4
#define M4_IN2 PB5

// ====== PID constants ======
#define Kp 1.2
#define Ki 0.0
#define Kd 0.0

#define baseSpeed 170 //150
#define maxSpeed 255 //255

// ====== PID variables ======
float error = 0, previousError = 0, integral = 0;

// ====== Setup ======
void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Motor pins
  pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  pinMode(M3_IN1, OUTPUT); pinMode(M3_IN2, OUTPUT);
  pinMode(M4_IN1, OUTPUT); pinMode(M4_IN2, OUTPUT);

  // ToF XSHUT pins
  pinMode(XSHUT_LEFT, OUTPUT);
  pinMode(XSHUT_RIGHT, OUTPUT);

  // Reset both
  digitalWrite(XSHUT_LEFT, LOW);
  digitalWrite(XSHUT_RIGHT, LOW);
  delay(10);

  // Init left sensor
  digitalWrite(XSHUT_LEFT, HIGH);
  delay(10);
  if (!loxLeft.begin(0x30)) {
    Serial.println("Failed to boot LEFT sensor");
    while (1);
  }

  // Init right sensor
  digitalWrite(XSHUT_RIGHT, HIGH);
  delay(10);
  if (!loxRight.begin(0x31)) {
    Serial.println("Failed to boot RIGHT sensor");
    while (1);
  }

  Serial.println("Both VL53L0X initialized");
}

// ====== Motor function ======
void setMotor(int in1, int in2, int speed) {
  if (speed > 0) {
    analogWrite(in1, speed);
    digitalWrite(in2, LOW);
  } else if (speed < 0) {
    analogWrite(in2, -speed);
    digitalWrite(in1, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

void driveMotors(int leftSpeed, int rightSpeed) {
  // Left side: M1 & M2
  setMotor(M1_IN1, M1_IN2, leftSpeed);
  setMotor(M2_IN1, M2_IN2, leftSpeed);

  // Right side: M3 & M4
  setMotor(M3_IN1, M3_IN2, rightSpeed);
  setMotor(M4_IN1, M4_IN2, rightSpeed);
}

// ====== Main loop ======
void loop() {
  VL53L0X_RangingMeasurementData_t measureL, measureR;

  // Read left
  loxLeft.rangingTest(&measureL, false);
  int leftValue = (measureL.RangeStatus != 4) ? measureL.RangeMilliMeter : 2000; // cap

  // Read right
  loxRight.rangingTest(&measureR, false);
  int rightValue = (measureR.RangeStatus != 4) ? measureR.RangeMilliMeter : 2000;

  // PID Error
  error = rightValue - leftValue;   // if >0 bot is closer to left wall
  integral += error;
  float derivative = error - previousError;
  float correction = Kp * error + Ki * integral + Kd * derivative;
  previousError = error;

  // Compute speeds
  int leftSpeed = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;

  leftSpeed = constrain(leftSpeed, 0, maxSpeed);
  rightSpeed = constrain(rightSpeed, 0, maxSpeed);

  // Drive motors
  driveMotors(leftSpeed, rightSpeed);

  // Debug
  Serial.print("L:"); Serial.print(leftValue);
  Serial.print(" R:"); Serial.print(rightValue);
  Serial.print(" Err:"); Serial.print(error);
  Serial.print(" Corr:"); Serial.println(correction);

  delay(30);
}
