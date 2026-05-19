#include <Wire.h>
#include <Adafruit_VL53L0X.h>

// ====== ToF Sensors ======
Adafruit_VL53L0X loxLeft = Adafruit_VL53L0X();
Adafruit_VL53L0X loxRight = Adafruit_VL53L0X();

#define XSHUT_LEFT   PA0
#define XSHUT_RIGHT  PA6

// ====== Motor Pins (DRV8833) ======
#define M1_IN1 PA9    // Left Front
#define M1_IN2 PA8
#define M2_IN1 PA10   // Left Rear
#define M2_IN2 PA15
#define M3_IN1 PB8    // Right Front
#define M3_IN2 PB1
#define M4_IN1 PB4    // Right Rear
#define M4_IN2 PB5

// === PID ranges ===
const float KP_MIN = 0.0, KP_MAX = 5.0;
const float KI_MIN = 0.0, KI_MAX = 1.0;
const float KD_MIN = 0.0, KD_MAX = 1.0;

const int potPin = PA5;      // 10k pot
const int buttonPin = PC13; // USER button on Blackpill
const float alpha = 0.1;    // EMA smoothing
const int decimals = 3;     // quantize to 3 decimals

// ====== PID constants ======
float filtADC = 0;
float Kp = 1.0, Ki = 0.0, Kd = 0.0;
uint8_t mode = 0; // 0=Kp,1=Kd
unsigned long lastPress = 0;

#define baseSpeed 80   // slow forward speed for maze
#define maxSpeed 120   // max correction

// ====== PID variables ======
float error = 0, previousError = 0, integral = 0;

// === helpers ===
float mapExp(int adc, float minVal, float maxVal) {
  float x = adc / 1023.0;      // 12-bit ADC on F411
  float gamma = 2.0;           // >1 = finer at low end
  float y = pow(x, gamma);
  return minVal + y * (maxVal - minVal);
}

float quantize(float val, int d) {
  float factor = pow(10, d);
  return round(val * factor) / factor;
}

void updatePIDValue(int rawADC) {
  filtADC += alpha * (rawADC - filtADC); // EMA filter
  float mapped = 0;

  switch (mode) {
    case 0: mapped = mapExp((int)filtADC, KP_MIN, KP_MAX);
            mapped = quantize(mapped, decimals);
            if (fabs(mapped - Kp) > 0.0005) Kp = mapped;
            break;
    // case 1: mapped = mapExp((int)filtADC, KI_MIN, KI_MAX);
    //         mapped = quantize(mapped, decimals);
    //         if (fabs(mapped - Ki) > 0.0005) Ki = mapped;
    //         break;
    case 1: mapped = mapExp((int)filtADC, KD_MIN, KD_MAX);
            mapped = quantize(mapped, decimals);
            if (fabs(mapped - Kd) > 0.0005) Kd = mapped;
            break;
  }
}

void printPID() {
  Serial.print("Mode=");
  Serial.print(mode);
  Serial.print("  Kp=");
  Serial.print(Kp, decimals);
  Serial.print("  Ki=");
  Serial.print(Ki, decimals);
  Serial.print("  Kd=");
  Serial.println(Kd, decimals);
}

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

  // Reset both sensors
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

  Serial.println("VL53L0X sensors initialized");

  pinMode(potPin, INPUT_ANALOG);
  pinMode(buttonPin, INPUT_PULLUP);

  Serial.println("STM32 PID Tuner Ready");

  filtADC = analogRead(potPin); // init filter
}

// ====== Motor function for one motor ======
void setMotor(int in1, int in2, int speed) {
  int pwm = map(abs(speed), 0, maxSpeed, 0, 255);

  if (speed > 0) { // Forward
    analogWrite(in1, pwm);
    digitalWrite(in2, LOW);
  } else if (speed < 0) { // Backward
    analogWrite(in2, pwm);
    digitalWrite(in1, LOW);
  } else { // Stop
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

// ====== Tank drive: Left + Right pairs ======
void driveMotors(int leftSpeed, int rightSpeed) {
  // Left motors

  setMotor(M1_IN1, M1_IN2, leftspeed);
  setMotor(M2_IN1, M2_IN2, leftSpeed);
  

  // Right motors
  setMotor(M3_IN1, M3_IN2, rightSpeed);
  setMotor(M4_IN1, M4_IN2, rightSpeed);
}

// ====== Main loop ======
void loop() {
  int raw = analogRead(potPin);
  //Serial.println(raw);
  updatePIDValue(raw);

  // === Button handling ===
  if (digitalRead(buttonPin) == LOW) { // pressed (active low on PC13)
    unsigned long now = millis();
    if (now - lastPress > 300) { // debounce
      mode = (mode + 1) % 2;
      lastPress = now;
      printPID();
    }
  }

  // Print values every second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    printPID();
    lastPrint = millis();
  }

  VL53L0X_RangingMeasurementData_t measureL, measureR;

  // Read left
  loxLeft.rangingTest(&measureL, false);
  int leftValue = (measureL.RangeStatus != 4) ? measureL.RangeMilliMeter : 2000;

  // Read right
  loxRight.rangingTest(&measureR, false);
  int rightValue = (measureR.RangeStatus != 4) ? measureR.RangeMilliMeter : 2000;

  // PID Error: positive if closer to right wall
  error = leftValue - rightValue;

  // PID terms
  integral += error;
  integral = constrain(integral, -1000, 1000); // prevent windup
  float derivative = error - previousError;
  float correction = Kp * error + Ki * integral + Kd * derivative;
  previousError = error;

  // Compute motor speeds
  int leftSpeed  = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;

  leftSpeed  = constrain(leftSpeed, -maxSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

  // Tank drive (left + right pairs)
  driveMotors(leftSpeed, rightSpeed);

  // Debug
  Serial.print("L:"); Serial.print(leftValue);
  Serial.print(" R:"); Serial.print(rightValue);
  Serial.print(" Err:"); Serial.print(error);
  Serial.print(" Corr:"); Serial.println(correction);

  delay(30);
}