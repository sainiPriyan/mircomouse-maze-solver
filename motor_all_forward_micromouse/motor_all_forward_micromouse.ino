  #define M1_IN1 PA9
  #define M1_IN2 PA8
  #define M2_IN1 PA10
  #define M2_IN2 PA15
  #define M3_IN1 PB8
  #define M3_IN2 PB1
  #define M4_IN1 PB4
  #define M4_IN2 PB5

void setup() {
  pinMode(M1_IN1, OUTPUT);
  pinMode(M1_IN2, OUTPUT);
  pinMode(M2_IN1, OUTPUT);
  pinMode(M2_IN2, OUTPUT);
  pinMode(M3_IN1, OUTPUT);
  pinMode(M3_IN2, OUTPUT);
  pinMode(M4_IN1, OUTPUT);
  pinMode(M4_IN2, OUTPUT);

  digitalWrite(M1_IN1, HIGH);   digitalWrite(M1_IN2, LOW);   // MOTOR5 forward
  digitalWrite(M2_IN1, HIGH);  digitalWrite(M2_IN2, LOW);  // MOTOR6 forward
  digitalWrite(M3_IN1, HIGH);   digitalWrite(M3_IN2, LOW);   // MOTOR7 forward
  digitalWrite(M4_IN1, HIGH);   digitalWrite(M4_IN2, LOW);   // MOTOR8 forward
}

void loop() {
}