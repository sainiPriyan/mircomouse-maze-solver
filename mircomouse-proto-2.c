/*
  micromouse_hw_pid.ino
  Hardware-only micro-mouse:
    - 4 motors (2 per side)
    - 4 encoders
    - 4 VL53L0X ToFs
    - BNO085 IMU
    - Median + debounce for ToF
    - Flood-fill exploration
    - PID-based heading control (IMU) for straight moves and rotations
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_BNO08x.h>
#include <math.h>

/* ========== CONFIG ========== */
#define N 16
#define CAP (N*N)
#define NUM_SAMPLES 5
#define STABLE_COUNT 2

// Geometry / encoders
float CELL_SIZE_MM = 250.0f;
float CELL_SIZE_CM = CELL_SIZE_MM / 10.0f;
float WHEEL_CIRCUMFERENCE_CM = 10.05f; // adjust for your wheel
float WHEEL_BASE_CM = 12.0f;           // adjust
float PPR = 360.0f;                    // pulses per revolution

// Speeds
int BASE_SPEED = 160;
int TURN_SPEED = 140;
int MAX_SPEED = 255;

// PID gains for heading (tune)
float Kp_heading = 3.0f;
float Ki_heading = 0.02f;
float Kd_heading = 0.6f;

// ToF geometry thresholds (tune)
float SENSOR_OFFSET_MM = 40.0f;
float front_thresh_mm = 80.0f;
float side_thresh_mm  = 90.0f;

/* ========== PIN MAP (adjust to your wiring) ========== */

// Left side motors (two motors)
const uint8_t L1_DIR1 = PA8;
const uint8_t L1_DIR2 = PA9;
const uint8_t L1_PWM  = PB0;

const uint8_t L2_DIR1 = PA15;
const uint8_t L2_DIR2 = PA10;
const uint8_t L2_PWM  = PB1;

// Right side motors (two motors)
const uint8_t R1_DIR1 = PB5;
const uint8_t R1_DIR2 = PB4;
const uint8_t R1_PWM  = PB6;

const uint8_t R2_DIR1 = PB8;
const uint8_t R2_DIR2 = PB9;
const uint8_t R2_PWM  = PB7;

// Encoders
const uint8_t ENC1_A = PA0; const uint8_t ENC1_B = PA1; // L1
const uint8_t ENC2_A = PA2; const uint8_t ENC2_B = PA3; // L2
const uint8_t ENC3_A = PA4; const uint8_t ENC3_B = PA5; // R1
const uint8_t ENC4_A = PA6; const uint8_t ENC4_B = PA7; // R2

// ToF XSHUT pins (unique)
const uint8_t XSHUT_FL = PC13;
const uint8_t XSHUT_FR = PC14;
const uint8_t XSHUT_DL = PC15;
const uint8_t XSHUT_DR = PB12;

// ToF addresses (choose free 7-bit addresses)
const uint8_t ADDR_FL = 0x30;
const uint8_t ADDR_FR = 0x31;
const uint8_t ADDR_DL = 0x32;
const uint8_t ADDR_DR = 0x33;

/* ========== GLOBALS ========== */

// Maze known map: -1 unknown, 0 free, 1 wall, 2 start, 3 goal
int known_maze[N][N];
uint16_t flood[N][N];
uint16_t visit_count[N][N];

// Robot logical pose
int16_t rx = 1, ry = 1;
int8_t heading = 2; // 0=N,1=E,2=S,3=W

int dx4[4] = {0,1,0,-1};
int dy4[4] = {-1,0,1,0};

/* Encoders counts (volatile) */
volatile long encCount[4] = {0,0,0,0}; // L1,L2,R1,R2

/* ToF objects */
Adafruit_VL53L0X tofFL, tofFR, tofDL, tofDR;

/* IMU */
Adafruit_BNO08x bno;
float yaw_deg = 0.0f;

/* Debounce */
typedef struct { int last_state; int stable_count; } Debounce;
Debounce db_front = {-1,0}, db_left = {-1,0}, db_right = {-1,0};
int wall_front=0, wall_left=0, wall_right=0;

/* Queue (circular) for BFS flood fill */
typedef struct { int16_t x,y; } Pt;
typedef struct { Pt q[CAP]; int h,t,c; } QCB;
static inline void q_init(QCB *Q){Q->h=Q->t=Q->c=0;}
static inline int q_empty(QCB *Q){return Q->c==0;}
static inline int q_full(QCB *Q){return Q->c==CAP;}
static inline int q_push(QCB *Q, int16_t x,int16_t y){ if(q_full(Q)) return 0; Q->q[Q->t]={x,y}; Q->t=(Q->t+1)%CAP; Q->c++; return 1;}
static inline Pt q_pop(QCB *Q){ Pt p={-1,-1}; if(q_empty(Q)) return p; p=Q->q[Q->h]; Q->h=(Q->h+1)%CAP; Q->c--; return p; }

/* ========== FUNCTION PROTOTYPES ========== */
void isrEnc1(); void isrEnc2(); void isrEnc3(); void isrEnc4();
long getEnc(int i); void resetEncAll();
long countsForDistanceCm(float cm); long countsForRotateDeg(float deg);

uint16_t sampleMedian(uint16_t (*fn)());
int debounceState(uint16_t dist_mm, Debounce *db, float thresh_mm);
void updateWallFlags();
void applyWallsToKnown();

void motorSetup();
void setSide(bool left, int pwm, bool forward);
void stopMotors();

bool moveDistanceCm(float distance_cm, int base_pwm);
bool rotateDegIMU(float deg, int base_pwm);

void flood_fill_update_explore();
int chooseNextDir();
int reconstruct_path_from_to(int sx,int sy,int gx,int gy,int *pathx,int *pathy,int maxlen);

void initTOFs();
void initIMU();
uint16_t read_tof(Adafruit_VL53L0X &lox);

/* ========== IMPLEMENTATION ========== */

/* --------- Encoders ISRs --------- */
void isrEnc1(){ digitalRead(ENC1_B) ? encCount[0]++ : encCount[0]--; }
void isrEnc2(){ digitalRead(ENC2_B) ? encCount[1]++ : encCount[1]--; }
void isrEnc3(){ digitalRead(ENC3_B) ? encCount[2]++ : encCount[2]--; }
void isrEnc4(){ digitalRead(ENC4_B) ? encCount[3]++ : encCount[3]--; }

long getEnc(int i){ noInterrupts(); long v = encCount[i]; interrupts(); return v; }
void resetEncAll(){ noInterrupts(); encCount[0]=encCount[1]=encCount[2]=encCount[3]=0; interrupts(); }

long countsForDistanceCm(float cm){
  if (WHEEL_CIRCUMFERENCE_CM <= 0.0f) return 0;
  return (long)roundf(cm * (PPR / WHEEL_CIRCUMFERENCE_CM));
}
long countsForRotateDeg(float deg){
  float arc_cm = (PI * WHEEL_BASE_CM) * (fabsf(deg) / 360.0f);
  return countsForDistanceCm(arc_cm);
}

/* --------- ToF helpers --------- */
uint16_t sampleMedian(uint16_t (*fn)()){
  uint16_t s[NUM_SAMPLES];
  for(int i=0;i<NUM_SAMPLES;i++){ s[i]=fn(); delay(2); }
  // insertion sort
  for(int i=1;i<NUM_SAMPLES;i++){ uint16_t k=s[i]; int j=i-1; while(j>=0 && s[j]>k){ s[j+1]=s[j]; j--; } s[j+1]=k; }
  return s[NUM_SAMPLES/2];
}

int debounceState(uint16_t dist_mm, Debounce *db, float thresh_mm){
  int s = (dist_mm>0 && dist_mm <= (uint16_t)(thresh_mm+0.5f)) ? 1 : 0;
  if (s == db->last_state) db->stable_count++;
  else { db->last_state = s; db->stable_count = 1; }
  if (db->stable_count >= STABLE_COUNT) return s;
  return db->last_state;
}

uint16_t read_tof_FL(){ return read_tof(tofFL); }
uint16_t read_tof_FR(){ return read_tof(tofFR); }
uint16_t read_tof_DL(){ return read_tof(tofDL); }
uint16_t read_tof_DR(){ return read_tof(tofDR); }

void updateWallFlags(){
  uint16_t fl = sampleMedian(read_tof_FL);
  uint16_t fr = sampleMedian(read_tof_FR);
  uint16_t dl = sampleMedian(read_tof_DL);
  uint16_t dr = sampleMedian(read_tof_DR);

  if (fl == 0) fl = 0xFFFFu;
  if (fr == 0) fr = 0xFFFFu;
  if (dl == 0) dl = 0xFFFFu;
  if (dr == 0) dr = 0xFFFFu;

  uint16_t front_min = (fl < fr) ? fl : fr;
  const float COS45 = 0.7071067811865476f;
  float left_perp  = (dl >= 0xFFFEu) ? 99999.0f : (float)dl * COS45;
  float right_perp = (dr >= 0xFFFEu) ? 99999.0f : (float)dr * COS45;

  wall_front = debounceState(front_min, &db_front, front_thresh_mm);
  wall_left  = debounceState((uint16_t)left_perp, &db_left,  side_thresh_mm);
  wall_right = debounceState((uint16_t)right_perp, &db_right, side_thresh_mm);
}

void applyWallsToKnown(){
  // mark current cell known/open if not already set to start/goal
  if (known_maze[ry][rx] != 2 && known_maze[ry][rx] != 3) known_maze[ry][rx] = 0;

  int rel[3] = {heading, (heading+3)%4, (heading+1)%4};
  int flags[3] = {wall_front, wall_left, wall_right};
  for (int i=0;i<3;i++){
    int d = rel[i];
    int nx = rx + dx4[d], ny = ry + dy4[d];
    if (nx<0||nx>=N||ny<0||ny>=N) continue;
    if (flags[i]) known_maze[ny][nx] = 1;
    else if (known_maze[ny][nx] == -1) known_maze[ny][nx] = 0;
  }
}

/* --------- Motors --------- */

void motorSetup(){
  // left side
  pinMode(L1_DIR1, OUTPUT); pinMode(L1_DIR2, OUTPUT); pinMode(L1_PWM, OUTPUT);
  pinMode(L2_DIR1, OUTPUT); pinMode(L2_DIR2, OUTPUT); pinMode(L2_PWM, OUTPUT);
  // right side
  pinMode(R1_DIR1, OUTPUT); pinMode(R1_DIR2, OUTPUT); pinMode(R1_PWM, OUTPUT);
  pinMode(R2_DIR1, OUTPUT); pinMode(R2_DIR2, OUTPUT); pinMode(R2_PWM, OUTPUT);

  // stop
  analogWrite(L1_PWM, 0); analogWrite(L2_PWM, 0); analogWrite(R1_PWM, 0); analogWrite(R2_PWM, 0);
}

void setSide(bool left, int pwm, bool forward){
  // uses both motors on side with same direction & pwm
  if (left) {
    digitalWrite(L1_DIR1, forward ? HIGH : LOW); digitalWrite(L1_DIR2, forward ? LOW : HIGH);
    digitalWrite(L2_DIR1, forward ? HIGH : LOW); digitalWrite(L2_DIR2, forward ? LOW : HIGH);
    analogWrite(L1_PWM, constrain(pwm,0,MAX_SPEED)); analogWrite(L2_PWM, constrain(pwm,0,MAX_SPEED));
  } else {
    digitalWrite(R1_DIR1, forward ? HIGH : LOW); digitalWrite(R1_DIR2, forward ? LOW : HIGH);
    digitalWrite(R2_DIR1, forward ? HIGH : LOW); digitalWrite(R2_DIR2, forward ? LOW : HIGH);
    analogWrite(R1_PWM, constrain(pwm,0,MAX_SPEED)); analogWrite(R2_PWM, constrain(pwm,0,MAX_SPEED));
  }
}

void stopMotors(){
  analogWrite(L1_PWM,0); analogWrite(L2_PWM,0); analogWrite(R1_PWM,0); analogWrite(R2_PWM,0);
}

/* --------- IMU --------- */

void initIMU(){
  Wire.begin();
  if (!bno.begin_I2C()) {
    Serial.println("BNO08x not found!");
    // keep attempting or halt - for now we continue and try again later
  } else {
    Serial.println("BNO08x OK");
    bno.enableReport(SH2_GAME_ROTATION_VECTOR); // or SH2_ROTATION_VECTOR depending on library version
  }
}

// read yaw in degrees (0..360)
void imuUpdate(){
  sh2_SensorValue_t s;
  if (bno.getSensorEvent(&s)) {
    if (s.sensorId == SH2_GAME_ROTATION_VECTOR || s.sensorId == SH2_ROTATION_VECTOR) {
      // using quaternion -> compute yaw
      float qw = s.un.rotationVector.real;
      float qx = s.un.rotationVector.i;
      float qy = s.un.rotationVector.j;
      float qz = s.un.rotationVector.k;
      float siny_cosp = 2.0f*(qw*qz + qx*qy);
      float cosy_cosp = 1.0f - 2.0f*(qy*qy + qz*qz);
      float yaw_rad = atan2f(siny_cosp, cosy_cosp);
      yaw_deg = yaw_rad * 57.29577951308232f;
      if (yaw_deg < 0) yaw_deg += 360.0f;
    }
  }
}

/* --------- ToF init & read --------- */

void initTOFs(){
  pinMode(XSHUT_FL, OUTPUT); pinMode(XSHUT_FR, OUTPUT);
  pinMode(XSHUT_DL, OUTPUT); pinMode(XSHUT_DR, OUTPUT);
  // turn all off
  digitalWrite(XSHUT_FL, LOW); digitalWrite(XSHUT_FR, LOW);
  digitalWrite(XSHUT_DL, LOW); digitalWrite(XSHUT_DR, LOW);
  delay(10);

  Wire.begin();
  // bring up each sensor and assign address
  digitalWrite(XSHUT_FL, HIGH); delay(10);
  if (!tofFL.begin(ADDR_FL)) { Serial.println("TOF FL failed"); while(1) delay(1000); }
  Serial.println("TOF FL ok");

  digitalWrite(XSHUT_FR, HIGH); delay(10);
  if (!tofFR.begin(ADDR_FR)) { Serial.println("TOF FR failed"); while(1) delay(1000); }
  Serial.println("TOF FR ok");

  digitalWrite(XSHUT_DL, HIGH); delay(10);
  if (!tofDL.begin(ADDR_DL)) { Serial.println("TOF DL failed"); while(1) delay(1000); }
  Serial.println("TOF DL ok");

  digitalWrite(XSHUT_DR, HIGH); delay(10);
  if (!tofDR.begin(ADDR_DR)) { Serial.println("TOF DR failed"); while(1) delay(1000); }
  Serial.println("TOF DR ok");
}

uint16_t read_tof(Adafruit_VL53L0X &lox){
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);
  if (measure.RangeStatus != 4) return measure.RangeMilliMeter;
  return 0;
}

/* --------- Movement primitives with PID heading control --------- */

// generic PID struct for heading correction
typedef struct {
  float Kp, Ki, Kd;
  float integ;
  float prev;
  unsigned long last_t;
} PID;

float pid_compute(PID *p, float err){
  unsigned long now = millis();
  float dt = (p->last_t == 0) ? 0.01f : (now - p->last_t) / 1000.0f;
  p->last_t = now;
  p->integ += err * dt;
  float deriv = (dt > 0.0f) ? (err - p->prev)/dt : 0.0f;
  p->prev = err;
  return p->Kp * err + p->Ki * p->integ + p->Kd * deriv;
}

// move `distance_cm` forward (positive) or backward (negative) with heading PID correction
bool moveDistanceCm(float distance_cm, int base_pwm){
  if (fabs(distance_cm) < 0.01f) return true;
  long target = countsForDistanceCm(fabs(distance_cm));
  if (target <= 0) return false;
  bool forward = (distance_cm > 0.0f);

  // initial yaw reference
  imuUpdate();
  float ref_yaw = yaw_deg;

  // reset encoders
  resetEncAll();
  PID pid = {Kp_heading, Ki_heading, Kd_heading, 0.0f, 0.0f, 0};

  // start motors
  setSide(true, base_pwm, forward);
  setSide(false, base_pwm, forward);

  while (true) {
    // average left & right side counts
    long lcount = labs(getEnc(0)) + labs(getEnc(1));
    long rcount = labs(getEnc(2)) + labs(getEnc(3));
    long lavg = lcount / 2;
    long ravg = rcount / 2;
    long avg = (lavg + ravg) / 2;

    if (avg >= target) break;

    imuUpdate();
    // error = shortest angular difference (ref - current)
    float err = ref_yaw - yaw_deg;
    if (err > 180.0f) err -= 360.0f;
    if (err < -180.0f) err += 360.0f;

    float corr = pid_compute(&pid, err); // positive -> robot should turn right (reduce left speed)
    // map corr (deg) to PWM delta; scale factor tuned experimentally
    int delta = (int)roundf(corr * 2.0f); // scale factor
    int leftPWM  = constrain(base_pwm - delta, 0, MAX_SPEED);
    int rightPWM = constrain(base_pwm + delta, 0, MAX_SPEED);

    setSide(true, leftPWM, forward);
    setSide(false, rightPWM, forward);

    delay(10);
  }

  stopMotors();
  delay(30);
  return true;
}

// rotate in place by deg (positive = CW/right), uses IMU PID for smooth stop
bool rotateDegIMU(float deg, int base_pwm){
  if (fabs(deg) < 0.5f) return true;
  imuUpdate();
  float start = yaw_deg;
  float target = start + deg;
  while (target >= 360.0f) target -= 360.0f;
  while (target < 0.0f) target += 360.0f;

  PID pid = {Kp_heading*0.6f, Ki_heading*0.0f, Kd_heading*0.4f, 0.0f, 0.0f, 0};
  bool leftForward = (deg > 0.0f);
  bool rightForward = !leftForward;

  resetEncAll();

  unsigned long t0 = millis();
  while (true) {
    imuUpdate();
    float err = target - yaw_deg;
    if (err > 180.0f) err -= 360.0f;
    if (err < -180.0f) err += 360.0f;

    if (fabs(err) <= 2.0f) break; // within 2 degrees

    float corr = pid_compute(&pid, err); // corr ~ degrees/sec mapping
    int mag = (int)constrain(base_pwm, 80, MAX_SPEED);
    int adj = (int)roundf(constrain(fabs(corr)*2.0f, 0.0f, (float)mag));
    int pwm = max(80, mag - adj/2);

    // drive wheels opposite directions
    setSide(true, pwm, leftForward);
    setSide(false, pwm, !leftForward);

    if (millis() - t0 > 4000) break; // timeout safety
    delay(8);
  }
  stopMotors();
  delay(50);

  // update heading index
  if (deg > 0) heading = (heading + 1) % 4;
  else heading = (heading + 3) % 4;
  return true;
}

/* --------- Flood fill exploration (circular queue) --------- */

void flood_fill_update_explore(){
  QCB q; q_init(&q);
  for (int y=0;y<N;y++) for (int x=0;x<N;x++) flood[y][x] = 0xFFFF;
  int frontiers = 0;
  for (int y=0;y<N;y++){
    for (int x=0;x<N;x++){
      int c = known_maze[y][x];
      if (c==0 || c==2 || c==3){
        bool adjU = false;
        for (int d=0; d<4; d++){
          int nx = x + dx4[d], ny = y + dy4[d];
          if (nx<0||nx>=N||ny<0||ny>=N) continue;
          if (known_maze[ny][nx] == -1) { adjU = true; break; }
        }
        if (adjU){
          flood[y][x] = 0;
          q_push(&q, x, y);
          frontiers++;
        }
      }
    }
  }
  if (frontiers == 0){
    int c0 = N/2 - 1, c1 = N/2;
    for (int yy=c0; yy<=c1; yy++) for (int xx=c0; xx<=c1; xx++){ flood[yy][xx] = 0; q_push(&q, xx, yy); }
  }

  while (!q_empty(&q)){
    Pt p = q_pop(&q);
    uint16_t cost = flood[p.y][p.x];
    for (int d=0; d<4; d++){
      int nx = p.x + dx4[d], ny = p.y + dy4[d];
      if (nx<0||nx>=N||ny<0||ny>=N) continue;
      if (known_maze[ny][nx] == 1) continue;
      if (flood[ny][nx] > cost + 1){
        flood[ny][nx] = cost + 1;
        q_push(&q, nx, ny);
      }
    }
  }
}

int chooseNextDir(){
  int bestd = -1;
  int bestScore = INT32_MAX;
  for (int d=0; d<4; d++){
    int nx = rx + dx4[d], ny = ry + dy4[d];
    if (nx<0||nx>=N||ny<0||ny>=N) continue;
    if (known_maze[ny][nx] == 1) continue;
    if (flood[ny][nx] >= 0xFFFE) continue;
    int penalty = (d == heading) ? 0 : 20;
    int score = flood[ny][nx] * 100 + penalty + visit_count[ny][nx]*50;
    if (score < bestScore){ bestScore = score; bestd = d; }
  }
  return bestd;
}

/* Reconstruct path gradient descent (optional) */
int reconstruct_path_from_to(int sx,int sy,int gx,int gy,int *pathx,int *pathy,int maxlen){
  int len=0;
  int cx=sx, cy=sy;
  if (flood[cy][cx] >= 0xFFFE) return -1;
  pathx[len] = cx; pathy[len] = cy; len++;
  while (!(cx==gx && cy==gy) && len < maxlen){
    int bestd=-1; int bestv = flood[cy][cx];
    for (int d=0; d<4; d++){
      int nx = cx + dx4[d], ny = cy + dy4[d];
      if (nx<0||nx>=N||ny<0||ny>=N) continue;
      if (known_maze[ny][nx] != 0 && known_maze[ny][nx] != 2 && known_maze[ny][nx] != 3) continue;
      if (flood[ny][nx] < bestv){ bestv = flood[ny][nx]; bestd = d; }
    }
    if (bestd == -1) return -1;
    cx += dx4[bestd]; cy += dy4[bestd];
    pathx[len] = cx; pathy[len] = cy; len++;
  }
  return len;
}

/* --------- Helpers & debug --------- */

void printKnown(){
  Serial.println("Known maze (R=robot)");
  for (int y=0;y<N;y++){
    for (int x=0;x<N;x++){
      if (x==rx && y==ry){ Serial.print("R "); continue; }
      int c = known_maze[y][x];
      if (c == -1) Serial.print("? ");
      else if (c == 1) Serial.print("# ");
      else if (c == 2) Serial.print("S ");
      else if (c == 3) Serial.print("G ");
      else Serial.print(". ");
    }
    Serial.println();
  }
  Serial.println();
}

/* --------- Setup & Loop --------- */

void setup(){
  Serial.begin(115200);
  delay(200);

  // init known map as unknown except start
  for (int y=0;y<N;y++) for (int x=0;x<N;x++){ known_maze[y][x] = -1; flood[y][x] = 0xFFFF; visit_count[y][x] = 0; }
  known_maze[ry][rx] = 2;
  visit_count[ry][rx] = 1;

  // encoder pins
  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(ENC3_A, INPUT_PULLUP); pinMode(ENC3_B, INPUT_PULLUP);
  pinMode(ENC4_A, INPUT_PULLUP); pinMode(ENC4_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), isrEnc1, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isrEnc2, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC3_A), isrEnc3, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC4_A), isrEnc4, RISING);

  motorSetup();
  initTOFs();
  initIMU();

  // compute default thresholds
  front_thresh_mm = max(40.0f, (CELL_SIZE_MM/2.0f) - SENSOR_OFFSET_MM - 30.0f);
  side_thresh_mm  = max(40.0f, (CELL_SIZE_MM/2.0f) - 30.0f);

  Serial.println("setup done");
  printKnown();
}

void loop(){
  // 1) Sense walls
  updateWallFlags();
  applyWallsToKnown();

  // 2) Recompute flood to frontiers
  flood_fill_update_explore();

  // 3) Choose next direction
  int nd = chooseNextDir();
  if (nd < 0){
    Serial.println("No next direction found - exploration finished or stuck.");
    stopMotors();
    while(1){ delay(1000); }
  }

  // 4) Turn to face nd
  int turn = (nd - heading);
  if (turn < 0) turn += 4;
  if (turn == 1){
    rotateDegIMU(+90.0f, TURN_SPEED);
  } else if (turn == 3){
    rotateDegIMU(-90.0f, TURN_SPEED);
  } else if (turn == 2){
    rotateDegIMU(+90.0f, TURN_SPEED);
    delay(30);
    rotateDegIMU(+90.0f, TURN_SPEED);
  }

  // 5) Move one cell forward using heading PID
  bool ok = moveDistanceCm(CELL_SIZE_CM, BASE_SPEED);
  if (!ok){
    Serial.println("Move failed");
  }

  // 6) update logical robot cell
  rx += dx4[heading]; ry += dy4[heading];
  rx = constrain(rx, 0, N-1); ry = constrain(ry, 0, N-1);
  visit_count[ry][rx]++;

  // 7) debug
  Serial.printf("Moved to (%d,%d) heading=%d yaw=%.1f\n", rx, ry, heading, yaw_deg);
  printKnown();

  delay(50); // small pause
}
