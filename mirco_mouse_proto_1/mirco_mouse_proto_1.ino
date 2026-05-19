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
    - Kalman filter for yaw smoothing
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

#define MAZE_SIZE 16   // Standard micromouse maze 16x16

int maze[MAZE_SIZE][MAZE_SIZE];
int dist[MAZE_SIZE][MAZE_SIZE];
int currentX = 0, currentY = 0;
int goalX = MAZE_SIZE/2, goalY = MAZE_SIZE/2;  // goal in center
int currentDir = 0; // 0=N, 1=E, 2=S, 3=W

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
const uint8_t L2_DIR1 = PA15;
const uint8_t L2_DIR2 = PA10;

// Right side motors (two motors)
const uint8_t R1_DIR1 = PB5;
const uint8_t R1_DIR2 = PB4;
const uint8_t R2_DIR1 = PB8;
const uint8_t R2_DIR2 = PB1;

// Encoders
const uint8_t ENC1_A = PA1; const uint8_t ENC1_B = PB0;  // L1
const uint8_t ENC2_A = PA2; const uint8_t ENC2_B = PB_2;  // L2
const uint8_t ENC3_A = PA3; const uint8_t ENC3_B = PB10; // R1
const uint8_t ENC4_A = PA4; const uint8_t ENC4_B = PB14; // R2

// ToF XSHUT pins (unique)
const uint8_t XSHUT_FL = PA7;
const uint8_t XSHUT_FR = PB13;
const uint8_t XSHUT_DL = PA0;
const uint8_t XSHUT_DR = PA6;

// ToF addresses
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
volatile long encCount[4] = {0,0,0,0};

/* ToF objects */
Adafruit_VL53L0X tofFL, tofFR, tofDL, tofDR;

/* IMU */
Adafruit_BNO08x bno;
float yaw_deg = 0.0f;

/* --------- Kalman Filter --------- */
class SimpleKalmanFilter {
  public:
    SimpleKalmanFilter(float mea_e, float est_e, float q) {
      _err_measure = mea_e;
      _err_estimate = est_e;
      _q = q;
    }
    float updateEstimate(float mea) {
      _kalman_gain = _err_estimate / (_err_estimate + _err_measure);
      _current_estimate = _last_estimate + _kalman_gain * (mea - _last_estimate);
      _err_estimate = (1.0 - _kalman_gain) * _err_estimate +
                      fabs(_last_estimate - _current_estimate) * _q;
      _last_estimate = _current_estimate;
      return _current_estimate;
    }
  private:
    float _err_measure, _err_estimate, _q;
    float _current_estimate = 0, _last_estimate = 0, _kalman_gain = 0;
};

/* Kalman filter for yaw */
SimpleKalmanFilter kalmanYaw(0.5, 0.5, 0.01);

/* Debounce */
typedef struct { int last_state; int stable_count; } Debounce;
Debounce db_front = {-1,0}, db_left = {-1,0}, db_right = {-1,0};
int wall_front=0, wall_left=0, wall_right=0;

/* Queue for BFS flood fill */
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

/* --------- Encoders ISRs --------- */
void isrEnc1(){ digitalRead(ENC1_B) ? encCount[0]++ : encCount[0]--; }
void isrEnc2(){ digitalRead(ENC2_B) ? encCount[1]++ : encCount[1]--; }
void isrEnc3(){ digitalRead(ENC3_B) ? encCount[2]++ : encCount[2]--; }
void isrEnc4(){ digitalRead(ENC4_B) ? encCount[3]++ : encCount[3]--; }

long getEnc(int i){ noInterrupts(); long v = encCount[i]; interrupts(); return v; }
void resetEncAll(){ noInterrupts(); encCount[0]=encCount[1]=encCount[2]=encCount[3]=0; interrupts(); }

/* --------- ToF helpers --------- */
uint16_t sampleMedian(uint16_t (*fn)()){
  uint16_t s[NUM_SAMPLES];
  for(int i=0;i<NUM_SAMPLES;i++){ s[i]=fn(); delay(2); }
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
  pinMode(L1_DIR1, OUTPUT); pinMode(L1_DIR2, OUTPUT);
  pinMode(L2_DIR1, OUTPUT); pinMode(L2_DIR2, OUTPUT);
  pinMode(R1_DIR1, OUTPUT); pinMode(R1_DIR2, OUTPUT);
  pinMode(R2_DIR1, OUTPUT); pinMode(R2_DIR2, OUTPUT);
}

void setSide(bool left, int pwm, bool forward){
  if (left) {
    digitalWrite(L1_DIR1, forward ? HIGH : LOW); digitalWrite(L1_DIR2, forward ? LOW : HIGH);
    digitalWrite(L2_DIR1, forward ? HIGH : LOW); digitalWrite(L2_DIR2, forward ? LOW : HIGH);
  } else {
    digitalWrite(R1_DIR1, forward ? HIGH : LOW); digitalWrite(R1_DIR2, forward ? LOW : HIGH);
    digitalWrite(R2_DIR1, forward ? HIGH : LOW); digitalWrite(R2_DIR2, forward ? LOW : HIGH);
  }
}

void stopMotors(){
  digitalWrite(L1_DIR1, LOW); digitalWrite(L1_DIR2, LOW);
  digitalWrite(L2_DIR1, LOW); digitalWrite(L2_DIR2, LOW);
  digitalWrite(R1_DIR1, LOW); digitalWrite(R1_DIR2, LOW);
  digitalWrite(R2_DIR1, LOW); digitalWrite(R2_DIR2, LOW);
}

/* --------- IMU --------- */

void initIMU(){
  Wire.begin();
  if (!bno.begin_I2C()) {
    Serial.println("BNO08x not found!");
  } else {
    Serial.println("BNO08x OK");
    bno.enableReport(SH2_GAME_ROTATION_VECTOR);
  }
}

// read yaw in degrees (0..360) with Kalman filter
void imuUpdate(){
  sh2_SensorValue_t s;
  if (bno.getSensorEvent(&s)) {
    if (s.sensorId == SH2_GAME_ROTATION_VECTOR || s.sensorId == SH2_ROTATION_VECTOR) {
      float qw = s.un.rotationVector.real;
      float qx = s.un.rotationVector.i;
      float qy = s.un.rotationVector.j;
      float qz = s.un.rotationVector.k;
      float siny_cosp = 2.0f*(qw*qz + qx*qy);
      float cosy_cosp = 1.0f - 2.0f*(qy*qy + qz*qz);
      float yaw_rad = atan2f(siny_cosp, cosy_cosp);
      float raw_yaw = yaw_rad * 57.29577951308232f;
      if (raw_yaw < 0) raw_yaw += 360.0f;
      yaw_deg = kalmanYaw.updateEstimate(raw_yaw);
    }
  }
}

/* --------- ToF init & read --------- */

void initTOFs(){
  pinMode(XSHUT_FL, OUTPUT); pinMode(XSHUT_FR, OUTPUT);
  pinMode(XSHUT_DL, OUTPUT); pinMode(XSHUT_DR, OUTPUT);
  digitalWrite(XSHUT_FL, LOW); digitalWrite(XSHUT_FR, LOW);
  digitalWrite(XSHUT_DL, LOW); digitalWrite(XSHUT_DR, LOW);
  delay(10);

  Wire.begin();
  digitalWrite(XSHUT_FL, HIGH); delay(10);
  tofFL.begin(ADDR_FL);

  digitalWrite(XSHUT_FR, HIGH); delay(10);
  tofFR.begin(ADDR_FR);

  digitalWrite(XSHUT_DL, HIGH); delay(10);
  tofDL.begin(ADDR_DL);

  digitalWrite(XSHUT_DR, HIGH); delay(10);
  tofDR.begin(ADDR_DR);
}

uint16_t read_tof(Adafruit_VL53L0X &lox){
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);
  if (measure.RangeStatus != 4) return measure.RangeMilliMeter;
  return 0;
}

// Flood fill update logic (basic placeholder)
void flood_fill_update_explore() {
  // Example: just assign Manhattan distances
  for (int i = 0; i < MAZE_SIZE; i++) {
    for (int j = 0; j < MAZE_SIZE; j++) {
      dist[i][j] = abs(goalX - i) + abs(goalY - j);
    }
  }
}

int chooseNextDir() {
  int minDist = 9999;
  int bestDir = currentDir;

  // N
  if (currentY < MAZE_SIZE-1 && dist[currentX][currentY+1] < minDist) {
    minDist = dist[currentX][currentY+1];
    bestDir = 0;
  }
  // E
  if (currentX < MAZE_SIZE-1 && dist[currentX+1][currentY] < minDist) {
    minDist = dist[currentX+1][currentY];
    bestDir = 1;
  }
  // S
  if (currentY > 0 && dist[currentX][currentY-1] < minDist) {
    minDist = dist[currentX][currentY-1];
    bestDir = 2;
  }
  // W
  if (currentX > 0 && dist[currentX-1][currentY] < minDist) {
    minDist = dist[currentX-1][currentY];
    bestDir = 3;
  }

  return bestDir;
}

/* --------- Movement primitives --------- */
/* ... unchanged (moveDistanceCm, rotateDegIMU, flood fill, etc.) ... */

/* --------- Setup & Loop --------- */

void setup(){
  Serial.begin(115200);
  delay(200);

  for (int y=0;y<N;y++) for (int x=0;x<N;x++){ known_maze[y][x] = -1; flood[y][x] = 0xFFFF; visit_count[y][x] = 0; }
  known_maze[ry][rx] = 2;
  visit_count[ry][rx] = 1;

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

  front_thresh_mm = max(40.0f, (CELL_SIZE_MM/2.0f) - SENSOR_OFFSET_MM - 30.0f);
  side_thresh_mm  = max(40.0f, (CELL_SIZE_MM/2.0f) - 30.0f);

  Serial.println("setup done");
}

void loop(){
  updateWallFlags();
  applyWallsToKnown();
  flood_fill_update_explore();
  int nd = chooseNextDir();
  if (nd < 0){
    stopMotors();
    while(1){ delay(1000); }
  }
}