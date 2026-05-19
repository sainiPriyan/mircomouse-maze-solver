/*
  micromouse_esp32.ino
  Complete micro-mouse style program for ESP32:
   - Flood-fill exploration (frontier-seeded)
   - 4x ToF sensors (2 front, 2 diag ±45°) with XSHUT address assignment
   - PID centering while moving forward using front-left & front-right ToFs
   - Movement primitives (turn left/right/around, move forward by one cell)
   - Final path reconstruction and print to Serial
  Requires: Adafruit_VL53L0X library (install via Library Manager)
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <math.h>

/* ====== CONFIG ====== */

// Simulation mode: uses internal real_maze to simulate ToF returns.
// Set to 0 to run with actual VL53L0X hardware sensors.
#define SIMULATION 0

// Maze / cell geometry
#define N 16
#define CELL_SIZE_MM 250.0f
#define CELL_HALF_MM (CELL_SIZE_MM/2.0f)
#define SENSOR_OFFSET_MM 40.0f
#define SENSOR_LATERAL_MM 40.0f
#define WALL_CLEARANCE_MM 30.0f
#define NUM_SAMPLES 5
#define STABLE_COUNT 2

// Motion timing (calibrate these for your robot)
#define MOVE_CELL_MS 700     // ms to move forward one cell at baseSpeed (calibrate)
#define TURN90_MS    400     // ms to rotate ~90 degrees in place (calibrate)
#define TURN180_MS   (2*TURN90_MS)

// Motor pins (change to match your wiring)
const int LEFT_DIR1 = 16;
const int LEFT_DIR2 = 17;
const int LEFT_PWM_PIN = 4;

const int RIGHT_DIR1 = 5;
const int RIGHT_DIR2 = 18;
const int RIGHT_PWM_PIN = 2;

// PWM channels for ESP32 (ledc)
const int LEFT_PWM_CH = 0;
const int RIGHT_PWM_CH = 1;
const int PWM_FREQ = 20000;
const int PWM_RES = 8; // 8-bit resolution (0..255)

// PID (centering while moving forward)
float Kp = 0.5f;
float Ki = 0.01f;
float Kd = 1.2f;
int baseSpeed = 150;
int maxSpeed = 255;

// ToF / I2C pins and XSHUT pins for 4 sensors
// XSHUT pins: control sensor shutdown to assign unique I2C addresses
const int XSHUT_FL = 25; // front-left sensor XSHUT
const int XSHUT_FR = 26; // front-right
const int XSHUT_DL = 27; // diag-left45
const int XSHUT_DR = 14; // diag-right45

// ToF address constants (we'll assign these)
const uint8_t ADDR_FL = 0x30;
const uint8_t ADDR_FR = 0x31;
const uint8_t ADDR_DL = 0x32;
const uint8_t ADDR_DR = 0x33;

/* ====== GLOBALS ====== */

// Maze ground truth for simulation (1=wall,0=open,2=start,3=goal)
int real_maze[N][N] = {
  {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1},
  {1,2,0,0,0,0,0,0,0,1,1,1,1,1,1,1},
  {1,0,1,1,1,1,1,1,0,0,0,0,0,0,0,1},
  {1,0,0,0,0,0,0,1,0,1,1,1,1,1,0,1},
  {1,0,1,0,1,1,1,1,0,0,0,0,0,1,0,1},
  {1,0,1,0,0,0,1,1,1,1,1,1,0,1,0,1},
  {1,0,0,0,1,0,1,0,0,0,0,0,0,1,0,1},
  {1,0,1,0,0,3,1,0,1,1,1,1,1,1,0,1},
  {1,0,1,0,1,0,1,0,1,0,0,0,0,0,0,1},
  {1,0,1,0,1,0,1,0,1,0,1,1,1,1,1,1},
  {1,0,1,0,1,0,1,0,1,0,0,0,0,0,0,1},
  {1,0,1,0,1,0,1,1,1,1,1,1,1,1,0,1},
  {1,0,1,0,0,0,0,0,0,0,0,0,0,1,0,1},
  {1,1,1,1,1,1,1,1,1,1,1,0,0,1,0,1},
  {1,0,0,0,0,0,0,0,0,0,0,0,0,1,0,1},
  {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1}
};

// known_map: -1 unknown, 1 wall, 0 open, 2 start, 3 goal
int known_maze[N][N];
uint16_t flood[N][N];
uint16_t visit_count[N][N];

int16_t rx, ry; // robot cell coords
int8_t heading; // 0 N,1 E,2 S,3 W
int16_t prev_rx = -1, prev_ry = -1;

/* flood/queue */
#define INF 65535u
#define CAP (N*N)
typedef struct { int16_t x,y; } Point;
typedef struct { Point data[CAP]; int head,tail,count; } QueueCB;
static inline void q_init(QueueCB *q){ q->head=q->tail=q->count=0; }
static inline int q_empty(const QueueCB *q){ return q->count==0; }
static inline int q_full(const QueueCB *q){ return q->count==CAP; }
static inline int q_push(QueueCB *q,int16_t x,int16_t y){ if(q_full(q)) return 0; q->data[q->tail].x=x; q->data[q->tail].y=y; q->tail=(q->tail+1)%CAP; q->count++; return 1; }
static inline Point q_pop(QueueCB *q){ Point p={-1,-1}; if(q_empty(q)) return p; p=q->data[q->head]; q->head=(q->head+1)%CAP; q->count--; return p; }

/* ToF sensors (Adafruit objects) */
Adafruit_VL53L0X loxFL = Adafruit_VL53L0X();
Adafruit_VL53L0X loxFR = Adafruit_VL53L0X();
Adafruit_VL53L0X loxDL = Adafruit_VL53L0X();
Adafruit_VL53L0X loxDR = Adafruit_VL53L0X();

/* debounce structs */
typedef struct { int last_state; int stable_count; } Debounce;
Debounce db_front={-1,0}, db_left={-1,0}, db_right={-1,0};

/* wall flags */
int wall_front=0, wall_left=0, wall_right=0;

/* PID state */
float error_val=0, previousError=0, integral=0;

/* ====== FUNCTION DECLARATIONS ====== */
void motorSetup();
void driveMotorPins(int dir1, int dir2, int pwm_ch, int speed, bool forward);
void pwmSetup();
void stopMotors();
void moveForwardCell_withPID(void);
void turnLeft90(void);
void turnRight90(void);
void turnAround(void);

void init_sensors(void);
uint16_t read_tof_front_left_mm(void);
uint16_t read_tof_front_right_mm(void);
uint16_t read_tof_diag_left45_mm(void);
uint16_t read_tof_diag_right45_mm(void);

uint16_t sample_median(uint16_t (*readfunc)(void));
int debounced_state(uint16_t dist_mm, Debounce *db, float thresh_mm);
void wall_detection_init(void);
void update_wall_flags(void);
void apply_walls_to_known_maze(void);

void sense_walls_and_update_known(void);
void flood_fill_update_explore(void);
void flood_fill_update_from_goal(int goalx,int goaly);
int choose_next_move_and_step(void);
int reconstruct_path_from_to(int sx,int sy,int gx,int gy,int *pathx,int *pathy,int maxlen);
void print_known_map(void);
void find_start(int *sx,int *sy);

/* ====== SETUP ====== */
void setup() {
  Serial.begin(115200);
  delay(200);

  // initialize known_maze & visit_count
  for(int y=0;y<N;y++) for(int x=0;x<N;x++){ known_maze[y][x] = -1; visit_count[y][x]=0; }

  // motor pins and PWM
  motorSetup();
  pwmSetup();

  // sensors (only if hardware)
  if(!SIMULATION) init_sensors();

  // find start cell
  int sx=-1, sy=-1;
  find_start(&sx,&sy);
  if(sx==-1){ sx=1; sy=1; }
  rx = sx; ry = sy; heading = 2; // start facing south
  known_maze[ry][rx] = 2;
  visit_count[ry][rx] = 1;

  wall_detection_init();

  Serial.printf("Start at (%d,%d) heading %c\n", rx, ry, dirName[heading]);
  delay(200);
}

/* ====== MAIN LOOP ====== */
void loop() {
  static int step = 0;
  int goal_found = 0;
  int goalx=-1, goaly=-1;

  // Exploration loop
  while(!goal_found && step < 20000) {
    sense_walls_and_update_known();    // update known_maze using sensors
    flood_fill_update_explore();       // compute flood towards frontiers
    int movedir = choose_next_move_and_step();
    if(movedir == -1) {
      Serial.println("No move possible, stuck.");
      break;
    }

    step++;
    Serial.printf("Exploration step %04d: moved %c to (%d,%d)\n", step, "NESW"[movedir], rx, ry);

    // If we reached the true goal (only in SIMULATION)
    if(real_maze[ry][rx] == 3) {
      goal_found = 1;
      goalx = rx; goaly = ry;
      known_maze[goaly][goalx] = 3;
      Serial.printf("Goal discovered at (%d,%d) after %d steps\n", goalx, goaly, step);
      break;
    }

    if(step % 4 == 0) print_known_map();
  }

  if(!goal_found) {
    Serial.println("Exploration ended without goal.");
    while(1) delay(1000);
  }

  // Run 2: compute flood from discovered goal and reconstruct path
  flood_fill_update_from_goal(goalx, goaly);
  int pathx[N*N], pathy[N*N];
  int pathlen = reconstruct_path_from_to(rx, ry, goalx, goaly, pathx, pathy, N*N);
  if(pathlen < 0) { Serial.println("Failed to reconstruct path"); while(1) delay(1000); }

  Serial.printf("Path length = %d steps\n", pathlen-1);
  for(int i=0;i<pathlen;i++) Serial.printf(" -> (%d,%d)", pathx[i], pathy[i]);
  Serial.println();

  // Print final map with path overlay
  char maze_draw[N][N];
  for(int y=0;y<N;y++) for(int x=0;x<N;x++){
    if(known_maze[y][x] == -1) maze_draw[y][x] = '?';
    else if(known_maze[y][x] == 1) maze_draw[y][x] = '#';
    else if(known_maze[y][x] == 2) maze_draw[y][x] = 'S';
    else if(known_maze[y][x] == 3) maze_draw[y][x] = 'G';
    else maze_draw[y][x] = '.';
  }
  for(int i=0;i<pathlen;i++){
    int px = pathx[i], py = pathy[i];
    if(px>=0 && px<N && py>=0 && py<N) if(maze_draw[py][px] == '.' || maze_draw[py][px] == '?') maze_draw[py][px] = '*';
  }

  Serial.println("\n=== FINAL PATH ON KNOWN MAZE ===");
  for(int y=0;y<N;y++){
    for(int x=0;x<N;x++) Serial.printf("%c ", maze_draw[y][x]);
    Serial.println();
  }

  while(1) delay(1000); // done
}

/* ====== Motor / PWM helpers ====== */
void motorSetup() {
  pinMode(LEFT_DIR1, OUTPUT); pinMode(LEFT_DIR2, OUTPUT);
  pinMode(RIGHT_DIR1, OUTPUT); pinMode(RIGHT_DIR2, OUTPUT);
  // initial stop
  digitalWrite(LEFT_DIR1, LOW); digitalWrite(LEFT_DIR2, LOW);
  digitalWrite(RIGHT_DIR1, LOW); digitalWrite(RIGHT_DIR2, LOW);
}

void pwmSetup() {
  ledcSetup(LEFT_PWM_CH, PWM_FREQ, PWM_RES);
  ledcAttachPin(LEFT_PWM_PIN, LEFT_PWM_CH);
  ledcSetup(RIGHT_PWM_CH, PWM_FREQ, PWM_RES);
  ledcAttachPin(RIGHT_PWM_PIN, RIGHT_PWM_CH);
  // zero speed
  ledcWrite(LEFT_PWM_CH, 0);
  ledcWrite(RIGHT_PWM_CH, 0);
}

void driveMotorPins(int dir1, int dir2, int pwm_ch, int speed, bool forward) {
  digitalWrite(dir1, forward ? HIGH : LOW);
  digitalWrite(dir2, forward ? LOW : HIGH);
  int pw = constrain(speed, 0, maxSpeed);
  ledcWrite(pwm_ch, pw);
}

void stopMotors() {
  ledcWrite(LEFT_PWM_CH, 0);
  ledcWrite(RIGHT_PWM_CH, 0);
  digitalWrite(LEFT_DIR1, LOW); digitalWrite(LEFT_DIR2, LOW);
  digitalWrite(RIGHT_DIR1, LOW); digitalWrite(RIGHT_DIR2, LOW);
}

/* ====== Movement primitives (timed) ====== */

// Move forward one cell using PID based centering while moving
void moveForwardCell_withPID() {
  // Run motors forward for MOVE_CELL_MS, but adjust motor PWM inside loop using PID
  unsigned long t0 = millis();
  unsigned long t_end = t0 + MOVE_CELL_MS;
  previousError = 0; integral = 0;

  while(millis() < t_end) {
    // sample front-left and front-right ToFs
    uint16_t fl = sample_median(read_tof_front_left_mm);
    uint16_t fr = sample_median(read_tof_front_right_mm);
    // if invalid returns (0) treat as large
    if(fl == 0) fl = 0xFFFFu;
    if(fr == 0) fr = 0xFFFFu;

    // compute error: want left and right equal => error = right - left
    float err = (float)fr - (float)fl;
    integral += err;
    float derivative = err - previousError;
    float correction = Kp*err + Ki*integral + Kd*derivative;
    previousError = err;

    // convert correction into speed adjustment (scale)
    int leftSpeed = baseSpeed + (int)correction;
    int rightSpeed = baseSpeed - (int)correction;
    leftSpeed = constrain(leftSpeed, 0, maxSpeed);
    rightSpeed = constrain(rightSpeed, 0, maxSpeed);

    driveMotorPins(LEFT_DIR1, LEFT_DIR2, LEFT_PWM_CH, leftSpeed, true);
    driveMotorPins(RIGHT_DIR1, RIGHT_DIR2, RIGHT_PWM_CH, rightSpeed, true);

    delay(20); // control loop period ~20 ms
  }

  // final step: stop briefly then update logical robot position
  stopMotors();
  delay(50);

  prev_rx = rx; prev_ry = ry;
  rx += dx[heading];
  ry += dy[heading];
  if(rx >=0 && rx < N && ry >=0 && ry < N) visit_count[ry][rx]++;

  // small settle
  delay(50);
}

void turnLeft90() {
  // rotate in place left
  driveMotorPins(LEFT_DIR1, LEFT_DIR2, LEFT_PWM_CH, baseSpeed, false); // left backward
  driveMotorPins(RIGHT_DIR1, RIGHT_DIR2, RIGHT_PWM_CH, baseSpeed, true); // right forward
  delay(TURN90_MS);
  stopMotors();
  heading = (heading + 3) & 3;
  delay(80);
}

void turnRight90() {
  driveMotorPins(LEFT_DIR1, LEFT_DIR2, LEFT_PWM_CH, baseSpeed, true); // left forward
  driveMotorPins(RIGHT_DIR1, RIGHT_DIR2, RIGHT_PWM_CH, baseSpeed, false); // right backward
  delay(TURN90_MS);
  stopMotors();
  heading = (heading + 1) & 3;
  delay(80);
}

void turnAround() {
  driveMotorPins(LEFT_DIR1, LEFT_DIR2, LEFT_PWM_CH, baseSpeed, true);
  driveMotorPins(RIGHT_DIR1, RIGHT_DIR2, RIGHT_PWM_CH, baseSpeed, true);
  delay(TURN180_MS);
  stopMotors();
  heading = (heading + 2) & 3;
  delay(80);
}

/* ====== ToF / Wall detection ====== */

void init_sensors() {
  // configure XSHUT pins
  pinMode(XSHUT_FL, OUTPUT); pinMode(XSHUT_FR, OUTPUT); pinMode(XSHUT_DL, OUTPUT); pinMode(XSHUT_DR, OUTPUT);

  // shutdown all
  digitalWrite(XSHUT_FL, LOW); digitalWrite(XSHUT_FR, LOW); digitalWrite(XSHUT_DL, LOW); digitalWrite(XSHUT_DR, LOW);
  delay(10);

  Wire.begin(); // default SDA=21, SCL=22

  // bring up FL, assign address ADDR_FL
  digitalWrite(XSHUT_FL, HIGH); delay(10);
  if(!loxFL.begin(ADDR_FL)) { Serial.println("Failed to boot FL"); while(1) delay(1000); }
  Serial.println("FL ready");

  // bring up FR, assign address ADDR_FR
  digitalWrite(XSHUT_FR, HIGH); delay(10);
  if(!loxFR.begin(ADDR_FR)) { Serial.println("Failed to boot FR"); while(1) delay(1000); }
  Serial.println("FR ready");

  // bring up DL, assign address ADDR_DL
  digitalWrite(XSHUT_DL, HIGH); delay(10);
  if(!loxDL.begin(ADDR_DL)) { Serial.println("Failed to boot DL"); while(1) delay(1000); }
  Serial.println("DL ready");

  // bring up DR, assign address ADDR_DR
  digitalWrite(XSHUT_DR, HIGH); delay(10);
  if(!loxDR.begin(ADDR_DR)) { Serial.println("Failed to boot DR"); while(1) delay(1000); }
  Serial.println("DR ready");
}

// In simulation mode we raycast into real_maze to produce mm distances
#if SIMULATION
float deg2rad(float d){ return d * (3.14159265358979323846f/180.0f); }
static uint16_t simulate_tof_mm(float angle_deg, float lateral_offset_mm) {
  float cell_mm = CELL_SIZE_MM;
  float world_x_mm = (rx + 0.5f) * cell_mm;
  float world_y_mm = (ry + 0.5f) * cell_mm;

  float heading_deg = 0.0f;
  if(heading == 0) heading_deg = -90.0f;
  else if(heading == 1) heading_deg = 0.0f;
  else if(heading == 2) heading_deg = 90.0f;
  else heading_deg = 180.0f;

  float sensor_angle_world = heading_deg + angle_deg;
  float sensor_angle_rad = deg2rad(sensor_angle_world);
  float heading_rad = deg2rad(heading_deg);

  float ox = world_x_mm + SENSOR_OFFSET_MM * cosf(heading_rad) - lateral_offset_mm * sinf(heading_rad);
  float oy = world_y_mm + SENSOR_OFFSET_MM * sinf(heading_rad) + lateral_offset_mm * cosf(heading_rad);

  const float step_mm = 5.0f;
  const float max_mm = N * CELL_SIZE_MM * 2.0f;
  float dxr = cosf(sensor_angle_rad);
  float dyr = sinf(sensor_angle_rad);
  float dist = 0.0f;
  while(dist < max_mm){
    float px = ox + dxr * dist;
    float py = oy + dyr * dist;
    int gx = (int)(px / CELL_SIZE_MM);
    int gy = (int)(py / CELL_SIZE_MM);
    if(gx < 0 || gx >= N || gy < 0 || gy >= N) return (uint16_t)dist;
    if(real_maze[gy][gx] == 1) return (uint16_t)dist;
    dist += step_mm;
  }
  return (uint16_t)max_mm;
}
#endif

uint16_t read_tof_front_left_mm(void) {
#if SIMULATION
  return simulate_tof_mm(0.0f, -SENSOR_LATERAL_MM);
#else
  VL53L0X_RangingMeasurementData_t measure;
  loxFL.rangingTest(&measure, false);
  if(measure.RangeStatus != 4) return measure.RangeMilliMeter;
  return 0;
#endif
}

uint16_t read_tof_front_right_mm(void) {
#if SIMULATION
  return simulate_tof_mm(0.0f, SENSOR_LATERAL_MM);
#else
  VL53L0X_RangingMeasurementData_t measure;
  loxFR.rangingTest(&measure, false);
  if(measure.RangeStatus != 4) return measure.RangeMilliMeter;
  return 0;
#endif
}

uint16_t read_tof_diag_left45_mm(void) {
#if SIMULATION
  return simulate_tof_mm(-45.0f, 0.0f);
#else
  VL53L0X_RangingMeasurementData_t measure;
  loxDL.rangingTest(&measure, false);
  if(measure.RangeStatus != 4) return measure.RangeMilliMeter;
  return 0;
#endif
}

uint16_t read_tof_diag_right45_mm(void) {
#if SIMULATION
  return simulate_tof_mm(45.0f, 0.0f);
#else
  VL53L0X_RangingMeasurementData_t measure;
  loxDR.rangingTest(&measure, false);
  if(measure.RangeStatus != 4) return measure.RangeMilliMeter;
  return 0;
#endif
}

/* median sampling */
uint16_t sample_median(uint16_t (*readfunc)(void)) {
  uint16_t s[NUM_SAMPLES];
  for(int i=0;i<NUM_SAMPLES;i++){
    s[i] = readfunc();
    delay(2);
  }
  // insertion sort
  for(int i=1;i<NUM_SAMPLES;i++){
    uint16_t key = s[i]; int j=i-1;
    while(j>=0 && s[j] > key){ s[j+1]=s[j]; j--; }
    s[j+1] = key;
  }
  return s[NUM_SAMPLES/2];
}

/* debounce */
int debounced_state(uint16_t dist_mm, Debounce *db, float thresh_mm) {
  int state = (dist_mm <= (uint16_t)(thresh_mm + 0.5f)) ? 1 : 0;
  if(state == db->last_state) db->stable_count++;
  else { db->last_state = state; db->stable_count = 1; }
  if(db->stable_count >= STABLE_COUNT) return state;
  return db->last_state;
}

/* thresholds */
float front_thresh_mm = 0.0f;
float side_thresh_mm = 0.0f;

void wall_detection_init(void) {
  float default_front = CELL_HALF_MM - SENSOR_OFFSET_MM - WALL_CLEARANCE_MM;
  if(default_front < 20.0f) default_front = 20.0f;
  front_thresh_mm = default_front;
  float default_side = CELL_HALF_MM - WALL_CLEARANCE_MM;
  if(default_side < 20.0f) default_side = 20.0f;
  side_thresh_mm = default_side;
  Serial.printf("Wall thresholds: front=%.1fmm side=%.1fmm\n", front_thresh_mm, side_thresh_mm);
}

/* update wall flags */
void update_wall_flags(void) {
  uint16_t fL = sample_median(read_tof_front_left_mm);
  uint16_t fR = sample_median(read_tof_front_right_mm);
  uint16_t dL = sample_median(read_tof_diag_left45_mm);
  uint16_t dR = sample_median(read_tof_diag_right45_mm);

  if(fL == 0) fL = 0xFFFFu;
  if(fR == 0) fR = 0xFFFFu;
  if(dL == 0) dL = 0xFFFFu;
  if(dR == 0) dR = 0xFFFFu;

  uint16_t front_min = (fL < fR) ? fL : fR;
  const float COS45 = 0.7071067811865476f;
  float left_perp = (dL >= 0xFFFEu) ? 99999.0f : (float)dL * COS45;
  float right_perp = (dR >= 0xFFFEu) ? 99999.0f : (float)dR * COS45;

  wall_front = debounced_state(front_min, &db_front, front_thresh_mm);
  wall_left  = debounced_state((uint16_t)left_perp, &db_left, side_thresh_mm);
  wall_right = debounced_state((uint16_t)right_perp, &db_right, side_thresh_mm);

  // debug:
  // Serial.printf("fL=%u fR=%u dL=%u dR=%u | front_min=%u left_perp=%.1f right_perp=%.1f | walls FLR=%d%d%d\n",
  //   fL,fR,dL,dR, front_min, left_perp, right_perp, wall_front, wall_left, wall_right);
}

/* apply wall flags to known_maze */
void apply_walls_to_known_maze(void) {
  int rel[3] = {heading, (heading+3)%4, (heading+1)%4};
  int flags[3] = {wall_front, wall_left, wall_right};
  for(int i=0;i<3;i++){
    int d = rel[i];
    int nx = rx + dx[d], ny = ry + dy[d];
    if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
    if(flags[i]) known_maze[ny][nx] = 1;
    else if(known_maze[ny][nx] == -1) known_maze[ny][nx] = 0;
  }

  if(wall_front && wall_right){
    int d = (heading+1)%4;
    int fx = rx + dx[heading], fy = ry + dy[heading];
    int bx = fx + dx[d], by = fy + dy[d];
    if(bx>=0 && bx<N && by>=0 && by<N) known_maze[by][bx] = 1;
  }
  if(wall_front && wall_left){
    int d = (heading+3)%4;
    int fx = rx + dx[heading], fy = ry + dy[heading];
    int bx = fx + dx[d], by = fy + dy[d];
    if(bx>=0 && bx<N && by>=0 && by<N) known_maze[by][bx] = 1;
  }
}

/* wrapper that senses walls and updates known_maze */
void sense_walls_and_update_known(void) {
  // mark current cell as known
  if(real_maze[ry][rx] == 2) known_maze[ry][rx] = 2;
  else if(real_maze[ry][rx] == 3) known_maze[ry][rx] = 3;
  else known_maze[ry][rx] = 0;

  // update walls
  update_wall_flags();
  apply_walls_to_known_maze();
}

/* ====== Flood fill (explore & goal) - queue based ====== */
void flood_fill_update_explore(void) {
  QueueCB q; q_init(&q);
  for(int y=0;y<N;y++) for(int x=0;x<N;x++) flood[y][x] = INF;

  int frontier_count = 0;
  for(int y=0;y<N;y++) for(int x=0;x<N;x++){
    int cell = known_maze[y][x];
    if(cell == 0 || cell == 2 || cell == 3){
      int adjUnknown = 0;
      for(int d=0; d<4; d++){
        int nx = x + dx[d], ny = y + dy[d];
        if(nx<0||nx>=N||ny<0||ny>=N) continue;
        if(known_maze[ny][nx] == -1){ adjUnknown = 1; break; }
      }
      if(adjUnknown){
        flood[y][x] = 0;
        q_push(&q,x,y);
        frontier_count++;
      }
    }
  }

  if(frontier_count == 0){
    int c0 = N/2 - 1, c1 = N/2;
    for(int yy=c0; yy<=c1; yy++) for(int xx=c0; xx<=c1; xx++){
      flood[yy][xx] = 0;
      q_push(&q, xx, yy);
    }
  }

  while(!q_empty(&q)){
    Point p = q_pop(&q);
    int cx = p.x, cy = p.y;
    uint16_t cost = flood[cy][cx];
    for(int d=0; d<4; d++){
      int nx = cx + dx[d], ny = cy + dy[d];
      if(nx<0||nx>=N||ny<0||ny>=N) continue;
      if(known_maze[ny][nx] == 1) continue;
      if(flood[ny][nx] > cost + 1){
        flood[ny][nx] = cost + 1;
        q_push(&q, nx, ny);
      }
    }
  }
}

void flood_fill_update_from_goal(int goalx, int goaly) {
  QueueCB q; q_init(&q);
  for(int y=0;y<N;y++) for(int x=0;x<N;x++) flood[y][x] = INF;
  flood[goaly][goalx] = 0;
  q_push(&q, goalx, goaly);
  while(!q_empty(&q)){
    Point p = q_pop(&q);
    int cx = p.x, cy = p.y; uint16_t cost = flood[cy][cx];
    for(int d=0; d<4; d++){
      int nx = cx + dx[d], ny = cy + dy[d];
      if(nx<0||nx>=N||ny<0||ny>=N) continue;
      if(known_maze[ny][nx] != 0 && known_maze[ny][nx] != 2 && known_maze[ny][nx] != 3) continue;
      if(flood[ny][nx] > cost + 1){
        flood[ny][nx] = cost + 1;
        q_push(&q, nx, ny);
      }
    }
  }
}

/* ====== Choose next move & perform physical actions ====== */
int choose_next_move_and_step(void) {
  int bestd = -1; int bestScore = 100000000; int candidate_found = 0;
  for(int d=0; d<4; d++){
    int nx = rx + dx[d], ny = ry + dy[d];
    if(nx<0||nx>=N||ny<0||ny>=N) continue;
    if(known_maze[ny][nx] == 1) continue;
    if(prev_rx == nx && prev_ry == ny) continue;
    candidate_found = 1;
    int penalty = turn_penalty_func(heading, d);
    int isFrontier = 0;
    if(known_maze[ny][nx] == 0 || known_maze[ny][nx] == 2 || known_maze[ny][nx] == 3){
      for(int dd=0; dd<4; dd++){
        int fx = nx + dx[dd], fy = ny + dy[dd];
        if(fx<0||fx>=N||fy<0||fy>=N) continue;
        if(known_maze[fy][fx] == -1){ isFrontier = 1; break; }
      }
    }
    int frontierBoost = isFrontier ? -20000 : 0;
    int visitPenalty = visit_count[ny][nx] * 200;
    int score = (int)flood[ny][nx]*100 + penalty*20 + visitPenalty + frontierBoost;
    if(bestd == -1 || score < bestScore){ bestScore = score; bestd = d; }
  }

  if(!candidate_found){
    for(int d=0; d<4; d++){
      int nx = rx + dx[d], ny = ry + dy[d];
      if(nx<0||nx>=N||ny<0||ny>=N) continue;
      if(known_maze[ny][nx] == 1) continue;
      int penalty = turn_penalty_func(heading, d);
      int isFrontier = 0;
      if(known_maze[ny][nx] == 0 || known_maze[ny][nx] == 2 || known_maze[ny][nx] == 3){
        for(int dd=0; dd<4; dd++){
          int fx = nx + dx[dd], fy = ny + dy[dd];
          if(fx<0||fx>=N||fy<0||fy>=N) continue;
          if(known_maze[fy][fx] == -1){ isFrontier = 1; break; }
        }
      }
      int frontierBoost = isFrontier ? -20000 : 0;
      int visitPenalty = visit_count[ny][nx] * 200;
      int score = (int)flood[ny][nx]*100 + penalty*20 + visitPenalty + frontierBoost;
      if(bestd == -1 || score < bestScore){ bestScore = score; bestd = d; }
    }
  }

  if(bestd == -1) return -1;
  int delta = (bestd - heading + 4) % 4;
  if(delta == 1) turnRight90();
  else if(delta == 2) turnAround();
  else if(delta == 3) turnLeft90();
  // move forward with PID-centering
  moveForwardCell_withPID();
  return heading;
}

/* ====== Reconstruct path ====== */
int reconstruct_path_from_to(int sx,int sy,int gx,int gy,int *pathx,int *pathy,int maxlen) {
  int len = 0; int cx = sx, cy = sy;
  if(flood[cy][cx] >= INF) return -1;
  pathx[len]=cx; pathy[len]=cy; len++;
  while(!(cx==gx && cy==gy) && len<maxlen){
    int bestd=-1; uint16_t bestv = flood[cy][cx];
    for(int d=0; d<4; d++){
      int nx=cx+dx[d], ny=cy+dy[d];
      if(nx<0||nx>=N||ny<0||ny>=N) continue;
      if(known_maze[ny][nx] != 0 && known_maze[ny][nx] != 2 && known_maze[ny][nx] != 3) continue;
      if(flood[ny][nx] < bestv){ bestv = flood[ny][nx]; bestd = d; }
    }
    if(bestd == -1) return -1;
    cx += dx[bestd]; cy += dy[bestd];
    pathx[len]=cx; pathy[len]=cy; len++;
  }
  return len;
}

/* ====== Utility & print ====== */
void print_known_map(void) {
  Serial.println("Known map (R=robot,S=start,G=goal,#=wall, .=free, ?=unknown)");
  for(int y=0;y<N;y++){
    String line="";
    for(int x=0;x<N;x++){
      if(x==rx && y==ry){ line += "R "; continue; }
      int v = known_maze[y][x];
      if(v==-1) line += "? ";
      else if(v==1) line += "# ";
      else if(v==2) line += "S ";
      else if(v==3) line += "G ";
      else line += ". ";
    }
    Serial.println(line);
  }
  Serial.println();
}

void find_start(int *sx,int *sy){
  for(int y=0;y<N;y++) for(int x=0;x<N;x++) if(real_maze[y][x] == 2){ *sx=x; *sy=y; return; }
  *sx = 1; *sy = 1;
}
