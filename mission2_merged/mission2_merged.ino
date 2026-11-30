/* =============================================================================
 *  kaboat-usv : 미션 2 - 부표 충돌 회피
 *  아두이노 UNO / L9110S 1개 / TT모터 2개 / HC-SR04 4개 / MPU6050(GY-521)
 *
 *  !!! 안전 경고 !!!
 *  전원(배터리 또는 USB)을 연결한 시점부터 START_DELAY_MS(10초) 뒤에
 *  모터가 "자동으로" 돈다. 업로드 직후에도 10초 뒤에 돈다.
 *  프로펠러 주변에 손이나 물체를 두지 말 것.
 *
 *  실행 순서
 *   1) 업로드 -> USB 뽑기 -> 배를 수조에 벽과 나란히 놓기 -> 배터리 연결
 *   2) 10초 대기 (이 동안 배를 건드리지 않는다)
 *   3) IMU 오프셋 보정(2~3초) -> 주행 시작
 *   4) 보정이 끝난 순간의 방향이 0도이고, 이것이 "가고자 하는 방향"이다
 *   5) MISSION_TIME_LIMIT_MS 가 지나면 정지한다 (도착 판정은 아직 없음)
 *
 *  동작 : STRAIGHT -> (APPROACH) -> AVOID_TURN -> PASS_OBSTACLE -> RECOVER -> ...
 *
 *  미검증 항목 (수조에서 조정)
 *   - TURN_TOL_DEG / TURN_HOLD_MS / TURN_TIMEOUT_MS (새로 넣은 값)
 *   - REVERSE_GAIN (역회전 추력 보정. 지금은 1.0 = 보정 없음)
 *   - MISSION_TIME_LIMIT_MS
 *   - RECOVER_TOL_DEG / APPROACH_EXIT_MARGIN_CM
 * ========================================================================== */

#include <Wire.h>
#include <MPU6050_light.h>
#include <math.h>

MPU6050 mpu(Wire);

/* =============================================================================
 *  1. 하드웨어 (확정, 변경 금지)
 * ========================================================================== */
const byte RA = 5, RB = 6;      // 오른쪽 모터 (L9110S)
const byte LA = 9, LB = 10;     // 왼쪽 모터   (L9110S)

const int  YAW_SIGN = -1;       // 시계방향이 + 가 되도록 하는 부호

// 초음파 : 0=전방A, 1=좌측 대각선, 2=우측 대각선, 3=전방B(A 옆 5cm)
const byte TRIG[4] = {7, 2, 4, 11};
const byte ECHO[4] = {8, 3, 12, 13};
const byte S_FRONT_A = 0, S_LEFT = 1, S_RIGHT = 2, S_FRONT_B = 3;

// 전진 PWM을 IA/IB 중 어디에 줄지 (미션 1에서 검증된 값)
const bool REVERSE_LEFT  = true;
const bool REVERSE_RIGHT = true;

/* =============================================================================
 *  2. 속도 / 출력 (4절 표)
 * ========================================================================== */
const int MAX_PWM         = 220; // 안전 상한. 이 위로는 어떤 경우에도 안 나간다
const int BASE_PWM        = 130; // 직진 속도. 부표를 못 피하고 스치면 내림(110)
const int SLOW_PWM        = 110; // 감속 속도. 물살에 밀려 멈추면 올림
const int MIN_FORWARD_PWM = 100; // 전진 중 안쪽(느린 쪽) 모터 하한.
                                 //   이보다 낮으면 그쪽 프로펠러가 물에서 안 돈다
const int TURN_PWM        = 150; // 제자리 회전 최대. 너무 빨리 돌아 넘치면 내림
const int MIN_TURN_PWM    = 110; // 제자리 회전 최소. 8절-5 : 100 이하로 내리지 말 것
const int MIN_RUN_PWM     = 80;  // 물에서 프로펠러가 겨우 도는 값.
                                 //   부호가 바뀔 때 여기서 바로 건너뛴다 (8절-3)
const int RAMP_STEP       = 25;  // RAMP_INTERVAL_MS 마다 바꾸는 PWM 폭.
                                 //   급가속으로 배가 흔들리면 내림
const unsigned long RAMP_INTERVAL_MS = 30;

// 역회전 추력 보정 (미검증, 수조에서 조정)
// 2절 사실 : 역회전은 정회전보다 약해서 같은 PWM이면 체감이 절반 수준이다.
// 제자리 회전이 아니라 호를 그리며 돌면 1.2 ~ 1.4 로 올린다.
// 지금은 기존 동작과 같게 하려고 1.0(보정 없음)으로 둔다.
const float REVERSE_GAIN = 1.0f;

/* =============================================================================
 *  3. 방향 제어 (4절 표)
 * ========================================================================== */
const int   H_LIMIT         = 20;   // 전진 중 좌우 PWM 차이 상한.
                                    //   직진이 뱀처럼 흔들리면 내림, 안 돌아오면 올림
const int   RECOVER_H_LIMIT = 25;   // 복귀 중 상한 (조금 더 세게 돌아오게)
const float KP = 3.5f;              // 방향 P
const float KI = 0.0f;              // 방향 I (지금 안 씀. 한쪽으로 꾸준히 밀리면 0.1부터)
const float KD = 2.5f;              // 방향 D (회전 속도 브레이크). 흔들리면 올림
const float I_LIMIT = 50.0f;        // KI를 켤 때의 적분 상한 (와인드업 방지)

/* =============================================================================
 *  4. 거리 판단 (4절 표)
 * ========================================================================== */
const int DETECT_DISTANCE     = 15; // 이 안이면 감속(APPROACH)
const int AVOID_DISTANCE      = 30; // 이 안이면 꺾기 시작.
                                    //   8절-9 : 20 밑으로 내리지 말 것, 40은 너무 멂
const int NEAR_DISTANCE       = 10; // 이 안이면 재판단 최소 간격을 무시하고 즉시 재판단
const int SIDE_AVOID_DISTANCE = 10; // 옆 대각선이 이 안이면 반대쪽으로 꺾는다
const int SIDE_CLEAR_DISTANCE = 15; // "그쪽으로 피할 공간이 있다" 기준
const int FAR_DISTANCE        = 400;// 에코가 없을 때 쓰는 값 = "아무것도 없다(멀다)".
                                    //   8절-1,2 : 절대 오류나 "막힘"으로 쓰지 말 것

/* =============================================================================
 *  5. 꺾는 각도 (4절 표 / 3절 각도표)
 *   AVOID_DISTANCE 에서 AVOID_ANGLE_MIN 으로 시작해
 *   AVOID_STEP_CM 가까워질 때마다 AVOID_ANGLE_STEP 씩 더 꺾는다
 *   30cm=25도 25cm=30도 20cm=35도 15cm=40도 10cm=45도 5cm=50도
 * ========================================================================== */
const int AVOID_ANGLE_MIN  = 25;  // 처음 꺾는 각도. 부표를 스치면 올림(30)
const int AVOID_ANGLE_MAX  = 60;  // 한 번에 꺾는 각도 상한
const int AVOID_ANGLE_STEP = 5;   // AVOID_STEP_CM 마다 더 꺾는 양
const int AVOID_STEP_CM    = 5;
const int MAX_DEVIATION_ANGLE = 90; // 원래 방향(0도)에서 벗어날 수 있는 한계

/* =============================================================================
 *  6. 시간 (4절 표 + 새로 넣은 값)
 * ========================================================================== */
const unsigned long AVOID_HOLD_TIME    = 5000; // 꺾은 방향을 최소 이만큼 유지.
                                               //   부표 꼬리를 치면 올림(6000)
const unsigned long CLEAR_HOLD_TIME    = 1000; // 앞이 비었음을 이만큼 유지해야 복귀
const unsigned long RETRIGGER_MIN_TIME = 1200; // 회피 재판단 최소 간격 (8절-8 와리가리 방지)
const unsigned long START_DELAY_MS     = 10000;// 전원 연결 후 출발까지 대기
const unsigned long PRINT_INTERVAL_MS  = 250;  // 시리얼 출력 주기

// --- 아래 4개는 이번에 새로 넣은 값 (미검증, 수조에서 조정) ---
const float         TURN_TOL_DEG   = 8.0f;  // 회전 완료 허용 오차.
                                            //   목표 근처에서 계속 떨면 10~12로 올림
const unsigned long TURN_HOLD_MS   = 250;   // 허용 오차 안에서 이만큼 유지되면 완료
const unsigned long TURN_TIMEOUT_MS= 4000;  // 회전이 이 시간을 넘으면 포기하고 전진.
                                            //   (멈추지 않는다. 멈추면 미션이 끝난다)
const unsigned long MISSION_TIME_LIMIT_MS = 45000; // 전체 제한 시간.
                                            //   수조 2m를 PWM 130으로 가는 데 걸리는
                                            //   시간 + 회피 여유로 잡은 값

const float RECOVER_TOL_DEG = 10.0f; // 복귀 완료 허용 오차 (미검증)
const int   APPROACH_EXIT_MARGIN_CM = 5; // APPROACH에서 빠져나올 때의 여유(히스테리시스)

/* =============================================================================
 *  7. 기능 스위치
 * ========================================================================== */
const bool USE_WALL_STOP = false;  // 벽을 보고 멈추는 기능.
                                   // 8절-7 : 좁은 수조에서는 부표 옆을 지날 때도
                                   // 조건이 맞아 자꾸 멈춘다. 반드시 false로 둔다.
const int  WALL_STOP_DISTANCE = 25; // USE_WALL_STOP 이 true일 때만 쓰임

/* =============================================================================
 *  8. 초음파 측정
 * ========================================================================== */
const unsigned long PING_INTERVAL_MS = 50;    // 센서 하나 쏘고 다음까지의 간격(상호 간섭 방지)
const unsigned long PING_TIMEOUT_US  = 20000; // 약 3.4m

// 읽는 순서 : 전방을 두 번에 한 번씩 보게 섞는다 (전방 갱신 주기 100ms)
const byte PING_ORDER[4] = {S_FRONT_A, S_LEFT, S_FRONT_B, S_RIGHT};

/* =============================================================================
 *  9. 상태
 * ========================================================================== */
enum State {
  STRAIGHT = 0,      // 원래 방향(0도)을 유지하며 직진
  APPROACH,          // 전방 DETECT_DISTANCE 이내 : 속도만 줄임
  AVOID_TURN,        // 제자리에서 목표 각도까지 꺾음 (한쪽 역회전)
  PASS_OBSTACLE,     // 꺾은 방향을 유지하며 전진
  RECOVER,           // 원래 방향(0도)으로 복귀
  FINISHED,          // 제한 시간 종료
  ERROR_STOP         // IMU/I2C 복구 실패
};
State state = STRAIGHT;

const char* stateName(State s) {
  switch (s) {
    case STRAIGHT:      return "STRAIGHT";
    case APPROACH:      return "APPROACH";
    case AVOID_TURN:    return "AVOID_TURN";
    case PASS_OBSTACLE: return "PASS";
    case RECOVER:       return "RECOVER";
    case FINISHED:      return "FINISHED";
    default:            return "ERROR_STOP";
  }
}

/* =============================================================================
 *  10. 전역 변수
 * ========================================================================== */
// 센서
int  dist[4]     = {FAR_DISTANCE, FAR_DISTANCE, FAR_DISTANCE, FAR_DISTANCE};
int  buf[4][3];                       // 센서별 최근 3개 (중앙값용)
byte bufIdx[4]   = {0, 0, 0, 0};
byte pingSlot    = 0;                 // PING_ORDER 인덱스
unsigned long lastPingMs = 0;
int  frontDist   = FAR_DISTANCE;      // 전방A/B 중 가까운 값

// IMU
float yaw = 0.0f, gyroZ = 0.0f, yawZero = 0.0f;
unsigned long imuRetryAt = 0;
byte  imuFailCount = 0;

// 방향 제어
float headingTarget = 0.0f;           // 지금 유지하려는 방향
float iTerm = 0.0f;
const float BASE_HEADING = 0.0f;      // 원래 가고자 하는 방향

// 모터
int wantL = 0, wantR = 0;             // 목표 PWM (부호 있음, + = 전진)
int outL  = 0, outR  = 0;             // 실제 PWM (부호 있음)
unsigned long lastRampMs = 0;

// 회피
int   avoidDir  = 0;                  // +1 = 시계(우), -1 = 반시계(좌)
float turnSpan  = 0.0f;               // 회전을 시작할 때의 전체 오차 크기
unsigned long lastAvoidMs   = 0;      // 마지막 회피 판단 시각
unsigned long turnHoldStart = 0;
unsigned long clearStart    = 0;
unsigned long stateEnterMs  = 0;
unsigned long missionStartMs= 0;
unsigned long lastPrintMs   = 0;

/* =============================================================================
 *  11. 기본 유틸
 * ========================================================================== */
// -180 ~ +180 으로 정규화
float normalizeAngle(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

int median3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

/* =============================================================================
 *  12. 초음파
 * ========================================================================== */
// 에코가 없으면 FAR_DISTANCE("아무것도 없다")를 돌려준다.
// 8절-1 : 절대 -1이나 오류로 처리하지 않는다. 부표는 반사가 약해 자주 놓친다.
int readUltrasonic(byte idx) {
  digitalWrite(TRIG[idx], LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG[idx], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG[idx], LOW);

  unsigned long us = pulseIn(ECHO[idx], HIGH, PING_TIMEOUT_US);
  if (us == 0) return FAR_DISTANCE;              // 에코 없음 = 비어 있음
  int cm = (int)(us * 0.0343f / 2.0f);
  if (cm <= 1 || cm > FAR_DISTANCE) return FAR_DISTANCE;
  return cm;
}

// 한 번에 하나씩만 쏜다. 전방은 두 번에 한 번씩 갱신된다.
void updateSensors() {
  unsigned long now = millis();
  if (now - lastPingMs < PING_INTERVAL_MS) return;
  lastPingMs = now;

  byte idx = PING_ORDER[pingSlot];
  pingSlot = (pingSlot + 1) % 4;

  buf[idx][bufIdx[idx]] = readUltrasonic(idx);
  bufIdx[idx] = (bufIdx[idx] + 1) % 3;
  dist[idx] = median3(buf[idx][0], buf[idx][1], buf[idx][2]);  // 물결/기포 대비

  // 전방 센서 두 개 중 가까운 값을 전방 거리로 쓴다
  frontDist = min(dist[S_FRONT_A], dist[S_FRONT_B]);
}

/* =============================================================================
 *  13. 모터
 * ========================================================================== */
// pwm > 0 전진, < 0 후진, 0 정지
void setMotorSigned(byte a, byte b, int pwm, bool reverse) {
  int mag = constrain(abs(pwm), 0, MAX_PWM);
  if (mag == 0) { digitalWrite(a, LOW); digitalWrite(b, LOW); return; }
  bool forward = (pwm > 0);
  // reverse=true 이면 전진 PWM이 b핀으로 간다
  byte pwmPin   = (forward != reverse) ? a : b;
  byte groundPin= (forward != reverse) ? b : a;
  digitalWrite(groundPin, LOW);
  analogWrite(pwmPin, mag);
}

void stopMotors() {
  digitalWrite(LA, LOW); digitalWrite(LB, LOW);
  digitalWrite(RA, LOW); digitalWrite(RB, LOW);
  outL = 0; outR = 0; wantL = 0; wantR = 0;
}

// 부호가 바뀔 때 0에서 머무르지 않고 MIN_RUN_PWM <-> -MIN_RUN_PWM 로 건너뛴다 (8절-3)
int rampOne(int cur, int want) {
  if (cur > 0 && want < 0) {
    if (cur > MIN_RUN_PWM) return max(cur - RAMP_STEP, MIN_RUN_PWM);
    return -MIN_RUN_PWM;                       // 바로 건너뜀
  }
  if (cur < 0 && want > 0) {
    if (cur < -MIN_RUN_PWM) return min(cur + RAMP_STEP, -MIN_RUN_PWM);
    return MIN_RUN_PWM;
  }
  if (want > cur) return min(cur + RAMP_STEP, want);
  if (want < cur) return max(cur - RAMP_STEP, want);
  return cur;
}

void driveMotors() {
  unsigned long now = millis();
  if (now - lastRampMs >= RAMP_INTERVAL_MS) {
    lastRampMs = now;
    outL = rampOne(outL, wantL);
    outR = rampOne(outR, wantR);
  }
  setMotorSigned(LA, LB, outL, REVERSE_LEFT);
  setMotorSigned(RA, RB, outR, REVERSE_RIGHT);
}

/* =============================================================================
 *  14. 방향 제어 (전진)
 * ========================================================================== */
// 목표 방향을 유지하며 전진. 좌우 차이는 hLimit 까지만.
void headingHold(float targetDeg, int base, int hLimit) {
  float e = normalizeAngle(targetDeg - yaw);

  if (KI > 0.0f) {                       // 지금은 KI=0 이라 동작하지 않는다
    iTerm += e * 0.02f;
    iTerm = constrain(iTerm, -I_LIMIT, I_LIMIT);
  }
  float u = KP * e + KI * iTerm - KD * gyroZ;   // D는 회전 속도로 건다
  int h = constrain((int)roundf(u), -hLimit, hLimit);

  int l = base + h;
  int r = base - h;
  // 안쪽(느린 쪽) 모터가 물에서 멈추지 않게 하한을 둔다
  l = constrain(l, MIN_FORWARD_PWM, MAX_PWM);
  r = constrain(r, MIN_FORWARD_PWM, MAX_PWM);
  wantL = l;
  wantR = r;
}

/* =============================================================================
 *  15. 제자리 회전
 * ========================================================================== */
// 8절-6 : 목표 절반까지는 최대로 돌린다. 꺾자마자 줄이면 제때 안 꺾인다.
// 8절-4 : 넘쳤을 때 모터를 끄지 않는다. 오차 부호가 뒤집히면 반대로 돌려 브레이크.
// 8절-5 : 출력 크기는 항상 MIN_TURN_PWM 이상.
int turnControl(float e) {
  float a = fabs(e);
  float half = turnSpan * 0.5f;
  int mag;
  if (half <= 1.0f || a >= half) {
    mag = TURN_PWM;                                   // 절반 지점까지는 최대
  } else {
    float r = a / half;                               // 1 -> 0
    mag = MIN_TURN_PWM + (int)((TURN_PWM - MIN_TURN_PWM) * r);
  }
  mag = constrain(mag, MIN_TURN_PWM, TURN_PWM);
  return (e >= 0.0f) ? mag : -mag;                    // + = 시계방향
}

// power > 0 : 시계방향 (왼쪽 전진 + 오른쪽 역회전)
void turnInPlace(int power) {
  int fwd = constrain(abs(power), 0, MAX_PWM);
  int rev = constrain((int)(abs(power) * REVERSE_GAIN), 0, MAX_PWM); // 역회전 보정
  if (power > 0) { wantL =  fwd; wantR = -rev; }
  else           { wantL = -rev; wantR =  fwd; }
}

/* =============================================================================
 *  16. 회피 판단
 * ========================================================================== */
// 전방 거리로 꺾을 각도를 정한다 (3절 각도표)
int avoidAngleFor(int front) {
  if (front >= AVOID_DISTANCE) return AVOID_ANGLE_MIN;
  int steps = (AVOID_DISTANCE - front) / AVOID_STEP_CM;
  int angle = AVOID_ANGLE_MIN + steps * AVOID_ANGLE_STEP;
  return constrain(angle, AVOID_ANGLE_MIN, AVOID_ANGLE_MAX);
}

// 어느 쪽으로 꺾을지. 0 이면 "꺾지 말고 직진".
// 8절-2 : 값이 없는 쪽(FAR_DISTANCE)은 "비어 있다"로 본다. 막힌 게 아니다.
int avoidDirectionFor() {
  bool leftBlocked  = (dist[S_LEFT]  <= SIDE_AVOID_DISTANCE);
  bool rightBlocked = (dist[S_RIGHT] <= SIDE_AVOID_DISTANCE);

  if (leftBlocked && rightBlocked) return 0;          // 양쪽 다 가까움 = 좁은 틈, 직진
  if (leftBlocked  && dist[S_RIGHT] > SIDE_CLEAR_DISTANCE) return +1;  // 오른쪽으로
  if (rightBlocked && dist[S_LEFT]  > SIDE_CLEAR_DISTANCE) return -1;  // 왼쪽으로
  return (dist[S_RIGHT] >= dist[S_LEFT]) ? +1 : -1;   // 더 트인 쪽
}

void changeState(State s) {
  state = s;
  stateEnterMs = millis();
  turnHoldStart = 0;
  clearStart = 0;
}

// 회피를 시작할 수 있으면 시작하고 true. 각도 한계에 걸리면 false.
bool startAvoid(int angle, int dir) {
  if (dir == 0) return false;
  float t = BASE_HEADING + (float)(dir * angle);
  if (fabs(t - BASE_HEADING) > (float)MAX_DEVIATION_ANGLE) {
    dir = -dir;                                      // 반대쪽으로 시도
    t = BASE_HEADING + (float)(dir * angle);
    if (fabs(t - BASE_HEADING) > (float)MAX_DEVIATION_ANGLE) return false;
  }
  avoidDir = dir;
  headingTarget = t;
  turnSpan = fabs(normalizeAngle(headingTarget - yaw));
  if (turnSpan < 1.0f) turnSpan = 1.0f;
  lastAvoidMs = millis();
  iTerm = 0.0f;
  changeState(AVOID_TURN);
  return true;
}

// 8절-8 : 매 순간 다시 판단하지 않는다. NEAR_DISTANCE 안쪽이면 예외로 즉시 허용.
bool retriggerAllowed() {
  if (frontDist <= NEAR_DISTANCE) return true;
  return (millis() - lastAvoidMs >= RETRIGGER_MIN_TIME);
}

/* =============================================================================
 *  17. IMU
 * ========================================================================== */
bool imuBegin(bool doCalibration) {
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000UL, true);   // 모터 노이즈로 I2C가 멈추는 것 방지
  Wire.clearWireTimeoutFlag();

  if (mpu.begin() != 0) return false;   // 0이면 성공
  delay(1000);
  if (doCalibration) {
    mpu.calcOffsets();                  // 2~3초. 이 동안 배가 움직이면 안 됨
    yawZero = mpu.getAngleZ();          // 이 방향이 0도 = 가고자 하는 방향
    yaw = 0.0f;
  } else {
    // 재초기화 : getAngleZ가 0부터 다시 쌓이므로 마지막 yaw를 이어받는다
    yawZero = mpu.getAngleZ() - (float)YAW_SIGN * yaw;
  }
  return true;
}

// true = 정상. false = 이상(모터 정지 후 1초 뒤 재시도)
bool updateImu() {
  mpu.update();
  float a = mpu.getAngleZ();
  float g = mpu.getGyroZ();
  if (Wire.getWireTimeoutFlag() || !isfinite(a) || !isfinite(g)) {
    Wire.clearWireTimeoutFlag();
    stopMotors();
    imuRetryAt = millis() + 1000;
    return false;
  }
  yaw   = (float)YAW_SIGN * (a - yawZero);
  gyroZ = (float)YAW_SIGN * g;
  return true;
}

/* =============================================================================
 *  18. 시리얼 출력 (숫자는 전부 상수/변수에서 가져온다)
 * ========================================================================== */
void printStatus() {
  unsigned long now = millis();
  if (now - lastPrintMs < PRINT_INTERVAL_MS) return;
  lastPrintMs = now;

  Serial.print(F("t=")); Serial.print((now - missionStartMs) / 1000.0f, 1);
  Serial.print(F(" ")); Serial.print(stateName(state));
  Serial.print(F(" yaw=")); Serial.print(yaw, 1);
  Serial.print(F(" tgt=")); Serial.print(headingTarget, 1);
  Serial.print(F(" F=")); Serial.print(frontDist);
  Serial.print(F(" L=")); Serial.print(dist[S_LEFT]);
  Serial.print(F(" R=")); Serial.print(dist[S_RIGHT]);
  Serial.print(F(" pwm=")); Serial.print(outL);
  Serial.print('/'); Serial.println(outR);
}

void errorStop(const char* why) {
  stopMotors();
  changeState(ERROR_STOP);
  Serial.print(F("ERROR_STOP : ")); Serial.println(why);
}

/* =============================================================================
 *  19. setup
 * ========================================================================== */
void setup() {
  pinMode(RA, OUTPUT); pinMode(RB, OUTPUT);
  pinMode(LA, OUTPUT); pinMode(LB, OUTPUT);
  stopMotors();                              // 전원 인가 직후 반드시 정지

  for (byte i = 0; i < 4; i++) {
    pinMode(TRIG[i], OUTPUT);
    pinMode(ECHO[i], INPUT);
    digitalWrite(TRIG[i], LOW);
    for (byte k = 0; k < 3; k++) buf[i][k] = FAR_DISTANCE;
  }

  Serial.begin(115200);
  Serial.println();
  Serial.println(F("kaboat-usv mission2 : 부표 회피"));
  Serial.print(F("** 경고: "));
  Serial.print(START_DELAY_MS / 1000);
  Serial.println(F("초 뒤 모터가 자동으로 돈다. 프로펠러에서 손을 떼라. **"));
  Serial.print(F("설정 BASE_PWM=")); Serial.print(BASE_PWM);
  Serial.print(F(" AVOID_DISTANCE=")); Serial.print(AVOID_DISTANCE);
  Serial.print(F(" DETECT_DISTANCE=")); Serial.print(DETECT_DISTANCE);
  Serial.print(F(" ANGLE=")); Serial.print(AVOID_ANGLE_MIN);
  Serial.print('~'); Serial.print(AVOID_ANGLE_MAX);
  Serial.print(F(" LIMIT=")); Serial.print(MISSION_TIME_LIMIT_MS / 1000);
  Serial.println(F("s"));

  delay(START_DELAY_MS);                     // 배를 놓고 손을 떼는 시간

  Serial.println(F("IMU 보정 중... 배를 움직이지 마라"));
  if (!imuBegin(true)) { errorStop("IMU init fail"); return; }
  Serial.println(F("보정 완료. 이 방향이 0도. 출발."));

  missionStartMs = millis();
  headingTarget = BASE_HEADING;
  changeState(STRAIGHT);
}

/* =============================================================================
 *  20. loop
 * ========================================================================== */
void loop() {
  if (state == FINISHED || state == ERROR_STOP) { stopMotors(); return; }

  unsigned long now = millis();

  // --- I2C 복구 대기 ---
  if (imuRetryAt != 0) {
    stopMotors();
    if (now >= imuRetryAt) {
      imuRetryAt = 0;
      if (imuBegin(false)) {                 // 보정은 다시 안 한다(배가 떠 있으므로)
        imuFailCount = 0;
        Serial.println(F("IMU 재초기화 성공"));
      } else {
        imuFailCount++;
        if (imuFailCount >= 3) { errorStop("I2C recover fail"); return; }
        imuRetryAt = millis() + 1000;
      }
    }
    return;
  }

  // --- 제한 시간 ---
  if (now - missionStartMs > MISSION_TIME_LIMIT_MS) {
    stopMotors();
    changeState(FINISHED);
    Serial.println(F("제한 시간 종료"));
    return;
  }

  // --- 센서 ---
  if (!updateImu()) return;                  // 이상이면 정지 후 복구 대기
  updateSensors();

  // --- 벽 정지 (기본 꺼짐. 8절-7) ---
  if (USE_WALL_STOP && frontDist <= WALL_STOP_DISTANCE &&
      dist[S_LEFT] > SIDE_CLEAR_DISTANCE && dist[S_RIGHT] > SIDE_CLEAR_DISTANCE) {
    stopMotors();
    changeState(FINISHED);
    Serial.println(F("벽 감지 정지"));
    return;
  }

  switch (state) {

    // ---------------- 직진 ----------------
    case STRAIGHT: {
      headingTarget = BASE_HEADING;
      headingHold(headingTarget, BASE_PWM, H_LIMIT);

      if (retriggerAllowed()) {
        // 앞에 뭔가 있으면 꺾는다
        if (frontDist <= AVOID_DISTANCE) {
          if (startAvoid(avoidAngleFor(frontDist), avoidDirectionFor())) break;
        }
        // 앞은 비었는데 옆 한쪽만 가까우면 반대쪽으로 비킨다 (직진/접근 중에만)
        else if (dist[S_LEFT] <= SIDE_AVOID_DISTANCE || dist[S_RIGHT] <= SIDE_AVOID_DISTANCE) {
          if (startAvoid(AVOID_ANGLE_MIN, avoidDirectionFor())) break;
        }
      }
      if (frontDist <= DETECT_DISTANCE) changeState(APPROACH);
      break;
    }

    // ---------------- 접근 (감속만) ----------------
    case APPROACH: {
      headingTarget = BASE_HEADING;
      headingHold(headingTarget, SLOW_PWM, H_LIMIT);

      if (retriggerAllowed()) {
        if (frontDist <= AVOID_DISTANCE) {
          if (startAvoid(avoidAngleFor(frontDist), avoidDirectionFor())) break;
        }
        else if (dist[S_LEFT] <= SIDE_AVOID_DISTANCE || dist[S_RIGHT] <= SIDE_AVOID_DISTANCE) {
          if (startAvoid(AVOID_ANGLE_MIN, avoidDirectionFor())) break;
        }
      }
      if (frontDist > DETECT_DISTANCE + APPROACH_EXIT_MARGIN_CM) changeState(STRAIGHT);
      break;
    }

    // ---------------- 제자리 회전 ----------------
    case AVOID_TURN: {
      float e = normalizeAngle(headingTarget - yaw);
      turnInPlace(turnControl(e));

      if (fabs(e) <= TURN_TOL_DEG) {
        if (turnHoldStart == 0) turnHoldStart = now;
        if (now - turnHoldStart >= TURN_HOLD_MS) changeState(PASS_OBSTACLE);
      } else {
        turnHoldStart = 0;
      }
      // 시간이 지나도 못 돌면 멈추지 말고 그냥 전진으로 넘어간다
      if (now - stateEnterMs > TURN_TIMEOUT_MS) {
        Serial.println(F("회전 타임아웃 -> 전진"));
        changeState(PASS_OBSTACLE);
      }
      break;
    }

    // ---------------- 꺾은 방향으로 통과 ----------------
    case PASS_OBSTACLE: {
      int base = (frontDist <= DETECT_DISTANCE) ? SLOW_PWM : BASE_PWM;
      headingHold(headingTarget, base, H_LIMIT);

      // 아직 앞에 걸리면 더 꺾는다 (옆 센서는 보지 않는다 - 3절)
      if (frontDist <= AVOID_DISTANCE && retriggerAllowed()) {
        int angle = avoidAngleFor(frontDist);
        float t = headingTarget + (float)(avoidDir * AVOID_ANGLE_STEP);
        if (fabs(t - BASE_HEADING) <= (float)MAX_DEVIATION_ANGLE) {
          headingTarget = t;
          turnSpan = fabs(normalizeAngle(headingTarget - yaw));
          if (turnSpan < 1.0f) turnSpan = 1.0f;
          lastAvoidMs = now;
          changeState(AVOID_TURN);
        } else {
          // 더 꺾을 수 없으면 반대쪽으로 다시 판단
          startAvoid(angle, -avoidDir);
        }
        break;
      }

      // 최소 유지 시간이 지나고 앞이 CLEAR_HOLD_TIME 동안 비면 복귀
      if (now - stateEnterMs >= AVOID_HOLD_TIME) {
        if (frontDist > AVOID_DISTANCE) {
          if (clearStart == 0) clearStart = now;
          if (now - clearStart >= CLEAR_HOLD_TIME) { iTerm = 0.0f; changeState(RECOVER); }
        } else {
          clearStart = 0;
        }
      }
      break;
    }

    // ---------------- 원래 방향으로 복귀 ----------------
    case RECOVER: {
      headingTarget = BASE_HEADING;
      headingHold(headingTarget, BASE_PWM, RECOVER_H_LIMIT);

      // 복귀 중에도 앞에 걸리면 바로 다시 피한다
      if (frontDist <= AVOID_DISTANCE && retriggerAllowed()) {
        if (startAvoid(avoidAngleFor(frontDist), avoidDirectionFor())) break;
      }
      if (fabs(normalizeAngle(BASE_HEADING - yaw)) <= RECOVER_TOL_DEG) changeState(STRAIGHT);
      break;
    }

    default:
      stopMotors();
      break;
  }

  driveMotors();
  printStatus();
}
