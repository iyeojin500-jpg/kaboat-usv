/* =============================================================================
 *  kaboat-usv : 직진 -> 벽 앞 정지 -> 제자리 180도 선회 -> 복귀 직진 -> 정지
 *  아두이노 UNO / L9110S 1개 / TT모터 2개 / HC-SR04 / MPU6050(GY-521) / 8.4V LiPo
 *
 *  !!! 안전 경고 !!!
 *  전원(배터리 또는 USB)이 연결된 시점부터 START_DELAY_MS(5초) 뒤에
 *  모터가 "자동으로" 회전한다. 업로드 직후에도 돈다.
 *  프로펠러 주변에 손이나 물체를 두지 말 것.
 *  시리얼 모니터를 열고 5초 안에 'R'을 보내면 주행을 취소하고 로그만 출력한다.
 *
 *  실행 순서
 *   1) USB로 업로드
 *   2) USB 제거 -> 배터리 연결 -> 5초 뒤 자동 시작
 *   3) IMU 보정 2~3초(이 동안 배는 완전히 정지해 있어야 함) -> 보정 방향이 0도
 *   4) 상태 0(직진) -> 1(정지대기) -> 2(선회) -> 3(복귀) -> 4(종료)
 *   5) 종료 후에는 다시 움직이지 않는다
 *   6) USB 연결 -> 시리얼 모니터(115200) -> 5초 안에 'R' -> EEPROM 로그 출력
 *
 *  미검증 항목(수조에서 확인/조정 필요)
 *   - 제자리 선회의 후진 방향 (setMotorBack / turnMotors)
 *   - TURN_MIN_PWM, TURN_KD, TURN_MAX_PWM
 *   - RAMP_STEP, LEFT_START_DELAY_MS (직진 시험에서 쓴 느낌값)
 * ========================================================================== */

#include <Wire.h>
#include <MPU6050_light.h>
#include <EEPROM.h>

MPU6050 mpu(Wire);

/* =============================================================================
 *  1. 핀맵 (확정, 변경 금지)
 * ========================================================================== */
const byte RA = 5,  RB = 6;        // 오른쪽 모터 (L9110S)
const byte LA = 9,  LB = 10;       // 왼쪽 모터   (L9110S)

const byte TRIG_F = 7,  ECHO_F = 8;   // 전방 초음파
const byte TRIG_L = 2,  ECHO_L = 3;   // 좌측 초음파 (선회 방향 결정에만 1회)
const byte TRIG_R = 4,  ECHO_R = 12;  // 우측 초음파 (선회 방향 결정에만 1회)
// 후방(D11/D13)은 이번 코드에서 쓰지 않는다. MPU6050은 A4(SDA)/A5(SCL).

/* =============================================================================
 *  2. 직진 주행 시험으로 검증된 확정값 (바꾸지 말 것)
 * ========================================================================== */
const bool  REVERSE_LEFT  = true;  // setMotor에서 IA/IB 중 어디에 PWM을 줄지
const bool  REVERSE_RIGHT = true;

const int   YAW_SIGN = -1;         // yaw = YAW_SIGN * (getAngleZ() - yawZero), 시계방향이 +

const int   MAX_PWM  = 225;        // 모터 출력 상한
const int   H_LIMIT  = 200;        // 방향 보정량 상한
const float KP       = 6.0f;       // 직진 방향 P 게인

const int   LEFT_TRIM  = 0;        // 직진 전용 좌우 밸런스 보정 (PWM에 그대로 더함)
const int   RIGHT_TRIM = -45;      // 오른쪽 모터가 더 세서 줄인 값. 배율로 바꾸지 말 것.
                                   // ※ 증상1(직진에서 왼쪽으로 쏠림)은 이 값이 빠지면 재발한다.
                                   // ※ TRIM은 직진/복귀에만 쓴다. 제자리 선회에는 적용하지 않는다.

/* =============================================================================
 *  3. 조정해야 하는 값 (전부 여기 모음)
 *     각 값: 의미 / 언제 어느 방향으로 바꿀지
 * ========================================================================== */
// --- 속도 ---
const int BASE_PWM     = 200;  // 직진 속도. 너무 빠르면 내림(벽 앞에서 못 멈춤)
const int APPROACH_PWM = 100;  // 감속 구간 속도. 벽 앞에서 멈춰버리면(추진력 부족) 올림

// --- 거리 (cm) ---
const int SLOW_DISTANCE_CM        = 40;  // 감속 시작 거리. 벽에 닿으면 50~60으로 올림
const int STOP_DISTANCE_CM        = 30;  // 전진 정지 거리(테이프선 = 벽 앞 30cm)
const int RETURN_STOP_DISTANCE_CM = 20;  // 복귀 정지 거리. 출발선을 못 넘으면 15로 내림

// --- 시간 (ms) ---
const unsigned long STOP_SETTLE_MS  = 1000;   // 정지 후 물에서 미끄러지는 시간 대기.
                                              //   아직 흘러가는 중에 선회가 시작되면 올림
const unsigned long RETURN_ARM_MS   = 1500;   // 선회 직후 전방 정지판정 무시 시간.
                                              //   선회 끝나자마자 종료되면 올림
const unsigned long START_DELAY_MS  = 5000;   // 전원 연결 후 출발까지 대기 ('R' 입력 창구)
const unsigned long MISSION_LIMIT_MS = 60000; // 전체 제한 시간. 넘으면 모터 정지

// --- 제자리 선회 ---
const float TURN_TARGET_DEG = 180.0f; // 선회 각도
const float TURN_KP         = 6.0f;   // 선회 P 게인. 너무 느리면 올림, 진동하면 내림
const float TURN_KD         = 0.4f;   // 회전속도 브레이크(미검증). 목표를 넘치면 올림
const int   TURN_MIN_PWM    = 80;     // 최소 출력(미검증). 물에서 아예 안 돌면 올림(90~110)
const int   TURN_MAX_PWM    = 150;    // 최대 출력(미검증). 너무 빠르거나 많이 넘치면 내림
const float TURN_TOL_DEG    = 8.0f;   // 선회 완료 허용 오차
const unsigned long TURN_HOLD_MS    = 300;  // 허용 오차 안에서 이 시간 유지되면 완료
const unsigned long TURN_TIMEOUT_MS = 8000; // 넘으면 선회 실패로 정지

// --- 소프트 스타트 (추측값: 직진 시험에서 쓴 느낌값, 미검증) ---
const int           RAMP_STEP           = 15; // 한 번에 올리는 PWM 폭
const unsigned long RAMP_INTERVAL_MS    = 30; // 30ms마다 올림
const unsigned long LEFT_START_DELAY_MS = 100;// 오른쪽을 먼저 기동, 왼쪽은 0.1초 뒤

// --- 초음파 (확정) ---
const unsigned long PING_INTERVAL_MS = 60;    // 같은 센서 재측정 간격(상호 간섭 방지)
const unsigned long PING_TIMEOUT_US  = 20000; // 약 3.4m. 에코 없으면 NO_ECHO
const int           NO_ECHO          = 999;   // 측정 실패/범위 밖
const byte          NEAR_COUNT_NEED  = 2;     // 연속 2회 읽혀야 정지 판정

/* =============================================================================
 *  4. EEPROM 로그 (UNO 1024바이트)
 *     [0..1] 매직 / [2] 마지막 상태코드 / [3] head / [4] count / [8..] 레코드
 * ========================================================================== */
const unsigned int EE_MAGIC_ADDR  = 0;
const unsigned int EE_STATUS_ADDR = 2;
const unsigned int EE_HEAD_ADDR   = 3;
const unsigned int EE_COUNT_ADDR  = 4;
const unsigned int EE_DATA_ADDR   = 8;

// 다른 시험 코드의 로그와 섞이지 않게 쓰는 고유 매직
const uint16_t EE_MAGIC = 0xA73C;

struct LogRec {               // 12바이트
  uint16_t t;                 // 경과시간 ms (미션 시작 기준, 최대 65535)
  uint8_t  state;             // 상태 번호
  int16_t  yaw10;             // yaw * 10
  int16_t  tgt10;             // 목표 yaw * 10
  int16_t  gyro10;            // gyroZ * 10 (deg/s)
  uint8_t  front;             // 전방 거리 cm (255 = 없음/범위 밖)
  int8_t   l2;                // 실제 왼쪽 출력 / 2 (음수 = 후진)
  int8_t   r2;                // 실제 오른쪽 출력 / 2
};
const int LOG_MAX = (1024 - EE_DATA_ADDR) / (int)sizeof(LogRec);  // = 84개

const unsigned long LOG_INTERVAL_DRIVE_MS = 500; // 직진/복귀 중 저장 주기
const unsigned long LOG_INTERVAL_TURN_MS  = 100; // 선회 중 저장 주기(파형을 보려면 촘촘히)

// 마지막 상태 코드
const uint8_t ST_RUNNING    = 0; // 주행 중(비정상 종료 = 전원이 끊김)
const uint8_t ST_OK         = 1; // 정상 종료
const uint8_t ST_TURN_FAIL  = 2; // 선회 타임아웃
const uint8_t ST_TIMEOUT    = 3; // 전체 제한 시간 초과
const uint8_t ST_IMU_INIT   = 4; // IMU 초기화 실패
const uint8_t ST_I2C_FAIL   = 5; // 주행 중 I2C 복구 실패

/* =============================================================================
 *  5. 상태 기계
 * ========================================================================== */
const uint8_t S_STRAIGHT = 0;
const uint8_t S_STOPWAIT = 1;
const uint8_t S_TURN     = 2;
const uint8_t S_RETURN   = 3;
const uint8_t S_DONE     = 4;

uint8_t state = S_STRAIGHT;
uint8_t statusCode = ST_RUNNING;

// 시간
unsigned long missionStartMs = 0;  // IMU 보정 완료 시각
unsigned long stateEnterMs   = 0;  // 현재 상태 진입 시각
unsigned long driveStartMs   = 0;  // 소프트 스타트 기준 시각
unsigned long lastRampMs     = 0;
unsigned long lastLogMs      = 0;
unsigned long turnHoldStart  = 0;  // 선회 허용오차 안에 들어온 시각(0 = 밖)

// IMU
float yawZero = 0.0f;
float yaw     = 0.0f;   // 누적값(언랩). 선회 때 ±180 모호성을 피하려고 감싸지 않는다.
float gyroZ   = 0.0f;
unsigned long imuRecoverAt = 0;    // 0이 아니면 이 시각에 재초기화 시도
byte  imuFailCount = 0;

// 목표 방향
float target      = 0.0f;   // 현재 직진 목표 yaw
float turnTarget  = 0.0f;   // 선회 목표 yaw (언랩)
float returnTarget= 0.0f;   // 복귀 목표 yaw = turnTarget (다시 계산하지 않는다)
int   turnDir     = 1;      // +1 = 시계방향, -1 = 반시계방향

// 모터
int wantL = 0, wantR = 0;   // 목표 PWM
int outL  = 0, outR  = 0;   // 실제 출력 PWM (선회 때는 음수 = 후진)

// 초음파
int frontBuf[3] = {NO_ECHO, NO_ECHO, NO_ECHO};
byte frontIdx = 0;
int  frontDist = NO_ECHO;          // 최근 3개의 중앙값
unsigned long lastFrontPingMs = 0;
byte nearCount = 0;                // 정지 조건 연속 충족 횟수
int  stopThresholdCm = STOP_DISTANCE_CM;  // 현재 상태의 정지 판정 거리
int  leftOpen = NO_ECHO, rightOpen = NO_ECHO;

/* =============================================================================
 *  6. 기본 유틸
 * ========================================================================== */
// 각도를 -180 ~ +180으로 정규화 (직진/복귀의 방향 오차 계산에 사용)
float normalizeAngle(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

/* =============================================================================
 *  7. 모터
 * ========================================================================== */
// 전진 방향 (직진 시험에서 검증된 형태 그대로)
void setMotor(byte a, byte b, int pwm, bool reverse) {
  pwm = constrain(pwm, 0, MAX_PWM);
  if (reverse) { digitalWrite(a, LOW); analogWrite(b, pwm); }
  else         { digitalWrite(b, LOW); analogWrite(a, pwm); }
}

// 후진 방향 : IA/IB를 반대로 준다 (제자리 선회 전용)
// ※ 미검증 - 이 방향이 실제로 후진인지 수조/책상에서 확인할 것.
//   배가 반대로 돌면 turnMotors의 좌우를 서로 바꾸면 된다.
void setMotorBack(byte a, byte b, int pwm, bool reverse) {
  setMotor(a, b, pwm, !reverse);
}

void stopMotors() {
  digitalWrite(LA, LOW); digitalWrite(LB, LOW);
  digitalWrite(RA, LOW); digitalWrite(RB, LOW);
  outL = 0; outR = 0;
  wantL = 0; wantR = 0;
}

// 소프트 스타트: 한 쪽 출력을 목표를 향해 RAMP_STEP만큼만 움직인다
int rampOne(int cur, int want) {
  if (want > cur) return min(cur + RAMP_STEP, want);
  if (want < cur) return max(cur - RAMP_STEP, want);
  return cur;
}

// 직진/복귀용 출력 (30ms마다 램프, 오른쪽 먼저 기동)
void driveMotors() {
  unsigned long now = millis();
  if (now - lastRampMs >= RAMP_INTERVAL_MS) {
    lastRampMs = now;
    int wl = wantL;
    if (now - driveStartMs < LEFT_START_DELAY_MS) wl = 0;  // 왼쪽은 0.1초 뒤 기동
    outR = rampOne(outR, wantR);
    outL = rampOne(outL, wl);
  }
  setMotor(LA, LB, outL, REVERSE_LEFT);
  setMotor(RA, RB, outR, REVERSE_RIGHT);
}

// 직진 방향 제어 : 직진 시험 코드의 확정 제어식 그대로. wantL/wantR만 계산한다.
// (출력은 호출한 쪽에서 driveMotors()로 따로 내보낸다 - 원래 시험 코드와 같은 구조)
// TRIM은 직진 전용이므로 여기에만 들어간다.
void headingForward(float tgt, int base) {
  float e = normalizeAngle(tgt - yaw);
  int h = constrain((int)roundf(KP * e), -H_LIMIT, H_LIMIT);
  wantL = constrain(base + h + LEFT_TRIM,  0, MAX_PWM);
  wantR = constrain(base - h + RIGHT_TRIM, 0, MAX_PWM);
}

// 제자리 선회 출력. power > 0 = 시계방향(왼쪽 전진 + 오른쪽 후진)
// ※ 소프트 스타트를 쓰지 않는다: 물에서 돌기 시작하려면 처음부터 최소 출력이 필요하다.
// ※ LEFT_TRIM / RIGHT_TRIM 적용 안 함(직진용 보정이므로).
void turnMotors(int power) {
  int mag = constrain(abs(power), 0, TURN_MAX_PWM);
  if (mag == 0) { stopMotors(); return; }
  if (power > 0) {                          // 시계방향 (미검증)
    setMotor    (LA, LB, mag, REVERSE_LEFT);
    setMotorBack(RA, RB, mag, REVERSE_RIGHT);
    outL =  mag; outR = -mag;
  } else {                                  // 반시계방향 (미검증)
    setMotorBack(LA, LB, mag, REVERSE_LEFT);
    setMotor    (RA, RB, mag, REVERSE_RIGHT);
    outL = -mag; outR =  mag;
  }
}

/* =============================================================================
 *  8. 초음파
 * ========================================================================== */
// 한 번에 하나씩만 쏜다. 에코가 없으면 NO_ECHO.
int readUltrasonic(byte trig, byte echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(4);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, PING_TIMEOUT_US);
  if (us == 0) return NO_ECHO;
  int cm = (int)(us * 0.0343f / 2.0f);
  if (cm <= 1 || cm > 400) return NO_ECHO;
  return cm;
}

int median3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

// 전방만 주기적으로 읽어 중앙값을 갱신하고, 정지 조건 연속 횟수를 센다
void updateSensors() {
  unsigned long now = millis();
  if (now - lastFrontPingMs < PING_INTERVAL_MS) return;   // 같은 센서는 60ms 간격
  lastFrontPingMs = now;

  frontBuf[frontIdx] = readUltrasonic(TRIG_F, ECHO_F);
  frontIdx = (frontIdx + 1) % 3;
  frontDist = median3(frontBuf[0], frontBuf[1], frontBuf[2]);  // 물결/기포 대비

  // 새로 읽힌 값에 대해서만 센다 (한 번 읽힌 값으로 정지 판정하지 않기 위해)
  if (frontDist != NO_ECHO && frontDist <= stopThresholdCm) {
    if (nearCount < 250) nearCount++;
  } else {
    nearCount = 0;
  }
}

// 전방 거리가 정지 판정 거리 이내로 연속 NEAR_COUNT_NEED회 읽혔는지
bool frontReached() {
  return (nearCount >= NEAR_COUNT_NEED);
}

/* =============================================================================
 *  9. IMU
 * ========================================================================== */
bool imuBegin(bool doCalibration) {
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000UL, true);   // I2C 멈춤 방지에 필요
  Wire.clearWireTimeoutFlag();

  byte st = mpu.begin();                // 0이면 성공
  if (st != 0) return false;
  delay(1000);
  if (doCalibration) {
    mpu.calcOffsets();                  // 2~3초. 이 동안 배가 움직이면 안 됨
    yawZero = mpu.getAngleZ();          // 보정이 끝난 방향이 0도 = 반대편 벽 정면
    yaw = 0.0f;
  } else {
    // 재초기화: getAngleZ가 0부터 다시 쌓이므로, 마지막 yaw를 이어받도록 기준을 옮긴다
    yawZero = mpu.getAngleZ() - (float)YAW_SIGN * yaw;
  }
  return true;
}

// true = 정상, false = 이상(모터 정지하고 1초 뒤 재초기화)
bool updateImu() {
  mpu.update();
  float a = mpu.getAngleZ();
  float g = mpu.getGyroZ();
  if (Wire.getWireTimeoutFlag() || !isfinite(a) || !isfinite(g)) {
    Wire.clearWireTimeoutFlag();
    stopMotors();
    imuRecoverAt = millis() + 1000;     // 1초 뒤 재초기화 시도
    return false;
  }
  yaw   = (float)YAW_SIGN * (a - yawZero);
  gyroZ = (float)YAW_SIGN * g;
  return true;
}

/* =============================================================================
 *  10. EEPROM 로그
 * ========================================================================== */
void logClear() {
  uint16_t m = EE_MAGIC;
  EEPROM.put(EE_MAGIC_ADDR, m);
  EEPROM.update(EE_STATUS_ADDR, ST_RUNNING);
  EEPROM.update(EE_HEAD_ADDR, 0);
  EEPROM.update(EE_COUNT_ADDR, 0);
}

void logStatus(uint8_t code) {
  statusCode = code;
  EEPROM.update(EE_STATUS_ADDR, code);
}

void logWrite() {
  uint8_t head  = EEPROM.read(EE_HEAD_ADDR);
  uint8_t count = EEPROM.read(EE_COUNT_ADDR);
  if (head >= LOG_MAX) head = 0;

  LogRec r;
  unsigned long el = millis() - missionStartMs;
  r.t      = (el > 65535UL) ? 65535 : (uint16_t)el;
  r.state  = state;
  r.yaw10  = (int16_t)roundf(yaw * 10.0f);
  r.tgt10  = (int16_t)roundf(target * 10.0f);
  r.gyro10 = (int16_t)roundf(gyroZ * 10.0f);
  r.front  = (frontDist == NO_ECHO || frontDist > 254) ? 255 : (uint8_t)frontDist;
  r.l2     = (int8_t)constrain(outL / 2, -127, 127);
  r.r2     = (int8_t)constrain(outR / 2, -127, 127);

  EEPROM.put(EE_DATA_ADDR + (unsigned int)head * sizeof(LogRec), r);
  head = (head + 1) % LOG_MAX;
  if (count < LOG_MAX) count++;
  EEPROM.update(EE_HEAD_ADDR, head);
  EEPROM.update(EE_COUNT_ADDR, count);
}

// 상태에 따라 주기를 바꿔 저장 (선회는 100ms)
void saveLog(bool force) {
  unsigned long now = millis();
  unsigned long iv = (state == S_TURN) ? LOG_INTERVAL_TURN_MS : LOG_INTERVAL_DRIVE_MS;
  if (force || now - lastLogMs >= iv) {
    lastLogMs = now;
    logWrite();
  }
}

void printStatusName(uint8_t code) {
  switch (code) {
    case ST_RUNNING:   Serial.print(F("RUNNING(비정상 종료/전원 차단)")); break;
    case ST_OK:        Serial.print(F("OK(정상 종료)"));                 break;
    case ST_TURN_FAIL: Serial.print(F("TURN_FAIL(선회 타임아웃)"));       break;
    case ST_TIMEOUT:   Serial.print(F("MISSION_TIMEOUT(시간 초과)"));     break;
    case ST_IMU_INIT:  Serial.print(F("IMU_INIT_FAIL"));                 break;
    case ST_I2C_FAIL:  Serial.print(F("I2C_FAIL(복구 실패)"));            break;
    default:           Serial.print(code);                               break;
  }
}

void printLog() {
  uint16_t m;
  EEPROM.get(EE_MAGIC_ADDR, m);
  Serial.println();
  Serial.println(F("===== kaboat-usv : wall_turn_return LOG ====="));
  if (m != EE_MAGIC) {
    Serial.println(F("저장된 로그가 없다 (매직 불일치)."));
    return;
  }

  // 사용한 설정값
  Serial.print(F("KP="));        Serial.print(KP);
  Serial.print(F(" H_LIMIT="));  Serial.print(H_LIMIT);
  Serial.print(F(" L_TRIM="));   Serial.print(LEFT_TRIM);
  Serial.print(F(" R_TRIM="));   Serial.print(RIGHT_TRIM);
  Serial.print(F(" YAW_SIGN=")); Serial.println(YAW_SIGN);

  Serial.print(F("TURN_KP="));   Serial.print(TURN_KP);
  Serial.print(F(" TURN_KD="));  Serial.print(TURN_KD);
  Serial.print(F(" MIN/MAX="));  Serial.print(TURN_MIN_PWM);
  Serial.print('/');             Serial.print(TURN_MAX_PWM);
  Serial.print(F(" TOL="));      Serial.print(TURN_TOL_DEG);
  Serial.print(F(" HOLD="));     Serial.println(TURN_HOLD_MS);

  Serial.print(F("BASE/APPROACH=")); Serial.print(BASE_PWM);
  Serial.print('/');                 Serial.print(APPROACH_PWM);
  Serial.print(F(" SLOW/STOP/RET=")); Serial.print(SLOW_DISTANCE_CM);
  Serial.print('/');                 Serial.print(STOP_DISTANCE_CM);
  Serial.print('/');                 Serial.println(RETURN_STOP_DISTANCE_CM);

  Serial.print(F("LAST STATUS = "));
  printStatusName(EEPROM.read(EE_STATUS_ADDR));
  Serial.println();
  Serial.println(F("STATE 범례: 0=직진 1=정지대기 2=선회 3=복귀 4=끝"));
  Serial.println();

  uint8_t head  = EEPROM.read(EE_HEAD_ADDR);
  uint8_t count = EEPROM.read(EE_COUNT_ADDR);
  if (count > LOG_MAX) count = LOG_MAX;
  if (count == 0) { Serial.println(F("레코드 0개.")); return; }
  int start = ((int)head - (int)count + LOG_MAX) % LOG_MAX;

  Serial.println(F("Time_ms,State,Yaw,TargetYaw,GyroZ,Front,L,R"));

  // 선회 구간 요약용
  bool  haveTurn = false;
  long  turnT0 = 0, turnT1 = 0;
  float maxAbs = 0.0f, lastErr = 0.0f;

  for (int i = 0; i < count; i++) {
    LogRec r;
    int idx = (start + i) % LOG_MAX;
    EEPROM.get(EE_DATA_ADDR + (unsigned int)idx * sizeof(LogRec), r);

    Serial.print(r.t);                    Serial.print(',');
    Serial.print(r.state);                Serial.print(',');
    Serial.print(r.yaw10  / 10.0f, 1);    Serial.print(',');
    Serial.print(r.tgt10  / 10.0f, 1);    Serial.print(',');
    Serial.print(r.gyro10 / 10.0f, 1);    Serial.print(',');
    if (r.front == 255) Serial.print(F("-")); else Serial.print(r.front);
    Serial.print(',');
    Serial.print(r.l2 * 2);               Serial.print(',');
    Serial.println(r.r2 * 2);

    if (r.state == S_TURN) {
      float y = r.yaw10 / 10.0f;
      float t = r.tgt10 / 10.0f;
      if (!haveTurn) { haveTurn = true; turnT0 = r.t; }
      turnT1 = r.t;
      if (fabs(y) > maxAbs) maxAbs = fabs(y);
      lastErr = t - y;
    }
  }

  Serial.println();
  Serial.println(F("--- 선회 구간 요약 (이 3개로 게인을 고른다) ---"));
  if (!haveTurn) {
    Serial.println(F("선회 레코드가 없다 -> 선회 상태까지 가지 못했다."));
  } else {
    Serial.print(F("최대 각도(오버슈트 판단) = ")); Serial.print(maxAbs, 1);   Serial.println(F(" deg"));
    Serial.print(F("선회 소요 시간           = ")); Serial.print(turnT1 - turnT0); Serial.println(F(" ms"));
    Serial.print(F("최종 오차                = ")); Serial.print(lastErr, 1);  Serial.println(F(" deg"));
    Serial.println(F("  최대각 > 목표+10 이면 TURN_KD 올리거나 TURN_MAX_PWM 내림"));
    Serial.println(F("  소요시간이 타임아웃에 가까우면 TURN_MIN_PWM 올림"));
  }
  Serial.println(F("============================================="));
}

/* =============================================================================
 *  11. 상태 전이 도움 함수
 * ========================================================================== */
void enterState(uint8_t s) {
  state = s;
  stateEnterMs = millis();
  driveStartMs = stateEnterMs;   // 소프트 스타트 다시 시작
  lastRampMs   = stateEnterMs;
  nearCount    = 0;
  saveLog(true);                 // 상태가 바뀐 순간은 무조건 남긴다
}

void finish(uint8_t code) {
  stopMotors();
  state = S_DONE;
  logStatus(code);
  saveLog(true);
  Serial.print(F("종료: "));
  printStatusName(code);
  Serial.println();
}

// 정지 대기에 들어갈 때 좌/우를 한 번씩만 읽어 더 트인 쪽을 선회 방향으로 정한다
// (모터가 정지한 상태이므로 센서 간격을 delay로 두어도 된다)
void chooseTurnDirection() {
  leftOpen = readUltrasonic(TRIG_L, ECHO_L);
  delay(PING_INTERVAL_MS + 10);          // 상호 간섭 방지 간격
  rightOpen = readUltrasonic(TRIG_R, ECHO_R);

  // NO_ECHO(999)는 "아주 트임"으로 취급된다 -> 비교에 그대로 써도 된다
  turnDir = (rightOpen >= leftOpen) ? +1 : -1;   // 오른쪽이 트이면 시계방향(+)

  Serial.print(F("L=")); Serial.print(leftOpen);
  Serial.print(F(" R=")); Serial.print(rightOpen);
  Serial.print(F(" -> turnDir=")); Serial.println(turnDir);
}

// 선회 P-D 제어. 오차가 남아 있으면 출력 크기가 TURN_MIN_PWM 밑으로 내려가지 않게 한다.
// ※ 여기서는 normalizeAngle을 쓰지 않는다: yaw와 turnTarget 모두 누적(언랩)값이라
//    180도에서 +180/-180이 뒤바뀌는 모호성이 생기지 않는다.
int turnControl(float *errOut) {
  float e = turnTarget - yaw;
  if (errOut) *errOut = e;
  if (fabs(e) <= TURN_TOL_DEG) return 0;            // 허용 오차 안 -> 출력 끊고 유지 판정
  float u = TURN_KP * e - TURN_KD * gyroZ;          // P - D(브레이크)
  int mag = (int)roundf(fabs(u));
  mag = constrain(mag, TURN_MIN_PWM, TURN_MAX_PWM); // 최소 출력 보장
  return (u >= 0.0f) ? mag : -mag;
}

/* =============================================================================
 *  12. setup
 * ========================================================================== */
void setup() {
  pinMode(RA, OUTPUT); pinMode(RB, OUTPUT);
  pinMode(LA, OUTPUT); pinMode(LB, OUTPUT);
  stopMotors();                        // 전원 인가 직후 반드시 정지 상태로

  pinMode(TRIG_F, OUTPUT); pinMode(ECHO_F, INPUT);
  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);
  digitalWrite(TRIG_F, LOW); digitalWrite(TRIG_L, LOW); digitalWrite(TRIG_R, LOW);

  Serial.begin(115200);
  Serial.println();
  Serial.println(F("kaboat-usv : 직진 -> 벽앞 정지 -> 180도 선회 -> 복귀"));
  Serial.println(F("** 경고: 5초 뒤 모터가 자동으로 돈다. 프로펠러에서 손을 떼라. **"));
  Serial.println(F("** 로그만 보려면 5초 안에 'R'을 보내라(주행 취소). **"));

  // --- 5초 대기 + 'R' 감시 ---
  unsigned long t0 = millis();
  while (millis() - t0 < START_DELAY_MS) {
    if (Serial.available()) {
      int c = Serial.read();
      if (c == 'R' || c == 'r') {
        stopMotors();
        // 이전 주행의 상태코드를 덮어쓰지 않는다(그걸 보려고 R을 눌렀으므로)
        printLog();
        state = S_DONE;
        return;                        // loop에서 아무것도 하지 않는다
      }
    }
  }

  // --- 새 주행 시작: 이전 로그를 지운다 ---
  logClear();
  statusCode = ST_RUNNING;

  Serial.println(F("IMU 보정 중... 배를 움직이지 마라 (2~3초)"));
  if (!imuBegin(true)) {
    Serial.println(F("IMU 초기화 실패"));
    finish(ST_IMU_INIT);
    return;
  }
  Serial.println(F("보정 완료. 이 방향이 0도. 출발."));

  missionStartMs = millis();
  lastLogMs = missionStartMs;
  target = 0.0f;                       // ① 직진 목표 yaw = 0
  enterState(S_STRAIGHT);
}

/* =============================================================================
 *  13. loop
 * ========================================================================== */
void loop() {
  if (state == S_DONE) { stopMotors(); return; }

  unsigned long now = millis();

  // --- IMU 이상 복구 대기 중 ---
  if (imuRecoverAt != 0) {
    stopMotors();
    if (now >= imuRecoverAt) {
      imuRecoverAt = 0;
      if (imuBegin(false)) {           // 보정은 다시 하지 않는다(배가 움직이는 중)
        imuFailCount = 0;
        driveStartMs = millis();       // 소프트 스타트 다시
        Serial.println(F("IMU 재초기화 성공"));
      } else {
        imuFailCount++;
        if (imuFailCount >= 3) { finish(ST_I2C_FAIL); return; }
        imuRecoverAt = millis() + 1000;
      }
    }
    return;
  }

  // --- 전체 제한 시간 ---
  if (now - missionStartMs > MISSION_LIMIT_MS) { finish(ST_TIMEOUT); return; }

  // --- 센서 ---
  if (!updateImu()) return;            // 이상이면 모터 정지 + 복구 대기
  // 전방 초음파는 직진/복귀에서만 읽는다.
  // 정지대기/선회 중 로그의 Front 값은 "직전에 읽힌 값"이 그대로 남는다(정상).
  if (state == S_STRAIGHT || state == S_RETURN) updateSensors();

  // --- 상태별 동작 ---
  switch (state) {

    case S_STRAIGHT: {                 // ① 직진 : 목표 0도, 40cm부터 감속
      target = 0.0f;
      stopThresholdCm = STOP_DISTANCE_CM;
      int base = (frontDist != NO_ECHO && frontDist <= SLOW_DISTANCE_CM)
                 ? APPROACH_PWM : BASE_PWM;
      headingForward(target, base);     // wantL/wantR 계산 (확정 제어식)
      driveMotors();                    // 소프트 스타트 적용해 출력
      if (frontReached()) {              // 연속 2회
        stopMotors();
        enterState(S_STOPWAIT);
        chooseTurnDirection();         // 좌/우 1회씩 읽어 선회 방향 결정
      }
      break;
    }

    case S_STOPWAIT: {                 // ② 정지 대기 : 미끄러짐이 멈출 때까지
      stopMotors();
      if (now - stateEnterMs >= STOP_SETTLE_MS) {
        turnTarget   = yaw + (float)turnDir * TURN_TARGET_DEG;  // 현재 방향 기준 ±180
        returnTarget = turnTarget;     // 복귀 목표는 여기서 한 번만 정한다
        target       = turnTarget;     // 로그에 목표를 남기기 위해
        turnHoldStart = 0;
        enterState(S_TURN);
      }
      break;
    }

    case S_TURN: {                     // ③ 제자리 선회 : 한쪽 모터 역회전
      float e;
      int power = turnControl(&e);
      turnMotors(power);
      target = turnTarget;

      if (fabs(e) <= TURN_TOL_DEG) {
        if (turnHoldStart == 0) turnHoldStart = now;
        if (now - turnHoldStart >= TURN_HOLD_MS) {    // 0.3초 유지 -> 완료
          unsigned long turnMs = now - stateEnterMs;
          stopMotors();
          target = returnTarget;       // 선회로 도달한 방향을 그대로 유지
          enterState(S_RETURN);
          Serial.print(F("선회 완료 err=")); Serial.print(e, 1);
          Serial.print(F(" deg, ")); Serial.print(turnMs); Serial.println(F(" ms"));
        }
      } else {
        turnHoldStart = 0;
      }

      if (now - stateEnterMs > TURN_TIMEOUT_MS) {     // 8초 초과 -> 실패
        Serial.print(F("선회 실패 err=")); Serial.println(e, 1);
        finish(ST_TURN_FAIL);
        return;
      }
      break;                           // 저장은 loop 끝에서 (선회는 100ms 주기)
    }

    case S_RETURN: {                   // ④ 복귀 직진 : 목표는 returnTarget 고정
      target = returnTarget;           // ※ 다시 계산하지 않는다
      stopThresholdCm = RETURN_STOP_DISTANCE_CM;
      int base = (frontDist != NO_ECHO && frontDist <= SLOW_DISTANCE_CM)
                 ? APPROACH_PWM : BASE_PWM;
      headingForward(target, base);     // 직진과 같은 확정 제어식
      driveMotors();
      bool armed = (now - stateEnterMs >= RETURN_ARM_MS);  // 선회 직후 1.5초는 무시
      if (!armed) nearCount = 0;
      if (armed && frontReached()) {
        finish(ST_OK);
        return;
      }
      break;
    }

    default:
      stopMotors();
      break;
  }

  saveLog(false);                      // 직진/복귀는 500ms 주기
}
