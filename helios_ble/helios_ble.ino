/*
 * ==========================================================
 *  HELIOS ☀  —  휴머노이드 로봇 (BLE 블루투스 버전)
 * ==========================================================
 *  보드: Arduino Nano ESP32  (BLE 내장)
 *  서보: PCA9685 16채널 드라이버
 *
 *  ▶ 이 파일 하나만 아두이노 IDE에 복붙 → 업로드.
 *
 *  필요 라이브러리:
 *    - Adafruit PWM Servo Driver Library   (라이브러리 매니저에서 설치)
 *    - ESP32 BLE (BLEDevice.h)             ← ESP32 보드 패키지에 기본 포함
 *
 *  ▶ 휴대폰 사용법 (nRF Connect 앱):
 *    1) 앱에서 SCAN → "HELIOS" 장치 찾기 → CONNECT
 *    2) Nordic UART Service (UUID 6E40...) 펼치기
 *    3) RX 특성(...0002...)의 화살표(⬆ Write) 누르기
 *    4) 데이터 타입을 "Text"로 바꾸고 아래 글자 입력 → SEND
 *         n = 중립(차렷)
 *         h / j / u / i = 4 / 6 / 8 / 10 deg hip-in, ankle-out test. Support torso, send n first.
 *         Check each step separately. CH8 goes below nominal zero. Auto-return after each test.
 *         t = 양발을 바닥에 두고 발목 확인 (로봇 오른쪽 → 중앙 → 왼쪽 → 중앙)
 *         m = 제자리 발 들기 (오른발 → 왼발, 각각 0.3초 유지 후 차렷)
 *         w = 전진 (오른발을 내딛고 왼발 모으기)
 *         b = 후진 (왼발을 뒤로 딛고 오른발 모으기)
 *         d = 로봇 오른쪽 옆걸음
 *         l = 로봇 왼쪽 옆걸음 (소문자 L)
 *         r = 제자리 회전
 *         a = 손 흔들기
 *         p = 지르기(펀치)
 *         k = 스쿼트
 *         s = 보행 정지 (현재 자세 유지, 서보 전원은 켜짐)
 * ==========================================================
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ==========================================================
//  ▼▼▼ 설정 (하드웨어에 맞게 이 부분만 수정) ▼▼▼
// ==========================================================

#define PCA9685_ADDR   0x40
#define SERVO_FREQ     50
#define SERVO_PULSE_MIN  150
#define SERVO_PULSE_MAX  560   // MG90S에 맞게 조정

// 채널 번호 (배선표 그대로)
#define CH_HEAD        0
#define CH_WAIST       1
#define CH_R_SHO_PITCH 2
#define CH_R_SHO_ROLL  3
#define CH_R_ELBOW     4
#define CH_L_SHO_PITCH 5
#define CH_L_SHO_ROLL  6
#define CH_L_ELBOW     7
#define CH_R_HIP       8
#define CH_R_THIGH     9
#define CH_R_CALF      10
#define CH_R_ANKLE     11
#define CH_L_HIP       12
#define CH_L_THIGH     13
#define CH_L_CALF      14
#define CH_L_ANKLE     15
#define NUM_SERVOS     16

#define SERVO_MIN_ANGLE  0
#define SERVO_MAX_ANGLE  180

// 중립(차렷) 각도 [채널 0~15] — 조립한 홈 자세와 동일
// 오른쪽 0도 ↔ 왼쪽 180도 (좌우 서보가 거울로 장착됨)
const int neutral[NUM_SERVOS] = {
  98,  // 0  목(머리) (정면 보정)
  94,  // 1  허리 (정면 보정)
  94,  // 2  R 어깨 상하 (보정)
  5,   // 3  R 어깨 벌림 (보정)
  0,   // 4  R 팔꿈치
  90,  // 5  L 어깨 상하
  178, // 6  L 어깨 벌림 (보정)
  180, // 7  L 팔꿈치
  0,   // 8  R 고관절
  0,   // 9  R 허벅지
  170, // 10 R 종아리 (보정)
  100, // 11 R 발목 (보정)
  80,  // 12 L 고관절 (보정)
  170, // 13 L 허벅지 (보정)
  0,   // 14 L 종아리 (재조립: 직립=0)
  85   // 15 L 발목 (보정)
};

// 서보 방향 (반대로 움직이면 부호 뒤집기)
const int servoDir[NUM_SERVOS] = {
  +1, +1, +1, +1, +1, -1, -1, -1,
  +1, +1, +1, +1, -1, -1, -1, -1
};

// 채널별 안전 가동 범위 (측정값). 이 범위를 벗어나는 명령은 자동으로 막힘.
const int limitMin[NUM_SERVOS] = {
  17, 8, 0, 0, 0, 0, 0, 70,   // ch0/ch1: 홈(98/94) 기준 좌우 대칭 하한
  0, 0, 100, 40, 0, 100, 0, 0
};
const int limitMax[NUM_SERVOS] = {
  179, 180, 180, 180, 130, 180, 180, 180,
  90, 80, 180, 180, 90, 180, 80, 140
};

// 얕은 보행 시험값: 한 발 지지 능력과 관절 방향은 실물 검증 필요
#define GAIT_TRANSITION_MS 400  // 차렷↔얕은 굽힘 전환
#define WALK_KNEE      8   // 지지 다리의 홈 기준 굽힘량
#define WALK_THIGH     6
#define WALK_LIFT_KNEE 40  // 발을 들 때의 총 굽힘량
#define MARCH_SETTLE_MS 200
#define MARCH_HOLD_MS 500  // 제자리에서 한 발을 든 자세 유지
#define WALK_STRIDE   11   // 전후진 허벅지 이동량
#define SIDE_SPREAD    3   // 옆걸음 중에만 한쪽당 3도 벌림
#define ANKLE_ROLL    12   // t, m, 보행에서 홈 기준 좌우 기울기
// 로봇 오른쪽으로 몸을 기울일 때 각 서보의 증감 방향. t로 확인 후 개별 반전 가능
#define R_ROLL_DIR   (+1)  // 11번, 홈 100도
#define L_ROLL_DIR   (+1)  // 15번, 홈 85도
#define WALK_PHASE_MS  20  // 한 발 5+4+6+5 = 20단위 (400ms)

#define TURN_HIP_BIAS       8   // 회전 동작 전용
#define LEAN_DIR     (+1)

// 기존 회전 동작 전용
#define GAIT_STEP_DELAY_MS  40
#define CROUCH_KNEE   20   // 지지 다리 굽힘
#define CROUCH_THIGH   9
#define STEP_LIFT     10   // 드는 다리도 최대 30도 굽힘
#define STEP_STRIDE    6   // 허벅지 기준 9 +/- 6도: 음수 명령 방지
#define STEP_LEAN      4
#define TURN_DIR     (+1)

// BLE UUID (Nordic UART Service)
#define NUS_SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID       "6E400002-B5A3-F393-E0A9-E50E24DCCA9E" // 폰 → 로봇
#define NUS_TX_UUID       "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" // 로봇 → 폰

// ==========================================================
//  ▲▲▲ 설정 끝 ▲▲▲
// ==========================================================

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDR);
volatile bool walking = false;
bool gaitPlanning = false;
int commanded[NUM_SERVOS];
int gaitTarget[NUM_SERVOS];

volatile char pendingCmd = 0;   // BLE 콜백이 여기에 명령을 넣음
bool deviceConnected = false;
BLECharacteristic *txChar;

// ---------- 서보 저수준 ----------
void writeAngle(uint8_t ch, int angle) {
  // 채널별 안전 범위로 제한
  if (angle < limitMin[ch]) angle = limitMin[ch];
  if (angle > limitMax[ch]) angle = limitMax[ch];
  if (gaitPlanning) { gaitTarget[ch] = angle; return; }
  commanded[ch] = angle;
  int pulse = map(angle, 0, 180, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
  pwm.setPWM(ch, 0, pulse);
}
void moveJoint(uint8_t ch, int offset) {
  writeAngle(ch, neutral[ch] + servoDir[ch] * offset);
}

// ---------- 자세 ----------
void standNeutral() {
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) writeAngle(ch, neutral[ch]);
}

// 보행에서만 목표를 모아 20ms 간격으로 보간한다. 실제 위치 피드백은 아님.
void beginGait() {
  for (int ch=0; ch<NUM_SERVOS; ++ch) gaitTarget[ch]=commanded[ch];
  gaitPlanning=true;
}
// BLE와 시리얼에서 같은 한 글자 명령 사용. 정지/차렷을 후속 보행 명령보다 우선한다.
void queueCommand(char ch) {
  if (!ch || !strchr("nhjuitmwbdlrapks", ch)) return;
  if (ch == 's' || ch == 'n') walking = false;
  else if (pendingCmd == 's' || pendingCmd == 'n') return;
  pendingCmd = ch;
}
void readSerialCommands() {
  while (Serial.available()) queueCommand(Serial.read());
}
bool gaitMove(int ms) {
  int start[NUM_SERVOS];
  for (int ch=0; ch<NUM_SERVOS; ++ch) start[ch]=commanded[ch];
  int frames=max(1, ms/20);
  for (int i=1; i<=frames; ++i) {
    unsigned long frameStart = millis();
    readSerialCommands();
    if (!walking || pendingCmd=='s' || pendingCmd=='n') {
      walking=false;
      gaitPlanning=false;
      return false; // 현재 명령 위치 유지. 전원 차단은 아님.
    }
    gaitPlanning=false;
    for (int ch=0; ch<NUM_SERVOS; ++ch)
      writeAngle(ch, start[ch]+(gaitTarget[ch]-start[ch])*i/frames);
    gaitPlanning=true;
    // PWM 전송 시간도 20ms에 포함한다.
    unsigned long elapsed = millis() - frameStart;
    if (elapsed < 20) delay(20 - elapsed);
  }
  return true;
}
void finishGait() {
  standNeutral();
  gaitMove(GAIT_TRANSITION_MS);
  gaitPlanning=false;
}

// ---------- 다리 관절 제어 (현재 neutral 기준, 좌우 대칭) ----------
// 무릎 굽힘: bend>=0 (0=중립). R종아리 170→감소, L종아리 0→증가
void legKnee(bool R, int bend) {
  int ch = R ? CH_R_CALF : CH_L_CALF;
  writeAngle(ch, neutral[ch] + (R ? -bend : +bend));
}
// 허벅지 앞뒤: fwd>0 앞으로, <0 뒤로. R 허벅지 증가, L 허벅지 감소
void legThigh(bool R, int fwd) {
  int ch = R ? CH_R_THIGH : CH_L_THIGH;
  writeAngle(ch, neutral[ch] + (R ? +fwd : -fwd));
}
// 발목 좌우 기울기(roll). 각 발목의 실측 홈 각도를 기준으로 한다.
void ankleRoll(int amount) {
  writeAngle(CH_R_ANKLE, neutral[CH_R_ANKLE] + R_ROLL_DIR * amount);
  writeAngle(CH_L_ANKLE, neutral[CH_L_ANKLE] + L_ROLL_DIR * amount);
}

// 차렷에서 양발을 바닥에 둔 채 발목 방향만 확인한다.
void testAnkles() {
  beginGait();
  standNeutral();
  if (!gaitMove(GAIT_TRANSITION_MS)) return;
  for (int side = 1; side >= -1; side -= 2) {
    ankleRoll(side * ANKLE_ROLL);
    if (!gaitMove(400)) return;
    ankleRoll(0);
    if (!gaitMove(400)) return;
  }
  gaitPlanning = false;
}
// 좌우 기울기와 다리 벌림을 동시에 적용한다. 양수 기울기는 로봇 오른쪽.
void setHips(int lean, int spread) {
  int shift = lean * LEAN_DIR;
  writeAngle(CH_R_HIP, neutral[CH_R_HIP] + spread + shift);
  writeAngle(CH_L_HIP, neutral[CH_L_HIP] - spread + shift);
}
void legLean(int amt) {
  setHips(amt, TURN_HIP_BIAS);
}
// 한 다리 옆으로 벌리기(고관절). out>0 = 바깥쪽 (옆걸음용)
void legSplay(bool R, int out) {
  int ch = R ? CH_R_HIP : CH_L_HIP;
  writeAngle(ch, neutral[ch] + (R ? +(TURN_HIP_BIAS+out) : -(TURN_HIP_BIAS+out)));
}

// ---------- 크라우치(앉은) 기본 자세 ----------
void crouch() {
  legLean(0);
  legKnee(true, CROUCH_KNEE);  legKnee(false, CROUCH_KNEE);
  legThigh(true, CROUCH_THIGH); legThigh(false, CROUCH_THIGH);
  ankleRoll(0);
}

// 전후진(dir=+1/-1) 또는 옆걸음(dir=0). 첫발로 벌린 보폭은 두 번째 발로 닫는다.
bool walkStep(bool swingR, int dir, bool closing) {
  const int support = swingR ? -1 : 1;
  const int sideSpread = dir == 0 ? SIDE_SPREAD : 0;
  const int before = closing ? sideSpread : 0;
  const int after = closing ? 0 : sideSpread;
  const int stride = closing ? 0 : dir * WALK_STRIDE;
  // 무릎만 굽히면 발이 뒤로 빠지므로 드는 동안 허벅지도 함께 굽힌다.
  const int liftThigh = (WALK_LIFT_KNEE - WALK_KNEE) / 2;
  const int startThigh = WALK_THIGH - (closing ? dir * WALK_STRIDE / 2 : 0);

  // 100ms: 양발이 닿은 상태에서 지지할 다리 쪽으로 이동
  setHips(0, before);  // 좌우 체중 이동은 발목으로만 수행
  ankleRoll(support * ANKLE_ROLL * 2 / 3);
  if (!gaitMove(5 * WALK_PHASE_MS)) return false;

  // 80ms: 기울기를 마저 늘리며 반대쪽 발을 든다.
  ankleRoll(support * ANKLE_ROLL);
  legKnee(swingR, WALK_LIFT_KNEE);
  legThigh(swingR, startThigh + liftThigh);
  if (!gaitMove(4 * WALK_PHASE_MS)) return false;

  // 120ms: 발을 든 채 두 허벅지를 함께 움직이거나 옆걸음 폭을 바꾼다.
  setHips(0, after);
  legThigh(swingR, WALK_THIGH + stride + liftThigh);
  legThigh(!swingR, WALK_THIGH - stride / 2);
  if (!gaitMove(6 * WALK_PHASE_MS)) return false;

  // 100ms: 착지하면서 중앙으로 복귀. 다음 발은 여기서 바로 이어진다.
  legThigh(swingR, WALK_THIGH + stride);
  legKnee(swingR, WALK_KNEE);
  setHips(0, after);
  ankleRoll(0);
  return gaitMove(5 * WALK_PHASE_MS);
}

bool prepareWalk() {
  beginGait();
  setHips(0, 0);
  legKnee(true, WALK_KNEE);   legKnee(false, WALK_KNEE);
  legThigh(true, WALK_THIGH); legThigh(false, WALK_THIGH);
  ankleRoll(0);
  return gaitMove(GAIT_TRANSITION_MS);
}

// 양발을 벌리지 않고 지지발 쪽으로 먼저 기울인 뒤 반대쪽 다리만 접는다.
bool liftInPlace(bool swingR) {
  ankleRoll(swingR ? ANKLE_ROLL : -ANKLE_ROLL);
  if (!gaitMove(300)) return false;
  if (!gaitMove(MARCH_SETTLE_MS)) return false;
  legKnee(swingR, WALK_LIFT_KNEE);
  legThigh(swingR, WALK_THIGH + (WALK_LIFT_KNEE - WALK_KNEE) / 2);
  if (!gaitMove(240)) return false;
  // 같은 목표를 유지하면서도 s, n과 연결 해제를 계속 확인한다.
  if (!gaitMove(MARCH_HOLD_MS)) return false;
  legKnee(swingR, WALK_KNEE);
  legThigh(swingR, WALK_THIGH);
  if (!gaitMove(240)) return false;
  ankleRoll(0);
  return gaitMove(300);
}

void marchInPlace() {
  if (!prepareWalk()) return;
  if (!liftInPlace(true)) return;
  if (!liftInPlace(false)) return;
  finishGait();
}

void walk(int dir, bool firstRight) {
  if (!prepareWalk()) return;
  if (!walkStep(firstRight, dir, false)) return;
  if (!walkStep(!firstRight, dir, true)) return;
  finishGait();
}

// ---------- 제자리 회전 (고관절 벌림 + 허리 비틀기 조합) ----------
// ※ 전용 회전(yaw) 관절이 없어서, 발 벌림+허리로 "비틀며 끌기" 방식 (약하게 돎)
void turnStep(int steps) {
  beginGait();
  crouch(); if (!gaitMove(GAIT_TRANSITION_MS)) return;
  for (int i = 0; i < steps && walking; i++) {
    // 지지발(오른)로 무게 → 왼발 들어 벌렸다 모으며 허리 비틀기
    legLean(-STEP_LEAN * TURN_DIR); if (!gaitMove(GAIT_STEP_DELAY_MS * 6)) return;
    legKnee(false, CROUCH_KNEE + STEP_LIFT); if (!gaitMove(GAIT_STEP_DELAY_MS * 4)) return;
    writeAngle(CH_WAIST, neutral[CH_WAIST] + 8 * TURN_DIR);   // 허리 비틀기
    legSplay(false, STEP_STRIDE); if (!gaitMove(GAIT_STEP_DELAY_MS * 4)) return;
    legKnee(false, CROUCH_KNEE); if (!gaitMove(GAIT_STEP_DELAY_MS * 4)) return;
    legLean(STEP_LEAN * TURN_DIR); if (!gaitMove(GAIT_STEP_DELAY_MS * 5)) return;
    legKnee(true, CROUCH_KNEE + STEP_LIFT); if (!gaitMove(GAIT_STEP_DELAY_MS * 4)) return;
    writeAngle(CH_WAIST, neutral[CH_WAIST]);                   // 허리 복귀(몸 끌림)
    legSplay(false, 0); if (!gaitMove(GAIT_STEP_DELAY_MS * 4)) return;
    legKnee(true, CROUCH_KNEE); legLean(0); if (!gaitMove(GAIT_STEP_DELAY_MS * 3)) return;
  }
  finishGait();
}

// ---------- 손 흔들기 ----------
void waveHand() {
  moveJoint(CH_R_SHO_ROLL, 60); delay(300);
  for (int i = 0; i < 3; i++) {
    moveJoint(CH_R_ELBOW, 30);  delay(250);
    moveJoint(CH_R_ELBOW, -10); delay(250);
  }
  moveJoint(CH_R_ELBOW, 0);
  moveJoint(CH_R_SHO_ROLL, 0);
}

// ---------- 지르기(펀치) 콤보 ----------
// 팔 동작은 moveJoint 오프셋으로 좌우 자동 대칭 처리 (servoDir 반영).
// 실제 로봇에서 방향이 어색하면 아래 값의 부호/크기를 조정하세요.
#define GUARD_ELBOW    100  // 가드 시 팔꿈치 굽힘
#define GUARD_SHOULDER  35  // 가드 시 어깨 살짝 들기
#define PUNCH_ELBOW     10  // 지를 때 팔꿈치 펴기 (작을수록 곧게)
#define PUNCH_SHOULDER  70  // 지를 때 어깨 앞으로
#define WAIST_TWIST     40  // 지를 때 몸통 회전 각도

// 몸통 회전 (머리는 반대로 돌려 정면 고정)
//  dir>0 한쪽 / dir<0 반대쪽 / dir=0 정면. 방향이 반대면 부호를 바꾸세요.
void torsoTwist(int dir) {
  int w = 90 + dir * WAIST_TWIST;
  writeAngle(CH_WAIST, w);
  writeAngle(CH_HEAD, 180 - w);   // 머리를 반대로 돌려 정면 유지
}

// 한 팔 가드 자세 (몸통 정면)
void armGuard(bool isRight) {
  moveJoint(isRight ? CH_R_SHO_PITCH : CH_L_SHO_PITCH, GUARD_SHOULDER);
  moveJoint(isRight ? CH_R_ELBOW     : CH_L_ELBOW,     GUARD_ELBOW);
  torsoTwist(0);
}
// 한 팔 지르기 (앞으로 뻗기 + 몸통 회전)
//  오른손 지르기 → 몸통 왼쪽 / 왼손 지르기 → 몸통 오른쪽
void armPunch(bool isRight) {
  moveJoint(isRight ? CH_R_SHO_PITCH : CH_L_SHO_PITCH, PUNCH_SHOULDER);
  moveJoint(isRight ? CH_R_ELBOW     : CH_L_ELBOW,     PUNCH_ELBOW);
  torsoTwist(isRight ? +1 : -1);
}

// 가드 → 오른손 지르기 → 가드 → 왼손 지르기 → 가드 → 차렷
void punchCombo() {
  armGuard(true); armGuard(false);   // 1) 양손 가드 올리기
  delay(400);

  armPunch(true);  delay(250);       // 2) 오른손 지르기
  armGuard(true);  delay(250);       // 3) 오른손 가드 복귀

  armPunch(false); delay(250);       // 4) 왼손 지르기
  armGuard(false); delay(250);       // 5) 왼손 가드 복귀

  delay(200);
  standNeutral();                    // 6) 차렷 자세로
}

// ---------- 무릎 구부리기 (스쿼트) ----------
#define SQUAT_KNEE   30   // 얕은 스쿼트: 중립에서 무릎 30도 굽힘
#define SQUAT_THIGH  14   // 기존 무릎/허벅지 비율 유지 (30 * 30 / 65 반올림)
#define SQUAT_STEPS   4   // 부드럽게 나눌 단계 수

// 양 다리를 amt(0~SQUAT_KNEE)만큼 굽힌 자세로
void squatPose(int knee, int thigh) {
  legKnee(true, knee);  legKnee(false, knee);
  legThigh(true, thigh); legThigh(false, thigh);
}

// 앉았다 일어서기
void squat() {
  // 내려가기 (단계별로 부드럽게)
  for (int i = 1; i <= SQUAT_STEPS; i++) {
    squatPose(SQUAT_KNEE * i / SQUAT_STEPS, SQUAT_THIGH * i / SQUAT_STEPS);
    delay(150);
  }
  delay(500);   // 앉은 자세 유지
  // 올라오기
  for (int i = SQUAT_STEPS - 1; i >= 0; i--) {
    squatPose(SQUAT_KNEE * i / SQUAT_STEPS, SQUAT_THIGH * i / SQUAT_STEPS);
    delay(150);
  }
  standNeutral();
}

// ---------- 폰으로 상태 문자 보내기 ----------
void notifyPhone(const char *msg) {
  if (deviceConnected && txChar) {
    txChar->setValue((uint8_t *)msg, strlen(msg));
    txChar->notify();
  }
}

// ---------- BLE 콜백 ----------
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) { deviceConnected = true; }
  void onDisconnect(BLEServer *s) {
    deviceConnected = false;
    walking = false;
    BLEDevice::startAdvertising();   // 다시 광고해서 재연결 가능하게
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    String v = c->getValue().c_str();
    for (unsigned int i = 0; i < v.length(); i++) {
      queueCommand(v[i]);
    }
  }
};

// ---------- 명령 처리 ----------
// Alignment tests only: test the uncalibrated range below the right hip's nominal zero.
// Keep normal limits intact. Always unload the test offset, even on stop/disconnect.
void testHipAlignment(int peak) {
  if (peak < 1 || peak > 10) return;
  for (int ch = 0; ch < NUM_SERVOS; ++ch) {
    if (commanded[ch] != neutral[ch]) {
      notifyPhone("send n first\n");
      return;
    }
  }
  for (int step = 1; step < 2 * peak && walking; ++step) {
    const int inward = min(step, 2 * peak - step);
    const int pulse = map(-inward, 0, 180, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
    pwm.setPWM(CH_R_HIP, 0, max(128, pulse));
    commanded[CH_R_HIP] = -inward;
    writeAngle(CH_L_HIP, neutral[CH_L_HIP] + inward);
    writeAngle(CH_R_ANKLE, neutral[CH_R_ANKLE] - R_ROLL_DIR * inward);
    writeAngle(CH_L_ANKLE, neutral[CH_L_ANKLE] + L_ROLL_DIR * inward);
    for (int tick = 0; tick < (inward == peak ? 15 : 7); ++tick) {
      readSerialCommands();
      if (!walking || pendingCmd == 's' || pendingCmd == 'n') {
        walking = false;
        break;
      }
      delay(20);
    }
  }
  standNeutral();
}

void handleCommand(char cmd) {
  switch (cmd) {
    case 'n': walking = false; standNeutral();       notifyPhone("neutral\n"); break;
    case 'h': case 'j': case 'u': case 'i': {
      const int peak = cmd == 'h' ? 4 : cmd == 'j' ? 6 : cmd == 'u' ? 8 : 10;
      walking = true;
      notifyPhone("hip test\n");
      testHipAlignment(peak);
      walking = false;
      break;
    }
    case 't': walking = true;  notifyPhone("ankles\n");      testAnkles(); walking = false; break;
    case 'm': walking = true;  notifyPhone("march\n");       marchInPlace(); walking = false; break;
    case 'w': walking = true;  notifyPhone("forward\n");     walk(+1, true); walking = false; break;
    case 'b': walking = true;  notifyPhone("backward\n");    walk(-1, false); walking = false; break;
    case 'd': walking = true;  notifyPhone("strafe\n");      walk(0, true);  walking = false; break;
    case 'l': walking = true;  notifyPhone("strafe_left\n"); walk(0, false); walking = false; break;
    case 'r': walking = true;  notifyPhone("turn\n");     turnStep(1); walking = false; break;
    case 'a': notifyPhone("wave\n"); waveHand();      break;
    case 'p': notifyPhone("punch\n"); punchCombo();   break;
    case 'k': notifyPhone("squat\n"); squat();        break;
    case 's': walking = false; notifyPhone("stop\n"); break;
  }
}

// ---------- 셋업 / 루프 ----------
void setup() {
  Serial.begin(9600);
  Wire.begin();
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(100);
  standNeutral();

  // BLE 시작
  BLEDevice::init("HELIOS");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService *service = server->createService(NUS_SERVICE_UUID);

  // RX: 폰 → 로봇 (Write)
  BLECharacteristic *rxChar = service->createCharacteristic(
    NUS_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rxChar->setCallbacks(new RxCallbacks());

  // TX: 로봇 → 폰 (Notify)
  txChar = service->createCharacteristic(
    NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  service->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println(F("HELIOS BLE ready. Advertising as 'HELIOS'."));
}

void loop() {
  // 유선 시리얼로도 명령 가능
  readSerialCommands();
  // BLE로 받은 명령 처리
  if (pendingCmd) {
    char c = pendingCmd;
    pendingCmd = 0;
    handleCommand(c);
  }
}