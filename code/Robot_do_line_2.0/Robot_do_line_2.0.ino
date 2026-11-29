// ============================================================================
// LINE FOLLOWER ROBOT v7.3 — MULTI-PATH + MULTI-BUTTON + SMOOTH BRAKE-TURN
// ============================================================================
// Toi uu vs v6.0:
//   [A1] Fixed-point PID (khong float trong vong lap nong)
//   [B1] Anti-windup + smooth dead band
//   [B3] Checkpoint-based recovery direction
//   [B4] Configurable turn speed ratio
//   [C2] Position EMA filtering
//   [v7] 3 nut bam chon Path (D4/D11/D13), nut D12 bat/tat + giu 2s calib
//   [v7] PATHA/PATHB nhap kich ban rieng cho san A/B, luu EEPROM (6 slots)
//   [v7] Da bo: Gain Scheduling, Adaptive Speed, speedCurveK,
//        CC(coastMaxMs cmd), GN(narrowSpeedRatio cmd), LHS/LHR cmd, LOG feature
// ============================================================================

#include <SoftwareSerial.h>
#include <EEPROM.h>

void dp(const __FlashStringHelper* s);
void dp(const char* s);
void dp(int v);
void dp(unsigned int v);
void dp(long v);
void dp(unsigned long v);
void printFlt(float val);
void dp(char c);
void dln();
void dln(const __FlashStringHelper* s);
void logMsg(const __FlashStringHelper* m);
void printVal(const __FlashStringHelper* name, long val);
void printCalInfo();
void readSerialSource(Stream &src, char* buf, uint8_t &idx, unsigned long &lastRxT);

// ============================================================================
// 1. CAU HINH CHAN
// ============================================================================
#define PWMA 5
#define AIN1 7
#define AIN2 6
#define PWMB 10
#define BIN1 8
#define BIN2 9

#define SENSOR_COUNT 8
const uint8_t sensorPins[SENSOR_COUNT] = {A0, A1, A2, A3, A4, A5, A6, A7};
const uint8_t adcChannels[SENSOR_COUNT] = {0, 1, 2, 3, 4, 5, 6, 7};

#define BT_RX 3
#define BT_TX 2

// === [v7] MULTI-BUTTON + POWER SWITCH ===
// Cong tac bat/tat nguon dieu khien
#define POWER_SW_PIN 12       // D12: Cong tac bat/tat

// 3 nut bam chon Path (Pull-up noi, nhan = LOW)
#define BTN1_PIN     4        // D4:  Nut 1 — Path 1 (A|B)
#define BTN2_PIN    11        // D11: Nut 2 — Path 2 (A|B)
#define BTN3_PIN    13        // D13: Nut 3 — Path 3 (A|B)

// STATUS_LED khong dung D13 nua vi D13 la BTN3
// (Co the them LED rieng neu can, hien tai bo LED status)

// ============================================================================
// 2. HANG SO HE THONG
// ============================================================================
#define EEPROM_MAGIC       0xD9  // v7.1 + Reverse Brake
#define EEPROM_ADDR_MAGIC  0
#define EEPROM_ADDR_CONFIG 1

// EEPROM luu tru kich ban (Path Planning) — 3 path x 2 san (A/B)
// Layout: [MagicByte][Len][Data x MAX_PATH_LEN] cho moi slot
#define EEPROM_PATH_MAGIC      0x50  // Ky tu 'P'
#define EEPROM_ADDR_PATH_BASE  300
// Moi slot = 1(magic) + 1(len) + MAX_PATH_LEN(data) = 18 bytes
// Slot 0: Path1-A (300..317), Slot 1: Path1-B (318..335)
// Slot 2: Path2-A (336..353), Slot 3: Path2-B (354..371)
// Slot 4: Path3-A (372..389), Slot 5: Path3-B (390..407)
#define PATH_SLOT_SIZE         (2 + MAX_PATH_LEN)  // 18 bytes/slot
#define PATH_SLOT_COUNT        6                     // 3 paths x 2 courts

#define MAX_PATH_LEN       16
#define POSITION_CENTER    0
#define CALIB_DURATION_MS  5000

#define BTN_DEBOUNCE_MS     40       // Loc rung phim 40ms
#define BTN_LONG_PRESS_MS   2000     // Nhan giu 2s de kich hoat Calib
#define BTN_DOUBLE_PRESS_MS 400      // Thoi gian toi da giua 2 lan bam de nhan la double-click
#define START_DELAY_DEFAULT 500      // Dem lui xuat phat an toan (500ms)

#define LINE_LOST_TIMEOUT_MS_DEFAULT 2000
#define FORWARD_LOST_TIMEOUT_MS   2000
#define FORWARD_LOST_MIN_MS        150
#define FORWARD_LOST_STAB_MS       100

#define SOFT_LINE_THRESH          120
#define LINE_TOTAL_MIN            180
#define LINE_CONF_MIN             180
#define LINE_GOOD_CONF            360
#define LINE_STABLE_POS           90
#define LINE_STABLE_VEL           80

#define RECOVER_HOLD_STABLE_MS_DEFAULT 600
#define RECOVER_HOLD_RACE_MS_DEFAULT   400
#define RECOVER_SWEEP_MS_DEFAULT       500
#define RECOVER_WIDE_STEP_MS_DEFAULT   300
#define RECOVER_FAIL_MS          2000
#define RECOVER_BASE_RATIO         80
#define RECOVER_TURN_RATIO_DEFAULT 75
#define LOST_RIGHT_RATIO_DEFAULT   25

#define CHECKPOINT_COUNT            6
#define CHECKPOINT_MIN_INTERVAL_MS 700

const int16_t DEFAULT_PHYS_POS[SENSOR_COUNT] = {
  -350, -250, -150, -50, 50, 150, 250, 350
};

#define BM_THRESH_DEFAULT      500
#define BM_WINDOW_MS_DEFAULT    40
#define BM_MIN_HITS_DEFAULT      3
#define BM_EDGE_BOOST_DEFAULT    1
#define INTERSECT_COOLDOWN_DEFAULT   1200
#define DEAD_BAND_DEFAULT            50
#define TURN_SEEK_TIMEOUT_MS         2500
#define TURN_LEAVE_MIN_MS            120
#define TURN_LEAVE_TIMEOUT_MS        600
#define TURN_LEAVE_CLEAR_HITS          3   // So lan doc !centerSensorsOnLine() lien tiep
#define TURN_APPROACH_SCALE_PCT       65   // % turnSpeedRatio khi mat ria cham line moi
#define TURN_BRAKE_MS                 18   // Phanh xoay nguoc ngan triet tieu quan tinh xoay
#define TURN_BRAKE_SCALE_PCT          45   // % turnSpeedRatio cho luc phanh xoay nguoc
#define TURN_CROSS_GUARD_MS          250   // Thoi gian toi da cho thoat vach ngang neu bi TO
#define STABILIZE_MS                 150

// Reverse-brake khi phat hien nga ba
#define BRAKE_REVERSE_MS_DEFAULT     80   // Thoi gian dao chieu phanh (ms), 50-150
#define BRAKE_REVERSE_RATIO_DEFAULT  60   // % baseSpeed cho luc phanh nguoc (30-100)

#define CMD_BUF_SIZE                  48

// v6.0 defaults
#define TURN_SPEED_RATIO_DEFAULT     60
#define FWD_LOST_SPEED_DEFAULT      100

// ============================================================================
// 3. CAU TRUC DU LIEU
// ============================================================================
enum IntersectType : uint8_t {
  IT_NONE = 0, IT_CROSS = 1, IT_T_LEFT = 2, IT_T_RIGHT = 3, IT_T_BOTH = 4
};
enum State : uint8_t {
  ST_IDLE = 0, ST_CALIBRATING = 1, ST_READY = 2, ST_RUNNING = 3, ST_STOPPED = 4
};
enum IntersectPhase : uint8_t {
  IP_NONE = 0, IP_BRAKE = 1, IP_TURN_LEAVE = 2, IP_TURNING = 3, IP_TURN_BRAKE = 4, IP_STAB = 5
};
enum RecoverPhase : uint8_t {
  RP_NONE = 0, RP_HOLD_VECTOR = 1, RP_SWEEP_PRIMARY = 2, RP_SWEEP_WIDE = 3
};
enum ForwardLostPhase : uint8_t { FL_NONE = 0, FL_DRIVING = 1, FL_STAB = 2 };
enum CheckpointType : uint8_t { CP_NONE = 0, CP_STABLE = 1, CP_XING = 2, CP_MANUAL = 3 };
enum RunMode : uint8_t { MODE_STABLE = 0, MODE_RACE = 1 };

struct Checkpoint {
  int16_t pos, vel;
  unsigned long t;
  uint8_t pathIdx, type, confidence;
  int8_t dir;
};

struct RobotConfig {
  float   Kp, Ki, Kd;
  int16_t baseSpeed, maxSpeed, minPWM;
  float   integralLimit, dAlpha;
  int16_t sensorMin[SENSOR_COUNT];
  int16_t sensorMax[SENSOR_COUNT];
  int16_t physPos[SENSOR_COUNT];
  uint16_t intersectCooldown;
  int16_t  deadBand;
  int8_t   motorDirL, motorDirR;
  bool     motorSwapLR;
  uint8_t  motorTrimL, motorTrimR;  // % cong suat dong co (50..150%, mac dinh 100)
  uint16_t bmThresh, bmWindowMs;
  uint8_t  bmMinHits, bmEdgeBoost;
  uint16_t recoverHoldStableMs, recoverHoldRaceMs;
  uint16_t recoverSweepMs, recoverWideStepMs;
  uint8_t  recoverTurnRatio;
  uint8_t  forwardLostSpeedRatio;
  // v7.0
  uint8_t  turnSpeedRatio;     // 30-100 (% baseSpeed khi quay)
  int8_t   lostRightRatio;     // -100..100 (% do lech phai co dinh khi mat line, mac dinh 25)
  uint16_t lineLostTimeoutMs;  // Thoi gian mat line toi da truoc khi dung xe (ms), mac dinh 2000
  // v7.1 — Reverse brake
  uint16_t brakeReverseMs;     // Thoi gian dao chieu phanh khi gap nga ba (ms), 0=tat
  uint8_t  brakeReverseRatio;  // % baseSpeed cho luc phanh nguoc (30-100)
};

// ============================================================================
// 4. BIEN TOAN CUC
// ============================================================================
SoftwareSerial bt(BT_RX, BT_TX);
RobotConfig    cfg;
State          state          = ST_IDLE;
IntersectPhase intersectPhase = IP_NONE;
RecoverPhase   recoverPhase   = RP_NONE;
ForwardLostPhase forwardLostPhase = FL_NONE;
RunMode        runMode        = MODE_STABLE;

char    path[MAX_PATH_LEN];
uint8_t pathLen = 0, pathIdx = 0;
bool    replayActive = false;

// === [v7] Multi-path storage: 3 path x 2 san (A/B) ===
char    pathStore[PATH_SLOT_COUNT][MAX_PATH_LEN];
uint8_t pathStoreLen[PATH_SLOT_COUNT] = {0};

// Chon path hien tai (0-2 = Path 1-3), court (0=A, 1=B)
uint8_t selectedPathNum  = 0;   // 0,1,2 tuong ung Path 1,2,3
uint8_t selectedCourt    = 0;   // 0=San A, 1=San B
bool    powerEnabled     = true; // Mac dinh BAT san sang hoat dong

// === [v7] Multi-button state ===
struct BtnState {
  bool lastReading;
  bool state;
  unsigned long lastDebounceT;
  unsigned long pressT;
  bool longTriggered;
  uint8_t clickCount;         // Dem so lan bam
  unsigned long lastClickT;   // Thoi gian bam gan nhat (de phat hien double-click)
};
BtnState btns[3];
const uint8_t btnPins[3] = {BTN1_PIN, BTN2_PIN, BTN3_PIN};
BtnState pwrBtn;               // Nut D12 (Bat/Tat & Giu 2s Calib)

// Start Countdown (dem lui xuat phat an toan)
uint16_t startDelayMs = START_DELAY_DEFAULT;
unsigned long startCountdownT = 0;
bool isCountingDown = false;

int16_t  sRaw[SENSOR_COUNT], sNorm[SENSOR_COUNT];
int32_t  linePos      = POSITION_CENTER;
uint8_t  activeCount  = 0;
uint8_t  softActiveCount = 0;
uint16_t sensorTotal  = 0;
uint16_t lineConfidence = 0;
bool     lineUsable   = false;
bool     lineFound    = true;
int8_t   lastDir      = 0;
int16_t  lastKnownPos = 0;
int16_t  lineVel      = 0;
unsigned long lineLostAt = 0;
uint16_t lineLostEvents = 0;

// Fixed-point PID state — Q12 integer arithmetic, zero float in hot loop
int32_t  pErr = 0, pLastErr = 0;
int32_t  pIntegral_ms = 0;   // accumulated error in err*ms
int32_t  iAccum_us    = 0;   // microsecond remainder accumulator
int32_t  pFilterD     = 0;   // filtered derivative (err/sec)
int32_t  pOut         = 0;   // PWM output
uint32_t pidT         = 0;
bool     pidFirstRun  = true;

// Precomputed Q12 gains (cfg.Kp*4096 etc.) — recalc on config change
int32_t pid_kp_q12 = 0, pid_ki_q12 = 0, pid_kd_q12 = 0;
uint8_t pid_dAlpha_q8 = 31;

int16_t mL = 0, mR = 0;

char    cmdBufBT[CMD_BUF_SIZE];  uint8_t cmdIdxBT  = 0; unsigned long rxTimeBT  = 0;
char    cmdBufSER[CMD_BUF_SIZE]; uint8_t cmdIdxSER = 0; unsigned long rxTimeSER = 0;

unsigned long calStart = 0;
unsigned long intersectT = 0;
char          pendingAction = 0;
unsigned long phaseStartT = 0, turnStartT = 0;
uint8_t       turnLeaveClearHits = 0;
bool          turnApproachSlow   = false;
bool          turnWaitCrossClear = false;
unsigned long recoverStartT = 0, recoverPhaseT = 0;
int8_t        recoverDir = 1;
uint8_t       recoverAttempts = 0;
unsigned long forwardLostStartT = 0;
int8_t        forwardLostDir = 0;
int16_t       forwardLostPos = 0;

unsigned long runLoops = 0;

bool calValid = false;
uint8_t mtestStep = 0;
unsigned long mtestStepT = 0;
bool ftestActive = false;
unsigned long ftestStartT = 0;
int16_t ftestSpeed = 0;
uint8_t ftestLastSec = 0;

uint8_t       lastBitmask = 0;
IntersectType lastIntersectType = IT_NONE;
IntersectType bmCandidateType   = IT_NONE;
unsigned long bmWindowStart = 0;
uint8_t       bmHitCount    = 0;

Checkpoint checkpoints[CHECKPOINT_COUNT];
uint8_t checkpointHead = 0, checkpointCount = 0;
unsigned long lastStableCheckpointT = 0;

// ============================================================================
// 5. DOC CAM BIEN ANALOG TRUYEN THONG (ON DINH TU TEST_OK_30_4)
// ============================================================================
// Da bo ADC ISR vi gay nhieu cheo kenh va xung dot voi SoftwareSerial.
// Dung analogRead() truc tiep giup tin hieu cam bien sach va calib chuan 100%.

// ============================================================================
// 6. PID GAIN PRECOMPUTATION  [A1]
// ============================================================================
void precomputePIDGains() {
  pid_kp_q12    = (int32_t)(cfg.Kp * 4096.0f);
  pid_ki_q12    = (int32_t)(cfg.Ki * 4096.0f);
  pid_kd_q12    = (int32_t)(cfg.Kd * 4096.0f);
  pid_dAlpha_q8 = (uint8_t)constrain((int)(cfg.dAlpha * 256.0f), 1, 255);
}

// ============================================================================
// 7. BITMASK DETECTOR
// ============================================================================
uint8_t getBitmask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < SENSOR_COUNT; i++)
    if (sNorm[i] > (int16_t)cfg.bmThresh) mask |= (1 << i);
  return mask;
}

IntersectType classifyBitmask(uint8_t m) {
  uint8_t cnt = __builtin_popcount(m);
  bool hasL = (m & 0b00000011);   // S0 or S1
  bool hasR = (m & 0b11000000);   // S6 or S7
  uint8_t centerCnt = __builtin_popcount(m & 0b00111100);
  bool centerCore = (m & 0b00011000);

  if (cnt < 4) return IT_NONE;
  if (cnt < 6 && centerCnt < 2 && !centerCore) return IT_NONE;
  if ((hasL || hasR) && centerCnt == 0) return IT_NONE;
  // [DA TAT BO LOC ZICZAC/RUNG LAC] Dong duoi truoc day chan nhan dien nga ba va goc 90 do khi xe bi dao dong:
  // if (cnt < 6 && abs((int)linePos) > 320 && abs((int)lineVel) > 160) return IT_NONE;

  if (cnt >= 6 && hasL && hasR) return IT_CROSS;
  if (hasL && !hasR && cnt >= 4) return IT_T_LEFT;
  if (hasR && !hasL && cnt >= 4) return IT_T_RIGHT;
  if (hasL && hasR && cnt >= 4)  return IT_T_BOTH;
  return IT_NONE;
}

bool compatibleTypes(IntersectType a, IntersectType b) {
  if (a == IT_NONE || b == IT_NONE) return true;
  if (a == b) return true;
  if (a == IT_CROSS || b == IT_CROSS) return true;
  if (a == IT_T_BOTH || b == IT_T_BOTH) return true;
  return false;
}

IntersectType mergeTypes(IntersectType a, IntersectType b) {
  if (a == IT_CROSS || b == IT_CROSS) return IT_CROSS;
  if (a == IT_T_BOTH || b == IT_T_BOTH) return IT_T_BOTH;
  return (a != IT_NONE) ? a : b;
}

bool detectIntersection() {
  uint8_t m = lastBitmask;
  IntersectType type = classifyBitmask(m);
  if (type != IT_NONE) {
    bool hard = cfg.bmEdgeBoost && (sNorm[0] > (int16_t)cfg.bmThresh) &&
                (sNorm[7] > (int16_t)cfg.bmThresh) && (__builtin_popcount(m) >= 6);
    if (bmWindowStart == 0 || !compatibleTypes(bmCandidateType, type)) {
      bmWindowStart = millis(); bmHitCount = 1;
      bmCandidateType = type; lastIntersectType = type;
    } else {
      bmHitCount++;
      bmCandidateType = mergeTypes(bmCandidateType, type);
      lastIntersectType = bmCandidateType;
    }
    if (hard) {
      lastIntersectType = IT_CROSS;
      bmWindowStart = 0; bmHitCount = 0; bmCandidateType = IT_NONE;
      return true;
    }
    if ((millis() - bmWindowStart >= cfg.bmWindowMs) && (bmHitCount >= cfg.bmMinHits)) {
      bmWindowStart = 0; bmHitCount = 0; bmCandidateType = IT_NONE;
      return true;
    }
  } else {
    if (bmWindowStart > 0 && millis() - bmWindowStart > cfg.bmWindowMs * 2) {
      bmWindowStart = 0; bmHitCount = 0;
      bmCandidateType = IT_NONE; lastIntersectType = IT_NONE;
    }
  }
  return false;
}

// ============================================================================
// 8. MOTOR CONTROL
// ============================================================================
void stopMotors() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); analogWrite(PWMA, 0);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); analogWrite(PWMB, 0);
  mL = mR = 0;
}

void setMotor(uint8_t pwm, uint8_t in1, uint8_t in2, int16_t speed) {
  speed = constrain(speed, -cfg.maxSpeed, cfg.maxSpeed);
  if (speed > 0) {
    if (speed < cfg.minPWM) speed = cfg.minPWM;
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  analogWrite(pwm, speed);
  } else if (speed < 0) {
    speed = -speed;
    if (speed < cfg.minPWM) speed = cfg.minPWM;
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); analogWrite(pwm, speed);
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); analogWrite(pwm, 0);
  }
}

void setMotorL(int16_t speed) {
  int16_t s = (int16_t)((int32_t)speed * cfg.motorDirL * cfg.motorTrimL / 100);
  if (cfg.motorSwapLR) setMotor(PWMB, BIN1, BIN2, s);
  else                 setMotor(PWMA, AIN1, AIN2, s);
}
void setMotorR(int16_t speed) {
  int16_t s = (int16_t)((int32_t)speed * cfg.motorDirR * cfg.motorTrimR / 100);
  if (cfg.motorSwapLR) setMotor(PWMA, AIN1, AIN2, s);
  else                 setMotor(PWMB, BIN1, BIN2, s);
}

// ============================================================================
// 9. MOTOR TESTING (NON-BLOCKING)
// ============================================================================
void startMtest() {
  if (state == ST_RUNNING) { logMsg(F("[ERR] Dung truoc.")); return; }
  if (mtestStep != 0 || ftestActive) { logMsg(F("[MTEST] Doi test xong.")); return; }
  if (isCountingDown) isCountingDown = false;
  intersectT = millis(); bmWindowStart = 0; bmHitCount = 0;
  mtestStep = 1; mtestStepT = millis();
  logMsg(F("[MTEST] Start"));
}

void updateMtest() {
  if (mtestStep == 0) return;
  unsigned long now = millis();
  switch (mtestStep) {
    case 1: setMotorL(cfg.baseSpeed); setMotorR(0);
            dp(F("[MT] 1.LF-TraiTien("));
            dp(cfg.motorSwapLR ? F("KenhB") : F("KenhA"));
            dln(F(")"));
            mtestStep = 2; mtestStepT = now; break;
    case 2: if (now-mtestStepT>=1000) { stopMotors();
            mtestStep = 3; mtestStepT = now; } break;
    case 3: if (now-mtestStepT>=500) { setMotorL(-cfg.baseSpeed); setMotorR(0);
            dp(F("[MT] 2.LB-TraiLui("));
            dp(cfg.motorSwapLR ? F("KenhB") : F("KenhA"));
            dln(F(")"));
            mtestStep = 4; mtestStepT = now; } break;
    case 4: if (now-mtestStepT>=1000) { stopMotors();
            mtestStep = 5; mtestStepT = now; } break;
    case 5: if (now-mtestStepT>=500) { setMotorL(0); setMotorR(cfg.baseSpeed);
            dp(F("[MT] 3.RF-PhaiTien("));
            dp(cfg.motorSwapLR ? F("KenhA") : F("KenhB"));
            dln(F(")"));
            mtestStep = 6; mtestStepT = now; } break;
    case 6: if (now-mtestStepT>=1000) { stopMotors();
            mtestStep = 7; mtestStepT = now; } break;
    case 7: if (now-mtestStepT>=500) { setMotorL(0); setMotorR(-cfg.baseSpeed);
            dp(F("[MT] 4.RB-PhaiLui("));
            dp(cfg.motorSwapLR ? F("KenhA") : F("KenhB"));
            dln(F(")"));
            mtestStep = 8; mtestStepT = now; } break;
    case 8: if (now-mtestStepT>=1000) { stopMotors(); mtestStep = 0;
            bmWindowStart = 0; bmHitCount = 0; intersectT = millis();
            logMsg(F("[MT] Done!")); } break;
  }
}

// Test chay thang lien tuc 5 giay de can luc 2 banh (FTEST / FWD5)
void startFtest(int16_t spd) {
  if (state == ST_RUNNING) { logMsg(F("[ERR] Dung truoc.")); return; }
  if (mtestStep != 0 || ftestActive) { logMsg(F("[FTEST] Doi test xong.")); return; }
  if (isCountingDown) isCountingDown = false;
  intersectT = millis(); bmWindowStart = 0; bmHitCount = 0;
  ftestSpeed = (spd > 0) ? (int16_t)constrain(spd, 1, 255) : cfg.baseSpeed;
  ftestActive = true;
  ftestStartT = millis();
  ftestLastSec = 0;
  setMotorL(ftestSpeed);
  setMotorR(ftestSpeed);
  dp(F("[FTEST] Chay thang 5s, speed=")); dp(ftestSpeed); dln();
}

void updateFtest() {
  if (!ftestActive) return;
  unsigned long now = millis();
  unsigned long elapsed = now - ftestStartT;

  uint8_t curSec = (uint8_t)(elapsed / 1000);
  if (curSec > ftestLastSec && curSec < 5) {
    ftestLastSec = curSec;
    dp(F("[FTEST] ")); dp(curSec); dln(F("s/5s..."));
  }

  if (elapsed >= 5000) {
    stopMotors();
    ftestActive = false;
    bmWindowStart = 0; bmHitCount = 0; intersectT = millis();
    logMsg(F("[FTEST] Done 5s -> Stop"));
  }
}

// ============================================================================
// 10. DEFAULTS & EEPROM
// ============================================================================
void loadDefaults() {
  cfg.Kp = 0.04f; cfg.Ki = 0.0f; cfg.Kd = 0.15f;
  cfg.baseSpeed = 100; cfg.maxSpeed = 200; cfg.minPWM = 30;
  cfg.integralLimit = 5000.0f; cfg.dAlpha = 0.12f;
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    cfg.sensorMin[i] = 0; cfg.sensorMax[i] = 1023;
    cfg.physPos[i] = DEFAULT_PHYS_POS[i];
  }
  cfg.intersectCooldown = INTERSECT_COOLDOWN_DEFAULT;
  cfg.deadBand = DEAD_BAND_DEFAULT;
  cfg.motorDirL = 1; cfg.motorDirR = 1; cfg.motorSwapLR = false;
  cfg.motorTrimL = 100; cfg.motorTrimR = 100;
  cfg.bmThresh = BM_THRESH_DEFAULT; cfg.bmWindowMs = BM_WINDOW_MS_DEFAULT;
  cfg.bmMinHits = BM_MIN_HITS_DEFAULT; cfg.bmEdgeBoost = BM_EDGE_BOOST_DEFAULT;
  cfg.recoverHoldStableMs = RECOVER_HOLD_STABLE_MS_DEFAULT;
  cfg.recoverHoldRaceMs   = RECOVER_HOLD_RACE_MS_DEFAULT;
  cfg.recoverSweepMs      = RECOVER_SWEEP_MS_DEFAULT;
  cfg.recoverWideStepMs   = RECOVER_WIDE_STEP_MS_DEFAULT;
  cfg.recoverTurnRatio    = RECOVER_TURN_RATIO_DEFAULT;
  cfg.forwardLostSpeedRatio = FWD_LOST_SPEED_DEFAULT;
  cfg.turnSpeedRatio  = TURN_SPEED_RATIO_DEFAULT;
  cfg.lostRightRatio  = LOST_RIGHT_RATIO_DEFAULT;
  cfg.lineLostTimeoutMs = LINE_LOST_TIMEOUT_MS_DEFAULT;
  cfg.brakeReverseMs    = BRAKE_REVERSE_MS_DEFAULT;
  cfg.brakeReverseRatio = BRAKE_REVERSE_RATIO_DEFAULT;
  precomputePIDGains();
}

void saveAllPathsEEPROM();

void saveEEPROM() {
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC);
  EEPROM.put(EEPROM_ADDR_CONFIG, cfg);
  saveAllPathsEEPROM();
  logMsg(F("[EEPROM] Da luu."));
}

bool loadEEPROM() {
  if (EEPROM.read(EEPROM_ADDR_MAGIC) != EEPROM_MAGIC) return false;
  EEPROM.get(EEPROM_ADDR_CONFIG, cfg);
  if (cfg.baseSpeed <= 0 || cfg.baseSpeed > 255 || cfg.maxSpeed <= 0 || cfg.maxSpeed > 255) return false;
  if (cfg.Kp < 0 || cfg.Kp > 100 || isnan(cfg.Kp)) return false;
  if (cfg.motorDirL != 1 && cfg.motorDirL != -1) cfg.motorDirL = 1;
  if (cfg.motorDirR != 1 && cfg.motorDirR != -1) cfg.motorDirR = 1;
  if (cfg.motorTrimL < 50 || cfg.motorTrimL > 150) cfg.motorTrimL = 100;
  if (cfg.motorTrimR < 50 || cfg.motorTrimR > 150) cfg.motorTrimR = 100;

  precomputePIDGains();
  return true;
}

bool checkCalibrationValid() {
  for (uint8_t i = 0; i < SENSOR_COUNT; i++)
    if ((cfg.sensorMax[i] - cfg.sensorMin[i]) < 100) return false;
  return true;
}

// ============================================================================
// 11. DUAL OUTPUT HELPERS
// ============================================================================
void dp(const __FlashStringHelper* s) { Serial.print(s);   bt.print(s);   }
void dp(const char* s)                { Serial.print(s);   bt.print(s);   }
void dp(int v)                        { Serial.print(v);   bt.print(v);   }
void dp(unsigned int v)               { Serial.print(v);   bt.print(v);   }
void dp(long v)                       { Serial.print(v);   bt.print(v);   }
void dp(unsigned long v)              { Serial.print(v);   bt.print(v);   }
void dp(char c)                       { Serial.print(c);   bt.print(c);   }
void printFlt(float val) {
  if (val < 0) { dp('-'); val = -val; }
  long whole = (long)val;
  long frac = (long)((val - (float)whole) * 10000.0f + 0.5f);
  dp(whole); dp('.');
  if (frac < 1000) dp('0');
  if (frac < 100)  dp('0');
  if (frac < 10)   dp('0');
  dp(frac);
}
void dln()                            { Serial.println();  bt.println();  }
void dln(const __FlashStringHelper* s){ Serial.println(s); bt.println(s); }
void logMsg(const __FlashStringHelper* m) { Serial.println(m); bt.println(m); }
void printVal(const __FlashStringHelper* name, long val) {
  dp(name); dp(F("=")); dp(val); dln();
}

// ============================================================================
// 12. PATH MANAGEMENT & EEPROM STORAGE — MULTI-PATH [v7]
// ============================================================================
// slotIndex: 0=P1A, 1=P1B, 2=P2A, 3=P2B, 4=P3A, 5=P3B
uint8_t getSlotIndex(uint8_t pathNum, uint8_t court) {
  return pathNum * 2 + court;  // pathNum=0..2, court=0(A)/1(B)
}

void printPath() {
  dp(F("[PATH] P")); dp((int)(selectedPathNum+1));
  dp(selectedCourt == 0 ? F("A") : F("B"));
  dp(F(" Len=")); dp((int)pathLen);
  dp(F(" Next="));
  if (pathIdx < pathLen) { dp((int)(pathIdx+1)); dp(F(":")); dp(path[pathIdx]); }
  else dp(F("END"));
  dp(F(" ["));
  for (uint8_t i = 0; i < pathLen; i++) {
    if (i == pathIdx) dp(F(">"));
    dp(path[i]);
    if (i < pathLen-1) dp(F(" "));
  }
  dp(F("]")); dln();
}

// Luu 1 slot vao EEPROM
void saveSlotEEPROM(uint8_t slot) {
  if (slot >= PATH_SLOT_COUNT) return;
  uint16_t base = EEPROM_ADDR_PATH_BASE + (uint16_t)slot * PATH_SLOT_SIZE;
  EEPROM.update(base, EEPROM_PATH_MAGIC);
  EEPROM.update(base + 1, pathStoreLen[slot]);
  for (uint8_t i = 0; i < MAX_PATH_LEN; i++) {
    EEPROM.update(base + 2 + i, (i < pathStoreLen[slot]) ? pathStore[slot][i] : 0);
  }
}

// Luu tat ca slot
void saveAllPathsEEPROM() {
  for (uint8_t s = 0; s < PATH_SLOT_COUNT; s++) {
    saveSlotEEPROM(s);
  }
}

// Load 1 slot tu EEPROM
bool loadSlotEEPROM(uint8_t slot) {
  if (slot >= PATH_SLOT_COUNT) return false;
  uint16_t base = EEPROM_ADDR_PATH_BASE + (uint16_t)slot * PATH_SLOT_SIZE;
  if (EEPROM.read(base) != EEPROM_PATH_MAGIC) return false;
  uint8_t len = EEPROM.read(base + 1);
  if (len == 0 || len > MAX_PATH_LEN) return false;
  for (uint8_t i = 0; i < len; i++) {
    char c = (char)EEPROM.read(base + 2 + i);
    if (c != 'S' && c != 'L' && c != 'R' && c != 'E' && c != 'F') {
      pathStoreLen[slot] = 0; return false;
    }
    pathStore[slot][i] = c;
  }
  pathStoreLen[slot] = len;
  return true;
}

// Load tat ca slot tu EEPROM
void loadAllPathsEEPROM() {
  for (uint8_t s = 0; s < PATH_SLOT_COUNT; s++) {
    if (!loadSlotEEPROM(s)) {
      pathStoreLen[s] = 0;
    }
  }
}

// Chon path hien tai tu store -> active path
void activateSelectedPath() {
  uint8_t slot = getSlotIndex(selectedPathNum, selectedCourt);
  pathLen = pathStoreLen[slot];
  for (uint8_t i = 0; i < pathLen; i++) path[i] = pathStore[slot][i];
  pathIdx = 0;
  dp(F("[SEL] P")); dp((int)(selectedPathNum+1));
  dp(selectedCourt == 0 ? F("A") : F("B"));
  if (pathLen > 0) {
    dp(F(" -> ")); printPath();
  } else {
    dln(F(" (chua co path)"));
  }
}

void resetPath() {
  pathLen = 0; pathIdx = 0;
  uint8_t slot = getSlotIndex(selectedPathNum, selectedCourt);
  pathStoreLen[slot] = 0;
  saveSlotEEPROM(slot);
  dp(F("[PATH] Da xoa P")); dp((int)(selectedPathNum+1));
  dp(selectedCourt == 0 ? F("A") : F("B")); dln();
}

bool parsePathAB(char* cmd, uint8_t court);

// parsePath cho lenh "PATH x,x,x" (ghi vao slot hien tai)
bool parsePath(char* cmd) {
  return parsePathAB(cmd, selectedCourt);
}

// parsePathAB cho lenh "PATHA x,x,x" hoac "PATHB x,x,x"
// Tu dong nhan dang san A/B va so Path (1, 2, 3), mac dinh dung selectedPathNum hien tai
bool parsePathAB(char* cmd, uint8_t court) {
  char* p = cmd + 4; // bo qua "PATH"
  uint8_t targetPath = selectedPathNum;
  if (*p >= '1' && *p <= '3') {
    targetPath = *p - '1';
    p++;
  }
  if (*p == 'A' || *p == 'a') {
    court = 0;
    p++;
  } else if (*p == 'B' || *p == 'b') {
    court = 1;
    p++;
  }
  while (*p == ' ' || *p == '\t') p++;
  if (*p >= '1' && *p <= '3') {
    targetPath = *p - '1';
    p++;
  }
  while (*p == ' ' || *p == '\t') p++;

  uint8_t count = 0;
  char tmp[MAX_PATH_LEN];
  while (*p && count < MAX_PATH_LEN) {
    if (*p == ' ' || *p == ',' || *p == '-' || *p == ';') { p++; continue; }
    char c = *p;
    if (c=='S'||c=='L'||c=='R'||c=='E'||c=='F') {
      tmp[count++] = c;
      if (c == 'E') break;
    } else { dp(F("[PATH] ERR '")); dp(c); dln(); return false; }
    p++;
  }
  if (count == 0) { logMsg(F("[PATH] ERR: rong.")); return false; }
  if (tmp[count-1] != 'E') {
    if (count < MAX_PATH_LEN) tmp[count++] = 'E';
    else { logMsg(F("[PATH] ERR: day.")); return false; }
  }
  uint8_t slot = getSlotIndex(targetPath, court);
  for (uint8_t i = 0; i < count; i++) pathStore[slot][i] = tmp[i];
  pathStoreLen[slot] = count;
  saveSlotEEPROM(slot);
  dp(F("[PATH] OK P")); dp((int)(targetPath+1));
  dp(court == 0 ? F("A") : F("B"));
  dp(F(" ["));
  for (uint8_t i = 0; i < count; i++) {
    dp(tmp[i]);
    if (i < count-1) dp(F(" "));
  }
  dln(F("]"));
  // Neu dang chon dung slot nay thi cap nhat path hien tai
  if (targetPath == selectedPathNum && court == selectedCourt) {
    for (uint8_t i = 0; i < count; i++) path[i] = tmp[i];
    pathLen = count; pathIdx = 0;
  }
  return true;
}

// In tat ca path da luu
void printAllPaths() {
  dln(F("=== ALL PATHS ==="));
  for (uint8_t pn = 0; pn < 3; pn++) {
    for (uint8_t ct = 0; ct < 2; ct++) {
      uint8_t slot = pn * 2 + ct;
      dp(F("P")); dp((int)(pn+1)); dp(ct == 0 ? F("A") : F("B"));
      dp(F(": "));
      if (pathStoreLen[slot] > 0) {
        for (uint8_t i = 0; i < pathStoreLen[slot]; i++) {
          dp(pathStore[slot][i]);
          if (i < pathStoreLen[slot]-1) dp(F(" "));
        }
      } else {
        dp(F("(trong)"));
      }
      dln();
    }
  }
  dp(F("Hien tai: P")); dp((int)(selectedPathNum+1));
  dp(selectedCourt == 0 ? F("A") : F("B")); dln();
}

bool setReplayStep(uint16_t stepNo) {
  if (pathLen == 0) { logMsg(F("[REPLAY] Chua co path.")); return false; }
  if (stepNo < 1 || stepNo > pathLen) {
    dp(F("[REPLAY] 1..")); dp((int)pathLen); dln(); return false;
  }
  pathIdx = (uint8_t)(stepNo - 1);
  replayActive = true;
  bmWindowStart = 0; bmHitCount = 0;
  bmCandidateType = IT_NONE; lastIntersectType = IT_NONE;
  dp(F("[REPLAY] ->")); dp((int)stepNo); dp(F(":")); dp(path[pathIdx]); dln();
  return true;
}

bool parseReplayCmd(const char* cmd, const char* pfx, uint16_t &v) {
  uint8_t pl = strlen(pfx);
  if (strncmp(cmd, pfx, pl) != 0) return false;
  const char* p = cmd + pl;
  if (*p < '0' || *p > '9') return false;
  v = 0;
  for (; *p; p++) {
    if (*p < '0' || *p > '9') return false;
    v = v * 10 + (*p - '0');
    if (v > MAX_PATH_LEN) { v = MAX_PATH_LEN + 1; break; }
  }
  return true;
}

bool isReplayPrefix(const char* cmd) {
  return (strncmp(cmd,"REPLAY",6)==0 || strncmp(cmd,"STEP",4)==0 ||
          strncmp(cmd,"RETURN",6)==0 || strncmp(cmd,"RET",3)==0);
}


// ============================================================================
// 13. STATE MACHINE & HELPERS
// ============================================================================
const __FlashStringHelper* stName(State s) {
  switch(s) {
    case ST_IDLE:        return F("IDLE");
    case ST_CALIBRATING: return F("CAL");
    case ST_READY:       return F("READY");
    case ST_RUNNING:     return F("RUN");
    case ST_STOPPED:     return F("STOP");
    default:             return F("?");
  }
}
const __FlashStringHelper* modeName(RunMode m) {
  return (m == MODE_RACE) ? F("RACE") : F("STABLE");
}

void resetPID() {
  pErr = pLastErr = pIntegral_ms = iAccum_us = pFilterD = pOut = 0;
  lastDir = 0; lastKnownPos = 0;
  pidT = micros(); pidFirstRun = true;
}

void resetRunState() {
  stopMotors(); resetPID();
  lineFound = true; lineUsable = false;
  lineConfidence = 0; sensorTotal = 0; softActiveCount = 0;
  lineLostAt = 0; lineLostEvents = 0;
  intersectPhase = IP_NONE; recoverPhase = RP_NONE;
  intersectT = millis(); pendingAction = 0;
  turnStartT = 0; turnLeaveClearHits = 0;
  turnApproachSlow = false; turnWaitCrossClear = false;
  recoverStartT = 0; recoverPhaseT = 0;
  recoverDir = 1; recoverAttempts = 0;
  bmWindowStart = 0; bmHitCount = 0;
  bmCandidateType = IT_NONE; lastIntersectType = IT_NONE;
  lastBitmask = 0; lineVel = 0; runLoops = 0;
  checkpointHead = 0; checkpointCount = 0; lastStableCheckpointT = 0;
  forwardLostPhase = FL_NONE; forwardLostStartT = 0;
  forwardLostDir = 0; forwardLostPos = 0;
}

void cancelMtest() {
  if (mtestStep != 0) { stopMotors(); mtestStep = 0; logMsg(F("[MTEST] Huy.")); }
}

void cancelFtest() {
  if (ftestActive) { stopMotors(); ftestActive = false; logMsg(F("[FTEST] Huy.")); }
}

void setState(State ns) {
  if (ns == ST_STOPPED || ns == ST_IDLE) stopMotors();
  if (ns == state) return;
  dp(F("[STATE] ")); dp(stName(state)); dp(F("->")); dp(stName(ns)); dln();
  if (state == ST_RUNNING) stopMotors();

  switch (ns) {
    case ST_IDLE:
      cancelMtest(); cancelFtest(); stopMotors(); break;

    case ST_CALIBRATING:
      cancelMtest(); cancelFtest(); stopMotors();
      for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        cfg.sensorMin[i] = 1023; cfg.sensorMax[i] = 0;
      }
      calValid = false; calStart = millis();
      logMsg(F("[CAL] 5s...")); break;

    case ST_READY:
      cancelMtest(); cancelFtest(); stopMotors();
      pathIdx = 0; resetRunState();
      calValid = checkCalibrationValid();
      if (!calValid) logMsg(F("[WARN] CAL chua hop le!"));
      logMsg(F("[READY] GO de chay.")); printPath(); break;

    case ST_RUNNING:
      cancelMtest(); cancelFtest();
      if (!calValid) logMsg(F("[WARN] Cal?"));
      if (!replayActive) pathIdx = 0;
      replayActive = false;
      logMsg(pathLen > 0 ? F("[RUN] PATH") : F("[RUN] PID"));
      resetRunState(); logMsg(F(">>> GO <<<")); break;

    case ST_STOPPED:
      cancelMtest(); cancelFtest(); stopMotors();
      intersectPhase = IP_NONE; recoverPhase = RP_NONE;
      forwardLostPhase = FL_NONE;
      dp(F("[STOP] Mat vach: ")); dp(lineLostEvents); dln(); break;
  }
  state = ns;
}

// ============================================================================
// 14. SENSOR READING & POSITION
// ============================================================================
// Doc truc tiep bang analogRead() on dinh nhu ban test_OK_30_4
void readSensors() {
  activeCount = 0; softActiveCount = 0; sensorTotal = 0;

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    sRaw[i] = analogRead(sensorPins[i]);
    int16_t range = cfg.sensorMax[i] - cfg.sensorMin[i];
    if (range < 10) range = 10;
    sNorm[i] = (int16_t)constrain(
      1000L - (int32_t)(sRaw[i] - cfg.sensorMin[i]) * 1000L / range, 0, 1000);

    if (sNorm[i] > 50) sensorTotal += sNorm[i];
    if (sNorm[i] > SOFT_LINE_THRESH) softActiveCount++;
    if (sNorm[i] > (int16_t)cfg.bmThresh) activeCount++;
  }

  int16_t conf = (int16_t)min((uint16_t)1000, (uint16_t)(sensorTotal / 3));
  conf += (int16_t)activeCount * 70;
  if (activeCount > 5) conf -= (int16_t)(activeCount - 5) * 120;
  lineConfidence = (uint16_t)constrain(conf, 0, 1000);
  lineUsable = (softActiveCount > 0 && sensorTotal >= LINE_TOTAL_MIN && lineConfidence >= LINE_CONF_MIN);
}

// Position calculation — zero phase-lag
void calcPosition() {
  int32_t wSum  = 0;
  int32_t total = 0;
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    if (sNorm[i] > 100) {
      int32_t weight = (int32_t)sNorm[i];
      // Giam trong so sensor bien khi co nhieu sensor sang
      if ((i == 0 || i == 7) && activeCount > 1) weight >>= 1;
      wSum  += weight * cfg.physPos[i];
      total += weight;
    }
  }
  if (total > 0 && lineUsable) {
    int16_t newPos = (int16_t)(wSum / total);
    // Tinh van toc thay doi vi tri (EMA tren van toc, vi tri phan hoi tuc thi)
    lineVel   = (int16_t)(((int32_t)lineVel * 3 + (newPos - lastKnownPos)) >> 2);
    linePos   = newPos;
    lineFound = true;
    if (linePos > cfg.deadBand) lastDir = 1;
    else if (linePos < -cfg.deadBand) lastDir = -1;
    lastKnownPos = (int16_t)linePos;
    lineLostAt = 0;
  } else {
    if (lineFound) {
      lineFound = false;
      lineLostAt = millis();
      lineLostEvents++;
    }
  }
}

// ============================================================================
// 15. INTERSECTION HELPERS
// ============================================================================
bool centerSensorsOnLine() {
  return (sNorm[3] > (int16_t)cfg.bmThresh || sNorm[4] > (int16_t)cfg.bmThresh);
}

// Mat ria phia huong cua dang cham vach -> bao hieu sap vao tam line moi
bool approachSensorOnLine() {
  if (pendingAction == 'L') {
    return (sNorm[1] > (int16_t)cfg.bmThresh || sNorm[2] > (int16_t)cfg.bmThresh);
  }
  return (sNorm[5] > (int16_t)cfg.bmThresh || sNorm[6] > (int16_t)cfg.bmThresh);
}

// [B4] Configurable turn speed + scalePct + reverseSpin (phanh xoay)
void drivePendingTurn(uint8_t scalePct, bool reverseSpin) {
  bool left = (pendingAction == 'L');
  if (reverseSpin) left = !left;
  int16_t baseTurn = (int16_t)((int32_t)cfg.baseSpeed * cfg.turnSpeedRatio / 100);
  int16_t spd = max((int16_t)((int32_t)baseTurn * scalePct / 100), cfg.minPWM);
  setMotorL(left ? -spd :  spd);
  setMotorR(left ?  spd : -spd);
}

// ============================================================================
// 16. CHECKPOINT SYSTEM  [B3]
// ============================================================================
int8_t preferredRecoverDir() {
  if (lastDir != 0) return lastDir;
  if (lineVel > 0) return 1;
  if (lineVel < 0) return -1;
  if (lastKnownPos > 0) return 1;
  if (lastKnownPos < 0) return -1;
  return 1;
}

Checkpoint* latestCheckpoint() {
  if (checkpointCount == 0) return NULL;
  return &checkpoints[(checkpointHead + CHECKPOINT_COUNT - 1) % CHECKPOINT_COUNT];
}

void pushCheckpoint(uint8_t type, uint8_t confidence) {
  Checkpoint &cp = checkpoints[checkpointHead];
  cp.pos = lastKnownPos; cp.vel = lineVel; cp.t = millis();
  cp.pathIdx = pathIdx; cp.type = type;
  cp.confidence = confidence; cp.dir = preferredRecoverDir();
  checkpointHead = (checkpointHead + 1) % CHECKPOINT_COUNT;
  if (checkpointCount < CHECKPOINT_COUNT) checkpointCount++;
}

void maybeSaveStableCheckpoint() {
  unsigned long now = millis();
  if (!lineUsable || lineConfidence < LINE_GOOD_CONF) return;
  if (intersectPhase != IP_NONE || recoverPhase != RP_NONE) return;
  if (activeCount < 1 || activeCount > 3) return;
  if (abs((int)linePos) > LINE_STABLE_POS) return;
  if (abs((int)lineVel) > LINE_STABLE_VEL) return;
  if (now - lastStableCheckpointT < CHECKPOINT_MIN_INTERVAL_MS) return;
  lastStableCheckpointT = now;
  pushCheckpoint(CP_STABLE, (uint8_t)min((uint16_t)255, (uint16_t)(lineConfidence / 4)));
}

// ============================================================================
// 17. INTERSECTION STATE MACHINE
// ============================================================================
void calcPID();  // forward declaration

void startIntersection() {
  if (pathIdx >= pathLen) {
    logMsg(F("[WARN] Het path! Dung.")); setState(ST_STOPPED); return;
  }
  pendingAction = path[pathIdx++];
  pushCheckpoint(CP_XING, 240);

  if (pendingAction == 'E') { logMsg(F("[ACT] Ve dich!")); setState(ST_STOPPED); return; }

  if (pendingAction == 'S') {
    intersectPhase = IP_NONE; intersectT = millis();
    bmWindowStart = 0; bmHitCount = 0; lastIntersectType = IT_NONE;
    return;
  }

  if (pendingAction == 'F') {
    pathIdx--; pendingAction = 0;
    intersectPhase = IP_NONE; intersectT = millis();
    bmWindowStart = 0; bmHitCount = 0; lastIntersectType = IT_NONE;
    return;
  }

  // Phanh dao chieu roi cua: luon di qua IP_BRAKE
  // (neu brakeReverseMs=0 thi IP_BRAKE ket thuc ngay lap tuc -> IP_TURN_LEAVE)
  intersectPhase = IP_BRAKE; phaseStartT = millis();
}

void updateIntersection() {
  // === IP_BRAKE: Dao chieu dong co de giam quan tinh, sau do cua ngay ===
  if (intersectPhase == IP_BRAKE) {
    unsigned long elapsed = millis() - phaseStartT;
    if (elapsed < cfg.brakeReverseMs) {
      // Dao chieu: cho motor chay nguoc voi brakeReverseRatio% baseSpeed
      int16_t brakeSpd = max((int16_t)((int32_t)cfg.baseSpeed * cfg.brakeReverseRatio / 100), cfg.minPWM);
      setMotorL(-brakeSpd);
      setMotorR(-brakeSpd);
    } else {
      // Het thoi gian phanh -> dung han, chuyen thang sang cua (bo qua Coast)
      stopMotors();
      if (pendingAction != 'L' && pendingAction != 'R') {
        dp(F("[W] Act? '")); dp(pendingAction); dp(F("' ->R")); dln();
        pendingAction = 'R';
      }
      turnLeaveClearHits = 0;
      turnApproachSlow   = false;
      turnWaitCrossClear = false;
      intersectPhase = IP_TURN_LEAVE;
      phaseStartT = millis(); turnStartT = phaseStartT;
    }
    return;
  }

  if (intersectPhase == IP_TURN_LEAVE) {
    unsigned long now = millis();
    if (now - turnStartT >= TURN_SEEK_TIMEOUT_MS) {
      logMsg(F("[ERR] Turn TO! Dung.")); setState(ST_STOPPED); return;
    }
    drivePendingTurn(100, false);
    unsigned long leaveMs = now - phaseStartT;
    bool onLine = centerSensorsOnLine();
    if (!onLine) {
      if (turnLeaveClearHits < 255) turnLeaveClearHits++;
    } else {
      turnLeaveClearHits = 0;
    }
    bool minDone = (leaveMs >= TURN_LEAVE_MIN_MS);
    bool centerClear = (turnLeaveClearHits >= TURN_LEAVE_CLEAR_HITS);
    if ((minDone && centerClear) || leaveMs >= TURN_LEAVE_TIMEOUT_MS) {
      // Neu het 600ms ma van dang nam tren vach ngang rong (>4 mat), cho thoat vach ngang truoc khi chot line moi
      turnWaitCrossClear = (onLine && activeCount > 4);
      turnApproachSlow   = false;
      intersectPhase = IP_TURNING; phaseStartT = now;
    }
    return;
  }

  if (intersectPhase == IP_TURNING) {
    unsigned long now = millis();
    if (now - turnStartT >= TURN_SEEK_TIMEOUT_MS) {
      logMsg(F("[ERR] Turn TO! Dung.")); setState(ST_STOPPED); return;
    }
    bool onLine = centerSensorsOnLine();
    if (turnWaitCrossClear) {
      if (!onLine || activeCount <= 4 || (now - phaseStartT >= TURN_CROSS_GUARD_MS)) {
        turnWaitCrossClear = false;
      }
    }
    if (!turnWaitCrossClear && onLine) {
      intersectPhase = IP_TURN_BRAKE; phaseStartT = now;
      return;
    }
    if (!turnWaitCrossClear && approachSensorOnLine()) turnApproachSlow = true;
    drivePendingTurn(turnApproachSlow ? TURN_APPROACH_SCALE_PCT : 100, false);
    return;
  }

  if (intersectPhase == IP_TURN_BRAKE) {
    unsigned long now = millis();
    if (now - phaseStartT < TURN_BRAKE_MS) {
      drivePendingTurn(TURN_BRAKE_SCALE_PCT, true);
    } else {
      stopMotors();
      resetPID();  // Reset PID ngay khi bat dau IP_STAB de tranh giat khau D
      intersectPhase = IP_STAB; phaseStartT = now;
    }
    return;
  }

  if (intersectPhase == IP_STAB) {
    unsigned long elapsed = millis() - phaseStartT;
    if (elapsed >= STABILIZE_MS) {
      intersectPhase = IP_NONE; intersectT = millis();
      bmWindowStart = 0; bmHitCount = 0; lastIntersectType = IT_NONE;
    } else {
      // Tang toc muot tu 55% -> 95% baseSpeed kem PID nhe trong stabilize
      calcPID();
      int16_t pct = 55 + (int16_t)(elapsed * 40UL / STABILIZE_MS);
      int16_t spd = max((int16_t)((int32_t)cfg.baseSpeed * pct / 100), cfg.minPWM);
      int32_t lim = (int32_t)spd * 6 / 10;
      int32_t corr = constrain(pOut, -lim, lim);
      setMotorL(spd + (int16_t)corr);
      setMotorR(spd - (int16_t)corr);
    }
    return;
  }
}

void handleIntersection() {
  if (intersectPhase == IP_NONE) {
    if (millis() - intersectT <= cfg.intersectCooldown) return;
    if (!detectIntersection()) return;
    startIntersection();
  } else {
    updateIntersection();
  }
}

// ============================================================================
// 18. FORWARD-ON-LOST STATE MACHINE
// ============================================================================
void handleForwardLost() {
  unsigned long now = millis();
  // Chi chap nhan recovered khi da chay vuot nguong toi thieu FORWARD_LOST_MIN_MS de khong bat nham duoi line cu
  bool recovered = (lineUsable && lineConfidence >= LINE_CONF_MIN &&
                    (now - forwardLostStartT >= FORWARD_LOST_MIN_MS));

  if (forwardLostPhase == FL_NONE) {
    forwardLostPhase = FL_DRIVING;
    forwardLostStartT = now;
    forwardLostDir = lastDir;
    forwardLostPos = lastKnownPos;
    return;
  }

  if (forwardLostPhase == FL_DRIVING) {
    if (now - forwardLostStartT >= cfg.lineLostTimeoutMs) {
      logMsg(F("[SAFETY] FWD-L qua 2s! Dung.")); setState(ST_STOPPED); return;
    }
    if (recovered) {
      // Khong stopMotors() dot ngot ma tiep tuc duy tri quan tinh chuyen sang FL_STAB
      forwardLostPhase = FL_STAB;
      forwardLostStartT = now;
      return;
    }
    int16_t fwdSpd = max((int16_t)((int32_t)cfg.baseSpeed * cfg.forwardLostSpeedRatio / 100), cfg.minPWM);
    // Do lech phai co dinh theo % (cfg.lostRightRatio)
    int16_t turn = (int16_t)((int32_t)fwdSpd * cfg.lostRightRatio / 100);
    int16_t maxTurn = (int16_t)((int32_t)fwdSpd * 65 / 100);
    turn = constrain(turn, -maxTurn, maxTurn);
    setMotorL(fwdSpd + turn); setMotorR(fwdSpd - turn);
    return;
  }

  if (forwardLostPhase == FL_STAB) {
    if (now - forwardLostStartT >= FORWARD_LOST_STAB_MS) {
      forwardLostPhase = FL_NONE; forwardLostStartT = 0;
      pathIdx++;
      resetPID(); intersectT = millis();
      bmWindowStart = 0; bmHitCount = 0; lastIntersectType = IT_NONE;
      return;
    }
    calcPID();
    int32_t lim = (int32_t)cfg.baseSpeed * 4 / 10;
    int32_t corr = constrain(pOut, -lim, lim);
    int16_t spd = max((int16_t)((int32_t)cfg.baseSpeed * 7 / 10), cfg.minPWM);
    setMotorL(spd + (int16_t)corr);
    setMotorR(spd - (int16_t)corr);
    return;
  }
}


// ============================================================================
// 19. PID CONTROLLER  [A1][B1]
// ============================================================================
// Toan bo integer — khong float nao trong vong lap nong.
// [B1] Smooth dead band + anti-windup

void calcPID() {
  uint32_t now = micros();
  int32_t err = linePos - POSITION_CENTER;

  // --- Mat line: bam theo huong cuoi ---
  if (!lineFound) {
    int32_t lostErr = (int32_t)lastKnownPos * 3 / 2;
    if (lostErr > -500 && lostErr < 500) lostErr = (int32_t)lastDir * 500;
    pErr = lostErr;
    pIntegral_ms = 0;
    iAccum_us = 0;
    pOut = (pid_kp_q12 * pErr) / 4096L;
    pLastErr = pErr;
    pidT = now;
    return;
  }

  // --- [B1] Smooth dead band: quadratic ramp thay vi cat cung ---
  if (cfg.deadBand > 0 && abs(err) < cfg.deadBand) {
    err = (int32_t)err * abs(err) / cfg.deadBand;
  }
  pErr = err;

  // --- Tinh dt ---
  uint32_t dt_us = now - pidT;
  pidT = now;
  if (dt_us == 0 || dt_us > 100000UL) dt_us = 1000;

  // --- Khau P (Q12) ---
  int32_t P_q12 = pid_kp_q12 * pErr;

  // --- Khau I (tich luy chinh xac tung microsecond) ---
  int32_t prev_iAccum = iAccum_us;
  iAccum_us += (int32_t)pErr * (int32_t)dt_us;
  int32_t dIntegral_ms = iAccum_us / 1000L;
  pIntegral_ms += dIntegral_ms;
  iAccum_us %= 1000L;

  int32_t intLim_ms = (int32_t)(cfg.integralLimit * 1000.0f);
  if (intLim_ms < 0) intLim_ms = 2000000000L;
  pIntegral_ms = constrain(pIntegral_ms, -intLim_ms, intLim_ms);

  // [B1] Anti-windup: giam 50% tich phan khi sai so doi chieu
  if ((pErr > 0 && pLastErr < 0) || (pErr < 0 && pLastErr > 0)) {
    pIntegral_ms >>= 1;
    iAccum_us = 0;
  }

  int32_t I_q12 = 0;
  if (pid_ki_q12 != 0) {
    I_q12 = (int32_t)(((int32_t)pid_ki_q12 * (pIntegral_ms / 100L)) / 10L);
  }

  // --- Khau D (van toc goc error/second) ---
  int32_t D_q12 = 0;
  if (!pidFirstRun) {
    int32_t dErr = pErr - pLastErr;
    // rawD tinh chuan don vi error/second
    int32_t rawD = ((int32_t)dErr * 1000000L) / (int32_t)dt_us;
    // Loc thong thap EMA
    pFilterD = ((int32_t)pid_dAlpha_q8 * rawD +
                (int32_t)(256 - pid_dAlpha_q8) * pFilterD) >> 8;
    // D_q12 = Kd_q12 * pFilterD
    D_q12 = pid_kd_q12 * pFilterD;
  } else {
    pidFirstRun = false;
  }

  pLastErr = pErr;

  // --- Tong hop dau ra (Q12 sang PWM so nguyen) ---
  int32_t total_q12 = P_q12 + I_q12 + D_q12;
  int32_t outPWM = total_q12 / 4096L;

  // [B1] Anti-windup chong bao hoa dong co
  int32_t maxOut = (int32_t)cfg.maxSpeed;
  if ((outPWM > maxOut && pErr > 0) || (outPWM < -maxOut && pErr < 0)) {
    // Hoan tac buoc tich phan vua cong
    pIntegral_ms -= dIntegral_ms;
    iAccum_us = prev_iAccum;
  }

  pOut = constrain(outPWM, -maxOut, maxOut);
}

// ============================================================================
// 20. DRIVE — SIMPLE SPEED  [v7]
// ============================================================================
// Da bo Adaptive Speed va speedCurveK. Dung baseSpeed truc tiep.
void drive() {
  int16_t base;

  if (runMode == MODE_RACE) {
    base = cfg.maxSpeed;
  } else {
    base = cfg.baseSpeed;
  }

  if (base < cfg.minPWM) base = cfg.minPWM;

  int32_t corr = constrain(pOut, -(int32_t)base, (int32_t)base);
  mL = base + (int16_t)corr;
  mR = base - (int16_t)corr;
  setMotorL(mL);
  setMotorR(mR);
}

// ============================================================================
// 21. LOST-LINE RECOVERY  [B3]
// ============================================================================
uint16_t recoverHoldMs() {
  return (runMode == MODE_RACE) ? cfg.recoverHoldRaceMs : cfg.recoverHoldStableMs;
}

int16_t recoverBaseSpeed() {
  return max((int16_t)((int32_t)cfg.baseSpeed * RECOVER_BASE_RATIO / 100), cfg.minPWM);
}

void driveRecoveryHold() {
  int16_t base = recoverBaseSpeed();

  // Co dinh huong lech phai theo ty le % nguoi dung cau hinh (LR<%>):
  // Banh trai chay nhanh hon (base + turn), banh phai chay cham hon (base - turn) de xe luon uon cong sang phai
  int16_t turn = (int16_t)((int32_t)base * cfg.lostRightRatio / 100);

  // Gioi han toi da 65% cong suat de xe om cua on dinh, khong bi xoay tron dot ngot
  int16_t maxTurn = (int16_t)((int32_t)base * 65 / 100);
  turn = constrain(turn, -maxTurn, maxTurn);

  setMotorL(base + turn);
  setMotorR(base - turn);
}

void driveRecoverySweep(bool pivot) {
  int16_t base = pivot ? 0 : recoverBaseSpeed();
  int16_t turn = max((int16_t)((int32_t)cfg.baseSpeed * cfg.recoverTurnRatio / 100), cfg.minPWM);
  setMotorL(base + recoverDir * turn);
  setMotorR(base - recoverDir * turn);
}

void driveRecoveryWide() {
  uint16_t slot = (uint16_t)((millis() - recoverPhaseT) / cfg.recoverWideStepMs);
  int8_t dir = (slot & 1) ? -recoverDir : recoverDir;
  int16_t spd = max((int16_t)((int32_t)cfg.baseSpeed * cfg.recoverTurnRatio / 100), cfg.minPWM);
  setMotorL(dir * spd);
  setMotorR(-dir * spd);
}

void startRecovery(RecoverPhase nextPhase) {
  unsigned long now = millis();

  // [B3] Dung checkpoint data de chon huong recovery tot hon
  Checkpoint* cp = latestCheckpoint();
  if (cp != NULL && (now - cp->t) < 3000) {
    // Checkpoint gan day -> uu tien huong tu checkpoint
    recoverDir = cp->dir;
    // Neu checkpoint co velocity manh -> uu tien velocity
    if (abs(cp->vel) > 100)
      recoverDir = (cp->vel > 0) ? 1 : -1;
  } else {
    recoverDir = preferredRecoverDir();
  }

  recoverPhase = nextPhase;
  recoverStartT = now; recoverPhaseT = now;
  recoverAttempts++;
}

void finishRecovery() {
  recoverPhase = RP_NONE;
  recoverAttempts = 0; lineLostAt = 0;
  resetPID();
}

bool handleRecovery() {
  bool recovered = (lineUsable && lineConfidence >= LINE_CONF_MIN);

  if (recoverPhase == RP_NONE) {
    if (!recovered) { startRecovery(RP_HOLD_VECTOR); return true; }
    return false;
  }

  unsigned long now = millis();
  if (recovered) { finishRecovery(); return false; }

  if (now - recoverStartT > cfg.lineLostTimeoutMs) {
    logMsg(F("[SAFETY] Mat line qua 2s! Dung."));
    setState(ST_STOPPED); return true;
  }

  switch (recoverPhase) {
    case RP_HOLD_VECTOR:
      driveRecoveryHold();
      if (now - recoverPhaseT >= recoverHoldMs()) {
        recoverPhase = RP_SWEEP_PRIMARY; recoverPhaseT = now;
      }
      break;
    case RP_SWEEP_PRIMARY:
      driveRecoverySweep(false);
      if (now - recoverPhaseT >= cfg.recoverSweepMs) {
        recoverPhase = RP_SWEEP_WIDE; recoverPhaseT = now;
      }
      break;
    case RP_SWEEP_WIDE:
      driveRecoveryWide();
      break;
    default:
      recoverPhase = RP_NONE; break;
  }
  return true;
}

// ============================================================================
// 22. CALIBRATION
// ============================================================================
// Dung analogRead() truc tiep de lay chuan trang/den chinh xac nhat
void updateCalibration() {
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    int16_t v = analogRead(sensorPins[i]);
    if (v < cfg.sensorMin[i]) cfg.sensorMin[i] = v;
    if (v > cfg.sensorMax[i]) cfg.sensorMax[i] = v;
  }
  if (millis() - calStart >= CALIB_DURATION_MS) {
    logMsg(F("[CAL] Xong!"));
    printCalInfo();
    saveEEPROM();
    calValid = checkCalibrationValid();
    if (!calValid) logMsg(F("[WARN] Range sensor nho (<100)!"));
    setState(ST_READY);
  }
}

void printCalInfo() {
  dln(F("=== KET QUA CAL ==="));
  dp(F("      Min  Max  Rng")); dln();
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    dp(F("S")); dp((int)i); dp(F(": "));
    dp(cfg.sensorMin[i]); dp(F("  "));
    dp(cfg.sensorMax[i]); dp(F("  "));
    int16_t rng = cfg.sensorMax[i] - cfg.sensorMin[i];
    dp(rng);
    if (rng < 100) dp(F(" LOW!"));
    dln();
  }
  dp(F("Cal: ")); dln(checkCalibrationValid() ? F("OK") : F("FAIL"));
}


// ============================================================================
// 23. INFO & HELP
// ============================================================================
void printTuneInfo() {
  dln(F("=== TUNE v7.3 ==="));
  printVal(F("CD(CoolMs)   "), cfg.intersectCooldown);
  printVal(F("LTO(LostTOms)"), cfg.lineLostTimeoutMs);
  printVal(F("LR(LostRight)"), cfg.lostRightRatio);
  printVal(F("LS(Sweep)    "), cfg.recoverSweepMs);
  printVal(F("LW(Wide)     "), cfg.recoverWideStepMs);
  printVal(F("LT(TurnRt%)  "), cfg.recoverTurnRatio);
  printVal(F("FL(FwdLost%) "), cfg.forwardLostSpeedRatio);
  printVal(F("TS(TurnSpd%) "), cfg.turnSpeedRatio);
  printVal(F("BT(BmThresh) "), cfg.bmThresh);
  printVal(F("BW(BmWinMs)  "), cfg.bmWindowMs);
  printVal(F("BH(BmMinHit) "), cfg.bmMinHits);
  printVal(F("BE(EdgeBoost)"), cfg.bmEdgeBoost);
  printVal(F("GD(DeadBand) "), cfg.deadBand);
  printVal(F("BR(BrakeMs)  "), cfg.brakeReverseMs);
  printVal(F("BP(Brake%Spd)"), cfg.brakeReverseRatio);
}

void printInfo() {
  dln(F("===== CFG v7.0 ====="));
  dp(F("State:")); dp(stName(state));
  dp(F(" Mode:")); dp(modeName(runMode));
  dp(F(" Pwr:")); dp(powerEnabled ? F("ON") : F("OFF")); dln();
  dp(F("Select: P")); dp((int)(selectedPathNum+1));
  dp(selectedCourt == 0 ? F("A") : F("B")); dln();
  dp(F("PID Kp=")); printFlt(cfg.Kp);
  dp(F(" Ki=")); printFlt(cfg.Ki);
  dp(F(" Kd=")); printFlt(cfg.Kd); dln();
  dp(F("Q12: kp=")); dp(pid_kp_q12);
  dp(F(" ki=")); dp(pid_ki_q12);
  dp(F(" kd=")); dp(pid_kd_q12);
  dp(F(" dA=")); dp((int)pid_dAlpha_q8); dln();
  dp(F("Spd B=")); dp(cfg.baseSpeed);
  dp(F(" M=")); dp(cfg.maxSpeed);
  dp(F(" min=")); dp(cfg.minPWM); dln();
  dp(F("Motor DL=")); dp((int)cfg.motorDirL);
  dp(F(" DR=")); dp((int)cfg.motorDirR);
  dp(F(" Swap=")); dp(cfg.motorSwapLR ? F("Y (Tr=B,Ph=A)") : F("N (Tr=A,Ph=B)")); dln();
  dp(F("Trim L=")); dp(cfg.motorTrimL); dp(F("% R=")); dp(cfg.motorTrimR); dln(F("%"));
  printTuneInfo(); printPath();
  dln(F("===================="));
}

void printCheckpointInfo() {
  dln(F("=== CHECKPOINT ==="));
  dp(F("Cnt=")); dp((int)checkpointCount); dln();
  for (uint8_t n = 0; n < checkpointCount; n++) {
    uint8_t idx = (checkpointHead + CHECKPOINT_COUNT - checkpointCount + n) % CHECKPOINT_COUNT;
    Checkpoint &cp = checkpoints[idx];
    dp(F("#")); dp((int)n);
    dp(F(" t:")); dp((int)cp.type);
    dp(F(" p:")); dp((int)cp.pos);
    dp(F(" v:")); dp((int)cp.vel);
    dp(F(" d:")); dp((int)cp.dir);
    dp(F(" q:")); dp((int)cp.confidence);
    dp(F(" age:")); dp((unsigned long)(millis()-cp.t)); dln();
  }
}

// ============================================================================
// 24. NUT BAM VAT LY & STATUS LED — MULTI-BUTTON [v7]
// ============================================================================
void setupButtons() {
  pinMode(BTN1_PIN, INPUT_PULLUP);
  pinMode(BTN2_PIN, INPUT_PULLUP);
  pinMode(BTN3_PIN, INPUT_PULLUP);
  pinMode(POWER_SW_PIN, INPUT_PULLUP);
  for (uint8_t i = 0; i < 3; i++) {
    btns[i].lastReading = HIGH;
    btns[i].state = HIGH;
    btns[i].lastDebounceT = 0;
    btns[i].pressT = 0;
    btns[i].longTriggered = false;
    btns[i].clickCount = 0;
    btns[i].lastClickT = 0;
  }
  pwrBtn.lastReading = HIGH;
  pwrBtn.state = HIGH;
  pwrBtn.lastDebounceT = 0;
  pwrBtn.pressT = 0;
  pwrBtn.longTriggered = false;
  pwrBtn.clickCount = 0;
  pwrBtn.lastClickT = 0;
}

void triggerStartScenario() {
  if (!powerEnabled) {
    logMsg(F("[PWR] D12 dang TAT — Gat sang BAT de chay!"));
    return;
  }
  // Kich hoat path da chon
  activateSelectedPath();
  if (pathLen > 0) {
    dp(F("[START] Chay kich ban: ")); printPath();
  } else {
    logMsg(F("[START] Chua set path, chay do line PID tu do."));
  }

  if (startDelayMs > 0) {
    isCountingDown = true;
    startCountdownT = millis();
    dp(F("[START] Xuat phat sau ")); dp((int)startDelayMs); dln(F(" ms..."));
  } else {
    setState(ST_RUNNING);
  }
}

// Xu ly nut path duoc chon (single click = San A, double click = San B)
void handlePathSelect(uint8_t btnIndex, uint8_t clickCount) {
  // Neu xe dang chay -> bo qua
  if (state == ST_RUNNING || isCountingDown) return;

  selectedPathNum = btnIndex;  // 0,1,2
  if (clickCount >= 2) {
    selectedCourt = 1;  // San B
  } else {
    selectedCourt = 0;  // San A
  }

  dp(F("[BTN] Chon P")); dp((int)(selectedPathNum+1));
  dp(selectedCourt == 0 ? F("A (1 bam)") : F("B (2 bam)")); dln();

  // Kich hoat path
  activateSelectedPath();

  if (!powerEnabled) {
    logMsg(F("[PWR] D12 dang TAT — Gat sang BAT de chay!"));
    return;
  }

  // Neu da calib roi thi chuyen sang READY va bat dau chay
  if (calValid || state == ST_READY || state == ST_STOPPED) {
    // Auto start: Chon path xong tu dong xuat phat
    triggerStartScenario();
  }
}

// Xu ly nut D12 ngan: Bat/Tat
void handlePowerButtonShortPress() {
  if (mtestStep != 0 || ftestActive) {
    cancelMtest(); cancelFtest();
    logMsg(F("[D12] Dung test!"));
    return;
  }
  if (isCountingDown) {
    isCountingDown = false;
    stopMotors();
    powerEnabled = false;
    logMsg(F("[D12] Huy xuat phat / TAT."));
    setState(ST_READY);
    return;
  }
  if (state == ST_RUNNING) {
    stopMotors();
    powerEnabled = false;
    setState(ST_STOPPED);
    logMsg(F("[D12] DUNG KHAN CAP / TAT!"));
    return;
  }
  if (state == ST_CALIBRATING) {
    stopMotors();
    setState(ST_READY);
    logMsg(F("[D12] Dung Calib."));
    return;
  }
  // Khi dang dung -> Toggle Bat / Tat
  powerEnabled = !powerEnabled;
  if (powerEnabled) {
    logMsg(F("[D12] BAT — San sang chay!"));
    if (calValid) {
      triggerStartScenario();
    }
  } else {
    logMsg(F("[D12] TAT — Khoa xe."));
    stopMotors();
    setState(ST_STOPPED);
  }
}

// Xu ly nut D12 giu 2s: Bat dau Calib cam bien
void handlePowerButtonLongPress() {
  if (state == ST_RUNNING || isCountingDown) {
    stopMotors();
    setState(ST_STOPPED);
  }
  logMsg(F("[D12] GIU 2S -> BAT DAU CALIB CAM BIEN (5s)..."));
  setState(ST_CALIBRATING);
}

// Xu ly su kien emergency stop bang bat ky nut nao
void handleEmergencyStop() {
  if (isCountingDown) {
    isCountingDown = false;
    stopMotors();
    logMsg(F("[BTN] Huy xuat phat."));
    setState(ST_READY);
    return;
  }
  if (state == ST_RUNNING) {
    stopMotors();
    setState(ST_STOPPED);
    logMsg(F("[BTN] DUNG KHAN CAP!"));
    return;
  }
  if (state == ST_CALIBRATING) {
    stopMotors();
    setState(ST_READY);
    logMsg(F("[BTN] Dung Calib."));
    return;
  }
  if (mtestStep != 0 || ftestActive) {
    cancelMtest();
    cancelFtest();
    logMsg(F("[BTN] Dung test!"));
    return;
  }
}

void updateButtons() {
  unsigned long now = millis();

  // 1. Xu ly dem lui xuat phat
  if (isCountingDown) {
    unsigned long elapsed = now - startCountdownT;
    if (elapsed >= startDelayMs) {
      isCountingDown = false;
      setState(ST_RUNNING);
    }
  }

  // 2. Doc nut D12: 1 bam = Bat/Tat | Giu 2s = Calib cam bien
  bool pwrReading = digitalRead(POWER_SW_PIN);
  if (pwrReading != pwrBtn.lastReading) {
    pwrBtn.lastDebounceT = now;
  }
  pwrBtn.lastReading = pwrReading;

  if ((now - pwrBtn.lastDebounceT) > BTN_DEBOUNCE_MS) {
    if (pwrReading != pwrBtn.state) {
      pwrBtn.state = pwrReading;
      // Nhan xuong (Active LOW)
      if (pwrBtn.state == LOW) {
        pwrBtn.pressT = now;
        pwrBtn.longTriggered = false;
      }
      // Nha ra (Rising edge)
      else {
        unsigned long dur = now - pwrBtn.pressT;
        if (!pwrBtn.longTriggered && dur >= BTN_DEBOUNCE_MS) {
          handlePowerButtonShortPress();
        }
      }
    }
    // Dang giu nut D12
    else if (pwrBtn.state == LOW && !pwrBtn.longTriggered) {
      if ((now - pwrBtn.pressT) >= BTN_LONG_PRESS_MS) {
        pwrBtn.longTriggered = true;
        handlePowerButtonLongPress(); // GIU 2S DE CALIB!
      }
    }
  }

  // 3. Doc 3 nut bam co debounce + double-click detection
  for (uint8_t i = 0; i < 3; i++) {
    bool reading = digitalRead(btnPins[i]);
    if (reading != btns[i].lastReading) {
      btns[i].lastDebounceT = now;
    }
    btns[i].lastReading = reading;

    if ((now - btns[i].lastDebounceT) > BTN_DEBOUNCE_MS) {
      if (reading != btns[i].state) {
        btns[i].state = reading;
        // Nhan xuong (Active LOW)
        if (btns[i].state == LOW) {
          btns[i].pressT = now;
          btns[i].longTriggered = false;
        }
        // Nha ra (Rising edge)
        else {
          unsigned long dur = now - btns[i].pressT;
          if (!btns[i].longTriggered && dur >= BTN_DEBOUNCE_MS) {
            // Neu dang chay hoac dang dem lui -> Emergency stop
            if (state == ST_RUNNING || isCountingDown || state == ST_CALIBRATING
                || mtestStep != 0 || ftestActive) {
              handleEmergencyStop();
            } else {
              // Dem click cho double-click detection
              btns[i].clickCount++;
              btns[i].lastClickT = now;
            }
          }
        }
      }
      // Dang nhan giu (Hold qua lau tren cac nut Path thi huy click)
      else if (btns[i].state == LOW && !btns[i].longTriggered) {
        if ((now - btns[i].pressT) >= BTN_LONG_PRESS_MS) {
          btns[i].longTriggered = true;
          btns[i].clickCount = 0;
        }
      }
    }

    // 4. Phat hien ket thuc double-click window
    if (btns[i].clickCount > 0 && btns[i].state == HIGH
        && (now - btns[i].lastClickT) >= BTN_DOUBLE_PRESS_MS) {
      // Het thoi gian cho -> xu ly so lan bam
      handlePathSelect(i, btns[i].clickCount);
      btns[i].clickCount = 0;
    }
  }
}

void printHelp() {
  dln(F("=== HELP v7.0 ===\r\n"
        "D12: Bat/Tat (1 bam) | Calib 5s (Giu 2s)\r\n"
        "D4/D11/D13: Nut 1/2/3 Path (1 bam: A | 2 bam: B)\r\n"
        "GO STOP CAL RESET INFO SAVE LOAD DEFAULTS\r\n"
        "PATHA/PATHB <path>  ALLPATHS  SEL<1-3><A/B>\r\n"
        "P/I/D/S/M<v> SD/CD/LS/LW/LTO/LT/LR/TS/FL\r\n"
        "BT/BW/BH/BE/GD/BR/BP  MTEST FTEST MSWAP MINVL MINVR\r\n"
        "TRIML/TRIMR <50-150%> (TL/TR <%> can bang luc)"));
}

// ============================================================================
// 25. COMMAND EXECUTION
// ============================================================================
float parseFloatVal(const char* s) {
  float rez = 0, fact = 1;
  if (*s == '-') { s++; fact = -1; }
  bool point = false;
  while (*s) {
    if (*s == '.') { point = true; s++; continue; }
    if (*s >= '0' && *s <= '9') {
      if (point) fact /= 10.0f;
      rez = rez * 10.0f + (float)(*s - '0');
    } else break;
    s++;
  }
  return rez * fact;
}

void execCmd(char* cmd) {
  if (!cmd || strlen(cmd) == 0) return;
  dp(F("[CMD] ")); dp(cmd); dln();

  // --- PATHA / PATHB [v7] ---
  if (strncmp(cmd, "PATHA ", 6) == 0) {
    if (state == ST_RUNNING) { logMsg(F("[ERR] Dung truoc.")); return; }
    parsePathAB(cmd, 0); return;  // court A
  }
  if (strncmp(cmd, "PATHB ", 6) == 0) {
    if (state == ST_RUNNING) { logMsg(F("[ERR] Dung truoc.")); return; }
    parsePathAB(cmd, 1); return;  // court B
  }

  // --- Path (ghi vao slot hien tai) ---
  if (strncmp(cmd, "PATH ", 5) == 0) {
    if (state == ST_RUNNING) { logMsg(F("[ERR] Dung truoc.")); return; }
    parsePath(cmd); return;
  }
  if (strcmp(cmd, "PATHINFO") == 0)  { printPath(); return; }
  if (strcmp(cmd, "PATHRESET") == 0) {
    if (state == ST_RUNNING) { logMsg(F("[ERR] Dung truoc.")); return; }
    resetPath(); return;
  }
  if (strcmp(cmd, "ALLPATHS") == 0)  { printAllPaths(); return; }

  // --- SEL<1-3><A/B> chon path/court [v7] ---
  if (cmd[0]=='S' && cmd[1]=='E' && cmd[2]=='L' && strlen(cmd) >= 5) {
    uint8_t pn = cmd[3] - '1';  // '1'->'0', '2'->'1', '3'->'2'
    uint8_t ct = (cmd[4] == 'B') ? 1 : 0;
    if (pn < 3) {
      selectedPathNum = pn;
      selectedCourt = ct;
      activateSelectedPath();
      return;
    }
  }

  // --- Replay ---
  uint16_t rStep = 0;
  if (parseReplayCmd(cmd,"REPLAY",rStep) || parseReplayCmd(cmd,"STEP",rStep) ||
      parseReplayCmd(cmd,"RETURN",rStep) || parseReplayCmd(cmd,"RET",rStep)) {
    setReplayStep(rStep); return;
  }
  if (isReplayPrefix(cmd)) { logMsg(F("[REPLAY] Dung REPLAY<n>")); return; }

  // --- Checkpoint ---
  if (strcmp(cmd, "CPINFO") == 0) { printCheckpointInfo(); return; }
  if (strcmp(cmd, "CP") == 0) {
    if (!lineUsable) { logMsg(F("[CP] Line khong du.")); return; }
    pushCheckpoint(CP_MANUAL, (uint8_t)min((uint16_t)255, (uint16_t)(lineConfidence/4)));
    logMsg(F("[CP] Saved.")); return;
  }

  // --- Mode ---
  if (strcmp(cmd,"MODE RACE")==0 || strcmp(cmd,"RACE")==0) {
    runMode = MODE_RACE; dp(F("[MODE] ")); dln(modeName(runMode)); return;
  }
  if (strcmp(cmd,"MODE STABLE")==0 || strcmp(cmd,"STABLE")==0) {
    runMode = MODE_STABLE; dp(F("[MODE] ")); dln(modeName(runMode)); return;
  }

  // --- Info ---
  if (strcmp(cmd,"TUNEINFO")==0) { printTuneInfo(); return; }
  if (strcmp(cmd,"CALINFO")==0)  { printCalInfo();  return; }

  // --- Cooldown ---
  if (cmd[0]=='C' && cmd[1]=='D' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.intersectCooldown=(uint16_t)constrain(atoi(cmd+2),0,5000);
    printVal(F("cooldown"), cfg.intersectCooldown); return;
  }

  // --- Recovery tuning ---
  if (cmd[0]=='L' && cmd[1]=='S' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.recoverSweepMs=(uint16_t)constrain(atoi(cmd+2),80,1500);
    printVal(F("sweep"), cfg.recoverSweepMs); return;
  }
  if (cmd[0]=='L' && cmd[1]=='W' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.recoverWideStepMs=(uint16_t)constrain(atoi(cmd+2),80,1000);
    printVal(F("wide"), cfg.recoverWideStepMs); return;
  }
  if ((cmd[0]=='L' && cmd[1]=='T' && cmd[2]=='O' && cmd[3]>='0' && cmd[3]<='9') ||
      (cmd[0]=='T' && cmd[1]=='O' && cmd[2]>='0' && cmd[2]<='9')) {
    cfg.lineLostTimeoutMs=(uint16_t)constrain(atoi(cmd[0]=='L'?cmd+3:cmd+2),200,10000);
    printVal(F("lostTimeout"), cfg.lineLostTimeoutMs); return;
  }
  if (cmd[0]=='L' && cmd[1]=='T' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.recoverTurnRatio=(uint8_t)constrain(atoi(cmd+2),30,100);
    printVal(F("recTurn"), cfg.recoverTurnRatio); return;
  }
  if (cmd[0]=='L' && cmd[1]=='R' && (cmd[2]=='-'||cmd[2]=='+'||(cmd[2]>='0' && cmd[2]<='9'))) {
    cfg.lostRightRatio=(int8_t)constrain(atoi(cmd+2),-100,100);
    printVal(F("lostRight"), cfg.lostRightRatio); return;
  }
  if (cmd[0]=='F' && cmd[1]=='L' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.forwardLostSpeedRatio=(uint8_t)constrain(atoi(cmd+2),30,150);
    printVal(F("fwdLost"), cfg.forwardLostSpeedRatio); return;
  }

  // --- v7.0: Turn speed ---
  if (cmd[0]=='T' && cmd[1]=='S' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.turnSpeedRatio=(uint8_t)constrain(atoi(cmd+2),30,100);
    printVal(F("turnSpd"), cfg.turnSpeedRatio); return;
  }

  // --- Bitmask params ---
  if (cmd[0]=='B' && cmd[1]=='T' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.bmThresh=(uint16_t)constrain(atoi(cmd+2),100,900);
    printVal(F("bmThr"), cfg.bmThresh); return;
  }
  if (cmd[0]=='B' && cmd[1]=='W' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.bmWindowMs=(uint16_t)constrain(atoi(cmd+2),5,500);
    printVal(F("bmWin"), cfg.bmWindowMs); return;
  }
  if (cmd[0]=='B' && cmd[1]=='H' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.bmMinHits=(uint8_t)constrain(atoi(cmd+2),1,20);
    printVal(F("bmHit"), cfg.bmMinHits); return;
  }
  if (cmd[0]=='B' && cmd[1]=='E' && (cmd[2]=='0'||cmd[2]=='1')) {
    cfg.bmEdgeBoost=(uint8_t)atoi(cmd+2);
    printVal(F("bmEdge"), cfg.bmEdgeBoost); return;
  }

  // --- PID auxiliary ---
  if (cmd[0]=='G' && cmd[1]=='D' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.deadBand=(int16_t)constrain(atoi(cmd+2),0,1000);
    printVal(F("deadBand"), cfg.deadBand); return;
  }

  // --- Reverse brake at intersection ---
  if (cmd[0]=='B' && cmd[1]=='R' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.brakeReverseMs=(uint16_t)constrain(atoi(cmd+2),0,500);
    printVal(F("brakeMs"), cfg.brakeReverseMs); return;
  }
  if (cmd[0]=='B' && cmd[1]=='P' && cmd[2]>='0' && cmd[2]<='9') {
    cfg.brakeReverseRatio=(uint8_t)constrain(atoi(cmd+2),10,100);
    printVal(F("brake%"), cfg.brakeReverseRatio); return;
  }

  // --- Motor diagnostic & testing ---
  if (strcmp(cmd,"MTEST")==0) { startMtest(); return; }
  if (strncmp(cmd,"FTEST",5)==0) {
    int16_t spd = cfg.baseSpeed;
    if (strlen(cmd) > 5) {
      int val = atoi(cmd + 5);
      if (val > 0) spd = (int16_t)constrain(val, 1, 255);
    }
    startFtest(spd); return;
  }
  if (strcmp(cmd,"FWD5")==0 || strcmp(cmd,"TEST5")==0) {
    startFtest(cfg.baseSpeed); return;
  }
  if (strncmp(cmd,"MSWAP",5)==0) {
    if (strstr(cmd, "ON") || strstr(cmd, "1") || strstr(cmd, "Y")) {
      cfg.motorSwapLR = true;
    } else if (strstr(cmd, "OFF") || strstr(cmd, "0") || strstr(cmd, "N")) {
      cfg.motorSwapLR = false;
    } else {
      cfg.motorSwapLR = !cfg.motorSwapLR;
    }
    saveEEPROM();
    dp(F("[M] Swap: "));
    if (cfg.motorSwapLR) dln(F("ON (Trai=B, Phai=A)"));
    else                 dln(F("OFF (Trai=A, Phai=B)"));
    return;
  }
  if (strcmp(cmd,"MINVL")==0) {
    cfg.motorDirL = -cfg.motorDirL;
    saveEEPROM();
    dp(F("[M] DirL=")); dp((int)cfg.motorDirL); dln(); return;
  }
  if (strcmp(cmd,"MINVR")==0) {
    cfg.motorDirR = -cfg.motorDirR;
    saveEEPROM();
    dp(F("[M] DirR=")); dp((int)cfg.motorDirR); dln(); return;
  }

  // --- Motor Trim L / R (Can bang luc dong co) ---
  if ((strncmp(cmd, "TRIML", 5) == 0) || (cmd[0] == 'T' && cmd[1] == 'L')) {
    const char* p = (cmd[1] == 'L') ? cmd + 2 : cmd + 5;
    while (*p == ' ' || *p == '=') p++;
    if (*p >= '0' && *p <= '9') {
      cfg.motorTrimL = (uint8_t)constrain(atoi(p), 50, 150);
      saveEEPROM();
    }
    dp(F("[M] TrimL=")); dp(cfg.motorTrimL); dln(F("%")); return;
  }
  if ((strncmp(cmd, "TRIMR", 5) == 0) || (cmd[0] == 'T' && cmd[1] == 'R')) {
    const char* p = (cmd[1] == 'R') ? cmd + 2 : cmd + 5;
    while (*p == ' ' || *p == '=') p++;
    if (*p >= '0' && *p <= '9') {
      cfg.motorTrimR = (uint8_t)constrain(atoi(p), 50, 150);
      saveEEPROM();
    }
    dp(F("[M] TrimR=")); dp(cfg.motorTrimR); dln(F("%")); return;
  }

  // --- Standard commands ---
  if (strcmp(cmd,"GO")==0) {
    if (!powerEnabled) { logMsg(F("[ERR] Cong tac D12 chua BAT.")); return; }
    if (state==ST_READY || state==ST_STOPPED) {
      if (!calValid) { logMsg(F("[ERR] Cal chua ok. Goi CAL.")); return; }
      activateSelectedPath();
      setState(ST_RUNNING);
    } else logMsg(F("[ERR] Can READY/STOP."));
  }
  else if (strcmp(cmd,"STOP")==0)  setState(ST_STOPPED);
  else if (strcmp(cmd,"CAL")==0)   setState(ST_CALIBRATING);
  else if (strcmp(cmd,"RESET")==0) setState(ST_READY);
  else if (cmd[0]=='P' && cmd[1]>='0' && cmd[1]<='9') {
    cfg.Kp=constrain(parseFloatVal(cmd+1),0.0f,100.0f); precomputePIDGains();
    dp(F("Kp=")); printFlt(cfg.Kp); dp(F(" q12=")); dp(pid_kp_q12); dln();
  }
  else if (cmd[0]=='I' && cmd[1]>='0' && cmd[1]<='9') {
    cfg.Ki=constrain(parseFloatVal(cmd+1),0.0f,100.0f); precomputePIDGains();
    dp(F("Ki=")); printFlt(cfg.Ki); dp(F(" q12=")); dp(pid_ki_q12); dln();
  }
  else if (cmd[0]=='D' && cmd[1]>='0' && cmd[1]<='9') {
    cfg.Kd=constrain(parseFloatVal(cmd+1),0.0f,100.0f); precomputePIDGains();
    dp(F("Kd=")); printFlt(cfg.Kd); dp(F(" q12=")); dp(pid_kd_q12); dln();
  }
  else if (cmd[0]=='S' && cmd[1]=='D' && cmd[2]>='0' && cmd[2]<='9') {
    startDelayMs = (uint16_t)constrain(atoi(cmd+2), 0, 5000);
    printVal(F("startDelay"), startDelayMs); return;
  }
  else if (cmd[0]=='S' && cmd[1]>='0' && cmd[1]<='9') {
    cfg.baseSpeed=(int16_t)constrain(atoi(cmd+1),1,255);
    printVal(F("base"), cfg.baseSpeed);
  }
  else if (cmd[0]=='M' && cmd[1]>='0' && cmd[1]<='9') {
    cfg.maxSpeed=(int16_t)constrain(atoi(cmd+1),cfg.minPWM,255);
    printVal(F("max"), cfg.maxSpeed);
  }
  else if (strcmp(cmd,"SAVE")==0) saveEEPROM();
  else if (strcmp(cmd,"LOAD")==0) {
    if (loadEEPROM()) {
      loadAllPathsEEPROM();
      calValid = checkCalibrationValid();
      dp(F("[EEPROM] OK Cal:")); dln(calValid ? F("OK") : F("NO"));
    } else {
      logMsg(F("[EEPROM] Fail — DEFAULTS de reset."));
    }
  }
  else if (strcmp(cmd,"DEFAULTS")==0) {
    loadDefaults(); saveEEPROM(); calValid = false;
    logMsg(F("[DEFAULTS] Reset+saved. CAL lai!"));
  }
  else if (strcmp(cmd,"INFO")==0) printInfo();
  else if (strcmp(cmd,"HELP")==0) printHelp();
  else { dp(F("[ERR] ?")); dp(cmd); dln(); }
}

void trimAndUpper(char* str) {
  // 1. Xoa khoang trang dau
  char* p = str;
  while (*p == ' ' || *p == '\t') p++;
  if (p != str) {
    uint8_t i = 0;
    while (*p) str[i++] = *p++;
    str[i] = '\0';
  }
  // 2. Xoa khoang trang cuoi & chuyen chu thuong thanh chu hoa
  int len = strlen(str);
  while (len > 0 && (str[len-1] == ' ' || str[len-1] == '\t')) {
    str[--len] = '\0';
  }
  for (int i = 0; i < len; i++) {
    if (str[i] >= 'a' && str[i] <= 'z') str[i] -= 32;
  }
}

void readSerialSource(Stream &src, char* buf, uint8_t &idx, unsigned long &lastRxT) {
  // Timeout 800ms: tu dong xoa buffer neu ton dong byte rac khong co dau ket thuc
  if (idx > 0 && (millis() - lastRxT > 800)) {
    idx = 0;
  }

  while (src.available()) {
    char c = src.read();
    lastRxT = millis();

    if (c == '\n' || c == '\r') {
      if (idx > 0) {
        buf[idx] = '\0';
        trimAndUpper(buf);
        if (strlen(buf) > 0) {
          execCmd(buf);
        }
        idx = 0;
      }
    } else if (c >= 32 && c <= 126) { // Chi nhan ky tu in duoc ASCII hop le (loc sach byte rac 0x00, 0xFF)
      if (idx < CMD_BUF_SIZE - 1) {
        buf[idx++] = c;
      }
    }
  }
}

// ============================================================================
// 26. SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  pinMode(BT_RX, INPUT_PULLUP); // Chong nhieu cho chan RX Bluetooth khi khong cam / chua pair
  bt.begin(9600);
  pinMode(PWMA,OUTPUT); pinMode(AIN1,OUTPUT); pinMode(AIN2,OUTPUT);
  pinMode(PWMB,OUTPUT); pinMode(BIN1,OUTPUT); pinMode(BIN2,OUTPUT);
  setupButtons();
  stopMotors();

  loadDefaults();
  if (loadEEPROM()) {
    logMsg(F("[BOOT] EEPROM OK."));
    calValid = checkCalibrationValid();
    if (!calValid) logMsg(F("[BOOT] WARN: Cal chua ok."));
  } else {
    logMsg(F("[BOOT] EEPROM moi/nang cap v7. Khoi tao DEFAULTS..."));
    loadDefaults();
    saveEEPROM();
    calValid = false;
  }

  // Tu dong khoi phuc tat ca 6 kich ban tu EEPROM (3 path x 2 san)
  loadAllPathsEEPROM();
  activateSelectedPath();

  resetRunState();

  // Mac dinh D12 bat san sang
  powerEnabled = true;
  logMsg(F("[BOOT] D12: San sang (1 bam = Bat/Tat | Giu 2s = Calib)"));

  if (calValid) {
    setState(ST_READY);
  } else {
    setState(ST_IDLE);
  }

  dln(F("=== LINE FOLLOWER v7.0 ===\r\n"
        "  D12: Bat/Tat (1 bam) | Calib 5s (Giu 2s)\r\n"
        "  D4/D11/D13: Path 1/2/3 (1 bam: San A | 2 bam: San B)"));
  printInfo();
  printAllPaths();
}

// ============================================================================
// 27. MAIN LOOP
// ============================================================================
void loop() {
  readSerialSource(bt,     cmdBufBT,  cmdIdxBT,  rxTimeBT);
  readSerialSource(Serial, cmdBufSER, cmdIdxSER, rxTimeSER);

  updateMtest();
  updateFtest();
  updateButtons();

  switch (state) {
    case ST_CALIBRATING:
      updateCalibration();
      break;

    case ST_RUNNING:
      // Kiem tra cong tac nguon D12: Neu bi tat dot ngot -> Dung ngay lap tuc!
      if (!powerEnabled) {
        logMsg(F("[PWR] D12 TAT! Dung xe."));
        setState(ST_STOPPED);
        break;
      }

      runLoops++;
      readSensors();
      calcPosition();
      lastBitmask = getBitmask();

      // Kiem tra an toan: Mat line lien tuc qua 2s (hoac cfg.lineLostTimeoutMs) -> Dung ngay lap tuc!
      if (!lineFound && lineLostAt > 0 && (millis() - lineLostAt >= cfg.lineLostTimeoutMs)) {
        logMsg(F("[SAFETY] Mat line qua 2s! Dung."));
        setState(ST_STOPPED);
        break;
      }

      if (intersectPhase != IP_NONE) {
        handleIntersection();
      }
      else if (forwardLostPhase != FL_NONE) {
        handleForwardLost();
      }
      else if (pathLen > 0 && pathIdx < pathLen && path[pathIdx] == 'F' && !lineFound) {
        handleForwardLost();
      }
      else if (!handleRecovery()) {
        maybeSaveStableCheckpoint();
        bool pathIsF = (pathLen > 0 && pathIdx < pathLen && path[pathIdx] == 'F');
        if (pathLen > 0 && !pathIsF) handleIntersection();

        if (state == ST_RUNNING && intersectPhase == IP_NONE && recoverPhase == RP_NONE) {
          calcPID();
          drive();
        }
      }
      break;

    default: break;
  }
}
