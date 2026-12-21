#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_PWMServoDriver.h>
#include "ik.h"            // inverse kinematics (ik.c, plain C)

// =====================================================================
// 6-joint arm controller (PCA9685, channels 0-5), Arduino Nano Every
// Channels: 0 base, 1 shoulder, 2 elbow, 3 wrist, 4 wrist rotate, 5 gripper
// Serial: 115200 baud, newline, on USB AND on the HC-05 (D0/D1).
//
// Based on the team's main.cpp. Changes for the Step 2 guide:
//   B  one CALIBRATION block below: every number you measure goes there.
//   C  moves are NON-BLOCKING: loop() keeps running while the arm moves,
//      so STOP, the e-stop button and STATUS work mid-move.
//   E  STOP / RESET, e-stop button (D2), status LEDs (D4-D6), hardware
//      watchdog, link watchdog for the PC.
//   G  every finished IK move prints a LOG line for the twin comparison.
//   Protocol (voice thread, nano-v1): MOVE, GRIP OPEN/CLOSE, HOME, STOP,
//   RESET, STATUS. Replies: OK / ERR <CODE> / ESTOP, then DONE.
//
// START-UP (unchanged): support the arm, servo supply on, type  go
//
// COMMANDS (any case)
//   move x y z [pitch]  IK move of the ball centre (mm). OK ... DONE
//   ik x y z [pitch]    dry run, nothing moves
//   grip open|close     gripper (channel 5). OK ... DONE
//   home  (or h)        back to the default pose. OK ... DONE
//   stop                freeze NOW, latch the e-stop. Reply ESTOP
//   reset               clear the e-stop (refused while the button is pressed)
//   status              STATE <IDLE|MOVING|ESTOP|ERROR> x y z GRIP <OPEN|CLOSED>
//   where               forward kinematics of the current angles
//   m J A               move one joint to A (-85..85, 0 = centre)
//   save / save N       store the current pose (plain save = lowest free slot)
//   del N               delete slot N (1-11). OK
//   play / play N N ... play slots 1-11 in order (or the listed ones),
//                       standalone, 0.3 s at each pose. OK playing n poses ... DONE
//   poses, goto N, clear, go, park, x, s, i, 0-5, a,
//   trim J D, trims, trim reset      (as in the original main.cpp)
//   Slots (F): 12, kept in EEPROM. Slot 0 = default pose; 1-11 = taught sequence.
// =====================================================================

// #####################################################################
// ##  CALIBRATION BLOCK (Exercise B). Measure on the arm, edit here.  ##
// #####################################################################

// Arm geometry in mm: H (shoulder axis above the plank), L1, L2, L3.
// L3 is wrist axis -> BALL CENTRE. Measured on the arm 19 Dec: L2 = 370, L3 = 81.
// Jamie's main.cpp had 90, 146, 305, 150. CHECK L2 and L3 with Jamie, then
// make test_ik.c and Step 1's twin use the same four numbers.
const ArmGeometry GEO = {90.0f, 146.1f, 370.0f, 81.0f};

// joint angle = IK_ZERO + IK_SIGN * ik angle      (base, shoulder, elbow, wrist)
// IK_ZERO: the angle 's' shows when the joint is at its IK zero (base straight
//          ahead, upper arm horizontal, forearm in line with the upper arm,
//          gripper in line with the forearm).
// IK_SIGN: +1 if a bigger joint angle moves the IK-positive way (base to the
//          left, shoulder up, elbow/wrist counter-clockwise seen from the
//          arm's left side), else -1.
// PLACEHOLDERS: put your calibration numbers in before trusting 'move'.
#ifdef SIM   // PC simulator only (sim/): elbow servo centred on our workspace.
             // The real value was never measured: motor 2 failed on 19 Dec.
const float IK_ZERO[4] = {0, 0, 45, 0};
#else
const float IK_ZERO[4] = {0, 0, 0, 0};
#endif
const float IK_SIGN[4] = {1, 1, 1, 1};

// Joint limits (0 = centre). Find each one with m J A in 5-degree steps,
// note where the arm touches a stop or a cable pulls, set it 5 degrees inside.
//                          base shoulder elbow wrist w_rot gripper
const float MIN_DEG[6] = {  -85,   -85,   -85,  -85,  -85,   -85 };
const float MAX_DEG[6] = {   85,    85,    85,   85,   85,    85 };

// PARK: the angles the arm sags to when it is limp (x, then hold it there
// and read the angles with m J A until each joint just takes the weight).
// 'go' jumps to these angles in one step, so if they are wrong the arm
// jerks at start-up. PLACEHOLDER.
const float PARK[6] = {0, 0, 0, 0, 0, 0};

// Gripper angles (channel 5). PLACEHOLDERS: find them with m 5 A.
const float GRIP_OPEN_DEG   = 30;
const float GRIP_CLOSED_DEG = -20;

// Servo pulse range: 123 ticks = ~0.6 ms (servo 0 deg), 492 = ~2.4 ms (180).
const int SERVO_MIN = 123;
const int SERVO_MAX = 492;

// #####################################################################
// ##  SAFETY SETTINGS (Exercise E)                                   ##
// #####################################################################
const int PIN_ESTOP = 2;     // NC button D2 -> GND. Pressed (open) = HIGH = stop
const int PIN_LED_GREEN = 4; // idle (blinks while not homed)
const int PIN_LED_AMBER = 5; // moving
const int PIN_LED_RED   = 6; // e-stop (solid), error (blinks)
const bool ESTOP_FITTED = false;         // no button fitted yet: D2 ignored. Set true once the NC button is wired
const unsigned long LINK_TIMEOUT_MS = 3000;  // PC silent this long mid-move -> stop

// SERIAL PORTS: on the Nano Every, "Serial" is the USB cable and "Serial1"
// is pins D0/D1 (the HC-05). The original main.cpp only used Serial, so it
// never heard the Bluetooth module. This version listens on BOTH and sends
// every reply to both, so the Serial Monitor and the voice PC both work.
// HC-05 wiring: HC-05 TX -> D0 (RX), HC-05 RX -> D1 (TX) through a
// 1k/2k divider (the HC-05 RX pin is 3.3 V). Set the HC-05 to 115200 baud.
const long BAUD = 115200;

// #####################################################################

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int N = 6;
// Writes every character to USB and to the HC-05.
class BothPorts : public Print {
 public:
  size_t write(uint8_t c) { Serial.write(c); Serial1.write(c); return 1; }
};
BothPorts LINK;

const char* NAMES[N] = {"base", "shoulder", "elbow", "wrist", "wrist_rot", "gripper"};
const float SERVO_CENTRE = 90;    // only writeJoint() uses this
const float TEST_RANGE = 15;      // degrees either side, for the 0-5 / a tests
const int STEP_DELAY_MS = 20;     // time per motion step: bigger = slower
const float MOVE_STEP_DEG = 1.0;  // fastest joint moves at most this per step

// ---- saved poses (kept in EEPROM) ----
// F: 12 slots. Slot 0 is the default pose (used by go and home); slots 1-11
// hold a taught sequence that PLAY runs on its own, without the PC.
// Angles are stored as whole tenths of a degree (int16), so 12 poses fit in
// the Nano Every's 256-byte EEPROM: 12 x 6 x 2 = 144 bytes, plus the trims.
const int MAXP = 12;
const uint16_t MAGIC = 0xA520;    // changed from 0xA51E: old 8-slot data is not read
struct Store {
  uint16_t magic;
  uint16_t used;                  // bit p set = slot p holds a pose
  int16_t pose[MAXP][N];          // tenths of a degree
};
Store store;
float homePose[N];                // the default pose = saved pose 0
const uint16_t PLAY_DWELL_MS = 300;   // pause at each pose during PLAY

// ---- per-joint trim (EEPROM, after the pose store) ----
// Advice: keep all trims at 0 (trim reset) and put offsets in IK_ZERO only,
// so there is one place to look.
const uint16_t TRIM_MAGIC = 0x7C11;
struct TrimStore { uint16_t magic; float v[N]; };
TrimStore trimStore;
float* const trim = trimStore.v;

float cur[N];                     // where the software thinks each joint is
bool active[N];                   // joint has been commanded since power-up / x
bool homed = false;               // 'go' has finished

// ---- state machine (E) ----
enum State { ST_IDLE, ST_MOVING, ST_ESTOP, ST_ERROR };
State state = ST_IDLE;
const char* STATE_NAMES[] = {"IDLE", "MOVING", "ESTOP", "ERROR"};
volatile bool estopFlag = false;  // set by the button interrupt
bool hwError = false;             // PCA9685 missing at start-up

// ---- non-blocking motion (C) ----
// A short queue of target poses. updateMove() steps towards the front one
// every STEP_DELAY_MS, then waits 'dwell' ms, then takes the next.
struct Seg { float q[N]; uint16_t dwell; };
const int QMAX = 24;
Seg queue[QMAX];
int qHead = 0, qLen = 0;
float segStart[N];
int segSteps = 0, segStep = 0;
bool segRunning = false;
unsigned long lastStepMs = 0, dwellUntil = 0;
bool dwelling = false;

enum After { AFTER_NONE, AFTER_DONE, AFTER_HOMED, AFTER_RELEASE };
After afterMove = AFTER_NONE;
const char* doneText = "DONE";

// ---- G: logging of IK moves ----
bool logPending = false;
float logTarget[4];               // x y z pitch asked for
unsigned long moveT0 = 0;

// ---- link watchdog (E) ----
// A move counts as a "PC move" if the port it came on sent STATUS in the
// last 3 s (the voice PC sends one every second). Only PC moves are watched,
// so typing in the Serial Monitor never trips it.
unsigned long portLastRx[2] = {0, 0};      // 0 = USB, 1 = HC-05
unsigned long portLastStatus[2] = {0, 0};
bool portHadStatus[2] = {false, false};
int curPort = 0;                  // port of the line being handled
int watchPort = -1;               // port watched during this move, -1 = none

// ---- serial line buffers (non-blocking), one per port ----
struct LineBuf { char buf[64]; int len; bool overflow; };
LineBuf rxUsb = {{0}, 0, false}, rxBt = {{0}, 0, false};

// =====================================================================
// Hardware watchdog (Nano Every = ATmega4809). Resets the Nano if loop()
// stops running for ~4 s. After a watchdog reset the program starts in
// ESTOP, so nothing moves until someone types reset.
// =====================================================================
#if defined(ARDUINO_ARCH_MEGAAVR)
  void wdtStart() { _PROTECTED_WRITE(WDT.CTRLA, WDT_PERIOD_4KCLK_gc); }
  void wdtPet()   { __asm__ __volatile__("wdr"); }
  bool wdtCausedReset() {
    bool w = RSTCTRL.RSTFR & RSTCTRL_WDRF_bm;
    RSTCTRL.RSTFR = RSTCTRL.RSTFR;      // clear the flags (write 1s)
    return w;
  }
#else
  void wdtStart() {}
  void wdtPet() {}
  bool wdtCausedReset() { return false; }
#endif

// ---------------------------------------------------------------------
void saveStore() { wdtPet(); EEPROM.put(0, store); wdtPet(); }
void saveTrim()  { wdtPet(); EEPROM.put(sizeof(Store), trimStore); wdtPet(); }

void loadTrim() {
  EEPROM.get(sizeof(Store), trimStore);
  if (trimStore.magic != TRIM_MAGIC) {
    trimStore.magic = TRIM_MAGIC;
    for (int j = 0; j < N; j++) trimStore.v[j] = 0;
  }
  for (int j = 0; j < N; j++)
    if (isnan(trimStore.v[j]) || fabs(trimStore.v[j]) > 45) trimStore.v[j] = 0;
}

bool slotUsed(int p) { return p >= 0 && p < MAXP && (store.used & (1u << p)); }
int slotCount() { int n = 0; for (int p = 0; p < MAXP; p++) if (slotUsed(p)) n++; return n; }

void getPose(int p, float* q) {
  for (int j = 0; j < N; j++) q[j] = store.pose[p][j] / 10.0f;
}

void putPose(int p, const float* q) {
  for (int j = 0; j < N; j++) { float t = q[j] * 10.0f; store.pose[p][j] = (int16_t)(t >= 0 ? t + 0.5f : t - 0.5f); }  // round to 0.1 deg
  store.used |= (1u << p);
}

void refreshHome() {
  if (slotUsed(0)) getPose(0, homePose);
  else for (int j = 0; j < N; j++) homePose[j] = 0;
}

void loadStore() {
  EEPROM.get(0, store);
  if (store.magic != MAGIC || (store.used >> MAXP) != 0) {
    store.magic = MAGIC;
    store.used = 0;
    for (int p = 0; p < MAXP; p++)
      for (int j = 0; j < N; j++) store.pose[p][j] = 0;
  }
  refreshHome();
}

void writeJoint(int j, float deg) {
  deg = constrain(deg, MIN_DEG[j], MAX_DEG[j]);
  cur[j] = deg;
  active[j] = true;
  float servoDeg = constrain(deg + trim[j] + SERVO_CENTRE, 0.0f, 180.0f);
  int ticks = map((long)(servoDeg * 10), 0, 1800, SERVO_MIN, SERVO_MAX);
  pwm.setPWM(j, 0, ticks);
}

void allOff() {                   // no pulses -> servos go limp
  for (int j = 0; j < 16; j++) pwm.setPWM(j, 0, 4096);
}

// ---------------------------------------------------------------------
// Non-blocking motion
// ---------------------------------------------------------------------
bool queuePose(const float* q, uint16_t dwell) {
  if (qLen >= QMAX) return false;
  Seg& s = queue[(qHead + qLen) % QMAX];
  for (int j = 0; j < N; j++) s.q[j] = constrain(q[j], MIN_DEG[j], MAX_DEG[j]);
  s.dwell = dwell;
  qLen++;
  if (state == ST_IDLE) state = ST_MOVING;
  return true;
}

// Queue a pose that equals the current one except joint j.
void queueJoint(int j, float a, uint16_t dwell) {
  float q[N];
  // start from the end of the queue (or cur) so test sequences chain properly
  const float* base = (qLen > 0) ? queue[(qHead + qLen - 1) % QMAX].q : cur;
  for (int k = 0; k < N; k++) q[k] = base[k];
  q[j] = a;
  queuePose(q, dwell);
}

void beginMove(After after, const char* text) {
  afterMove = after;
  doneText = text;
  moveT0 = millis();
  bool pc = portHadStatus[curPort] && millis() - portLastStatus[curPort] < LINK_TIMEOUT_MS;
  watchPort = pc ? curPort : -1;
}

// Freeze where we are. Servos keep holding their current angle.
void haltMotion() {
  qLen = 0;
  segRunning = false;
  dwelling = false;
  afterMove = AFTER_NONE;
  logPending = false;
}

void printLog();   // below

void finishMove() {
  state = ST_IDLE;
  if (logPending) { printLog(); logPending = false; }
  switch (afterMove) {
    case AFTER_DONE:    LINK.println(doneText); break;
    case AFTER_HOMED:   homed = true; LINK.println("DONE ready"); break;
    case AFTER_RELEASE: allOff();
                        for (int j = 0; j < N; j++) active[j] = false;
                        homed = false;
                        LINK.println(doneText); break;
    default: break;
  }
  afterMove = AFTER_NONE;
}

// Call every loop(). Takes at most one step per STEP_DELAY_MS.
void updateMove() {
  if (state != ST_MOVING) return;
  unsigned long now = millis();
  if (dwelling) {
    if ((long)(now - dwellUntil) < 0) return;
    dwelling = false;
  }
  if (!segRunning) {
    if (qLen == 0) { finishMove(); return; }
    float maxDelta = 0;
    for (int j = 0; j < N; j++) {
      segStart[j] = cur[j];
      float d = fabs(queue[qHead].q[j] - cur[j]);
      if (d > maxDelta) maxDelta = d;
    }
    segSteps = max(1, (int)ceil(maxDelta / MOVE_STEP_DEG));
    segStep = 0;
    segRunning = true;
    lastStepMs = now - STEP_DELAY_MS;     // first step straight away
  }
  if (now - lastStepMs < (unsigned long)STEP_DELAY_MS) return;
  lastStepMs = now;
  segStep++;
  const float* goal = queue[qHead].q;
  for (int j = 0; j < N; j++)
    if (active[j] || goal[j] != segStart[j])
      writeJoint(j, segStart[j] + (goal[j] - segStart[j]) * segStep / segSteps);
  if (segStep >= segSteps) {
    segRunning = false;
    uint16_t d = queue[qHead].dwell;
    qHead = (qHead + 1) % QMAX;
    qLen--;
    if (d > 0) { dwelling = true; dwellUntil = now + d; }
  }
}

// ---------------------------------------------------------------------
// E-stop
// ---------------------------------------------------------------------
void estopISR() { estopFlag = true; }

bool buttonPressed() {
  return ESTOP_FITTED && digitalRead(PIN_ESTOP) == HIGH;
}

void enterEstop(const char* why) {
  haltMotion();
  bool already = (state == ST_ESTOP);
  state = ST_ESTOP;
  if (!already) {
    LINK.println("ESTOP");
    LINK.print("# stopped: "); LINK.println(why);
  }
}

void checkSafety() {
  if (estopFlag || buttonPressed()) {
    estopFlag = false;
    if (buttonPressed()) enterEstop("button");
  }
  // Link watchdog: only once the PC has started its STATUS heartbeat, and
  // only while moving. PC silent for LINK_TIMEOUT_MS -> act as STOP.
  if (state == ST_MOVING && watchPort >= 0 &&
      millis() - portLastRx[watchPort] > LINK_TIMEOUT_MS) {
    watchPort = -1;
    enterEstop("link lost (no line from the PC for 3 s)");
  }
}

// ---------------------------------------------------------------------
// LEDs: green idle (blink = not homed), amber moving, red e-stop / error
// ---------------------------------------------------------------------
void updateLeds() {
  bool blink = (millis() / 250) % 2;
  bool g = false, a = false, r = false;
  switch (state) {
    case ST_IDLE:   g = homed ? true : blink; break;
    case ST_MOVING: a = true; break;
    case ST_ESTOP:  r = true; break;
    case ST_ERROR:  r = blink; break;
  }
  digitalWrite(PIN_LED_GREEN, g);
  digitalWrite(PIN_LED_AMBER, a);
  digitalWrite(PIN_LED_RED, r);
}

// ---------------------------------------------------------------------
// Kinematics helpers
// ---------------------------------------------------------------------
void jointsToIk(const float* jdeg, JointAngles* q) {
  q->base     = (jdeg[0] - IK_ZERO[0]) / IK_SIGN[0] * DEG_TO_RAD;
  q->shoulder = (jdeg[1] - IK_ZERO[1]) / IK_SIGN[1] * DEG_TO_RAD;
  q->elbow    = (jdeg[2] - IK_ZERO[2]) / IK_SIGN[2] * DEG_TO_RAD;
  q->wrist    = (jdeg[3] - IK_ZERO[3]) / IK_SIGN[3] * DEG_TO_RAD;
}

void currentXYZ(float* x, float* y, float* z) {
  JointAngles q;
  jointsToIk(cur, &q);
  fk_solve(&GEO, &q, x, y, z);
}

// Fills out[] with a full pose (wrist rotate and gripper unchanged).
int planIK(float x, float y, float z, float pitchDeg, float* out, float* ikDeg) {
  JointAngles q;
  int rc = ik_solve(&GEO, x, y, z, pitchDeg * DEG_TO_RAD, &q);
  if (rc != IK_OK) return rc;
  ikDeg[0] = q.base * RAD_TO_DEG;
  ikDeg[1] = q.shoulder * RAD_TO_DEG;
  ikDeg[2] = q.elbow * RAD_TO_DEG;
  ikDeg[3] = q.wrist * RAD_TO_DEG;
  for (int j = 0; j < N; j++) out[j] = cur[j];
  int result = IK_OK;
  for (int j = 0; j < 4; j++) {
    out[j] = IK_ZERO[j] + IK_SIGN[j] * ikDeg[j];
    if (out[j] < MIN_DEG[j] || out[j] > MAX_DEG[j]) result = IK_JOINT_LIMIT;
  }
  return result;
}

// G: one CSV line per finished IK move.
// LOG,t_ms,target_x,target_y,target_z,pitch,base,shoulder,elbow,wrist,fk_x,fk_y,fk_z
// The four angles are IK angles in degrees (shoulder from horizontal,
// elbow and wrist relative), so the MATLAB twin can use them directly.
void printLog() {
  float x, y, z;
  JointAngles q;
  jointsToIk(cur, &q);
  fk_solve(&GEO, &q, &x, &y, &z);
  float ik[4] = {q.base, q.shoulder, q.elbow, q.wrist};
  LINK.print("LOG,"); LINK.print(millis() - moveT0);
  for (int k = 0; k < 3; k++) { LINK.print(','); LINK.print(logTarget[k], 1); }
  LINK.print(','); LINK.print((q.shoulder + q.elbow + q.wrist) * RAD_TO_DEG, 2);
  for (int j = 0; j < 4; j++) { LINK.print(','); LINK.print(ik[j] * RAD_TO_DEG, 2); }
  LINK.print(','); LINK.print(x, 1);
  LINK.print(','); LINK.print(y, 1);
  LINK.print(','); LINK.println(z, 1);
}

// ---------------------------------------------------------------------
// Small helpers from the original
// ---------------------------------------------------------------------
int firstInactive() {
  for (int j = 0; j < N; j++) if (!active[j]) return j;
  return -1;
}

void printAngles(const float* p) {
  for (int j = 0; j < N; j++) {
    LINK.print(NAMES[j]); LINK.print('='); LINK.print(p[j]); LINK.print("  ");
  }
  LINK.println();
}

void printPoses() {
  if (store.used == 0) { LINK.println("No poses saved yet."); return; }
  for (int p = 0; p < MAXP; p++) {
    if (!slotUsed(p)) continue;
    if (p == 0) LINK.print("Pose 0 (default): ");
    else { LINK.print("Pose "); LINK.print(p); LINK.print(": "); }
    float q[N];
    getPose(p, q);
    printAngles(q);
  }
}

int parseNums(const String& line, float* v, int maxn) {
  int n = 0;
  int i = line.indexOf(' ');
  while (i >= 0) {
    int j = line.indexOf(' ', i + 1);
    String tok = (j < 0) ? line.substring(i + 1) : line.substring(i + 1, j);
    tok.trim();
    if (tok.length() > 0) {
      if (n >= maxn) return -1;
      bool digit = false;
      for (unsigned int k = 0; k < tok.length(); k++) {
        char c = tok.charAt(k);
        if (isDigit(c)) digit = true;
        else if (!(c == '.' || (c == '-' && k == 0))) return -1;
      }
      if (!digit) return -1;
      v[n++] = tok.toFloat();
    }
    i = j;
  }
  return n;
}

bool isUInt(const String& s) {
  if (s.length() == 0) return false;
  for (unsigned int i = 0; i < s.length(); i++) if (!isDigit(s.charAt(i))) return false;
  return true;
}

bool parseJA(const String& line, int& j, float& a) {
  int sp1 = line.indexOf(' ');
  int sp2 = line.indexOf(' ', sp1 + 1);
  if (sp1 < 0 || sp2 < 0) return false;
  String js = line.substring(sp1 + 1, sp2);
  String as = line.substring(sp2 + 1);
  as.trim();
  if (as.length() == 0 || !isUInt(js)) return false;
  for (unsigned int i = 0; i < as.length(); i++) {
    char c = as.charAt(i);
    if (!(isDigit(c) || c == '.' || (c == '-' && i == 0))) return false;
  }
  j = js.toInt();
  a = as.toFloat();
  return j >= 0 && j < N;
}

void scanI2C() {
  LINK.println("Scanning I2C...");
  int found = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      LINK.print("  found 0x"); LINK.println(addr, HEX);
      found++;
    }
  }
  if (found == 0) LINK.println("  nothing found");
}

// Joint test (0-5): now queued, so STOP works during it too.
void queueTest(int j) {
  float c = homePose[j];
  queueJoint(j, c - TEST_RANGE, 500);
  queueJoint(j, c + TEST_RANGE, 500);
  queueJoint(j, c, 500);
}

void printStatus() {
  float x, y, z;
  currentXYZ(&x, &y, &z);
  bool closed = fabs(cur[5] - GRIP_CLOSED_DEG) < fabs(cur[5] - GRIP_OPEN_DEG);
  LINK.print("STATE "); LINK.print(STATE_NAMES[state]);
  LINK.print(' '); LINK.print(x, 0);
  LINK.print(' '); LINK.print(y, 0);
  LINK.print(' '); LINK.print(z, 0);
  LINK.println(closed ? " GRIP CLOSED" : " GRIP OPEN");
}

// ---------------------------------------------------------------------
// Command handler
// ---------------------------------------------------------------------
void handleLine(String line, int port) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;
  curPort = port;
  portLastRx[port] = millis();

  // ---- STOP and STATUS first, in every state ----
  if (line == "stop") {
    if (state == ST_ESTOP) { LINK.println("ESTOP"); return; }
    enterEstop("STOP command");
    return;
  }
  if (line == "status") {
    portLastStatus[port] = millis();
    portHadStatus[port] = true;
    printStatus();
    return;
  }

  LINK.print("# RX: "); LINK.println(line);

  if (line == "reset") {
    if (state != ST_ESTOP) { LINK.println("OK"); return; }
    if (buttonPressed()) { LINK.println("ERR BUTTON (release the e-stop first)"); return; }
    state = hwError ? ST_ERROR : ST_IDLE;
    LINK.println("OK");
    return;
  }

  // ---- information and release: always allowed ----
  if (line == "s") { printAngles(cur); return; }
  if (line == "i") { scanI2C(); return; }
  if (line == "poses") { printPoses(); return; }
  if (line == "where") {
    float x, y, z; JointAngles q;
    jointsToIk(cur, &q);
    fk_solve(&GEO, &q, &x, &y, &z);
    LINK.print("Ball centre at x="); LINK.print(x);
    LINK.print(" y="); LINK.print(y);
    LINK.print(" z="); LINK.print(z);
    LINK.print(" mm, pitch="); LINK.print((q.shoulder + q.elbow + q.wrist) * RAD_TO_DEG);
    LINK.println(" deg");
    return;
  }
  if (line == "trims") {
    LINK.print("Trim (deg): ");
    for (int j = 0; j < N; j++) { LINK.print(NAMES[j]); LINK.print('='); LINK.print(trim[j], 1); LINK.print(j < N - 1 ? "  " : "\n"); }
    return;
  }
  if (line == "x") {              // release is always allowed, even in ESTOP
    haltMotion();
    allOff();
    for (int j = 0; j < N; j++) { cur[j] = PARK[j]; active[j] = false; }
    homed = false;
    if (state == ST_MOVING) state = ST_IDLE;
    LINK.println("Released. Servos are limp.");
    return;
  }
  if (line.startsWith("ik ")) {
    float v[4];
    int n = parseNums(line, v, 4);
    if (n < 3) { LINK.println("ERR USAGE: ik x y z [pitch]"); return; }
    float target[N], ikDeg[4];
    int rc = planIK(v[0], v[1], v[2], (n == 4) ? v[3] : 0, target, ikDeg);
    if (rc == IK_OUT_OF_REACH) { LINK.println("ERR REACH"); return; }
    LINK.print("# IK angles: base="); LINK.print(ikDeg[0]);
    LINK.print("  shoulder="); LINK.print(ikDeg[1]);
    LINK.print("  elbow="); LINK.print(ikDeg[2]);
    LINK.print("  wrist="); LINK.println(ikDeg[3]);
    LINK.print("# Joint angles: "); printAngles(target);
    LINK.println(rc == IK_JOINT_LIMIT ? "ERR LIMIT" : "OK (dry run, nothing moved)");
    return;
  }

  // ---- everything below can move the arm or write EEPROM ----
  if (state == ST_ESTOP) { LINK.println("ERR ESTOP (type reset)"); return; }
  if (state == ST_ERROR) { LINK.println("ERR HW (PCA9685 not found; check wiring, then press the Nano reset)"); return; }
  if (state == ST_MOVING) { LINK.println("ERR BUSY"); return; }

  if (line == "clear") {
    store.used = 0;
    saveStore();
    refreshHome();
    LINK.println("All saved poses erased. The next save becomes the default pose.");
    return;
  }
  if (line.startsWith("trim ")) {
    if (line == "trim reset") {
      for (int j = 0; j < N; j++) trim[j] = 0;
      saveTrim();
      for (int j = 0; j < N; j++) if (active[j]) writeJoint(j, cur[j]);
      LINK.println("All trims set to 0.");
      return;
    }
    int j; float d;
    if (!parseJA(line, j, d) || fabs(d) > 30) { LINK.println("ERR USAGE: trim J D  (J = 0-5, D = -30 to 30 degrees)  or: trim reset"); return; }
    float old = trim[j];
    if (active[j]) {              // max 30 steps of 20 ms: short enough to block
      while (fabs(trim[j] - d) > 0.5) {
        trim[j] += (d > trim[j]) ? 1 : -1;
        writeJoint(j, cur[j]);
        delay(STEP_DELAY_MS);
        wdtPet();
        if (buttonPressed()) { enterEstop("button"); break; }
      }
    }
    trim[j] = d;
    if (active[j] && state != ST_ESTOP) writeJoint(j, cur[j]);
    saveTrim();
    LINK.print(NAMES[j]); LINK.print(" trim "); LINK.print(old, 1); LINK.print(" -> "); LINK.println(d, 1);
    return;
  }
  if (line.startsWith("m ")) {
    int j; float a;
    if (!parseJA(line, j, a)) { LINK.println("ERR USAGE: m J A  (J = 0-5, A = -85 to 85, 0 = centre)"); return; }
    if (!active[j]) {
      // first command to this joint since power-up: the original code also
      // started it from PARK, so do the same
      cur[j] = PARK[j];
      writeJoint(j, PARK[j]);
    }
    queueJoint(j, a, 0);
    beginMove(AFTER_DONE, "DONE");
    return;
  }
  if (line == "save" || line.startsWith("save ")) {
    int missing = firstInactive();
    if (missing >= 0) {
      LINK.print("ERR NOT READY: "); LINK.print(NAMES[missing]);
      LINK.println(" has not been moved yet. Use m J A on every joint first.");
      return;
    }
    int slot = -1;                // plain save: the lowest free slot
    if (line.length() > 4) {
      String sa = line.substring(5);
      sa.trim();
      if (!isUInt(sa)) { LINK.println("ERR USAGE: save   or   save N"); return; }
      slot = sa.toInt();
      if (slot >= MAXP) { LINK.println("ERR SLOT: N must be 0 to 11"); return; }
    } else {
      for (int p = 0; p < MAXP && slot < 0; p++) if (!slotUsed(p)) slot = p;
      if (slot < 0) { LINK.println("ERR FULL: use save N to overwrite, del N, or clear."); return; }
    }
    putPose(slot, cur);
    saveStore();
    refreshHome();
    LINK.print("OK saved pose "); LINK.println(slot);
    return;
  }
  if (line.startsWith("del ")) {
    String sd = line.substring(4);
    sd.trim();
    if (!isUInt(sd) || sd.toInt() >= MAXP) { LINK.println("ERR SLOT: del N  (N = 1 to 11)"); return; }
    int slot = sd.toInt();
    if (slot == 0) { LINK.println("ERR SLOT: slot 0 is the default pose. Use save 0 to change it, or clear."); return; }
    store.used &= ~(1u << slot);
    saveStore();
    LINK.print("OK deleted pose "); LINK.println(slot);   // also OK if it was already empty
    return;
  }
  if (line.startsWith("move ")) {
    float v[4];
    int n = parseNums(line, v, 4);
    if (n < 3) { LINK.println("ERR USAGE: move x y z [pitch]"); return; }
    float pitch = (n == 4) ? v[3] : 0;
    float target[N], ikDeg[4];
    int rc = planIK(v[0], v[1], v[2], pitch, target, ikDeg);
    if (rc == IK_OUT_OF_REACH) { LINK.println("ERR REACH"); return; }
    if (rc == IK_JOINT_LIMIT) { LINK.println("ERR LIMIT"); return; }
    int missing = firstInactive();
    if (missing >= 0) { LINK.println("ERR NOT READY (run go first)"); return; }
    LINK.println("OK");
    logTarget[0] = v[0]; logTarget[1] = v[1]; logTarget[2] = v[2]; logTarget[3] = pitch;
    logPending = true;
    queuePose(target, 0);
    beginMove(AFTER_DONE, "DONE");
    return;
  }
  if (line == "go") {
    if (!slotUsed(0)) { LINK.println("ERR NO HOME: move every joint with m J A, then type save."); return; }
    if (homed) { LINK.println("OK already homed. Use home to return to the default pose."); LINK.println("DONE"); return; }
    LINK.println("OK going to the default pose ...");
    for (int j = 0; j < N; j++) writeJoint(j, PARK[j]);   // assume the arm is at PARK
    queuePose(PARK, 500);                                  // hold 0.5 s, then move
    queuePose(homePose, 0);
    beginMove(AFTER_HOMED, "");
    return;
  }

  // ---- everything below needs 'go' to have run first ----
  if (!homed) { LINK.println("ERR NOT READY (run go first)"); return; }

  if (line == "h" || line == "home") {
    LINK.println("OK");
    queuePose(homePose, 0);
    beginMove(AFTER_DONE, "DONE");
  } else if (line == "grip open" || line == "grip close") {
    LINK.println("OK");
    queueJoint(5, line == "grip open" ? GRIP_OPEN_DEG : GRIP_CLOSED_DEG, 0);
    beginMove(AFTER_DONE, "DONE");
  } else if (line.startsWith("goto ")) {
    String sn = line.substring(5);
    sn.trim();
    if (!isUInt(sn) || !slotUsed(sn.toInt())) { LINK.println("ERR SLOT: goto N  (N = a saved pose, see poses)"); return; }
    LINK.println("OK");
    float q[N];
    getPose(sn.toInt(), q);
    queuePose(q, 0);
    beginMove(AFTER_DONE, "DONE");
  } else if (line == "play" || line.startsWith("play ")) {
    // F: play the listed slots in order, or every taught slot 1-11.
    int list[MAXP], n = 0;
    if (line.length() > 4) {
      float v[MAXP];
      int k = parseNums(line, v, MAXP);
      if (k <= 0) { LINK.println("ERR USAGE: play   or   play N N ...  (up to 12 slots)"); return; }
      for (int i = 0; i < k; i++) {
        int p = (int)v[i];
        if (v[i] != p || !slotUsed(p)) { LINK.print("ERR SLOT: pose "); LINK.print(v[i], 0); LINK.println(" is empty"); return; }
        list[n++] = p;
      }
    } else {
      for (int p = 1; p < MAXP; p++) if (slotUsed(p)) list[n++] = p;
      if (n == 0) { LINK.println("ERR SLOT: no sequence saved (slots 1-11 are empty)"); return; }
    }
    LINK.print("OK playing "); LINK.print(n); LINK.println(n == 1 ? " pose" : " poses");
    for (int i = 0; i < n; i++) {
      float q[N];
      getPose(list[i], q);
      queuePose(q, PLAY_DWELL_MS);
    }
    beginMove(AFTER_DONE, "DONE");
  } else if (line == "park") {
    LINK.println("OK");
    queuePose(PARK, 0);
    beginMove(AFTER_RELEASE, "DONE parked and released");
  } else if (line.length() == 1 && line.charAt(0) >= '0' && line.charAt(0) <= '5') {
    LINK.println("OK");
    queueTest(line.charAt(0) - '0');
    beginMove(AFTER_DONE, "DONE");
  } else if (line == "a") {
    LINK.println("OK");
    for (int j = 0; j < N; j++) queueTest(j);
    queuePose(PARK, 0);
    beginMove(AFTER_RELEASE, "DONE all joints tested, parked and released. Type go to start again.");
  } else {
    LINK.println("ERR UNKNOWN");
  }
}

// Collect characters without waiting; hand over a whole line at '\n'.
void pollPort(Stream& port, LineBuf& b, int idx) {
  while (port.available()) {
    char c = port.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (b.overflow) LINK.println("ERR TOO LONG");
      else { b.buf[b.len] = 0; handleLine(String(b.buf), idx); }
      b.len = 0; b.overflow = false;
      continue;
    }
    if (b.len < (int)sizeof(b.buf) - 1) b.buf[b.len++] = c;
    else b.overflow = true;
  }
}

void pollSerial() {
  pollPort(Serial, rxUsb, 0);
  pollPort(Serial1, rxBt, 1);
}

// ---------------------------------------------------------------------
void setup() {
  bool wasWatchdog = wdtCausedReset();
  Serial.begin(BAUD);
  Serial1.begin(BAUD);
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_AMBER, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  if (ESTOP_FITTED) attachInterrupt(digitalPinToInterrupt(PIN_ESTOP), estopISR, RISING);

  pwm.begin();
  Wire.beginTransmission(0x40);
  byte err = Wire.endTransmission();
  if (err == 0) LINK.println("# PCA9685 found");
  else {
    LINK.print("# PCA9685 NOT found, error code "); LINK.println(err);
    hwError = true;
    state = ST_ERROR;
  }
  pwm.setPWMFreq(50);
  allOff();                       // no pulses at start-up: servos stay limp
  loadStore();
  loadTrim();
  for (int j = 0; j < N; j++) { cur[j] = PARK[j]; active[j] = false; }
  homed = false;

  if (wasWatchdog) {
    state = ST_ESTOP;
    LINK.println("ESTOP");
    LINK.println("# The watchdog reset the Nano (the program hung). Arm released. Type reset, then go.");
  }
  if (buttonPressed()) {
    state = ST_ESTOP;
    LINK.println("ESTOP");
    LINK.println("# E-stop button is pressed (or not wired: D2 must go to GND through the NC button).");
  }
  LINK.println("# READY. move/ik x y z [pitch], grip open|close, home, stop, reset, status, where,");
  LINK.println("#        m J A, save [N], del N, play [N ...], poses, goto N, clear, go, park, x, s, i, 0-5, a, trim J D, trims");
  if (slotUsed(0)) LINK.println("# Switch the servo supply on, support the arm, then type go.");
  else LINK.println("# No default pose saved yet. Move every joint with m J A, then type save.");
  wdtStart();
}

void loop() {
  wdtPet();          // E: proves loop() is still running
  checkSafety();     // E: button + link watchdog, before anything else
  pollSerial();      // reads whole lines without blocking; STOP handled first
  updateMove();      // C: one small step if it is time
  updateLeds();      // E
}
