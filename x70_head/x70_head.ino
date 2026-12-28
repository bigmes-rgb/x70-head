/*
  X70 HEAD - pan/tilt firmware  (Vidpro MH-430 stepper conversion, ESP32 + 2x TMC2209)

  What it does
    - Joystick page for a phone or PC:  http://x70head.local   (or the IP address printed on the serial monitor)
    - VISCA for OBS:  "VISCA over TCP" port 5678 (Face Tracker PTZ)  and  "VISCA over IP / UDP" port 52381 (PTZ Controls)
    - Every speed change eases in and out. Travel limits you set from the page. 6 presets.
    - The joystick always wins over face tracking (tracking resumes 3 s after you let go).
    - Tracker protocol 2 (plugin of Dec 2026 on): speeds in degrees per second, one S-curve motion profile
      (x70_motion_profile.h, the same code the tracker uses), and the head's angle reported with a timestamp.
      Messages (X70 head only):  8x 09 7E 00 FF  protocol version  ->  90 50 02 FF
                                 8x 01 06 7F pppp tttt FF  speeds (hundredths of a degree/s, + = right / up)
                                 8x 01 7E 03 aaaa dddd jjjj FF  profile: accel, braking (0.1 deg/s^2), jerk (deg/s^3)
                                 8x 09 7E 02 FF  angle report;  8x 09 7E 03 pppp tttt FF  speeds and angle report

  Libraries: TMCStepper and FastAccelStepper.  Board: ESP32 Dev Module, Partition Scheme "Minimal SPIFFS (1.9MB APP with OTA)".
  Same wiring as the test sketch (soldering map v3).

  Wi-Fi: nothing to type here. On first start the head makes its own Wi-Fi "X70-Head" (password x70head123).
  Join it, open http://192.168.4.1/wifi and enter your network. It is stored in the head, not in this code.

  Updates: GitHub builds this code automatically. The head's page has an "Update" button that
  downloads the newest build for the head and the joystick box.
*/
#define FW_BUILD 0          // stamped by the automatic build - leave as it is
const char *FW_BASE = "https://github.com/bigmes-rgb/x70-head/releases/latest/download/";
const char *FW_FILE = "x70_head.bin";
// Same files on the installer site. Tried first: it is one secure connection to one server, where the release link
// above is passed through two more servers and needs about twice the memory.
const char *FW_SITE = "https://bigmes-rgb.github.io/x70-head/";
const char *AP_NAME = "X70-Head";
const char *DEFAULT_PASS = "x70head123";   // device password until you change it on the Wi-Fi page

#include <lwip/sockets.h>
#include <esp_wifi.h>
#include <stdarg.h>
#include <esp_system.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <HTTPUpdateServer.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <TMCStepper.h>
#include <FastAccelStepper.h>
#include "x70_motion_profile.h"
#include "x70_joystick_feel.h"   // how the sticks drive the head (page, OBS window, joystick box); tested on a PC

// ---- boards ----
// Two boards run this firmware. At start-up it finds out which one it is on by asking for the drivers on each board's
// line (the FYSETC E4 first: on the hand-wired board its pins 21/22 are not connected); a board found once is
// remembered, so a start without 12 V (drivers silent) still uses the right pins. If the other board's drivers answer
// later, the head notes it and restarts on that board.
//  hand-wired (soldering map v3): EN 27 (HIGH = motors off, 10k pull-up), pan STEP 25 / DIR 26, tilt STEP 32 / DIR 33,
//                                 drivers' line RX 16 / TX 17, pan address 0, tilt 1
//  FYSETC E4: EN 25 (shared by its four drivers), pan = Z socket (STEP 14 / DIR 12, address 0), tilt = Y socket
//             (STEP 33 / DIR 32, address 3), drivers' line RX 21 / TX 22. Same sense resistors (0.11 ohm).
//             Pan moved from X to Z in build 62: on 16 Dec the first E4's X driver failed the wiring check with both
//             motors (a short with one, no current with the other) while both worked on Y. Its X and E drivers are
//             switched off over the line (outputs off, kept off); heater and fan outputs (GPIO 2, 4, 13) are never driven.
//             (Pin map checked against Marlin's pins_ESPA_common.h / pins_FYSETC_E4.h.)
struct BoardPins { const char *name; uint8_t id; int en, panStep, panDir, tiltStep, tiltDir, rx, tx; uint8_t panAddr, tiltAddr; };
const BoardPins BOARD_V3 = {"hand-wired board", 1, 27, 25, 26, 32, 33, 16, 17, 0, 1};
const BoardPins BOARD_E4 = {"FYSETC E4", 2, 25, 14, 12, 33, 32, 21, 22, 0, 3};
const BoardPins *board = &BOARD_V3;
#define isE4() (board == &BOARD_E4)   // (a macro: a function here would come before the types the build declares)
int EN_PIN = 27, TILT_STEP = 32, TILT_DIR = 33, PAN_STEP = 25, PAN_DIR = 26;   // the board's, set at start-up

// ---- drivers ----
const float    R_SENSE    = 0.11f;
const uint16_t RUN_MA     = 600;     // motor current while moving (it holds at half of this)
const bool     QUIET_MODE = true;    // true = StealthChop (silent). false = SpreadCycle (noisier, a bit stronger)

// ---- motion ----
const uint16_t MICROSTEPS     = 128;    // fine steps: at 16 each step showed as a tick in the picture when starting and stopping
const float    STEPS_PER_TURN = 200.0f * MICROSTEPS;
const float    SLOW_CAP_RPM   = 20;    // top motor speed while an axis has no travel limits yet
const float    STOP_TIME      = 0.5f;  // seconds to brake from top speed when coming up to a limit
const uint32_t MANUAL_HOLD_MS = 3000;  // joystick beats face tracking for this long after you let go
const uint32_t DEADMAN_MS     = 600;   // joystick page gone quiet -> stop
const float    JOY_BOX_DEAD   = 0.09f; // joystick box: a reading below this is the stick at rest (JOY_DEAD in the box, the same)
const uint32_t VISCA_DEADMAN_MS = 3000; // OBS / tracker gone quiet while it had the head moving -> stop
const uint32_t V2_DEADMAN_MS = 600;     // the same for protocol 2, which sends 25-50 commands a second -> ease to a stop
const uint32_t FINE_DEADMAN_MS = 1500;  // the same for exact speeds (06 7E): repeated every 0.4 s, or after a reply wait of up to 0.7 s

TMC2209Stepper drvPanV3(&Serial2, R_SENSE, 0), drvTiltV3(&Serial2, R_SENSE, 1);   // hand-wired board
TMC2209Stepper drvPanE4(&Serial2, R_SENSE, 0), drvTiltE4(&Serial2, R_SENSE, 3);   // FYSETC E4: Z and Y
TMC2209Stepper drvOffE4X(&Serial2, R_SENSE, 1), drvOffE4E(&Serial2, R_SENSE, 2);   // FYSETC E4: X and E, kept switched off
FastAccelStepperEngine engine;
WebServer  web(80);
HTTPUpdateServer webUpdater;
WiFiServer viscaTcp(5678);
WiFiClient viscaClient;
WiFiUDP    viscaUdp;
WiFiUDP    joyUdp;                 // joystick box, port 52380
Preferences prefs;
String wifiSsid, wifiPass, wifiSsid2, wifiPass2, devPass;      // stored in the device (Wi-Fi page)
int  latestBuild = -1, joyBuild = -1;    // newest build on GitHub; build the joystick box reports
int  joyFault = 0;                       // the box's stick sensors reading at the end of their scale: 1 top, 2 side
uint32_t joySeenMs = 0;
IPAddress joyIP;                         // where the joystick box was last heard from
bool updateRequested = false;
bool updMode = false;                     // started only to install an update: nothing else runs
volatile int updStage = 0, updPct = 0, updTry = 0;   // 1 connecting, 2 downloading, 3 installed, 4 failed
bool autoUpdate = false;                  // check GitHub by itself and install new builds while the head is idle (off by
                                          // default: equipment that may be on air never updates itself; never while OBS is connected)
uint32_t lastInputMs = 0;                // last joystick / OBS command
uint32_t boxUpdUntil = 0;                // the joystick box may be told to update until then (after an Update both)
String fwMsg = "";
String testMsg; uint32_t testMsgMs = 0;  // the motor tests' answer on the page (why a switch was not taken), shown for 8 s

struct Axis {
  const char *name; char key;          // key: 'p' or 't' for saved settings
  FastAccelStepper *st; TMC2209Stepper *drv; bool found;
  bool  invert;                        // flips which way is right / up
  float gear;                          // motor turns per one camera turn. 0 = not known
  bool  hasLo, hasHi; long lo, hi;     // travel limits, motor steps
  float webCmd, viscaCmd;              // wanted speed from each source, steps/s, + = right / up
  float v, a;                          // eased speed now (motor steps/s) and its rate of change
  bool  going;                         // driving to a preset
  long  saved;                         // last position written to flash
  bool  trk;                           // the move in progress came from face tracking / OBS (uses the tracking ease)
  bool  v2;                            // ... with protocol 2 (degrees per second): the S-curve profile instead of the ease
};
Axis pan  = {"pan",  'p', nullptr, &drvPanV3,  false, false, 0, false, false, 0, 0, 0, 0, 0, 0, false, 0};
Axis tilt = {"tilt", 't', nullptr, &drvTiltV3, false, false, 0, false, false, 0, 0, 0, 0, 0, 0, false, 0};
Axis *AX[2] = {&pan, &tilt};

float joyScale = 0.5f;     // joystick full deflection = this share of the top speed (page slider)
float maxRpm = 120;        // top motor speed (page slider)
float ramp   = 1.0f;       // seconds for a speed change to ease in / out (page slider)
bool  motorsOn = false;
bool  trackingOn = true;   // false = ignore OBS / face tracking (joystick box button or the page)
bool  stopHeld = false;    // tracking was blocked by STOP: it stays blocked until someone allows it again
float trackScale = 0.2f;   // tracking speed scale: 1.0 = the speeds of a Sony PTZ camera, lower = finer and gentler (tune page)
float trackRamp  = 0.5f;   // seconds for a tracking speed change to ease in / out (tune page)
uint32_t viscaLastMs = 0;  // last pan/tilt command from OBS
uint32_t viscaUdpMs = 0;   // ... and the last one that came over UDP (the plugin's second line)
bool viscaDrove = false;   // the packet just handled was a pan/tilt command
// Protocol 2 tracking profile, camera degrees: set by the tracker (8x 01 7E 03), so the plugin knows exactly how the head
// moves. Defaults until the tracker says otherwise.
float trkAcc = 8.0f, trkDec = 14.0f, trkJerk = 60.0f;   // deg/s^2, deg/s^2, deg/s^3
// What the tracker in OBS is doing (protocol 2, 8x 01 7E 04): status id, colour level, direction, countdown s,
// progress %, flags, people, picture width (tenths of a degree), video delay (ms), pan gear play (hundredths of a
// degree). The pages turn the id into words (pages.h, trkWords). 0 = none received yet.
uint16_t trkStat[10] = {0};
uint32_t trkStatMs = 0, trkStatCount = 0;
uint32_t v2Count = 0;                                  // protocol 2 commands received (diagnostics)
uint32_t v2Reports = 0, v2Deadman = 0, v2GapMax = 0, v2PrevMs = 0;   // reports sent, stops for silence, longest gap while driving
bool viscaFine = false; uint32_t fineDeadman = 0;   // the last speed came as exact speeds (06 7E); stops for silence
// Camera speed in degrees per second for each VISCA speed number, as the Face Tracker plugin assumes it (Sony table).
const float SONY_PAN[25]  = {0, 0.875f, 1.55f, 2.075f, 2.4f, 2.6f, 2.8f, 3.0f, 3.2f, 3.45f, 3.875f, 4.7f, 6.375f, 9.75f, 14.5f, 19.5f, 25.25f, 31.75f, 38.25f, 46.5f, 59.0f, 74.0f, 89.0f, 104.5f, 120.0f};
const float SONY_TILT[19] = {0, 0.875f, 1.55f, 2.075f, 3.225f, 4.75f, 6.175f, 8.0f, 10.0f, 12.25f, 15.0f, 18.5f, 23.5f, 30.5f, 39.0f, 48.5f, 58.75f, 69.25f, 80.0f};
uint32_t lastWebMs = 0, manualUntil = 0, lastMoveMs = 0;
// The two sticks, kept apart: [0] = the page, [1] = the joystick box; pan and tilt speed wanted by each, and when it
// last spoke. Kept apart so that one stick at rest cannot cancel the other (a box stick resting a hair off-centre
// sends "zero" many times a second).
float stickCmd[2][2] = {{0, 0}, {0, 0}}; uint32_t stickMs[2] = {0, 0};
bool stickFromBox = false;               // who is moving the head by stick right now
// ---- Two workers. Movement, the joystick box and OBS run in their own task ("control"), so that nothing the web page
// does - sending a big page to a phone on a poor link can take many seconds - can hold up the motors. Anything
// that touches the steppers or the limits takes this lock first; it is never held while talking to a browser.
SemaphoreHandle_t motLock = NULL, evLock = NULL;
struct Lock { Lock() { if (motLock) xSemaphoreTakeRecursive(motLock, portMAX_DELAY); } ~Lock() { if (motLock) xSemaphoreGiveRecursive(motLock); } };
volatile bool obsUp = false;        // OBS has its connection open
uint32_t ctlMaxMs = 0;              // longest pause of the control task
volatile uint32_t ctlAliveMs = 0;   // when the control task last went round
uint32_t secMax[4] = {0, 0, 0, 0};  // the longest each part of the control task ever took, ms: waiting for the lock, movement, OBS, joystick box
uint32_t obsDropped = 0, obsKicked = 0;   // replies to OBS that could not be sent at once; times a stuck OBS connection was closed
uint32_t obsReplaced = 0;                 // times a new OBS connection replaced one the head still thought was open

// ---- telemetry: what each axis was asked to do on the last motion tick, what it did, and what stopped it
enum { WHY_IDLE = 0, WHY_MOVING, WHY_NO_MOTOR, WHY_MOTORS_OFF, WHY_PRESET, WHY_LIMIT_HI, WHY_LIMIT_LO, WHY_EASING };
int   whyCode[2] = {0, 0};          // one of the above, per axis (0 = pan, 1 = tilt)
float tWant[2] = {0, 0}, tTarget[2] = {0, 0};   // wanted speed as the user sees it, and as the motor is asked, steps/s
uint32_t tBlockedSince[2] = {0, 0}; // a command is being refused since then (0 = not refused)
uint32_t httpCount = 0, stickCount[2] = {0, 0}, loopMaxMs = 0;
char reqLog[10][44]; int reqHead = 0; // the last few requests from the page
void reqNote(const char *what) { snprintf(reqLog[reqHead], sizeof reqLog[0], "%lu.%03lu %s", millis() / 1000, millis() % 1000, what); reqHead = (reqHead + 1) % 10; httpCount++; }
void stickClear() { stickCmd[0][0] = stickCmd[0][1] = stickCmd[1][0] = stickCmd[1][1] = 0; }
const int NPRESET = 6;
bool presetSet[NPRESET]; long presetPos[NPRESET][2];
char presetName[NPRESET][28];   // shown on the page, e.g. "Pulpit"
int  setupDone = 0;             // guided setup steps finished on the page: 1 = directions checked, 2 = centre set, 4 = feel chosen

float maxSps() { return maxRpm / 60.0f * STEPS_PER_TURN; }
float sgn(const Axis &x) { return x.invert ? -1.0f : 1.0f; }
bool  limited(const Axis &x) { return x.hasLo && x.hasHi; }
float capSps(const Axis &x) { return (limited(x) ? maxRpm : fminf(maxRpm, SLOW_CAP_RPM)) / 60.0f * STEPS_PER_TURN; }
float stepsToDeg(const Axis &x, long s) { return x.gear > 0 ? s / STEPS_PER_TURN / x.gear * 360.0f : 0; }
// ---- joystick feel (x70_joystick_feel.h): with the gears known, full stick = joystick speed x 2 picture widths a second
float joyWidthKept = 0;                  // the picture width last measured by the tracker, degrees (saved; 0 = none yet)
// The picture width the sticks work in, degrees: the tracker's (status 8x 01 7E 04) while it is fresh and calibrated,
// else the one remembered, else 9. source: 2 the tracker's now, 1 remembered, 0 the default.
float joyWidthDeg(int *source = nullptr) {
  const bool fresh = trkStatMs != 0 && (int32_t)(millis() - trkStatMs) < 5000 && (trkStat[5] & 1);
  return x70joy::width_deg(trkStat[7] / 10.0f, fresh, joyWidthKept, source);
}
float stepsPerDeg(const Axis &x) { return x.gear * STEPS_PER_TURN / 360.0f; }
// Full-stick speed, motor steps/s (still capped by capSps). Gears not known: as before, a share of the top speed.
float joyTopSps(const Axis &x) { return x.gear > 0 ? x70joy::top_widths(joyScale) * joyWidthDeg() * stepsPerDeg(x) : maxSps() * joyScale; }

// The head counts motor steps and has no sensor: a camera moved by hand (or sagging) while the motors were off moves
// presets and limits with it. Motors back on after 3 s or more off (not the first start): say so, quietly, until the
// operator says it did not move or sets a limit again. Kept across a restart.
bool mayHaveMoved = false;
uint32_t motorsOffMs = 0; bool motorsEverOn = false;
// ---------------- saved settings ----------------
String k(const Axis &x, const char *what) { String s; s += x.key; s += what; return s; }
void loadAll() {
  prefs.begin("x70head", false);
  setupDone = prefs.getInt("sd", 0);
  mayHaveMoved = prefs.getBool("mv", false);
  joyScale = prefs.getFloat("jsc", 0.5f); maxRpm = prefs.getFloat("max", 120); ramp = prefs.getFloat("ramp", 1.0f);
  joyWidthKept = prefs.getFloat("jfov", 0);
  trackScale = prefs.getFloat("tsc", 0.2f); trackRamp = prefs.getFloat("tramp", 0.5f);
  wifiSsid = prefs.getString("ssid", ""); wifiPass = prefs.getString("wpass", ""); wifiSsid2 = prefs.getString("ssid2", ""); wifiPass2 = prefs.getString("wpass2", ""); devPass = prefs.getString("dpass", DEFAULT_PASS);
  autoUpdate = prefs.getBool("auto2", false);   // a new key: heads that had it on from older builds start with it off
  for (Axis *x : AX) {
    x->invert = prefs.getBool(k(*x, "inv").c_str(), false);
    x->gear   = prefs.getFloat(k(*x, "gear").c_str(), 0);
    x->hasLo  = prefs.getBool(k(*x, "hl").c_str(), false);  x->lo = prefs.getLong(k(*x, "lo").c_str(), 0);
    x->hasHi  = prefs.getBool(k(*x, "hh").c_str(), false);  x->hi = prefs.getLong(k(*x, "hi").c_str(), 0);
    x->saved  = prefs.getLong(k(*x, "pos").c_str(), 0);
  }
  for (int i = 0; i < NPRESET; i++) {
    char key[8];
    snprintf(key, sizeof key, "ps%d", i); presetSet[i] = prefs.getBool(key, false);
    snprintf(key, sizeof key, "pm%d", i); strlcpy(presetName[i], prefs.getString(key, "").c_str(), sizeof presetName[i]);
    snprintf(key, sizeof key, "pp%d", i); presetPos[i][0] = prefs.getLong(key, 0);
    snprintf(key, sizeof key, "pt%d", i); presetPos[i][1] = prefs.getLong(key, 0);
  }
  // Positions are stored in motor steps. If the step size changed with an update, convert everything once.
  int was = prefs.getInt("ustep", 16);
  if (was != MICROSTEPS && was > 0) {
    auto conv = [was](long v) { return (long)((int64_t)v * MICROSTEPS / was); };
    for (Axis *x : AX) {
      x->lo = conv(x->lo); x->hi = conv(x->hi); x->saved = conv(x->saved);
      prefs.putLong(k(*x, "lo").c_str(), x->lo); prefs.putLong(k(*x, "hi").c_str(), x->hi); prefs.putLong(k(*x, "pos").c_str(), x->saved);
    }
    for (int i = 0; i < NPRESET; i++) {
      char key[8];
      presetPos[i][0] = conv(presetPos[i][0]); presetPos[i][1] = conv(presetPos[i][1]);
      snprintf(key, sizeof key, "pp%d", i); prefs.putLong(key, presetPos[i][0]);
      snprintf(key, sizeof key, "pt%d", i); prefs.putLong(key, presetPos[i][1]);
    }
    prefs.putInt("ustep", MICROSTEPS);
  }
}
void saveLimits(const Axis &x) {
  prefs.putBool(k(x, "hl").c_str(), x.hasLo); prefs.putLong(k(x, "lo").c_str(), x.lo);
  prefs.putBool(k(x, "hh").c_str(), x.hasHi); prefs.putLong(k(x, "hi").c_str(), x.hi);
}
// A preset's name as typed on the page: anything that would break the status text is dropped, and it is cut to fit
// without splitting a letter (names may be in Arabic).
void setPresetName(int i, String v) {
  char *d = presetName[i]; size_t n = 0, k = 0;
  for (; k < v.length() && n < sizeof presetName[i] - 1; k++) { unsigned char c = v[k]; if (c >= 0x20 && c != '"' && c != '\\' && c != '<') d[n++] = c; }
  if (k < v.length()) {                                                               // cut short: drop a half letter at the end
    while (n > 0 && ((unsigned char)d[n - 1] & 0xC0) == 0x80) n--;
    if (n > 0 && (unsigned char)d[n - 1] >= 0xC0) n--;
  }
  d[n] = 0;
  char key[8]; snprintf(key, sizeof key, "pm%d", i); prefs.putString(key, d);
}
void savePreset(int i) {
  char key[8];
  snprintf(key, sizeof key, "ps%d", i); prefs.putBool(key, presetSet[i]);
  snprintf(key, sizeof key, "pp%d", i); prefs.putLong(key, presetPos[i][0]);
  snprintf(key, sizeof key, "pt%d", i); prefs.putLong(key, presetPos[i][1]);
}

// ---------------- drivers ----------------
// Motor tests (System tab of the page). Two things about how the drivers feed the motors can be switched while the
// head is still, to find what makes the picture shake when a move starts and stops (the commanded speed is a soft S
// at both ends, so the shake is how the motor, gears and mount answer; audit of 14 Dec 2026):
//   testHoldFull  hold at the moving current. Normally a still motor is held at half the current: 0.44 s after a stop
//                 it fades down over about 3 s, and the first step of the next move jumps straight back to full.
//   testStrong    SpreadCycle in place of StealthChop: the rotor is held to the commanded position more exactly,
//                 with a faint hiss.
// Neither is stored: after a restart both are back to normal, so a test cannot be left on for a service by accident.
bool testHoldFull = false, testStrong = false;
void configure(TMC2209Stepper &d) {      // the settings proven with the test sketch
  d.begin();
  d.I_scale_analog(false);
  d.toff(4);
  d.blank_time(24);
  d.microsteps(MICROSTEPS);
  d.intpol(true);                        // the driver smooths between steps as well
  d.iholddelay(15);                      // fade to the holding current slowly, no nudge after stopping
  d.en_spreadCycle(testStrong || !QUIET_MODE);
  d.pwm_autoscale(true);
  d.TPOWERDOWN(20);
  d.rms_current(RUN_MA, testHoldFull ? 1.0 : 0.5);
  d.GSTAT(0b111);
}
void setMotors(bool on);
// ---------------- event log ----------------
// The last things that happened, with the time since power-up. Shown on the page ("Recent events") so that an odd
// movement can be traced to its cause afterwards.
const int NEV = 96;
char evBuf[NEV][100]; int evHead = 0, evCount = 0;
void ev(const char *fmt, ...) {
  if (evLock) xSemaphoreTake(evLock, portMAX_DELAY);
  char m[88]; va_list ap; va_start(ap, fmt); vsnprintf(m, sizeof m, fmt, ap); va_end(ap);
  uint32_t t = millis() / 1000;
  snprintf(evBuf[evHead], sizeof evBuf[0], "%02u:%02u:%02u  %s", (unsigned)(t / 3600), (unsigned)(t / 60 % 60), (unsigned)(t % 60), m);
  Serial.println(evBuf[evHead]);
  evHead = (evHead + 1) % NEV; if (evCount < NEV) evCount++;
  if (evLock) xSemaphoreGive(evLock);
}

// ---------------- a new build is kept only once it runs ----------------
// After an update the new build is on trial. If it crashes, hangs or loses power before it is kept, the next start-up
// goes back to the build before it by itself (the head holds both). It is kept once it has run for a minute with its
// movement task going round and a Wi-Fi up (the church's or its own), and always just before a restart or another
// update: either would otherwise undo it.
bool otaTrial = false;
extern "C" bool verifyRollbackLater() { return true; }   // the start-up code leaves the keeping to otaKeep()
void otaKeep(const char *why) {
  if (!otaTrial) return;
  otaTrial = false;
  esp_err_t e = esp_ota_mark_app_valid_cancel_rollback();
  ev("build %d kept: %s%s", FW_BUILD, why, e == ESP_OK ? "" : " (could not record it)");
}
// At start-up: is this build on trial, or was a new build just undone? The undone one is named once (by its
// fingerprint), in the event log and on the page.
void otaStart() {
  const esp_partition_t *run = esp_ota_get_running_partition(), *bad = esp_ota_get_last_invalid_partition();
  esp_ota_img_states_t st; esp_app_desc_t d;
  otaTrial = run && esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
  if (otaTrial) { ev("new build %d on trial: kept after a minute of normal running", FW_BUILD); return; }
  if (!bad || esp_ota_get_partition_description(bad, &d) != ESP_OK) return;
  char id[17]; for (int i = 0; i < 8; i++) snprintf(id + 2 * i, 3, "%02x", d.app_elf_sha256[i]);
  if (prefs.getString("otabad", "") == id) return;
  prefs.putString("otabad", id);
  ev("UPDATE UNDONE: the new build stopped in its first minute, back on build %d", FW_BUILD);
  prefs.putString("updmsg", String("The new build stopped in its first minute (a crash, or the power went off), so the head went back to build ") + FW_BUILD + ". Update again to retry.");
}
// ---------------- the head starts the build its last update chose ----------------
// The head holds two builds, one in each half of its flash (app0, app1); a small table says which to start. On 16 Dec
// an E4 came back from a power-up on the build before its update, although the update had run and been kept. So at
// every start the head says which half it runs and what the other holds, and if it is not running the half the table
// chose, it restarts once into that one (before the motors are switched on). If it comes back on the same half again,
// it is left as it is and said, so a half that will not start can never keep it restarting.
RTC_NOINIT_ATTR uint32_t slotRetry;               // kept through a restart by the firmware, random after a power-up
const uint32_t SLOT_RETRY = 0x5107A11Du;
// Each build's number at a fixed place in its half of the flash: ESP-IDF's custom app description section, which the
// linker puts right after the app description (image header 24 + first segment header 8 + esp_app_desc_t 256 = 0x120).
// The app description's own date, time and version are those of Espressif's precompiled core: the same for every build.
struct X70Stamp { uint32_t magic; int32_t build; };
extern "C" const X70Stamp x70_stamp __attribute__((used, section(".rodata_custom_desc"))) = {0x58373048u, FW_BUILD};
int slotBuild(const esp_partition_t *p) {         // the build a half holds; -1: not known (a build from before this stamp)
  X70Stamp st; const size_t at = 24 + 8 + sizeof(esp_app_desc_t);
  if (esp_partition_read(p, at, &st, sizeof st) != ESP_OK || st.magic != *(const volatile uint32_t *)&x70_stamp.magic) return -1;
  return st.build;
}
String slotInfo(const esp_partition_t *p) {       // "app1 build 63 kept"
  if (!p) return "none";
  esp_app_desc_t d; esp_ota_img_states_t st; String s = p->label;
  if (esp_ota_get_partition_description(p, &d) != ESP_OK) return s + " empty";
  const int b = slotBuild(p);
  s += b >= 0 ? " build " + String(b) + " " : String(" older build ");
  if (esp_ota_get_state_partition(p, &st) != ESP_OK) return s + "as installed";
  return s + (st == ESP_OTA_IMG_VALID ? "kept" : st == ESP_OTA_IMG_PENDING_VERIFY ? "on trial" : st == ESP_OTA_IMG_NEW ? "new" :
              st == ESP_OTA_IMG_INVALID || st == ESP_OTA_IMG_ABORTED ? "undone" : "as installed");
}
void slotCheck() {
  const esp_partition_t *run = esp_ota_get_running_partition(), *boot = esp_ota_get_boot_partition(),
                        *other = esp_ota_get_next_update_partition(NULL);
  String note = prefs.getString("slotfix", "");
  if (note.length()) { ev("%s", note.c_str()); prefs.remove("slotfix"); }
  ev("flash: runs %s; other %s", slotInfo(run).c_str(), slotInfo(other).c_str());
  esp_app_desc_t d; esp_ota_img_states_t st;
  bool wrong = run && boot && run->address != boot->address && esp_ota_get_partition_description(boot, &d) == ESP_OK &&
               !(esp_ota_get_state_partition(boot, &st) == ESP_OK && (st == ESP_OTA_IMG_INVALID || st == ESP_OTA_IMG_ABORTED));
  if (!wrong) { slotRetry = 0; return; }
  if (slotRetry == SLOT_RETRY) {
    slotRetry = 0;
    ev("WRONG BUILD STARTED again: %s is chosen, %s runs; left as it is", boot->label, run->label);
    return;
  }
  slotRetry = SLOT_RETRY;
  prefs.putString("slotfix", String("had started ") + run->label + " (build " + FW_BUILD + ") though " + boot->label + " was chosen: restarted into it");
  Serial.printf("Started %s although %s is chosen: restarting into it\n", run->label, boot->label);
  delay(200);
  ESP.restart();
}
bool driversDown = false;                // true while a driver is not answering (no 12 V)
// The wiring check (below) talks to the drivers from its own task. While it runs, nothing else uses the drivers'
// line: the two would talk over each other on the one wire, and replies would be lost or mixed up.
volatile bool wireBusy = false;
volatile bool wireAbort = false;        // set by STOP, motors off, a preset or an update: the check stops moving at once
unsigned long lastDrvCheck = 0;
// Runs once a second while the head is still. Lets 12 V and USB be plugged in any order:
// a driver that appears late, or that lost power and came back, is set up again automatically.
// The drivers' line of the other board: do its drivers answer? (Only asked while neither of this board's answers.)
bool boardAnswers(const BoardPins &b) {
  TMC2209Stepper &p = &b == &BOARD_E4 ? drvPanE4 : drvPanV3, &t = &b == &BOARD_E4 ? drvTiltE4 : drvTiltV3;
  Serial2.end(); Serial2.begin(115200, SERIAL_8N1, b.rx, b.tx); delay(20);
  bool ok = false;
  for (int i = 0; i < 2 && !ok; i++) { ok = p.version() == 0x21 || t.version() == 0x21; if (!ok) delay(20); }
  return ok;
}
// The E4's unused drivers (X and E) are switched off over the line: outputs off (TOFF 0). A driver comes back on by
// itself after its 12 V drops, so this is repeated every 10 seconds while the head is still.
void e4UnusedOff() {
  if (!isE4()) return;
  for (TMC2209Stepper *d : {&drvOffE4X, &drvOffE4E}) if (d->version() == 0x21) d->toff(0);
}
void driverWatch() {
  if (wireBusy) return;
  { static uint32_t lastOff = 0; if (millis() - lastOff > 10000UL) { lastOff = millis(); e4UnusedOff(); } }
  // Neither driver answers for 10 s: is this the other board (first start without 12 V, then the 12 V came on)?
  { static uint32_t silentSince = 0, lastProbe = 0; const uint32_t now = millis();
    if (pan.found || tilt.found) silentSince = 0;
    else {
      if (!silentSince) silentSince = now;
      if (now - silentSince > 10000 && now - lastProbe > 5000) {
        lastProbe = now;
        const BoardPins &other = isE4() ? BOARD_V3 : BOARD_E4;
        const bool there = boardAnswers(other);
        Serial2.end(); Serial2.begin(115200, SERIAL_8N1, board->rx, board->tx); delay(20);
        if (there) {
          prefs.putUChar("board", other.id);
          ev("drivers answer on the %s: restarting on it", other.name);
          delay(300); ESP.restart();
        }
      }
    }
  }
  static uint8_t miss[2] = {0, 0};
  bool changed = false; int i = 0;
  for (Axis *x : AX) {
    bool ok = x->drv->version() == 0x21;
    if (ok) {
      miss[i] = 0;
      if (!x->found || (x->drv->GSTAT() & 1)) {
        configure(*x->drv);
        ev("%s driver: powered, set up again", x->name);
        x->found = true; changed = true;
      }
    } else if (x->found && ++miss[i] >= 2) {
      x->found = false; changed = true;
      ev("%s driver: not answering (12 V off?)", x->name);
    }
    i++;
  }
  if (!changed) return;
  if (pan.found && tilt.found) { if (driversDown) { driversDown = false; setMotors(true); Serial.println(F("Motors on.")); } }
  else if (!driversDown) { driversDown = true; setMotors(false); }
}
void setMotors(bool on) {
  Lock l;
  if (!on) wireAbort = true;
  if (!on) { stickClear(); for (Axis *x : AX) { if (x->st) x->st->forceStop(); x->v = x->a = 0; x->going = false; x->webCmd = x->viscaCmd = 0; } }
  digitalWrite(EN_PIN, on ? LOW : HIGH);
  if (!on && motorsOn) motorsOffMs = millis();
  if (on && !motorsOn && motorsEverOn && motorsOffMs != 0 && millis() - motorsOffMs >= 3000 && !mayHaveMoved) {
    mayHaveMoved = true; prefs.putBool("mv", true);
    ev("motors on after %lu s off: if the camera moved meanwhile, presets and limits are off by as much", (unsigned long)((millis() - motorsOffMs) / 1000));
  }
  if (on) motorsEverOn = true;
  motorsOn = on;
}

// ---------------- motion ----------------
void stopAll() { Lock l; wireAbort = true; stickClear(); for (Axis *x : AX) { x->webCmd = x->viscaCmd = 0; if (x->going) { x->going = false; if (x->st) x->st->stopMove(); } } }

long clampToLimits(const Axis &x, long p) {
  if (!limited(x)) return p;               // one end alone is only remembered: nothing is fenced in until both are set
  if (p < x.lo) p = x.lo;
  if (p > x.hi) p = x.hi;
  return p;
}

void gotoPos(long p, long t) {
  Lock l;
  wireAbort = true;                        // a preset or map move ends a running wiring check
  if (!motorsOn) return;
  long tgt[2] = {clampToLimits(pan, p), clampToLimits(tilt, t)};
  for (int i = 0; i < 2; i++) {
    Axis &x = *AX[i];
    if (!x.st) continue;
    float sp = fminf(capSps(x), 90.0f / 60.0f * STEPS_PER_TURN);          // presets travel at up to 90 RPM
    x.webCmd = x.viscaCmd = 0; x.v = x.a = 0;
    stickClear();
    x.st->setSpeedInHz((uint32_t)sp);
    x.st->setAcceleration((int32_t)(sp / fmaxf(ramp, 0.3f)));
    x.st->setLinearAcceleration((uint32_t)(sp * 0.15f));                   // soft start and soft landing
    x.st->moveTo(tgt[i]);
    x.going = true;
  }
  lastMoveMs = millis();
}

// ---------------- wiring check ----------------
// Checks the whole path from this board to each motor, using what each driver itself reports back:
//  0. First, has the driver kept its settings? A driver that restarted (its 12 V or ground dropped) falls back to the
//     step size set by its address pins and its own current: it is set up again and not moved.
//  1. DIR: this axis's DIR line is set high while the other axis's is low, then the other way round, and both drivers
//     are asked which levels they see on their DIR and STEP pins (IOIN). That shows a DIR that does not arrive, and two
//     lines that touch (D33 sits between D32 and D25 on the board, D26 between D25 and D27).
//  2. STEP and DIR together: the motor is stepped 24 microsteps out and 24 back, and the driver's own step counter
//     (MSCNT, 1024 per 4 full steps) is read before and after each. Pulses that do not arrive leave it still; a DIR that
//     does not arrive makes both moves count the same way; anything else makes it count wrongly.
//  3. Current: 2 full steps out in the quiet drive (forced for this) while reading how hard the driver has to push to
//     get its current into the motor (PWM_SCALE_SUM: at the top, no current is getting through), then back in SpreadCycle
//     while reading its fault flags. Pan, when it checks out, is the yardstick for tilt.
//  4. The driver's error flags, polled while stepping (GSTAT: reset = it restarted; uv_cp = low voltage on its charge
//     pump, not latched, so it is sampled; drv_err = overheat or short). Flags present before the check are reported
//     as earlier and cleared; GSTAT is never written while its reset flag is set (configure() handles that).
// About 1 degree of camera, away from the nearer limit, about 7 s. Only on request (System, Motor tests), only while the
// head is still and nobody uses it. STOP, motors off, a preset, an update, the stick or OBS end it at once, and the
// result then says it was interrupted. Every read is checked: a failed read is counted as unanswered, never as a value.
// While it runs nothing else talks to the drivers (wireBusy): the main loop's driver checks, /diag and the motor-test
// switches stand aside. (Builds 54 and 55 judged by the open-coil flags and by the push alone and advised looking at
// the mechanics: they could not see a STEP, DIR, supply or driver fault.)
String wireResult;                      // the last check, for /diag
struct WireM {
  bool found = false, cut = false, restartedBefore = false, restartedDuring = false;
  int dirSeen = -1;                     // 1 yes, 0 no, -1 not read
  const char *bridge = nullptr;         // two lines touch: which
  bool cntRead = false; int d1 = 0, d2 = 0;  // step counter changes, out and back (-512..511)
  uint16_t res = 0; bool fromPins = false;   // step size the driver uses (1/res), and whether from its pins
  bool gs0Read = false, gs1Read = false; uint8_t gstat0 = 0, gsDuring = 0, gstat1 = 0;
  uint8_t psRest = 0; uint16_t csRest = 0;
  float psMove = 0; uint8_t psMax = 0; int psN = 0;
  bool s2g = false, s2v = false, ot = false; uint16_t csMax = 0;
  int reads = 0, bad = 0;
  // (members, so the Arduino build's automatic declarations do not need the type before it is defined)
  static bool rd(Axis &x, WireM &m) { if (x.drv->CRCerror) { m.bad++; return false; } m.reads++; return true; }
  static bool step(Axis &x, long to, uint32_t hz, int sample, WireM &m);
  static void measure(Axis &x, Axis &other, int dirPin, int otherDirPin, WireM &m);
  static String line(const Axis &x, const WireM &m, const char *verdict);
  static const char *verdict(const Axis &x, const WireM &m, const WireM *ref, const char **code);
};
// One slow move to 'to' that only the check started, waited for (3 s at most). sample: 1 push (PWM_SCALE),
// 2 fault flags (DRV_STATUS); GSTAT is sampled every other pass in all moves. False (and m.cut) if it was not the
// check's own move from start to end: someone else moved or stopped the axis, motors went off, or the driver restarted.
bool WireM::step(Axis &x, long to, uint32_t hz, int sample, WireM &m) {
  { Lock k;
    if (wireAbort || !motorsOn || x.st->isRunning() || x.going || x.webCmd != 0 || x.viscaCmd != 0) { m.cut = true; return false; }
    x.v = x.a = 0;
    x.st->setSpeedInHz(hz); x.st->setAcceleration(8 * MICROSTEPS); x.st->setLinearAcceleration(0);
    x.st->moveTo(to); x.going = true; }
  const uint32_t t0 = millis(); int pass = 0;
  while (millis() - t0 < 3000) {
    delay(30);
    bool run; { Lock k; run = x.st->isRunning(); if (wireAbort || x.webCmd != 0 || x.viscaCmd != 0) break; }
    if (!run) break;
    if (++pass & 1) {
      uint32_t g = x.drv->GSTAT();
      if (rd(x, m)) { m.gsDuring |= g & 5; if (g & 1) break; }
    } else if (sample == 1) {
      uint32_t ps = x.drv->PWM_SCALE();
      if (rd(x, m)) { const uint8_t sum = ps & 0xFF; m.psMove += sum; m.psN++; if (sum > m.psMax) m.psMax = sum; }
    } else if (sample == 2) {
      uint32_t d = x.drv->DRV_STATUS();
      if (rd(x, m)) { m.s2g |= d & ((1UL << 2) | (1UL << 3)); m.s2v |= d & ((1UL << 4) | (1UL << 5)); m.ot |= d & (1UL << 1);
                      const uint16_t cs = (d >> 16) & 31; if (cs > m.csMax) m.csMax = cs; }
    }
  }
  delay(30);
  bool ok;
  { Lock k;
    ok = !x.st->isRunning() && x.st->getCurrentPosition() == to && motorsOn && !wireAbort && x.webCmd == 0 && x.viscaCmd == 0 && !(m.gsDuring & 1);
    if (m.gsDuring & 1) {                                  // restarted while stepping: stop it and set it up again
      x.st->forceStop(); x.v = x.a = 0; x.going = false; configure(*x.drv); m.restartedDuring = true;
    } else if (!x.st->isRunning()) x.going = false; }
  if (m.restartedDuring) ev("%s driver restarted during the wiring check: set up again", x.name);
  if (!ok) m.cut = true;
  return ok;
}
void WireM::measure(Axis &x, Axis &other, int dirPin, int otherDirPin, WireM &m) {
  if (!x.found || !x.st) return;
  m.found = true;
  uint32_t v;
  // 0. settings kept? (reads only: no Lock needed, nothing else uses the drivers' line while the check runs)
  bool regSel = true; uint16_t mres = 0;
  v = x.drv->GSTAT();    if (rd(x, m)) { m.gstat0 = v; m.gs0Read = true; }
  v = x.drv->GCONF();    if (rd(x, m)) regSel = (v >> 7) & 1;
  v = x.drv->CHOPCONF(); if (rd(x, m)) mres = 256 >> ((v >> 24) & 15);
  if ((m.gs0Read && (m.gstat0 & 1)) || !regSel || (mres && mres != MICROSTEPS)) {
    { Lock k; configure(*x.drv); }
    m.restartedBefore = true; m.res = regSel ? mres : 0; m.fromPins = !regSel;
    ev("%s driver had lost its settings: set up again by the wiring check", x.name);
    return;                                                // not moved: its step size and current were not its own
  }
  m.res = mres;
  if (m.gs0Read && (m.gstat0 & 2)) x.drv->GSTAT(0);         // an old driver-error flag: cleared (the reset flag is 0 here)
  v = x.drv->pwm_scale_sum(); if (rd(x, m)) m.psRest = v;
  v = x.drv->cs_actual();     if (rd(x, m)) m.csRest = v;
  // 1. DIR lines, read back by both drivers (IOIN: STEP bit 7, DIR bit 9, version bits 24-31)
  { Lock k;                                                  // keeps the movement task off both axes meanwhile
    if (wireAbort || x.st->isRunning() || x.going || x.webCmd != 0 || x.viscaCmd != 0) { m.cut = true; return; }
    const bool oIdle = other.found && other.st && !other.st->isRunning() && !other.going;
    uint32_t a = 0, b = 0, oa = 0, ob = 0; bool ok = true, ook = oIdle;
    digitalWrite(dirPin, HIGH); if (oIdle) digitalWrite(otherDirPin, LOW); delayMicroseconds(300);
    a = x.drv->IOIN(); ok &= rd(x, m) && (a >> 24) == 0x21;
    if (ook) { oa = other.drv->IOIN(); ook &= !other.drv->CRCerror && (oa >> 24) == 0x21; }
    digitalWrite(dirPin, LOW); if (oIdle) digitalWrite(otherDirPin, HIGH); delayMicroseconds(300);
    b = x.drv->IOIN(); ok &= rd(x, m) && (b >> 24) == 0x21;
    if (ook) { ob = other.drv->IOIN(); ook &= !other.drv->CRCerror && (ob >> 24) == 0x21; }
    if (oIdle) digitalWrite(otherDirPin, LOW);
    auto bitOf = [](uint32_t w, int n) { return (int)((w >> n) & 1); };
    if (ok) {
      m.dirSeen = bitOf(a, 9) == 1 && bitOf(b, 9) == 0;
      if (bitOf(a, 7) == 1 && bitOf(b, 7) == 0) m.bridge = "this driver's STEP follows its DIR line: STEP and DIR touch";
    }
    if (ok && ook) {
      // the other driver's DIR should be 0 then 1; if it follows ours (1 then 0), the two DIR lines touch
      if (bitOf(oa, 9) == 1 && bitOf(ob, 9) == 0) m.bridge = isE4() ? "the two DIR lines touch (a fault on the board)" : "the two DIR lines touch (D26 and D33, or their wires)";
      else if (bitOf(oa, 7) != bitOf(ob, 7)) m.bridge = "the other driver's STEP follows a DIR line: a STEP and a DIR line touch";
    }
  }                                                          // (the step library sets DIR again at the start of a move from standstill)
  const long home = x.st->getCurrentPosition();
  const long room = 2 * (long)MICROSTEPS + 3 * (long)MICROSTEPS;
  const int dir = (x.hasHi && x.hasLo && x.hi - home < room) ? -1 : 1;
  // 2. STEP and DIR together: 24 microsteps out and back, counted by the driver itself
  { long base = home; uint32_t c0 = 0, c1 = 0, c2 = 0;
    c0 = x.drv->MSCNT(); bool ok0 = rd(x, m);
    if (!ok0) {                                              // a few counter values give a reply that cannot be read: move 2 on
      if (!step(x, base + dir * 2L, 100, 0, m)) return;
      base += dir * 2L; c0 = x.drv->MSCNT(); ok0 = rd(x, m);
    }
    if (!step(x, base + dir * 24L, 100, 0, m)) return;
    c1 = x.drv->MSCNT(); const bool ok1 = rd(x, m);
    if (!step(x, base, 100, 0, m)) return;
    c2 = x.drv->MSCNT(); const bool ok2 = rd(x, m);
    if (base != home && !step(x, home, 100, 0, m)) return;
    auto wrap = [](int d) { d &= 1023; return d >= 512 ? d - 1024 : d; };
    if (ok0 && ok1 && ok2) { m.cntRead = true; m.d1 = wrap((int)c1 - (int)c0); m.d2 = wrap((int)c2 - (int)c1); } }
  // 3. current: out in the quiet drive (push), back in SpreadCycle (fault flags)
  { Lock k; if (!x.st->isRunning()) x.drv->en_spreadCycle(false); }
  if (step(x, home + dir * 2L * MICROSTEPS, 2 * MICROSTEPS, 1, m)) {
    { Lock k; if (!x.st->isRunning()) x.drv->en_spreadCycle(true); }
    step(x, home, 2 * MICROSTEPS, 2, m);
  }
  // the operator's drive mode back, once the axis stands (it waits up to 2 s if someone else is moving it)
  { const uint32_t t0 = millis(); while (millis() - t0 < 2000) { bool run; { Lock k; run = x.st->isRunning(); } if (!run) break; delay(20); } }
  { Lock k; if (!m.restartedDuring) x.drv->en_spreadCycle(testStrong || !QUIET_MODE); }
  if (m.psN) m.psMove /= m.psN;
  // 4. the error flags at the end (never written here: a set reset flag means set up again)
  if (!m.restartedDuring) {
    v = x.drv->GSTAT();
    if (rd(x, m)) { m.gstat1 = v; m.gs1Read = true;
      if (v & 1) { { Lock k; configure(*x.drv); } m.restartedDuring = true; ev("%s driver restarted during the wiring check: set up again", x.name); } }
  }
}
String WireM::line(const Axis &x, const WireM &m, const char *verdict) {
  char l[1500], res[48], cnt[120], err[200];
  if (!m.found) { snprintf(l, sizeof l, "%s: driver not answering (12 V off?)\n", x.name); return l; }
  if (m.fromPins) snprintf(res, sizeof res, "its pin setting (not its own)");
  else if (m.res) snprintf(res, sizeof res, "1/%u", (unsigned)m.res); else snprintf(res, sizeof res, "not read");
  const int expect = 24 * 256 / MICROSTEPS;
  if (m.cntRead) snprintf(cnt, sizeof cnt, "%+d out, %+d back (24 sent each way: expected %d one way and %d back)", m.d1, m.d2, expect, expect);
  else snprintf(cnt, sizeof cnt, "not read");
  snprintf(err, sizeof err, "before the check %s; while stepping %s%s%s; at the end %s",
           !m.gs0Read ? "not read" : (m.gstat0 & 7) ? ((m.gstat0 & 1) ? "RESTARTED" : (m.gstat0 & 2) ? "DRIVER ERROR (cleared)" : "LOW VOLTAGE") : "none",
           (m.gsDuring & 5) ? "" : "none", (m.gsDuring & 1) ? "RESTARTED " : "", (m.gsDuring & 4) ? "LOW VOLTAGE" : "",
           !m.gs1Read ? "not read" : (m.gstat1 & 6) ? ((m.gstat1 & 2) ? "DRIVER ERROR" : "LOW VOLTAGE") : "none");
  snprintf(l, sizeof l,
           "%s: %s\n  DIR seen by its driver: %s; lines touching: %s; steps counted by its driver: %s; step size %s\n"
           "  driver error flags: %s\n"
           "  push needed while stepping %.0f of 255 (top %u), at rest %u; current at rest %u, up to %u of 31; shorts %d, short to supply %d, hot %d; %d reads, %d unanswered\n",
           x.name, verdict, m.dirSeen < 0 ? "not read" : m.dirSeen ? "yes" : "NO", m.bridge ? m.bridge : "none found", cnt, res, err,
           m.psMove, (unsigned)m.psMax, (unsigned)m.psRest, (unsigned)m.csRest, (unsigned)m.csMax, (int)m.s2g, (int)m.s2v, (int)m.ot, m.reads, m.bad);
  return l;
}
// What the measurements say about one axis; ref is pan's measurement when pan checked out (nullptr otherwise).
const char *WireM::verdict(const Axis &x, const WireM &m, const WireM *ref, const char **code) {
  const bool isTilt = &x == &tilt;
  const int expect = 24 * 256 / MICROSTEPS;
  static char buf[640];
  const char *stepW = isE4() ? (isTilt ? "the E4's Y driver STEP (GPIO 33, on the board itself)" : "the E4's Z driver STEP (GPIO 14, on the board itself)")
                              : isTilt ? "wire 10 (D32 to the tilt driver's STEP)" : "wire 8 (D25 to the pan driver's STEP)";
  const char *dirW = isE4() ? (isTilt ? "the E4's Y driver DIR (GPIO 32, on the board itself)" : "the E4's Z driver DIR (GPIO 12, on the board itself)")
                            : isTilt ? "wire 11 (D33 to the tilt driver's DIR)" : "wire 9 (D26 to the pan driver's DIR)";
  if (!m.found) { *code = "no driver"; return "driver not answering (12 V off?)."; }
  if (m.restartedBefore) { *code = "HAD RESTARTED";
    return "THE DRIVER HAD LOST ITS SETTINGS before the check: it restarted at some point because its 12 V or ground dropped, and was running at its pin step size and its own current. It has been set up again now; run the check once more. If this keeps happening: a weak 12 V or ground joint at that driver."; }
  if (m.restartedDuring || (m.gsDuring & 1)) { *code = "RESTARTED";
    return "THE DRIVER RESTARTED DURING THE CHECK: its supply dropped while the motor was stepping. A weak 12 V or ground joint at that driver (or a supply too weak). It has been set up again."; }
  if (m.cut) { *code = "interrupted"; return "not measured: the check was interrupted (stick, OBS, a preset, STOP or motors off). Run it again with nobody using the head."; }
  if (m.bridge) { *code = "LINES TOUCH"; snprintf(buf, sizeof buf, "TWO SIGNAL LINES TOUCH: %s. Look for a solder bridge between neighbouring pins.", m.bridge); return buf; }
  if (m.dirSeen == 0) { *code = "DIR NOT ARRIVING";
    snprintf(buf, sizeof buf, "THE DIR SIGNAL DOES NOT REACH THE DRIVER: check %s, its two solder joints, and for a solder bridge to a neighbouring pin.", dirW); return buf; }
  if (m.cntRead && m.d1 == 0 && m.d2 == 0) { *code = "STEP NOT ARRIVING";
    snprintf(buf, sizeof buf, "STEP PULSES DO NOT REACH THE DRIVER: check %s, its two solder joints, and for a solder bridge to a neighbouring pin.", stepW); return buf; }
  if (m.cntRead && m.d1 != 0 && m.d1 == m.d2) { *code = "DIR NOT TAKEN";
    snprintf(buf, sizeof buf, "THE DRIVER STEPS THE SAME WAY BOTH TIMES: it does not take the DIR signal. Check %s and its joint at the driver.", dirW); return buf; }
  if (m.cntRead && !((m.d1 == expect || m.d1 == -expect) && m.d2 == -m.d1)) { *code = "STEPS IRREGULAR";
    snprintf(buf, sizeof buf, "THE DRIVER COUNTS THE STEPS WRONGLY (%+d and %+d instead of %d one way and %d back): a loose contact on %s or %s, or interference.", m.d1, m.d2, expect, expect, stepW, dirW); return buf; }
  const char *swapAdv = isE4() ? "with the 12 V off, swap the two motors' plugs between the sockets and check again: if the fault stays on this socket, it is the board's driver"
                               : "swap the two driver modules if they plug in; if the fault moves with the module, it is the driver";
  if (m.s2g || m.s2v) { *code = "SHORT";
    snprintf(buf, sizeof buf, "SHORT CIRCUIT on a coil: bare wires touching, or the driver damaged. Switch off the 12 V. Then %s.", swapAdv); return buf; }
  if ((m.gsDuring | m.gstat1) & 4) { *code = "LOW VOLTAGE"; return "THE DRIVER SAW LOW VOLTAGE while stepping: a weak 12 V or ground joint at that driver (or a supply too weak)."; }
  if (m.gs1Read && (m.gstat1 & 2)) { *code = "DRIVER ERROR"; return "THE DRIVER SHUT ITS OUTPUTS OFF while stepping (overheat or short)."; }
  if (!m.cntRead) { *code = "not measured"; return "the driver's step counter could not be read. Run the check again."; }
  if (m.psN < 5) { *code = "current not measured"; return "step and direction signals were received correctly in this test; the current could not be measured. Run the check again."; }
  if (m.psMax >= 250) { *code = "NO CURRENT";
    snprintf(buf, sizeof buf, "CURRENT IS NOT GETTING THROUGH: the driver is at full push. A coil not connected or a bad contact (driver pin, socket joint, plug or wire), or this driver's output stage: %s.", swapAdv); return buf; }
  if (ref && m.psMove >= 1.6f * ref->psMove && m.psMove >= 180) { *code = "COIL NOT CONNECTED";
    snprintf(buf, sizeof buf, "CURRENT IS NOT GETTING THROUGH: its driver pushes far harder than pan's for the same current. A coil not connected or a bad contact (driver pin, socket joint, plug or wire), or this driver's output stage: %s.", swapAdv); return buf; }
  if (ref && m.psMove > 1.3f * ref->psMove + 10) { *code = "PUSHES HARDER";
    return "step and direction signals were received correctly, but the driver pushes harder than pan's: not clearly a missing coil. Check the plug and the joints, then run the check again."; }
  *code = "signals OK";
  snprintf(buf, sizeof buf, "step and direction signals were received correctly in this test and current gets into the motor%s. If a motor on this socket still only shudders (even with nothing attached) while it turns on the other socket: check that the four wires at this socket are in the same order as at the other one, then the driver's outputs: swap the two driver modules if they plug in, or reflow the four joints from the driver to this socket.",
           ref ? " (push like pan's)" : isTilt ? " (not compared: pan did not check out)" : "");
  return buf;
}
void wiringCheck() {
  WireM mp, mt;
  WireM::measure(pan, tilt, PAN_DIR, TILT_DIR, mp);
  if (mp.cut) mt.found = tilt.found, mt.cut = true;           // interrupted: tilt is not moved either
  else WireM::measure(tilt, pan, TILT_DIR, PAN_DIR, mt);
  String out = "Wiring check (each motor stepped about 1 degree out and back, slowly; each driver reports what it received):\n";
  const char *cp, *ct;
  const char *vp = WireM::verdict(pan, mp, nullptr, &cp);
  out += WireM::line(pan, mp, vp);
  const bool panOk = strcmp(cp, "signals OK") == 0 && mp.psN >= 5 && mp.psMax < 250;
  out += WireM::line(tilt, mt, WireM::verdict(tilt, mt, panOk ? &mp : nullptr, &ct));
  ev("wiring check: pan %s, tilt %s", cp, ct);
  uint32_t u = millis() / 1000; char h[48]; snprintf(h, sizeof h, "[at %lu:%02lu:%02lu since power-up] ", (unsigned long)(u / 3600), (unsigned long)(u / 60 % 60), (unsigned long)(u % 60));
  wireResult = String(h) + out;
}
// Why a check cannot start now ("" it can).
const char *wireRefusal() {
  if (!motorsOn) return "Not checked: the motors are off. Switch them on first.";
  if (headMoving() || pan.going || tilt.going) return "Not checked: the head is moving. Let it stand still first.";
  if (pan.webCmd != 0 || tilt.webCmd != 0 || pan.viscaCmd != 0 || tilt.viscaCmd != 0) return "Not checked: someone is driving the head (stick or OBS). Let go first.";
  if (trackingOn && (obsUp || (viscaLastMs != 0 && millis() - viscaLastMs < 3000))) return "Not checked: tracking is on and OBS is connected, so the camera may be on air. Block tracking first (CW/CCW switch).";
  return "";
}
// In its own task, so the page and the head's other work carry on while it steps the motors (about 7 s).
void wireTask(void *) { wiringCheck(); wireBusy = false; vTaskDelete(nullptr); }

// Runs 100 times a second. Eases each axis toward the speed that was asked for and never passes a limit.
void motionTick(float dt) {
  uint32_t now = millis();
  // Which stick drives: the page when it is being pushed, otherwise the joystick box. A stick that has gone quiet
  // (page closed, box out of range) counts as let go.
  {
    bool alive[2] = {stickMs[0] != 0 && now - stickMs[0] < DEADMAN_MS, stickMs[1] != 0 && now - stickMs[1] < DEADMAN_MS};
    int who = (alive[0] && (stickCmd[0][0] != 0 || stickCmd[0][1] != 0)) ? 0 : (alive[1] ? 1 : -1);
    pan.webCmd = who < 0 ? 0 : stickCmd[who][0]; tilt.webCmd = who < 0 ? 0 : stickCmd[who][1];
    if (pan.webCmd != 0 || tilt.webCmd != 0) stickFromBox = who == 1;
  }
  bool manual = (int32_t)(manualUntil - now) > 0;
  if ((pan.viscaCmd != 0 || tilt.viscaCmd != 0) && now - viscaLastMs > VISCA_DEADMAN_MS) pan.viscaCmd = tilt.viscaCmd = 0;
  if ((pan.viscaCmd != 0 || tilt.viscaCmd != 0) && (pan.v2 || tilt.v2) && now - viscaLastMs > V2_DEADMAN_MS) { pan.viscaCmd = tilt.viscaCmd = 0; v2Deadman++; ev("protocol 2: no command for 0.6 s, easing to a stop"); }
  if ((pan.viscaCmd != 0 || tilt.viscaCmd != 0) && viscaFine && now - viscaLastMs > FINE_DEADMAN_MS) { pan.viscaCmd = tilt.viscaCmd = 0; fineDeadman++; ev("exact speeds: no command for 1.5 s, easing to a stop"); }
  for (Axis *xp : AX) {
    Axis &x = *xp;
    const int ai = xp == &tilt ? 1 : 0;
    if (!x.st) { whyCode[ai] = WHY_NO_MOTOR; continue; }
    float want = (manual || !trackingOn) ? x.webCmd : (x.webCmd != 0 ? x.webCmd : x.viscaCmd);
    tWant[ai] = want;
    if (!motorsOn) { if (want != 0) whyCode[ai] = WHY_MOTORS_OFF; else whyCode[ai] = WHY_IDLE; want = 0; }
    if (want != 0) x.trk = (x.webCmd == 0);                              // who started this move: tracking or the joystick
    if (x.going) {
      if (want != 0) { x.going = false; x.v = x.st->getCurrentSpeedInMilliHz() / 1000.0f; x.a = 0; }   // joystick takes over mid-move
      else { if (!x.st->isRunning()) { x.going = false; x.v = x.a = 0; } else lastMoveMs = now; whyCode[ai] = WHY_PRESET; continue; }
    }
    float cap = capSps(x);
    float target = constrain(want * sgn(x), -cap, cap);                    // motor direction
    tTarget[ai] = target; int why = motorsOn || tWant[ai] == 0 ? (target != 0 ? WHY_EASING : WHY_IDLE) : WHY_MOTORS_OFF;
    float vBefore = x.v;
    if (x.trk && x.v2 && x.gear > 0) {
      // Protocol 2 tracking: one jerk-limited S-curve with the tracker's limits (x70_motion_profile.h, the same code the
      // tracker runs to know where the head will be). No second easing on top of the tracker's own.
      const float k = x.gear * STEPS_PER_TURN / 360.0f;                                         // motor steps per camera degree
      x70::profile_limits L{trkAcc * k, trkDec * k, trkJerk * k};
      x70::profile_state ps; ps.v = x.v; ps.a = x.a;
      x70::profile_step(ps, target, L, dt);
      x.v = ps.v; x.a = ps.a;
    } else if (!x.trk && x.gear > 0) {
      // Joystick moves (x70_joystick_feel.h): the same critically damped follow, with its jerk limited too and its
      // limits in picture widths, so the speed always builds up and dies away in a soft S, however hard the stick is
      // thrown over or let go, or the stick goes quiet (deadman). Gears not known: the older easing below, as before.
      const float width = joyWidthDeg() * stepsPerDeg(x);                                       // steps/s for one picture width a second
      x70joy::follow(x.v, x.a, target, x70joy::make_limits(x70joy::top_widths(joyScale) * width, width, ramp), dt);
    } else {
      // critically damped follow: eases in and eases out, and copes with a target that keeps changing (face tracking)
      float w = 4.74f / (x.trk ? trackRamp : ramp);                                              // reaches 95 % of the new speed in 'ramp' seconds
      float acc = w * w * (target - x.v) - 2.0f * w * x.a;
      x.a += acc * dt;
      if (!x.trk) {
        // Joystick moves: however hard the stick is thrown over, the speed builds up no faster than this, so a big
        // move starts as gently as a small one. Stopping may be twice as quick, so letting go still stops promptly.
        float aUp = maxSps() * joyScale / fmaxf(0.3f, ramp * 2.0f);
        bool speedingUp = fabsf(target) > fabsf(x.v) && target * x.v >= 0;
        float lim = speedingUp ? aUp : aUp * 2.0f;
        x.a = constrain(x.a, -lim, lim);
      }
      x.v += x.a * dt;
    }
    // limits: the closer to the end, the slower it may go toward it
    long pos = x.st->getCurrentPosition();
    float brake = maxSps() / STOP_TIME;
    if (x.v > 0 && x.hasHi && x.hasLo) { float d = (float)(x.hi - pos) - 3.0f * MICROSTEPS; float lim = d > 0 ? sqrtf(2.0f * brake * d) : 0; if (x.v > lim) { x.v = lim; if (x.a > 0) x.a = 0; if (lim == 0 && target > 0) why = WHY_LIMIT_HI; } }
    if (x.v < 0 && x.hasLo && x.hasHi) { float d = (float)(pos - x.lo) - 3.0f * MICROSTEPS; float lim = d > 0 ? sqrtf(2.0f * brake * d) : 0; if (-x.v > lim) { x.v = -lim; if (x.a < 0) x.a = 0; if (lim == 0 && target < 0) why = WHY_LIMIT_LO; } }
    float s = fabsf(x.v);
    if (s >= 1.0f && why == WHY_EASING) why = WHY_MOVING;
    whyCode[ai] = why;
    // A command that is refused for a second goes into the event log once, with the numbers.
    if (tWant[ai] != 0 && (why == WHY_LIMIT_HI || why == WHY_LIMIT_LO || why == WHY_MOTORS_OFF)) {
      if (tBlockedSince[ai] == 0) tBlockedSince[ai] = now | 1;
      else if (tBlockedSince[ai] != 2 && now - tBlockedSince[ai] > 1000) { tBlockedSince[ai] = 2; ev("%s %s REFUSED: %s pos %ld lo %ld%c hi %ld%c", x.name, tWant[ai] > 0 ? "+" : "-", why == WHY_MOTORS_OFF ? "motors off" : why == WHY_LIMIT_HI ? "motor hi limit" : "motor lo limit", pos, x.lo, x.hasLo ? '*' : ' ', x.hi, x.hasHi ? '*' : ' '); }
    } else tBlockedSince[ai] = 0;
    // FastAccelStepper plans each step at the speed it has when the step is queued, and a planned step cannot be
    // shortened. Started at a crawl (the first ticks of a soft start ask for 1 to 16 steps/s), the motor made one step
    // and then stood for up to 0.9 s while the plan's speed climbed, lagged behind the plan for the rest of the move,
    // and when the stick was let go sped up to catch up before braking hard: the delay at the start of a move and the
    // back-and-forth at its end (17 Dec, on the E4's pan; shown on FastAccelStepper 2.0.1's own ramp code). So the motor
    // starts once the plan asks for a full step a second (a creep slower than that starts at its own speed at once),
    // and after the stick is let go it stops outright below a full step a second instead of crawling to a stop.
    const float V_START = (float)MICROSTEPS;                                  // one full step a second
    if (!x.st->isRunning() && target != 0 && fabsf(target) < V_START && x.v * target >= 0 && fabsf(x.v) < fabsf(target)) {
      x.v = target; x.a = 0; s = fabsf(x.v);                                 // a gentle creep starts at its own speed (too slow to jolt)
    }
    const bool creep = target != 0 && fabsf(target) < V_START && x.v * target > 0 && fabsf(x.v) >= 0.999f * fabsf(target);
    if (!x.st->isRunning() && s >= 1.0f && s < V_START && !creep) {
      if (target == 0) { x.v = x.a = 0; }                                    // nothing asked any more: stay at rest
    } else if (target == 0 && s < V_START) {
      x.v = x.a = 0;
      if (x.st->isRunning()) { x.st->setAcceleration((int32_t)brake); x.st->applySpeedAcceleration(); x.st->stopMove(); }
    } else if (s < 1.0f) {
      if (target == 0) { x.v = x.a = 0; }
      if (x.st->isRunning()) { x.st->setAcceleration((int32_t)brake); x.st->applySpeedAcceleration(); x.st->stopMove(); }
    } else {
      x.st->setAcceleration((int32_t)(fabsf(x.v - vBefore) / dt * 1.5f) + 300 * (MICROSTEPS / 16));   // glide to this tick's speed, no stair-steps
      x.st->setLinearAcceleration(0);
      if (x.st->setSpeedInMilliHz((uint32_t)(s * 1000.0f)) == 0) { if (x.v > 0) x.st->runForward(); else x.st->runBackward(); }
      lastMoveMs = now;
    }
  }
  // remember where the head is once it has stood still for 2 s (software position memory)
  if (now - lastMoveMs > 2000) for (Axis *x : AX) if (x->st) {
    long p = x->st->getCurrentPosition();
    if (p != x->saved) { x->saved = p; prefs.putLong(k(*x, "pos").c_str(), p); }
  }
}

// ---------------- VISCA ----------------
float viscaSpeed(int s, int top) {             // speed 1..top -> steps/s, fine at the bottom, fast at the top
  s = constrain(s, 1, top);
  float hi = maxSps(), lo = hi / 300.0f;
  return lo * powf(hi / lo, (float)(s - 1) / (float)(top - 1));
}
// VISCA speed number -> motor steps/s. With the gear ratio known the head moves at the Sony table speed times the
// tracking scale, so tracker settings mean the same here as on a real PTZ camera. Without it, the old uncalibrated curve.
float viscaSps(const Axis &x, int s, bool isTilt) {
  if (x.gear <= 0) return viscaSpeed(s, isTilt ? 0x14 : 0x18);
  float dps = (isTilt ? SONY_TILT[constrain(s, 1, 18)] : SONY_PAN[constrain(s, 1, 24)]) * trackScale;
  return dps / 360.0f * x.gear * STEPS_PER_TURN;
}
// Exact speed from the tracker (command 06 7E): u is in the same unit as the Sony speed table (degrees a second on a
// Sony camera), but any value, not just the 24 table entries. Between entries the old command could only jump -
// by a quarter of the speed per step on a head without gear ratios - and the camera hunted between two speeds.
float fineSps(const Axis &x, float u, bool isTilt) {
  float a = fabsf(u);
  if (a < 0.04f) return 0;
  if (x.gear > 0) return a * trackScale / 360.0f * x.gear * STEPS_PER_TURN;
  const float *T = isTilt ? SONY_TILT : SONY_PAN; int top = isTilt ? 18 : 24;
  if (a <= T[1]) return viscaSpeed(1, isTilt ? 0x14 : 0x18) * a / T[1];
  int k = 1; while (k < top && T[k + 1] <= a) k++;
  float L = k >= top ? (float)top : k + (a - T[k]) / (T[k + 1] - T[k]);          // the table entry it falls at, with its fraction
  float hi = maxSps(), lo = hi / 300.0f; int tp = isTilt ? 0x14 : 0x18;
  return lo * powf(hi / lo, (L - 1.0f) / (float)(tp - 1));
}
int viscaPos(const Axis &x) {                  // Sony units: about 0.075 degree each
  if (!x.st) return 0;
  long p = (long)(x.st->getCurrentPosition() * sgn(x));
  return x.gear > 0 ? (int)lroundf(stepsToDeg(x, p) / 0.075f) : (int)(p / 16);
}
long viscaToSteps(const Axis &x, int units) { return (long)lroundf(units * 0.075f / 360.0f * x.gear * STEPS_PER_TURN * sgn(x)); }
int nib4(const uint8_t *p) { return (int16_t)(((p[0] & 15) << 12) | ((p[1] & 15) << 8) | ((p[2] & 15) << 4) | (p[3] & 15)); }

// Protocol 2 speeds: pppp tttt, signed 16 bits each (4 half-bytes), hundredths of a degree per second of the camera,
// + = right / up. Taken through the S-curve profile in motionTick.
void v2Speeds(const uint8_t *q) {
  int16_t pv = (int16_t)(uint16_t)((q[0] & 15) << 12 | (q[1] & 15) << 8 | (q[2] & 15) << 4 | (q[3] & 15));
  int16_t tv = (int16_t)(uint16_t)((q[4] & 15) << 12 | (q[5] & 15) << 8 | (q[6] & 15) << 4 | (q[7] & 15));
  viscaLastMs = millis(); viscaDrove = true; v2Count++; viscaFine = false;
  if (v2PrevMs != 0 && viscaLastMs - v2PrevMs < 5000 && viscaLastMs - v2PrevMs > v2GapMax) v2GapMax = viscaLastMs - v2PrevMs;   // longer = not driving
  v2PrevMs = viscaLastMs;
  const float kp = pan.gear > 0 ? pan.gear * STEPS_PER_TURN / 360.0f : 0, kt = tilt.gear > 0 ? tilt.gear * STEPS_PER_TURN / 360.0f : 0;
  pan.viscaCmd = pv * 0.01f * kp;                                           // gears not known yet: 0, the tracker sees the flag
  tilt.viscaCmd = tv * 0.01f * kt;
  pan.v2 = tilt.v2 = true;
  if (pv != 0 || tv != 0) lastInputMs = millis();
  if (!trackingOn) pan.viscaCmd = tilt.viscaCmd = 0;
}

// Handles one VISCA packet (ends with FF). Writes the reply into out, returns its length.
int viscaHandle(const uint8_t *p, int n, uint8_t *out) {
  static const uint8_t done[] = {0x90, 0x41, 0xFF, 0x90, 0x51, 0xFF};      // ACK + completed
  if (n < 3 || p[n - 1] != 0xFF) return 0;
  if (p[1] == 0x09) {                                                       // inquiries
    if (n >= 5 && p[2] == 0x06 && p[3] == 0x12) {
      int a = viscaPos(pan), b = viscaPos(tilt);
      uint8_t r[] = {0x90, 0x50, (uint8_t)((a >> 12) & 15), (uint8_t)((a >> 8) & 15), (uint8_t)((a >> 4) & 15), (uint8_t)(a & 15),
                     (uint8_t)((b >> 12) & 15), (uint8_t)((b >> 8) & 15), (uint8_t)((b >> 4) & 15), (uint8_t)(b & 15), 0xFF};
      memcpy(out, r, sizeof r); return sizeof r;
    }
    // X70 head only: is each axis doing what the tracker asks? 8x 09 7E 01 FF -> 90 50 0p 0t FF, per axis:
    // 0 = obeys, 1 = tracking blocked (joystick box switch or page), 2 = joystick in hand, 3 = at a limit,
    // 4 = motors off or no motor, 5 = going to a preset. The tracker pauses its learning while it is not obeyed.
    if (n >= 5 && p[2] == 0x7E && p[3] == 0x01) {
      uint32_t now = millis();
      uint8_t st[2];
      for (int ai = 0; ai < 2; ai++) {
        const Axis &x = ai ? tilt : pan;
        int w = whyCode[ai];
        st[ai] = (!x.st || !motorsOn) ? 4 : !trackingOn ? 1 : (int32_t)(manualUntil - now) > 0 ? 2
               : (w == WHY_LIMIT_HI || w == WHY_LIMIT_LO) ? 3 : w == WHY_PRESET ? 5 : 0;
      }
      uint8_t r[] = {0x90, 0x50, st[0], st[1], 0xFF}; memcpy(out, r, sizeof r); return sizeof r;
    }
    // Protocol version (X70 head only): 8x 09 7E 00 FF -> 90 50 0v FF. 2 = degrees per second, S-curve, angle report.
    if (n >= 5 && p[2] == 0x7E && p[3] == 0x00) { const uint8_t r[] = {0x90, 0x50, 0x02, 0xFF}; memcpy(out, r, sizeof r); return sizeof r; }
    // Angle report (protocol 2): 8x 09 7E 02 FF -> 90 50, pan and tilt angle (signed 32 bits, thousandths of a degree,
    // 8 half-bytes each; + = right / up), pan and tilt speed (signed 16 bits, hundredths of a degree per second, 4 half-
    // bytes each), the two "do you obey" states (as 7E 01), the head's millisecond clock (8 half-bytes) and flags
    // (1 = pan gears known, 2 = tilt gears known, 4 = tracking allowed, 8 = motors on), FF.
    // Set the speeds and report in one exchange (protocol 2, what the tracker sends 30-40 times a second):
    // 8x 09 7E 03 pppp tttt FF -> as 8x 01 06 7F pppp tttt FF, then the reply of 8x 09 7E 02.
    if (n >= 13 && p[2] == 0x7E && p[3] == 0x03) { v2Speeds(p + 4); }
    if (n >= 5 && p[2] == 0x7E && (p[3] == 0x02 || (p[3] == 0x03 && n >= 13))) {
      uint32_t now = millis();
      int i = 0; v2Reports++;
      auto put = [&](uint32_t v, int halves) { for (int s = 4 * (halves - 1); s >= 0; s -= 4) out[i++] = (uint8_t)((v >> s) & 15); };
      out[i++] = 0x90; out[i++] = 0x50;
      int32_t a[2]; int16_t v[2]; uint8_t st[2];
      for (int ai = 0; ai < 2; ai++) {
        const Axis &x = ai ? tilt : pan;
        const long pos = x.st ? (long)(x.st->getCurrentPosition() * sgn(x)) : 0;
        a[ai] = (int32_t)lroundf(stepsToDeg(x, pos) * 1000.0f);
        const float k = x.gear > 0 ? x.gear * STEPS_PER_TURN / 360.0f : 0;
        v[ai] = (int16_t)constrain(lroundf(k > 0 ? x.v * sgn(x) / k * 100.0f : 0.0f), -32000L, 32000L);
        int w = whyCode[ai];
        st[ai] = (!x.st || !motorsOn) ? 4 : !trackingOn ? 1 : (int32_t)(manualUntil - now) > 0 ? 2
               : (w == WHY_LIMIT_HI || w == WHY_LIMIT_LO) ? 3 : w == WHY_PRESET ? 5 : 0;
      }
      put((uint32_t)a[0], 8); put((uint32_t)a[1], 8);
      put((uint16_t)v[0], 4); put((uint16_t)v[1], 4);
      out[i++] = st[0]; out[i++] = st[1];
      put(now, 8);
      out[i++] = (uint8_t)((pan.gear > 0 ? 1 : 0) | (tilt.gear > 0 ? 2 : 0) | (trackingOn ? 4 : 0) | (motorsOn ? 8 : 0));
      out[i++] = 0xFF;
      return i;
    }
    if (n >= 5 && p[2] == 0x04 && p[3] == 0x47) { const uint8_t r[] = {0x90, 0x50, 0, 0, 0, 0, 0xFF}; memcpy(out, r, sizeof r); return sizeof r; }   // zoom position
    if (n >= 5 && p[2] == 0x04 && p[3] == 0x00) { const uint8_t r[] = {0x90, 0x50, 0x02, 0xFF}; memcpy(out, r, sizeof r); return sizeof r; }         // power: on
    if (n >= 5 && p[2] == 0x00 && p[3] == 0x02) { const uint8_t r[] = {0x90, 0x50, 0x00, 0x01, 0x58, 0x70, 0x02, 0x00, 0x02, 0xFF};   /* model 5870 = X70 head that takes exact speeds (06 7E) */ memcpy(out, r, sizeof r); return sizeof r; }
    const uint8_t r[] = {0x90, 0x60, 0x02, 0xFF}; memcpy(out, r, sizeof r); return sizeof r;                                                       // not supported
  }
  if (p[1] == 0x01) {                                                       // commands
    if (n >= 13 && p[2] == 0x06 && p[3] == 0x7F) {                          // protocol 2: degrees per second (X70 head only)
      v2Speeds(p + 4);
    } else if (n >= 17 && p[2] == 0x7E && p[3] == 0x03) {                   // protocol 2: the tracking profile's limits
      // 8x 01 7E 03 aaaa dddd jjjj FF: acceleration and braking in tenths of a degree/s^2, jerk in degrees/s^3.
      const float a = nib4(p + 4) * 0.1f, d = nib4(p + 8) * 0.1f, j = (float)(uint16_t)nib4(p + 12);
      trkAcc = constrain(a, 0.5f, 200.0f); trkDec = constrain(d, 0.5f, 300.0f); trkJerk = constrain(j, 5.0f, 3000.0f);
    } else if (n >= 24 && p[2] == 0x7E && p[3] == 0x04) {                   // protocol 2: what the tracker is doing
      static const uint8_t len[10] = {2, 1, 1, 2, 2, 2, 1, 3, 3, 2};          // half-bytes of each field
      int k = 4;
      for (int f = 0; f < 10; f++) { uint16_t v = 0; for (int h = 0; h < len[f]; h++) v = (uint16_t)(v << 4 | (p[k++] & 15)); trkStat[f] = v; }
      trkStatMs = millis(); trkStatCount++;
    } else if (n >= 13 && p[2] == 0x06 && p[3] == 0x7E) {                   // pan/tilt drive with exact speeds (X70 head only)
      int16_t pv = (int16_t)(uint16_t)((p[4] & 15) << 12 | (p[5] & 15) << 8 | (p[6] & 15) << 4 | (p[7] & 15));
      int16_t tv = (int16_t)(uint16_t)((p[8] & 15) << 12 | (p[9] & 15) << 8 | (p[10] & 15) << 4 | (p[11] & 15));
      float ps = fineSps(pan, pv * 0.01f, false), ts = fineSps(tilt, tv * 0.01f, true);
      viscaLastMs = millis(); viscaDrove = true;
      pan.v2 = tilt.v2 = false; viscaFine = true;
      pan.viscaCmd  = pv < 0 ? -ps : ps;                                     // + = right
      tilt.viscaCmd = tv < 0 ? ts : -ts;                                     // + = down, as in the standard command
      if (ps != 0 || ts != 0) lastInputMs = millis();
      if (!trackingOn) pan.viscaCmd = tilt.viscaCmd = 0;
    } else if (n >= 9 && p[2] == 0x06 && p[3] == 0x01) {                    // pan/tilt drive
      float ps = viscaSps(pan, p[4], false), ts = viscaSps(tilt, p[5], true);
      viscaLastMs = millis(); viscaDrove = true;
      pan.v2 = tilt.v2 = false; viscaFine = false;
      pan.viscaCmd  = p[6] == 0x01 ? -ps : (p[6] == 0x02 ? ps : 0);         // 01 left, 02 right
      if (p[6] != 0x03 || p[7] != 0x03) lastInputMs = millis();
      tilt.viscaCmd = p[7] == 0x01 ? ts : (p[7] == 0x02 ? -ts : 0);         // 01 up, 02 down
      if (!trackingOn) pan.viscaCmd = tilt.viscaCmd = 0;                    // blocked: the command is thrown away here
    } else if (n >= 15 && p[2] == 0x06 && (p[3] == 0x02 || p[3] == 0x03)) { // absolute / relative position
      if (trackingOn && pan.gear > 0 && tilt.gear > 0 && pan.st && tilt.st) {
        long a = viscaToSteps(pan, nib4(p + 6)), b = viscaToSteps(tilt, nib4(p + 10));
        if (p[3] == 0x03) { a += pan.st->getCurrentPosition(); b += tilt.st->getCurrentPosition(); }
        gotoPos(a, b);
      }
    } else if (n >= 5 && p[2] == 0x06 && p[3] == 0x04) {                    // home
      gotoPos(0, 0);
    } else if (n >= 7 && p[2] == 0x04 && p[3] == 0x3F && p[5] < NPRESET) {  // presets
      int i = p[5];
      if (p[4] == 0x01 && pan.st && tilt.st) { presetSet[i] = true; presetPos[i][0] = pan.st->getCurrentPosition(); presetPos[i][1] = tilt.st->getCurrentPosition(); savePreset(i); }
      else if (p[4] == 0x02 && presetSet[i]) gotoPos(presetPos[i][0], presetPos[i][1]);
      else if (p[4] == 0x00) { presetSet[i] = false; savePreset(i); }
    }                                                                       // anything else (zoom, focus...): accepted, nothing to do yet
    memcpy(out, done, sizeof done); return sizeof done;
  }
  const uint8_t r[] = {0x90, 0x50, 0xFF}; memcpy(out, r, sizeof r); return sizeof r;   // address set / IF_clear
}

// The tracker's TCP connection went away or came anew: stop, unless its speeds are coming in over UDP (its second line)
// at this moment. Braking for the few hundredths until the next one is a jerk in the picture. Should they stop as well,
// the motors ease out by themselves (V2_DEADMAN_MS and the others).
void viscaLinkGone() {
  if (viscaUdpMs != 0 && millis() - viscaUdpMs < 250) return;
  pan.viscaCmd = tilt.viscaCmd = 0;
}

void viscaPoll() {
  static uint8_t buf[32]; static int len = 0;
  uint8_t out[48];
  // TCP (Face Tracker PTZ "VISCA over TCP")
  if (obsUp && (!viscaClient || !viscaClient.connected())) {
    obsUp = false; viscaClient.stop(); viscaLinkGone(); len = 0; ev("OBS disconnected (it reconnects when replies are late)");     // tracker went away: stop
  }
  // A new connection always takes over. OBS opens one only when its old one has stopped answering; after a Wi-Fi
  // drop the head may never hear that the old one closed, and then waited on it for ever while OBS knocked in vain
  // ("No camera connection" until the head was switched off and on).
  if (viscaTcp.hasClient()) {
    WiFiClient c = viscaTcp.accept();
    if (c) {
      if (viscaClient && viscaClient.connected()) { obsReplaced++; ev("OBS connected again: the earlier connection was dead, closed"); }
      viscaClient.stop(); viscaLinkGone();
      obsUp = true; viscaClient = c; viscaClient.setNoDelay(true); len = 0; ev("OBS connected from %s", c.remoteIP().toString().c_str());
    }
  }
  if (viscaClient && viscaClient.connected()) {
    int guard = 64;
    while (viscaClient.available() && guard--) {
      uint8_t b = viscaClient.read();
      if (len < (int)sizeof buf) buf[len++] = b; else len = 0;
      if (b == 0xFF) {
        int r = viscaHandle(buf, len, out); len = 0;
        // The reply must never make the head wait. A normal write waits up to ten seconds when the other end has
        // stopped listening (OBS busy or reconnecting, a Wi-Fi hiccup), and the motors waited with it. This send
        // returns at once; a connection that takes no replies for two seconds is closed so that OBS starts afresh.
        static uint32_t stuckSince = 0;
        if (r) {
          int n = lwip_send(viscaClient.fd(), out, r, MSG_DONTWAIT);
          if (n == r) stuckSince = 0;
          else {
            obsDropped++;
            if (stuckSince == 0) stuckSince = millis() | 1;
            else if (millis() - stuckSince > 2000) { stuckSince = 0; obsKicked++; obsUp = false; viscaClient.stop(); viscaLinkGone(); ev("OBS connection stuck (takes no replies): closed"); break; }
          }
        }
      }
    }
  }
  // UDP (PTZ Controls "VISCA over IP", Sony style: 8-byte header, then the VISCA packet)
  // Several a turn: what queued up during a Wi-Fi hiccup is through at once, and the newest speed counts.
  for (int guard = 0; guard < 8; guard++) {
    int sz = viscaUdp.parsePacket();
    if (sz <= 0) break;
    uint8_t pk[40]; int got = viscaUdp.read(pk, sizeof pk);
    // What is left of a packet has to go: while one lies there unread, parsePacket() never gives the next one, and a
    // single stray packet (too short, too long) closed this line until the head was restarted.
    viscaUdp.clear();
    if (sz >= 9 && sz <= 40 && got >= 9) {
      uint8_t rp[64]; int r = 0; uint16_t type = (pk[0] << 8) | pk[1];
      memcpy(rp, pk, 8);
      if (type == 0x0200) { rp[0] = 0x02; rp[1] = 0x01; rp[8] = 0x01; r = 1; }             // reset sequence number
      else { rp[0] = 0x01; rp[1] = 0x11; viscaDrove = false; r = viscaHandle(pk + 8, got - 8, rp + 8); if (viscaDrove) viscaUdpMs = millis(); }
      for (int i = 0, start = 0; i < r; i++) if (rp[8 + i] == 0xFF || type == 0x0200) {     // one datagram per reply (ACK, then completed)
        uint8_t one[64]; int m = i - start + 1;
        memcpy(one, rp, 8); memcpy(one + 8, rp + 8 + start, m); one[2] = 0; one[3] = (uint8_t)m;
        viscaUdp.beginPacket(viscaUdp.remoteIP(), viscaUdp.remotePort()); viscaUdp.write(one, 8 + m); viscaUdp.endPacket();
        start = i + 1;
      }
    }
  }
}

// ---------------- updates from GitHub ----------------
bool headMoving() { for (Axis *x : AX) if (x->st && x->st->isRunning()) return true; return false; }

// The check runs in the background so the page and the motors never wait for GitHub.
volatile int chkState = 0;                     // 0 idle, 1 asking GitHub, 2 answer ready
int chkBuild = -1; char chkErr[120] = ""; bool chkAuto = false;
void checkTask(void *) {
  chkErr[0] = 0; chkBuild = -1;
  for (int source = 0; source < 2 && chkBuild < 0; source++) {
    WiFiClientSecure c; c.setInsecure();
    HTTPClient h; h.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS); h.setConnectTimeout(8000); h.setTimeout(8000);
    String url = source == 0 ? String(FW_SITE) + "version.txt?t=" + String(esp_random()) : String(FW_BASE) + "version.txt";
    if (h.begin(c, url)) {
      int code = h.GET();
      if (code == 200) { int b = h.getString().toInt(); if (b > 0) { chkBuild = b; chkErr[0] = 0; } }
      if (chkBuild < 0) { char tls[60] = ""; c.lastError(tls, sizeof tls); snprintf(chkErr, sizeof chkErr, "Could not reach GitHub (%s%s%s)", code > 0 ? String(code).c_str() : HTTPClient::errorToString(code).c_str(), tls[0] ? " / " : "", tls); }
      h.end();
    } else snprintf(chkErr, sizeof chkErr, "Could not reach GitHub");
  }
  for (char *q = chkErr; *q; q++) if (*q == '"') *q = '\'';
  chkState = 2;
  vTaskDelete(NULL);
}
void startCheck(bool automatic) {
  if (chkState != 0) return;
  chkAuto = automatic; chkState = 1;
  if (xTaskCreate(checkTask, "check", 12288, NULL, 1, NULL) != pdPASS) { chkState = 0; fwMsg = "Could not check: the head is out of memory. Unplug its power for 5 seconds."; }
}
void sendText(IPAddress to, const char *msg, int port) { WiFiUDP u; u.beginPacket(to, port); u.write((const uint8_t *)msg, strlen(msg)); u.endPacket(); }
void tellJoystick(const char *msg);
void broadcastText(const char *msg, int port) {
  IPAddress ip = WiFi.getMode() == WIFI_AP ? WiFi.softAPIP() : WiFi.localIP(), bc = ip; bc[3] = 255;
  WiFiUDP u; u.beginPacket(bc, port); u.write((const uint8_t *)msg, strlen(msg)); u.endPacket();
}
// Updates install in a clean restart: the head comes back up with only Wi-Fi and its page running,
// so the download has the whole memory and network to itself, and the page can show live progress.
void requestUpdateRestart() {
  otaKeep("an update starts");                 // a restart on trial would undo this build instead. (Never once the new
                                               // build is written: keeping then would keep that one, untried.)
  for (Axis *x : AX) if (x->st) { long p = x->st->getCurrentPosition(); if (p != x->saved) { x->saved = p; prefs.putLong(k(*x, "pos").c_str(), p); } }
  prefs.putBool("upd", true);
  delay(400);
  ESP.restart();
}
void updateTask(void *) {
  delay(1500);
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(false);
  httpUpdate.onProgress([](int cur, int total) { updStage = 2; updPct = total > 0 ? (int)(100LL * cur / total) : 0; });
  String err;
  for (int attempt = 1; attempt <= 5; attempt++) {
    updTry = attempt; updStage = 1; updPct = 0;
    WiFiClientSecure c; c.setInsecure();
    String url = (attempt % 2) ? String(FW_SITE) + FW_FILE + "?t=" + String(esp_random()) : String(FW_BASE) + FW_FILE;   // installer site first, release link as the fallback
    t_httpUpdate_return r = httpUpdate.update(c, url);
    if (r == HTTP_UPDATE_OK) { updPct = 100; updStage = 3; prefs.putBool("boxupd", true); delay(2500); ESP.restart(); }   // the box follows
    char tls[80] = ""; int te = c.lastError(tls, sizeof tls);       // the exact reason the secure connection gave, for diagnosis
    err = httpUpdate.getLastErrorString(); if (te) { err += " / "; err += tls; }
    err.replace("\"", "'");
    Serial.printf("Update try %d failed: %s\n", attempt, err.c_str());
    delay(4000);
  }
  updStage = 4;
  prefs.putString("updmsg", "Update failed after 5 tries: " + err + " (free memory " + String(ESP.getFreeHeap() / 1024) + " KB)");
  delay(4000);
  ESP.restart();                                 // back to normal running on the build it already has
}
void tellJoystick(const char *msg) {          // straight to the box if its address is known, and to everyone as a fallback
  if (joyIP[0] != 0) sendText(joyIP, msg, 52379);
  broadcastText(msg, 52379);
}

// ---------------- joystick input (page and joystick box) ----------------
void joyInput(float x, float y, int who) {              // x, y from -1 to 1; who: 0 = the page, 1 = the joystick box
  // A box reading inside the box's dead band is its stick at rest: it moves nothing and does not hold off face tracking
  // (a stick resting a little off centre used to keep "joystick in hand" for good).
  const float dead = who == 1 ? JOY_BOX_DEAD : 0.06f;
  // Gears known: the softer curve of x70_joystick_feel.h, starting at 0 at the dead band's edge, full stick in picture
  // widths a second. Not known: the older square curve, a share of the top speed.
  auto curve = [dead](float u) { float m = fabsf(u); if (m < dead) return 0.0f; m = (m - 0.06f) / 0.94f; return (u < 0 ? -1.0f : 1.0f) * m * m; };
  const float u[2] = {constrain(x, -1.0f, 1.0f), constrain(y, -1.0f, 1.0f)};
  for (int i = 0; i < 2; i++) stickCmd[who][i] = AX[i]->gear > 0 ? x70joy::shape(u[i], dead) * joyTopSps(*AX[i]) : curve(u[i]) * maxSps() * joyScale;
  stickMs[who] = lastWebMs = millis(); stickCount[who]++;
  if (stickCmd[who][0] != 0 || stickCmd[who][1] != 0) { manualUntil = lastWebMs + MANUAL_HOLD_MS; lastInputMs = lastWebMs; }
}
void recallPreset(int n) {
  ev("preset %d asked for", n + 1);
  if (n >= 0 && n < NPRESET && presetSet[n]) { manualUntil = millis() + MANUAL_HOLD_MS; pan.viscaCmd = tilt.viscaCmd = 0; gotoPos(presetPos[n][0], presetPos[n][1]); }
}
void setTracking(bool on, const char *by) {
  if (on != trackingOn) ev("tracking %s by %s", on ? "ALLOWED" : "BLOCKED", by);
  Lock l; trackingOn = on; if (on) stopHeld = false; else pan.viscaCmd = tilt.viscaCmd = 0;
}
// Joystick box packets (text, UDP 52380):  "J,x,y"  stick   |  "B,id,P,n"  recall preset n   |  "B,id,T"  tracking on/off
void joyBoxPoll() {
  static long lastId = -1;
  for (int guard = 0; guard < 8; guard++) {
    int sz = joyUdp.parsePacket();
    if (sz <= 0) return;
    char b[100]; int n = joyUdp.read((uint8_t *)b, sizeof b - 1);
    joyUdp.clear();                                                                  // (a longer packet's rest: left there, no other would ever come in)
    if (n <= 0) continue;
    b[n] = 0;
    float x, y; long id; int k;
    if (joyUdp.remoteIP() != joyIP) ev("joystick box talking from %s", joyUdp.remoteIP().toString().c_str());
    joyIP = joyUdp.remoteIP();
    if (sscanf(b, "J,%f,%f", &x, &y) == 2) { joyInput(x, y, 1); joySeenMs = millis(); }
    else if (b[0] == 'F' && b[1] == ',') {                                           // the box could not update itself: why
      static uint32_t lastF = 0; if (lastF == 0 || millis() - lastF > 5000) { lastF = millis(); ev("joystick box update FAILED: %.60s", b + 2); }
    }
    else if (sscanf(b, "H,%d", &k) == 1) {                                           // joystick box heartbeat: build number, tracking switch
      joyBuild = k; joySeenMs = millis();
      int sw = -1; static int lastSw = -1;
      if (sscanf(b, "H,%*d,%d", &sw) == 1 && sw != lastSw) { lastSw = sw; setTracking(sw != 0, "the joystick box"); }   // follow the switch when it changes (also after a restart)
      int ft = 0; sscanf(b, "H,%*d,%*d,%d", &ft);                                   // older boxes do not say
      if (ft != joyFault) {
        joyFault = ft;
        if (ft) ev("joystick box: %s stick sensor reads at the end of its scale (loose wire?), ignored", ft == 3 ? "each" : ft == 1 ? "top" : "side");
        else ev("joystick box: stick sensors read normally again");
      }
      char a[16]; snprintf(a, sizeof a, "A,%d", FW_BUILD); sendText(joyIP, a, 52379);  // answer, so the box learns the head's address
    }
    else if (sscanf(b, "B,%ld,P,%d", &id, &k) == 2) { if (id != lastId) { lastId = id; recallPreset(k); } }
    else if (sscanf(b, "B,%ld,T,%d", &id, &k) == 2) { if (id != lastId) { lastId = id; setTracking(k != 0, "the joystick box"); } }          // tracking switch position
    else if (sscanf(b, "B,%ld,T", &id) == 1 && strchr(b, 'T')) { if (id != lastId) { lastId = id; setTracking(!trackingOn, "the joystick box"); } }   // older boxes: toggle
  }
}

// ---------------- web page ----------------
#include "pages.h"   // WAITPAGE, PAGE (the controls) and TUNE (tracking settings)

void sendStatus() {
  uint32_t now = millis();
  int src = 0;
  if (pan.webCmd != 0 || tilt.webCmd != 0) src = 1;
  else if ((pan.viscaCmd != 0 || tilt.viscaCmd != 0 || pan.going || tilt.going) && (int32_t)(manualUntil - now) <= 0) src = 2;
  if (src == 0 && !trackingOn && viscaLastMs != 0 && now - viscaLastMs < 2000) src = 3;   // OBS is talking but blocked
  long pp = pan.st ? (long)(pan.st->getCurrentPosition() * sgn(pan)) : 0, tp = tilt.st ? (long)(tilt.st->getCurrentPosition() * sgn(tilt)) : 0;
  int jws = 0; const float jw = joyWidthDeg(&jws);
  if (testMsg.length() && now - testMsgMs > 8000UL) testMsg = "";
  static char b[2600]; String ipS = WiFi.localIP().toString(), jipS = (joySeenMs != 0 && millis() - joySeenMs < 6000) ? joyIP.toString() : String("");
  snprintf(b, sizeof b,
    "{\"on\":%d,\"trk\":%d,\"src\":%d,\"pd\":%.2f,\"td\":%.2f,\"pt\":%.3f,\"tt\":%.3f,\"gp\":%.2f,\"gt\":%.2f,\"pl\":%d,\"tl\":%d,\"dp\":%d,\"dt\":%d,"
    "\"max\":%d,\"ramp\":%.1f,\"tsc\":%.2f,\"tramp\":%.1f,\"rssi\":%d,\"ps\":[%d,%d,%d,%d,%d,%d],\"fw\":%d,\"auto\":%d,\"lat\":%d,\"jfw\":%d,\"jon\":%d,\"ip\":\"%s\",\"jip\":\"%s\",\"ust\":%d,\"upc\":%d,\"utry\":%d,\"chk\":%d,\"obs\":%d,\"jsc\":%.2f,\"heap\":%d,\"blk\":%d,\"msg\":\"%s\",\"sd\":%d,\"inv\":[%d,%d],\"lm\":[%d,%d,%d,%d],\"lv\":[%.3f,%.3f,%.3f,%.3f],"
    "\"pp\":[[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f]],\"pn\":[\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\"],\"up\":%lu,\"why\":[%d,%d],\"sk\":[%.2f,%.2f,%.2f,%.2f],\"vn\":[%.3f,%.3f],\"dpw\":%d,\"v2\":%d,\"tpro\":[%.1f,%.1f,%.0f],\"ts\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%ld],\"stp\":%d,\"jft\":%d,\"jw\":%.1f,\"jws\":%d,\"mv\":%d,\"mt\":[%d,%d],\"mtm\":\"%s\"}",
    motorsOn, trackingOn, src, stepsToDeg(pan, pp), stepsToDeg(tilt, tp), pp / STEPS_PER_TURN, tp / STEPS_PER_TURN, pan.gear, tilt.gear,
    limited(pan), limited(tilt), pan.found, tilt.found, (int)maxRpm, ramp, trackScale, trackRamp, (int)WiFi.RSSI(),
    presetSet[0], presetSet[1], presetSet[2], presetSet[3], presetSet[4], presetSet[5],
    FW_BUILD, autoUpdate, latestBuild, joyBuild, (int)(joySeenMs != 0 && millis() - joySeenMs < 6000), ipS.c_str(), jipS.c_str(), updMode ? (updStage ? (int)updStage : 1) : 0, (int)updPct, (int)updTry, chkState == 1, (int)(obsUp || (viscaLastMs != 0 && now - viscaLastMs < 3000)), joyScale, (int)(ESP.getFreeHeap() / 1024), (int)(ESP.getMaxAllocHeap() / 1024), fwMsg.c_str(),
    setupDone, pan.invert, tilt.invert,
    // the ends as the user sees them (left, right, down, up), in motor turns from centre
    pan.invert ? pan.hasHi : pan.hasLo, pan.invert ? pan.hasLo : pan.hasHi, tilt.invert ? tilt.hasHi : tilt.hasLo, tilt.invert ? tilt.hasLo : tilt.hasHi,
    (pan.invert ? -pan.hi : pan.lo) / STEPS_PER_TURN, (pan.invert ? -pan.lo : pan.hi) / STEPS_PER_TURN, (tilt.invert ? -tilt.hi : tilt.lo) / STEPS_PER_TURN, (tilt.invert ? -tilt.lo : tilt.hi) / STEPS_PER_TURN,
    presetPos[0][0] * sgn(pan) / STEPS_PER_TURN, presetPos[0][1] * sgn(tilt) / STEPS_PER_TURN, presetPos[1][0] * sgn(pan) / STEPS_PER_TURN, presetPos[1][1] * sgn(tilt) / STEPS_PER_TURN,
    presetPos[2][0] * sgn(pan) / STEPS_PER_TURN, presetPos[2][1] * sgn(tilt) / STEPS_PER_TURN, presetPos[3][0] * sgn(pan) / STEPS_PER_TURN, presetPos[3][1] * sgn(tilt) / STEPS_PER_TURN,
    presetPos[4][0] * sgn(pan) / STEPS_PER_TURN, presetPos[4][1] * sgn(tilt) / STEPS_PER_TURN, presetPos[5][0] * sgn(pan) / STEPS_PER_TURN, presetPos[5][1] * sgn(tilt) / STEPS_PER_TURN,
    presetName[0], presetName[1], presetName[2], presetName[3], presetName[4], presetName[5], (unsigned long)(millis() / 1000),
    whyCode[0], whyCode[1],
    // each stick as the head has it right now, share of the stick's full speed: page pan, page tilt, box pan, box tilt (0 once it has gone quiet)
    (millis() - stickMs[0] < DEADMAN_MS ? stickCmd[0][0] : 0) / joyTopSps(pan), (millis() - stickMs[0] < DEADMAN_MS ? stickCmd[0][1] : 0) / joyTopSps(tilt),
    (millis() - stickMs[1] < DEADMAN_MS ? stickCmd[1][0] : 0) / joyTopSps(pan), (millis() - stickMs[1] < DEADMAN_MS ? stickCmd[1][1] : 0) / joyTopSps(tilt),
    pan.v * sgn(pan) / STEPS_PER_TURN, tilt.v * sgn(tilt) / STEPS_PER_TURN,
    (int)(devPass == DEFAULT_PASS), (int)(pan.v2 && viscaLastMs != 0 && now - viscaLastMs < 3000), trkAcc, trkDec, trkJerk,
    // the tracker's status and how old it is (ms; -1 never received)
    (unsigned)trkStat[0], (unsigned)trkStat[1], (unsigned)trkStat[2], (unsigned)trkStat[3], (unsigned)trkStat[4],
    (unsigned)trkStat[5], (unsigned)trkStat[6], (unsigned)trkStat[7], (unsigned)trkStat[8], (unsigned)trkStat[9],
    trkStatMs ? (long)(now - trkStatMs) : -1L,
    (int)(stopHeld && !trackingOn),                                        // stopped by STOP: tracking stays blocked
    (joySeenMs != 0 && millis() - joySeenMs < 6000) ? joyFault : 0,
    // the picture width the sticks work in, degrees (0: pan gear not known, the sticks work as before) and where it
    // came from (2 the tracker now, 1 remembered, 0 assumed 9)
    pan.gear > 0 ? jw : 0.0f, jws, (int)mayHaveMoved, (int)testHoldFull, (int)testStrong, testMsg.c_str());
  web.send(200, "application/json", b);
}

void webSetup() {
  web.on("/", []() { web.sendHeader("Cache-Control", "no-store"); web.send_P(200, "text/html", PAGE); });   // never show an old copy after an update
  web.on("/s", sendStatus);
  web.on("/tune", []() { web.sendHeader("Cache-Control", "no-store"); web.send_P(200, "text/html", TUNE); });
  web.on("/j", []() {                                   // joystick: x, y from -1 to 1
    { char n[40]; snprintf(n, sizeof n, "/j x=%s y=%s", web.arg("x").c_str(), web.arg("y").c_str()); reqNote(n); }
    joyInput(web.arg("x").toFloat(), web.arg("y").toFloat(), 0);
    sendStatus();
  });
  // STOP stops every movement and blocks tracking until someone allows it again (the page's or OBS's Follow switch,
  // or the joystick box's tracking switch), so the tracker cannot start the head again 3 s later. The sticks and the
  // presets still work.
  web.on("/stop", []() {
    { Lock l; trackingOn = false; stopHeld = true; stopAll(); manualUntil = millis() + MANUAL_HOLD_MS; }
    ev("STOP pressed: stopped, tracking blocked until someone allows it again");
    sendStatus();
  });
  // /trk?on=1 allows tracking, /trk?on=0 blocks it (the same answer however often it is sent); /trk alone switches it
  // over, for older OBS plugins.
  web.on("/trk", []() { setTracking(web.hasArg("on") ? web.arg("on") != "0" : !trackingOn, "the page or OBS"); sendStatus(); });
  web.on("/wire", []() {                                // start the wiring check; /wire?r=1 asks for its result
    web.sendHeader("Cache-Control", "no-store");
    if (web.hasArg("r")) { web.send(200, "text/plain", wireBusy ? String("running") : wireResult); return; }
    if (wireBusy) { web.send(200, "text/plain", "running"); return; }
    const char *no = wireRefusal();
    if (*no) { web.send(200, "text/plain", no); return; }
    wireBusy = true; wireAbort = false;
    if (xTaskCreate(wireTask, "wire", 8192, nullptr, 1, nullptr) != pdPASS) { wireBusy = false; web.send(200, "text/plain", "Not checked: the head could not start the check (memory). Try again."); return; }
    web.send(200, "text/plain", "running");
  });
  web.on("/log", []() {
    String t; t.reserve(NEV * 70 + 80);
    uint32_t u = millis() / 1000;
    t += "Head build "; t += FW_BUILD; t += ", running for "; t += String(u / 3600); t += " h "; t += String(u / 60 % 60); t += " min. Newest first; times are since power-up.\n";
    for (int i = 0; i < evCount; i++) { t += evBuf[(evHead - 1 - i + NEV) % NEV]; t += '\n'; }
    web.sendHeader("Cache-Control", "no-store"); web.send(200, "text/plain", t);
  });
  web.on("/en", []() { setMotors(web.arg("on") == "1"); sendStatus(); });
  web.on("/set", []() {
    if (web.hasArg("sd"))   { setupDone = web.arg("sd").toInt() & 7; prefs.putInt("sd", setupDone); }
    if (web.hasArg("mvok") && mayHaveMoved) { mayHaveMoved = false; prefs.putBool("mv", false); ev("camera position: operator says it did not move (presets and limits kept)"); }
    if (web.hasArg("jsc"))  { joyScale = constrain(web.arg("jsc").toFloat(), 0.05f, 1.0f); prefs.putFloat("jsc", joyScale); }
    if (web.hasArg("max"))  { maxRpm = constrain(web.arg("max").toFloat(), 10.0f, 300.0f); prefs.putFloat("max", maxRpm); }
    if (web.hasArg("tsc"))   { trackScale = constrain(web.arg("tsc").toFloat(), 0.05f, 1.0f); prefs.putFloat("tsc", trackScale); }
    if (web.hasArg("tramp")) { trackRamp = constrain(web.arg("tramp").toFloat(), 0.2f, 2.0f); prefs.putFloat("tramp", trackRamp); }
    if (web.hasArg("ramp")) { ramp = constrain(web.arg("ramp").toFloat(), 0.2f, 3.0f); prefs.putFloat("ramp", ramp); }
    if (web.hasArg("invp")) { pan.invert = !pan.invert; prefs.putBool("pinv", pan.invert); }
    if (web.hasArg("invt")) { tilt.invert = !tilt.invert; prefs.putBool("tinv", tilt.invert); }
    if (web.hasArg("gp"))   { pan.gear = fmaxf(0, web.arg("gp").toFloat()); prefs.putFloat("pgear", pan.gear); }
    if (web.hasArg("auto")) { autoUpdate = !autoUpdate; prefs.putBool("auto2", autoUpdate); }
    if (web.hasArg("gt"))   { tilt.gear = fmaxf(0, web.arg("gt").toFloat()); prefs.putFloat("tgear", tilt.gear); }
    if (web.hasArg("mth") || web.hasArg("mts")) {         // motor tests: only while the head is still (a change of drive mode mid-move jolts)
      testMsgMs = millis();
      if (headMoving()) testMsg = "Stop the head first, then switch.";
      else if (wireBusy) testMsg = "The wiring check is running. Switch when it has finished.";
      else {
        if (web.hasArg("mth")) testHoldFull = web.arg("mth") == "1";
        if (web.hasArg("mts")) testStrong = web.arg("mts") == "1";
        testMsg = "";
        for (Axis *x : AX) {
          if (!x->found) { testMsg = String(x->name) + " driver is not answering (12 V off?): it takes the setting when it is back."; continue; }
          { Lock l; x->drv->en_spreadCycle(testStrong || !QUIET_MODE); x->drv->rms_current(RUN_MA, testHoldFull ? 1.0 : 0.5); }
          const bool sc = x->drv->en_spreadCycle();
          if (x->drv->CRCerror || sc != (testStrong || !QUIET_MODE)) testMsg = String(x->name) + " driver did not confirm the drive mode. Try again.";
        }
        ev("motor test: hold current %s, drive %s%s", testHoldFull ? "FULL" : "half (normal)", testStrong ? "STRONG (SpreadCycle)" : "quiet (normal)", testMsg.length() ? " - not confirmed by a driver" : "");
      }
    }
    sendStatus();
  });
  web.on("/lim", []() {                                 // a = p|t, e = l|r|u|d (set that end here) or c (clear)
    if (wireBusy) { sendStatus(); return; }                 // not while the wiring check moves the motors
    Axis &x = web.arg("a") == "p" ? pan : tilt; String e = web.arg("e");
    { char n[40]; snprintf(n, sizeof n, "/lim a=%s e=%s", web.arg("a").c_str(), e.c_str()); reqNote(n); }
    if (x.st) {
      Lock l;
      long pos = x.st->getCurrentPosition();
      if (mayHaveMoved) { mayHaveMoved = false; prefs.putBool("mv", false); }   // limits set again: answered
      if (e == "c") x.hasLo = x.hasHi = false;
      else {
        bool userHigh = (e == "r" || e == "u");                 // right / up = the + end as you see it
        bool motorHigh = x.invert ? !userHigh : userHigh;
        if (motorHigh) { x.hi = pos; x.hasHi = true; } else { x.lo = pos; x.hasLo = true; }
        // Two ends make a range whichever was called what: the smaller position is the low end. So a stick that
        // was reversed while the ends were set cannot fence the head out of its own range.
        if (x.hasLo && x.hasHi && x.lo > x.hi) { long t = x.lo; x.lo = x.hi; x.hi = t; ev("%s limits were set the other way round: swapped", x.name); }
      }
      saveLimits(x);
      ev("%s limit %s at %ld: lo %ld%c hi %ld%c inv %d", x.name, e.c_str(), pos, x.lo, x.hasLo ? '*' : ' ', x.hi, x.hasHi ? '*' : ' ', (int)x.invert);
    }
    sendStatus();
  });
  web.on("/zero", []() {                                // here becomes 0,0; limits and presets keep their real places
    if (wireBusy) { sendStatus(); return; }                 // not while the wiring check moves the motors
    Lock *zl = new Lock();
    for (int i = 0; i < 2; i++) {
      Axis &x = *AX[i];
      if (!x.st || x.st->isRunning()) continue;
      long pos = x.st->getCurrentPosition();
      x.lo -= pos; x.hi -= pos; saveLimits(x);
      for (int n = 0; n < NPRESET; n++) { presetPos[n][i] -= pos; savePreset(n); }
      x.st->setCurrentPosition(0);
    }
    delete zl;
    sendStatus();
  });
  web.on("/p", []() {
    int n = web.arg("n").toInt();
    if (n >= 0 && n < NPRESET && pan.st && tilt.st) {
      if (web.hasArg("name")) setPresetName(n, web.arg("name"));
      if (web.hasArg("save")) { presetSet[n] = true; presetPos[n][0] = pan.st->getCurrentPosition(); presetPos[n][1] = tilt.st->getCurrentPosition(); savePreset(n); ev("preset %d saved on the page", n + 1); }
      else if (web.hasArg("clear")) { presetSet[n] = false; savePreset(n); setPresetName(n, ""); ev("preset %d cleared on the page", n + 1); }
      else if (!web.hasArg("name")) recallPreset(n);
    }
    sendStatus();
  });
  web.on("/boxflip", []() {                             // the joystick box turns one of its own stick directions round
    static int id = 0; char m[24]; snprintf(m, sizeof m, "F\t%c\t%d", web.arg("a") == "u" ? 'U' : 'L', (int)(millis() & 0x7fff) + (++id));
    for (int i = 0; i < 3; i++) { tellJoystick(m); delay(20); }
    ev("joystick box asked to flip its %s", web.arg("a") == "u" ? "up/down" : "left/right");
    sendStatus();
  });
  web.on("/diag", []() {                                // everything about why the head is or is not moving, as text to copy
    static const char *WHY[] = {"idle (no command)", "moving", "no stepper", "REFUSED: motors off", "driving to a preset / map point", "REFUSED: at the motor's HIGH limit", "REFUSED: at the motor's LOW limit", "starting / stopping"};
    String t; t.reserve(3000); char l[300]; uint32_t now = millis();
    snprintf(l, sizeof l, "X70 head build %d (%s) on the %s, up %lu s. motors %s, tracking %s, manual hold %ld ms, OBS %s, top %d RPM, slow cap %d RPM\n", FW_BUILD, esp_ota_get_running_partition() ? esp_ota_get_running_partition()->label : "?", board->name, now / 1000, motorsOn ? "ON" : "OFF", trackingOn ? "allowed" : "blocked", (long)(int32_t)(manualUntil - now), obsUp ? "connected" : "not connected", (int)maxRpm, (int)SLOW_CAP_RPM); t += l;
    for (int i = 0; i < 2; i++) {
      Axis &x = *AX[i];
      long pos = x.st ? x.st->getCurrentPosition() : 0;
      snprintf(l, sizeof l, "%s: %s\n  wanted %.0f steps/s (as you see it), asked of motor %.0f, speed now %.0f, running %d, driver %s, flip %d, gear %.2f\n", x.name, WHY[whyCode[i]], tWant[i], tTarget[i], x.v, x.st ? (int)x.st->isRunning() : -1, x.found ? "answering" : "NOT answering", (int)x.invert, x.gear); t += l;
      snprintf(l, sizeof l, "  motor position %ld steps. motor low limit %s %ld, motor high limit %s %ld, cap %.0f steps/s\n  commands: page-or-box stick %.0f, OBS %.0f, preset move %d\n", pos, x.hasLo ? "SET" : "none", x.lo, x.hasHi ? "SET" : "none", x.hi, capSps(x), x.webCmd, x.viscaCmd, (int)x.going); t += l;
    }
    snprintf(l, sizeof l, "sticks: page pan %.0f tilt %.0f (last heard %ld ms ago, %lu packets), box pan %.0f tilt %.0f (last heard %ld ms ago, %lu packets)\n", stickCmd[0][0], stickCmd[0][1], stickMs[0] ? (long)(now - stickMs[0]) : -1L, (unsigned long)stickCount[0], stickCmd[1][0], stickCmd[1][1], stickMs[1] ? (long)(now - stickMs[1]) : -1L, (unsigned long)stickCount[1]); t += l;
    snprintf(l, sizeof l, "movement task, longest ever per part: lock wait %lu ms, movement %lu ms, OBS link %lu ms, joystick link %lu ms. OBS replies not sent %lu, stuck OBS connections closed %lu, dead OBS connections replaced %lu\n", (unsigned long)secMax[0], (unsigned long)secMax[1], (unsigned long)secMax[2], (unsigned long)secMax[3], (unsigned long)obsDropped, (unsigned long)obsKicked, (unsigned long)obsReplaced); t += l;
    snprintf(l, sizeof l, "protocol 2 (degrees per second): %s, speed commands %lu, angle reports %lu, stops for 0.6 s of silence %lu, longest gap between commands %lu ms; profile: speed-up %.1f deg/s2, braking %.1f deg/s2, jerk %.0f deg/s3\n", (pan.v2 && viscaLastMs != 0 && now - viscaLastMs < 3000) ? "driving" : "not driving", (unsigned long)v2Count, (unsigned long)v2Reports, (unsigned long)v2Deadman, (unsigned long)v2GapMax, trkAcc, trkDec, trkJerk); t += l;
    { int js = 0; const float jw = joyWidthDeg(&js);
      snprintf(l, sizeof l, "joystick: full stick %s, picture %.1f deg (%s): pan %.1f deg/s, tilt %.1f deg/s\n", pan.gear > 0 || tilt.gear > 0 ? "in picture widths" : "share of the top speed (gears not known)", jw,
               js == 2 ? "from the tracker now" : js == 1 ? "remembered" : "assumed", pan.gear > 0 ? joyTopSps(pan) / stepsPerDeg(pan) : 0.0f, tilt.gear > 0 ? joyTopSps(tilt) / stepsPerDeg(tilt) : 0.0f); t += l; }
    // what the drivers themselves say (read back over their line; only while still, so a move is not disturbed):
    // the current they feed the motor right now, of 31 steps, and the drive mode in use
    if (!headMoving() && !wireBusy) {
      snprintf(l, sizeof l, "motor test: hold current %s, drive %s.", testHoldFull ? "FULL" : "half (normal)", testStrong ? "STRONG (SpreadCycle)" : "quiet (normal)"); t += l;
      for (Axis *x : AX) {
        if (!x->found) { snprintf(l, sizeof l, " %s driver not answering.", x->name); t += l; continue; }
        const int cs = x->drv->cs_actual(); const bool e1 = x->drv->CRCerror;
        const int ps = x->drv->pwm_scale_sum(); const bool e2 = x->drv->CRCerror;
        const bool st = x->drv->stealth(); const bool e3 = x->drv->CRCerror;
        const uint8_t gs = x->drv->GSTAT(); const bool e4 = x->drv->CRCerror;
        if (e1 || e2 || e3 || e4) { snprintf(l, sizeof l, " %s driver: a reply was lost (%d of 4 reads), not shown.", x->name, (int)e1 + e2 + e3 + e4); t += l; continue; }
        snprintf(l, sizeof l, " %s driver: current now %d of 31, push %d of 255, %s%s%s.", x->name, cs, ps, st ? "quiet drive" : "strong drive",
                 (gs & 2) ? ", DRIVER ERROR flag" : "", (gs & 4) ? ", LOW VOLTAGE flag (12 V or ground joint)" : ""); t += l;
      }
      t += " (Held at half, the current falls to about half its moving value within 4 s of a stop.)\n";
    } else { snprintf(l, sizeof l, "motor test: hold current %s, drive %s (drivers not read while moving or while the wiring check runs)\n", testHoldFull ? "FULL" : "half (normal)", testStrong ? "STRONG (SpreadCycle)" : "quiet (normal)"); t += l; }
    t += wireBusy ? String("wiring check: running\n") : wireResult.length() ? wireResult : String("wiring check: not run since power-up (System, Motor tests, Check the wiring)\n");
    snprintf(l, sizeof l, "exact speeds (06 7E): %s, stops for 1.5 s of silence %lu\n", viscaFine ? "last used" : "not used last", (unsigned long)fineDeadman); t += l;
    snprintf(l, sizeof l, "tracker status: id %u, level %u, %lu received, last %ld ms ago\n", (unsigned)trkStat[0], (unsigned)trkStat[1], (unsigned long)trkStatCount, trkStatMs ? (long)(now - trkStatMs) : -1L); t += l;
    snprintf(l, sizeof l, "Wi-Fi %d dBm, free memory %d KB, longest pause: movement task %lu ms, web side %lu ms, page requests %lu\nlast requests (seconds since power-up):\n", (int)WiFi.RSSI(), (int)(ESP.getFreeHeap() / 1024), (unsigned long)ctlMaxMs, (unsigned long)loopMaxMs, (unsigned long)httpCount); t += l;
    for (int i = 0; i < 10; i++) { const char *r = reqLog[(reqHead + i) % 10]; if (r[0]) { t += "  "; t += r; t += '\n'; } }
    web.sendHeader("Cache-Control", "no-store"); web.send(200, "text/plain", t);
  });
  web.on("/go", []() {                                  // aim at a spot on the stage map: p, t in motor turns from centre, as the user sees them
    if (pan.st && tilt.st) {
      ev("stage map: aim asked on the page");
      manualUntil = millis() + MANUAL_HOLD_MS; pan.viscaCmd = tilt.viscaCmd = 0;
      gotoPos((long)lroundf(web.arg("p").toFloat() * STEPS_PER_TURN * sgn(pan)), (long)lroundf(web.arg("t").toFloat() * STEPS_PER_TURN * sgn(tilt)));
    }
    sendStatus();
  });
  web.on("/fw", []() { if (headMoving()) fwMsg = "Stop the head first"; else { fwMsg = ""; startCheck(false); } sendStatus(); });
  web.on("/fwgo", []() {
    if (headMoving()) fwMsg = "Stop the head first";
    else { fwMsg = "Restarting to update"; updateRequested = true; }
    sendStatus();
  });
  web.on("/wifi", []() {
    String h = F("<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'><body style='font:16px sans-serif;max-width:420px;margin:auto;padding:16px'>"
                 "<h3>X70 head: Wi-Fi</h3><p style='font-size:14px;color:#555'>Saving here also updates the joystick box, as long as it is switched on.</p><form method=post action=/wifisave>Wi-Fi name<br><input name=s style='width:100%;font-size:16px' value='");
    h += wifiSsid;
    h += F("'><br><br>Wi-Fi password (leave empty to keep)<br><input name=p type=password style='width:100%;font-size:16px'><br><br><b>Second network (optional)</b>, for example the church if the first is home. It joins whichever is in range.<br>Wi-Fi name 2<br><input name=s2 style='width:100%;font-size:16px' value='");
    h += wifiSsid2;
    h += F("'><br><br>Wi-Fi password 2 (leave empty to keep)<br><input name=p2 type=password style='width:100%;font-size:16px'><br><br>"
           "Device password (for the X70-Head Wi-Fi and manual updates; leave empty to keep)<br><input name=d style='width:100%;font-size:16px'><br><br>"
           "<button style='font-size:16px;padding:10px 20px'>Save and restart</button></form><p><a href='/'>Back</a> &middot; <a href='/update'>Upload a .bin by hand</a></p>");
    web.send(200, "text/html", h);
  });
  web.on("/wifisave", HTTP_POST, []() {
    String s = web.arg("s"), p = web.arg("p"), d = web.arg("d");
    s.trim();
    String s2 = web.arg("s2"), p2 = web.arg("p2"); s2.trim();
    if (s.length()) { prefs.putString("ssid", s); if (p.length() || s != wifiSsid) prefs.putString("wpass", p); }
    if (web.hasArg("s2")) { prefs.putString("ssid2", s2); if (p2.length() || s2 != wifiSsid2) prefs.putString("wpass2", p2); }   // empty name = forget network 2
    if (d.length() >= 8) prefs.putString("dpass", d);
    // Give the joystick box the same Wi-Fi details and device password, so it only has to be done here.
    // Sent straight to the box (never broadcast), over the Wi-Fi both are on now.
    bool joyHere = joyIP[0] != 0 && joySeenMs != 0 && millis() - joySeenMs < 6000;
    if (joyHere) {
      String m = "W\t" + prefs.getString("ssid", "") + "\t" + prefs.getString("wpass", "") + "\t" + prefs.getString("ssid2", "") + "\t" + prefs.getString("wpass2", "") + "\t" + prefs.getString("dpass", DEFAULT_PASS);
      for (int i = 0; i < 3; i++) { sendText(joyIP, m.c_str(), 52379); delay(60); }
    }
    String note = "Still not back? If you moved it to a different Wi-Fi, put this phone or PC on that Wi-Fi and open x70head.local. If the name or password was wrong, join the Wi-Fi called X70-Head and open 192.168.4.1/wifi to correct it.";
    String head = joyHere ? "Saved on the head and the joystick box. Both are restarting" : "Saved on the head only (joystick box not switched on). Restarting";
    web.send(200, "text/html", waitPage(head.c_str(), note.c_str(), "/s", 45));
    delay(800); setMotors(false); otaKeep("restart for new Wi-Fi details"); ESP.restart();
  });
  webUpdater.setup(&web, "/update", "admin", devPass.c_str());   // upload a .bin from any browser
  web.begin();
}

// The radio must never doze between packets: a dozing radio hears a burst (the stick being moved) but misses single
// packets (heartbeats, OBS commands), which shows up as the joystick box "going offline" and OBS reconnecting.
// The setting is lost whenever the radio restarts, so it is applied again after every join.
void radioAwake() { WiFi.setSleep(false); esp_wifi_set_ps(WIFI_PS_NONE); }
bool joinSavedWifi() {                         // two remembered networks: joins whichever is in range, the stronger one first
  const String *ss[2] = {&wifiSsid, &wifiSsid2}, *pp[2] = {&wifiPass, &wifiPass2};
  if (!wifiSsid.length() && !wifiSsid2.length()) return false;
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  int rssi[2] = {-999, -999}, n = WiFi.scanNetworks();
  for (int i = 0; i < n; i++) for (int j = 0; j < 2; j++) if (ss[j]->length() && WiFi.SSID(i) == *ss[j] && WiFi.RSSI(i) > rssi[j]) rssi[j] = WiFi.RSSI(i);
  WiFi.scanDelete();
  int first = rssi[1] > rssi[0] ? 1 : 0;
  for (int t = 0; t < 2; t++) {
    int j = t == 0 ? first : 1 - first;
    if (!ss[j]->length()) continue;
    Serial.printf("Joining Wi-Fi \"%s\"%s", ss[j]->c_str(), rssi[j] == -999 ? " (not seen, trying anyway)" : "");
    WiFi.begin(ss[j]->c_str(), pp[j]->c_str());
    for (int i = 0; i < (rssi[j] == -999 ? 16 : 40) && WiFi.status() != WL_CONNECTED; i++) { delay(500); Serial.print('.'); }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) { radioAwake(); return true; }
    WiFi.disconnect(true); delay(200); WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  }
  return false;
}
// No Wi-Fi at power-up (a router or access point switched on with the head can take a minute or two longer to start):
// the head keeps its own network X70-Head up and tries the saved networks again every 25 s, each try up to 15 s,
// taking turns when there are two. Never while a phone or the joystick box is on X70-Head: a try makes the radio hop
// channels, which would cut them off. Once joined, X70-Head is switched off and the head runs as if it had joined at
// power-up. Never waits: it only starts or ends a try.
const uint32_t WIFI_RETRY_MS = 25000, WIFI_TRY_MS = 15000;
void wifiRetry(uint32_t now) {
  static uint32_t tryStart = now; static int turn = 0;
  const wifi_mode_t m = WiFi.getMode();
  if ((m != WIFI_AP && m != WIFI_AP_STA) || (!wifiSsid.length() && !wifiSsid2.length())) return;
  if (m == WIFI_AP_STA) {                                                  // a try is running
    if (WiFi.status() == WL_CONNECTED) {
      WiFi.mode(WIFI_STA); radioAwake();
      ev("Wi-Fi joined %lu s after power-up, %s; X70-Head off", (unsigned long)(now / 1000), WiFi.localIP().toString().c_str());
    } else if (WiFi.softAPgetStationNum() > 0 || now - tryStart > WIFI_TRY_MS) { WiFi.disconnect(); WiFi.mode(WIFI_AP); }
    return;
  }
  if (WiFi.softAPgetStationNum() > 0 || now - tryStart < WIFI_RETRY_MS) return;
  const bool second = !wifiSsid.length() || (wifiSsid2.length() && (turn++ & 1));
  tryStart = now;
  Serial.printf("Trying Wi-Fi \"%s\" again\n", second ? wifiSsid2.c_str() : wifiSsid.c_str());
  WiFi.mode(WIFI_AP_STA);
  WiFi.begin(second ? wifiSsid2.c_str() : wifiSsid.c_str(), second ? wifiPass2.c_str() : wifiPass.c_str());
}

// ---------------- start-up ----------------
void controlTask(void *);
void setup() {
  // motors off on either board until everything is ready: 27 is the hand-wired board's EN (and the E4's pan STEP), 25 the
  // E4's EN (and the hand-wired board's pan STEP). A step input held high does nothing while its driver is off.
  pinMode(27, OUTPUT); digitalWrite(27, HIGH);
  pinMode(25, OUTPUT); digitalWrite(25, HIGH);
  motLock = xSemaphoreCreateRecursiveMutex(); evLock = xSemaphoreCreateMutex();
  Serial.begin(115200);
  delay(300);
  Serial.printf("\n=== X70 head firmware, build %d ===\n", FW_BUILD);
  { static const char *why[] = {"unknown", "power-up", "external reset", "restart by the firmware", "CRASH (panic)", "CRASH (watchdog)", "CRASH (watchdog)", "CRASH (watchdog)", "deep sleep", "POWER DIP (brown-out)", "SDIO"};
    int r = (int)esp_reset_reason(); ev("started, build %d: %s", FW_BUILD, r >= 0 && r <= 10 ? why[r] : "unknown"); }
  loadAll();
  slotCheck();                                  // the build the last update chose, or one restart into it
  { // which board? its drivers answer on its own line; otherwise the one remembered (a start without 12 V)
    const uint8_t kept = prefs.getUChar("board", 0);
    const bool e4 = boardAnswers(BOARD_E4), v3 = !e4 && boardAnswers(BOARD_V3);
    board = e4 ? &BOARD_E4 : v3 ? &BOARD_V3 : kept == BOARD_E4.id ? &BOARD_E4 : &BOARD_V3;
    if ((e4 || v3) && kept != board->id) prefs.putUChar("board", board->id);
    EN_PIN = board->en; PAN_STEP = board->panStep; PAN_DIR = board->panDir; TILT_STEP = board->tiltStep; TILT_DIR = board->tiltDir;
    pan.drv = isE4() ? &drvPanE4 : &drvPanV3; tilt.drv = isE4() ? &drvTiltE4 : &drvTiltV3;
    pinMode(PAN_STEP, OUTPUT); digitalWrite(PAN_STEP, LOW);      // (25 on the hand-wired board was held high above)
    Serial2.end(); Serial2.begin(115200, SERIAL_8N1, board->rx, board->tx); delay(20);
    ev("board: %s%s (%s)", board->name, isE4() ? ", pan in Z, tilt in Y" : "", (e4 || v3) ? "its drivers answered" : kept ? "remembered; drivers not answering yet" : "assumed; drivers not answering yet");
    e4UnusedOff();
    Serial.printf("Board: %s\n", board->name);
  }
  otaStart();

  for (Axis *x : AX) {
    x->found = x->drv->version() == 0x21;
    Serial.printf("%s driver: %s\n", x->name, x->found ? "found" : "waiting for 12 V");
    if (x->found) configure(*x->drv);
  }
  engine.init();
  pan.st  = engine.stepperConnectToPin(PAN_STEP);
  tilt.st = engine.stepperConnectToPin(TILT_STEP);
  if (pan.st)  { pan.st->setDirectionPin(PAN_DIR);   pan.st->setCurrentPosition(pan.saved); }
  if (tilt.st) { tilt.st->setDirectionPin(TILT_DIR); tilt.st->setCurrentPosition(tilt.saved); }
  if (!pan.st || !tilt.st) Serial.println(F("Step generator could not start - tell Claude."));
  if (pan.found && tilt.found) setMotors(true); else { driversDown = true; Serial.println(F("Motors off until both drivers answer. Plug in 12 V; no restart needed.")); }

  WiFi.setHostname("x70head");
  bool joined = joinSavedWifi();
  if (joined) ev("Wi-Fi joined, address %s", WiFi.localIP().toString().c_str());
  else ev("%s", wifiSsid.length() || wifiSsid2.length() ? "no Wi-Fi: own network X70-Head started, trying again every 25 s" : "no Wi-Fi saved: own network X70-Head started");
  if (joined) {
    Serial.printf("\nConnected. Joystick page: http://%s   (or http://x70head.local)\n", WiFi.localIP().toString().c_str());
    Serial.printf("OBS: VISCA over TCP port 5678, or VISCA over IP (UDP) port 52381, address %s\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.mode(WIFI_AP); WiFi.softAP(AP_NAME, devPass.c_str());
    Serial.printf("\nNo Wi-Fi yet. Join the Wi-Fi \"%s\" (password %s), then open http://192.168.4.1/wifi\n", AP_NAME, devPass.c_str());
  }
  if (prefs.getBool("upd", false)) {                     // this start-up is for installing an update
    prefs.putBool("upd", false);
    if (joined) updMode = true; else prefs.putString("updmsg", "Update failed: the head could not join the Wi-Fi");
  }
  fwMsg = prefs.getString("updmsg", ""); if (fwMsg.length()) prefs.remove("updmsg");
  if (!updMode && prefs.getBool("boxupd", false)) { prefs.remove("boxupd"); boxUpdUntil = millis() + 600000UL; }   // just updated: the box may follow for 10 min
  if (updMode) { webSetup(); xTaskCreate(updateTask, "update", 16384, NULL, 1, NULL); return; }
  ArduinoOTA.setHostname("x70head");                     // also starts the x70head.local name
  ArduinoOTA.setPassword(devPass.c_str());
  ArduinoOTA.onStart([]() { wireAbort = true; stopAll(); for (Axis *x : AX) if (x->st) x->st->forceStop(); otaKeep("an update starts"); });   // stand still while updating
  Update.onProgress([](size_t done, size_t) { if (done == 0) otaKeep("an update starts"); });   // a .bin uploaded on /update
  ArduinoOTA.begin();
  webSetup();
  viscaTcp.begin();
  viscaUdp.begin(52381);
  joyUdp.begin(52380);
  xTaskCreatePinnedToCore(controlTask, "control", 8192, NULL, 2, NULL, 1);
}

// Movement, the joystick box and OBS: every 2 ms, whatever the web side is doing.
void controlTask(void *) {
  uint32_t lastTick = millis(), lastPass = millis();
  for (;;) {
    uint32_t now = millis();
    if (now - lastPass > ctlMaxMs) ctlMaxMs = now - lastPass;
    lastPass = now; ctlAliveMs = now | 1;
    {
      uint32_t t0 = millis();
      Lock l;
      uint32_t t1 = millis();
      if (now - lastTick >= 10) { float dt = (now - lastTick) * 0.001f; if (dt > 0.05f) dt = 0.05f; lastTick = now; motionTick(dt); }
      uint32_t t2 = millis();
      viscaPoll();
      uint32_t t3 = millis();
      joyBoxPoll();
      uint32_t t4 = millis(), d[4] = {t1 - t0, t2 - t1, t3 - t2, t4 - t3};
      static uint32_t lastSlowEv = 0;
      for (int i = 0; i < 4; i++) {
        if (d[i] > secMax[i]) secMax[i] = d[i];
        if (d[i] > 200 && (lastSlowEv == 0 || t4 - lastSlowEv > 5000)) { lastSlowEv = t4; static const char *nm[] = {"waiting for the web side", "movement", "OBS link", "joystick box link"}; ev("MOTORS HELD UP %lu ms by: %s", (unsigned long)d[i], nm[i]); }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void loop() {
  if (updMode) { web.handleClient(); delay(2); return; }      // update in progress: only the page is served
  static uint32_t lastPass = 0, lastBusyEv = 0;
  uint32_t now = millis();
  if (lastPass != 0 && now - lastPass > 250 && (lastBusyEv == 0 || now - lastBusyEv > 5000)) { lastBusyEv = now; ev("web side was held up for %u ms (motors unaffected)", (unsigned)(now - lastPass)); }
  if (lastPass != 0 && now - lastPass > loopMaxMs) loopMaxMs = now - lastPass;
  lastPass = now;
  // Safety net: if the movement task ever stops going round, the motors would carry on at their last speed with
  // nobody steering. The web side notices within half a second and stops them.
  { static bool stalled = false; bool st = ctlAliveMs != 0 && (int32_t)(now - ctlAliveMs) > 500;
    if (st && !stalled) { for (Axis *x : AX) if (x->st && x->st->isRunning()) x->st->forceStop(); ev("MOVEMENT TASK STALLED: motors stopped"); }
    stalled = st; }
  // A new build on trial is kept after a minute with the movement task going round and a Wi-Fi up.
  if (otaTrial && now > 60000UL && ctlAliveMs != 0 && (int32_t)(now - ctlAliveMs) < 500 && (WiFi.status() == WL_CONNECTED || (WiFi.getMode() & WIFI_AP)))
    otaKeep("ran normally for a minute");
  web.handleClient();
  ArduinoOTA.handle();
  wifiRetry(now);
  // Automatic updates: look at GitHub every 10 minutes, but only while nothing is happening
  // (no joystick or OBS command and no movement for 5 minutes, or the first minutes after power-up).
  static uint32_t lastCheck = 0, lastJoyNudge = 0;
  bool online = WiFi.getMode() == WIFI_STA && WiFi.status() == WL_CONNECTED;
  if (now - lastDrvCheck > 1000UL && !headMoving() && pan.viscaCmd == 0 && tilt.viscaCmd == 0 && pan.webCmd == 0 && tilt.webCmd == 0) {
    lastDrvCheck = now; driverWatch();
  }
  // While the head moves: a driver that restarted (a 12 V dip sets its reset flag) has fallen back to the coarse steps
  // set by its address pins, so each step turns the motor 4 to 16 times as far, past the limits. Checked 5 times a
  // second (the step pulses come from hardware; only this side uses the driver line). That axis stops and is set up again.
  static uint32_t lastRunDrvCheck = 0;
  if (now - lastRunDrvCheck > 200UL && headMoving() && !wireBusy) {
    lastRunDrvCheck = now;
    for (Axis *x : AX) {
      if (!x->found || x->drv->version() != 0x21 || !(x->drv->GSTAT() & 1)) continue;
      { Lock l; if (x->st) x->st->forceStop(); x->v = x->a = 0; x->going = false; x->webCmd = x->viscaCmd = 0; configure(*x->drv); }
      ev("%s driver restarted while moving (12 V dip?): stopped and set up again", x->name);
    }
  }
  // Quiet = not in use: OBS not connected (it may be streaming), nothing moving or asked for, and for 5 minutes (or
  // since power-up) no stick or tracking move, no movement and no speed command from any camera control.
  bool still = !headMoving() && pan.viscaCmd == 0 && tilt.viscaCmd == 0 && pan.webCmd == 0 && tilt.webCmd == 0;
  auto idle5 = [now](uint32_t t) { return t == 0 || now - t > 300000UL; };
  bool quiet = !obsUp && still && idle5(lastInputMs) && idle5(lastMoveMs) && idle5(viscaLastMs);
  if (online && quiet && now > 45000UL && (lastCheck == 0 || now - lastCheck > 600000UL)) {
    lastCheck = now;
    startCheck(true);
  }
  if (chkState == 2) {                                                     // the answer from GitHub has arrived
    if (chkErr[0]) fwMsg = chkErr; else { latestBuild = chkBuild; fwMsg = ""; }
    if (chkAuto && quiet && !chkErr[0] && autoUpdate && FW_BUILD > 0 && latestBuild > FW_BUILD) { Serial.printf("New build %d found: updating\n", latestBuild); updateRequested = true; }
    chkState = 0;
  }
  // The joystick box on an older build than the head (it was off during the last update): tell it to update itself.
  // Its stick does nothing for the minute that takes, so only while the head is not in use (quiet, above) or in the
  // 10 minutes after an update someone asked for (Update both), never while the head's own new build is on trial, and
  // at most 3 times a power-up, 5 minutes apart, so a box whose update keeps failing is left alone after that.
  static int boxNudges = 0;
  bool boxBehind = joyBuild > 0 && (int32_t)(now - joySeenMs) < 6000 &&
                   (joyBuild < FW_BUILD || (quiet && autoUpdate && joyBuild < latestBuild));   // the two run the same build
  bool boxMayUpdate = quiet || (boxUpdUntil != 0 && (int32_t)(boxUpdUntil - now) > 0);
  if (online && still && boxBehind && boxMayUpdate && !otaTrial && boxNudges < 3 && (lastJoyNudge == 0 || now - lastJoyNudge > 300000UL)) {
    lastJoyNudge = now; boxNudges++;
    ev("joystick box on build %d: told to update itself (%s)", joyBuild, quiet ? "head not in use" : "after Update both");
    // Once (it goes straight to the box and to everyone): a box up to build 66 starts four more tries for every
    // copy of the order when its download fails. An order that is lost is given again in 5 minutes.
    tellJoystick("U");
  }
  // The picture width the sticks work in, kept for when OBS is not running: saved each time the tracker's changes (by
  // more than 3 %), never while the head moves, at most once a minute.
  {
    static uint32_t lastJw = 0; int js = 0; const float jw = joyWidthDeg(&js);
    if (js == 2 && (!x70joy::width_ok(joyWidthKept) || fabsf(jw - joyWidthKept) > 0.03f * joyWidthKept) && !headMoving() && (lastJw == 0 || now - lastJw > 60000UL)) {
      lastJw = now; joyWidthKept = jw; prefs.putFloat("jfov", jw); ev("joystick: picture width %.1f deg remembered", jw);
    }
  }
  if (updateRequested && !headMoving() && chkState == 0) {
    updateRequested = false;
    requestUpdateRestart();                    // the head goes first; the joystick box is told once the head is back (below)
  }
  // event log: joystick box coming and going, who is moving the head, Wi-Fi
  static uint32_t lastEvCheck = 0;
  if (now - lastEvCheck > 200) {
    lastEvCheck = now;
    static bool jonWas = false, wifiWas = true; static int srcWas = 0; static uint32_t lastTrkEv = 0;
    bool jon = joySeenMs != 0 && (int32_t)(now - joySeenMs) < 6000;   // signed: the box may have spoken after "now" was read
    if (jon != jonWas) { jonWas = jon; if (jon) ev("joystick box online (build %d)", joyBuild); else ev("joystick box OFFLINE: silent 6 s, Wi-Fi %d dBm", (int)WiFi.RSSI()); }
    bool wf = WiFi.getMode() != WIFI_STA || WiFi.status() == WL_CONNECTED;
    if (wf != wifiWas) { wifiWas = wf; if (wf) { radioAwake(); ev("Wi-Fi back, %d dBm", (int)WiFi.RSSI()); } else ev("Wi-Fi LOST: head stops"); }
    // Once, a little after start-up: the facts about the radio link.
    static bool linkSaid = false;
    if (!linkSaid && wf && now > 8000 && WiFi.getMode() == WIFI_STA) { linkSaid = true; wifi_ps_type_t ps = WIFI_PS_NONE; esp_wifi_get_ps(&ps); ev("Wi-Fi %s %d dBm ch %d, doze %s", WiFi.SSID().substring(0, 12).c_str(), (int)WiFi.RSSI(), (int)WiFi.channel(), ps == WIFI_PS_NONE ? "off" : "ON"); }
    int src = (pan.webCmd != 0 || tilt.webCmd != 0) ? (stickFromBox ? 1 : 2) : ((trackingOn && (pan.viscaCmd != 0 || tilt.viscaCmd != 0) && (int32_t)(manualUntil - now) <= 0) ? 3 : 0);
    if (src != srcWas) {
      if (src == 1) ev("moving: joystick box");
      else if (src == 2) ev("moving: stick on the page");
      else if (src == 3 && (lastTrkEv == 0 || now - lastTrkEv > 15000)) { lastTrkEv = now; ev("moving: OBS tracking"); }
      srcWas = src;
    }
  }
  if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED) {      // Wi-Fi dropped: stop moving, it rejoins on its own
    static uint32_t lastTry = 0;
    pan.viscaCmd = tilt.viscaCmd = 0;
    if (now - lastTry > 5000) { lastTry = now; WiFi.reconnect(); }
  }
}
