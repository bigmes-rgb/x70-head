/*
  X70 JOYSTICK BOX  -  Vidpro control box with an ESP32 inside
  Reads the original proportional stick and the two push buttons and sends them to the head over Wi-Fi.
  It finds the head by itself (same Wi-Fi network). Power: any USB port or phone charger.

  Wiring (ESP32 dev board):
    3V3  <- yellow (top sensor)  + white (side sensor)
    GND  <- black  (top sensor)  + red   (side sensor) + the black wire of each button
    D34  <- blue   (top sensor, middle tab)
    D35  <- green  (side sensor, middle tab)
    D25  <- red wire of the POWER button      -> go to preset 1
    D26  <- red wire of the CW/CCW button     -> face tracking allowed / blocked
  IMPORTANT: the stick's + wires go to 3V3, never to 5V / VIN.

  First power-up: leave the stick alone for 3 seconds (it learns the centre), then push it fully
  left, right, up and down once and hold it there a moment (it learns the range and remembers it).
  Reset what it learned: press both buttons at the same moment and hold them for 5 seconds
  (if the CW/CCW switch is already in, click it out first).

  Wi-Fi: nothing to type here. On first start the box makes its own Wi-Fi "X70-Joystick" (password x70head123).
  Join it, open http://192.168.4.1 and enter the same network the head is on.
  To talk straight to the head with no router, enter the head's own Wi-Fi "X70-Head" there.

  Updates: the "Update both now" button on the head's page updates this box too.
  Board: ESP32 Dev Module, Partition Scheme "Minimal SPIFFS (1.9MB APP with OTA)".
*/
#define FW_BUILD 0          // stamped by the automatic build - leave as it is
const char *FW_BASE = "https://github.com/bigmes-rgb/x70-head/releases/latest/download/";
const char *FW_FILE = "x70_joystick.bin";
const char *FW_SITE = "https://bigmes-rgb.github.io/x70-head/";   // the installer site: tried first, like the head does
const char *AP_NAME = "X70-Joystick";
const char *DEFAULT_PASS = "x70head123";   // device password until you change it on the box's page

// Stick directions are settings on the box's own page (http://x70joystick.local), not in this code.

#include <esp_wifi.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <HTTPUpdateServer.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <Update.h>
#include <esp_ota_ops.h>

const int PIN_A = 34;        // blue  (top sensor)
const int PIN_B = 35;        // green (side sensor)
const int PIN_BTN1 = 25;     // POWER button
const int PIN_BTN2 = 26;     // CW/CCW button
const int PIN_LED = 2;       // on-board LED: on = connected to Wi-Fi
const int HEAD_PORT = 52380;
const int MIN_SPAN = 250;    // smallest stick range believed before it has learned the real one (ADC counts)
const float JOY_DEAD = 0.09f; // a reading below this is the stick at rest; the head's dead band for the box is the same (JOY_BOX_DEAD)

WiFiUDP udp;
WiFiUDP cmdUdp;                          // the head tells the box to update on port 52379
String wifiSsid, wifiPass, wifiSsid2, wifiPass2, devPass;      // stored in the box (its own page)
bool apMode = false, updateRequested = false;
uint32_t wifiRestartAt = 0;
bool swapAxes = true, flipLR = false, flipUD = false;   // stick direction settings (box page)
bool trkInvert = false;                                 // false: CW/CCW button pressed in = face tracking allowed
bool trkWanted = true; uint32_t trkEdgeMs = 0;
IPAddress headIP;                        // learned from the head's answers, or looked up by name
uint32_t headAckMs = 0;                  // last time the head answered
int headBuild = -1;
String fwMsg = "";
WebServer web(80);
HTTPUpdateServer webUpdater;
Preferences prefs;

// lo / hi = learned travel each side of centre; bad = the sensor reads at a limit (a loose wire), okSince = back in range;
// last = the last three readings (from centre), which the range learns from; farLo / farHi = the furthest single
// reading each way, which tells a full push at the end of the scale from a loose wire
struct AxisIn { int pin; int centre; int lo; int hi; const char *key; const char *name; bool bad; uint32_t okSince; int last[3]; uint8_t n; int farLo, farHi; };
AxisIn A = {PIN_A, 2048, MIN_SPAN, MIN_SPAN, "a", "top", false, 0}, B = {PIN_B, 2048, MIN_SPAN, MIN_SPAN, "b", "side", false, 0};
struct Btn { int pin; bool last; uint32_t lastEvt, lastEdge; };
Btn b1 = {PIN_BTN1, false, 0, 0}, b2 = {PIN_BTN2, false, 0, 0};
uint32_t evtId = 0;
bool spanDirty = false; uint32_t spanDirtyMs = 0;
uint32_t stickUsedMs = 0;                // last time the stick was pushed (0 = not since power-up)

int readAvg(int pin) { long s = 0; for (int i = 0; i < 32; i++) s += analogRead(pin); return (int)(s / 32); }

void loadSpan(AxisIn &x) { String k = x.key; x.lo = prefs.getInt((k + "lo").c_str(), MIN_SPAN); x.hi = prefs.getInt((k + "hi").c_str(), MIN_SPAN); x.farLo = x.lo; x.farHi = x.hi; }
void saveSpan(const AxisIn &x) { String k = x.key; prefs.putInt((k + "lo").c_str(), x.lo); prefs.putInt((k + "hi").c_str(), x.hi); }

// A sensor reading at the very end of the scale (0 V or 3.3 V) is a broken 3V3 or GND wire, not the stick: it would
// otherwise drive the camera at full speed and teach the box a wrong range. That sensor then counts as centred and
// teaches nothing until it has read in range, at rest, for half a second. The other sensor keeps working.
// Some sticks do reach the end of the scale when pushed fully (the ESP32 reads anything above about 3.1 V as 4095 and
// anything below about 0.1 V as 0). So on a side where the box has already seen this stick come within RAIL_NEAR
// counts of the end, a reading at the end is a full push, as it always was; elsewhere it is a fault.
const int RAIL_LO = 20, RAIL_HI = 4075;      // ADC counts, average of 32 readings
const int RAIL_NEAR = 300;
uint8_t sensorFaults() { return (A.bad ? 1 : 0) | (B.bad ? 2 : 0); }   // as sent to the head: 1 top, 2 side
bool stickReaches(const AxisIn &x, int raw) {
  return raw > RAIL_HI ? x.centre + x.farHi >= RAIL_HI - RAIL_NEAR : x.centre - x.farLo <= RAIL_LO + RAIL_NEAR;
}

// Stick position from -1 to 1. Learns how far the stick goes each way (from readings it holds for three reads in a row).
float readAxis(AxisIn &x) {
  const int raw = readAvg(x.pin), d = raw - x.centre;
  const uint32_t now = millis();
  if ((raw < RAIL_LO || raw > RAIL_HI) && (x.bad || !stickReaches(x, raw))) {
    if (!x.bad) { x.bad = true; Serial.printf("The %s sensor reads %d, at the end of the scale: a loose wire? Ignored for now.\n", x.name, raw); }
    x.okSince = 0; x.last[0] = x.last[1] = x.last[2] = 0;
    return 0;
  }
  if (x.bad) {
    const float v = d >= 0 ? (float)d / (x.hi * 0.97f) : (float)d / (x.lo * 0.97f);
    if (fabsf(v) > 0.045f) { x.okSince = 0; return 0; }          // back in range, but only trusted from rest
    if (x.okSince == 0) x.okSince = now | 1;
    if ((int32_t)(now - x.okSince) < 500) return 0;
    x.bad = false; Serial.printf("The %s sensor reads normally again\n", x.name);
  }
  if (d > x.farHi) x.farHi = d;
  if (-d > x.farLo) x.farLo = -d;
  // The range grows only to a reading the stick held for three reads in a row (75 ms): one noise spike at a full push
  // used to widen it for good, and full stick then gave less than full speed.
  x.last[x.n] = d; x.n = (x.n + 1) % 3;
  const int a0 = x.last[0], a1 = x.last[1], a2 = x.last[2];
  const int least = a0 < a1 ? (a0 < a2 ? a0 : a2) : (a1 < a2 ? a1 : a2), most = a0 > a1 ? (a0 > a2 ? a0 : a2) : (a1 > a2 ? a1 : a2);
  if (least > x.hi)  { x.hi = least;  spanDirty = true; spanDirtyMs = millis(); }
  if (-most > x.lo)  { x.lo = -most;  spanDirty = true; spanDirtyMs = millis(); }
  float v = d >= 0 ? (float)d / (x.hi * 0.97f) : (float)d / (x.lo * 0.97f);     // full output just before the mechanical end
  return constrain(v, -1.0f, 1.0f);
}

void sendTo(IPAddress to, const char *msg) { udp.beginPacket(to, HEAD_PORT); udp.write((const uint8_t *)msg, strlen(msg)); udp.endPacket(); }
bool headKnown() { return headIP[0] != 0; }
void sendToHead(const char *msg) {            // straight to the head once its address is known...
  if (headKnown()) sendTo(headIP, msg);
  if (!headKnown() || millis() - headAckMs > 5000) {   // ...and to everyone on the network while it is not answering
    IPAddress bc = WiFi.localIP(); bc[3] = 255; sendTo(bc, msg);
  }
}
void sendEvent(const char *what) {            // sent three times in case one is lost; the head acts once per id
  char m[32]; snprintf(m, sizeof m, "B,%lu,%s", (unsigned long)++evtId, what);
  for (int i = 0; i < 3; i++) { sendToHead(m); delay(15); }
  Serial.printf("button -> %s\n", what);
}

// Works for push-and-release buttons and for click-in / click-out buttons: one press = one action.
bool pressed(Btn &b) {
  bool now = digitalRead(b.pin) == LOW;
  if (now == b.last) return false;
  uint32_t t = millis();
  if (t - b.lastEdge < 60) return false;      // contact bounce
  bool quickRelease = !now && (t - b.lastEvt < 1500);
  b.last = now; b.lastEdge = t;
  if (quickRelease) return false;             // the release of a normal press is not a second press
  b.lastEvt = t;
  return true;
}

const char WAITPAGE[] PROGMEM = R"HTML(<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><title>X70</title>
<style>body{margin:0;background:#14171c;color:#e8ecf1;font:16px -apple-system,Segoe UI,Roboto,sans-serif;display:flex;min-height:100vh;align-items:center;justify-content:center}
.c{width:min(88vw,360px);background:#1b2027;border:1px solid #3a4452;border-radius:16px;padding:22px}h2{margin:0 0 12px;font-size:18px;display:flex;gap:10px;align-items:center}
i{width:18px;height:18px;border-radius:50%;border:2px solid #4fc3f7;border-top-color:transparent;animation:s .8s linear infinite;flex:none}
p{color:#9aa5b4;font-size:14px;line-height:1.45}@keyframes s{to{transform:rotate(360deg)}}</style>
<div class=c><h2><i></i><span>%HEAD%</span></h2><p id=m>This page comes back by itself. Nothing to do.</p><p id=n hidden>%NOTE%</p></div>
<script>var t0=Date.now(),g=function(i){return document.getElementById(i)};setTimeout(function k(){var c=new AbortController();setTimeout(function(){c.abort()},2000);
fetch('%PING%',{signal:c.signal,cache:'no-store'}).then(function(r){if(r.ok)location.replace('/');else throw 0}).catch(function(){var s=Math.round((Date.now()-t0)/1000);
g('m').textContent='Waiting for it to come back: '+s+' s';if(s>%LATE%)g('n').hidden=false;setTimeout(k,2000)})},6000)</script>)HTML";
String waitPage(const char *head, const char *note, const char *ping, int late) {
  String h = FPSTR(WAITPAGE); h.replace("%HEAD%", head); h.replace("%NOTE%", note); h.replace("%PING%", ping); h.replace("%LATE%", String(late)); return h;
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
// No Wi-Fi at power-up (a router switched on with the box can take a minute or two longer to start): the box keeps
// its own network X70-Joystick up and tries the saved networks again every 25 s, each try up to 15 s, taking turns
// when there are two. Never while a phone is on X70-Joystick: a try makes the radio hop channels, which would cut it
// off. Once joined, X70-Joystick is switched off and the box runs as if it had joined at power-up. Never waits.
const uint32_t WIFI_RETRY_MS = 25000, WIFI_TRY_MS = 15000;
void wifiRetry(uint32_t now) {
  static uint32_t tryStart = now; static int turn = 0;
  const wifi_mode_t m = WiFi.getMode();
  if (!apMode || (m != WIFI_AP && m != WIFI_AP_STA) || (!wifiSsid.length() && !wifiSsid2.length())) return;
  if (m == WIFI_AP_STA) {                                                  // a try is running
    if (WiFi.status() == WL_CONNECTED) {
      WiFi.mode(WIFI_STA); apMode = false;
      Serial.printf("Wi-Fi joined %lu s after power-up. Box page: http://%s  (or http://x70joystick.local)\n", (unsigned long)(now / 1000), WiFi.localIP().toString().c_str());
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

// A new build is kept only once it runs: after an update it is on trial, and if it crashes, hangs or loses power before
// it is kept, the next start-up goes back to the build before it by itself. Kept after a minute of normal running with
// a Wi-Fi up (the church's or its own), and always just before a restart or another update (either would undo it).
bool otaTrial = false;
extern "C" bool verifyRollbackLater() { return true; }   // the start-up code leaves the keeping to otaKeep()
void otaKeep(const char *why) {
  if (!otaTrial) return;
  otaTrial = false;
  esp_err_t e = esp_ota_mark_app_valid_cancel_rollback();
  Serial.printf("Build %d kept: %s%s\n", FW_BUILD, why, e == ESP_OK ? "" : " (could not record it)");
}
void otaStart() {                              // on trial now? Or was a new build just undone (said once, on the box page)?
  const esp_partition_t *run = esp_ota_get_running_partition(), *bad = esp_ota_get_last_invalid_partition();
  esp_ota_img_states_t st; esp_app_desc_t d;
  otaTrial = run && esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
  if (otaTrial) { Serial.printf("New build %d on trial: kept after a minute of normal running\n", FW_BUILD); return; }
  if (!bad || esp_ota_get_partition_description(bad, &d) != ESP_OK) return;
  char id[17]; for (int i = 0; i < 8; i++) snprintf(id + 2 * i, 3, "%02x", d.app_elf_sha256[i]);
  if (prefs.getString("otabad", "") == id) return;
  prefs.putString("otabad", id);
  fwMsg = String("The new build stopped in its first minute (a crash, or the power went off), so the box went back to build ") + FW_BUILD + ".";
  Serial.println(fwMsg);
}
// The box starts the build its last update chose (see the head's slotCheck): if it runs the other half of its flash,
// it restarts once into the chosen one; if that happens again, it is left as it is and said on the box's page.
RTC_NOINIT_ATTR uint32_t slotRetry;
const uint32_t SLOT_RETRY = 0x5107A11Du;
void slotCheck() {
  const esp_partition_t *run = esp_ota_get_running_partition(), *boot = esp_ota_get_boot_partition();
  esp_app_desc_t d; esp_ota_img_states_t st;
  bool wrong = run && boot && run->address != boot->address && esp_ota_get_partition_description(boot, &d) == ESP_OK &&
               !(esp_ota_get_state_partition(boot, &st) == ESP_OK && (st == ESP_OTA_IMG_INVALID || st == ESP_OTA_IMG_ABORTED));
  Serial.printf("Flash: runs %s, chosen %s\n", run ? run->label : "?", boot ? boot->label : "?");
  if (!wrong) { slotRetry = 0; return; }
  if (slotRetry == SLOT_RETRY) { slotRetry = 0; fwMsg = String("The box started ") + run->label + " although " + boot->label + " holds its newest build, twice: left as it is."; return; }
  slotRetry = SLOT_RETRY;
  Serial.println(F("Started the other half of the flash than the one chosen: restarting into it"));
  delay(200);
  ESP.restart();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BTN1, INPUT_PULLUP); pinMode(PIN_BTN2, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_A, ADC_11db); analogSetPinAttenuation(PIN_B, ADC_11db);
  prefs.begin("x70joy", false);
  otaStart();
  slotCheck();
  loadSpan(A); loadSpan(B);
  delay(800);
  long ca = 0, cb = 0; for (int i = 0; i < 20; i++) { ca += readAvg(PIN_A); cb += readAvg(PIN_B); delay(20); }
  A.centre = ca / 20; B.centre = cb / 20;
  // The stick's rest position is remembered. If this start-up reads something clearly different (the stick is being
  // held, or the box restarted from a power dip and the sensors have not settled), the remembered position is used,
  // so the box can never start up believing that "pushed" is "at rest" and send the head off by itself.
  {
    int sa = prefs.getInt("ca", -1), sb = prefs.getInt("cb", -1);
    bool plausible = A.centre > 300 && A.centre < 3800 && B.centre > 300 && B.centre < 3800;
    if (sa > 0 && sb > 0 && (!plausible || abs(A.centre - sa) > 160 || abs(B.centre - sb) > 160)) {
      Serial.printf("Rest position at start-up looks wrong (%d, %d): using the remembered one (%d, %d)\n", A.centre, B.centre, sa, sb);
      A.centre = sa; B.centre = sb;
    } else if (plausible && (sa < 0 || abs(A.centre - sa) > 12 || abs(B.centre - sb) > 12)) {
      prefs.putInt("ca", A.centre); prefs.putInt("cb", B.centre);
    }
  }
  b1.last = digitalRead(PIN_BTN1) == LOW; b2.last = digitalRead(PIN_BTN2) == LOW;
  // (read before it is used: until build 66 a box with "Reverse this button" on reported the switch the wrong way
  // round after every restart, until the switch was moved)
  trkInvert = prefs.getBool("trkinv", false);
  trkWanted = b2.last != trkInvert;
  evtId = esp_random() & 0xFFFFF;
  Serial.printf("\n=== X70 joystick box ===\nCentre: top sensor %d, side sensor %d (expect roughly 1500 to 2600)\n", A.centre, B.centre);
  if (A.centre < 300 || A.centre > 3800 || B.centre < 300 || B.centre > 3800)
    Serial.println(F("A centre reading is far off: check that sensor's three wires (3V3 / signal / GND)."));
  wifiSsid = prefs.getString("ssid", ""); wifiPass = prefs.getString("wpass", ""); wifiSsid2 = prefs.getString("ssid2", ""); wifiPass2 = prefs.getString("wpass2", ""); devPass = prefs.getString("dpass", DEFAULT_PASS);
  swapAxes = prefs.getBool("swap", true); flipLR = prefs.getBool("flx", false); flipUD = prefs.getBool("fly", false);
  Serial.printf("Build %d\n", FW_BUILD);
  WiFi.setHostname("x70joystick");
  joinSavedWifi();
  if (WiFi.status() != WL_CONNECTED) {
    apMode = true; WiFi.mode(WIFI_AP); WiFi.softAP(AP_NAME, devPass.c_str());
    Serial.printf("No Wi-Fi yet. Join the Wi-Fi \"%s\" (password %s), then open http://192.168.4.1\n", AP_NAME, devPass.c_str());
  } else Serial.printf("Connected. Box page: http://%s  (or http://x70joystick.local)\n", WiFi.localIP().toString().c_str());
  ArduinoOTA.setHostname("x70joystick");
  ArduinoOTA.setPassword(devPass.c_str());
  ArduinoOTA.onStart([]() { otaKeep("an update starts"); });
  Update.onProgress([](size_t done, size_t) { if (done == 0) otaKeep("an update starts"); });   // a .bin uploaded on /update
  ArduinoOTA.begin();
  cmdUdp.begin(52379);
  web.on("/", []() {
    String h = F("<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'><body style='font:16px sans-serif;max-width:420px;margin:auto;padding:16px'><h3>X70 joystick box</h3><p>Build ");
    h += FW_BUILD; h += apMode ? F(" &middot; not on a Wi-Fi yet") : F(" &middot; connected");
    h += (headAckMs && millis() - headAckMs < 6000) ? F(" &middot; head answering") : F(" &middot; head NOT answering");
    if (fwMsg.length()) { h += "<br>"; h += fwMsg; }
    for (AxisIn *x : {&A, &B}) if (x->bad) { h += F("<br><b>The "); h += x->name; h += F(" stick sensor reads at the end of its scale, as a loose wire would. That part of the stick is ignored until it reads normally: check its three wires.</b>"); }
    h += F("</p><p><b>Stick directions</b> (tap to change, works straight away)<br>"
           "<a href='/dir?k=swap'>Swap left/right with up/down</a><br><a href='/dir?k=flx'>Reverse left/right</a><br><a href='/dir?k=fly'>Reverse up/down</a>");
    h += F("</p><p><b>Face tracking button (CW/CCW)</b><br>Now: tracking ");
    h += trkWanted ? F("allowed") : F("blocked");
    h += F("<br><a href='/dir?k=trk'>Reverse this button</a>");
    h += F("</p><p><b>Addresses</b><br>This box: ");
    h += apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
    h += F("<br>Head: ");
    if (headKnown()) { h += F("<a href='http://"); h += headIP.toString(); h += F("/'>"); h += headIP.toString(); h += F("</a>"); } else h += F("not found yet");
    h += F("</p><form method=post action=/wifisave><i>Easier: set the Wi-Fi on the head's page; it passes it on to this box.</i><br><br>Wi-Fi name (same as the head)<br><input name=s style='width:100%;font-size:16px' value='");
    h += wifiSsid;
    h += F("'><br><br>Wi-Fi password (leave empty to keep)<br><input name=p type=password style='width:100%;font-size:16px'><br><br><b>Second network (optional)</b>, for example the church if the first is home. It joins whichever is in range.<br>Wi-Fi name 2<br><input name=s2 style='width:100%;font-size:16px' value='");
    h += wifiSsid2;
    h += F("'><br><br>Wi-Fi password 2 (leave empty to keep)<br><input name=p2 type=password style='width:100%;font-size:16px'><br><br>"
           "Device password (leave empty to keep)<br><input name=d style='width:100%;font-size:16px'><br><br>"
           "<button style='font-size:16px;padding:10px 20px'>Save and restart</button></form>"
           "<p><a href='/fwgo' onclick=\"return confirm('Updating stops the stick for about a minute while the box downloads and restarts. Not during a service.')\">Update this box from GitHub</a> &middot; <a href='/update'>Upload a .bin by hand</a></p>");
    web.send(200, "text/html", h);
  });
  web.on("/dir", []() {
    String k = web.arg("k");
    if (k == "swap") { swapAxes = !swapAxes; prefs.putBool("swap", swapAxes); }
    if (k == "flx")  { flipLR = !flipLR; prefs.putBool("flx", flipLR); }
    if (k == "fly")  { flipUD = !flipUD; prefs.putBool("fly", flipUD); }
    if (k == "trk")  { trkInvert = !trkInvert; prefs.putBool("trkinv", trkInvert); trkWanted = b2.last != trkInvert; sendEvent(trkWanted ? "T,1" : "T,0"); }
    web.sendHeader("Location", "/"); web.send(302, "text/plain", "");
  });
  web.on("/wifisave", HTTP_POST, []() {
    String s = web.arg("s"), p = web.arg("p"), d = web.arg("d");
    s.trim();
    String s2 = web.arg("s2"), p2 = web.arg("p2"); s2.trim();
    if (s.length()) { prefs.putString("ssid", s); if (p.length() || s != wifiSsid) prefs.putString("wpass", p); }
    if (web.hasArg("s2")) { prefs.putString("ssid2", s2); if (p2.length() || s2 != wifiSsid2) prefs.putString("wpass2", p2); }   // empty name = forget network 2
    if (d.length() >= 8) prefs.putString("dpass", d);
    web.send(200, "text/html", waitPage("Saved. The joystick box is restarting", "Still not back? If you moved it to a different Wi-Fi, put this phone or PC on that Wi-Fi and open x70joystick.local. If the name or password was wrong, join the Wi-Fi called X70-Joystick and open 192.168.4.1 to correct it.", "/", 45));
    delay(800); otaKeep("restart for new Wi-Fi details"); ESP.restart();
  });
  web.on("/fwgo", []() { updateRequested = true; web.send(200, "text/html", waitPage("Updating the joystick box", "This is taking longer than normal. Leave it powered, then open x70joystick.local again.", "/", 150)); });
  webUpdater.setup(&web, "/update", "admin", devPass.c_str());
  web.begin();
}

void selfUpdate() {                            // downloads and installs the newest joystick firmware, then restarts
  otaKeep("an update starts");                 // never once the new build is written: that would keep it untried
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(true);             // a written build restarts the box into it at once
  sendToHead("J,0.000,0.000");
  // Up to 4 tries: the installer site first (one host, no redirect), then GitHub's release link, in turn. On 16 Dec
  // the box's update kept failing with the release link alone, and said why only on its own page.
  String err;
  for (int attempt = 1; attempt <= 4; attempt++) {
    WiFiClientSecure c; c.setInsecure();
    c.setHandshakeTimeout(15);                 // seconds; a stalled secure connection otherwise holds the box for 2 minutes
    String url = (attempt % 2) ? String(FW_SITE) + FW_FILE + "?t=" + String(esp_random()) : String(FW_BASE) + FW_FILE;
    httpUpdate.update(c, url);                 // comes back only if it failed
    char tls[64] = ""; int te = c.lastError(tls, sizeof tls);
    err = httpUpdate.getLastErrorString(); if (te) { err += " / "; err += tls; }
    Serial.printf("Update try %d failed: %s\n", attempt, err.c_str());
    delay(3000);
  }
  fwMsg = "Update failed after 4 tries: " + err;
  Serial.println(fwMsg);
  char m[96]; snprintf(m, sizeof m, "F,%.80s (free %u KB)", err.c_str(), (unsigned)(ESP.getFreeHeap() / 1024));
  for (int i = 0; i < 3; i++) { sendToHead(m); delay(15); }   // the head logs it: it reaches the OBS window and the reports
}

void loop() {
  static uint32_t lastSend = 0, lastPrint = 0, lastTry = 0, bothSince = 0, lastBeat = 0, lastLookup = 0;
  static bool wasMoving = false, stickBusy = false; static int zerosLeft = 0;
  uint32_t now = millis();
  ArduinoOTA.handle();
  web.handleClient();
  wifiRetry(now);
  bool wifi = !apMode && WiFi.status() == WL_CONNECTED;
  // slow blink = looking for Wi-Fi, fast blink = setup mode, flicker = a stick sensor reads at the end of its scale
  digitalWrite(PIN_LED, wifi ? (sensorFaults() ? (now / 50) % 2 : HIGH) : (now / (apMode ? 120 : 300)) % 2);
  if (!apMode && !wifi && now - lastTry > 8000) { lastTry = now; WiFi.reconnect(); }
  static uint8_t faultsSent = 0;
  if (wifi && (now - lastBeat > 2000 || sensorFaults() != faultsSent)) {                  // "I'm here, build N, tracking switch, sensor faults"
    lastBeat = now; faultsSent = sensorFaults();
    char m[24]; snprintf(m, sizeof m, "H,%d,%d,%d", FW_BUILD, trkWanted ? 1 : 0, (int)faultsSent); sendToHead(m);
  }
  if (cmdUdp.parsePacket() > 0) {
    char b[360]; int n = cmdUdp.read((uint8_t *)b, sizeof b - 1); b[n > 0 ? n : 0] = 0;
    cmdUdp.clear();                                  // (a longer packet's rest: left there, no other would ever come in)
    // Orders that change the box (update, Wi-Fi details, stick directions) are taken only from the head it works with,
    // once that head is known: any other device on the church network is ignored.
    const bool fromHead = !headKnown() || cmdUdp.remoteIP() == headIP;
    if (!fromHead && b[0] != 'A') { /* not our head: ignore */ }
    else if (b[0] == 'U' && b[1] == 0) {                                        // the head says: update yourself
      // Not while the stick is in use: it does nothing for the minute an update takes. The head asks again later.
      if (stickUsedMs != 0 && now - stickUsedMs < 10000) Serial.println(F("Update asked for while the stick is in use: not now"));
      else updateRequested = true;
    }
    else if (b[0] == 'W' && b[1] == '\t' && wifiRestartAt == 0) {             // the head passes on its Wi-Fi details and device password
      String f[5]; int k = 0; for (char *q = b + 2; *q && k < 5; q++) { if (*q == '\t') k++; else f[k] += *q; }
      if (k == 4 && f[0].length()) {
        prefs.putString("ssid", f[0]); prefs.putString("wpass", f[1]); prefs.putString("ssid2", f[2]); prefs.putString("wpass2", f[3]);
        if (f[4].length() >= 8) prefs.putString("dpass", f[4]);
        wifiRestartAt = now + 1500;
      }
    }
    else if (b[0] == 'F' && b[1] == '\t' && b[3] == '\t') {                   // the head's guided setup: turn one stick direction round
      static int lastFlip = -1; int id = atoi(b + 4);                          // sent several times; act once
      if (id != lastFlip) { lastFlip = id; if (b[2] == 'U') { flipUD = !flipUD; prefs.putBool("fly", flipUD); } else { flipLR = !flipLR; prefs.putBool("flx", flipLR); } }
    }
    else if (b[0] == 'A') { headIP = cmdUdp.remoteIP(); headAckMs = now; headBuild = atoi(b + 2); }   // the head answered a heartbeat
  }
  // head not answering: look it up by its name (x70head.local). Only while the stick is at rest, it takes a moment.
  if (wifi && !stickBusy && (headAckMs == 0 || now - headAckMs > 10000) && (lastLookup == 0 || now - lastLookup > 15000)) {
    lastLookup = now;
    IPAddress ip = MDNS.queryHost("x70head", 1500);
    if (ip[0] != 0) { headIP = ip; Serial.printf("Found the head by name at %s\n", ip.toString().c_str()); }
  }
  if (wifiRestartAt != 0 && (int32_t)(now - wifiRestartAt) >= 0) { otaKeep("restart for new Wi-Fi details"); ESP.restart(); }
  if (otaTrial && now > 60000UL && (wifi || apMode)) otaKeep("ran normally for a minute");
  if (updateRequested && wifi) {
    updateRequested = false; selfUpdate();
    // It failed (else the box has restarted). The head sends its order several times over, and those copies waited
    // in the queue: each started another four tries, and the stick did nothing for all of them.
    for (int i = 0; i < 16 && cmdUdp.parsePacket() > 0; i++) {}
  }

  if (now - lastSend >= 25) {                                     // 40 times a second, for a quick response
    lastSend = now;
    float a = readAxis(A), b = readAxis(B);
    float x = swapAxes ? a : b, y = swapAxes ? b : a;           // side sensor = left/right, top sensor = up/down
    if (flipLR) x = -x;
    if (flipUD) y = -y;
    // Steady readings: the sensors flicker a little, and near the rest position that flicker used to switch the
    // stick between "pushed" and "let go" many times a second, which the camera showed as a jittery slow pan.
    // The reading is smoothed, and "pushed" starts a little further out than where "let go" ends.
    static float fx = 0, fy = 0; static bool pushed = false;
    fx += 0.55f * (x - fx); fy += 0.55f * (y - fy); x = fx; y = fy;
    float mag = fmaxf(fabsf(x), fabsf(y));
    if (pushed ? mag < 0.045f : mag > JOY_DEAD) pushed = !pushed;
    // A stick that comes to rest a little off its centre must count as let go, or the head keeps "joystick in hand"
    // and face tracking stays off. Pushed but inside the dead band for 1 s: let go. Pushed less than twice the dead
    // band (the head barely moves there) and held still for 10 s: let go, and pushed again only once it moves on
    // from there or comes back to the centre.
    static uint32_t inBandSince = 0, stillSince = 0; static float sx = 0, sy = 0, rx = 0, ry = 0; static bool offRest = false;
    if (offRest && (mag < 0.045f || fmaxf(fabsf(x - rx), fabsf(y - ry)) > JOY_DEAD)) offRest = false;
    if (offRest) pushed = false;
    if (!pushed || mag >= JOY_DEAD) inBandSince = 0;
    else if (inBandSince == 0) inBandSince = now | 1;
    else if (now - inBandSince >= 1000) pushed = false;
    if (!pushed || mag >= 2 * JOY_DEAD || fmaxf(fabsf(x - sx), fabsf(y - sy)) > 0.04f) { sx = x; sy = y; stillSince = now; }
    else if (now - stillSince >= 10000) { pushed = false; offRest = true; rx = x; ry = y; Serial.println(F("The stick rests a little off its centre: counted as let go")); }
    bool moving = pushed;
    // After start-up, and after the Wi-Fi comes back, nothing is sent until the stick has been seen at rest for half
    // a second. A stick that reads "pushed" at that moment is a fault, not a command.
    static bool armed = false; static uint32_t restSince = 0; static bool wifiWas = false;
    if (wifi && !wifiWas) { armed = false; restSince = 0; radioAwake(); }
    wifiWas = wifi;
    if (!armed) {
      if (moving) restSince = 0;
      else { if (restSince == 0) restSince = now; if (now - restSince >= 500) armed = true; }
      moving = false;
    }
    if (wasMoving && !moving) zerosLeft = 10;                      // tell the head clearly that the stick was let go
    if (wifi && (moving || zerosLeft > 0)) {
      char m[32]; snprintf(m, sizeof m, "J,%.3f,%.3f", moving ? x : 0.0f, moving ? y : 0.0f);
      sendToHead(m);
      if (!moving) zerosLeft--;
    }
    wasMoving = moving; stickBusy = moving || zerosLeft > 0;
    if (moving) stickUsedMs = now;
    if (now - lastPrint > 500) { lastPrint = now; Serial.printf("x %+.2f  y %+.2f  %s  %s\n", x, y, wifi ? "wifi ok" : "NO WIFI",
                                                                  (headAckMs && now - headAckMs < 6000) ? "head ok" : "HEAD NOT ANSWERING"); }
  }
  if (spanDirty && now - spanDirtyMs > 3000) { spanDirty = false; saveSpan(A); saveSpan(B); }   // remember the learned range

  bool p1 = pressed(b1);
  if (wifi && p1) sendEvent("P,0");                               // POWER button: go to preset 1
  // CW/CCW button is a switch: pressed in = face tracking allowed, out = blocked (reversible on the box page)
  bool in2 = digitalRead(PIN_BTN2) == LOW;
  if (in2 != b2.last && now - trkEdgeMs > 60) {
    b2.last = in2; trkEdgeMs = now; trkWanted = in2 != trkInvert;
    if (wifi) sendEvent(trkWanted ? "T,1" : "T,0");
  }
  // Forget the learned range: both buttons pressed at the same moment (within 1 s) and held 5 s. Both presses must be
  // new, so a thumb resting on POWER, a button left clicked in or the CW/CCW switch left in (tracking allowed) never
  // starts it, and a button already down at power-up never counts. Once per press.
  static uint32_t down1 = 1, down2 = 1;           // when each button went down; 0 = up, 1 = down since power-up or already used
  const bool d1 = digitalRead(PIN_BTN1) == LOW, d2 = digitalRead(PIN_BTN2) == LOW;
  down1 = !d1 ? 0 : down1 != 0 ? down1 : (now | 2);
  down2 = !d2 ? 0 : down2 != 0 ? down2 : (now | 2);
  const bool together = down1 > 1 && down2 > 1 && abs((int32_t)(down1 - down2)) < 1000;
  if (!together) bothSince = now;
  else if (now - bothSince > 5000) {
    down1 = down2 = 1; A.lo = A.hi = B.lo = B.hi = MIN_SPAN; A.farLo = A.farHi = B.farLo = B.farHi = MIN_SPAN; saveSpan(A); saveSpan(B);
    Serial.println(F("Stick range forgotten. Push it fully each way once and hold it there a moment."));
  }
}
