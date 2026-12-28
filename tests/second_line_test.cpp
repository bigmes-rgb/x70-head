// See second_line_test.sh.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

static int failures = 0;
static void check(bool ok, const char *what) { printf("  [%s] %s\n", ok ? " ok " : "FAIL", what); failures += !ok; }

// ---- what the sketch needs
static uint32_t clock_ms = 100000;
uint32_t millis() { return clock_ms; }
struct IP { struct S { const char *c_str() const { return "10.0.0.2"; } }; S toString() const { return S(); } };
struct Client {
  bool up = false; std::string in;
  explicit operator bool() const { return up; }
  bool connected() const { return up; }
  void stop() { up = false; in.clear(); }
  void setNoDelay(bool) {}
  int available() const { return (int)in.size(); }
  uint8_t read() { uint8_t b = (uint8_t)in[0]; in.erase(0, 1); return b; }
  IP remoteIP() const { return IP(); }
  int fd() const { return 0; }
};
struct Server { bool waiting = false; bool hasClient() { return waiting; } Client accept() { waiting = false; Client c; c.up = true; return c; } };
// NetworkUdp.cpp of the ESP32 core 3.3.12: parsePacket() gives nothing while rx_buffer is there; read() removes it only
// when the whole packet has been read
struct Udp {
  std::deque<std::string> wire; std::string rx; bool has = false; std::vector<std::string> sent; std::string out;
  int parsePacket() { if (has || wire.empty()) return 0; rx = wire.front(); wire.pop_front(); has = true; return (int)rx.size(); }
  int read(uint8_t *b, size_t n) { if (!has) return 0; size_t k = rx.size() < n ? rx.size() : n; memcpy(b, rx.data(), k); rx.erase(0, k); if (rx.empty()) has = false; return (int)k; }
  void clear() { has = false; rx.clear(); }
  IP remoteIP() { return IP(); }
  int remotePort() { return 5000; }
  void beginPacket(IP, int) { out.clear(); }
  void write(const uint8_t *b, size_t n) { out.append((const char *)b, n); }
  void endPacket() { sent.push_back(out); }
};
typedef Client WiFiClient;
Udp viscaUdp; Client viscaClient; Server viscaTcp;
struct Axis { float viscaCmd = 0; } pan, tilt;
bool obsUp = false, viscaDrove = false;
uint32_t obsReplaced = 0, obsDropped = 0, obsKicked = 0, viscaUdpMs = 0;
template<class... A> void ev(const char *, A...) {}
#define MSG_DONTWAIT 0
int lwip_send(int, const void *, int n, int) { return n; }
int viscaHandle(const uint8_t *p, int n, uint8_t *o)   // 'D' speed: a speed command; anything else: a question
{
  if (n >= 2 && p[0] == 'D') { pan.viscaCmd = p[1]; viscaDrove = true; }
  o[0] = 0x90; o[1] = 0xFF; return 2;
}
#include "poll.inc"

static std::string pkt(const std::string &body) { std::string s("\x01\x00\x00\x00\x00\x00\x00\x01", 8); return s + body; }
static void turn(int n = 1) { while (n--) { viscaPoll(); clock_ms++; } }

int main()
{
  printf("stray packets on the second line\n");
  for (int size : {1, 5, 8, 41, 60, 400}) {
    pan.viscaCmd = 0; viscaUdp.sent.clear();
    viscaUdp.wire.push_back(std::string((size_t)size, 'x'));
    viscaUdp.wire.push_back(pkt("D\x07\xFF"));
    turn(3);
    char w[80]; snprintf(w, sizeof w, "after one of %d bytes the next speed still gets in, and is answered", size);
    check(pan.viscaCmd == 7 && viscaUdp.sent.size() == 1, w);
  }
  printf("a queue after a Wi-Fi hiccup\n");
  for (int i = 1; i <= 6; i++) viscaUdp.wire.push_back(pkt(std::string("D") + (char)i + "\xFF"));
  turn(1);
  check(pan.viscaCmd == 6 && viscaUdp.wire.empty(), "all in one turn, the newest speed counts");
  printf("the tracker's TCP connection\n");
  viscaTcp.waiting = true; turn();
  check(obsUp, "connects");
  viscaUdp.wire.push_back(pkt("D\x09\xFF")); turn();
  clock_ms += 40; viscaTcp.waiting = true; turn();
  check(pan.viscaCmd == 9, "comes anew while the speeds come in over UDP: no brake");
  viscaUdp.wire.push_back(pkt("D\x09\xFF")); turn(); clock_ms += 40; viscaClient.up = false; turn();
  check(pan.viscaCmd == 9 && !obsUp, "goes away while the speeds come in over UDP: no brake");
  viscaTcp.waiting = true; turn(); viscaClient.in = "D\x05\xFF"; turn();
  check(pan.viscaCmd == 5, "speeds over TCP");
  clock_ms += 1000; viscaClient.up = false; turn();
  check(pan.viscaCmd == 0, "goes away and nothing comes over UDP: stops at once");
  viscaTcp.waiting = true; turn(); viscaUdp.wire.push_back(pkt("D\x05\xFF")); turn(); clock_ms += 300; viscaClient.up = false; turn();
  check(pan.viscaCmd == 0, "goes away 0.3 s after the last speed over UDP: stops at once");
  viscaUdp.wire.push_back(pkt("Q\xFF")); viscaTcp.waiting = true; turn(); viscaClient.in = "D\x05\xFF"; turn(); viscaUdp.wire.push_back(pkt("Q\xFF")); turn(); viscaClient.up = false; turn();
  check(pan.viscaCmd == 0, "only questions over UDP do not count as speeds: stops at once");
  printf("%s: %d failed\n", failures ? "FAILED" : "PASSED", failures);
  return failures != 0;
}
