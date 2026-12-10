// PC test of the joystick feel: x70_head/x70_joystick_feel.h, the code the head runs for the stick on its page, the
// stick in OBS's X70 Head window and the joystick box. It drives the real header the way motionTick does (a 10 ms tick,
// the target capped by capSps, a stop below 1 step/s) with the joystick box's 25 ms stick block or the page's requests
// in front, and checks:
//   - the speed never steps: jerk and acceleration stay within their limits on a full flick, letting go, small
//     corrections, a reversal and a deadman stop (the box goes quiet), at every Smoothness and joystick speed;
//   - full stick reaches jsc x 2 picture widths a second (still capped by the top speed);
//   - nothing moves at rest or with a thumb resting at the dead band's edge, with noise;
//   - letting go and the deadman stop promptly, with no backwards step;
//   - tracking moves are untouched: in x70_head.ino the header is used only by the sticks.
// Build and run from the repository root (the CI workflows do this before compiling):
//   g++ -std=c++17 -O2 -Wall -Wextra -Werror tests/joystick_feel_test.cpp -o joystick_feel_test
//   ./joystick_feel_test x70_head/x70_head.ino
#include "../x70_head/x70_joystick_feel.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <random>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

static int fails = 0, passes = 0;
static void check(bool ok, const char *what, const char *fmt = "", ...)
{
	char detail[200] = "";
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(detail, sizeof detail, fmt, ap);
	va_end(ap);
	printf("%s  %s%s%s\n", ok ? "ok  " : "FAIL", what, detail[0] ? ": " : "", detail);
	(ok ? passes : fails)++;
}

// The owner's head (docs/HANDOFF.md): pan gear 4.22 motor turns per camera turn, 128 microsteps, top speed 30 RPM.
const float STEPS_PER_TURN = 200.0f * 128.0f;
const float GEAR = 4.22f;
const float K = GEAR * STEPS_PER_TURN / 360.0f;            // motor steps per camera degree (300)
const float CAP_30RPM = 30.0f / 60.0f * STEPS_PER_TURN;     // capSps at 30 RPM, steps/s
const float JOY_BOX_DEAD = 0.09f, PAGE_DEAD = 0.06f;        // as in x70_head.ino / x70_joystick.ino
const uint32_t DEADMAN_MS = 600;
const float TOL = 1.001f;                                    // float rounding

struct Setup
{
	float jsc = 0.5f, ramp = 1.0f, width = 9.0f, cap = CAP_30RPM, dt = 0.01f;
	bool box = true;           // the joystick box (25 ms packets, its smoothing and push / let-go) or the page (100 ms)
	float silent_from = 1e9f;  // the stick goes quiet from then (s): Wi-Fi lost, page closed
	float noise = 0.0f;        // uniform noise on every reading, share of the stick's travel
	unsigned seed = 1;
};

struct Result
{
	float top = 0, vmax = 0, vmin = 0;       // speed at the end of the hold, highest, lowest (steps/s)
	float jerk = 0, acc_up = 0, acc = 0;     // highest jerk (steps/s^3), acceleration speeding up / at all (steps/s^2)
	float jerk_end = 0;                      // highest jerk as the speed comes to rest on the wanted speed (the last tick)
	float stop_t = 0, off_t = 0;             // after the stop time: until under 0.05 deg/s for good, until the motor stops (s)
	float travel = 0, back = 0;              // ... travel (steps), highest backwards speed (steps/s)
	float t90 = -1;                          // first time at 90 % of full stick (s)
	int starts = 0;                          // the motor started from standstill
	x70joy::limits L;
};

// One run: stick(t) is the stick's true position (-1..1). The box reads it every 25 ms (smoothing 0.55, pushed above
// its dead band, let go below 0.045, ten zeros after letting go, nothing at rest); the page sends what it has every
// 100 ms while it is held and one 0 when it is let go. The head turns each packet into a wanted speed (joyInput) and
// eases toward it every 10 ms (motionTick). stop_at: when the stick is let go or goes quiet, for the stop figures.
template <class F> Result run(F stick, float T, const Setup &S, float hold_end = -1.0f, float stop_at = -1.0f)
{
	Result r;
	std::mt19937 rng(S.seed);
	std::uniform_real_distribution<float> un(-1.0f, 1.0f);
	const float width = S.width * K, top = x70joy::top_widths(S.jsc) * width;
	r.L = x70joy::make_limits(top, width, S.ramp);
	const float dead = S.box ? JOY_BOX_DEAD : PAGE_DEAD;
	float v = 0, a = 0, aPrev = 0, want = 0, lastU = 0, f = 0, pos = 0, posStop = 0, sgnStop = 0;
	bool pushed = false, was = false, pageWas = false, haveStop = false, settled = false;
	int zeros = 0;
	uint32_t lastPk = 0;
	bool everPk = false;
	float lastMove = 0, lastSeen = 0;
	const int dtMs = (int)std::lround(S.dt * 1000.0f);
	for (uint32_t ms = 0; ms <= (uint32_t)(T * 1000.0f); ms++) {
		const float t = ms / 1000.0f;
		const bool quiet = t >= S.silent_from;
		if (S.box && ms % 25 == 0) {
			f += 0.55f * (stick(t) + S.noise * un(rng) - f);
			const float m = std::fabs(f);
			if (pushed ? m < 0.045f : m > JOY_BOX_DEAD)
				pushed = !pushed;
			if (was && !pushed)
				zeros = 10;
			if ((pushed || zeros > 0) && !quiet) {
				lastU = pushed ? f : 0.0f;
				lastPk = ms;
				everPk = true;
			}
			if (!pushed && zeros > 0)
				zeros--;
			was = pushed;
		}
		if (!S.box && ms % 100 == 0) {
			const float u = stick(t);
			const bool held = u != 0.0f;
			if ((held || pageWas) && !quiet) {
				lastU = held ? u + S.noise * un(rng) : 0.0f;
				lastPk = ms;
				everPk = true;
			}
			pageWas = held;
		}
		// joyInput (gears known): the shaped share of full stick times the full-stick speed; the deadman in motionTick
		want = everPk && ms - lastPk < DEADMAN_MS ? x70joy::shape(std::max(-1.0f, std::min(1.0f, lastU)), dead) * top : 0.0f;
		if (dtMs > 0 && ms % dtMs == 0 && ms > 0) {
			// motionTick, joystick branch
			const float target = std::max(-S.cap, std::min(S.cap, want));
			const float vb = v;
			x70joy::follow(v, a, target, r.L, S.dt);
			if (std::fabs(v) < 1.0f && target == 0.0f)
				v = a = 0.0f;
			const float aTick = (v - vb) / S.dt; // what the motor is asked for this tick
			// The tick that comes to rest exactly on the wanted speed (and the one after it) is counted apart: there
			// the last fraction of a tick's acceleration ends at once (at most 1 step/s, a few hundred steps/s^2).
			const bool settle = v == target && vb != target;
			if (settle || settled)
				r.jerk_end = std::max(r.jerk_end, std::fabs(aTick - aPrev) / S.dt);
			else
				r.jerk = std::max(r.jerk, std::fabs(aTick - aPrev) / S.dt);
			settled = settle;
			aPrev = aTick;
			r.acc = std::max(r.acc, std::fabs(aTick));
			if (v * aTick > 0.0f)
				r.acc_up = std::max(r.acc_up, std::fabs(aTick));
			if (vb == 0.0f && v != 0.0f)
				r.starts++;
			r.vmax = std::max(r.vmax, v);
			r.vmin = std::min(r.vmin, v);
			if (r.t90 < 0 && std::fabs(v) >= 0.9f * std::min(top, S.cap))
				r.t90 = t;
			if (hold_end >= 0 && t <= hold_end + 1e-4f)
				r.top = v;
			pos += v * S.dt;
			if (stop_at >= 0 && t >= stop_at) {
				if (!haveStop) {
					haveStop = true;
					posStop = pos;
					sgnStop = v >= 0 ? 1.0f : -1.0f;
				}
				if (v != 0.0f)
					lastMove = t;
				if (std::fabs(v) >= 0.05f * K)
					lastSeen = t;
				r.back = std::max(r.back, -v * sgnStop);
			}
		}
	}
	if (haveStop) {
		r.stop_t = lastSeen > 0 ? lastSeen + S.dt - stop_at : 0.0f;
		r.off_t = lastMove > 0 ? lastMove + S.dt - stop_at : 0.0f;
		r.travel = std::fabs(pos - posStop);
	}
	return r;
}

// The stick: a full flick (to the end in 80 ms), held, then let go: it springs back past the centre by a quarter and
// rings at 12 Hz.
static float spring(float t, float from)
{
	const float wn = 2.0f * 3.14159265f * 12.0f, z = 0.4f, wd = wn * std::sqrt(1.0f - z * z);
	return from * std::exp(-z * wn * t) * (std::cos(wd * t) + z / std::sqrt(1.0f - z * z) * std::sin(wd * t));
}
static float flick(float t, float at, float upto, float from = 1.0f)
{
	if (t < at)
		return 0.0f;
	if (t < at + 0.08f)
		return from * (t - at) / 0.08f;
	if (t < upto)
		return from;
	return spring(t - upto, from);
}

static void report(const char *name, const Result &r, float width)
{
	const float W = width * K;
	printf("      %-34s top %.3f W/s (%.2f deg/s), t90 %.2f s, peak acc %.2f W/s2 (up %.2f), peak jerk %.2f W/s3 (%.0f deg/s3; "
	       "landing tick %.2f), "
	       "stop %.2f s (motor off %.2f s), travel %.3f W, back %.2f steps/s, starts %d\n",
	       name, r.top / W, r.top / K, r.t90, r.acc / W, r.acc_up / W, r.jerk / W, r.jerk / K, r.jerk_end / W, r.stop_t, r.off_t,
	       r.travel / W, r.back, r.starts);
}

static bool limits_held(const Result &r, bool reversal = false)
{
	return r.jerk <= r.L.jerk * TOL && r.jerk_end <= 2.0f * r.L.jerk * TOL && r.acc <= r.L.acc_down * TOL &&
	       (reversal || r.acc_up <= r.L.acc_up * TOL);
}

static std::string slurp(const char *path)
{
	std::ifstream f(path);
	std::stringstream s;
	s << f.rdbuf();
	return s.str();
}

// The function each line of x70_head.ino belongs to: the last top-level definition above it.
static std::string function_at(const std::string &src, size_t pos)
{
	static const std::regex def("^(?:void|float|int|bool|long|String|uint\\w*|int\\w*)\\s+\\**(\\w+)\\s*\\(");
	std::string name;
	size_t i = 0;
	while (i <= pos) {
		size_t e = src.find('\n', i);
		if (e == std::string::npos)
			e = src.size();
		std::smatch m;
		const std::string line = src.substr(i, e - i);
		if (std::regex_search(line, m, def) && line.find(';') == std::string::npos)
			name = m[1];
		else if (std::regex_search(line, m, def) && line.find('{') != std::string::npos)
			name = m[1];
		i = e + 1;
	}
	return name;
}

int main(int argc, char **argv)
{
	// ---------------- the curve ----------------
	printf("The curve (box dead band %.2f, page %.2f)\n", JOY_BOX_DEAD, PAGE_DEAD);
	{
		bool mono = true, odd = true;
		float prev = 0;
		for (int i = 0; i <= 1000; i++) {
			const float u = i / 1000.0f, s = x70joy::shape(u, JOY_BOX_DEAD);
			mono = mono && s >= prev;
			odd = odd && x70joy::shape(-u, JOY_BOX_DEAD) == -s;
			prev = s;
		}
		check(mono, "speed never falls as the stick goes further");
		check(odd, "left and right are the same");
		check(x70joy::shape(1.0f, JOY_BOX_DEAD) == 1.0f && x70joy::shape(1.2f, JOY_BOX_DEAD) == 1.0f,
		      "full stick is full speed (and a reading past the end is too)");
		check(x70joy::shape(JOY_BOX_DEAD, JOY_BOX_DEAD) == 0.0f && x70joy::shape(PAGE_DEAD, PAGE_DEAD) == 0.0f,
		      "nothing at the dead band's edge");
		// just past the edge the curve starts from 0 (rescaled from the edge), and the floor makes it exactly 0
		const float justPast = x70joy::shape(JOY_BOX_DEAD + 0.02f, JOY_BOX_DEAD);
		check(justPast == 0.0f, "a thumb just past the edge asks for nothing (floor)", "%.5f", justPast);
		const float r1 = (0.2f - JOY_BOX_DEAD) / (1.0f - JOY_BOX_DEAD);
		check(std::fabs(x70joy::shape(0.2f, JOY_BOX_DEAD) - (0.3f * r1 * r1 + 0.7f * r1 * r1 * r1)) < 1e-6f,
		      "0.3 u'^2 + 0.7 u'^3 with u' measured from the edge", "stick 0.2 -> %.4f", x70joy::shape(0.2f, JOY_BOX_DEAD));
		printf("      stick:      0.2     0.3     0.5     0.7     0.9     1.0   (share of full stick; box / page)\n      box:   ");
		for (float u : {0.2f, 0.3f, 0.5f, 0.7f, 0.9f, 1.0f})
			printf(" %7.4f", x70joy::shape(u, JOY_BOX_DEAD));
		printf("\n      page:  ");
		for (float u : {0.2f, 0.3f, 0.5f, 0.7f, 0.9f, 1.0f})
			printf(" %7.4f", x70joy::shape(u, PAGE_DEAD));
		printf("\n");
		// usable framing speeds (0.05-0.3 picture widths a second at Normal) cover a good part of the travel
		float lo = -1, hi = -1;
		for (int i = 0; i <= 1000; i++) {
			const float u = i / 1000.0f, wps = x70joy::shape(u, JOY_BOX_DEAD) * x70joy::top_widths(0.5f);
			if (lo < 0 && wps >= 0.05f)
				lo = u;
			if (hi < 0 && wps >= 0.3f)
				hi = u;
		}
		check(hi - lo > 0.28f, "framing speeds 0.05-0.3 widths/s span over a quarter of the stick (Normal)",
		      "stick %.2f to %.2f", lo, hi);
	}

	// ---------------- the picture width ----------------
	printf("The picture width\n");
	{
		int s = -1;
		check(x70joy::width_deg(6.5f, true, 8.0f, &s) == 6.5f && s == 2, "the tracker's, while fresh");
		check(x70joy::width_deg(6.5f, false, 8.0f, &s) == 8.0f && s == 1, "remembered, once the tracker's is stale");
		check(x70joy::width_deg(0.0f, true, 8.0f, &s) == 8.0f && s == 1, "a zero from the tracker (not measured) is not used");
		check(x70joy::width_deg(0.0f, false, 0.0f, &s) == 9.0f && s == 0, "9 degrees when nothing is known");
		check(x70joy::width_deg(400.0f, true, 0.0f, &s) == 9.0f && s == 0, "a width past 90 degrees is not believed");
	}

	// ---------------- full stick in picture widths ----------------
	printf("Full stick reaches jsc x 2 picture widths a second\n");
	{
		bool all = true;
		for (float jsc : {0.2f, 0.5f, 1.0f})
			for (float wd : {6.5f, 9.0f, 20.0f}) {
				Setup S;
				S.jsc = jsc;
				S.width = wd;
				S.cap = 1e9f;
				const Result r = run([](float t) { return flick(t, 0.2f, 6.0f); }, 6.0f, S, 6.0f);
				const float want = jsc * 2.0f * wd * K;
				const bool ok = std::fabs(r.top - want) <= 0.005f * want;
				all = all && ok;
				if (!ok || wd == 9.0f)
					printf("      jsc %.1f, %4.1f deg picture: %.3f widths/s = %.2f deg/s (want %.2f)\n", jsc, wd,
					       r.top / (wd * K), r.top / K, want / K);
			}
		check(all, "Precise 0.4, Normal 1, Fast 2 picture widths a second, within 0.5 %, at 6.5, 9 and 20 degrees");
		Setup S;
		S.jsc = 1.0f;
		S.width = 60.0f; // a wide picture: Fast would be 120 deg/s, more than the top speed
		const Result r = run([](float t) { return flick(t, 0.2f, 6.0f); }, 6.0f, S, 6.0f);
		check(std::fabs(r.top - CAP_30RPM) < 0.5f && r.vmax <= CAP_30RPM * TOL, "still capped by the top speed",
		      "%.1f deg/s at a 30 RPM cap (%.1f deg/s)", r.top / K, CAP_30RPM / K);
	}

	// ---------------- the owner's settings: flick, let go, corrections, reversal, deadman ----------------
	printf("Owner's head: 9 deg picture, Normal, Smoothness 1.0, 30 RPM (box unless said)\n");
	{
		Setup S;
		const float W = S.width * K;
		const Result fl = run([](float t) { return flick(t, 1.0f, 4.0f); }, 7.0f, S, 4.0f, 4.0f);
		report("full flick, hold, let go", fl, S.width);
		check(limits_held(fl), "full flick and let go: jerk and acceleration within the limits",
		      "jerk %.1f <= %.1f W/s3, acc %.2f <= %.2f, up %.2f <= %.2f W/s2", fl.jerk / W, fl.L.jerk / W, fl.acc / W,
		      fl.L.acc_down / W, fl.acc_up / W, fl.L.acc_up / W);
		check(std::fabs(fl.top / W - 1.0f) < 0.01f, "full stick = 1 picture width a second", "%.3f", fl.top / W);
		check(fl.vmax <= 1.02f * fl.top, "no overshoot past full stick", "%.3f W/s at most", fl.vmax / W);
		check(fl.t90 > 1.0f + 0.5f && fl.t90 < 1.0f + 1.5f, "it builds up: 90 % of full stick 0.5 to 1.5 s after the push",
		      "%.2f s", fl.t90 - 1.0f);
		check(fl.stop_t < 1.6f && fl.travel < 0.6f * W, "letting go stops promptly",
		      "standstill after %.2f s, %.2f picture widths on", fl.stop_t, fl.travel / W);
		check(fl.back <= 1.0f && fl.vmin >= -1.0f, "no backwards step after letting go (the stick springs past the centre)",
		      "%.2f steps/s", fl.back);
		check(fl.starts == 1, "one start, no stop-start", "%d", fl.starts);

		const Result half = run([](float t) { return flick(t, 1.0f, 4.0f, 0.6f); }, 7.0f, S, 4.0f, 4.0f);
		report("60 % stick, let go", half, S.width);
		check(limits_held(half) && half.back <= 1.0f && half.stop_t < 1.6f, "let go from 60 %: smooth, prompt, no backwards step",
		      "stop %.2f s, jerk %.1f W/s3", half.stop_t, half.jerk / W);

		std::mt19937 rng(7);
		const float p1 = 1.3f, p2 = 2.1f;
		auto corr = [p1, p2](float t) {
			return t < 1.0f ? 0.0f
					: 0.28f * std::sin(2.0f * 3.14159265f * 0.6f * (t - 1.0f)) + 0.006f * std::sin(2 * 3.14159265f * 9.3f * t + p1) +
						  0.01f * std::sin(2 * 3.14159265f * 0.9f * t + p2);
		};
		const Result co = run(corr, 9.0f, S);
		report("corrections +-0.28 at 0.6 Hz", co, S.width);
		check(limits_held(co, true), "small corrections: jerk and acceleration within the limits", "jerk %.2f W/s3, acc %.3f W/s2",
		      co.jerk / W, co.acc / W);
		check(co.jerk <= 0.5f * co.L.jerk, "small corrections stay soft (well under the jerk limit)", "%.2f of %.1f W/s3",
		      co.jerk / W, co.L.jerk / W);

		auto one = [](float t) {
			return t < 1.0f ? 0.0f : t < 4.0f ? 0.35f : t < 4.1f ? 0.35f - 7.0f * (t - 4.0f) : t < 7.0f ? -0.35f : spring(t - 7.0f, -0.35f);
		};
		const Result c1 = run(one, 10.0f, S, -1.0f, 7.0f);
		report("one correction +0.35 -> -0.35", c1, S.width);
		check(limits_held(c1, true) && c1.stop_t < 1.2f, "one correction then let go: smooth and prompt", "stop %.2f s", c1.stop_t);

		auto rev = [](float t) { return t < 1.0f ? 0.0f : t < 4.0f ? 1.0f : t < 4.1f ? 1.0f - 20.0f * (t - 4.0f) : t < 7.0f ? -1.0f : spring(t - 7.0f, -1.0f); };
		const Result rv = run(rev, 10.0f, S, -1.0f, 7.0f);
		report("full right -> full left", rv, S.width);
		check(limits_held(rv, true), "a full reversal: jerk and acceleration within the limits (the limit eases down)",
		      "jerk %.1f <= %.1f W/s3, acc %.2f W/s2", rv.jerk / W, rv.L.jerk / W, rv.acc / W);

		auto mid = [](float t) { return t < 1.0f ? 0.0f : t < 1.5f ? 1.0f : t < 4.0f ? 0.6f : spring(t - 4.0f, 0.6f); };
		const Result md = run(mid, 7.0f, S, 4.0f, 4.0f);
		report("full stick, eased back to 60 % mid-ramp", md, S.width);
		check(limits_held(md, true) && md.back <= 1.0f && md.stop_t < 1.6f,
		      "stick eased back while still speeding up: no jolt, smooth stop", "jerk %.2f W/s3, stop %.2f s", md.jerk / W,
		      md.stop_t);

		Setup D = S;
		D.silent_from = 3.0f; // the box goes quiet at full stick: the head stops on its own after 600 ms
		const Result dm = run([](float t) { return t < 1.0f ? 0.0f : 1.0f; }, 7.0f, D, 3.0f, 3.0f);
		report("deadman: box quiet at full stick", dm, S.width);
		check(limits_held(dm), "deadman stop: jerk and acceleration within the limits", "jerk %.1f W/s3", dm.jerk / W);
		check(dm.stop_t > 0.55f && dm.stop_t < 0.6f + 1.6f && dm.back <= 1.0f,
		      "deadman: keeps going 0.6 s, then stops smoothly and promptly", "standstill %.2f s after the last packet",
		      dm.stop_t);

		Setup P = S;
		P.box = false;
		const Result pf = run([](float t) { return t >= 1.0f && t < 4.0f ? 1.0f : 0.0f; }, 7.0f, P, 4.0f, 4.0f);
		report("page stick: full, let go", pf, S.width);
		check(limits_held(pf) && std::fabs(pf.top / W - 1.0f) < 0.01f && pf.stop_t < 1.7f,
		      "page stick (100 ms requests): same top speed, smooth, prompt", "stop %.2f s", pf.stop_t);
		Setup PD = P;
		PD.silent_from = 3.0f; // page closed while pushing
		const Result pd = run([](float t) { return t >= 1.0f ? 1.0f : 0.0f; }, 7.0f, PD, 3.0f, 3.0f);
		check(limits_held(pd) && pd.stop_t < 0.6f + 1.7f, "page closed mid-push: deadman stop, smooth", "%.2f s", pd.stop_t);
	}

	// ---------------- rest and the dead band's edge, with noise ----------------
	printf("At rest and at the dead band's edge, with noise\n");
	{
		bool still = true;
		int starts = 0;
		for (unsigned seed = 1; seed <= 20; seed++) {
			Setup S;
			S.seed = seed;
			S.noise = 0.04f;
			const Result r0 = run([](float) { return 0.0f; }, 10.0f, S);
			S.noise = 0.03f;
			const Result r1 = run([](float) { return JOY_BOX_DEAD; }, 10.0f, S);       // thumb resting at the edge
			const Result r2 = run([](float) { return JOY_BOX_DEAD + 0.03f; }, 10.0f, S); // ... a little past it
			Setup P = S;
			P.box = false;
			const Result r3 = run([](float) { return PAGE_DEAD; }, 10.0f, P);           // page stick at its edge
			still = still && r0.vmax == 0 && r0.vmin == 0 && r1.vmax == 0 && r1.vmin == 0 && r2.vmax == 0 && r2.vmin == 0 &&
				r3.vmax == 0 && r3.vmin == 0;
			starts += r0.starts + r1.starts + r2.starts + r3.starts;
		}
		check(still && starts == 0, "nothing moves at rest (+-0.04) or at the edge (+-0.03), box and page, 20 runs each",
		      "%d starts", starts);
		Setup S;
		const Result slow = run([](float t) { return t > 1.0f ? 0.25f : 0.0f; }, 6.0f, S, 6.0f);
		check(slow.top > 0 && slow.top < 0.03f * S.width * K, "a quarter stick creeps slowly (it is not dead)",
		      "%.4f widths/s", slow.top / (S.width * K));
	}

	// ---------------- every Smoothness, joystick speed and tick length ----------------
	printf("Every Smoothness (0.2-3 s), joystick speed and a late tick\n");
	{
		bool ok = true;
		float worstStop = 0;
		for (float ramp : {0.2f, 0.4f, 0.6f, 1.0f, 1.4f, 2.0f, 3.0f})
			for (float jsc : {0.2f, 0.5f, 1.0f})
				for (float dt : {0.01f, 0.02f, 0.05f}) {
					Setup S;
					S.ramp = ramp;
					S.jsc = jsc;
					S.dt = dt;
					S.cap = 1e9f;
					const float hold = 1.0f + 3.0f * ramp + 1.5f;
					const Result r = run([hold](float t) { return flick(t, 1.0f, hold); }, hold + 3.0f * ramp + 3.0f, S, hold, hold);
					const float top = jsc * 2.0f * S.width * K;
					const bool good = limits_held(r) && r.vmax <= 1.03f * top && std::fabs(r.top - top) < 0.01f * top &&
							  r.back <= 1.0f && r.stop_t < 1.6f * ramp + (dt > 0.02f ? 1.0f : 0.6f);
					if (!good) {
						printf("      ramp %.1f jsc %.1f dt %.2f: ", ramp, jsc, dt);
						report("", r, S.width);
					}
					if (dt == 0.01f)
						worstStop = std::max(worstStop, r.stop_t / ramp);
					ok = ok && good;
				}
		check(ok, "limits held, no overshoot past 3 %, full speed reached, no backwards step, prompt stop (ticks of 10, 20 "
			  "and 50 ms)");
		printf("      the stop after letting go takes at most %.2f x Smoothness\n", worstStop);
	}

	// ---------------- tracking moves are untouched ----------------
	printf("Tracking moves are untouched (x70_head.ino)\n");
	if (argc < 2) {
		check(false, "x70_head.ino given", "run with the path of x70_head/x70_head.ino");
	} else {
		const std::string src = slurp(argv[1]);
		check(src.size() > 10000, "x70_head.ino read", "%zu bytes", src.size());
		// every use of the header, and of the helpers built on it, is in a stick's function
		const char *allowed[] = {"joyWidthDeg", "joyTopSps", "joyInput", "motionTick", "sendStatus", "webSetup", "loop"};
		bool only = true;
		int uses = 0;
		for (const char *needle : {"x70joy::", "joyTopSps(", "joyWidthDeg("}) {
			for (size_t p = src.find(needle); p != std::string::npos; p = src.find(needle, p + 1)) {
				const std::string fn = function_at(src, p);
				bool in = false;
				for (const char *a : allowed)
					in = in || fn == a;
				if (!in) {
					only = false;
					printf("      %s used in %s()\n", needle, fn.c_str());
				}
				uses++;
			}
		}
		check(only && uses > 0, "the header is used only by the sticks (their input, status, diagnostics)", "%d uses", uses);
		// in motionTick: only in the branch for joystick moves, after the protocol 2 branch and before the older easing
		const size_t mt = src.find("void motionTick(");
		const size_t v2 = src.find("    if (x.trk && x.v2 && x.gear > 0) {", mt);
		const size_t js = src.find("    } else if (!x.trk && x.gear > 0) {", mt);
		const size_t old = src.find("    } else {\n      // critically damped follow", mt);
		const size_t end = src.find("\n}\n", mt);
		bool inBranch = mt != std::string::npos && v2 < js && js < old && old < end;
		for (size_t p = src.find("x70joy::", mt); inBranch && p != std::string::npos && p < end; p = src.find("x70joy::", p + 1))
			inBranch = p > js && p < old;
		for (size_t p = src.find("joyWidthDeg(", mt); inBranch && p != std::string::npos && p < end; p = src.find("joyWidthDeg(", p + 1))
			inBranch = p > js && p < old;
		check(inBranch, "in motionTick only the joystick branch (!x.trk) uses it");
		// the tracking paths, word for word as before
		const char *same[] = {
			"    if (x.trk && x.v2 && x.gear > 0) {\n"
			"      // Protocol 2 tracking: one jerk-limited S-curve with the tracker's limits (x70_motion_profile.h, the same code the\n"
			"      // tracker runs to know where the head will be). No second easing on top of the tracker's own.\n"
			"      const float k = x.gear * STEPS_PER_TURN / 360.0f;                                         // motor steps per camera degree\n"
			"      x70::profile_limits L{trkAcc * k, trkDec * k, trkJerk * k};\n"
			"      x70::profile_state ps; ps.v = x.v; ps.a = x.a;\n"
			"      x70::profile_step(ps, target, L, dt);\n"
			"      x.v = ps.v; x.a = ps.a;\n",
			"    } else {\n"
			"      // critically damped follow: eases in and eases out, and copes with a target that keeps changing (face tracking)\n"
			"      float w = 4.74f / (x.trk ? trackRamp : ramp);                                              // reaches 95 % of the new speed in 'ramp' seconds\n"
			"      float acc = w * w * (target - x.v) - 2.0f * w * x.a;\n"
			"      x.a += acc * dt;\n"
			"      if (!x.trk) {\n",
			"        float aUp = maxSps() * joyScale / fmaxf(0.3f, ramp * 2.0f);\n",
			"    float cap = capSps(x);\n    float target = constrain(want * sgn(x), -cap, cap);                    // motor direction\n",
			"  float dps = (isTilt ? SONY_TILT[constrain(s, 1, 18)] : SONY_PAN[constrain(s, 1, 24)]) * trackScale;\n",
			"  if (x.gear > 0) return a * trackScale / 360.0f * x.gear * STEPS_PER_TURN;\n",
			"  pan.viscaCmd = pv * 0.01f * kp;                                           // gears not known yet: 0, the tracker sees the flag\n",
			"    float sp = fminf(capSps(x), 90.0f / 60.0f * STEPS_PER_TURN);          // presets travel at up to 90 RPM\n",
		};
		bool word = true;
		for (const char *s : same)
			if (src.find(s) == std::string::npos) {
				word = false;
				printf("      changed: %.70s...\n", s);
			}
		check(word, "protocol 2 profile, older tracking easing, VISCA speeds and presets word for word as before");
	}

	printf("\n%d checks passed, %d failed\n", passes, fails);
	return fails ? 1 : 0;
}
