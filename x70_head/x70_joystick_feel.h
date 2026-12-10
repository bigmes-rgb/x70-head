#pragma once
// How a stick drives the head: the stick on the head's page, the stick in OBS's X70 Head window and the joystick box.
// Tracking moves never come here: they use x70_motion_profile.h (protocol 2) or the older easing in motionTick.
// Plain C++ with no Arduino calls, so the PC test (tests/joystick_feel_test.cpp) runs exactly this code.
//
// - Speed in picture widths: full stick turns the camera jsc x 2 picture widths a second (Precise 0.2 -> 0.4,
//   Normal 0.5 -> 1, Fast 1 -> 2). The picture width is the tracker's measurement (status 8x 01 7E 04), the last one
//   the head remembers, or 9 degrees. On a 9 degree picture Normal is 9 degrees a second.
// - A softer curve: 0.3 u^2 + 0.7 u^3, with u measured from the dead band's edge so the speed starts at 0 there. Below
//   0.3 % of full stick the stick asks for nothing, so a thumb resting at the edge does not start and stop the motor.
// - Always ramps up: the speed follows the stick with limited jerk (the acceleration itself builds up and dies away
//   gradually) and limited acceleration, so a stick thrown over, let go or gone quiet starts and stops in a soft S.
//   The analysis behind the numbers (a simulation of stick, box, Wi-Fi, head and a camera that sways on the head):
//   peak jerk 390 -> 54 deg/s^3 and the sway after a full flick 3.4 -> 0.5 px at the owner's settings.
#include <cmath>

namespace x70joy {

const float TOP_WIDTHS_PER_JSC = 2.0f; // full stick, picture widths a second, for each 1.0 of the joystick speed jsc
const float DEFAULT_WIDTH_DEG = 9.0f;  // picture width until the tracker has measured one
const float MIN_WIDTH_DEG = 1.0f;      // a picture width outside these is not believed
const float MAX_WIDTH_DEG = 90.0f;
const float FLOOR = 0.003f;            // share of full stick below which the stick asks for nothing
const float JERK_WIDTHS = 6.0f;        // jerk limit, picture widths/s^3, at Smoothness 1 s (divided by the smoothness)
const float ACC_UP = 1.0f;             // acceleration limits: full-stick speed / smoothness, times this,
const float ACC_DOWN = 2.0f;           // ... when speeding up, and when slowing down (letting go stops promptly)
const float FOLLOW = 0.7f;             // the follow's time, share of the smoothness: w = 4.74 / (0.7 x smoothness)
const float MIN_RAMP = 0.2f;           // smallest smoothness the head's page allows, s

inline float top_widths(float jsc) { return jsc * TOP_WIDTHS_PER_JSC; }

inline bool width_ok(float deg) { return deg >= MIN_WIDTH_DEG && deg <= MAX_WIDTH_DEG; }

// The picture width the stick works in, degrees: the tracker's while it is fresh, else the one remembered, else 9.
// source: 2 the tracker's now, 1 remembered, 0 the default.
inline float width_deg(float live, bool live_fresh, float kept, int *source = nullptr)
{
	int s = live_fresh && width_ok(live) ? 2 : width_ok(kept) ? 1 : 0;
	if (source)
		*source = s;
	return s == 2 ? live : s == 1 ? kept : DEFAULT_WIDTH_DEG;
}

// Stick reading u (-1..1) to a share of the full-stick speed (-1..1), for a stick that is at rest while |u| <= dead.
inline float shape(float u, float dead)
{
	float m = std::fabs(u);
	if (m > 1.0f)
		m = 1.0f;
	if (!(m > dead) || dead >= 1.0f)
		return 0.0f;
	const float r = (m - dead) / (1.0f - dead); // 0 at the dead band's edge, 1 at full stick
	const float f = r * r * (0.3f + 0.7f * r);
	if (f < FLOOR)
		return 0.0f;
	return u < 0.0f ? -f : f;
}

struct limits
{
	float w;        // the follow's rate, 1/s
	float jerk;     // units/s^3
	float acc_up;   // units/s^2, speeding up
	float acc_down; // units/s^2, slowing down (and the first half of a reversal)
};

// top: the full-stick speed, width: one picture width a second, both in the caller's unit (motor steps/s);
// ramp: the head's Smoothness, s.
inline limits make_limits(float top, float width, float ramp)
{
	if (!(ramp >= MIN_RAMP))
		ramp = MIN_RAMP;
	limits L;
	L.w = 4.74f / (FOLLOW * ramp);
	L.jerk = JERK_WIDTHS / ramp * std::fabs(width);
	L.acc_up = ACC_UP * std::fabs(top) / ramp;
	L.acc_down = ACC_DOWN * std::fabs(top) / ramp;
	return L;
}

// One step of dt seconds: speed v and acceleration a follow the wanted speed target. A critically damped follow (it
// eases in and out and copes with a stick that keeps moving), whose acceleration may change by at most the jerk limit
// and may not pass the acceleration limits. When the limit drops below the acceleration in hand (speeding up turns
// into slowing down or back), the acceleration eases down to it at the jerk limit instead of jumping.
inline void follow(float &v, float &a, float target, const limits &L, float dt)
{
	if (!(dt > 0.0f))
		return;
	float w = L.w;
	if (w * dt > 0.5f) // a late tick (up to 50 ms): still a smooth follow, never an overshoot
		w = 0.5f / dt;
	float j = w * w * (target - v) - 2.0f * w * a;
	if (j > L.jerk)
		j = L.jerk;
	else if (j < -L.jerk)
		j = -L.jerk;
	float an = a + j * dt;
	const bool up = std::fabs(target) > std::fabs(v) && target * v >= 0.0f;
	float cap = up ? L.acc_up : L.acc_down;
	// Never more acceleration toward the wanted speed than can still be eased away, a tick at a time at the jerk limit,
	// before getting there (x dt + x (x - J dt) / 2J <= |dv|): it lands on the wanted speed instead of overshooting, and
	// after letting go there is no backwards step.
	const float dv = target - v, ease = L.jerk * dt;
	if (an * dv > 0.0f) {
		const float land = 0.5f * (std::sqrt(ease * ease + 8.0f * L.jerk * std::fabs(dv)) - ease);
		if (land < cap)
			cap = land;
	}
	if (an > cap)
		an = a > cap ? std::fmax(cap, a - ease) : cap;
	else if (an < -cap)
		an = a < -cap ? std::fmin(-cap, a + ease) : -cap;
	const float vn = v + an * dt;
	if (((dv > 0.0f && vn >= target) || (dv < 0.0f && vn <= target)) && std::fabs(an) <= ease) {
		// the last step of a landing (no more than one tick's jerk left): sit exactly on the wanted speed. A stop
		// lands on 0 and never passes it. (A stick pulled back mid-way may still overshoot a little and come back
		// softly: snapping a big acceleration to 0 would be a jolt.)
		v = target;
		a = 0.0f;
		return;
	}
	a = an;
	v = vn;
}

} // namespace x70joy
