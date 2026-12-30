// SPDX-License-Identifier: GPL-2.0-only
#pragma once
/* Called from the pinned HX tracker after matching, before the tap decision.
 * Derive direction only from confirmed, contiguous samples of a solo finger.
 * Nothing here changes contact matching, touch IDs, palm or lift detection.
 */
static bool gk_drag_ready(const struct hx_algo *a, const struct hx_track *t, int count)
{
	if (count != 1 || t->missed || t->palm || t->debounce ||
	    !a->fw_finger || !a->touch_active || a->track_smoothing ||
	    a->track_filter_mincutoff <= 0 || a->filter_rate_hz < 40 ||
	    a->filter_rate_hz > 120 || a->debounce_strong <= 0)
		return false;
	for (int i = 0; i < HIMAX_MAX_TOUCH; ++i)
		if (a->tracks + i != t && a->tracks[i].active)
			return false;
	return true;
}

/* A stationary sensor can wobble by three pixels each way. Keep the
 * existing filter on that axis unless the end points AND the two sample
 * means moved. Blend a bounded velocity step with the current observation
 * and a line fit at the present time. Never extrapolate past this sample.
 * All positions are Q8 here except the raw measurements and their sums.
 */
static s32 gk_drag_axis(s32 old, s32 filtered, s32 raw, s32 early, s32 recent,
			s32 elapsed, s32 dt, s32 tail, s32 initial, bool from_rest)
{
	if (abs(raw - initial) < 7 || abs(recent - early) < 12)
		return filtered;
	s32 step = DIV_ROUND_CLOSEST((s64)(recent - early) * 256 * dt, elapsed);
	if (abs(step) < 120 || abs(step) > 12 * 256 || abs(filtered - old - step) > 4 * 256)
		return filtered;
	s32 fit = DIV_ROUND_CLOSEST((s64)recent * elapsed * 256 +
				    (s64)(recent - early) * tail * 256, 3 * elapsed);
	if (abs(fit - (raw << 8)) > 5 * 256)
		return filtered;
	s32 value = (3 * filtered + fit + 12 * (old + step) + 8) >> 4;
	/* A fit spanning a stationary interval understates the new speed.
	 * Keep any extra progress already made by HX on this axis. */
	if (from_rest)
		value = step > 0 ? max(value, filtered) : min(value, filtered);
	return clamp_val(value, min(old, raw << 8), max(old, raw << 8));
}

/* Two moving intervals must agree on speed. Each duration is rounded
 * to the nearest 100 us, so allow half a tick per cross-product term. */
static bool gk_drag_steady(s32 prev, s32 last, s32 prev_dt, s32 dt)
{
	return prev && last && 2 * abs(last * prev_dt - prev * dt) <= abs(prev) + abs(last);
}

/* A single jump is insufficient. Confirm two moving intervals and
 * check the preceding one too if it was already moving. */
static bool gk_drag_run_start(s32 first, s32 prev, s32 last, const struct hx_drag_sample *p)
{
	return (!first || gk_drag_steady(first, prev, p[5].dt, p[6].dt)) &&
		gk_drag_steady(prev, last, p[6].dt, p[7].dt);
}

/* Signed run of distinct one-pixel steps. A turn starts a new run. */
static s8 gk_drag_run(s8 run, s32 delta)
{
	if (delta == 1)
		return min(7, max(0, run) + 1);
	if (delta == -1)
		return max(-7, min(0, run) - 1);
	return 0;
}

/* Count distinct steps separately from the eight-scan fit. After a clean
 * seven-pixel run, wait one more scan to confirm a one-pixel reversal.
 * A repeat confirms the new position without adding another step.
 */
static bool gk_drag_staircase(struct hx_track *t, s32 dt)
{
	if (!t->drag_count || t->drag_idle + dt > 700) {
		t->drag_idle = 0;
		t->drag_run_x = t->drag_run_y = 0;
		t->drag_turn = false;
		/* A step across a pause can start a fresh run. Across a gap
		 * there is no contiguous prior point to measure it from. */
		if (!t->drag_count)
			return false;
	}
	if (!t->vx && !t->vy) {
		if (t->drag_run_x || t->drag_run_y)
			t->drag_idle += dt;
		return t->drag_turn;
	}
	t->drag_idle = 0;
	s8 x = t->vy ? 0 : gk_drag_run(t->drag_run_x, t->vx);
	s8 y = t->vx ? 0 : gk_drag_run(t->drag_run_y, t->vy);
	bool start = abs(x) <= 1 && abs(y) <= 1;
	if (start)
		t->drag_turn = x * t->drag_run_x == -7 || y * t->drag_run_y == -7;
	t->drag_run_x = x;
	t->drag_run_y = y;
	return !start && t->drag_turn;
}

/* Require every intermediate sample to be a nearest pixel to the
 * time-interpolated chord between measured endpoints. Never bridge a
 * repeated observation, one-pixel correction or step away from the chord. */
static bool gk_drag_leg(const struct hx_drag_sample *p, int n, s32 x, s32 y)
{
	s32 span = 0, age = 0;
	for (int i = 1; i <= n; ++i)
		span += p[i].dt;
	for (int i = 1; i <= n; ++i) {
		age += p[i].dt;
		s32 dx = p[i].x - p[i - 1].x, dy = p[i].y - p[i - 1].y;
		if (dx * dx + dy * dy <= 2 || dx * x + dy * y <= 0 ||
		    2 * abs((p[i].x - p[0].x) * span - x * age) > span ||
		    2 * abs((p[i].y - p[0].y) * span - y * age) > span)
			return false;
	}
	return true;
}

/* A sharp corner makes the eight-scan velocity stale. Require at least
 * three incoming steps and two outgoing steps. Both legs must span more
 * than the wobble band and differ by at least 45 degrees. */
static bool gk_drag_corner(const struct hx_drag_sample *p)
{
	for (int k = 5; k >= 3; --k) {
		s32 x = p[k].x - p[0].x, y = p[k].y - p[0].y;
		s32 u = p[7].x - p[k].x, v = p[7].y - p[k].y;
		if ((abs(x) >= 7 || abs(y) >= 7) && (abs(u) >= 7 || abs(v) >= 7) &&
		    x * u + y * v <= abs(x * v - y * u) &&
		    gk_drag_leg(p, k, x, y) && gk_drag_leg(p + k, 7 - k, u, v))
			return true;
	}
	return false;
}

static bool gk_drag_filter(const struct hx_algo *a, struct hx_track *t, bool ready,
			   s32 fx, s32 fy, bool *corner)
{
	if (!ready || t->signal_sum < a->debounce_strong ||
	    (s64)t->signal_sum * 4 < (s64)t->sig_peak * 3) {
		t->drag_count = 0;
		return false;
	}
	/* Keep the tail of a quick flick out of the next hold. */
	s32 hz = a->filter_rate_hz;
	if (!t->anchored && ((s64)t->vx * t->vx + (s64)t->vy * t->vy) * hz * hz > 1100 * 1100) {
		t->drag_count = 0;
		return false;
	}
	/* While locked, a slow move may report one pixel for several scans.
	 * Retain distinct observations and their age, never count duplicate
	 * positions as forward steps. A pause resets the direction evidence.
	 * After unlocking the filter needs every sample, including repeats.
	 * Both clocks are in 100 us units. */
	int n = t->drag_count;
	const int dt = DIV_ROUND_CLOSEST(10000, hz);
	bool turned = !t->anchored && gk_drag_staircase(t, dt);
	if (t->anchored && n) {
		struct hx_drag_sample *last = &t->drag[n - 1];
		last->dt += dt;
		if (last->x == t->x && last->y == t->y) {
			if (last->dt >= 700) {
				t->drag[0] = *last;
				t->drag[0].dt = 0;
				t->drag_count = 1;
			}
			return false;
		}
	}
	if (n == 8) {
		for (int i = 1; i < 8; ++i)
			t->drag[i - 1] = t->drag[i];
	} else {
		t->drag_count = ++n;
	}
	t->drag[n - 1].x = t->x;
	t->drag[n - 1].y = t->y;
	t->drag[n - 1].dt = t->anchored ? 0 : dt;
	if (n < 4)
		return false;
	const struct hx_drag_sample *p = t->drag;
	if (t->anchored) {
		/* At least three actual steps in the most recent 210 ms. */
		int start = n - 1, age = 0;
		while (start && age + p[start - 1].dt <= 2100)
			age += p[--start].dt;
		if (n - start < 4)
			return false;
		p += start;
		n -= start;
	}
	s32 ax = t->x - t->ref_x, ay = t->y - t->ref_y;
	s32 dx = t->x - p[0].x, dy = t->y - p[0].y;
	s32 dist = dx * dx + dy * dy;
	if (t->anchored) {
		/* A large last-scan excursion alone is never evidence of a drag. */
		/* Only accelerate the default 20-pixel guard. Require ten
		 * pixels from the settled position and at least three
		 * distinct steps. A single spike or a lift keeps the lock.
		 */
		if (a->track_tap_radius != 20 || ax * ax + ay * ay < 100 ||
		    dist < 9 || dx * ax + dy * ay <= 0)
			return false;
		int forward = 0;
		for (int i = 1; i < n; ++i) {
			s32 sx = p[i].x - p[i - 1].x, sy = p[i].y - p[i - 1].y;
			s32 proj = sx * dx + sy * dy;
			if (proj < 0 || proj * 2 > dist)
				return false;
			if (proj > 0)
				++forward;
		}
		return forward >= 3;
	}
	if (n != 8 || dist > 10000)
		return false;
	/* Below seven pixels neither axis can pass the fit's wobble guard.
	 * Follow a proven run or its confirmed reversal by at most one pixel
	 * per scan and never past the observation. Leave the other axis alone.
	 */
	if (dist < 49) {
		if (abs(t->drag_run_x) == 7 || (turned && t->drag_run_x))
			t->fx = clamp_val(t->x << 8, fx - 256, fx + 256);
		if (abs(t->drag_run_y) == 7 || (turned && t->drag_run_y))
			t->fy = clamp_val(t->y << 8, fy - 256, fy + 256);
		return false;
	}
	s32 ex = p[0].x + p[1].x + p[2].x, rx = p[5].x + p[6].x + p[7].x;
	s32 ey = p[0].y + p[1].y + p[2].y, ry = p[5].y + p[6].y + p[7].y;
	/* A turn can cancel the net displacement of a fast stroke. Check
	 * actual distance walked, not just the end points, and leave quick
	 * flicks and reversals to the HX turn filter. Host time is in 100 us.
	 */
	int path_x = 0, path_y = 0, duration = 0;
	for (int i = 1; i < 8; ++i) {
		path_x += abs(p[i].x - p[i - 1].x);
		path_y += abs(p[i].y - p[i - 1].y);
		duration += p[i].dt;
	}
	if (10 * (path_x + path_y) > duration)
		return false;
	*corner = gk_drag_corner(p);
	/* Three times the separation of the first and last three sample
	 * means. Use measured intervals, including 60/120 Hz transitions.
	 */
	s32 elapsed = p[1].dt + 2 * p[2].dt + 3 * (p[3].dt + p[4].dt + p[5].dt)
		    + 2 * p[6].dt + p[7].dt;
	s32 tail = p[6].dt + 2 * p[7].dt;
	s32 ux = rx - ex, uy = ry - ey;
	if (ux * dx + uy * dy < dist || ux * ux + uy * uy < 81 ||
	    t->vx * ux + t->vy * uy < -2 * (abs(ux) + abs(uy)))
		return false;
	/* HX uses both axes to choose its gain. Advancing either one on a
	 * simultaneous diagonal start can hurt the next reversal. Require
	 * the other axis to have settled or to have been travelling in one
	 * direction already while this axis was still at rest. */
	bool quiet_x = p[5].x == p[6].x && p[6].x == p[7].x;
	bool quiet_y = p[5].y == p[6].y && p[6].y == p[7].y;
	bool start_x = p[0].x == p[1].x && path_x == abs(dx) &&
		(quiet_y || (p[0].y != p[1].y && path_y == abs(dy))) &&
		gk_drag_run_start(p[5].x - p[4].x, p[6].x - p[5].x, p[7].x - p[6].x, p);
	bool start_y = p[0].y == p[1].y && path_y == abs(dy) &&
		(quiet_x || (p[0].x != p[1].x && path_x == abs(dx))) &&
		gk_drag_run_start(p[5].y - p[4].y, p[6].y - p[5].y, p[7].y - p[6].y, p);
	t->fx = gk_drag_axis(fx, t->fx, t->x, ex, rx, elapsed, p[7].dt,
			     tail, p[0].x, start_x);
	t->fy = gk_drag_axis(fy, t->fy, t->y, ey, ry, elapsed, p[7].dt,
			     tail, p[0].y, start_y);
	return false;
}

/* Offset the report only. Feeding the corner correction into the HX velocity
 * would change the gain of the next fine adjustment. Keep the result between
 * the ordinary report and this measurement, and never undo an earlier offset
 * by moving away from the new measurement. Once the corner ends, a zero
 * step lets HX catch up without dragging the report back. */
static s16 gk_drag_report(s32 old, s32 next, s32 offset, s32 raw, s32 step)
{
	s32 prev = ((old + 128) >> 8) + offset;
	s32 filtered = (next + 128) >> 8;
	s32 pos = clamp_val(prev + step, min(filtered, raw), max(filtered, raw));
	pos = filtered + DIV_ROUND_CLOSEST(pos - filtered, 2);
	return clamp_val(pos, min(prev, raw), max(prev, raw)) - filtered;
}

static bool gk_drag_update(const struct hx_algo *a, struct hx_track *t, bool ready,
			   s32 fx, s32 fy)
{
	bool corner = false;
	bool unlock = gk_drag_filter(a, t, ready, fx, fy, &corner);
	if (corner || t->drag_report_x || t->drag_report_y) {
		t->drag_report_x = gk_drag_report(fx, t->fx, t->drag_report_x,
						  t->x, corner ? t->vx : 0);
		t->drag_report_y = gk_drag_report(fy, t->fy, t->drag_report_y,
						  t->y, corner ? t->vy : 0);
	}
	return unlock;
}
