# -*- coding: utf-8 -*-
"""Property tests for the Betaflight-like QuadX mixer patch and the
firmware-side guard/idle logic.

Replicates:
- Controller.c QuadX block (BF legacy airmode: minimal shift, range scaling)
- control_interface.c manual_throttle_guard (collective clamp + idle floor of
  MC_MOTOR_IDLE=1055us; only disarm (status 1) stops the motors)
"""

PWM_MIN = 1000.0
PWM_MAX = 2000.0

def bf_mix(d, throttle, airmode):
    """d: differential per motor (normalized), throttle: 0..1."""
    hmax = max(d)
    hmin = min(d)
    rng = hmax - hmin
    if airmode or throttle >= 0.5:
        trans = 1.0
    elif throttle <= 0.0:
        trans = 0.5
    else:
        trans = 0.5 + throttle
    norm = trans / rng if rng > 1.0 else trans
    tmin = -hmin * norm
    tmax = 1.0 - hmax * norm
    t = min(max(throttle, tmin), tmax)
    return [min(max(t + x * norm, 0.0), 1.0) for x in d]

def guard(motors_01, thr_cmd_01, limit_en=True, idle=1055.0):
    """motors_01: normalized 0..1; thr_cmd_01: 0..1 command."""
    m = [x * 1000.0 + 1000.0 for x in motors_01]
    thr = min(max(thr_cmd_01 * 1000.0 + 1000.0, PWM_MIN), PWM_MAX)
    if limit_en:
        mean = sum(m) / 4.0
        if mean > thr:
            up = max(x - mean for x in m)
            dn = max(mean - x for x in m)
            k = 1.0
            if up > PWM_MAX - thr:
                k = min(k, (PWM_MAX - thr) / up)
            if dn > thr - PWM_MIN:
                k = min(k, (thr - PWM_MIN) / dn)
            m = [min(max(thr + (x - mean) * k, PWM_MIN), PWM_MAX) for x in m]
    m = [max(x, idle) for x in m]
    return [int(x + 0.5) for x in m]

# --- mixer cases -----------------------------------------------------------
# 1. no differential, mid throttle -> unchanged
assert bf_mix([0, 0, 0, 0], 0.5, True) == [0.5] * 4
# 2. airmode ON, low throttle, saturated differential -> minimal shift
assert bf_mix([0.9, -0.9, 0.9, -0.9], 0.2, True) == [1.0, 0.0, 1.0, 0.0]
# 3. airmode OFF, same input -> differential scaled by transition (0.7)
out = bf_mix([0.9, -0.9, 0.9, -0.9], 0.2, False)
assert abs(out[0] - 0.7) < 1e-6 and abs(out[1]) < 1e-6, out
# 4. small differential fits -> throttle untouched
out = bf_mix([0.2, -0.2, 0.2, -0.2], 0.5, True)
assert abs(out[0] - 0.7) < 1e-6 and abs(out[1] - 0.3) < 1e-6, out
# 5. low throttle, small differential -> minimal shift up to 0.15
out = bf_mix([0.15, -0.15, 0.15, -0.15], 0.1, True)
assert abs(out[0] - 0.3) < 1e-6 and abs(out[1]) < 1e-6, out

# --- guard / idle cases ----------------------------------------------------
# 6. guard clamps the airmode shift back to the command (thrust first),
#    then the idle floor lifts the low motors to 1055us
g = guard([1.0, 0.0, 1.0, 0.0], 0.2)
assert g == [1400, 1055, 1400, 1055], g
# 7. zero throttle -> idle floor, NOT motor stop
g = guard([0.0, 0.0, 0.0, 0.0], 0.0)
assert g == [1055, 1055, 1055, 1055], g
# 8. zero throttle with differential -> clamped to command then idled
g = guard([0.5, 0.0, 0.5, 0.0], 0.0)
assert g == [1055, 1055, 1055, 1055], g
# 9. guard disabled -> airmode shift preserved, idle still applied
g = guard([1.0, 0.0, 1.0, 0.0], 0.2, limit_en=False)
assert g == [2000, 1055, 2000, 1055], g
# 10. below command is untouched (safe direction)
g = guard([0.1, 0.2, 0.15, 0.2], 0.3)
assert g == [1100, 1200, 1150, 1200], g

print('ALL MIXER/GUARD TESTS PASSED')
