# -*- coding: utf-8 -*-
"""P2b (iterm relax / anti-windup) + P3-4 (anti-gravity) property tests.

Replicates bf_iterm_factor() in Controller.c:
    scale = 1
    relax:   r = min(1, |dcmd| * 0.02); scale *= 1 - MC_ITM_RELAX * r
    windup:  if MC_ITM_WINDUP_EN and (torque >= AUTH and err > 0) or
             (torque <= -AUTH and err < 0): scale = 0
    AG:      only for roll (axis 0) / pitch (axis 1):
             ag = min(1, |thr - thr_lp| * 10); scale *= 1 + MC_AG_GAIN * ag * (1 - thr)
"""

AUTH = 0.5

def factor(dcmd, err, torque, thr, thr_lp, relax, ag_gain, windup_en=1, axis=0):
    scale = 1.0
    if relax > 0.0:
        r = min(1.0, abs(dcmd) * 0.02)
        scale *= 1.0 - relax * r
    if windup_en and ((torque >= AUTH and err > 0.0) or (torque <= -AUTH and err < 0.0)):
        scale = 0.0
    if ag_gain > 0.0 and axis != 2:   # yaw excluded from AG
        ag = min(1.0, abs(thr - thr_lp) * 10.0)
        scale *= 1.0 + ag_gain * ag * (1.0 - thr)
    return scale

# relax: no setpoint change -> no effect; fast change -> full relax
assert abs(factor(0, 0, 0, 0.25, 0.25, 0.5, 0) - 1.0) < 1e-6
assert abs(factor(50, 0, 0, 0.25, 0.25, 0.5, 0) - 0.5) < 1e-6
assert abs(factor(25, 0, 0, 0.25, 0.25, 0.5, 0) - 0.75) < 1e-6

# anti-windup: enabled (default) -> freeze at saturation
assert factor(0, +0.1, AUTH, 0.25, 0.25, 0, 0) == 0.0
assert factor(0, -0.1, -AUTH, 0.25, 0.25, 0, 0) == 0.0
# disabled -> plain integration
assert abs(factor(0, +0.1, AUTH, 0.25, 0.25, 0, 0, windup_en=0) - 1.0) < 1e-6
# saturated but error already unloads -> keep integrating
assert abs(factor(0, -0.1, AUTH, 0.25, 0.25, 0, 0) - 1.0) < 1e-6

# anti-gravity: roll/pitch only; yaw ignored (throttle punch must not yaw)
assert abs(factor(0, 0, 0, 0.25, 0.15, 0, 0.5, axis=0) - 1.375) < 1e-6
assert abs(factor(0, 0, 0, 0.25, 0.15, 0, 0.5, axis=1) - 1.375) < 1e-6
assert abs(factor(0, 0, 0, 0.25, 0.15, 0, 0.5, axis=2) - 1.0) < 1e-6
assert abs(factor(0, 0, 0, 1.0, 0.9, 0, 0.5) - 1.0) < 1e-6
print('ALL ITERM/AG TESTS PASSED')
