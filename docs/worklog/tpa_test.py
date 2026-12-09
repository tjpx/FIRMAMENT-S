# -*- coding: utf-8 -*-
"""TPA (throttle PID attenuation) property tests.

Replicates the TPA patch in Controller.c:
    thr = (throttle_cmd - 1000) / 1000
    bp  = (MC_TPA_BREAKPOINT - 1000) / 1000
    factor = 1                                  (thr <= bp)
           = 1 - rate*(thr-bp)/(1-bp)           (thr > bp, clamped to >=0.05)
Applied to roll/pitch P and D only; yaw is not attenuated.
"""

def tpa_factor(thr_us, rate, bp_us):
    if rate <= 0.0:
        return 1.0
    thr = (thr_us - 1000.0) * 0.001
    bp = (bp_us - 1000.0) * 0.001
    bp = min(max(bp, 0.0), 0.99)
    if thr <= bp:
        return 1.0
    thr = min(thr, 1.0)
    f = 1.0 - rate * (thr - bp) / (1.0 - bp)
    return max(f, 0.05)

# below breakpoint: no attenuation
assert tpa_factor(1250, 0.5, 1350) == 1.0
# above breakpoint: linear attenuation
assert abs(tpa_factor(1550, 0.5, 1350) - 0.8462) < 1e-3
assert abs(tpa_factor(2000, 0.5, 1350) - 0.5) < 1e-6
# rate=0 disables
assert tpa_factor(1300, 0.0, 1350) == 1.0
# rate=1 hides P/D at full throttle (floor 0.05)
assert abs(tpa_factor(2000, 1.0, 1350) - 0.05) < 1e-6
print('ALL TPA TESTS PASSED')
