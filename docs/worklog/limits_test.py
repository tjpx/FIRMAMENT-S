# -*- coding: utf-8 -*-
"""P2d: derived rate-loop limits (single MC_RATE_AUTH knob).

Replicates update_rate_limits() in control_interface.c:
    auth = clamp(MC_RATE_AUTH, 0.05, 1.0)
    D clamp = +/-auth
    I clamp = +/-0.4 * auth
Old defaults (D 0.5, I 0.2) are reproduced at auth = 0.5.
"""

def limits(auth):
    a = min(max(auth, 0.05), 1.0)
    return a, 0.4 * a

# defaults: no numeric regression
a, i = limits(0.5)
assert abs(a - 0.5) < 1e-9 and abs(i - 0.2) < 1e-9

# single knob scales both clamps together
a, i = limits(0.8)
assert abs(a - 0.8) < 1e-9 and abs(i - 0.32) < 1e-9

# clamped to sane range
assert limits(2.0)[0] == 1.0 and limits(0.0)[0] == 0.05
print('ALL LIMIT (P2d) TESTS PASSED')
