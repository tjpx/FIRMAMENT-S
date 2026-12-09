# -*- coding: utf-8 -*-
"""P2a D-term property tests: derivative of filtered GYRO (measurement only).

Replicates the patched Controller.c D path:
    g1 += (g - g1) * k        (PT1 60 Hz, k = 376.99 * 0.002 = 0.754)
    g2 += (g1 - g2) * k
    d_signal = -376.99 * (g1 - g2)      (negative: opposes rotation)
    D = clamp(Kd * d_signal, +/-0.5)
"""

import math

K = 376.99112 * 0.002

def dterm(g_samples, kd):
    g1 = g2 = 0.0
    out = []
    for g in g_samples:
        g1 += (g - g1) * K
        g2 += (g1 - g2) * K
        sig = -376.99112 * (g1 - g2)
        out.append(max(-0.5, min(0.5, kd * sig)))
    return out

# 1) a stick step (gyro unchanged) must NOT kick D (old error-D would spike)
d = dterm([0.0] * 50, 0.004)
assert max(abs(v) for v in d) < 1e-6, d

# 2) growing gyro oscillation -> D opposes the gyro derivative
samples = [3.0 * math.sin(2 * math.pi * 7.4 * i * 0.002) for i in range(800)]
d = dterm(samples, 0.004)
dg = [samples[i] - samples[i-1] for i in range(1, len(samples))]
n = len(dg)
mean_d = sum(d[1:]) / n
mean_g = sum(dg) / n
cov = sum((d[i+1]-mean_d) * (dg[i]-mean_g) for i in range(n)) / n
var_d = sum((v-mean_d)**2 for v in d[1:]) / n
var_g = sum((v-mean_g)**2 for v in dg) / n
corr = cov / math.sqrt(var_d * var_g)
print('corr(D, dg/dt) = %.3f' % corr)
assert corr < -0.9, corr
print('ALL DTERM (P2a) TESTS PASSED')
