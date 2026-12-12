# -*- coding: utf-8 -*-
"""独立复现 manual_throttle_guard 的数学，验证其性质。"""

PWM_MIN, PWM_MAX, STOP_THR = 1000.0, 2000.0, 1005.0

def guard(motors, thr_cmd, ctrl_mode=3, status=3):
    # Acro (2) is left to airmode; only Stabilize (3) and Manual (1) are guarded.
    if ctrl_mode == 2 or ctrl_mode > 3 or status != 3:
        return list(motors), 'skip'
    thr = min(max(float(thr_cmd), PWM_MIN), PWM_MAX)
    if thr <= STOP_THR:
        return [1000, 1000, 1000, 1000], 'stop'
    m = [float(x) for x in motors]
    mean = sum(m) / 4
    if mean <= thr:
        return list(motors), 'below'
    up = max(m[i] - mean for i in range(4))
    dn = max(mean - m[i] for i in range(4))
    k = 1.0
    if up > PWM_MAX - thr:
        k = min(k, (PWM_MAX - thr) / up)
    if dn > thr - PWM_MIN:
        k = min(k, (thr - PWM_MIN) / dn)
    out = []
    for i in range(4):
        v = thr + (m[i] - mean) * k
        v = min(max(v, PWM_MIN), PWM_MAX)
        out.append(int(v + 0.5))
    return out, 'clamp(k=%.4f)' % k

def run(name, motors, thr, mode=3, status=3):
    out, tag = guard(motors, thr, mode, status)
    mean = sum(out) / 4
    print('%-34s in=%-26s thr=%-5s -> %-26s mean=%7.1f  %s' % (name, motors, thr, out, mean, tag))
    return out, mean

# 1. 新日志事故瞬间（thr=1190, motors 顶格 corr）
out, mean = run('incident t=40.00', [1881, 1100, 1181, 1398], 1190)
assert abs(mean - 1190) < 0.51, mean
assert out[0] + out[1] + out[2] + out[3] == 4 * 1190, out  # mean 精确

# 2. 油门到底 -> 停桨
out, mean = run('zero stick', [1099, 1406, 1000, 1363], 1000)
assert out == [1000] * 4

# 3. 均值已低于指令 -> 不动
out, mean = run('below command (safe)', [1100, 1150, 1120, 1180], 1300)
assert out == [1100, 1150, 1120, 1180]

# 4. 非手动模式 -> 跳过
out, mean = run('altctl mode (skip)', [1500, 1500, 1500, 1500], 0, mode=4)
assert out == [1500] * 4

# 4b. Acro -> 交给 airmode（跳过守卫）
out, mean = run('acro (skip, airmode)', [1700, 1055, 1700, 1055], 1200, mode=2)
assert out == [1700, 1055, 1700, 1055]

# 5. 未解锁 -> 跳过
out, mean = run('standby (skip)', [1150] * 4, 0, status=2)
assert out == [1150] * 4

# 6. 极端：thr=2000，均值低于指令 -> 不干预
out, mean = run('thr=2000', [1900, 1200, 1200, 1400], 2000)
assert out == [1900, 1200, 1200, 1400]

# 7. 极端：低油门 1010，大差动
out, mean = run('thr=1010 huge diff', [1800, 1200, 1300, 1500], 1010)
assert abs(mean - 1010) < 0.51
assert min(out) >= 1000 and max(out) <= 2000

# 8. 全等电机（up=dn=0）
out, mean = run('all equal', [1400] * 4, 1300)
assert out == [1300] * 4

print('\nALL GUARD PROPERTY TESTS PASSED')
