# FMT acro 算法详解（旧实现 → 新实现 → BF/PX4/AP 对照 → 前后数据）

## 摘要（对外讲解版，2026-12-12）

**一句话**：FMT 原来的四轴控制环在"低油门 / 高油门 / 打杆 / 饱和"四类工况下各有一个结构性缺陷；
我们参照 BF/PX4/AP 的做法逐个修复，并用 20+ 份飞行日志验证。**调参不是重点，结构对齐才是。**

| # | 问题（现象） | 修复（算法） | 关键证据 |
|---|---|---|---|
| A1 | 低油门冲天（固定 +0.2 集体平移、死区、scale≥0.5） | BF 式最小平移 + range 归一化 + `MC_AIRMODE` 门控 | mlog1_old/crash：20% 油门→40% 推力；修复后均值=指令 |
| A2 | 停桨与油门混在一起、零油门可到 1000 | 停桨只由 disarm；armed 怠速地板 1055 µs | mlog4 89% 帧到 1000 → mlog5 0% |
| A3 | 集体推力可高于油门指令 | 守卫：均值钳到指令，差动按 k 缩放 | mlog3 均值偏差 ±1 µs |
| A4 | 高油门 7~8 Hz 振荡（环路增益随油门升高） | TPA：P/D 按油门线性衰减 | mlog6 高油门自激 → mlogE 1459 µs 无异常 |
| A5 | 打杆撞 D / D 饱和 / 相位滞后发散 | D 改测量值导数 + 60 Hz 双 PT1 | mlog7 发散 → mlogB/C 稳定；dterm_test |
| A6 | 4 个独立限幅旋钮，与增益无比例 | 单一 `MC_RATE_AUTH`（D=±AUTH、I=±0.4×AUTH） | limits_test；AUTH=0.5 复现旧值 |
| A7 | 稳定性边界不明 | 实测：P=0.08 发散、0.07 室内稳、**室外 0.07 自激 → 0.06 稳** | mlogD / F / G / H |
| A8 | I 项 windup / 打杆拖尾 | iterm relax + 饱和冻结（`MC_ITM_WINDUP_EN` 可关） | iterm_test；**relax=0.5 实测无漂移**（mlogQ） |
| A9 | 无 anti-gravity | 油门 PT1 5 Hz 高通放大 I（**仅 roll/pitch**） | mlogN 发现 yaw 左偏 → 已修；AG=0.4 实测正常（mlogO/P） |
| A10 | yaw 迟滞（先误判为速率环） | 指令链 `MC_YAW_P × heading_error`；MC_YAW_P 2.5→4.0；yaw P≤0.55 | mlogS/T/U（cmd 峰值 0.4→1.99）；mlogV/W（0.7 自激） |
| A11 | Acro 满杆只有 180°/90°/s，且不可调 | `MC_ACRO_RATE_PQ/R` 参数，只影响 Acro 分支 | mlogY 全杆滚转 270~345°/s；mlogZ pitch 入口过冲 2× |
| A12 | 守卫抵消 airmode，低油门权限不足 | Acro（ctrl_mode=2）不守卫，交给 airmode | guard_test.py Acro 用例；k 公式见 A12 |

**讲解要点**（别人问起时按这四句说）：
1. 每个修复都对应"旧代码哪里错、新算法为什么对、BF/PX4/AP 怎么做、前后数据"（见各 A 节）；
2. 核心设计原则：**限幅由输出尺度推导**（A6）、**D 只对测量值求导**（A5）、
   **推力契约优先**（A1/A3）、**I 项必须有抗饱和**（A8）、**Acro 权限优先、Stabilize 推力优先**（A12）；
3. 所有改动都是**参数化、可回滚**的（`param set` 即可），并有性质测试（附录 B）；
4. 数据来源是原始飞行日志（附录 C/D/F），不是"感觉"。



> 本文是 [README.md](README.md) §2.5 的展开版，所有行号基于当前分支
> （`target/sieon/s1`，Controller.c 4950 行、control_interface.c 398 行）。
> 配套报告：[FMT_vs_Betaflight_acro_report.md](FMT_vs_Betaflight_acro_report.md)。

## 0. 阅读约定

### 0.1 单位与归一化

| 量 | 单位 | 说明 |
|---|---|---|
| 油门 / 电机指令 | µs（1000~2000） | FMT 全链路用 PWM 微秒 |
| 归一化油门 `thr` | 0~1 | `(throttle_cmd - 1000) / 1000` |
| 力矩 `rtb_Sum[3]` | 归一化 | **1.0 = 满差动 = 1000 µs 的差动范围**（±500 µs） |
| 角速率 | rad/s | INS 输出（EKF）为 rad/s；BF 用 deg/s（15 dps ≈ 0.26 rad/s） |
| 控制周期 | 2 ms（500 Hz） | `CONTROL_EXPORT.period = 2` |
| FMS 周期 | 4 ms（250 Hz） | 姿态/杆量指令更新率 |
| 日志 IMU | 500 Hz | mlog |

力矩归一化的含义：`rtb_Sum = 0.5` 表示"某轴要求 ±500 µs 的差动"。混控把差动除以 `range`
再乘 `norm` 后写进电机，所以**力矩单位与电机差动是同一把尺子**。

### 0.2 信号流

```
                 ┌──────────────── 速率环（500 Hz，Controller_step）──────────────┐
INS rates  ─────>│ e = rate_cmd − gyro                                            │
（rad/s）        │ P = Kp · LP30(e)                                               │
                 │ I = clamp(∫Ki·e, ±0.4·AUTH)                                    │
                 │ D = clamp(Kd · (−ω·(LP60(g) − LP60(LP60(g)))), ±AUTH)   ← A5    │
                 │ FF = 1.111 · deadzone(rate_cmd, ±0.1) · Kff                     │
                 │ Σ = (P·tpa + I) + D·tpa + FF                     ← A4（tpa）    │
                 └───────────────────────────┬────────────────────────────────────┘
                                             │ rtb_Sum[3]（力矩）
FMS throttle_cmd ───────────────────────────>│ 混控（QuadX，BF 式最小平移）← A1
                                             ▼
                                    4 路电机 [0,1]
                                             │
                                  守卫（control_interface.c）← A2/A3
                                             ▼
                                     PWM 1000~2000
```

### 0.3 代码位置总览

| 项 | 文件 | 行号 |
|---|---|---|
| A1 混控 | `Controller.c` | 4382-4458（`PATCH (hand-edit): Betaflight-like airmode`） |
| A1 状态开关 | `Controller.c` | 4463-4478（1→1000 / 2→1150 / 3→正常） |
| A2 怠速地板 | `control_interface.c` | 268-283 |
| A2 停桨 | `Controller.c` | 4463-4470 |
| A3 守卫 | `control_interface.c` | 199-283 |
| A4 TPA 计算 | `Controller.c` | 1650-1678 |
| A4 TPA 应用 | `Controller.c` | 1698-1750 |
| A5 D 结构 | `Controller.c` | 1566-1602 |
| A5 D 增益/限幅 | `Controller.c` | 1606-1648 |
| A6 限幅 | `control_interface.c` | 310-324、337 |
| A8/A9 I 项因子 | `Controller.c` | `bf_iterm_factor()` 41-95；调用 4655-4672 |
| 参数表 | `control_interface.c` | 34-90 |

---

## A1 低油门冲天：从"固定 ±0.2 平移"到 BF 式最小平移

### A1.1 问题与证据

旧生成代码在 `AIRFRAME==1`（QuadX）分支里做的是：

```c
/* 旧逻辑（已删除，摘要） */
corr = clamp(corr, -0.2, 0.2);              // 固定 ±0.2 的集体平移
throttle = throttle + corr;                  // 直接抬油门
// 差动再经过 [0.1, 0.9] 死区 + scale >= 0.5 + R_Remix 重混
```

后果（日志证据）：

- `mlog1_old_20261109.bin`：20% 油门被抬到 **40% 推力**；收杆到底仍有 **~21% 推力**；翻滚后 disarm；
- `mlog1_crash_20261208.bin`：corr 顶格 +0.2，±15 rad/s 发散，1.2 s 内炸机；
- 根因：平移量是**常数**且**不按差动实际需要量计算**，加上死区/缩放把差动形状压坏，
  任何模式（手动/自稳/自动）都生效，没有开关。

### A1.2 新算法（逐行注释）

```c
/* Controller.c:4382 */
{
  real32_T bf_d[4];          /* 每路电机的差动（零均值） */
  real32_T bf_hmax = 0.0F;   /* max(d_i) */
  real32_T bf_hmin = 0.0F;   /* min(d_i) */
  real32_T bf_range;         /* 差动总跨度 */
  real32_T bf_norm;          /* 差动缩放系数 */
  real32_T bf_trans;         /* airmode 过渡系数（0.5~1） */
  real32_T bf_tmin, bf_tmax; /* 集体油门的可行区间 */

  /* ① 每桨差动：roll 用 pq_column[i]，pitch 用 pq_column[i+4]，yaw 用 r_column[i] */
  for (i_e = 0; i_e < 4; i_e++) {
    bf_d[i_e] = r_column[i_e] * yaw
              + pq_column[i_e + 4] * pitch
              + pq_column[i_e] * roll;
    if (bf_d[i_e] > bf_hmax) bf_hmax = bf_d[i_e];
    if (bf_d[i_e] < bf_hmin) bf_hmin = bf_d[i_e];
  }
  bf_range = bf_hmax - bf_hmin;          /* ② 差动跨度 */

  /* ③ airmode 过渡：MC_AIRMODE=1 或油门≥0.5 → 满权限；否则 0.5+throttle */
  if ((MC_AIRMODE != 0U) || (rtb_new_throttle_e >= 0.5F)) {
    bf_trans = 1.0F;
  } else if (rtb_new_throttle_e <= 0.0F) {
    bf_trans = 0.5F;
  } else {
    bf_trans = 0.5F + rtb_new_throttle_e;
  }

  /* ④ 归一化：跨度超过 1 才缩，否则保持 1（不压差动形状） */
  bf_norm = (bf_range > 1.0F) ? bf_trans / bf_range : bf_trans;

  /* ⑤ 集体油门的可行区间：t + d_i*norm ∈ [0,1] ∀i */
  bf_tmin = -bf_hmin * bf_norm;          /* 下界：最低那路刚好到 0 */
  bf_tmax = 1.0F - bf_hmax * bf_norm;    /* 上界：最高那路刚好到 1 */

  /* ⑥ 把油门钳进可行区间（区间退化时取中点） */
  if (bf_tmin > bf_tmax) {
    rtb_new_throttle_e = (bf_tmin + bf_tmax) * 0.5F;
  } else if (rtb_new_throttle_e < bf_tmin) {
    rtb_new_throttle_e = bf_tmin;
  } else if (rtb_new_throttle_e > bf_tmax) {
    rtb_new_throttle_e = bf_tmax;
  }

  /* ⑦ 输出：油门 + 缩放后的差动，再钳到 [0,1] */
  for (i_e = 0; i_e < 4; i_e++) {
    rtb_Divide1_n = bf_d[i_e] * bf_norm + rtb_new_throttle_e;
    if (rtb_Divide1_n > 1.0F) rtb_Divide1_n = 1.0F;
    else if (rtb_Divide1_n < 0.0F) rtb_Divide1_n = 0.0F;
    rtb_floating_yaw_e[i_e] = rtb_Divide1_n;
  }
}
```

### A1.3 为什么"最小平移 = −min(d)·norm"

设缩放后的差动为 `s_i = d_i·norm`，其最小/最大为 `m = hmin·norm`、`M = hmax·norm`。
要满足 `t + s_i ∈ [0,1]`：

```
t ≥ -m        （否则最低那路 < 0）
t ≤ 1 - M     （否则最高那路 > 1）
```

所以**可行区间**是 `[-m, 1-M]`。原油门若落在区间内 → 不动（差动已装得下）；
低于下界 → 抬到 `-m`（**最小必要平移**）；高于上界 → 压到 `1-M`。
旧代码的 `corr = +0.2` 是"不管需要多少都抬 0.2"，这就是冲天的数学原因。

### A1.4 归一化系数为什么是 `trans/range`（range>1 时）

若 `range ≤ 1`，差动本身跨度不超过整个电机行程，不需要缩放，`norm = trans`（≤1）。
若 `range > 1`（三轴同时大指令），按比例缩到 `trans` 以内，**形状不变**（各轴比例保留），
只是幅度缩小；这对应 BF 的 `mixerScale`/`scaleAirmodeTransition` 语义。

### A1.5 BF / PX4 / APM 怎么做的

| 飞控 | 机制 | 关键点 |
|---|---|---|
| **Betaflight** | `mixer.c` 的 `applyMixerAdjustment`（legacy airmode） | 差动 `d_i`、`range`、`mixerScale`、最小平移；`FEATURE_AIRMODE` 门控；低油门过渡 `scaleAirmodeTransition`（0.5→1） |
| **PX4** | `mixer` 的 airmode（`MC_AIRMODE` 0/1/2） | **不是**最小平移：差动超出时**抬推力**（thrust boost）保证权限；与我们的 `MC_AIRMODE=1` 目标相似但实现不同 |
| **ArduPilot** | `AP_MotorsMatrix` | **没有 airmode**：饱和时**缩差动/降油门**（推力优先），不会主动抬集体推力 |

我们的实现取 BF 路线（最小平移），并提供 `MC_AIRMODE=0` 作为"推力优先"（接近 AP 行为）。

### A1.6 前后数据对比

| 指标 | 旧固件（`mlog1_old_20261109`） | 新固件（`mlog5`/`mlogB`） |
|---|---|---|
| 20% 油门时的推力 | 被 corr 抬到 ~40% | 均值 = 指令（守卫）或最小平移（airmode） |
| 收杆到底 | 仍有 ~21% 推力 | 怠速 1055 µs（≈5.5%），可 disarm 停桨 |
| 地面解锁发散 | ±15 rad/s，1.2 s 炸机 | mlogB/C 地面/悬停无异常 |
| 差动形状 | 被死区/scale≥0.5 压坏 | 按 range 归一化，形状保留 |

### A1.7 反证（常见质疑）

- **"为什么不干脆固定 +0.2？"** 固定值在低油门就是冲天（20%→40%），在高油门又不够用（差动仍被截断）。
- **"为什么不用 PX4 的 thrust boost？"** 那会让"油门杆 ≠ 推力"，正是用户要禁止的；我们用门控参数二选一。
- **"MC_AIRMODE=0 为什么是 0.5+throttle？"** 低油门时把差动降权（推力优先），到半油门以上恢复满权限，
  与 BF `scaleAirmodeTransition` 一致；不是线性插值到 0，避免低油门完全失去姿态权限。

---

## A2 停桨只由 disarm 决定 + 怠速地板

### A2.1 问题与证据

旧固件：
- `status == 2`（idle）硬编码 **1150 µs**（`Controller.c:4472-4478`）——不可调；
- 没有"armed 怠速"概念：零油门时电机可低到 1000（`mlog4`：89% 控制帧有电机到 1000 µs）；
- 一旦要"油门到底停桨"，就会把停桨和油门混在一起（用户明确否定了这个设计）。

`mlog7` 反例：守卫关闭 + airmode，零油门时混控把电机推到 **2000 µs**——说明"零油门"本身
不能保证安全，必须有 disarm 这个唯一停桨通道。

### A2.2 新算法

```c
/* Controller.c:4463：disarm 的唯一出口 */
switch (Controller_U.FMS_Out.status) {
 case 1:  /* disarm */
   motor[0..3] = 1000;   /* 硬停 */
   break;
 case 2:  /* idle（保留生成代码的 1150，模型侧可参数化） */
   motor[0..3] = 1150;
   break;
 case 3:  /* armed：正常混控 */
   ...
}

/* control_interface.c:268：armed 手动模式的怠速地板 */
uint16_t idle = mc_motor_idle;              /* 参数 MC_MOTOR_IDLE，默认 1055 */
if (idle < 1000) idle = 1000;
else if (idle > 2000) idle = 2000;
for (i = 0; i < 4; i++) {
  if (out->actuator_cmd[i] < idle) out->actuator_cmd[i] = idle;
}
```

### A2.3 BF / PX4 / APM 对照

| 飞控 | armed 怠速 | disarm |
|---|---|---|
| **BF** | `motor_idle` 默认 5.5%（≈1055 µs 等效）+ 可选 dynamic idle（按 RPM 闭环） | disarm → 1000 |
| **PX4** | `MOT_SPIN_ARM`（解锁前慢转）+ `MOT_SPIN_MIN`（armed 下限） | disarm → `PWM_MIN` |
| **APM** | `MOT_SPIN_ARM` + `MOT_SPIN_MIN` | disarm → `MOT_PWM_MIN` |

### A2.4 前后数据对比

| 指标 | 旧固件 | 新固件 |
|---|---|---|
| 零油门时电机到 1000 的帧占比 | `mlog4` **89%** | `mlog5` **0%**；`mlogE` **0%**（1% 到 1055） |
| 零油门时电机最低值 | 1000（停转） | 1055（怠速） |
| disarm 后 | 1000 | 1000（`mlogC` 21.91 s、`mlogE` 197.93 s 验证） |
| 零油门 + airmode 无守卫 | `mlog7`：电机被抬到 **2000** | 守卫开启后不再发生 |

### A2.5 反证

- **"为什么不是 1150？"** 1150 ≈ 15% 推力，落地后仍会顶；BF 5.5%（1055）足够防失步又不顶。
- **"为什么不做 dynamic idle？"** 需要 RPM/ESC 遥测闭环；当前 `drv_act.c` 的 DShot 遥测尚未被消费，列为后续。
- **"零油门为什么不停桨？"** 停桨会造成空中失步/翻转，且用户明确要求"停桨只由 disarm 决定"。

---

## A3 集体守卫：推力 ≤ 指令

### A3.1 问题与证据

`mlog1_old`：20% 油门被抬到 40%——混控的 corr 在"差动饱和"时会抬集体推力，
但没有上限约束；`mlog1_crash`：守卫版把均值钳回指令后，1.2 s 内仍发散但**推力不再冲高**。

### A3.2 新算法（只在手动姿态模式 + armed 生效）

```c
/* control_interface.c:199 */
if (Controller_U.FMS_Out.ctrl_mode > 3 || Controller_U.FMS_Out.status != 3) {
  return;   /* 自动模式/未解锁：不干预（垂直通道自己管油门） */
}

thr_cmd = clamp(throttle_cmd, 1000, 2000);       /* 指令本身也钳位 */
if (mc_safe_col_limit_en && mean > thr_cmd) {
  /* 只处理"推力被抬高"的方向；低于是安全瞬态 */
  up = max(m_i - mean);       /* 最高那路相对均值的上偏 */
  dn = max(mean - m_i);       /* 最低那路相对均值的下偏 */
  k = 1.0;
  if (up > 2000 - thr_cmd) k = (2000 - thr_cmd) / up;   /* 上偏装得下 */
  if (dn > thr_cmd - 1000) {
    k2 = (thr_cmd - 1000) / dn;                         /* 下偏装得下 */
    if (k2 < k) k = k2;
  }
  for (i = 0; i < 4; i++) {
    v = thr_cmd + (m_i - mean) * k;    /* 均值精确 = 指令，方向不变 */
    out->actuator_cmd[i] = clamp(v, 1000, 2000);
  }
}
```

**证明**：`mean(v_i) = thr_cmd + k·mean(m_i − mean) = thr_cmd + k·0 = thr_cmd`。
所以"均值 = 指令"是恒等式，与 `k` 无关；`k` 只决定差动保留多少。

### A3.3 BF / PX4 / APM 对照

| 飞控 | 是否有"推力≤指令"的守卫 |
|---|---|
| **BF** | 没有独立守卫；混控只在 airmode 时抬集体（且抬到刚好），非 airmode 时缩差动——天然满足"推力不超" |
| **PX4** | airmode 主动抬推力（与守卫相反）；非 airmode 下混控饱和会缩差动 |
| **APM** | 混控饱和时缩差动/降油门，天然推力优先 |

我们的守卫是"FMT 版 airmode 在手动模式下的安全阀"：允许混控最小平移，但均值不得超过指令。

### A3.4 前后数据对比

| 指标 | 旧固件 | 新固件 |
|---|---|---|
| `mean(4 电机) − throttle_cmd` | `mlog1_old`：+20%（20%→40%） | `mlog3`：**±1 µs**；`mlog5`：+14 µs（怠速地板导致）；`mlog9/A`：±5 µs |
| 收杆到底推力 | ~21% | 怠速 1055（≈5.5%） |
| `MC_SAFE_COL_LIMIT_EN=0` | — | 允许 airmode 平移（`mlog7` 零油门到 2000 的反例） |

### A3.5 反证

- **"为什么只钳上方向？"** 平均推力低于指令是掉高，属于安全方向；钳它反而会掩盖动力不足。
- **"守卫和 airmode 冲突吗？"** 冲突只在"差动需要平移"时；守卫把平移压回指令，代价是差动被缩（可能振荡），
  这是"推力契约优先"的取舍；`MC_SAFE_COL_LIMIT_EN=0` 可切回权限优先。
- **"为什么 idle 地板造成 +14 µs 偏差？"** 某路被钳到 1000 后被抬到 1055，均值 +55/4≈+14；属于预期行为。

---

## A4 高油门振荡：TPA（油门 PID 衰减）

### A4.1 问题与证据

`mlog6`：油门 <1300 平稳（RMS 0.14~0.36）；>~1310 激发 **7~8 Hz** 极限环（RMS 4.4、峰值 9.8），
激发后降到 1210 仍持续（迟滞）。关键判据：
- **60~200 Hz 噪声底在平稳段/抖动段相同（0.02）→ 不是电机/桨高频振动**；
- 频率随增益变化（低油门 10.4 Hz → 高油门 7~8 Hz）→ **环路增益随油门上升**。
- 机理：桨推力 ∝ 转速²，`d(推力)/d(PWM) ∝ 油门`；同样的力矩指令在高油门产生更大角加速度。

### A4.2 新算法

```c
/* Controller.c:1650 */
bf_tpa_factor = 1.0F;
if (MC_TPA_RATE > 0 && ctrl_mode <= 3) {           /* 仅手动姿态模式 */
  bf_tpa_thr = (throttle_cmd - 1000) * 0.001F;      /* 归一化油门 0~1 */
  bf_tpa_bp  = (MC_TPA_BREAKPOINT - 1000) * 0.001F; /* 归一化断点 */
  bf_tpa_bp  = clamp(bf_tpa_bp, 0.0F, 0.99F);
  if (bf_tpa_thr > bf_tpa_bp) {
    bf_tpa_thr = min(bf_tpa_thr, 1.0F);
    bf_tpa_factor = 1.0F - MC_TPA_RATE * (bf_tpa_thr - bf_tpa_bp) / (1.0F - bf_tpa_bp);
    bf_tpa_factor = max(bf_tpa_factor, 0.05F);      /* 最少保留 5% */
  }
}
```

应用（只削 roll/pitch 的 P、D；I 与 FF 不削，yaw 不削）：

```c
rtb_Sum[0] = (Kp_roll * LP30(e) * tpa + I_roll) + D_roll * tpa + FF_roll;
rtb_Sum[1] = (Kp_pitch * LP30(e) * tpa + I_pitch) + D_pitch * tpa + FF_pitch;
rtb_Sum[2] = (Kp_yaw * LP30(e) + I_yaw) + D_yaw + FF_yaw;   /* 不衰减 */
```

数值（`MC_TPA_RATE=0.8`、断点 1280）：

| 油门 µs | 归一化 | tpa |
|---|---|---|
| ≤1280 | ≤0.28 | 1.00 |
| 1350 | 0.35 | 0.92 |
| 1400 | 0.40 | 0.87 |
| 1500 | 0.50 | 0.76 |
| 1700 | 0.70 | 0.53 |
| 2000 | 1.00 | 0.20 |

### A4.3 BF / PX4 / APM 对照

| 飞控 | 机制 | 默认/备注 |
|---|---|---|
| **BF** | `tpa_rate`（默认 65）、`tpa_breakpoint`（1350）、`tpa_mode`（D/PD）、低油门反向 TPA | 只削 D（默认）或 P+D；不削 I/FF |
| **PX4** | `pid_attenuations(tpa_breakpoint, tpa_rate)`：`tpa = 1 − rate·(\|thrust\|−bp)/(1−bp)`，roll/pitch，yaw=1 | 与我们的公式同源 |
| **APM** | **没有 TPA**：用 `MOT_THST_EXPO`（推力曲线线性化）+ `FLTD/FLTT` 滤波 + `INS_HNTCH` 油门陷波 | 解决同一问题的另一条路线 |

### A4.4 前后数据对比

| 工况 | 无 TPA | 有 TPA |
|---|---|---|
| `mlog6` 油门 1310~1370 | 7~8 Hz 增长，RMS 达 4.4 | 当时断点 1350，因子 ≥0.95，**几乎未生效**（教训：断点必须低于振荡起点） |
| `mlog7`（TPA 0.8@1280，油门≤1320） | — | 因子 ≥0.95，未生效；抖动由打杆激发（5~7 Hz） |
| `mlogE` 油门 1459 | — | 因子 ≈0.80，无异常（该段平稳） |

### A4.5 反证

- **"为什么只削 P/D 不削 I？"** I 是慢速配平，削它会造成稳态漂移；BF/PX4 也只削 P（和/或 D）。
- **"为什么不削 FF？"** FF 是杆量前馈，削它等于降低响应；BF 的 TPA 不作用于 FF。
- **"为什么断点 1280 而不是 1350？"** 1350 时因子 0.92，但用户的振荡从 1310 起——断点要设在振荡起点以下。
- **"TPA 能治所有高油门振荡吗？"** 不能：固定频率共振要靠陷波（P2c-2）；TPA 只治"增益随油门升高"。

### A4.6 适用范围（2026-12-10 确认）

- 当前门控：`Controller.c:1660` 的 `ctrl_mode <= 3`，即 **Manual / Acro / Stabilize 生效**；
  **Altitude / Position / Mission / Offboard 不生效**（因子保持 1.0）。
- 原因：自动模式的混控油门来自垂直速度环的 `rtb_Switch`，在 TPA 计算点（`rtb_Sum` 求和）之后；
  用 `FMS_Out.throttle_cmd` 代替会算错。
- 对照：BF 与 PX4 都是**全模式**（它们用实际推力/油门），APM 无 TPA。
- 补全方案：A) 混控块对 `rtb_Sum` 整体乘 TPA（削 I/FF，语义变）；B) TPA 拆 P/D 分量、用实际油门重算
  （需改生成代码数据流）；C) 维持现状。
- **决定：先完成手动模式飞行验证（V1~V5），之后再议 A/B/C。**

---

## A5 D 结构（P2a）：从"误差导数"到"测量值导数"

### A5.1 问题与证据

旧实现（生成代码）：

```c
/* I5 = LP30(e), I1 = LP30(I5), e = rate_cmd − gyro */
D_signal = 188.49556f * (I5 − I1);          /* ω=2π·30 */
D        = clamp(Kd · D_signal, ±0.2/±0.5);
```

传递函数：`H_old(s) = Kd · ω²s/(s+ω)²`，`ω=2π·30≈188.5`。

问题：
1. `e` 含 `rate_cmd`，**FMS 250 Hz 的台阶直接进 D**（打杆撞 D）；
2. 30 Hz 双低通在 7 Hz 处相位滞后 `2·atan(2π·7/188.5) ≈ 26°`；
3. `mlog10`：D 饱和约 **7 倍**（线性区 28.6 rad/s² vs 实测导数 202 rad/s²）；
4. `mlog9/A`：打杆后 7.4 Hz 从 0.1 涨到 3.7/3.5（发散）。

### A5.2 新算法

```c
/* Controller.c:1566 */
/* 两级 PT1 @ 60 Hz：k = 2π·60·0.002 = 0.754（250 Hz 奈奎斯特，安全） */
for each axis:
  bf_dterm_g1[i] += (g[i] − bf_dterm_g1[i]) * k;   /* g = INS 测量角速率 */
  bf_dterm_g2[i] += (bf_dterm_g1[i] − bf_dterm_g2[i]) * k;
  D_signal[i] = −376.99112f * (g1[i] − g2[i]);     /* 负号：反抗旋转 */
  D[i]        = clamp(Kd · D_signal[i], −AUTH, +AUTH);

/* reset 时 D 置 0（保留生成代码的 Switch） */
```

传递函数：`H_new(s) = Kd · ω²s/(s+ω)²`，`ω=2π·60≈377`，**输入是 g（测量值）而非 e**。

数值对比（7 Hz）：

| | 旧（30 Hz） | 新（60 Hz） |
|---|---|---|
| 幅值 \|H\|/Kd | 41.7 | 43.4（更接近理想微分 44） |
| 相位滞后 | ≈26.2° | ≈13.3° |
| 打杆阶跃 | 直接进 D | 不进 D（阶跃 D < 1e-6） |

### A5.3 BF / PX4 / APM 对照

| 飞控 | D 的输入 | D 滤波 | 备注 |
|---|---|---|---|
| **BF** | gyro（测量值）导数 | dterm LPF1/2 75~150 Hz + notch，D_min 动态 | 无 derivative kick |
| **PX4** | 测量角加速度（`IMU_DGYRO_CUTOFF`，二阶 30 Hz） | 专用低通 `_lp_filters_d` | 与 P2a 同路线 |
| **APM** | 误差导数（`AC_PID`），但**先滤波目标**（`FLTT`）+ D 滤波（`FLTD`）+ 误差滤波（`FLTE`） | 用"目标平滑"消除打杆冲击 | 另一种达标方式 |

### A5.4 前后数据对比

| 工况 | 旧 D 结构 | 新 D 结构（P2a） |
|---|---|---|
| 打杆机动（`mlog7`，D=0.001） | 激发后发散 ±13.4 rad/s | — |
| 同 P=0.07 悬停+机动（`mlogB/C`，D=0.003/0.004） | — | **稳定**：安静段 RMS 0.09、机动 ≤0.78 |
| P=0.08（`mlogD`，新 D 结构） | — | 仍发散（RMS 0.10→3.86）→ 说明边界由 P 主导，但 D 结构已不是根因 |
| D 饱和 | `mlog10` 7 倍 | 新结构下 D≈0.1~0.5（限幅 ±0.5），不再因阶跃打满 |

### A5.5 dterm 做到了什么程度（2026-12-11）

**已完成（P2a）**：
- D 输入 = **测量值（gyro）导数**，不再含 `rate_cmd`（消除 derivative kick）；
- D 滤波 = **两级 PT1 @ 60 Hz**（`Controller.c:1620-1643`），等效"微分 + dterm 低通"；
- D 限幅 = ±AUTH（自动推导，见 A6）；
- 性质测试 `dterm_test.py`（阶跃不撞 D、D 与 dω/dt 相关 −0.998）。

**未完成（P2c-2，动态滤波/陷波）**：
- BF 式**独立 dterm 滤波参数化**（BF 是 75~150 Hz；FMT 环 500 Hz，PT1 稳定上限 ~79.6 Hz，
  当前固定 60 Hz、未参数化）；
- **陷波**（静态/动态 SDFT）与 **RPM 滤波**（5 寸机高油门共振段）；
- **D_min 动态调度**（BF 的 dterm gain scheduling）；
- 前级陀螺滤波（`sensor_hub` B30/A30 固定 30 Hz）未动——它限制 D 的有效带宽。

**一句话**：dterm 的**结构**已对齐 BF/PX4（测量值 + 专用低通），
但**滤波链的完整度**（可调 cutoff/notch/RPM/D_min）还在 P2c-2，未做。

---


### A5.6 反证（常见质疑）

- **"为什么 60 Hz 不是 BF 的 75~150？"** FMT 环是 500 Hz，PT1 稳定要求 `ω·dt < 1` → 截止 ≤79.6 Hz；60 Hz 留余量（0.754/步）。
- **"为什么不用 AP 的目标滤波？"** 两者等价性：AP 滤波目标后 D 仍含误差导数，在 500 Hz/250 Hz 指令下仍会有台阶；
  P2a 直接切断了指令到 D 的通路，更彻底。若以后要 FF 平滑，可另加（P3-5）。
- **"为什么 D 仍要限幅？"** 还没有总力矩钳位（BF 的 pidSumLimit），D 单项限幅作为兜底；见 A6。
- **"为什么不把 30 Hz 陀螺滤波也改掉？"** sensor_hub 的 30 Hz Butter3 是全局前级，改它影响 EKF 与所有环；
  列为 P2c-2 的独立工作项。

---

## A6 限幅（P2d）：4 个旋钮 → 1 个权限参数

### A6.1 问题与证据

旧参数：`MC_RATE_D_MIN/MAX = ±0.2 或 ±0.5`、`MC_RATE_I_MIN/MAX = ±0.2`。
与增益无比例关系（`Kd=0.003` 与 `D_MAX=0.5` 没有任何换算依据），
导致"调限幅"的循环：`mlog10`（±0.2）D 饱和 7 倍；`mlog4`（±0.5）底部截断 89%；`mlog5` 83% 顶怠速地板。

### A6.2 新算法

```c
/* control_interface.c:301，每个控制周期（500 Hz）调用 */
#define MC_RATE_I_FRACTION 0.4f

float auth = clamp(mc_rate_auth, 0.05f, 1.0f);      /* MC_RATE_AUTH，默认 0.5 */
CONTROL_PARAM.MC_RATE_D_MIN = -auth;
CONTROL_PARAM.MC_RATE_D_MAX = +auth;
CONTROL_PARAM.MC_RATE_I_MIN = -MC_RATE_I_FRACTION * auth;
CONTROL_PARAM.MC_RATE_I_MAX = +MC_RATE_I_FRACTION * auth;
```

数值：

| AUTH | D 限幅 | I 限幅 |
|---|---|---|
| 0.4 | ±0.4 | ±0.16 |
| **0.5** | **±0.5** | **±0.2**（= 旧默认，无回归） |
| 0.8 | ±0.8 | ±0.32 |

### A6.3 BF / PX4 / APM 对照

| 飞控 | 限幅机制 |
|---|---|
| **BF** | `pidSumLimit` 500（R/P）/400（yaw）钳**总和**；`iterm_windup` 80% 派生 I 限幅；**无 D 单项限幅** |
| **PX4** | 积分限幅 `MC_RR_INT_LIM=0.30`（R/P）、`MC_YR_INT_LIM=0.30`（yaw）；总力矩 `constrain(torque, -1, 1)`；**无 D 单项限幅** |
| **APM** | `AC_PID` 的 I 限幅（`ILMI`/`IMAX`）+ `SMAX` 斜率限制 + 混控饱和；**无 D 单项限幅** |

### A6.4 前后数据对比

| 项 | 旧 | 新 |
|---|---|---|
| 限幅参数个数 | 4 个独立 | 1 个（`MC_RATE_AUTH`） |
| 0.5 时的数值 | D ±0.5 / I ±0.2 | 完全相同（`limits_test.py` 验证） |
| 与增益的关系 | 无 | D=Kd 的包络上限、I=配平上限，按权限比例 |
| 运行时生效 | `param set` 但无联动 | 每步刷新，改 AUTH 立即整体生效 |

### A6.5 反证

- **"为什么不直接抄 PX4 的 0.3？"** 单位相同但 PX4 有饱和停积分（抗饱和），FMT 没有（P2b）；
  先保守（0.2），等 P2b 后再提。
- **"为什么不加总力矩钳位？"** 混控的 range 归一化已把差动装进可用范围；总钳位是 BF 的等效做法，
  可作为 P2d 延伸（在 `rtb_Sum` 求和后钳 ±AUTH），但要先确认不会改变 airmode 的最小平移行为。
- **"为什么 I 系数是 0.4 不是 0.8？"** 0.8 会让 I 限幅 ±0.4（20% 油门差动），在无抗饱和时 windup 风险大；
  0.4 保持旧值，等 P2b 再评估。

---

## A7 稳定性边界：P=0.07 vs P=0.08

### A7.1 方法

对每份日志按 1 s 窗口计算 `gx/gy` 的 RMS、峰值、主频（加 Hann 窗的 DFT 峰值搜索），
观察 RMS 是否随时间单调增长；同时对机动段检查收敛。

### A7.2 数据

| 日志 | 配置 | 结果 |
|---|---|---|
| `mlogB/C` | P=0.07，室内 | 稳定：安静段 RMS 0.09、机动 ≤0.78、峰值 ≤2.5 |
| `mlogE` | P=0.07，室内 | 稳定：19 s、油门到 1459、RMS 0.09~1.39、峰值 ≤3.0、0% 到 2000 |
| `mlogD` | **P=0.08** | 打杆（roll ±0.5~0.76、pitch +0.65）后 5~7 Hz，RMS 0.10→0.45→0.70→0.87→2.21→**3.86**（约 6 s） |
| `mlogF/G` | **P=0.07，室外** | 风激发 **5~8 Hz 自激**：回中段 RMS 1.54~1.75、峰值 7.67、差动 287~315 µs |
| `mlogH` | **P=0.06，室外** | **稳定**：38 s、RMS 0.41、峰值 1.81、无自激、差动 121 µs |
| `mlogK/L` | P=0.06，室外 Position/混飞 | 稳定：RMS ≤0.61、峰值 ≤1.9 |

**结论：室外风扰动比室内更苛刻——P=0.07 在室内"稳"、室外会自激；P=0.06 才能覆盖室外。**

### A7.3 机理

- P ↑ → 开环增益 ↑ → 相位裕度 ↓；在 5~8 Hz 附近（LP30 相位滞后 + 60 Hz D 滤波 + 混控/截断非线性）
  出现净正反馈 → 极限环或发散；
- 频率随参数/振幅变化（10.4 → 8.7 → 7.4 → 5~8 Hz）说明是**非线性极限环**，不是固定共振；
- 室内没有持续扰动，边界内的模态不激发；室外风是**持续宽带激励**，把边界内的模态"点着"；
- D 能抬边界，但振幅大时 D 撞 ±AUTH（A6），实际阻尼受限。

### A7.4 结论与后续

- **室外基线冻结在 P=0.06**（D=0.004/0.005）；室内可到 0.07，但统一用 0.06 更安全；
- 要更高响应：先加 D（在 AUTH 内）或做 P2b（iterm relax）/P2c-2（滤波/陷波），而不是继续加 P；
- 每次只改一项、留日志，用同样的 1 s 窗口统计对比。

---

## A8 I 项抗饱和 + iterm relax（P2b，2026-12-10）

### A8.1 问题

饱和（差动顶到电机/怠速地板）或快速打杆时，I 项仍按 `Ki·e·dt` 累积：
- 饱和期间 windup，回中后 I 缓慢卸载 → 漂移/回弹；
- 打杆瞬间 e 很大，I 抢在 P/D 前面累积 → 机动后"拖尾"。

### A8.2 算法（`Controller.c` 的 `bf_iterm_factor()`）

```c
scale = 1;
/* ① setpoint relax：按速率指令的斜率淡化 I */
if (MC_ITM_RELAX > 0) {
    r = min(1, |d(rate_cmd)/dt| * 0.02);      /* 50 rad/s² → 全放松 */
    scale *= 1 - MC_ITM_RELAX * r;
}
/* ② anti-windup：输出已到权限上限且误差仍同向 → 冻结 I */
if ((torque >= AUTH && err > 0) || (torque <= -AUTH && err < 0))
    scale = 0;
/* ③ anti-gravity（A9）：油门瞬变时放大 I */
if (MC_AG_GAIN > 0) {
    hpf = thr - lp5(thr);                     /* PT1 5 Hz 高通 */
    ag  = min(1, |hpf| * 10);                 /* 0.1 油门变化 → 满增益 */
    scale *= 1 + MC_AG_GAIN * ag * (1 - thr); /* 接近满油门时淡出 */
}
I_in = Ki * LP30(e) * scale;
```

参数：`MC_ITM_RELAX`（0~1，默认 **0 = 关**）、`MC_AG_GAIN`（0~1，默认 **0 = 关**）、
`MC_ITM_WINDUP_EN`（uint8，默认 **1 = 开**，设 0 可做"纯旧行为"对照）。
建议首次：`MC_ITM_RELAX=0.5`、`MC_AG_GAIN=0.5`，一次只开一个。

### A8.3 BF / PX4 / AP 对照

| 飞控 | 机制 |
|---|---|
| **BF** | `iterm_relax`（SETPOINT/GYRO/ROTATION 三种，按 P 项或陀螺斜率淡化 I）+ `iterm_windup`（I 限幅 80% 总和限幅） |
| **PX4** | 饱和时停止积分（`_rate_int` 抗饱和）+ `MC_RR_INT_LIM` 硬限幅 |
| **APM** | `AC_PID` 的 I 限幅 + `ILMI`（泄漏最小）+ 饱和处理 |

### A8.4 验证与反证

- 数学：`iterm_test.py`（relax 斜率、饱和冻结、误差卸载时恢复）；
- 飞行：悬停打杆→回中，看是否漂移；长时间饱和（低油门大差动）后释放，看是否回弹；
- **为什么默认关**：属于行为改变，需与现有基线对比后再启用；
- **为什么用 AUTH 作饱和阈值**：它暂时代理 BF 的 `pidSumLimit`（P2d 还没做总幅钳位）；
- **为什么不改 I 限幅**：P2d 已把它收敛为 `±0.4×AUTH`，抗饱和是"停止累积"，两者互补。

### A8.5 调参建议（2026-12-10 起）

| 步骤 | 参数 | 目的 | 判断 |
|---|---|---|---|
| 0 | `MC_ITM_WINDUP_EN=1`、`MC_ITM_RELAX=0`、`MC_AG_GAIN=0` | 等价验证（与 P2a 基线一致） | 复飞应和 mlogJ/K/L 一样稳定；若振荡回来，先查 P/D 是否被改 |
| 1 | `MC_AG_GAIN=0.5`（保持 relax=0） | 单独看 AG | V5 油门阶跃：`dh@+0.5s` 应比基线（0.05~0.93 m）更大（爬升更早）；若推油出现俯仰/横滚点头 → 降到 0.3；若几乎无变化 → 0.7 |
| 2 | `MC_ITM_RELAX=0.5`（AG 回 0） | 单独看 relax | 快速打杆回中：回中后漂移/回弹应减小；若稳态抗风变差（悬停慢漂）→ 降到 0.3；若回弹仍明显 → 0.7 |
| 3 | 两者都开（0.5/0.5） | 组合验证 | 同动作复飞，确认不互相放大 |

失败模式：
- `MC_ITM_RELAX` 过大 → I 建立慢，风里稳态漂移/配平不足；
- `MC_AG_GAIN` 过大 → 油门瞬变时 I 过冲，出现 1~2 Hz 点头/回弹；
- 两者都只影响 I 项，速率环的 5~8 Hz 模态不受影响（那要靠 P/D/滤波）。

## A9 anti-gravity（P3-4，2026-12-10）

### A9.1 问题

FMT 没有 AG：油门快速变化时 I 项按固定 Ki 慢慢补偿 → 推油掉高、收油回弹（`V5` 要量的就是它）。

### A9.2 算法

与 A8 的 ③ 共用（`MC_AG_GAIN`）：油门经 PT1 5 Hz 低通得到 `lp5`，高通 `hpf = thr − lp5`；
`ag = min(1, |hpf|·10)`；I 增益乘以 `1 + MC_AG_GAIN·ag·(1−thr)`。
- 油门上升 → `hpf > 0` → I 加速累积 → 更快补掉高；
- 油门下降 → `hpf < 0` → 同样放大（对称），但乘 `(1−thr)`，接近满油门时几乎不生效；
- 为什么用 I 而不是 P：AG 的目的是"快速配平"，P 放大反而增加振荡风险。
- **yaw 不作用（2026-12-10 修复）**：初版 AG 对三轴都放大 I，实测抽油门（1335→1653 µs）时
  yaw 速率 **−0.37 rad/s**（AG=0 基线仅 −0.09~−0.11），表现为"往左摇头"。已改为 `axis != 2`
  （只作用 roll/pitch，与 BF 一致）；`iterm_test.py` 覆盖 yaw 排除。

### A9.3 BF / PX4 / AP 对照

| 飞控 | 机制 |
|---|---|
| **BF** | `anti_gravity_gain`（默认 80）+ 油门导数 PT2 5 Hz 滤波；加速 I（新版也 boost P） |
| **PX4** | 无 AG；用 `MPC_THR_HOVER` / 推力模型 + 垂直速度环 |
| **APM** | 无 AG；`MOT_THST_EXPO` + `ATC_THR_MIX` 处理油门/姿态混合 |

### A9.4 验证与反证

- 台架/飞行：V5 油门阶跃（≥5 m），对比开/关 AG 的掉高与回弹；
- **为什么 5 Hz**：油门阶跃的主要能量在 1~5 Hz，5 Hz 低通能提取"瞬变"而不放大噪声；
- **为什么 `(1−thr)` 权重**：高油门时推力余量大、掉高不明显，且 AG 放大会增加饱和风险；
- **为什么默认关**：先采 V5 无 AG 基线，再开 AG 对照（控制变量）。

## A10 航向指令链与 yaw 迟滞（2026-12-12）

### A10.1 问题与证据

现象：yaw 打杆"迟滞"，松杆后机头才慢慢转到位。

排查顺序与证据：
1. 先怀疑速率环：`MC_YAWRATE_P` 0.3→0.45（mlogT）后 rise63 仍 0.28~0.44 s，**几乎没变**；
2. 看指令本身：mlogT 打杆瞬间 `psi_rate_cmd` 仍是 0.06~0.09，**~0.2 s 后才爬升** 0.28→0.64→0.91；
3. 代码：`psi_rate_cmd = MC_YAW_P × heading_error`（`FMS.c:1417/6385`），
   再饱和到 `MC_YAWRATE_LIM`（2.0）。MC_YAW_P=2.5 时，误差要到 **0.8 rad（≈46°）** 才能到 2.0 rad/s。

### A10.2 算法

```
Stabilize: 摇杆积分出目标航向 → heading_error = target - current
           psi_rate_cmd = clamp(MC_YAW_P * heading_error, ±MC_YAWRATE_LIM)
Acro:      r_cmd = MC_ACRO_RATE_R * stick_yaw          （见 A11，无航向环）
```

所以 yaw 的"快慢"分两层：**指令链（MC_YAW_P）** 和 **速率环（P/D）**；先把指令链修快，再谈速率环。

### A10.3 BF / PX4 / AP 对照

| 飞控 | 机制 |
|---|---|
| **BF** | Acro 的 yaw 是纯速率指令；角度模式另有航向环 |
| **PX4** | `MC_YAW_P`（默认 2.8）：航向误差 → 偏航速率 |
| **APM** | `ATC_ANG_YAW_P`（默认 4.5）：角度环 → 角速率 |

FMT 的 2.5 偏低，且航向环增益直接决定"打杆后多久开始转"。

### A10.4 数据

| 日志 | 配置 | 结果 |
|---|---|---|
| mlogS | MC_YAW_P=2.5，yaw P=0.45 | rise63 0.25~0.46 s；cmd 峰值 0.4~0.9 |
| mlogT | yaw P=0.45（只改 P） | rise63 0.28~0.44 s → **P 单独加大无效** |
| mlogU | **MC_YAW_P=4.0** | **cmd 峰值 0.84~1.99**（指令链修好）；rise63 仍 ~0.3 s → 剩余在速率环/机体 |
| mlogV/W | **yaw P=0.7** | **13~14 Hz yaw 自激**（回中 gz RMS 0.45、峰值 2.68）→ P 上限 0.55 |

### A10.5 结论

- 先调 `MC_YAW_P`（2.5→4.0，参考 AP 4.5 / PX4 2.8），指令链立竿见影；
- yaw 速率环 P 不超过 **0.55**（0.7 自激）；剩余 ~0.3 s 是机体 yaw 权限的物理限制；
- 自稳/Altitude/Position 的 yaw 上限是 `MC_YAWRATE_LIM`；Acro 用 `MC_ACRO_RATE_R`，互不影响。

## A11 Acro 速率参数（P3-10，2026-12-12）

### A11.1 问题

Acro 分支生成代码里硬编码：

```c
p_cmd = π * stick_roll;        // 180°/s 封顶
q_cmd = -π * stick_pitch;
r_cmd = π/2 * stick_yaw;       // 90°/s
```

翻跟头/横滚通常需要 400~700°/s，180°/s 只能"缓慢滚"，而且**没有参数可调**。

### A11.2 实现

- `FMS_types.h`：`FMS_PARAM` 增加 `MC_ACRO_RATE_PQ`、`MC_ACRO_RATE_R`；
- `FMS.c` Acro 分支改用这两个参数（带 `PATCH (hand-edit)` 注释）；
- `fms_interface.c`：FMS 组新增 float 参数（默认 3.14 / 1.57）并链接。

**作用域**：只在 `case 0: /* Acro */` 分支使用。Stabilize/Altitude/Position 走姿态环 +
`MC_RATE_XY_LIM` / `MC_YAWRATE_LIM`，**完全不受影响**。

### A11.3 BF / PX4 / AP 对照

| 飞控 | 默认最大 yaw 速率 |
|---|---|
| BF | 200~600°/s（rates 配置） |
| PX4 | `MC_YAWRATE_MAX` ≈ 200°/s |
| APM | `ACRO_Y_RATE` ≈ 202.5°/s |
| FMT 旧 | 90°/s（yaw）/ 180°/s（roll/pitch） |

### A11.4 数据

| 日志 | 配置 | 结果 |
|---|---|---|
| mlogX | 老固件（硬编码 π） | 小杆量（≤0.63）稳定，无振荡；未覆盖满杆 |
| mlogY | **ACRO_RATE_PQ=4.5**（258°/s） | 全杆滚转 phi 连续过 360°，实测 **270~345°/s** → 跟踪正常 |
| mlogZ | 4.5 | 满杆 pitch 入口 **过冲 2×**（500°/s vs 258°/s）；零油门段维持 ~4.5 |
| mlogY/Z/AA | 4.5 | 三份均为**操作坠机**（用户确认），非控制发散 |

### A11.5 建议

- 默认 3.14/1.57（与旧行为一致）；
- 要翻跟头：`MC_ACRO_RATE_PQ` 3.14 → 4.5 → 6.0，每次飞一次看跟踪与入口过冲；
- pitch 入口过冲明显时，**柔和推杆**或略降 PQ，不要靠加 D 硬压（D 会放大噪声）；
- 手改的 `FMS.c` 需回写 Simulink 模型。

## A12 守卫与 airmode：Acro 放开（2026-12-12）

### A12.1 问题

守卫（`manual_throttle_guard`）把 airmode 抬起的集体推力按回去：均值钳到油门指令，差动按 k 缩放：

```
k = min(1, (2000 − thr)/up, (thr − 1000)/dn)
```

| 油门 thr | k | 差动保留 |
|---|---|---|
| 1500 | 1.0 | 100% |
| 1200 | 0.667 | 67% |
| 1055 | 0.22 | 22% |
| 1000 | **0** | **0%**（四电机被钳平） |

低油门/零油门权限被压 → **洗桨恢复、零油门翻滚变差**。

### A12.2 实现

`control_interface.c` 的 `manual_throttle_guard()` 开头：

```c
/* PATCH (hand-edit): Acro (ctrl_mode 2) is left to airmode */
if (ctrl_mode > 3 || ctrl_mode == 2 || status != 3) return;
```

| 模式 | 守卫 |
|---|---|
| Acro（2） | 不生效，airmode 全权 |
| Manual（1）/ Stabilize（3） | 保留 |
| Altitude/Position | 本来就不生效 |

### A12.3 BF / PX4 / AP 对照

| 飞控 | 机制 |
|---|---|
| **BF** | airmode 无"推力守卫"；低油门时集体平移保权限（会轻微爬升） |
| **PX4/APM** | 用推力模型/悬停油门前馈，不存在"守卫把 airmode 抵消"的问题 |

### A12.4 行为与证据

- `guard_test.py` 新增 Acro 用例（`mode=2` 时原样返回）；
- Acro 零油门：差动完整保留（怠速只抬最低那路），**姿态保得住**，代价是打杆时轻微爬升；
- Stabilize/Manual：行为不变（防止"没加油却爬升"）。

### A12.5 结论

**Acro 权限优先，Stabilize 推力优先**——这是两个模式不同目的的合理取舍，不是 bug。

## 附录 A：当前基线参数（2026-12-12）

| 参数 | 值 | 说明 |
|---|---|---|
| `MC_ROLLRATE_P` / `MC_PITCHRATE_P` | **0.06** | 室外边界内（0.07 室外会自激，见 A7） |
| `MC_ROLLRATE_I` / `MC_PITCHRATE_I` | 0.04 | |
| `MC_ROLLRATE_D` / `MC_PITCHRATE_D` | **0.004 / 0.005** | 测量值导数（A5） |
| `MC_RATE_AUTH` | 0.5 | D ±0.5、I ±0.2（A6） |
| `MC_AIRMODE` | 1 | 最小平移（A1） |
| `MC_MOTOR_IDLE` | 1055 | 怠速地板（A2） |
| `MC_TPA_RATE` / `MC_TPA_BREAKPOINT` | 0.8 / 1280 | 高油门衰减（A4） |
| `MC_ITM_WINDUP_EN` | 1 | 饱和冻结 I（A8，可设 0 做旧对照） |
| `MC_ITM_RELAX` | 0.5（实测无漂移） | iterm relax（A8，mlogQ） |
| `MC_AG_GAIN` | 0.4（实测正常） | anti-gravity（A9，仅 roll/pitch） |
| `MC_SAFE_COL_LIMIT_EN` | 1 | 推力 ≤ 指令（A3，Acro 不生效，见 A12） |
| `MC_HOVER_THRO` | 0.25 | 垂直环悬停前馈（实测悬停 1250 µs） |
| `MC_YAWRATE_P` | **0.55**（上限；0.7 会 13~14 Hz） | yaw 速率环（A10） |
| `MC_YAW_P` | **4.0** | 航向环（A10）；2.5→4.0 修指令迟滞 |
| `MC_YAWRATE_LIM` | 2.0 | Stabilize/Altitude/Position 的 yaw 上限 |
| `MC_ACRO_RATE_PQ` / `MC_ACRO_RATE_R` | 4.5 / 2.5（飞测中；默认 3.14/1.57） | Acro 速率（A11） |

## 附录 B：测试脚本（全部可 `python` 直接跑）

| 脚本 | 覆盖 |
|---|---|
| `mixer_test.py` | A1：BF 式混控数学 |
| `guard_test.py` | A3/A12：守卫均值/缩放；**Acro（mode=2）跳过守卫** |
| `tpa_test.py` | A4：TPA 因子 |
| `dterm_test.py` | A5：D 结构（阶跃不撞 D、符号、相关性） |
| `limits_test.py` | A6：AUTH → D/I 限幅 |
| `iterm_test.py` | A8/A9：relax 斜率、饱和冻结、AG 增益、**yaw 排除** |

> A10（yaw 指令链）、A11（Acro 速率）、A12（守卫/airmode）没有独立单测，
> 靠飞行日志（mlogS~AA）与代码审查验证。

## 附录 C：数据来源

所有数字来自 `logs/` 下的原始 mlog（sha256 见 [logs/README.md](logs/README.md)），
用 `tools/dump_mlog.py` 解析（需 `PYTHONPATH=utils/python_mlog_parser`）、
`tools/mlog_generic.py` / `osc_analyze.py` 统计。中间 CSV 放在 `analysis/`（已 gitignore）。

关键日志：`mlog1_old/crash`（旧混控）、`mlog4/5`（怠速地板）、`mlog6/7`（TPA/D 结构）、
`mlogB/C/E`（P2a 室内）、`mlogD`（P=0.08 发散）、`mlogF/G`（室外 P=0.07 自激）、
`mlogH`（室外 P=0.06 稳定）、`mlogI/J`（AG 基线）、`mlogK/L`（Position/混飞）、
`mlogM`（操作失误撞击）、`mlogN`（AG yaw 左偏）、`mlogO~R`（AG 0.4 / relax / TPA）、
`mlogS~U`（yaw 指令链）、`mlogV/W`（yaw P=0.7 自激）、`mlogX~AA`（Acro 4.5）。
近期对比见附录 F。

## 附录 D：问题 → 证据对照（讲解时按这个指）

| 问题 | 证明"旧的有问题"的日志 | 证明"修好了"的日志/测试 |
|---|---|---|
| A1 低油门冲天 | `mlog1_old_20261109`、`mlog1_crash_20261208` | `mlog5`、`mlog9/A`（均值=指令） |
| A2 停桨/怠速 | `mlog4`（89% 帧到 1000） | `mlog5`（0% 到 1000）、`mlogC/E`（disarm→1000） |
| A3 集体守卫 | `mlog1_old`（20%→40%） | `mlog3`（±1 µs）、`guard_test.py` |
| A4 TPA | `mlog6`（高油门 7~8 Hz 自激） | `mlogE`（1459 µs 无异常）、`tpa_test.py` |
| A5 D 结构 | `mlog10`（D 饱和 7×）、`mlog7`（打杆后发散） | `mlogB/C`（稳定）、`dterm_test.py` |
| A6 限幅 | `mlog10/4`（调限幅两轮仍振荡） | `limits_test.py`、AUTH=0.5 复现旧值 |
| A7 边界 | `mlogD`（P=0.08 发散）、`mlogF/G`（P=0.07 室外自激） | `mlogH`（P=0.06 室外稳定） |
| A8 I 抗饱和 | （旧日志无 I 记录，未证明） | `iterm_test.py`；mlogQ（relax=0.5 无漂移） |
| A9 AG | `mlogN`（AG=0.5 yaw 左偏 −0.37） | `iterm_test.py`（yaw 排除）；mlogO/P（AG=0.4 正常） |
| A10 yaw 迟滞 | mlogS/T（cmd 0.2 s 后才爬升） | mlogU（cmd 峰值 0.4→1.99）；mlogV/W（P=0.7 自激→上限 0.55） |
| A11 Acro 速率 | mlogX（老固件小杆量，未覆盖满杆） | mlogY（4.5=258°/s，实测 270~345°/s） |
| A12 守卫/airmode | Stabilize 零油门 k=0（姿态全失） | `guard_test.py` Acro 用例；Acro 零油门保留差动 |

## 附录 E：常见提问速答

- **"为什么限幅不用调？"** A6：限幅由输出尺度推导（单一 `MC_RATE_AUTH`），不是独立旋钮；
  BF/PX4 也一样（`pidSumLimit` / `MC_RR_INT_LIM`）。
- **"为什么 D 用测量值而不是误差？"** A5：误差含 250 Hz 指令台阶，会"打杆撞 D"（derivative kick）；
  用测量值只对飞机真实加减速刹车。
- **"为什么室外 P 要降到 0.06？"** A7：室外风是持续激励；0.07 在室内稳、室外自激（数据见 A7.2）。
- **"AG 为什么只作用 roll/pitch？"** A9：初版三轴都作用，实测抽油门 yaw 左偏 −0.37 rad/s（基线 −0.09~−0.11），
  已修；BF 的 anti-gravity 也只作用 roll/pitch。
- **"和 Betaflight 一样吗？"** A1~A6 对齐 BF/PX4 的做法；A8/A9 是简化版（BF 的 iterm relax 有三种类型、
  AG 用 PT2），我们按 FMT 的 500 Hz 环做了等价实现。
- **"怎么证明有效？"** 附录 D 的日志对照 + 附录 B 的 6 个性质测试；每个修复都有"前/后"数据。
- **"yaw 怎么才能快？"** A10：先 `MC_YAW_P`（2.5→4.0），再 `MC_YAWRATE_LIM`；速率环 P≤0.55，0.7 会 13~14 Hz。
- **"Acro 为什么只有 180°/s？"** A11：旧代码硬编码 π/π2；新固件用 `MC_ACRO_RATE_PQ/R`，可到 6.0/3.0。
- **"Acro 零油门为什么能保姿态，Stabilize 不行？"** A12：守卫在 Stabilize 把 airmode 的集体平移按回去
  （零油门 k=0，差动消失）；Acro 放开守卫，交给 airmode。

## 附录 F：近期日志对比（2026-12-10 → 12-12）

| 日志 | 配置 | 结论 |
|---|---|---|
| mlogF/G | P=0.07 室外 | 风激发 5~8 Hz 自激 → 室外不能用 0.07 |
| mlogH | P=0.06 室外 | 稳定（RMS 0.41、峰值 1.81）→ 基线冻结 0.06 |
| mlogI/J | P=0.06 + D 0.004/0.005，AG 基线 | 稳定；6 次油门阶跃（dh 0.05~0.93 m） |
| mlogK/L | Position/混飞 | 稳定；自动模式可用 |
| mlogM | 低油门快速下降 | 操作失误撞击（用户确认） |
| mlogN | AG=0.5 | 抽油门 yaw 左偏 −0.37 rad/s → 修 AG 只作用 roll/pitch |
| mlogO/P | AG=0.4 室内/室外 | yaw 修复验证（≤0.14）；末端 6 m/s 下降 **8 Hz 洗桨**（电机仅 1447） |
| mlogQ | relax=0.5 + yaw | relax 无副作用；yaw rise 0.32~0.39 s |
| mlogR | TPA 0.8@1280 | 39% 时间 >1280，高油门无振荡；0% 到 2000 |
| mlogS/T | yaw limit 2.0 / P=0.45 | 限速和 P 都不是瓶颈；指令链 0.2 s 后才爬升 |
| mlogU | MC_YAW_P=4.0 | cmd 峰值 0.84~1.99（修好指令链）；rise 仍 ~0.3 s |
| mlogV/W | yaw P=0.7 | 13~14 Hz yaw 自激 → 上限 0.55 |
| mlogX | 老固件 Acro | 小杆量稳定；未覆盖满杆 |
| mlogY/Z/AA | Acro 4.5/2.5 | 滚转 270~345°/s 可跟；pitch 入口过冲 2×；三份均操作坠机 |


