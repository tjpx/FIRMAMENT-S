# FMT 与 Betaflight acro 控制环对比 —— 暨"低油门冲天"事故完整分析报告

> 分析对象：
> - FMT-Firmware：`G:\fmt\FMT-Firmware`（master，HEAD `d2683c0`，2026-11-26；控制器为 Simulink 生成代码，
>   模型信息 `MC Controller v1.0.0 / MC FMS v1.0.0 / CF INS v1.0.0`）
> - Betaflight：`G:\fmt\betaflight`（master，commit `e0609b0`，2026-08-15）
> - 事故日志：新上传 `mlog1 (1).bin`（1,029,422 B，sha256 `1fffbd76…`），已解析到 `analysis/mlog2_out/`；
>   另与 11/09 分析过的旧日志 `mlog1.bin`（`14a3b5fd…`）对照。
>
> 结论先行：**FMT 的"低油门冲天"不是单一 bug，而是三层问题叠加：**
> 1) 控制分配器里硬编码、无门控、无滤波的"airmode 式集体油门偏移"（±0.2，全模式生效）；
> 2) 速率环是"2015 年版 Betaflight"结构——P/I/D 全部作用在 30 Hz 低通后的速率误差上、D 含杆量阶跃、
>    FF 是带死区的裸指令、无 iterm relax / anti-gravity / TPA / 动态滤波 / 陷波 / RPM 滤波；
> 3) 手动/自稳模式下没有任何"推力跟随油门"的保护与停桨兜底。
> 新日志显示飞机在地面、油门杆仅 16~19%、解锁后 1.2 s 内复现"集体偏移顶到 +0.2 → 未指令爬升 + 横滚发散振荡 → 被迫 disarm"。

---

## 1. 新日志 `mlog1 (1).bin` 事故分析

### 1.1 基本信息

| 项 | 值 |
|---|---|
| 时长 | 40.4 s（t=0 上电），IMU 500 Hz / INS·FMS·Control_Out 日志 10 Hz / Pilot_Cmd 20 Hz |
| 机型 | `AIRFRAME = 1` → Quadcopter_x（四轴 X） |
| 飞行模式 | `status=3 / state=8 / ctrl_mode=3` → **Stabilize（自稳/手动姿态）**，全程未进入 Acro |
| 参数 | **全部为代码默认值**（无配置文件），见 §2.8 |
| 输出 | `actuator_cmd[0..3]` = 4 路电机 PWM，1000~2000 µs（400 Hz） |

### 1.2 时间线（t 单位 s）

| 时间 | 事件 | 数据 |
|---|---|---|
| 0~35.6 | 静止待机，电机 1000 µs | — |
| 35.61 | 模式切到 5 再切回 3（试切换） | Pilot mode=5→3 |
| **37.33** | **解锁** | `cmd_1=1000`，油门杆在最低（-1.0） |
| 37.40 | `status=2` 待机怠速：4 路电机 **固定 1150 µs** | Controller.c:2430 |
| 38.0~39.2 | 飞手缓推油门，油门杆 -1.0 → -0.62 | `throttle_cmd` 0 → 1160 |
| 39.20 | `status=3` 进入正常混控，油门 16%（1160） | — |
| 39.2~39.7 | 陀螺小幅震荡（±0.1~0.2 rad/s），电机尚未饱和 | gyr_x/y/z < 0.35 |
| 39.8~40.1 | **速率环振荡发散**：gyr_x ±1.7 → **±15 rad/s**（500 Hz 实测），横滚电机差动 ±780 µs | — |
| 40.00 | 电机 [1881 1100 1181 1398]，均值 1390 = 油门 1190 **+200（= corr +0.2 顶格）** | Control_Out |
| 40.10 | 电机 [1099 1669 1487 1282]，均值 1384，偏移 **+199** | Control_Out |
| 39.9~40.4 | 高度 h_R：-0.32 → **+0.94 m**（未指令爬升 ~0.8 m/s），姿态 phi ±28° 翻滚 | INS_Out |
| 40.12~40.33 | 飞手把油门杆拉回最低（-0.83→-1.0） | Pilot_Cmd |
| **40.38** | **飞手 disarm**（`cmd_1=1002`），日志结束 | — |

### 1.3 关键证据：集体偏移精确 = +0.2

解锁后仅 1.2 s、油门杆 16~19%、贴地情况下：

- t=40.00：`mean(4 电机) − throttle_cmd = 1390 − 1190 = +200 µs`，最低电机 1100 µs（0.1），**未发生低端截断**——均值抬高只能来自混控显式加到油门上的 `corr`（限幅 ±0.2）；
- t=40.10：偏移 **+199 µs**，仍顶在限幅值；
- 由混控矩阵反推该时刻力矩指令：roll ≈ -1.0（**已饱和**），pitch ≈ +0.28，yaw ≈ +0.20——正是 §2.6 里
  `(max>0.9 || min<0.1)` 的触发条件；
- 500 Hz 陀螺显示振荡在 0.8 s 内从 ±0.1 rad/s 发散到 ±15 rad/s，与旧日志（11/09，3.5~5 Hz 自激后同样顶到 +0.2）
  是**同一故障签名**，只是这次发生在起飞前的地面阶段，飞手反应快，1.2 s 内收杆+disarm。

### 1.4 与旧日志对照

| | 旧日志 mlog1.bin（11/09） | 新日志 mlog1 (1).bin（本次） |
|---|---|---|
| 阶段 | 空中飞行 7.3 s 后 | 解锁后 1.2 s，贴地 |
| MC_ROLLRATE_P | 0.10 | **0.15（默认值）** |
| corr 偏移 | +0.167 → +0.200 顶格 | 直接 **+0.200 顶格** |
| 收杆到底电机 | 均值 ~1217 µs（21%） | 40.12 起收杆，40.38 就 disarm |
| 结果 | 爬升 2.3 m、油门失效、翻滚后 disarm | 未指令爬升 ~1.3 m、翻滚、disarm |

参数从 0.10 改成 0.15（回到默认）后**事故反而更快复现**——说明根因不在某一个 P 值，而在混控偏移 + 控制环结构的系统性问题。

---

## 2. FMT 控制环现状（代码定位）

### 2.1 架构与频率

```
RC(50Hz) → pilot_cmd.c 线性映射 → FMS(250Hz, FMS.c, FMS_EXPORT.period=4ms, FMS.c:307)
        → Controller(500Hz, Controller.c, CONTROL_EXPORT.period=2ms, Controller.c:108)
        → actuator(400Hz PWM) → ESC
陀螺：500Hz 采样 → Butter3 30Hz 低通(sensor_hub.c:722-727) → px4_ecl EKF → INS_Out.p/q/r(500Hz)
```

注意：控制器用的速率是 **EKF 输出**（`Controller.c:1426-1428` `rate_est = INS_Out.p/q/r`），不是原始陀螺；
FMS 指令以 250 Hz 台阶进入 500 Hz 环，**无任何插值/平滑**。

### 2.2 摇杆 → 指令（无 expo / 无 super rate / 无 RC smoothing）

- 线性映射：`pilot_cmd.c:160-171` `channel_mapping()`（`(raw-min)*scale+offset`，纯线性）。
- **Acro 模式**（FMS.c:11412-11443）：`p_cmd = π·stick_roll`、`q_cmd = -π·stick_pitch`、`r_cmd = π/2·stick_yaw`
  ——满杆 180°/s、**线性、无 expo、无 super rate、无 feedforward transition**；
  `throttle_cmd = 1000 + 500·sat(stick+1, 0, 2)`（FMS.c:11423-11441），纯线性。
- **Stabilize 模式**（FMS.c:11446-11903）：杆量先过死区（roll/pitch 0.10）再按 `1/(1-DZ)` 归一化，
  姿态指令 = `±MC_ATT_LIM·stick`（±30°），经 MC_STICK_SENS 速率整形 → 角度环输出 `rate_cmd`；
  油门同样纯线性（FMS.c:11837-11858），仅降落锁定（land lock）时强制 `MC_LAND_LOCK_THRO=1300`。
- 无 `MC_THROTTLE_DZ` 作用于 Stabilize 油门（该参数只用于自动/辅助模式的杆量→速度映射，FMS.c:492-509）。

### 2.3 姿态外环（Stabilize）

`Controller.c:1136-1417`：`att_err = att_cmd − att_est`，`rate_cmd = MC_ROLL_P/ MC_PITCH_P · att_err`，
饱和 `±MC_ROLL_PITCH_LIM`（±0.5236 rad ≈ 30°），再被 `MC_RATE_XY_LIM`（1.57 rad/s = 90°/s）限速
（`Controller.c:1229-1313`）；yaw 用 `MC_YAWRATE_LIM`（π）限速（`Controller.c:1320-1323`）。
Acro 下 `rate_cmd` 直接取 `FMS_Out.p_cmd/q_cmd/r_cmd`（`Controller.c:1364-1366`）。

### 2.4 速率环 PID（核心）

`rate error = rate_cmd − INS_Out 速率`（`Controller.c:1431-1433`），**30 Hz 一阶低通**
`LP(e)`（常数 `188.49556 = 2π·30`，更新在 `Controller.c:4722-4724` 等）：

```c
/* P 作用在 30Hz 滤波后的误差上（注意：不是原始误差！） */
rtb_Sum[0] = MC_ROLLRATE_P * LP(e0) + I_state + D_term + FF;      // Controller.c:1640-1644
/* I：积分器输入也是 30Hz 滤波后的误差，限幅 ±MC_RATE_I_MIN/MAX(=±0.2) */
I_state += dt * (MC_ROLLRATE_I * LP(e0));                         // Controller.c:4687, 4727-4737
/* D：LP(e) 的导数再过一层 30Hz 低通（Simulink "DT Filter"），限幅 ±0.2 */
D_term = MC_ROLLRATE_D * 188.49556 * (LP(e) - LP(LP(e)));         // Controller.c:1554-1590
/* FF：带 ±0.1 rad/s 死区的裸指令 ×1.111（=1/0.9 斜率补偿），无平滑 */
FF = 1.11111116 * deadzone(rate_cmd, 0.1) * MC_ROLLRATE_FF;       // Controller.c:1622-1644
```

结构问题逐条（与 Betaflight 对照见 §4）：

1. **P 有 30 Hz 滞后**：BF 的 P 直接用原始陀螺误差（`pid.c:1271`）；FMT 的 P/I/D 全部吃 30 Hz 低通后的误差
   → 相位裕度被吃掉一截（4 Hz 处 ≈ -7.6°，10 Hz 处 ≈ -18°），叠加 EKF 滞后与 400 Hz PWM，是速率环自激的结构性原因之一。
2. **D 打在误差导数上（含杆量/指令阶跃）**：`rate_cmd` 在 250 Hz 台阶更新，其导数直接进 D，产生"打杆撞 D"尖峰；
   BF 的 D 只打在陀螺导数上（`pid.c:1330-1336`），setpoint 跟踪完全交给平滑后的 feedforward。
3. **D 限幅 ±0.2 过大**：MC_RATE_D_MIN/MAX=±0.2，即 D 单项就能占满 20% 力矩；BF 由 Dterm 滤波链 + pidSumLimit 约束。
4. **I 无 relax、无 anti-gravity、无 rotation**：积分器永久工作、仅 ±0.2 硬限幅（`Controller.c:1504-1524`）；
   振荡/饱和时 I 持续堆积（windup），并把饱和进一步推向混控。
5. **FF 无平滑**：裸指令 + 死区，摇杆抖动直接进力矩（BF 有两级 PT1 平滑 + jitter 衰减 + boost + 速率限制，
   `rc.c:434-558`）。
6. 无 TPA、无 pidSum 总限幅（只有单轴力矩饱和 ±1）、无 yaw P 低通。

### 2.5 垂直通道

`Controller.c:2104-2137`（Switch '<S108>'）：

- `ctrl_mode ≤ 3`（Manual/Stabilize/Acro）：`throttle = throttle_cmd·0.001 − 1`（线性，0~1）；
- `ctrl_mode == 6`（Offboard 且有 mask bit 12）：同上；否则用悬停基准；
- 其余（ALTCTL/POSCTL 等）：`throttle = Controller_B.Saturation`，即
  `MC_VEL_Z_P·vel_err_z + I + D + MC_HOVER_THRO`，**clamp [0.2, 0.8]**（`Controller.c:1897-1909`）
  ——注意 0.2 的下限意味着定高模式下推力不会低于 20%（BF 的 airmode 也只是"需要时才抬"，这里是硬下限）。
- 倾斜补偿（仅 ≥4 模式）：乘 `1/cosφcosθ` 限幅 [0.5, 1]（`Controller.c:1719-1734`）。

### 2.6 控制分配 Control_Allocation（Quadcopter_x，AIRFRAME==1）

`Controller.c:4274-4570` + 矩阵 `Controller_data.c:38`：

```c
pq_column = {-0.5, 0.5, 0.5, -0.5,  0.5, -0.5, 0.5, -0.5};  /* roll/pitch，列和=0 */
r_column  = { 0.5, 0.5, -0.5, -0.5 };                        /* yaw，列和=0 */

/* 1. 力矩饱和 ±1（L4299-4322），油门饱和 [0,1]（L4288-4295） */
/* 2. motor_i = pq_i·roll + pq_{i+4}·pitch + throttle           L4325-4336 */
/* 3. 若 (max>0.9) || (min<0.1)：                              L4356     */
/*      corr = 范围太宽 ? ((0.9-max)+(0.1-min))/2             L4368-4371
/*           : max>0.9 ? 0.9-max : 0.1-min                     L4372-4382
/*    corr 饱和 ±0.2                                          L4391-4398 */
/* 4. new_throttle = sat(corr + throttle, 0, 1)                L4402-4416  ← 集体推力被显式抬高 */
/* 5. scale = sat(min((0.9-u0)/((max+corr)-u0),
/*                    (u0-0.1)/(u0-(min+corr))), 0.5, 1)      L4434-4445  ← 差动被缩放，下限 0.5 */
/* 6. motor_i = sat(pq_i·scale + new_throttle + yaw 重混, 0, 1) → PWM=1000+1000·motor */
```

- **这就是 FMT 的"airmode"**：力矩一饱和就把集体油门抬高（上限 **+0.2 = +200 µs**），同时把差动按 scale（≥0.5）缩水；
- **无任何门控**：无参数开关、无 ctrl_mode 判断、无解锁条件、无滤波、无斜率限制，对所有模式生效；
- 死区取 [0.1, 0.9] 而非 [0,1]：更早触发、且隐含"最低 10% 集体地板"（thr=0 时最小电机 0.1）；
- 待机/停转开关：`FMS_Out.status`：1→全 1000（停转）、2→全 **1150**（怠速，硬编码）、3→正常混控
  （`Controller.c:2423-2460`）。

### 2.7 滤波现状（firmware 侧几乎为空）

- `src/module/filter/` 只有 `butter.c/h`：一个 3 阶 Butterworth；sensor_hub.c 用固定系数 B30/A30
  （**30 Hz 截止，硬编码**，`sensor_hub.c:377-400`）对陀螺/加计三轴滤波后送 EKF。
- **不存在**：陷波（静态/动态）、RPM 滤波、动态低通（gyro/dterm）、D_min、biquad 链——
  `src/model` 与 `src/module` 全库 grep `notch/antigravity/iterm/rpm/relax/tpa` 零命中（仅 px4_ecl 注释文字）。
- 5 寸机共振（150~350 Hz 常见）在 30 Hz 低通下已衰减，但桨/电机中低频噪声、D 项放大噪声的问题没有任何针对性手段。

### 2.8 事故时参数（新日志 header，全部 = 代码默认值）

`src/model/control/mc_controller/control_interface.c:34-72`（CONTROL 组 37 项）：

| 参数 | 值 | 参数 | 值 |
|---|---|---|---|
| MC_ROLL_P / MC_PITCH_P | 7.0 | MC_ROLLRATE_P/PITCHRATE_P | **0.15** |
| MC_ROLLRATE_I/PITCHRATE_I | 0.15 | MC_ROLLRATE_D/PITCHRATE_D | **0.005** |
| MC_ROLLRATE_FF/PITCH_FF | 0.03 | MC_YAWRATE_P/I/D/FF | 0.3/0.3/0.002/0.05 |
| MC_RATE_I_MIN/MAX | **±0.2** | MC_RATE_D_MIN/MAX | **±0.2** |
| MC_RATE_XY_LIM / Z_LIM | 1.57 / π | MC_HOVER_THRO | 0.5 |
| MC_ROLL_PITCH_LIM | 0.5236 | AIRFRAME | 1（QuadX，只读参数） |

### 2.9 缺失功能确认清单（grep + 源码走读双确认）

**FMT 完全没有**：anti-gravity（I/P boost）、iterm relax（SETPOINT/GYRO）、iterm rotation、
动态 D（D_min/d_max）、动态低通（gyro/dterm dyn LPF）、静态/动态陷波、RPM 滤波、TPA、
feedforward 平滑/boost/jitter 衰减、yaw P 低通、pidSum 总限幅、throttle boost、crash recovery、
runaway takeoff 保护、可配置 motor idle、throttle limit、vbat sag 补偿、failsafe 油门低延时 disarm、
RC smoothing、expo/super rate。

**FMT 有但实现粗糙**：airmode（§2.6，硬编码无门控）、D 项滤波（单个 30 Hz PT1，且打在误差上）、
FF（裸指令+死区）、I 限幅（仅硬饱和）。

---

## 3. Betaflight 对应实现（commit `e0609b0`，行号供对照）

> 详细笔记由子代理 `bf-reader` 产出，本节为报告所需要点（全部路径相对 `G:\fmt\betaflight`）。

### 3.1 PID 结构（`src/main/flight/pid.c`）

- P 作用在 `setpoint − gyro`（`pid.c:1271`，Kp 预缩放 `pid_init.c:372-377`）；yaw P 再过 100 Hz PT1（`pid.c:1272-1274`）。
- D **只作用在陀螺导数**：`dtermNotch → dtermLowpass1 → dtermLowpass2` 后差分（`pid.c:1117-1131, 1330-1336`），
  杆量阶跃不进 D；setpoint 跟踪由 feedforward（F 项）承担（`pid.c:1384-1387`）。
- I：`(Ki + itermAccelerator)·dT·itermErrorRate` 累加，限 `0.8·pidSumLimit`（R/P 400，yaw 320，
  `pid_init.c:418-419`）；`iterm_relax`（默认 RP+SETPOINT）按 `max(0, 1−HPF(setpoint)/40)` 衰减 I 积累（`pid.c:843-877`）；
  `iterm_rotation` 旋转 I 向量（`pid.c:809-841`）。
- **anti-gravity**（默认开）：油门导数经 `(1−t)²` 加权 + PT2 低通（5 Hz）→ `antiGravityThrottleD`；
  乘增益后以 `×0.34` 加速 I（`pid.c:1103-1112, 1295`），新版本还以 `×0.0034·gain` boost P（`pid.c:1421-1431`）。
- 总和限幅：`pidSumLimit 500 / yaw 400` 在进混控前约束（`mixer.c:699-714`）。
- 低油门保护：非 airmode 零油门 → `pidAtMinThrottle`/`zeroThrottleItermReset` 关 P/I（`pid.c:1447-1464`）。

### 3.2 D 项滤波链与 D_min

默认 `dterm_lpf1=PT1(dyn 75-150Hz)`、`dterm_lpf2=PT1 150Hz`、`dterm_notch` 可选
（`pid_init.c:130-258`，全部限幅 95% 奈奎斯特）；**D_min**：陀螺抖动/setpoint 加速时 D 从 Kd 向
Kd·(d_max/D) 平滑提升（`pid.c:1345-1367`）。

### 3.3 Feedforward 平滑全套（`src/main/fc/rc.c:432-561`）

setpoint 速度 → 两级 PT1 平滑（feedforward_smooth_factor=65）→ jitter 衰减（factor 7）→
boost（15，仅 R/P）→ 最大速率限制（90）→ transition 中心衰减 → 滑动平均（2 点）。
FMT 的 FF 与它相比就是"裸杆量+死区"。

### 3.4 TPA（`pid.c:405-461`）

`tpa_rate 65 / breakpoint 1350 / low_rate 20 / low_breakpoint 1050`：
`factor = 1 − (rate/100)/(1−bp)·max(t−bp,0)`；默认只削 D（TPA_MODE_D），可选 PD。
低油门段还有反向 TPA 补偿。FMT：无。

### 3.5 Airmode（`src/main/flight/mixer.c`）

- 开关：`FEATURE_AIRMODE`（默认开，`config/feature.c:34`）或 BOXAIRMODE（`fc/rc_modes.c:203`）；
- **激活门控**：解锁后油门 ≥ `airModeActivateThreshold`（默认 25%）才锁存激活（`fc/core.c:847-858`）——
  地面怠速/低油门不激活；
- LEGACY 混控：airmode 时 `throttle = constrain(throttle, -min, 1-max)`——**只抬到"刚好解除削波"的最小值**，
  且不牺牲差动形状（`mixer.c:655-674`）；非 airmode 且油门 <0.5 时力矩授权按油门衰减至 50%（`mixer.c:561-565`）；
- LINEAR/DYNAMIC 混控（新）：缩放力矩而非移动油门（`mixer.c:556-589`）；
- motor_stop、disarm 时强制停桨（`mixer.c:834-844`）。

### 3.6 电机输出与怠速

- DSHOT 下 motor 值即油门 0~2000：`outputLow = 48 + 5.5%·1999`（`motorIdle` 默认 550 = 5.5%，`drivers/dshot.c:59-73`）；
  disarm = 0（停转）。怠速**可配置**（FMT 是硬编码 1150 µs）。
- dynamic idle（默认关）：以最低电机 RPM 闭环维持怠速（`mixer.c:229-250`）。
- throttle boost（默认 5）：`throttle += boost·HPF(throttle)` 补偿低油门响应滞后（`mixer.c:736-742`）。
- crash recovery（默认关）：crash 检测后转角度环 + 清 I + 限 yaw（`pid.c:647-719`）。
- **runaway takeoff prevention**（默认开）：`|pidSum|≥600` 且陀螺超阈值持续 75 ms → **自动 disarm**
  （`fc/core.c:1322-1358`）——FMT 若有此机制，本事故会在 0.2 s 内自动停桨。

### 3.7 动态陷波与 RPM 滤波

- 动态陷波：SDFT 72 点 FFT、每轴独立、3 个峰、Q=3、抛物线峰检、噪声门限、PT1 平滑（`dyn_notch_filter.c:156-404`）；
- RPM 滤波：ESC 转速 × 谐波 → 带权陷波（`rpm_filter.c:68-159`）；
- 链序：RPM 滤波 → notch1/2 → LPF1 → 动态陷波（`sensors/gyro_filter_impl.c:49-90`）。

### 3.8 动态低通

`cutoff = (max−min)·curve(throttle, expo) + min`（`pid.c:1536-1541`）；
gyro 默认 250→500 Hz（expo 5，`gyro.c:670-710`），dterm 默认 75→150 Hz（`pid.c:1499-1533`）。
FMT：固定 30 Hz 一档。

### 3.9 RC 曲线与平滑

Betaflight rates（expo 三次式 + super rate，`rc.c:190-208`）；RC smoothing（PT3，按包率自适应截止，
`rc.c:346-428`）；油门死区/中段 Bézier 曲线（`rc.c:726-873`）。FMT：全无，纯线性。

---

## 4. 逐项对比总表

| # | 功能 | FMT（行号） | Betaflight（行号） | 定性 |
|---|---|---|---|---|
| 1 | **airmode** | 混控内硬编码偏移 corr ±0.2 + scale≥0.5 + [0.1,0.9] 死区，全模式、无开关、无滤波（Controller.c:4356-4447） | FEATURE 开关 + 25% 油门锁存激活；只抬到"刚好解除削波"，且不缩差动形状（mixer.c:655-674, core.c:847-858） | **FMT 错**：无门控导致手动模式油门契约破坏（两次炸机直接原因） |
| 2 | **anti-gravity** | 无 | I×0.34 加速 + P boost，油门导数 PT2 低通驱动（pid.c:1103-1112, 1421-1431） | 缺失 |
| 3 | **iterm relax / rotation** | 无（I 仅 ±0.2 硬饱和） | SETPOINT/GYRO 两型 + rotation（pid.c:809-877） | 缺失（饱和时 I windup 加剧抬油门） |
| 4 | **D 项对象** | 误差导数（含 250 Hz 指令台阶），30 Hz 双 PT1 | 纯陀螺导数，notch+LPF1/2 链，D_min（pid.c:1117-1367） | **FMT 错**：打杆撞 D + 中高频噪声无手段（**已按 P2a 改为测量值导数 + 60 Hz 双 PT1**，提交 `b6ecce97`） |
| 5 | **D 限幅** | ±0.2（单轴 20% 力矩） | dterm 滤波链 + pidSumLimit 500 约束 | FMT 过宽（**P2d 后：由 `MC_RATE_AUTH` 自动推导 ±AUTH**） |
| 6 | **P 项对象** | 30 Hz 低通后的误差 | 原始陀螺误差 | **FMT 错**：结构性相位滞后（自激诱因之一） |
| 7 | **Feedforward** | 裸 rate_cmd + ±0.1 死区 ×1.111 | 两级 PT1 平滑 + jitter 衰减 + boost + 限速 + transition + 平均（rc.c:432-561） | FMT 简陋：杆量抖动直接进力矩 |
| 8 | **TPA** | 无 | 默认 D-only 65%@1350（pid.c:405-461） | 缺失（已补：`MC_TPA_RATE`/`MC_TPA_BREAKPOINT`，roll/pitch P/D，提交 `734cad63`） |
| 9 | **动态低通** | 无（陀螺 Butter3 固定 30 Hz，sensor_hub.c:377-400） | gyro 250-500 / dterm 75-150 Hz 随油门（gyro.c:670-710, pid.c:1499-1533） | 缺失 |
| 10 | **陷波/RPM 滤波** | 无 | SDFT 动态陷波 ×3 + RPM 滤波（dyn_notch_filter.c, rpm_filter.c） | 缺失（5 寸机必备） |
| 11 | **yaw 特殊处理** | 无（同 R/P 结构，仅限幅/限速不同） | yaw P 低通、itermLimitYaw、AG/relax 豁免、spin recovery（pid.c:1272, 1389-1400） | 缺失 |
| 12 | **总限幅 pidSum** | 无（力矩单轴饱和 ±1 即止） | R/P 500 / yaw 400，混控前约束（mixer.c:699-714） | 缺失 |
| 13 | **motor idle** | 硬编码 1150 µs（status=2，Controller.c:2430）；正常运行无最低转速 | 5.5% 可配 + dynamic idle 闭环（dshot.c:59-73, mixer.c:229-250） | FMT 硬编码 |
| 14 | **throttle boost** | 无 | boost 5 @15Hz（mixer.c:736-742） | 缺失 |
| 15 | **crash recovery / runaway 保护** | 无 | crash 检测恢复（pid.c:647-719）；runaway 75ms 自动 disarm（core.c:1322-1358） | **缺失**（有 runaway 保护本次事故自动停桨） |
| 16 | **RC 曲线/平滑** | 纯线性，无 expo/rates/smoothing（FMS.c:11412-11441） | betaflight rates + RC smoothing PT3（rc.c:190-208, 346-428） | 缺失 |
| 17 | **停桨兜底** | 油门 0 时若力矩饱和仍可能被 corr 抬到 ~20% | disarm=0；motor_stop；非 airmode 低油门关 PID | **FMT 危险**：收杆停不住 |
| 18 | **failsafe 油门** | 未实现低油门延时 disarm | failsafe_throttle_low_delay=100ms（failsafe.c:316-349） | 缺失 |
| 19 | **控制频率/速率源** | 500 Hz 环，用 EKF 速率；FMS 250 Hz 台阶指令 | PID 环率（≤8k）用原始陀螺+轻滤波；RC 插值 | FMT 滞后更大 |
| 20 | **默认参数安全性** | 无配置即默认值起飞：P=0.15/I=0.15/D=0.005 在 5 寸机上未调即飞 | 默认参数经大量机架验证，另有 pid_process_denom/预设 | FMT 默认值偏激进且无保护 |

### 4.1 设计原则：为什么成熟飞控不需要"调限幅"（2026-12-09 补）

**结论**：PX4/ArduPilot/Betaflight 同样有限幅，但限幅由**执行器包络**与**归一化设计**推导，
正常飞行永远不触顶、**不参与调参**；FMT 的 D/I 限幅是独立旋钮（与增益无比例关系），
再叠加"D 打在误差上 + 只有 30 Hz 双低通 + 混控非线性"，限幅被迫进入调参循环。
**因此限幅只能当诊断/临时工作点，不能当解**；根治要改结构（见 §6 的 P2a~P2d）。

**BF 依据**（本地源码 `e0609b0`）：

| 机制 | BF 实现 | 效果 |
|---|---|---|
| 增益归一化 | `PTERM_SCALE=0.032`、`ITERM_SCALE=0.244`、`DTERM_SCALE=0.000529`（pid.h:46-52） | P/I/D 数值统一量纲 |
| 总限幅 | `pidSumLimit=500`、`pidSumLimitYaw=400`（pid.h:37-38），混控前 `constrainf(Sum, ±limit)/1000` | 限幅在**满量程一半**，正常飞行不触发 |
| I 限幅 | `iterm_windup=80%`（pid.c:140），`itermLimit = 0.8 × pidSumLimit` | I 上限是满量程百分比，不是孤立数字 |
| D 限幅 | **无独立 D 限幅**；D 幅值由 `dterm_lpf1/2 + dterm_notch + D_min` 控制 | D 被滤波链压住，不会"打满" |
| 混控 | 按 `motorMixRange` 归一化（mixer.c:665-673），airmode 只做最小必要平移 | 饱和由混控处理，不靠 PID 参数 |

**PX4/AP 通用做法**（未本地核对源码，2026-12-09 按官方源码/文档核实）：控制器输出按构造归一化到 [-1,1]；
限幅来自电机最小/最大油门（`MOT_SPIN_MIN/MAX`）、速率上限（`MC_ROLLRATE_MAX`、`ATC_RAT_*`）等执行器/速率约束；
I 项有抗饱和；D 作用在测量值（陀螺）上并配陷波/低通；调参只调增益。

补充核实（TPA 归属）：
- **PX4 有 TPA**：`mc_att_control` 的 `pid_attenuations(tpa_breakpoint, tpa_rate)`，
  `tpa = 1 − tpa_rate·(|thrust| − breakpoint)/(1−breakpoint)`，作用于 roll/pitch，yaw 固定为 1
  （[PX4 源码 1](https://github.com/PX4/PX4-Autopilot/blob/500a1c808d0c392bc1836e6bf2f57e418414dae9/src/modules/mc_att_control/mc_att_control_main.cpp#L522)、
  [PX4 源码 2](https://github.com/PX4/PX4-Autopilot/blob/586bd51e788c9c0618c5e513243ae1a1bdc87ecf/src/modules/mc_att_control/mc_att_control_main.cpp)）；
- **ArduPilot 没有 Betaflight 式 TPA**：2014 年的功能请求
  [issue #1261](https://github.com/ArduPilot/ardupilot/issues/1261) 之后，高油门抖动走的是另一条路线——
  `MOT_THST_EXPO`（推力曲线线性化）、`ATC_RAT_*_FLTD/FLTT` 滤波、`INS_HNTCH` 油门陷波、
  以及电压补偿（见 [AP discourse 讨论](https://discuss.ardupilot.org/t/arducopter-5-long-range-standard-build/81546/90)）。
  我们为 FMT 补的 TPA（`734cad63`）与 PX4 公式一致，但作用在 P+D（PX4 旧版只削 P，BF 默认只削 D）。

**FMT 的四个结构缺陷**：
1. 增益与限幅是两套独立旋钮，无归一化（`MC_ROLLRATE_D=0.003` 与 `MC_RATE_D_MAX=±0.5` 无比例关系）
   ——P2d 已收敛为单一 `MC_RATE_AUTH`（D=±AUTH、I=±0.4×AUTH）；
2. D 打在误差上（`rate_cmd − gyro`），打杆阶跃直接进 D；
3. 滤波只有 30 Hz 双低通，无 notch/RPM/动态低通；
4. 混控非线性（旧 corr ±0.2 + [0.1,0.9] 死区，已改 BF 式；低油门底部截断仍在，mlog4：89% 帧电机到 1000 µs）。

**实测证据**（见 [logs/README.md](logs/README.md)）：

| P | D(roll) | D 限幅 | 结果 | 解释 |
|---|---|---|---|---|
| 0.15 | 0.005 | ±0.2 | ±15 rad/s 发散 | 全饱和 + corr 顶格 |
| 0.10 | 0.005 | ±0.2 | ±9.7 @5.8 Hz | 有界极限环 |
| 0.07 | 0.007 | ±0.2 | ±3.7 @8.7 Hz | D 饱和约 7 倍（28.6 vs 202 rad/s²） |
| 0.07 | 0.003 | ±0.5 | ±2~3 @10.18 Hz，89% 底部截断 | D 接近线性，但低油门截断成主导 |

两轮限幅实验只是把极限环**换了工作点**（5.8→8.7→10.18 Hz），没有消除——限幅不是根因。

---

## 5. "低油门冲天"机理链（结合日志）

```
解锁(status2, 电机 1150 怠速) → 推油至 16~19% (status3)
  → 贴地 + 怠速震动激发速率环震荡
  → 震荡发散（P=0.15 作用在 30Hz 低通误差上 + EKF 滞后 + 400Hz PWM + D 打杆/噪声 + I 无 relax 堆积）
  → 力矩指令饱和（±1）
  → 混控 (max>0.9 || min<0.1) 触发 → corr=+0.2 顶格（Controller.c:4356-4398）
  → new_throttle = 0.19 + 0.20 = 0.39 → 4 路电机均值 1390 µs
  → 推力远超悬停（约 0.28~0.32）→ 未指令爬升（~0.8 m/s）
  → 翻滚加剧（±15 rad/s）→ 飞手收杆无效（corr 仍把均值顶在 ~38%）→ disarm 保命
```

- **corr 是推力抬高的直接原因**（两次日志都精确停在 +0.2 限幅值，且最低电机 0.1 无截断假象）；
- **速率环自激是触发器**，其结构性原因在 §2.4（30 Hz 滞后 + D 打误差 + 无滤波链 + 无 I 管理）；
- **无任何兜底**放大后果：没有 runaway 检测自动停桨、没有"手动模式推力≤指令"保护、没有油门到底停桨。
- 用户的判断基本正确，但需要修正一点：**FMT 的 airmode 不只在低油门给"最低转速"**——它是在力矩饱和时把
  集体油门**显式抬高最多 20%**，并且**没有配置文件也照样生效**（corr 逻辑编译在生成代码里，不是参数）。
  这比"给个最低转速"更危险：它是"不请自来的升力"。

---

## 6. 修复建议（按优先级）

> 依据 §4.1：**限幅不参与调参**。P1 的参数扫描只用于诊断（确认饱和/截断是否为主因），不作为最终解；
> 根治顺序：P2a（D 结构）→ P2b（iterm relax）→ P2c（滤波/陷波）→ P2d（按台架包络重定限幅）。
> 实施状态跟踪见 [README.md](README.md) 的状态总表。

### P0 — 固件兜底（已实施，提交 `51c613d7` / `5cad532f`）

1. **手动模式集体推力不高于油门指令**：✅ 已实现（`MC_SAFE_COL_LIMIT_EN`，默认开；`control_interface.c`）。
2. ~~**油门到底强制停桨**~~：❌ 已移除——设计错误，停桨只应由 disarm 决定；改为 **BF 式怠速地板**
   `MC_MOTOR_IDLE`（默认 1055 µs，仅 disarm 回 1000）。
3. **runaway 保护（抄 BF）**：⏸ 暂缓（FMS 无固件侧 disarm 接口；速率阈值在 acro 下易误触发）。
4. status=2 的 1150 µs 怠速参数化：⏸ 模型侧（`Controller.c:2430`）。

### P2a（最高优先）— D 结构：纯陀螺导数 + dterm 滤波

5. **D 输入从 `rate_cmd − gyro` 改为 `gyro`**：✅ 已实现（2026-12-09，手改 `Controller.c`
   的 D 分支）。D = `-Kd · ω·(LP(g) − LP(LP(g)))`，g 为 INS 速率（测量值），符号保持"反抗旋转"；
   打杆阶跃不再进 D（`dterm_test.py` 验证：阶跃 D 输出 < 1e-6，振荡时 D 与 dω/dt 相关系数 −0.998）。
6. **D 滤波从"30 Hz 双低通"改为 60 Hz 双 PT1**（500 Hz 环下 ω·dt=0.754，低于 Nyquist 安全边界；
   受 sensor_hub 的 30 Hz 陀螺 Butterworth 限制，更高截止暂无意义）。
7. 台架验证：满杆阶跃下 D 不饱和；稳定悬停时 D 输出 < 20% 限幅。
8. **下一步**：P2a 后 D 不再受打杆冲击限制，可把 D 调大（建议从 roll 0.003 / pitch 0.004 起试，
   观察 7~8 Hz 振荡是否收敛；若抖动升高再回调）。
9. **飞行验证（2026-12-09，mlogB/C）**：✅ 稳定——安静悬停段 gx RMS **0.09**、pk 0.27；机动段
   RMS ≤0.78（有界，无 7~8 Hz 发散）；disarm → 4 路 1000 µs 正常。P2a 视为有效，进入 P1 逐步加 P 阶段。

### P2b — I 项抗饱和

9. **已实现（2026-12-10）**：`bf_iterm_factor()`（`Controller.c`）——setpoint 型 iterm relax
   （按速率指令斜率淡化 I，`MC_ITM_RELAX` 0~1，默认 0=关）+ 饱和冻结（`MC_ITM_WINDUP_EN` 默认 1，
   扭矩 ≥ AUTH 且误差同向时停止累积；设 0 可做纯旧对照）+ AG 共用通路；数学测试 `iterm_test.py` 通过。
   建议首次 `MC_ITM_RELAX=0.5`，一次只开一个功能。

### P2c — 动态滤波/陷波

10. **TPA（油门 PID 衰减）**：✅ 已实现（提交 `734cad63`）——`MC_TPA_RATE`（默认 0.5）、
   `MC_TPA_BREAKPOINT`（默认 1350 µs），roll/pitch 的 P/D 在断点以上线性衰减，yaw 不衰减；
   解决 mlog6 的"高油门 7~8 Hz 极限环"（环路增益随油门升高）。
   **适用范围（2026-12-10 确认，待议）**：当前门控为 `ctrl_mode <= 3`（Manual/Acro/Stabilize），
   **自动模式（Altitude/Position/Mission/Offboard）不生效**；BF/PX4 为全模式生效。
   原因：自动模式的混控油门来自垂直速度环（`rtb_Switch`，在 TPA 计算点之后），用 `throttle_cmd`
   会算错，故先门控。补全方案：A) 混控块对 `rtb_Sum` 整体乘 TPA（会削 I/FF，语义变）；
   B) TPA 拆 P/D 分量、用实际油门重算（需改生成代码数据流）；C) 维持现状。
   **决定：先完成手动模式飞行验证（V1~V5），之后再议 A/B/C。**
11. 动态低通（gyro/dterm）、静态+动态陷波（SDFT 或 RPM 滤波）；替换 30 Hz 双低通。

### P2d（最后）— 限幅按设计重定

12. **已实现（2026-12-09）**：限幅收敛为**单一权限参数** `MC_RATE_AUTH`（默认 0.5），
    `D clamp = ±AUTH`、`I clamp = ±0.4×AUTH`，每控制步刷新；`MC_RATE_D_MIN/MAX`、
    `MC_RATE_I_MIN/MAX` 四个独立参数已移除（`limits_test.py` 验证 0.5 时复现旧值 ±0.5/±0.2）。
    BF 对应：`pidSumLimit`（归一化总限幅）+ `iterm_windup`（I 比例），即"限幅由输出尺度推导，不单独调"。
    参考值（PX4，`mc_rate_control_params.yaml`）：`MC_RR_INT_LIM = 0.30`（roll/pitch 积分限幅）、
    `MC_YR_INT_LIM = 0.30`（yaw），总力矩输出 `constrain(torque, -1, 1)`，**没有独立 D 限幅**；
    PX4 另有"饱和时停止积分"的抗饱和，FMT 尚无（P2b）。因此 FMT 当前 I 限幅（0.4×AUTH=0.2）
    比 PX4 的 0.30 更保守——等 P2b 抗饱和实现后，可把 I 分数提到 0.6（=0.3，对齐 PX4）。
    后续若要更严格，再由台架包络反推 AUTH，而不是回到逐项调限幅。
13. **为什么 PX4/BF 没有 D 单项限幅**：它们靠三层机制替代——
    (a) D 的输入先滤波（PX4 `IMU_DGYRO_CUTOFF` 30 Hz 二阶；BF dterm LPF/notch）；
    (b) D 只作用在**测量值**（PX4 angular accel、BF gyro），打杆阶跃不产生 D 尖峰；
    (c) **总幅约束**（PX4 `constrain(torque, -1, 1)`；BF `pidSumLimit` 500/400），
    P+I+D+FF 一起钳住，D 再大也被总和限住。
    FMT 目前 (a)(b) 已有（P2a），**(c) 缺**（混控按 range 归一化、无显式总和钳位），
    所以暂时保留 D=±AUTH 作为兜底；若补上总和限幅（P2d 延伸），D 单项限幅可退化为纯保护。
14. **待办（P2d 延伸）：D 单项限幅的去留** —— 事实：**D 单项限幅是 FMT 独有**，
    BF/PX4/AP 都没有（它们靠 13 的 a/b/c 三层）。当前 FMT 缺 (c)，所以 `D=±AUTH` 仍是必要的兜底。
    计划步骤：
    a) 补"总力矩钳位"（`P+I+D+FF` 求和后钳 ±AUTH，等价 BF `pidSumLimit`）；
    b) 台架/飞行确认总钳位不改变 airmode 最小平移行为；
    c) 观察 D 是否仍触顶；若不再触顶，把 D 单项限幅退化为纯保护或移除；
    d) **本轮不做**：等手动模式 V1~V5 与 P2b 之后，与"TPA 全模式"一起排期讨论。

### P1 — 调参（仅诊断，不求解）

13. 参数扫描只用于确认非线性源：已做 D 限幅 ±0.2（8.7 Hz）与 ±0.5（10.18 Hz、89% 底部截断）两轮，
    结论见 §4.1 证据表；台架（系留/去桨）扫频仍建议做，用于确定相位裕度与滤波参数。
14. 传感器侧：若换 8k 采样，把 sensor_hub.c 的 B30/A30 提到 60~100 Hz 并补 150~250 Hz 静态陷波
    （5 寸机共振段）。

### P3 — 长期可选（详细规划）

按优先级 P3-1 → P3-7，每项独立可交付；建议严格按顺序做（前一项是后一项的验证工具/前提）。

| # | 项目 | 目的 | 实现要点（FMT 位置） | 参数 / 默认 | 验证判据 |
|---|---|---|---|---|---|
| P3-1 | **Control 日志总线** | 可观测：`rate_cmd / rate_est / torque(P/I/D/FF) / corr / scale` | `control_interface.c` 加 `MLOG_BUS`，在控制环内填充；建议 100 Hz（500 Hz 全量会压爆 80 KB 缓冲） | — | 日志能看到 D 是否饱和、力矩余量、corr/scale 是否触发 |
| P3-2 | **iterm relax / 抗饱和**（P2b） | 打杆/饱和时防 I windup | `Controller.c` 的 I 项输入乘 relax factor（setpoint 高通，BF `pid.c:843-877`） | `MC_ITM_RELAX` 0/1、cutoff | 打杆回中后不漂、不反弹；饱和后姿态无慢偏 |
| P3-3 | **动态滤波 / 陷波**（P2c-2） | 压 D 噪声、降低 30 Hz 双低通滞后 | `Controller.c` dterm 滤波链参数化；`sensor_hub.c` 加静态陷波（150~250 Hz） | `MC_DTERM_LPF_HZ`、`MC_NOTCH_HZ` | 频谱中 D 噪声不被放大；7~8 Hz 余量增加 |
| P3-4 | **anti-gravity** ✅ 已实现（默认关） | 油门突变时加速 I，减少掉高/点头 | `Controller.c`：throttle PT1 5 Hz 高通 + I 加速（`bf_iterm_factor`） | `MC_AG_GAIN`（默认 0=关，建议 0.5） | 油门阶跃：高度波动减小、I 不振荡 |
| P3-5 | **RC smoothing + expo / rates** | 打杆平滑、手感曲线 | `pilot_cmd.c`/FMS 侧 PT1/PT3；FMS Acro/Stabilize 加 expo/super rate（BF `rc.c:190-208`） | `MC_RC_SMOOTH_HZ`、`MC_RC_EXPO` | 阶跃响应平滑、D 冲击消失、手感可调 |
| P3-6 | **推力线性化**（MOT_THST_EXPO 类） | 减小对象增益随油门变化，补 TPA | QuadX 混控输入前加曲线（`throttle^expo` 类映射） | `MC_THRST_EXPO`（0~1，0=关） | 各油门段环路增益更均匀，TPA 需求下降 |
| P3-7 | **runaway / crash recovery** | 自动 disarm / 恢复 | 需 FMS 侧 disarm API（当前无）；BF `fc/core.c:1322-1358` 可参考 | `MC_RUNAWAY_EN`（默认 0） | 台架+仿真验证误触发率；真机首飞谨慎 |
| P3-8 | **ESC 蜂鸣（DShot beep）通道** | 找机/落地提示：让 4 个电调同时发声 | `pilot_cmd.c` 的 aux 通道 → 新参数 → `drv_act.c` 的 DShot 命令路径（`ACT_CMD_DSHOT_SEND` + `DSHOT_CMD_BEEP1`） | `MC_ESC_BEEP_EN`（默认 0）、`MC_ESC_BEEP_CH`（aux 序号 0=关） | 台架去桨：拨开关 4 路同时响；armed 时不响 |
| P3-10 | **Acro 速率参数** ✅ 已实现（2026-12-12） | Acro 满杆速率可调（默认 180°/s roll/pitch、90°/s yaw），不再硬编码 π、π/2；不影响高级模式 | `FMS.c` Acro 分支（`p_cmd/q_cmd/r_cmd`）改用 `FMS_PARAM.MC_ACRO_RATE_PQ/R`；`fms_interface.c` 加参数 | `MC_ACRO_RATE_PQ`（3.14）、`MC_ACRO_RATE_R`（1.57） | 满杆实测 ≈ 设定速率；无 13~14 Hz 自激 |

**P3-10 Acro 速率参数（已实现，2026-12-12）**

- 背景：Acro 分支原硬编码 `p_cmd = π·stick`、`q_cmd = −π·stick`、`r_cmd = π/2·stick`
  → roll/pitch 满杆 180°/s、yaw 90°/s，翻跟头/横滚明显不够；
- 实现：`FMS.c` 的 Acro 分支改用 `FMS_PARAM.MC_ACRO_RATE_PQ` / `MC_ACRO_RATE_R`，
  带 `PATCH (hand-edit)` 注释；FMS 组新增两个 float 参数；
- 作用域：**只在该 `case 0: /* Acro */` 分支使用**；Stabilize/Altitude/Position 走姿态环 +
  `MC_RATE_XY_LIM` / `MC_YAWRATE_LIM`，完全不受影响；
- 建议：先用默认 3.14/1.57 验证满杆速率与自激，再按需提到 6.0/3.0；
  配合 `MC_YAWRATE_P=0.55`（0.7 会 13~14 Hz 自激）；
- 同步：手改的 `FMS.c` 需回写 Simulink 模型，否则下次生成会覆盖。

**P3-7 runaway 保护（详细设计）**

BF 参考（`fc/core.c:1322-1358`）：
- 条件：ARMED && `runaway_takeoff_prevention` && 未去激活 && 任一轴 `|pidSum| ≥ 600`（满量程 60%）
  && 对应陀螺 `> 15 dps`（R/P）/ `> 50 dps`（yaw），**持续 75 ms** → `setArmingDisabled(RUNAWAY_TAKEOFF)` + disarm；
- 去激活（`core.c:874-940`）：飞手完成"正常飞行"后（油门≥阈值且杆量≥15% 且三轴 |pidSum|<100，累计
  `deactivate_delay` ms；或油门≥75% 加速），本次上电不再检查——**专门避免 acro 机动误触发**。

FMT 映射方案：
- armed：`Control_Out.status == 3`；
- pidSum 饱和代理：`max(actuator) − min(actuator) ≥ 600 µs`（≈0.6 归一化差动；比暴露 rtb_Sum 简单且足够）；
- 角速率：INS `p/q > 0.26 rad/s`（15 dps）、`r > 0.87 rad/s`（50 dps）；持续 75 ms 触发；
- 动作：**立即把 4 路电机钳到 1000 µs**（安全优先）+ 请求 FMS disarm；
- disarm 路径：`fms_interface.c` 新增 `fms_request_disarm()`，向 `gcs_cmd` hub 发布
  `cmd_1 = FMS_Cmd_Disarm (1002)`（FMS 已订阅 gcs_cmd，枚举见 `FMS_types.h:219-231`）；
- 去激活：首次"正常飞行"（油门>1200、|杆|>0.15、差动<100 µs 持续 5 s，或油门>75%）后置位，本次上电不再检查；
- 参数：`MC_RUNAWAY_EN`（默认 0）、阈值先硬编码；**先做"只检测不动作"版本**（日志/计数器）验证误报率，
  再启用 disarm。

风险与验证：
- 误触发点：acro 零油门翻滚（速率高、差动饱和）→ 必须靠去激活逻辑，或该保护**仅在 Stabilize 生效**；
- FMS 可能因模式逻辑拒绝 disarm → 台架先验证 `gcs_cmd` 命令确实能停桨；
- 验证顺序：台架（持机扭转，期望 75 ms 内停桨）→ 正常悬停/机动（期望不触发）→ 日志确认 disarm 原因与时机。

**P3-8 ESC 蜂鸣（DShot beep）通道（详细设计）**

- 现状：`src/module/actuator/actuator.h` 已有 `DSHOT_CMD_BEEP1..5`；`target/sieon/s1/drivers/drv_act.c`
  已有 DShot 命令状态机（`dshot_cmds[]` + `ACT_CMD_DSHOT_SEND`）；`pilot_cmd.c` 有 4 路 aux
  （`auxMapping[4]`、`Pilot_Cmd.aux_chan[4]`）。
- 触发：遥控 aux 开关（默认关），**仅 disarmed（status != 3）时允许**；armed 时忽略，防止空中误触。
- 参数：`MC_ESC_BEEP_EN`（0/1，默认 0）、`MC_ESC_BEEP_CH`（aux 序号 1~4，0=关）、
  `MC_ESC_BEEP_HZ`（默认 1 Hz）。
- 实现：
  1. `pilot_cmd.c` 读取所选 aux 通道 → 置位一个 MCN 标志（或复用 `rc_channels` 总线）；
  2. `drv_act.c` 在 DShot 输出路径检测"标志 + disarmed" → 以 `DSHOT_CMD_BEEP1` 向 4 路发命令帧，
     按 `MC_ESC_BEEP_HZ` 重复；
  3. 命令帧与油门帧互斥：发命令的周期输出命令值（0~47），不发油门。
- 安全：仅 disarmed；30 s 自动停止；台架去桨验证；电调需支持 DShot 命令（BLHeli_32/Bluejay 等）。
- 验证：拨开关 → 4 路同时响；armed → 不响；日志/计数器记录触发次数。
- 依赖：当前 `drv_act.c` 有未提交改动（+8/−2，DShot telemetry），先提交/合并再开发。

**依赖与顺序**：
- P3-1 最先（没有日志就无法验证后面任何一项）；
- P3-2/P3-3 已在 §6 的 P2b/P2c-2 中列出，这里只是纳入长期视角；
- P3-4/5/6 依赖 P3-1 的日志与 P2a/P2b 稳定后的基线；
- P3-7 依赖 FMS 改造，风险最高，放最后。

**每项工作流**（与本项目 skill 一致）：计划 → 参数化实现 + `PATCH (hand-edit)` 注释 →
构建（`scons --vehicle=Multicopter --airframe=1`）→ 性质测试 → 台架/飞行验证 → 日志归档 + 文档更新。

### 验证判据

- disarm → 4 路 1000 µs；解锁 + 零油门 → 怠速 `MC_MOTOR_IDLE`（默认 1055 µs）；
- 手动/自稳悬停（守卫开启）：`mean(4 电机) − throttle_cmd ≤ ±5 µs`；
- 满杆阶跃：D 不饱和；稳定悬停：D 输出 < 20% 限幅；
- 参数扫描时极限环频率不再随 clamp 变化（说明限幅已退出主回路）。

---

## 7. 附录：行号索引

**FMT**（`G:\fmt\FMT-Firmware`）：
- 参数默认值：`src/model/control/mc_controller/control_interface.c:34-72`
- 速率环 PID：`src/model/control/mc_controller/lib/Controller.c:1426-1692`（P/I/D/FF 组合）、`4680-4799`（I/D 状态更新）
- 30 Hz 常数：`Controller.c:1554-1560, 4722-4724`；D 限幅 `1583-1620`；I 限幅 `1504-1524`
- 姿态环：`Controller.c:1136-1417`；限速 `1229-1323`
- 垂直通道：`Controller.c:1694-2102`（Veloxity_Z）、`2104-2137`（油门来源 Switch）
- 控制分配（QuadX）：`Controller.c:4274-4570`；corr 计算 `4356-4398`；scale `4434-4445`；status 开关 `2423-2460`
- 混控矩阵：`Controller_data.c:38`
- FMS Acro 杆量映射：`src/model/fms/mc_fms/lib/FMS.c:11408-11443`；Stabilize `11446-11903`（油门 `11837-11858`）
- 周期：Controller 2 ms（`Controller.c:108`）、FMS 4 ms（`FMS.c:307`）
- 陀螺滤波：`src/module/sensor/sensor_hub.c:377-400, 722-727`；滤波器本体 `src/module/filter/butter.c`
- 遥控线性映射：`src/module/sysio/pilot_cmd.c:160-171`
- 日志总线：`control_interface.c:76-80, 164-168`（Control_Out 10 Hz）

**Betaflight**（`G:\fmt\betaflight`）：
- PID 主体：`src/main/flight/pid.c:1046-1464`；iterm relax `843-877`；anti-gravity `463-482, 1103-1112, 1421-1431`；
  D 链 `1117-1131, 1330-1367`；TPA `405-461`
- airmode：`src/main/flight/mixer.c:554-589, 655-674, 676-845`；激活 `src/main/fc/core.c:847-858`
- 电机端点/怠速：`src/main/drivers/dshot.c:59-73`；dynamic idle `mixer.c:229-250`；throttle boost `mixer.c:736-742`
- runaway：`src/main/fc/core.c:1322-1358`
- 动态陷波：`src/main/flight/dyn_notch_filter.c:156-404`；RPM 滤波：`src/main/flight/rpm_filter.c:68-159`
- 动态低通：`src/main/flight/pid.c:1499-1541`、`src/main/sensors/gyro.c:670-710`
- FF 平滑：`src/main/fc/rc.c:432-561`；RC smoothing `rc.c:346-428`；rates `rc.c:190-208`

---

*本报告基于源码走读 + 5 份 mlog 日志交叉验证（日志与发现见 [logs/README.md](logs/README.md)）。2026-12-09 起纳入改造计划（§4.1 设计原则、§6 实施计划），固件改动见 git 提交 `51c613d7`（P0 守卫）、`5cad532f`（BF 式混控 + 怠速）。*
