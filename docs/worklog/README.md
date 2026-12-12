# FMT acro 控制环工作管理

> 本文件是工作内容的管理入口：目标、范围、进度、设计决策、验证记录、变更日志。
> 分析报告见同目录 [FMT_vs_Betaflight_acro_report.md](FMT_vs_Betaflight_acro_report.md)。

## 0. 文档结构（谁在什么时候更新）

| 文档 | 内容 | 何时更新 |
|---|---|---|
| `README.md`（本文件） | 工作记录：状态总表、参数表、设计、验证、决策、变更日志 | 每次改代码 / 每次飞行后 |
| `FMT_vs_Betaflight_acro_report.md` | 对比分析、设计原则（§4.1）、修复计划（§6） | 计划或结构变更后（如 P2a 落地） |
| `A1-A7_algorithms.md` | **已解决问题算法详解（A1~A9）**：旧/新实现逐行注释、BF/PX4/AP 对照、前后数据、反证 | 算法改动后或需要复盘时 |
| `logs/README.md` | 日志归档：sha256、参数、飞行概况、关键发现 | 每次收到新日志 |
| `logs/*.bin` | 原始日志（git 管理，`git add -f`） | 每次收到新日志 |
| `tools/` | 日志分析脚本（`dump_mlog.py`、`mlog_generic.py`、`osc_analyze.py`） | 新增分析需求时 |
| `*_test.py` | 性质测试：`mixer_test.py`、`guard_test.py`、`tpa_test.py`、`dterm_test.py` | 每次控制算法改动 |
| `.dsh/skills/fmt-acro-workflow/SKILL.md` | 工作流规约（本项目的操作手册） | 流程/约定变化时 |

**当前"主要文档"就两个**：`README.md`（工作记录/状态）+ `FMT_vs_Betaflight_acro_report.md`（分析/计划）；
其余是按需更新的归档与测试。

### 0.1 当前状态摘要（2026-12-09，供下次接续）

**一句话**：FMT acro 已从"低油门冲天 + 7~8 Hz 发散"收敛到"**P=0.07 稳定飞行**"；剩余是飞行验证与鲁棒性补强。

**基线参数**（飞行验证用）：`P=0.07`、`I=0.04`、`D=0.003(roll)/0.004(pitch)`；
`MC_RATE_AUTH=0.5`（刷 P2d 固件后；旧固件等价于 D ±0.5 / I ±0.2）；`MC_AIRMODE=1`、
`MC_MOTOR_IDLE=1055`、`MC_TPA_RATE=0.8`、`MC_TPA_BREAKPOINT=1280`、`MC_SAFE_COL_LIMIT_EN=1`。

**已完成**：A1~A7（见 §2.5）；关键提交 `51c613d7`（守卫）、`5cad532f`（BF 混控+怠速）、
`734cad63`（TPA）、`b6ecce97`（P2a）、`e931e5cf`（P2d 自动限幅）。

**固件**：最新代码含 P2d（`e931e5cf`）；飞行验证用现有 P2a 固件（`b6ecce97`）即可（AUTH=0.5 行为等价）。

**下一步**：
1. 飞行验证 V1~V5（§2.4），通过后更新 §2.5 的验收状态；
2. 按日志数据在 **P2b iterm relax** 与 **P2c-2 滤波/陷波** 之间选先做；
3. P3-7 runaway（先"只检测"）→ P3-4 anti-gravity 等长期项；
4. 手改的生成代码（airmode/TPA/P2a）同步到 Simulink 模型 `G:\fmt\FMT-Model`，避免重新生成被覆盖。

**工作区约定**：`analysis/`、`.vs/`、`sysconfig.toml` 已加入 `.gitignore`（临时产物/本机配置不提交）；
飞行日志归档在 `docs/worklog/logs/`（`.gitignore` 忽略 `*.bin`，用 `git add -f`）。

## 1. 目标与范围

**目标**：把 FMT 的手动模式混控/airmode 行为改成 Betaflight 式语义，消除"低油门冲天"，
并保留固件层安全兜底；随后按证据链推进速率环调参与滤波。

**范围**：
- `src/model/control/mc_controller/lib/Controller.c`：**手改生成的 QuadX 控制分配块**
  （仅 `AIRFRAME==1`），替换为 BF legacy airmode 算法（最小集体平移 + 差动归一化）
- `src/model/control/mc_controller/lib/Controller_types.h` / `Controller.c`：`CONTROL_PARAM`
  新增 `MC_AIRMODE` 字段
- `src/model/control/mc_controller/control_interface.c`：参数、守卫、怠速地板
- 保护只对**手动姿态模式**（`ctrl_mode <= 3`）且**已解锁活动**（`status == 3`）生效

**非目标**（仍需模型侧/后续工作）：
动态低通/陷波/RPM 滤波、anti-gravity、iterm relax、RC smoothing/expo 曲线、推力线性化（`MOT_THST_EXPO` 类）。
（D 项改纯陀螺导数、TPA 已完成，见 §2 状态表。）

> ⚠️ 生成代码是**手改的**：Simulink 模型 `G:\fmt\FMT-Model` 里应做同样修改，重新生成后覆盖本文件。
> 手改位置有 `PATCH (hand-edit)` 注释标注。

## 2. 状态总表

| # | 工作项 | 状态 | 说明 |
|---|---|---|---|
| 0 | 对比分析 + 事故分析 | ✅ 完成 | [FMT_vs_Betaflight_acro_report.md](FMT_vs_Betaflight_acro_report.md) |
| 1 | P0-1 手动模式集体推力钳制 | ✅ 已实现（参数化） | `MC_SAFE_COL_LIMIT_EN`，默认 1；安全兜底 |
| 2 | ~~P0-2 油门到底强制停桨~~ | ❌ 已移除 | 设计错误：停桨只应由 disarm 决定；改为怠速地板 `MC_MOTOR_IDLE` |
| 3 | P0-3 runaway 自动 disarm | ⏸ 暂缓 | FMS 无固件侧 disarm 接口；速率阈值易误触发 |
| 4 | P0-4 status=2 怠速 1150 µs 参数化 | ⏸ 模型侧 | 生成代码 `Controller.c:2430` |
| 5 | **模型侧：BF 式 airmode（QuadX）** | ✅ 已实现（手改生成代码） | 最小集体平移、差动按 range 归一化、`MC_AIRMODE` 门控 |
| 6 | **BF 式电机怠速** | ✅ 已实现（参数化） | `MC_MOTOR_IDLE`，默认 1055 µs（≈BF 5.5%） |
| 7 | P1 调参（P/I/D 与限幅） | 🟢 室外验证通过 | **P=0.06 室外稳定**（mlogH：38 s、RMS 0.41、峰值 1.81、无自激、差动 ≤121 µs）；P=0.07 室外 5~8 Hz 自激（mlogF/G）。下一步可加 D（0.004/0.005）恢复响应，再刷 P2b/AG 固件做对照 |
| 8 | P1.5 日志增强 | ⬜ 待做 | Control 总线加 `rate_cmd/rate_est/torque/corr/scale` |
| 9 | **P2a D 结构：纯陀螺导数 + dterm 滤波** | ✅ 已实现并验证 | D 改测量值导数 + 60 Hz 双 PT1（`Controller.c` PATCH 注释）；`dterm_test.py` 通过（阶跃不撞 D、D 与 dω/dt 相关 −0.998）；mlogB/C 用 D=0.003/0.004 实测稳定 |
| 10 | P2b iterm relax / 抗饱和 | ✅ 已实现（relax/AG 默认关，windup 默认开） | `MC_ITM_RELAX`（0~1，默认 0）、`MC_ITM_WINDUP_EN`（默认 1）、`MC_AG_GAIN`（0~1，默认 0）；`iterm_test.py` 通过；严格旧对照：`MC_ITM_WINDUP_EN=0` |
| 11 | **P2c-1 TPA（油门 PID 衰减）** | ✅ 已实现（参数化，仅手动模式） | `MC_TPA_RATE` / `MC_TPA_BREAKPOINT`；roll/pitch 的 P/D 在断点以上线性衰减，yaw 不衰减；测试见 `tpa_test.py`；**自动模式 TPA 待议**（报告 §6 P2c-10，V1~V5 后再定） |
| 12 | P2c-2 动态滤波 / 陷波 | ⬜ 待做 | 压 D 噪声、降低 30 Hz 双低通滞后 |
| 13 | P2d 限幅按设计重定 | ✅ 已实现（参数化） | 单一权限参数 `MC_RATE_AUTH`：D=±AUTH、I=±0.4×AUTH，每步刷新；`limits_test.py` 通过；旧的 `MC_RATE_D_MIN/MAX`、`MC_RATE_I_MIN/MAX` 已移除（不再需要调限幅） |

### 2.1 飞行日志

用户提供的全部日志已归档到 [logs/README.md](logs/README.md)（原始 bin + sha256 + 参数 + 飞行概况 + 关键发现），
分析脚本在 [tools/](tools/)。参数迭代趋势：P 0.15→0.10→0.07、D 限幅 ±0.2→±0.5、D 结构（P2a）后，
滚转 7~8 Hz 发散已消除（mlogB/C 稳定）。

### 2.2 设计原则：限幅不参与调参

为什么 BF/AP/PX4 没有"调限幅"的问题，FMT 为什么有，以及由此修订的优先级，见
分析报告 [§4.1](FMT_vs_Betaflight_acro_report.md) 与 [§6](FMT_vs_Betaflight_acro_report.md)。核心结论：**限幅应由执行器包络/归一化推导，正常飞行不触顶**；
FMT 的"D 限幅 ±0.2↔±0.5"实验只是在移动极限环工作点，根因是 D 结构（打在误差上）
与滤波滞后——该根因已由 P2a 修复。

### 2.3 计划总览（roadmap）

| 阶段 | 内容 | 状态 | 证据 / 提交 |
|---|---|---|---|
| 0 安全兜底 | 集体推力钳制；停桨只由 disarm 决定；怠速地板 | ✅ | `51c613d7` / `5cad532f` |
| 1 混控重构 | BF 式 airmode（最小集体平移 + 差动归一化）；电机怠速 | ✅ | `5cad532f` |
| 2 TPA | 高油门 P/D 衰减（`MC_TPA_*`）；**当前仅手动模式生效** | ✅（全模式待议） | `734cad63`；自动模式 TPA 推迟到 V1~V5 验证后（见报告 §6 P2c-10） |
| 3 D 结构（P2a） | D = 测量值导数 + 60 Hz 双 PT1 | ✅ 飞行验证稳定 | `b6ecce97` / mlogB、C |
| 4 调参（P1） | P 冻结 0.06（室外边界）；D 0.004/0.005；TPA 0.8@1280；`MC_HOVER_THRO=0.25` | ✅ 基线冻结 | mlogH/K/L/R；P=0.07 室外自激（mlogF/G） |
| 5 抗饱和/滤波 | P2b iterm relax ✅（默认关）；P2c-2 动态滤波/陷波 | 🟡 部分完成 | `MC_ITM_RELAX` + 饱和冻结；滤波待做 |
| 6 限幅重定 | P2d：单一权限参数自动推导 D/I 限幅；**D 单项限幅去留待议**（FMT 独有，等总幅钳位后评估） | ✅（延伸待议） | `MC_RATE_AUTH`（D=±AUTH、I=±0.4×AUTH），`limits_test.py`；报告 §6 P2d-14 |
| 7 长期可选 | 日志总线 P1.5、**anti-gravity ✅（默认关）**、RC smoothing/rates、推力线性化、runaway/crash recovery、**ESC 蜂鸣（DShot beep）** | 🟡 部分完成 | AG：`MC_AG_GAIN`（0~1，默认 0）；ESC 蜂鸣见报告 §6 P3-8；其余见 P3 |
| 8 Acro 支持 | **Acro 速率参数化**（`MC_ACRO_RATE_PQ/R`，替代硬编码 π、π/2）；只影响 Acro 分支 | ✅ 已实现（待飞测） | `fms_interface.c` + `FMS.c` PATCH；构建 909,684 B |

**当前基线参数**：`P=0.06`、`I=0.04`、`D=0.004(roll)/0.005(pitch)`、`MC_RATE_AUTH=0.5`
（D 限幅 ±0.5、I 限幅 ±0.2 自动推导）、
`MC_AIRMODE=1`、`MC_MOTOR_IDLE=1055`、`MC_TPA_RATE=0.8`、`MC_TPA_BREAKPOINT=1280`、
`MC_HOVER_THRO=0.25`、`MC_SAFE_COL_LIMIT_EN=1`；
`MC_ITM_WINDUP_EN=1`、`MC_ITM_RELAX=0.5`（在测）、`MC_AG_GAIN=0.4`（在测）；
yaw：`MC_YAWRATE_P=0.55`（0.7 会 13~14 Hz 自激）、`MC_YAW_P=4.0`、`MC_YAWRATE_LIM=2.0`；
Acro：`MC_ACRO_RATE_PQ=3.14`（180°/s）、`MC_ACRO_RATE_R=1.57`（90°/s）。

**下一动作**：yaw P=0.55 已验证无自激；Acro 测试用新参数（需要更高转速时调 `MC_ACRO_RATE_PQ/R`），按 V4 小杆量起步。

### 2.4 飞行验证清单（2026-12-09 起，进行中）

目标：用现有固件（P=0.07、D=0.003/0.004、TPA 0.8@1280、守卫开、怠速 1055）验证
TPA、怠速/守卫、Acro 边界；**本轮不改参数、不改代码**，先拿到行为证据。

| # | 项目 | 操作 | 通过标准 | 日志标记 |
|---|---|---|---|---|
| V1 | 地面检查 | 解锁 → 零油门（怠速 1055）→ 轻微打杆（均值≈油门）→ disarm（1000） | 电机行为符合；无异常 | V1 |
| V2 | 高油门 TPA | 悬停 → 缓慢推到 1400~1500 保持 3~5 s → 收油 | 无高频抖/振荡增长；声音平稳 | V2 |
| V3 | 零油门降落 | 飞到 5~10 m → 收油到 0 下降 → 触地前给油 → disarm | 下降平稳、无翻转；接地 disarm 停桨 | V3 |
| V4 | Acro 机动 | 切 Acro（mode 2）→ 小幅滚转/俯仰，逐步加大到 full stick | 姿态可控；无 5~7 Hz 持续增长 | V4 |
| V5 | 油门阶跃（可选） | 悬停 → 快速推到 1500 → 快速收油 | 高度波动可接受；无 windup 漂移 | V5 |

注意：
- 每项单独飞、间隔 3~5 s，便于日志分段；飞完发我，我按 V1~V5 分段分析；
- 顺序：先 V1~V3（低风险），再 V4（高风险，开阔场地）；V4 若出现发散立即切回 Stabilize/收油；
- 固件：现有 P2a 版本即可（P2d 在 AUTH=0.5 时行为等价，不强制刷）。

**无 anti-gravity 的预期（本轮基线）**：
- V1~V3 基本不受影响；
- **V5 是 AG 的对照项**：无 AG 时快速推油会掉高（0.5~1 m 量级）、收油会回弹，先记录基线，待 P3-4 实现后同动作对照；
- V4 注意不要把"大幅打杆"与"大幅油门变化"叠加；长时间饱和后缓慢回中，观察 I 项漂移。

**关于 Acro 解锁（FMS 模型限制）**：
- `FMS_CheckCmdValid` 的 `FMS_Cmd_PreArm`（遥控解锁开关发的 1000）只允许
  Position / Mission / Offboard / Altitude / **Stabilize**；**Acro 和 Manual 不在列表里**
  （`FMS.c:2374-2405`，`FMS_getArmMode` 里 Acro→2 只影响解锁后的模式切换）；
- 所以 **V4 必须先在 Stabilize 解锁，再切 Acro**；
- 若想改成"Acro 直接解锁"，需改 Simulink 模型里的命令有效性判断（模型侧改动，非本次范围）。

**I 项证据（2026-12-10 核查）**：旧日志**不能证明** I 项问题——
I 项本身未进日志；`mlogE/mlogC` 回中段平均角速率仅 ~0.01 rad/s、悬停配平差 ~30 µs，
`mlogE` 差动最大仅 127 µs（几乎没饱和），没有 windup/拖尾迹象。
因此**先飞一轮基线（旧固件）再烧新固件**，基线动作需补充：
- **V5 油门阶跃 ×3**：悬停 → 1200→1500 保持 3 s → 收油，间隔 ≥5 s；高度用气压计压力换算
  （`INS_Out.alt` 未融合，记录为 0；`Barometer` 总线有 pressure/temperature）；
- **低油门饱和机动**：油门 ~1250，快速 full-stick roll/pitch 来回（差动顶到 1055 怠速地板），
  然后回中，观察是否漂移（windup 的间接指标）；
- 烧新固件后：默认（`MC_ITM_RELAX=0`、`MC_AG_GAIN=0`）先复飞同样动作（差异只有 anti-windup），
  再分别开 0.5 各飞一次对照。

### 2.5 验收清单（已解决的问题 → 怎么测）
| # | 已解决的问题 | 证据 / 提交 | 怎么测 | 通过标准 |
|---|---|---|---|---|
| A1 | **低油门冲天**：旧混控无门控 airmode（corr ±0.2 + [0.1,0.9] 死区 + scale≥0.5，全模式硬编码） | `5cad532f`（BF 式最小平移 + range 归一化），`MC_AIRMODE` 门控 | 台架去桨：解锁、油门 0、快速打杆；再对比 `MC_AIRMODE=0/1` | 电机集体推力不再远超油门指令；差动形状不被压缩；`MC_AIRMODE=0` 时低油门差动降权 |
| A2 | **油门到底强制停桨**（危险设计） | `5cad532f`（移除；改为"停桨只由 disarm 决定"） | 空中或台架：收油到 0 → 观察电机；然后 disarm | 零油门电机停在 **1055**（怠速），disarm 后 4 路 **1000** |
| A3 | **集体推力可能高于油门指令** | `51c613d7`（守卫 `MC_SAFE_COL_LIMIT_EN`） | 手动模式悬停打杆 | `mean(4 电机) ≈ throttle_cmd ±5 µs` |
| A4 | **高油门 7~8 Hz 振荡**（环路增益随油门升高） | `734cad63`（TPA `MC_TPA_RATE/BREAKPOINT`） | 悬停 → 缓慢推到 1400~1500 保持 3~5 s | 无 5~10 Hz / 高频振荡增长；可选 `MC_TPA_RATE=0` 对比 |
| A5 | **打杆撞 D / D 饱和 / 相位滞后导致发散** | `b6ecce97`（P2a：D=测量值导数 + 60 Hz 双 PT1）；mlogB/C 实测稳定 | 快速 roll/pitch 阶跃（幅度逐步加大） | 无 5~7 Hz 持续增长，机动后能收敛；D 不再被阶跃打满 |
| A6 | **限幅是 4 个独立旋钮**（与增益无比例，逼着"调限幅"） | `e931e5cf`（P2d：单一 `MC_RATE_AUTH`，D=±AUTH、I=±0.4×AUTH） | `param list` 检查参数；`MC_RATE_AUTH` 改 0.4/0.6 观察行为 | 旧限幅参数不再存在；AUTH 一个参数即可整体缩放权限 |
| A7 | **稳定性边界不明** | mlogD（P=0.08 发散）/ mlogE（P=0.07 稳定） | 保持 P=0.07 正常飞；**不要飞 0.08**（已知发散） | 正常机动不发散；若需更高 P，先做 P2b/P2c-2 |

> 与 §2.4 的对应：A1~A3/A6 用 V1（地面）验证；A2/A3 用 V3（零油门降落）；A4 用 V2（高油门 TPA）；A5/A7 用 V4（Acro）验证。
> 每次测试都留日志（mlog），飞完发我按编号分析。

### 2.6 待办清单（TODO，2026-12-10 梳理）

**A. 立即（飞行验证，不改代码）**

| # | 项 | 完成标准 |
|---|---|---|
| V1 | 地面检查（怠速/守卫/停桨） | 零油门 1055、均值≈指令、disarm 1000 |
| V2 | 高油门 TPA（1400~1500 保持 3~5 s） | 无 5~10 Hz / 高频振荡增长 |
| V3 | 零油门降落（5~10 m 收油下降） | 下降平稳、无翻转、接地 disarm |
| V5 | 油门阶跃（≥5 m，记录无 AG 基线） | 掉高/回弹可接受、无 windup 漂移 |
| V4 | Acro 机动（先 Stabilize 解锁再切 Acro） | 无 5~7 Hz 持续增长、能收敛 |

**B. 代码待办（按建议顺序；S/M/L = 预计工作量）**

| 优先级 | 项 | 内容 | 依赖 / 风险 | 预计 |
|---|---|---|---|---|
| 1 | ~~**P2b iterm relax / 抗饱和**~~ ✅ 已实现 | `MC_ITM_RELAX`（默认 0）+ `MC_ITM_WINDUP_EN`（默认 1）+ `iterm_test.py` | 严格旧对照：windup 设 0 | S–M |
| 2 | **P2c-2 动态滤波 / 陷波** | dterm 滤波参数化；sensor_hub 150~250 Hz 静态陷波；替换 30 Hz 双低通 | 需频谱数据 | M–L |
| 3 | **P2d 延伸：总力矩钳位** | 对 `P+I+D+FF` 求和钳 ±AUTH（BF `pidSumLimit` 等价）→ 评估 D 单项限幅去留（P2d-14） | 与 P2b 相关；验证 airmode 平移不变 | S–M |
| 4 | ~~**P3-4 anti-gravity**~~ ✅ 已实现（默认关） | `MC_AG_GAIN`（PT1 5 Hz 高通 × (1−thr)）；`iterm_test.py` | 需 V5 无 AG 基线对照 | M |
| 5 | **P3-5 RC smoothing + expo/rates** | pilot_cmd/FMS 侧 PT1/PT3；FMS 加 expo/super rate | 手感需求，非安全项 | M |
| 6 | **P3-6 推力线性化** | 混控输入前加 `MOT_THST_EXPO` 式曲线（`MC_THRST_EXPO`） | 与 TPA 互补；需台架标定 | M |
| 7 | **P3-7 runaway / crash recovery** | 先"只检测不动作"（方案 C），再启 disarm | 需 FMS disarm API（gcs_cmd 1002）；误触发风险 | M–L |
| 8 | **TPA 全模式** | 方案 A/B/C（报告 §6 P2c-10） | V1~V5 后决策 | S–M |
| 9 | P3-1 日志总线（P1.5） | Control bus 100 Hz：rate_cmd/rate_est/torque/corr/scale | **用户暂缓**；后续复盘工具 | S |
| 10 | **P3-8 ESC 蜂鸣通道（DShot beep）** | aux 开关触发 4 路电调发声；仅 disarmed；`MC_ESC_BEEP_EN/CH/HZ` | 依赖 `drv_act.c` 未提交改动先合并 | S–M |
| 11 | ~~**P3-10 Acro 速率参数**~~ ✅ 已实现 | `MC_ACRO_RATE_PQ`（180°/s）、`MC_ACRO_RATE_R`（90°/s），只改 Acro 分支；高级模式不受影响 | 需真机飞测：满杆速率、无自激 | S |

**C. 技术债 / 维护**

- **手改生成代码同步回 Simulink 模型**（`G:\fmt\FMT-Model`）：airmode 混控、TPA、P2a D 结构——不做的话下次重新生成会被覆盖；
- `param.xml` 清理：旧的 `MC_RATE_D_MIN/MAX`、`MC_RATE_I_MIN/MAX` 已移除，刷固件后 `param save` 重写；
- 每项改动按 skill 流程：计划 → 实现（`PATCH` 注释）→ 构建 → 性质测试 → 台架/飞行 → 日志归档 + 文档；
- 文档/测试随改动更新（`A1-A7_algorithms.md`、`logs/README.md`、`*_test.py`）。

**D. 需要拍板的决策点**

1. **P2b vs P2c-2 先做哪个**：看 V1~V5 日志——若 D 触顶/高频噪声大 → 先 P2c-2；若饱和后漂移/回弹 → 先 P2b；
2. **TPA 全模式**：A（整体乘，削 I/FF）/ B（拆 P/D 用实际油门重算）/ C（维持现状）；
3. **推力线性化**是否引入（与 TPA 互补）；
4. **runaway 保护**是否启用 disarm（先跑只检测数据）。

## 3. 设计（已实现）

### 3.1 新参数（CONTROL 组）

| 参数 | 类型 | 默认 | 含义 |
|---|---|---|---|
| `MC_SAFE_COL_LIMIT_EN` | uint8 | 1 | 手动模式集体推力 ≤ 油门指令（安全兜底） |
| `MC_AIRMODE` | uint8 | 1 | 1 = BF 式最小集体平移（权限优先）；0 = 低油门差动降权（推力优先） |
| `MC_MOTOR_IDLE` | uint16 | 1055 | 解锁状态下电机怠速下限（µs）；1000 = 允许零油门停桨 |
| `MC_TPA_RATE` | float | 0.5 | 油门 PID 衰减比例（0~1，0=关闭）；作用于 roll/pitch 的 P/D |
| `MC_TPA_BREAKPOINT` | float | 1350 | TPA 起始油门（µs）；低于此值不衰减 |
| `MC_ITM_RELAX` | float | 0 | P2b iterm relax 强度（0~1，0=关）；按速率指令斜率淡化 I |
| `MC_AG_GAIN` | float | 0 | P3-4 anti-gravity 增益（0~1，0=关）；油门瞬变时放大 I |
| `MC_ITM_WINDUP_EN` | uint8 | 1 | P2b 饱和冻结 I 的开关（1=开）；0 = 关掉，用于"旧行为"对照 |
| `MC_RATE_AUTH` | float | 0.5 | **P2d 单一权限参数**：D 限幅 = ±AUTH，I 限幅 = ±0.4×AUTH，自动推导，不再单独调限幅 |

- 参数按名字管理，运行时 `param set` / `param load` 即时生效，`param save` 固化；
- 固件中已确认参数名可见（strings 检查）。

**FMS 组 `MC_LAND_LOCK_THRO`（默认 1300）的两个用途**（`FMS.c`）：
1. **on_ground 检测的电机均值阈值**：`mean(4 电机) < MC_LAND_LOCK_THRO / cosφcosθ`
   （与 |vn|/|ve|≤0.5、az≈−9.8 一起判定；on_ground 后 Mission/Land 会自动 disarm）；
2. **RC 丢失 ≥1 s 时的手动模式油门指令**（`Pilot_Cmd` 无更新 → `Compare`：
   `FMS.c:4290/11837`）——相当于失效保护油门。
本机悬停 ≈1250 µs，建议 **1100~1150**：地面怠速 ~1055 能判"在地面"，悬停/倾斜时不会误判；
**不能"disable"**（无开关），设 1000/2000 会分别破坏"落地检测/失效保护"。

**FMS 组速率参数（2026-12-12）**：

| 参数 | 类型 | 默认 | 含义 |
|---|---|---|---|
| `MC_YAWRATE_LIM` | float | π/2 | Stabilize/Altitude/Position 的 yaw 最大速率（rad/s）；Acro 不用它 |
| `MC_YAW_P` | float | 2.5 | 航向环 P（`psi_rate_cmd = MC_YAW_P × heading_error`）；yaw 迟滞的主要旋钮 |
| `MC_ACRO_RATE_PQ` | float | 3.14 | **Acro** roll/pitch 满杆速率（rad/s；180°/s） |
| `MC_ACRO_RATE_R` | float | 1.57 | **Acro** yaw 满杆速率（rad/s；90°/s） |

`MC_ACRO_RATE_*` 只在 Acro 分支使用，不影响高级模式；要翻跟头可提到 6.0/3.0。

### 3.2 混控算法（Controller.c QuadX 块，BF legacy airmode）

```
d_i      = roll*pq_i + pitch*pq_(i+4) + yaw*r_i          # 差动（零均值）
range    = max(d) - min(d)
trans    = MC_AIRMODE ? 1 : clamp(0.5 + throttle, 0.5, 1)  # BF scaleAirmodeTransition
norm     = (range > 1) ? trans/range : trans
throttle = clamp(throttle, -min(d)*norm, 1 - max(d)*norm)  # 最小必要平移
motor_i  = clamp(throttle + d_i*norm, 0, 1)
```

对比原生成逻辑：去掉 [0.1,0.9] 死区、去掉 ±0.2 硬限幅、去掉 scale≥0.5 的差动缩水、
去掉 R_Remix，yaw 与 roll/pitch 一起进入差动。

### 3.3 固件守卫（control_interface.c）

```
仅在 ctrl_mode ∈ {1(Manual), 3(Stabilize)} 且 status == 3 时生效：
Acro（ctrl_mode=2）放开给 airmode（2026-12-12）——守卫会抵消 airmode 的
集体平移，导致低油门权限不足（洗桨恢复/零油门翻滚变差）。

if MC_SAFE_COL_LIMIT_EN:
    mean(motor) > throttle_cmd 时，差动按 k 缩放，均值精确钳到指令

电机怠速地板（始终生效）：
    motor_i = max(motor_i, MC_MOTOR_IDLE)    # 只有 disarm 会回到 1000
```

### 3.4 行为示例（normalized，测试见 mixer_test.py）

| 场景 | 输入 | BF 混控输出 | 说明 |
|---|---|---|---|
| 无差动 | thr=0.5 | [0.5,0.5,0.5,0.5] | 不动 |
| airmode=1，低油门大差动 | thr=0.2, d=±0.9 | [1.0,0,1.0,0]（throttle→0.5） | 最小平移保权限 |
| airmode=0，同上 | thr=0.2, d=±0.9 | [0.7,0,0.7,0]（throttle→0.35） | 差动降权 0.7 |
| 守卫开启（thrust 优先） | 上例输出 | [1400,1055,1400,1055] | 均值=指令，低电机抬到怠速 |

## 4. 验证记录

| 项 | 结果 |
|---|---|
| 编译 | ✅ `scons --vehicle=Multicopter --airframe=1` 通过（text 869,764 B） |
| 参数进固件 | ✅ `MC_AIRMODE` / `MC_MOTOR_IDLE` 存在；`MC_SAFE_MOTOR_STOP_EN` 已不存在 |
| 混控/守卫性质测试 | ✅ `mixer_test.py` 10 项全过（BF 算法 5 项 + 守卫/怠速 5 项） |
| 台架复测 | ⬜ 待做：零油门电机停在怠速；打舵后均值 = 指令；disarm 停桨 |
| 实飞验证 | ⬜ 待做：低油门起降无未指令爬升；滚转振荡消失（需配合 P 降低） |

## 5. 变更日志

| 日期 | 内容 |
|---|---|
| 2026-12-08 | P0-1/P0-2 参数化兜底落地；分析报告归档 |
| 2026-12-09 | 修复 README 编码损坏 |
| 2026-12-09 | 移除油门停桨逻辑（停桨只由 disarm 决定）；新增 BF 式怠速 `MC_MOTOR_IDLE`；QuadX 混控改为 BF legacy airmode（`MC_AIRMODE`） |
| 2026-12-09 | 归档全部飞行日志（`logs/`，5 份，含 sha256/参数/发现）与分析脚本（`tools/`）；新增 mlog4 分析（D 限幅 ±0.5、D=0.003，10.18 Hz 极限环，89% 底部截断，pitch 尖峰待查） |
| 2026-12-09 | 将"限幅设计原则"并入分析报告 §4.1，并据此修订 §6 计划：P1 调参降为诊断，P2 拆分为 P2a D 结构（最高优先）→ P2b iterm relax → P2c 动态滤波 → P2d 限幅重定 |
| 2026-12-09 | 归档新固件日志 `mlog5_newfw_20261209.bin`（BF 混控 + 怠速）：怠速地板生效、0% 帧到 1000，但 83% 帧顶到 1055 怠速地板、D 仍饱和，10.44 Hz 极限环；附调参建议（D 归一化偏高 ~5 倍） |
| 2026-12-09 | 归档 `mlog6_highthr_20261209.bin`：D 0.001/0.0015 后低油门平稳、>~1310 µs 激发 7~8 Hz 极限环（无高频振动）；新增 **TPA**（`MC_TPA_RATE`/`MC_TPA_BREAKPOINT`，roll/pitch P/D 衰减），`tpa_test.py` 通过 |
| 2026-12-09 | 新增工作流 skill `.dsh/skills/fmt-acro-workflow/SKILL.md`（新功能/工作记录/计划/日志归档/git 规约）；TPA 同步写入报告 §4/§6 计划 |
| 2026-12-09 | 核实并记录 TPA 归属：PX4 有 TPA（`pid_attenuations`，roll/pitch）；ArduPilot 无 BF 式 TPA（用 `MOT_THST_EXPO` + 滤波 + 油门陷波） |
| 2026-12-09 | 归档 `mlog7_tpa_flight_20261209.bin`：TPA=0.8@1280 未生效（油门≤1320）、打杆激发后发散、守卫关闭导致零油门 airmode 推电机到 2000；确认 FMT 无原生推力线性化（无 `MOT_THST_EXPO`/`thrust_linear` 等） |
| 2026-12-09 | 归档三份 airmode-off 日志（mlog8/9/A）：守卫恢复后同款 roll 7.4 Hz 发散（RMS 0.1→3.7）；确认 TPA/airmode 非根因。**实现 P2a**：D 改测量值导数 + 60 Hz 双 PT1（手改 `Controller.c`），`dterm_test.py` 通过 |
| 2026-12-09 | 新增"文档结构"说明（§0）；修正报告 §6 编号重复；§4 第 4 行标注 P2a 已完成 |
| 2026-12-09 | **P2a 验证稳定**：归档 `mlogB/mlogC_p2a_20261209.bin`（安静段 RMS 0.09、机动有界、disarm 正常）；D=0.003/0.004 生效；下一步逐步加 P |
| 2026-12-09 | 新增长期项详细规划：报告 §6 **P3（P3-1~P3-7）**（日志总线→iterm relax→滤波→anti-gravity→RC smoothing→推力线性化→runaway），含实现位置/参数/验证判据与依赖顺序 |
| 2026-12-09 | **P2d 实现**：限幅收敛为单一 `MC_RATE_AUTH`（D=±AUTH、I=±0.4×AUTH 自动推导），移除 `MC_RATE_D_MIN/MAX`、`MC_RATE_I_MIN/MAX` 四个独立参数；`limits_test.py` 通过；默认值 0.5 保持原数值 |
| 2026-12-09 | 归档 `mlogD_p008_20261209.bin`：**P=0.08 发散**（RMS 0.10→3.86，5~7 Hz，打杆激发后不收敛）→ 稳定边界确认在 0.07~0.08；建议退回 0.07，改走"加 D / 提相位裕度"路线 |
| 2026-12-09 | 归档 `mlogE_stable_p007_20261209.bin`：P=0.07 + D=0.003/0.004（未升）、Stabilize、19 s 温和 full-stick 机动 → 稳定有界（RMS ≤1.39、0% 到 2000、差动 ≤127 µs），disarm 正常 |
| 2026-12-10 | 新增 A1~A7 算法详解文档（旧/新代码、BF/PX4/AP 对照、前后数据、反证）；记录 TPA 仅手动模式并推迟全模式 TPA 到 V1~V5 后 |
| 2026-12-10 | 开发计划新增 P2d-14：**D 单项限幅是 FMT 独有**（BF/PX4/AP 均无），待补总力矩钳位后评估去留；本轮不做 |
| 2026-12-10 | **实现 P2b + P3-4**：`MC_ITM_RELAX`（setpoint relax）+ 饱和冻结 I + `MC_AG_GAIN`（PT1 5 Hz 高通 ×(1−thr) 放大 I）；默认 relax/AG=0、windup=1；`iterm_test.py` 通过 |
| 2026-12-10 | 新增 `MC_ITM_WINDUP_EN`（默认 1）：可关闭饱和冻结，用于"旧固件行为"严格对照；固件 909,236 B |
| 2026-12-10 | 归档室外日志 `mlogF/G_outdoor_20261210.bin`：**5~8 Hz roll 自激**（回中 RMS 1.54~1.75、峰值 7.67，差动 287~315 µs）→ 确认是速率环边界问题被室外风激发；下一步 P 0.06 或 D 加大 |
| 2026-12-10 | 归档 `mlogH_p006_outdoor_20261210.bin`：**P=0.06 室外稳定**（38 s、RMS 0.41、峰值 1.81、无自激、差动 121 µs）→ 室外边界解决；下一步加 D 恢复响应 |
| 2026-12-10 | 归档 AG 基线 `mlogI/J`：P=0.06 + D=0.004/0.005，Position/Stabilize 均稳定；mlogJ 含 6 次油门阶跃（dh@+0.5s 0.05~0.93 m）→ 刷 P2b/AG 固件后同动作对照 |
| 2026-12-10 | 归档 `mlogK/L/M`：K/L（Position/混飞）稳定；**M 为撞击/翻滚**（低油门快速下降后触地，t=1236.4 姿态翻转、电机 2000）→ 非振荡问题，用户确认操作失误；三份仍是旧固件（无 P2b/AG 参数） |
| 2026-12-12 | 归档 `mlogO~R`（室内 AG=0.4 / 室外 AG=0.4 / relax=0.5+yaw / TPA）：yaw 修复验证通过（pk ≤0.14）；relax 0.5 无明显副作用；yaw 偏慢（rise 0.32~0.39 s、稳态 ~90°/s 上限）；TPA 高油门段无振荡；低油门快速下降有洗桨 8 Hz |
| 2026-12-12 | 归档 `mlogS_yaw_20261212.bin`：`MC_YAWRATE_LIM=2.0` 后 yaw rise63 仍 0.25~0.46 s（与 1.57 时 0.32~0.39 基本一致）→ 瓶颈是 yaw P/FF/外环，不是限速；下一步试 P 0.45 + FF 0.10 |
| 2026-12-12 | 归档 `mlogT_yaw_p045_20261212.bin`：yaw P 0.3→0.45 后 rise63 仍 0.28~0.44 s（中位 0.33，与 0.35 持平）→ P 单独加大无效；yaw 时电机差动仅 ~150~170 µs、0% 触底 → 下一步加 **FF 0.10~0.15** |
| 2026-12-12 | **yaw 迟滞根因定位**：不是速率环/FF，而是 `psi_rate_cmd = MC_YAW_P × heading_error`（`FMS.c:1417/6385`）；MC_YAW_P=2.5 时误差需 0.8 rad 才饱和，指令在打杆后 ~0.2 s 才爬升 → 改 **`MC_YAW_P` 3.5~4.5**（不改 FF） |
| 2026-12-12 | 归档 `mlogU_yaw_mp_20261212.bin`：`MC_YAW_P=4.0` 后 `psi_rate_cmd` 峰值 0.84~1.99（原 0.4~0.9），指令路径修复；但 rise63 仍 ~0.3 s → 剩余瓶颈在 yaw 速率环/机体权限，下一步 yaw P 0.45→0.7 |
| 2026-12-12 | 归档 `mlogV/W_yaw_p07`：yaw P 0.45→0.7 后出现 **13~14 Hz yaw 自激**（回中 gz RMS 0.45~0.47、峰值 2.68）→ yaw 速率环 P 过高；建议回 0.55（或 0.45），D 先不动 |
| 2026-12-12 | **新增 P3-10 Acro 速率参数**：`MC_ACRO_RATE_PQ/R`（默认 180°/90°/s）替代硬编码 π、π/2，只影响 Acro 分支；构建 909,684 B；yaw P=0.55 已验证无 13~14 Hz 自激 |
| 2026-12-12 | 归档 `mlogX_acro_oldfw`（老固件 Acro 参考）：小杆量（≤0.63）稳定，无 5~8/13~14 Hz、无饱和；未覆盖满杆 180°/s 与零油门 airmode；单采样 gx 3.5 尖峰判断为拨动/碰撞 |
| 2026-12-12 | 归档 `mlogY/Z/AA`（Acro 4.5/2.5 新固件）：全杆滚转 270~345°/s 可跟（phi 过 360°），但 **pitch 满杆过冲 2×（500°/s vs 指令 258°/s）**；Y/Z 各一次撞击、AA 为 Stabilize 翻滚坠机 → 下一飞提高高度、柔和进入，先检查桨/电机 |
| 2026-12-12 | 用户确认 `mlogY/Z/AA` 均为**操作坠机**（非固件）；Acro 滚转跟踪正常。**洗桨明显**（低油门快速下降 8 Hz）：对策=下降率≤3 m/s + 带油门下降；参数可试 D 加大 + AUTH 0.6；可选把守卫限定在 Stabilize/Altitude（Acro 放开） |
| 2026-12-12 | **守卫在 Acro 放开**（`ctrl_mode==2` 直接返回）：Acro 交给 airmode，恢复低油门权限（洗桨恢复、零油门翻滚）；Manual/Stabilize 仍保留守卫；`guard_test.py` 加 Acro 跳过用例；构建 909,684 B |
| 2026-12-10 | 开发计划新增 **P3-8 ESC 蜂鸣（DShot beep）通道**：aux 开关触发、仅 disarmed、`MC_ESC_BEEP_EN/CH/HZ`；依赖 `drv_act.c` 未提交改动先合并（报告 §6 P3-8） |
| 2026-12-10 | **修复 AG yaw 误作用**：mlogN 实测 AG=0.5 抽油门时 yaw −0.37 rad/s（基线 −0.09~−0.11，表现为左摇头）；AG 改为只作用 roll/pitch（`axis != 2`），`iterm_test.py` 覆盖；固件 909,252 B |

## 6. 关键决策

1. **停桨只由 arm 通道（disarm）决定**：删除了"油门到底强制停桨"分支，改为 `MC_MOTOR_IDLE`
   怠速地板；油门 0% 时电机保持 1055 µs 旋转（BF 语义），只有 disarm 回到 1000。
2. **用 param 而非编译开关**：可在线调整/保存；不需要改模型结构体（`MC_MOTOR_IDLE` 链接到固件静态变量）。
3. **手改生成代码**：`Controller.c` 的 QuadX 块已按 BF legacy airmode 重写；Simulink 模型需同步修改后重新生成。
4. **守卫与 airmode 的关系**：`MC_SAFE_COL_LIMIT_EN=1`（默认）时推力优先，airmode 的集体平移被钳回指令；
   调好速率环后设 0，即得到完整 BF 式 airmode（权限优先、平移幅度最小）。
5. **runaway 自动 disarm 暂缓**：FMS 无固件层 disarm API；且"角速率 > 阈值"在 acro 下会误触发。

## 7. 参考

- 分析报告：[FMT_vs_Betaflight_acro_report.md](FMT_vs_Betaflight_acro_report.md)（§4.1 限幅设计原则，§6 实施计划）
- 飞行日志归档：[logs/README.md](logs/README.md)（原始 bin + sha256 + 参数 + 发现）
- 分析脚本：[tools/](tools/)（`dump_mlog.py`、`mlog_generic.py`、`osc_analyze.py`）
- 事故日志解析：`analysis/mlog2_out/`（`mlog1 (1).bin`）、`analysis/mlog3_out/`、`analysis/mlog10_out/`、`analysis/mlog4_out/`
- 验证脚本：`mixer_test.py`、`guard_test.py`、`tpa_test.py`
- Betaflight 对照源码：`G:\fmt\betaflight`（commit `e0609b0`）
