# FMT acro 控制环工作管�?
> 本文件是工作内容的管理入口：目标、范围、进度、设计决策、验证记录、变更日志�?> 分析报告见同目录 [FMT_vs_Betaflight_acro_report.md](FMT_vs_Betaflight_acro_report.md)�?
## 1. 目标与范�?
**目标**：在不修�?Simulink 模型（`G:\fmt\FMT-Model`）的前提下，用固件层 P0 兜底消除"低油门冲�?的直接原�?（混控集体油门偏移），并按证据链推进后续修复�?
**范围**�?- 只改 `src/model/control/mc_controller/control_interface.c`（胶水层：参数表 + 守卫函数 + 调用点）
- 不动 `Controller.c` / `FMS.c` 生成代码，不动模型工�?- 保护只对**手动姿态模�?*（`ctrl_mode <= 3`：Manual/Stabilize/Acro）且**已解锁活�?*（`status == 3`）生�?
**非目�?*（需要模型侧，见分析报告 §6 P0.5）：
airmode 语义重做（`MC_AIRMODE` 门控）、D 项改纯陀螺导数、动态低�?陷波/RPM 滤波、anti-gravity�?iterm relax、TPA、RC smoothing/expo 曲线�?
## 2. 状态总表

| # | 工作�?| 状�?| 说明 |
|---|---|---|---|
| 0 | 对比分析 + 事故分析 | �?完成 | [FMT_vs_Betaflight_acro_report.md](FMT_vs_Betaflight_acro_report.md) |
| 1 | **P0-1 手动模式集体推力钳制** | �?已实现（参数化） | `MC_SAFE_COL_LIMIT_EN`，默�?1 |
| 2 | **P0-2 油门到底强制停桨** | �?已实现（参数化） | `MC_SAFE_MOTOR_STOP_EN`，默�?1 |
| 3 | P0-3 runaway 自动 disarm | �?暂缓 | FMS 无固件侧 disarm 接口；速率阈值易误触发（acro 翻滚 20~40 rad/s）；需 BF 组合条件 + 台架验证 |
| 4 | P0-4 status=2 怠�?1150 µs 参数�?| �?模型�?| 生成代码 `Controller.c:2430`，需�?Simulink |
| 5 | P1 调参（P/I/D 与限幅） | �?待做 | 建议 P 0.15�?.06~0.08、I�?.03~0.05、限�?±0.1；台架扫�?|
| 6 | P1.5 日志增强 | �?待做 | Control 总线�?`rate_cmd/rate_est/torque/corr/scale`，Control_Out 提高日志�?|
| 7 | P2 模型侧根�?| �?待做 | airmode 语义、D 对象、动态滤�?陷波、iterm relax �?|

## 3. P0 设计（已实现�?
### 3.1 参数（CONTROL 组，追加在参数表末尾�?
| 参数 | 类型 | 默认 | 含义 |
|---|---|---|---|
| `MC_SAFE_COL_LIMIT_EN` | uint8 | 1 | 手动模式集体推力 �?油门指令（钳制） |
| `MC_SAFE_MOTOR_STOP_EN` | uint8 | 1 | 油门杆到底（�?005 µs）→ 4 �?1000 µs 停桨 |

- 参数按名字管理（`param_get_by_full_name`），追加不影响已有参数索引；
- 运行时生效：`param set CONTROL MC_SAFE_COL_LIMIT_EN 0` / `param load` 都会同步到守卫变�?  （`param_set_val` 同步 linked var，`param_link_variable` 关联时即拷值）�?- 固件中已确认参数名可见（strings 检查通过）�?
### 3.2 逻辑（`control_interface.c` �?`manual_throttle_guard()`�?
```
�?Controller_step() 之后、mcn_publish() 之前执行�?
if ctrl_mode > 3 �?status != 3        -> 跳过（高�?位置模式与未解锁不干预）
thr_cmd = clamp(FMS_Out.throttle_cmd, 1000, 2000)

if MC_SAFE_MOTOR_STOP_EN && thr_cmd <= 1005:
    4 路电�?= 1000us，返�?                     # 油门到底硬停�?
if !MC_SAFE_COL_LIMIT_EN: 返回

mean = mean(motor[0..3])
if mean <= thr_cmd: 返回                          # 低于指令是安全方向，不动

k = min(1, (2000 - thr_cmd)/up, (thr_cmd - 1000)/dn)
motor[i] = thr_cmd + (m[i] - mean) * k           # 均值精�?= 指令，差动等比缩�?```

### 3.3 事故数据行为示例

| 场景 | 输入 | 输出 | 均�?|
|---|---|---|---|
| 事故瞬间（t=40.00�?| `[1881,1100,1181,1398]`，thr=1190 | `[1512,1000,1053,1195]` | 1190（未加守�?1390�?|
| 油门到底 | `[1099,1406,1000,1363]`，thr=1000 | `[1000,1000,1000,1000]` | 1000 |
| 均值低于指�?| `[1100,1150,1120,1180]`，thr=1300 | 不变 | 1137.5 |

## 4. 验证记录

| �?| 结果 |
|---|---|
| 编译 | �?`scons --vehicle=Multicopter --airframe=1` 通过（text 870,428 B�?|
| 参数进固�?| �?`MC_SAFE_COL_LIMIT_EN` / `MC_SAFE_MOTOR_STOP_EN` 字符串存�?|
| 守卫数学性质 | �?`guard_test.py` 8 项全过（钳制/停桨/不干�?模式跳过/极端值） |
| 台架复测 | �?待做：油门到底停桨；满杆打舵 1 s 不触�?corr；均�?= 指令（�? µs�?|
| 实飞验证 | �?待做：低油门 10~20% 悬停/降落无未指令爬升 |

## 5. 变更日志

| 日期 | 内容 |
|---|---|
| 2026-12-08 | P0-1/P0-2 参数化兜底落地（本次提交）；分析报告归档到本目录 |

## 6. 关键决策

1. **�?param 而非编译开�?*：可在线调整/保存、可复用；且不需要链接到生成代码�?`CONTROL_PARAM` 结构体�?2. **runaway 自动 disarm 暂缓**：FMS 无固件层 disarm API；且"角速率 > 阈�?�?acro 下会误触发，
   BF 的判据（motor mix range + pidSum 饱和 + setpoint 低）需要更多状态量，留待模型侧或单独设计�?3. **status=2 怠速（1150 µs）不�?*：位于生成代码，需模型改参数�?4. **保护只覆盖手动模�?*：altctl/posctl 的油门由垂直速度环生成，不能简单钳到杆量�?
## 7. 参�?
- 分析报告：[FMT_vs_Betaflight_acro_report.md](FMT_vs_Betaflight_acro_report.md)
- 事故日志解析：`.analysis/mlog2_out/`（新日志 `mlog1 (1).bin`）、`.analysis/incident_report.md`（旧日志�?- 验证脚本：`guard_test.py`
- Betaflight 对照源码：`G:\fmt\betaflight`（commit `e0609b0`�?