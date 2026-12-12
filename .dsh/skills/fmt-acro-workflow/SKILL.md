---
name: fmt-acro-workflow
description: 'Use when changing the FMT acro control loop in G:\fmt\FMT-Firmware (rate PID, mixer/airmode, throttle guard, motor idle, TPA, params) or when recording a flight log, updating the work plan/status, and committing to git. Covers the feature workflow, work-record and plan updates, log archiving with sha256 and findings, and the git conventions of this project.'
---

# FMT acro 调参工作流

项目根目录 `G:\fmt\FMT-Firmware`，目标机 `target/sieon/s1`（STM32H7，AIRFRAME=1 QuadX）。

## 0. 目录与职责

| 路径 | 作用 |
|---|---|
| `docs/worklog/README.md` | 工作记录：状态总表、参数表、设计、验证、决定、变更日志 |
| `docs/worklog/FMT_vs_Betaflight_acro_report.md` | 对比分析 + 设计原则（§4.1）+ 修复计划（§6） |
| `docs/worklog/A1-A7_algorithms.md` | 已解决问题算法详解（A1~A9，含 BF/PX4/AP 对照与前后数据） |
| `docs/worklog/logs/` | 原始飞行日志 + `README.md`（sha256/参数/飞行概况/发现） |
| `docs/worklog/tools/` | 日志脚本：`dump_mlog.py`、`mlog_generic.py`、`osc_analyze.py` |
| `docs/worklog/*_test.py` | 性质测试：`mixer_test.py`、`guard_test.py`、`tpa_test.py` |
| `analysis/` | 临时产物（不提交 git） |
| `src/model/control/mc_controller/control_interface.c` | 参数表、守卫函数、日志总线 |
| `src/model/control/mc_controller/lib/Controller.c` | Simulink 生成代码（手改处有 `PATCH (hand-edit)` 注释） |
| `src/model/control/mc_controller/lib/Controller_types.h` | `CONTROL_PARAM` 结构体 |
| `src/model/fms/mc_fms/fms_interface.c` | FMS 参数（`MC_LAND_LOCK_THRO` 等） |

## 1. 新功能 / 控制改动流程

1. **先写计划**：在报告 §6 找到对应条目（P0 / P2a / P2b / P2c / P2d），在 worklog 状态表加一行（状态 🟡 进行中）。
2. **实现**：
   - 优先做成运行时参数（`param set` 可调），不要编译开关；
   - 新参数：`control_interface.c` 的 `__param_list` 加条目 + `init_parameter()` 里 `param_link_variable` 链接；
   - 需要进生成代码 `CONTROL_PARAM` 时：`Controller_types.h` 加字段，`Controller.c` 的初始化列表**按位置顺序**追加值；
   - 手改生成代码必须写 `PATCH (hand-edit)` 注释（说明 BF 语义 + 回滚/同步到 Simulink 的提示）；
   - mixer 类改动只改 `#elif AIRFRAME == 1`（QuadX）分支，其他机型不动。
3. **构建**：`cd target/sieon/s1; scons --vehicle=Multicopter --airframe=1`（期望 exit 0，清掉 warning）。
4. **验证**：
   - 固件字符串检查：新参数名出现在 `build/fmt_sieon-s1.bin`；
   - 全部性质测试：`mixer_test.py`、`guard_test.py`、`tpa_test.py`、`dterm_test.py`、`limits_test.py`、`iterm_test.py`；
   - 改了控制数学的，先写/补对应 `*_test.py` 再提交。
5. **提交 + 更新文档**：见 §4；然后更新 worklog 状态表/参数表/变更日志、报告 §6、必要时 §4 对比表。
6. **提醒用户**：手改的生成代码要同步到 Simulink 模型 `G:\fmt\FMT-Model`，否则下次生成会覆盖。

## 2. 飞行日志记录流程

1. 用户给附件路径 → 复制到 `docs/worklog/logs/`，命名 `mlogN_<tag>_<yyyymmdd>.bin`
   （tag 用参数/现象：crash / p010 / p007 / highthr / newfw）。
2. 计算 sha256 + 大小（`Get-FileHash` 或 Python），核对与附件一致。
3. 解析：`python docs/worklog/tools/dump_mlog.py <bin> analysis/mlogN_out`，再用
   `mlog_generic.py`（参数/时间线/电机）、`osc_analyze.py <out> <t0> <t1>`（频率/包络）。
4. 更新 `docs/worklog/logs/README.md`：清单行（文件/sha/size/日期/参数/飞行概况/关键发现）、趋势表、完整 sha256 段。
5. 更新 worklog 状态表（P1 调参行）与变更日志。
6. 提交：日志二进制被 `.gitignore` 忽略，用 `git add -f <log>`。

## 3. 参数约定

- **负值必须加 `--`**：`param set CONTROL MC_RATE_D_MIN -- -0.5`
  （liboptparse 把 `-0.5` 当选项，否则报 `invalid option -- '0'`）。
- 参数运行时生效；`param save` 写入 `/sys/param.xml`；旧 param.xml 缺新参数时自动用默认值。
- 基线（以 worklog 状态表为准，2026-12-12）：P=0.06 / I=0.04 / D=0.004(roll) / 0.005(pitch)，
  `MC_RATE_AUTH=0.5`、`MC_AIRMODE=1`、`MC_MOTOR_IDLE=1055`、`MC_TPA_RATE=0.8`、
  `MC_TPA_BREAKPOINT=1280`、`MC_HOVER_THRO=0.25`、`MC_SAFE_COL_LIMIT_EN=1`；
  `MC_ITM_WINDUP_EN=1`、`MC_ITM_RELAX=0.5`（在测）、`MC_AG_GAIN=0.4`（在测）。

## 4. Git 版本管理约定

- 只提交本次相关文件；用户自有改动（如 `target/sieon/s1/drivers/drv_act.c`）保持未暂存，除非明确要求。
- 不提交 `analysis/`、`.vs/`、`sysconfig.toml`；日志用 `git add -f`。
- 提交信息：`area: summary`（如 `control:` / `docs:`），正文写动机、实现要点、测试证据、参数默认值。
- 提交信息含特殊字符时写临时文件用 `git commit -F`，避免 PowerShell 引号解析问题。
- 中文文档：**UTF-8 with BOM**；用 write/edit 工具写，**不要**用 PowerShell 文本管道 roundtrip
  （会损坏 UTF-8）；提交后用 Python strict 解码自检。
- 提交后 `git log -1 --stat` 核对；不 push，除非用户要求。

## 5. 安全红线

- 未经用户明确允许不改源码；允许时也只改相关文件。
- **限幅只作诊断，不作为解**（报告 §4.1）；根治顺序：P2a（D 结构）→ P2b（iterm relax）→ P2c（TPA/滤波）→ P2d（限幅重定）。
- 守卫/怠速/TPA 默认保持安全：`MC_SAFE_COL_LIMIT_EN=1`、`MC_MOTOR_IDLE=1055`、TPA 0.8@1280。
- 刷固件后先台架验证：disarm 停桨、零油门怠速、打舵均值=指令，再实飞。

## 6. 完成定义（DoD）——每次必须执行，不等用户提醒

**触发**：用户发来 `*.bin` / 说"新日志" / 贴参数 → 先按 §2 归档，再分析；分析结论写入文档。

### 6.1 每份飞行日志（缺一不可）

- [ ] 复制到 `docs/worklog/logs/`，命名 `mlogN_<tag>_<yyyymmdd>.bin`
- [ ] sha256 + 大小（用 `Get-FileHash`，与附件核对）
- [ ] `logs/README.md`：清单行 + 趋势表 + **完整 sha256 段**
- [ ] `README.md` 变更日志一条（结论一句话）
- [ ] 状态表/参数表（若涉及）
- [ ] `git add -f <log>` + 提交（提交信息写关键发现）

### 6.2 每次代码改动

- [ ] 计划条目（报告 §6 + worklog 状态表）
- [ ] 参数化 + `PATCH (hand-edit)` 注释
- [ ] 构建通过（exit 0，无 warning）
- [ ] 全部 `*_test.py` 通过 + 新增测试
- [ ] 文档：状态表、参数表、报告 §6、`A1-A7_algorithms.md`（若算法变化）
- [ ] 提交（`control:` 前缀，正文含动机/测试/默认值）

### 6.3 每次计划变化

- [ ] 报告 §6（P2/P3 条目）
- [ ] worklog §2.3 路线图 / §2.6 待办
- [ ] 变更日志
- [ ] 提交（`docs:` 前缀）

### 6.4 收尾

- [ ] `git status` 干净（除用户自有改动）
- [ ] 最终回答里给出提交哈希
- [ ] 漏了任何一项 → 立即补，不要等用户指出
