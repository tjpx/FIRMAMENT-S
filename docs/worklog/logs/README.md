# 飞行日志归档

本目录保存用户提供的全部 mlog 原始文件（按日期/参数命名），用于复现分析与参数迭代对比。
分析脚本见 `../tools/`，参数与代码位置见 `../README.md` 与分析报告。

## 1. 日志清单

| 文件 | sha256 | 大小 | 日期 | 固件/参数 | 飞行概况 | 关键发现 |
|---|---|---|---|---|---|---|
| `mlog1_crash_20261208.bin` | `1fffbd76…` | 1,029,422 B | 2026-12-08 | 默认参数 P=0.15/I=0.15/D=0.005，P0 守卫版 | 地面解锁后 1.2 s | corr=+0.2 顶格、±15 rad/s 发散、pitch/altitude 异常，1.2 s 内 disarm；守卫把均值钳到指令 |
| `mlog3_p010_20261209.bin` | `5b5eba54…` | 68,832 B | 2026-12-09 | P=0.10/I=0.06/D=0.005，限幅 ±0.2 | 2.2 s 低空（h≈1 m） | ±9.7 rad/s @ **5.8 Hz** 有界极限环；守卫生效（均值=指令 ±1 µs） |
| `mlog10_p007_20261209.bin` | `0d9327a3…` | 133,276 B | 2026-12-09 | P=0.07/I=0.04/D=0.007(roll)/0.005(pitch)，限幅 ±0.2，**旧固件**（参数含 `MC_SAFE_MOTOR_STOP_EN`，无 `MC_AIRMODE`/`MC_MOTOR_IDLE`） | 4.7 s 悬停 0.8~1.2 m，油门 1192~1302 µs | ±3.7 rad/s @ **8.7 Hz**；P 未饱和（阈值 14.3 rad/s）、**D 饱和约 7 倍**（线性区 28.6 rad/s² vs 导数 202 rad/s²） |
| `mlog4_d003_20261209.bin` | `d4fafd7d…` | 157,972 B | 2026-12-09 | P=0.07/I=0.04/D=0.003(roll)/0.005(pitch)，**限幅 ±0.5**（`--` 语法生效），旧固件 | 5.7 s 悬停 3.0~3.7 m，油门 1233~1310 µs | ±2~3 rad/s @ **10.18 Hz**；**89% 控制帧有电机到 1000 µs（底部截断）**；t≈235.5 s 出现 +9.7 rad/s pitch 尖峰后 disarm（疑似撞击/失步，需排查） |
| `mlog1_old_20261109.bin` | `14a3b5fd…` | 191,870 B | 2026-11-09 | P=0.10/I=0.15/D=0.002，无守卫旧固件 | 7.3 s 空中飞行 | 首次事故：corr=+0.2 顶格、20% 油门被抬到 40%、收杆到底仍有 ~21% 推力、翻滚后 disarm |

> 注：`mlog10` / `mlog4` 这两份日志来自 **5cad532f 之前的固件**（参数表里还有 `MC_SAFE_MOTOR_STOP_EN`，
> 没有 `MC_AIRMODE` / `MC_MOTOR_IDLE`）。刷最新固件（BF 式混控 + 怠速地板）后需要重新采一组对比日志。

## 2. 趋势（按参数迭代）

| 日志 | P | D(roll) | D 限幅 | 振荡 | 备注 |
|---|---|---|---|---|---|
| mlog1_crash | 0.15 | 0.005 | ±0.2 | ±15 rad/s 发散 | 地面解锁 1.2 s 冲天 |
| mlog3 | 0.10 | 0.005 | ±0.2 | ±9.7 @5.8 Hz | 有界 |
| mlog10 | 0.07 | 0.007 | ±0.2 | ±3.7 @8.7 Hz | D 饱和 7x |
| mlog4 | 0.07 | 0.003 | ±0.5 | ±2~3 @10.18 Hz | 底部截断 89% |

结论：降 P 与放宽 D 限幅都在缩小振幅，但极限环没有消失；频率随参数变化说明是**非线性极限环**
（D 饱和 / 电机底部截断），不是固定机械共振。下一步需要解决两个非线性源：
D 项结构（模型侧改纯陀螺导数）与低油门底部截断（BF 式 airmode/怠速）。

## 3. 复现方法

```bash
# 1) 解析成 CSV（需要仓库 utils/python_mlog_parser）
python docs/worklog/tools/dump_mlog.py <log.bin> <out_dir>

# 2) 参数 / 时间线 / 电机 vs 油门
python docs/worklog/tools/mlog_generic.py <log.bin> <out_dir>

# 3) 振荡频率与包络（时间窗单位：秒）
python docs/worklog/tools/osc_analyze.py <out_dir> 230 235.6
```

## 4. 采集建议

- 当前 `Control_Out` 只有 10 Hz，无法直接看到 D/corr/scale；建议后续加 `Control` 总线
  （`rate_cmd / rate_est / torque / corr / scale`），并把 `Control_Out` 提到 ≥100 Hz（P1.5 日志增强）。
- 每次变参数只改一项，并在日志描述里记录（`mlog -m "desc"`）。
- 飞行高度建议 ≥2 m，避免地面效应；低油门悬停测试时注意底部截断（见 mlog4 发现）。

## 5. 完整 sha256

```
mlog1_crash_20261208.bin  1fffbd763c7ca26e1a77a8215e9df95a44f83729af8ac59dc642c246e84c43bc
mlog3_p010_20261209.bin   5b5eba54c075f2accbf8a7c89f94965174689f1a756ef6f0f7a876129f7e8df5
mlog10_p007_20261209.bin  0d9327a381f86cce552d187bde6fdfab38520e21cf2c8068186e911703dc4917
mlog4_d003_20261209.bin   d4fafd7dec907a46d56d8c4c05fec5d194d91409ea6c759dd519b261865c3cd8
mlog1_old_20261109.bin    14a3b5fdc62ae9efb61a7100b16649b717163247c81692c3456d41094b887a9c
```
