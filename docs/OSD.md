# OSD 配置（DJI O4 Canvas / MSP DisplayPort）

本仓库的 OSD 走 **MSP DisplayPort**：飞控通过一个 UART 把 OSD 画面推给天空端
（DJI O4 的 canvas 模式，或兼容 MSP DisplayPort 的 VTX/眼镜）。

代码位置：

| 文件 | 作用 |
|---|---|
| `src/module/config/osd_config.c` | 解析 `sysconfig.toml` 的 `[osd]` 表 |
| `src/module/osd_msp/osd_msp.c` | 打开串口、刷新线程、`osd` 调试命令 |
| `src/module/osd_msp/osd_items.c` | 元素布局与内容更新（默认 `k_layout[]`） |

## 1. 硬件连接

| 飞控 | 天空端 |
|---|---|
| `serialX` TX | 天空端 RX |
| GND | GND |

- 波特率固定 **115200**（DJI canvas 文档值；其它值可能锁不上）；
- 只需要 TX（单向）；RX 用于接收 MSP 请求（`osd rxlog` 可看）。

## 2. 配置位置

`sysconfig.toml`（飞控文件系统里的 `/sys/sysconfig.toml`，随固件镜像或 SD 卡提供），
在文件里加 `[osd]` 表；改完重启生效。

`target/sieon/s1/config/sysconfig.toml` 是打包进镜像的默认配置，可作模板。

## 3. 最小配置

```toml
[osd]
    enable = true
    device = "serial3"      # 必须是已在 toml 里声明的串口设备
    baudrate = 115200
    refresh-hz = 12
    rows = 20
    cols = 53
    heartbeat-ms = 500
    hud = true
    legacy = false          # false = DJI O4 canvas；true = 老式 MSP DisplayPort
    clear-interval-s = 0
    dma-tx = true
    frame-gap-us = 0
    debug = false
```

`device` 对应的串口要先在 toml 里创建（与其它串口一样），例如：

```toml
[[serial]]
    name = "serial3"
    baudrate = 115200
```

> 注意：如果 `[osd]` 的 device 不存在，OSD 只会打印错误并保持关闭，
> **不会**导致系统重新初始化（`osd_config.c` 有意不向上返回运行时错误）。

## 4. 参数说明

| 键 | 类型 | 默认 | 含义 |
|---|---|---|---|
| `enable` | bool | true | OSD 总开关 |
| `device` | string | "serial4" | 输出串口设备名 |
| `baudrate` | int | 115200 | 串口波特率（建议固定 115200） |
| `refresh-hz` | int | 10 | 刷新率（1~30，0 → 10） |
| `rows` / `cols` | int | 20 / 53 | 画布尺寸（上限 20×53） |
| `heartbeat-ms` | int | 500 | 心跳间隔 |
| `hud` | bool | true | 是否绘制 HUD |
| `legacy` | bool | false | true = 老式 MSP DP；false = DJI canvas |
| `clear-interval-s` | int | 0 | 周期性清屏（0 = 不清） |
| `clear-each-frame` | bool | true | 每帧前清空画布 |
| `frame-gap-us` | int | 0 | 帧间额外间隔（µs） |
| `dma-tx` | bool | false | 串口 DMA 发送（降低 CPU 占用） |
| `test-pattern` | bool | false | 上电画测试图案（排查链路） |
| `debug` | bool | false | 打印解析/运行日志 |

## 5. 自定义元素位置（可选）

不写 `[osd.elements]` 时用默认布局；写了就按表覆盖：

```toml
#[osd.elements]
#    arm      = { enable = true,  row = 0, col = 0 }
#    mode     = { enable = true,  row = 0, col = 12 }
#    battery  = { enable = true,  row = 0, col = 40 }
#    alt      = { enable = true,  row = 1, col = 0 }
#    speed    = { enable = true,  row = 2, col = 0 }
#    vspeed   = { enable = true,  row = 3, col = 0 }
#    gps      = { enable = true,  row = 4, col = 0 }
#    home     = { enable = true,  row = 5, col = 0 }
#    throttle = { enable = true,  row = 18, col = 0 }
#    warning  = { enable = true,  row = 19, col = 16 }
#    timer    = { enable = true,  row = 19, col = 40 }
```

- 元素名：`arm / mode / battery / alt / speed / vspeed / gps / home / throttle / warning / timer`；
- `row`/`col` 从 0 开始；超出行/列范围或文字放不下的元素会被**自动禁用**；
- 只写 `{ enable = false }` 即可关掉某个元素。

默认布局（`osd_items.c` 的 `k_layout[]`）：

| 元素 | row | col | 宽度 |
|---|---|---|---|
| arm | 0 | 0 | 6 |
| mode | 0 | 12 | 5 |
| battery | 0 | 40 | 13 |
| alt | 1 | 0 | 11 |
| speed | 2 | 0 | 12 |
| vspeed | 3 | 0 | 9 |
| gps | 4 | 0 | 10 |
| home | 5 | 0 | 14 |
| throttle | 18 | 0 | 8 |
| warning | 19 | 16 | 20 |
| timer | 19 | 40 | 10 |

## 6. 验证与排错

飞控 shell（Finsh/msh）里：

```
osd stat              # 设备/波特率/尺寸/刷新率/HUD/暂停状态 + tx 统计
osd text 1 0 "TEST"   # 在 (row=1,col=0) 直接写字符串
osd rxlog             # 打印天空端发来的 MSP 请求
osd rxstat            # 收到多少字节/请求、CRC 错误
osd point 2 5 "X"     # 叠加点（最多若干个，pointoff 清除）
osd pause / osd resume（若有）
```

常见问题：

| 现象 | 排查 |
|---|---|
| 眼镜里没有 OSD | `osd stat` 看 `tx frames` 是否增长；检查 TX→RX、共地、波特率 115200 |
| OSD 不显示但串口有数据 | 天空端/眼镜没切到 canvas/MSP DisplayPort 模式 |
| 元素位置错乱 | `rows/cols` 与眼镜画布不一致（DJI 20×53） |
| 开机日志 `[OSD] disabled by config` | `[osd] enable = false` 或 `[osd]` 表解析失败 |
| 想先确认链路 | `test-pattern = true` 或 `osd text` 手动写一行 |

## 7. 参考

- DJI O4 canvas / MSP DisplayPort 的 115200、20×53 约定；
- 本仓库 `src/module/osd_msp/displayport.h`（`OSD_DP_ROWS_MAX/COLS_MAX`、属性位）。
