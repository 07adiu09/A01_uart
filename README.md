# 电控中期考核（任务 1 / 2 / 5）

负责人：谢伟浩

本仓库提交任务 1、任务 2；任务 5 的代码在 F401 工程 Robomini 的 `ps2` 分支。

| 任务 | 内容 | 代码位置 |
|---|---|---|
| 任务 1 | 遥控对频与协议解包 | 本仓库 `Core/Src/main.c`：`PS2_ReadData()`、`RC_MapRaw()` |
| 任务 2 | 电脑串口通信 | 本仓库 `Core/Src/main.c`：`fputc()`、USART1 115200 8N1 |
| 任务 5 | 远程控制动力设备 | https://github.com/07adiu09/Robomini `ps2` 分支 `Core/Src/app.c`：`ps2_read()`、`ps2_apply()`、`ps2_poll()` |

完整说明见 [doc/技术文档.md](doc/技术文档.md)。

## 任务 1：PS2 遥控对频与协议解包

PS2 接收器接 PB12~PB15，软件模拟 SPI 每 20ms 读 9 字节。有效帧判断：首字节 `0xFF`、ID 不为 `FF/00`。有效帧里把摇杆字节换算成四个通道的值，范围 0~255，松手回中在 127/128 附近。

## 任务 2：电脑串口通信

USART1 配置 115200、8N1，`printf` 重定向到 USART1。上电打印：

```text
=== BOOT OK ===
SYSCLK = 72000000 Hz
```

## 任务 5：远程控制动力设备

在队友的 F401 工程 Robomini 上新建 `ps2` 分支，加入 PS2 输入层，原串口命令保留，PS2 默认关闭，发 `PS2 ON` 后启用。启用后推右摇杆控制总线舵机 000 和 001。

- 死区 ±10，最大角度 ±45°，步进 1.5°，两轴同步指令 T=800ms
- 连续 300ms 无有效帧打印 `[PS2] LOST, hold position`，停止发送新指令（F401 上尚未实测）

日志示例：

```text
PS2 input ON (right stick: RX=axis000, RY=axis001)
[PS2] RX=128 RY=127 -> deg 0 / 0
[PS2] RX=173 RY=255 -> deg 16 / -45
TX {#000P1618T0800!#001P1167T0800!}
```

## 目录

```text
Core/Src/main.c       任务 1、2 代码
Core/Inc/             头文件
MDK-ARM/              Keil5 工程（A01_uart.uvprojx，工程文件名沿用建工程时的命名）
doc/技术文档.md        任务 1 / 2 / 5 说明
doc/任务5_F401_*.png   任务 5 串口日志与 HELP 截图
```

演示视频单独发给队长，不在仓库中。
