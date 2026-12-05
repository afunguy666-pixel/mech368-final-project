# RevD 黑线触发直行 5 秒

用 Arduino IDE 打开同目录的 `RevD_IR_5s.ino`，只烧录到车上的 Nano 33 BLE Sense Rev2。选择 Arduino Mbed OS Nano Boards 的 Arduino Nano 33 BLE。此草图自带所需源文件；无需遥控器、蓝牙、J6 避障模块或额外的 Arduino 库。

**上电时先让车轮离地，四个探头对着白底。** 把黑线放到 S1、S2、S3 或 S4 中任意一个下面，首个检测到黑色的采样帧就会启动（每 20 ms 采样一次）。多路同时见黑也会启动，包括四路全黑和不相邻的两路。只有四路都没有超过各自阈值（`0000`）才会继续等待。上电或复位时探头已经对着黑线，也会触发。

| 接线 | 用途 | 判黑条件 |
|---|---|---|
| J5-1 / J5-2 | 3.3 V / GND | — |
| J5-4 (Y0) | S1 最左 | ADC > 3822 |
| J5-5 (Y1) | S2 内左 | ADC > 3930 |
| J5-7 (Y3) | S3 内右 | ADC > 3941 |
| J5-8 (Y4) | S4 最右 | ADC > 3872 |

[四路标定表](../ir_thresholds.csv) · [实车接线和运行逻辑](../IR_SYSTEM.zh-CN.md)

J5-6 不用。A0–A2 选择 4051 通道，A3 读 12 位 ADC。每路等 100 µs、丢掉第一次转换，再取十次均值。发射管直接接地，D11 保持低。阈值在 `line_reading.h` 中。

两轮目标都是向前 1.5 rad/s。D10 在启动时置位，从使能时起计 5000 ms 后拉低，目标归零。启动后移走黑线不会重置计时或改变方向，**本次测试没有沿线转向、直角识别和赛道终点判断**。蓝灯表示正在运行。跑完、按下 SW2 或保护触发后都保持停车；把车放回白底，再按 Nano 的 RESET 重测。车轮可能因惯性在断电后滑行。

## 查看四个探头的实时数据

用 USB 连接车上的 Nano，选中它的端口，打开 Arduino IDE 的**串口监视器**，设为 **115200**。默认每 200 ms 显示一次。车辆等待、行驶和停车后都能看；断开 USB 仍可照常运行。发送 `s` 暂停或恢复显示，不影响电机或采样。

```text
IR RUN S1=1650 S2=4021 S3=1740 S4=1680 B=0100 T=0100 mm=-10
```

这行示例中，S2 读数 4021 超过阈值 3930。四位数字从左到右对应 S1–S4。`B` 是当前判黑结果，`T` 保留启动瞬间的判黑结果。`mm` 是黑线相对中心的位置，`--` 表示无法确定。`WAIT`、`RUN`、`STOP` 分别表示等待、行驶和停车。

**只看读数、暂时不想让车动**：先让四个探头对着白底，发送 `x`（或按 SW2），确认看到 `IR STOP`，再把黑线移到各探头下。传感器会继续更新，电机保持禁用，直到按 RESET。

此独立测试不读取 A7 电池分压，启动和运行都不受该读数限制。电机仍需正常供电。如果 PCB 的硬件锁存未置位或在运行中清除，固件仍会停车并报告原因。

每行 `IR STOP` 的末尾都有 `reason=`，保存的是本次复位以来第一次停车的原因。移动黑线或用 `s` 暂停再恢复显示都不会覆盖它。例如，`T=0000 mm=-- reason=latch failed` 表示红外已被读取，但无法确认电机使能锁存已置位。

| 串口显示 | 含义 |
|---|---|
| `reason=5 s complete` | 已完成 5 秒直行 |
| `reason=serial` / `reason=SW2` | 收到串口命令 `x` / 检测到 SW2 被按下 |
| `reason=driver fault` | 读到电机驱动器的故障信号 |
| `reason=latch failed` / `reason=latch cleared` | 启动时未确认锁存置位 / 行驶中锁存反馈变低 |
| `reason=wheel not tracking` | 有驱动输出时，编码器未持续反馈预期方向的转动 |

## 源码来源

[RevD 双轮速度控制](https://github.com/afunguy666-pixel/mech368-final-project/tree/4fde6cbf8d1512caf03cd41ae515be1924dccd62/firmware/revd/CarMain) 中的 `motors.*`、`encoders.*`、`j4_speed_loop.h` 随草图附带，保留左右独立的编码器比例、PI、堵转保护和电机锁存。IR 采样和判黑来自本次的 `IRccode.ino`。[已有的直角及终点导航](https://github.com/afunguy666-pixel/mech368-final-project/blob/b84dc5c37b43ae774c340b4b28b174dcc56307d1/libraries/Mech368Line/src/LineNavigator.h) 供后续完整巡线使用。
