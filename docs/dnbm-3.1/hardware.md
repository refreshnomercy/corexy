# DNBM 3.1 原理图与接线

[可编辑嘉立创 EDA 工程](../../hardware/pcb/DNBM3.1.epro2) · [Excel BOM](DNBM-3.1-BOM.xlsx) · [项目介绍](README.md)

![DNBM 3.1 主控原理图](media/main-board-schematic.png)

在嘉立创 EDA 专业版中选择 DNBM 3.1 原理图和 **Board1_2** PCB。工程还保留了 2.1 和 2.2 的设计历史。

## 主控与供电

| 电路 | 原理图中的分工 |
| --- | --- |
| 12 V 输入 | DC2 电源座和板上开关 |
| 5 V 电源 | RT8279GSP 降压，供对应的外设电源端 |
| 3.3 V 电源 | AMS1117-3.3 给 STM32 等 3.3 V 电路供电 |
| STM32 最小系统 | STM32F103C8T6、8 MHz 晶振、复位、BOOT0 和 SWD |
| 电磁铁 | PA1 控制光耦与 MOSFET，由受控 12 V 输出驱动电磁铁 |
| 舵机 | PB3／TIM2_CH2 输出 PWM |
| 指示与交互 | PB6 驱动三颗 WS2812S；另有按键、指示灯和蜂鸣器 |

## CAN 与双电机

STM32 使用 PB9 发送、PB8 接收，经 U2 转换为 CANH/CANL。发布固件按 1 Mbps 和驱动器地址 A=1、B=2 配置。R4 是板上的 120 Ω 终端位，装机时结合整线两端的终端核对。

**装板前核对 U2 供电。** 当前 Board1_2 PCB 的 U2 第 3 脚连接 3.3 V 网，BOM 中的 TJA1050T/CM,118 要求 VCC 为 4.75–5.25 V。请先确认实际板版、U2 型号和供电方案，再进行 CAN 联调。[NXP TJA1050 数据手册](https://www.nxp.com/docs/en/data-sheet/TJA1050.pdf)

## 接口对照

以下针号来自 Board1_2 PCB 焊盘网表，串口用途与发布固件对应。原理图的「显示」「视觉」框标题与发布版本的串口用途交叉，接线请按 PCB 位号、针号和网络名核对实板。

| PCB 标识 | 编号焊盘及网络 | 用途 |
| --- | --- | --- |
| TJC | 1 GND，2 PA3 RX，3 PA2 TX，4 +5 V | 串口屏，USART2 |
| K230 | 1 GND，2 PB11 RX，3 PB10 TX，4 +5 V | 视觉，USART3 |
| USART1 | 1 +5 V，2 GND，3 PA10 RX，4 PA9 TX | 蓝牙与调试 |
| CAN | 1 未接，2 GND，3 CANL，4 CANH | 电机 CAN 总线 |
| SERVO | 1 PB3 PWM，2 +5 V，3 GND | 舵机 |
| MAGNET | 1 GND，2 受控 12 V | 电磁铁 |

UART 为 115200、8N1。TX 和 RX 交叉，设备共地。板端 +5 V 是供电网络，外设实际供电和 UART 信号电平需分别按模块规格确认。

## 分电板

![白色分电板正面渲染](media/power-board-front.png)

分电板在总装里安装在触摸屏下方。STEP 中可识别 DC 输入座、滑动开关、三个 8 针电机接口、一个 4 针接口和 120 Ω 电阻。BOM 的「分电板」页记录这些器件的数量与参考封装；输入极性、端子方向和线束线序按使用的板版核对。
