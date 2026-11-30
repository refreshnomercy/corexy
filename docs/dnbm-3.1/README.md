# DNBM 3.1 CoreXY 三子棋装置

[下载全部开源工程](https://github.com/refreshnomercy/corexy/releases/download/dnbm-3.1-20261129/DNBM.opensource.zip) · [观看成果视频](https://github.com/refreshnomercy/corexy/releases/download/dnbm-3.1-20261129/DNBM-3.1-Demo-20261129.mp4) · [查看 BOM](DNBM-3.1-BOM.xlsx)

![Fusion 下棋装置总装](media/fusion-assembly.jpg)

## 1. 项目背景与创意来源

DNBM 3.1 从 CoreXY 写字平台发展而来，保留平面定位机构，把工作头改成舵机升降和电磁铁取放，并加入视觉和触摸屏。对弈参考了 2024 年电赛 E 题的实体三子棋任务。装置用两台 CAN 闭环步进驱动器带动滑块，K230 识别黑白棋及格位，STM32 协调移动、抓放与屏幕状态。[E 题原题](https://res.nuedc-training.com.cn/topic/2024/topic_113.html)

## 2. 原理图说明

主控板包含 STM32F103C8T6 最小系统、12 V 到 5 V 再到 3.3 V 的供电、CAN、串口和电磁铁开关电路。白色分电板用于接入电源并分配线束。详细资料包括原理图、PCB 接口的针号与网络名，以及新装板前要核对的 CAN 供电差异。[硬件说明与接线](hardware.md)

## 3. BOM 清单

| 工作表 | 内容 |
| --- | --- |
| 主控 PCB | 84 个 PCB 位号，按规格和封装归组。标出选装、不焊、机械安装及待核对项 |
| 分电板 | 根据 STEP 和正面图可确认的输入座、开关、连接器与电阻 |
| 整机关键件 | 电机、串口屏、K230、工作头和机械总成等装机件 |

[下载 Excel BOM](DNBM-3.1-BOM.xlsx)。分电板表按可识别件整理，机械总成按套计数。线束、紧固件尺寸和打印件细节以实际装配为准。

## 4. 软件代码

| 部分 | 入口 |
| --- | --- |
| STM32 固件 | [Keil 工程](../../MDK-ARM/corexy.uvprojx)、[运动与外设应用代码](../../hardware/)、[可烧录 HEX](../../firmware/DNBM-3.1-STM32.hex) |
| TJC 串口屏 | [HMI 源工程](../../hmi/DNBM-3.1-TJC.HMI)、[可下载 TFT](../../hmi/DNBM-3.1-TJC.tft)、[串口协议](../../hmi/PROTOCOL.md) |
| K230 视觉 | [运行脚本](../../vision/k230_stage06_uart/main.py)、[部署说明](../../vision/k230_stage06_uart/README.md)、[模型](../../vision/k230_stage06_uart/mp_deployment_source/)、[训练素材](../../vision/k230_stage06_uart/training/) |
| PC 工具 | [CoreXY G-code 工具](../../host/corexy-gcode/README.md) |

从复现入手时，先按 [主 README](../../README.md) 配对 HEX、TFT 和 K230 脚本。移动相机、棋盘或工作头后，重新标定行程和像素到机构坐标的映射。

## 5. 制作过程图文与视频记录

1. **机械与工作头。** Fusion 总装把电机与导轨、视觉支架、舵机电磁铁工作头、棋盘与棋架，以及串口屏和两块板卡放到同一装配中。视频约 **00:28** 可看整机装配。
2. **主控与分电。** 根据原理图和 PCB 布局安排电源、CAN 和串口分工。视频约 **00:05** 介绍双 CAN 电机，约 **00:15** 介绍主控外设。
3. **标定与抓放。** 联调时先确认回零和行程，再校对格号、视觉坐标与电磁铁落点。视频约 **00:53** 可看下探吸棋、平移和释放的 CAD 动画。
4. **实物演示。** 视频约 **01:20** 可看装机后的棋盘、工作头和对弈画面。

![CAD 动画中的电磁铁取棋](media/pickup-animation.jpg)

## 6. 成果演示

https://github.com/user-attachments/assets/9bfd090e-2311-4996-abff-5e8ba88a032e

[下载 11 月 29 日的原视频](https://github.com/refreshnomercy/corexy/releases/download/dnbm-3.1-20261129/DNBM-3.1-Demo-20261129.mp4) · 约 1 分 37 秒 · 1080p / 60 fps。片中包含电控介绍、Fusion 动画和实物对弈片段。

![样机三子棋演示画面](media/prototype-demo.jpg)

本版本的构建、主机测试和串口屏模拟器结果见 [发布验证记录](../dnbm-3.1-validation.md)。实物片段展示的是拍摄时的样机，复现时需单独验证所用板卡、屏幕、回零和抓放。
