# DNBM 3.1 开源工程包

DNBM 3.1 是基于 STM32F103、双 CAN 闭环步进驱动器、淘晶驰串口屏和亚博 K230 的 CoreXY 平台。本包包含三子棋抓放与对弈、手动定位和写字接口。

[项目介绍与制作记录](docs/dnbm-3.1/README.md) · [原理图与接线](docs/dnbm-3.1/hardware.md) · [BOM](docs/dnbm-3.1/DNBM-3.1-BOM.xlsx)

## 整机与成果演示

| Fusion 整机总装 | 实物对弈 |
| --- | --- |
| ![DNBM 3.1 Fusion 整机总装](docs/dnbm-3.1/media/fusion-assembly.jpg) | ![DNBM 3.1 样机三子棋对弈](docs/dnbm-3.1/media/prototype-demo.jpg) |

https://github.com/user-attachments/assets/9bfd090e-2311-4996-abff-5e8ba88a032e

[下载 1080p / 60 fps 原视频](https://github.com/refreshnomercy/corexy/releases/download/dnbm-3.1-20261129/DNBM-3.1-Demo-20261129.mp4)

## 从哪里开始

本次源码快照见 [DNBM 3.1 版本标签](https://github.com/refreshnomercy/corexy/tree/dnbm-3.1-20261129)。发布附件见仓库的 [Releases](https://github.com/refreshnomercy/corexy/releases) 页面。

| 设备 | 直接使用 | 修改源码 |
| --- | --- | --- |
| STM32F103C8 | 用 ST-Link/SWD 写入 [corexy.hex](firmware/DNBM-3.1-STM32.hex) | 打开 [Keil 工程](MDK-ARM/corexy.uvprojx)，应用在 `hardware/`，外设在 `Core/` |
| 淘晶驰 TJC8048X250_011C | 从 USART HMI 下载 [DNBM-3.1-TJC.tft](hmi/DNBM-3.1-TJC.tft) | 用 USART HMI 1.68.2 打开 [DNBM-3.1-TJC.HMI](hmi/DNBM-3.1-TJC.HMI) |
| 亚博 K230 | 把 [main.py](vision/k230_stage06_uart/main.py) 和 [mp_deployment_source](vision/k230_stage06_uart/mp_deployment_source/) 一起拷到板上，见 [部署说明](vision/k230_stage06_uart/README.md) | 修改 `vision/k230_stage06_uart/main.py`、模型配置及视觉标定参数 |
| DNBM 3.1 电路板 | 在嘉立创 EDA 专业版导入 [DNBM3.1.epro2](hardware/pcb/DNBM3.1.epro2) | 在同一 EDA 工程编辑原理图和 PCB |
| PC 写字工具 | 按 [PC 工具说明](host/corexy-gcode/README.md) 使用 PowerShell | 修改 `host/corexy-gcode/` 内脚本 |

## 接线与首次运行

| 接口 | STM32 端 | 对端 |
| --- | --- | --- |
| 串口屏 | PA2 / USART2 TX，PA3 / USART2 RX | 接屏幕 RX / TX，115200 8N1 |
| K230 | PB10 / USART3 TX，PB11 / USART3 RX | 接 K230 IO10 RX / IO9 TX，115200 8N1 |
| 蓝牙和调试 | PA9 / USART1 TX，PA10 / USART1 RX | 接蓝牙模块 RX / TX，115200 8N1 |
| CAN | PB8 RX，PB9 TX，经板载收发器 | 接驱动器 CANH/CANL，1 Mbps，地址 A=1、B=2 |
| 磁铁和舵机 | PA1 磁铁开关，PB3 / TIM2_CH2 舵机 PWM | 按原理图接到对应驱动端和舵机信号端 |

串口 TX/RX 交叉且共地，按 [PCB 焊盘网表与固件引脚对照](docs/dnbm-3.1/hardware.md#接口对照) 接线。当前 PCB 的 CAN 收发器供电与器件规格存在差异，装板前先核对 [CAN 章节](docs/dnbm-3.1/hardware.md#can-与双电机)。CAN 驱动器应答模式设为 `nReceive` 或 `nBoth`。先检查舵机升降和有效行程，再联调带电磁铁的抓放，保持滑台路径净空。

1. STM32 上电后，有已保存行程时可能自动寻原点。首次装机用 KEY1 或调试串口发送 `C` 加换行，完成四边自检。确认每次确实碰到边界，最后有 `CAL DONE`，并将日志里的实测行程与机械尺寸核对。
2. 先让 K230 在 CanMV IDE 出图、识别并锁定棋盘。相机或棋盘安装位置改变后要重新做像素到机械坐标的标定，再允许自动抓放。
3. 蓝牙日志出现 `K230 UART LINK OK` 后，先用串口屏的「摆子测试」做单颗中心落子，再尝试指定摆子和人机对弈。出现卡滞时可用调试串口 `S` 停止，并检查机械位置。

## 从源码重建

- **STM32**：Keil MDK、ARMCC 5.06 update 6、`ARM.CMSIS.5.2.0` 和 `Keil.STM32F1xx_DFP.2.3.0`。在 `MDK-ARM/corexy.uvprojx` 选 `corexy` 执行 Rebuild，生成同目录 `corexy/corexy.hex`。CubeMX 配置随附，重新生成后要检查手工修改的 CAN、USART3 和应用初始化。
- **串口屏**：在 USART HMI 中打开 `DNBM-3.1-TJC.HMI`，编译后用「文件 → 输出生产文件」导出同名 TFT。分享版合并了摆子设置页已保存的返回键调整和对弈两页的扩大热区，人物照片及游戏主题背景已换为 DNBM 界面。协议见 [串口屏通信](hmi/PROTOCOL.md)。
- **K230**：当前脚本可单文件运行，模型目录需要随板部署。PC 可运行 `python vision/k230_stage06_uart/verify_host.py` 检查对弈协议逻辑。
- **硬件**：`.epro2` 是原始可编辑 EDA 工程。需要生产文件时，通过嘉立创 EDA 从当前板版本导出 Gerber、BOM 和坐标文件。

烧录到已有设备时，保留已标定设备的行程及舵机 Flash 数据。整片擦除后，按自己的机构重新自检和标定。带入的相机矩阵、舵机参数和机械偏移来自原装机。

## 验证与授权

Keil 从本包源码重建，K230 主机协议测试通过。串口屏用 USART HMI 编译和模拟器检查。收件人的实板、镜头、回零与抓放仍需按实际硬件联调。

详细结果见 [发布验证](docs/dnbm-3.1-validation.md)。

本项目原创应用代码采用 [MIT](LICENSE)。打包保留第三方声明，详见 [第三方说明](THIRD_PARTY_NOTICES.md)。
