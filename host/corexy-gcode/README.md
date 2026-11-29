# CoreXY G-code 转译器

用 Windows PowerShell 5.1 或 PowerShell 7 将 [stroke-order](https://stroke-order.onrender.com/) 的默认 G-code 导出转换为现有 STM32 USART1 协议。串口为 115200、8N1，无需安装 Python 或额外串口库。

## 预览和模拟测试

在项目根目录运行。第一条命令默认为预览，第二条用模拟串口检查整份任务的指令及回包。

```powershell
.\host\corexy-gcode\corexy-gcode.ps1
.\host\corexy-gcode\test-corexy-gcode.ps1
```

两条命令都使用 [「十」样例](stroke-order-shi.gcode)。样例来自[网站的 20 mm 单字导出](https://stroke-order.onrender.com/api/export/%E5%8D%81?format=gcode&source=auto&hook_policy=animation&char_size=20&feed_rate=3000)，包含两笔和 63 段 XY 移动。默认把连续书写路径按 0.15 mm 容差简化为 9 段 XY 移动，保留两笔各自的起终点和抬落笔边界。用 `-SimplifyMm 0` 保留原始路径点。预览输出每条命令的来源行和所有原始坐标经过偏移后的范围。

用 `-GCode` 传入网站导出的其他文件，`-OffsetX` 和 `-OffsetY` 以毫米为单位平移整份任务，包括文件开头和结尾的停靠点。

## 实机连接

先固定纸张，确认滑块路径畅通。装笔后测出实际抬笔、落笔 PWM，并使用现有固件把两个端点设好。通过串口屏或 KEY1 完成 XY 自检。关闭占用 USART1 串口的其他软件，使用状态模式检查连接。

```powershell
$port = Read-Host 'USART1 COM port'
.\host\corexy-gcode\corexy-gcode.ps1 -Mode Status -Port $port
```

状态模式只发 `V` 和 `T?`。确认 `Cal=2`、`Busy=0`、`Fault=0`、`Enabled=1`、`PositionValid=True`，并核对 `UpUs` 和 `DownUs` 是实测端点。先用预览确认轨迹范围都落在纸上，再启动任务。

```powershell
$upUs = [int](Read-Host 'Measured pen-up PWM in us')
$downUs = [int](Read-Host 'Measured pen-down PWM in us')
.\host\corexy-gcode\corexy-gcode.ps1 -Mode Plot -Port $port -PenUpUs $upUs -PenDownUs $downUs
```

实际运行会比对端点和 XY 软限位，然后逐条发送。每段 XY 等待同一任务 ID 的 `POS DONE`，每次抬落笔核对目标脉宽，再等机械稳定。默认等待 320 ms，可用 `-ServoSettleMs` 增加。运行期间保持串口连接，避免通过串口屏点动。拒绝、故障、回包超时或中止时会尝试发送 `S` 并停止任务。恢复前检查机构、笔的位置及自检状态。

## 支持的导出格式

| 网站指令 | 转译行为 |
| --- | --- |
| `G21`、`G90` | 毫米、绝对坐标 |
| `G0`、`G1` | XY 坐标转为 `G<x100>,<y100>`。沿用现有固件定位速度，不使用文件中的 `F` 调速 |
| `M3 S90`、`M5` | 使用固件已经标定的 `TD`、`TU` 端点 |
| `G4 P150` | 依该网站的导出格式，在电脑端等待 150 ms |

转译器在打开串口前检查整份文件。其他指令或抬落笔格式会报出源文件行号。
