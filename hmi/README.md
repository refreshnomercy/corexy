# 串口屏

发布版支持原定位控制、手动操作及三子棋。打开 `DNBM-3.1-TJC.HMI` 可用 USART HMI 1.68.2 修改，`DNBM-3.1-TJC.tft` 可下载到 TJC8048X250_011C（800×480）。

USART2 使用 115200 8N1。STM32 PA2 TX 接屏幕 RX，PA3 RX 接屏幕 TX，并共地。协议详见 [串口屏通信](PROTOCOL.md)。
