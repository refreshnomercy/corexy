# K230 视觉部署

当前入口是 `main.py`。脚本默认使用串口联调和 KPU 棋子识别，使用媒体库检测棋盘，以 YOLO 判断盘内、盘外黑白棋，并通过串口给 STM32 回传落子和纠错所需坐标。

1. K230 使用亚博板卡对应的 CanMV 固件，先在 CanMV IDE 验证厂商的相机示例。模型导出配置标注 NNCase 2.9.0，板上运行时应支持该模型以及 `aicube`、`nncase_runtime`、`ulab`、`media`。
2. 把整个 `mp_deployment_source/` 复制到 K230 的 SD 卡根目录，得到 `/sdcard/mp_deployment_source/deploy_config.json` 和同目录的 `.kmodel`。把 `main.py` 复制到 `/sdcard/main.py`，或先从 CanMV IDE 临时运行。实际开机入口按所用板卡固件设置。
3. 首次运行观察终端、识别画面和棋盘锁定状态。确认白棋、黑棋与格号都正确后，再连接主控并测试一次抓放。如果只想调相机，可在 `main.py` 里暂设 `UART_ENABLE=False`。
4. 换相机、镜头方向或支架后，重测像素与滑台坐标对应关系，更新 `HOMOGRAPHY_H`、其逆矩阵和 `ROI`。实际串口坐标单位是 0.01 mm，换算后请先核对几个已知点。

`training/` 提供棋盘图像采集脚本及 146 组 Pascal VOC 图片和标注。模型目录内的 `.kmodel` 是用于 KPU 部署的模型，换模型时让 `deploy_config.json` 的模型名、标签和参数与新导出一致。UART 探针脚本供接线排查。

主机测试运行 `python verify_host.py`，覆盖串口协议请求与对弈状态。实际相机和 KPU 表现以板上测试为准。
