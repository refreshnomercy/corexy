"""亚博 K230：阶段 5，棋局稳态差分 + 违规挪子检测 + Minimax 三子棋 AI + PICK 指令预览。

用法（纯视觉验收，暂不接 STM32 电机）：
1. 继承阶段 4 已验收的紫棋盘 0°~±45° 锁盘、9 格三态判别与紫色棋架白棋识别；
2. 棋盘锁定（B:LOCK）后，自动记录上一回合稳态棋局，连续 6 帧稳定后做回合差分：
   - 正常落子：输出 ADDED，并用 Minimax 算出机器最佳落子格，画黄色箭头从盘外棋指向目标格；
   - 违规挪子（24E 发挥部分）：检测到已有棋子被移到另一空格，画红色纠错箭头并生成移回原位的 PICK 指令；
   - 清空棋盘：自动重置新局；
3. 终端输出即将发给 STM32 的标准 PICK <sx100>,<sy100>,<tx100>,<ty100> 指令（0.01mm 整数），
   本阶段 UART_ENABLE=False 仅终端/屏幕检验，等串口线做好改 True 即可直发 STM32 USART3。
"""
import gc
import json
import math
import os
import sys
import time
from media.sensor import Sensor, CAM_CHN_ID_0, CAM_CHN_ID_2
from media.display import Display
from media.media import MediaManager

# ===== 1. 硬件、ROI 与已验证的手眼标定正/逆矩阵 =====
SENSOR_ID = 2
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
HMIRROR = True
VFLIP = True
DISPLAY_MODE = "LCD"
WARMUP_FRAMES = 20

ROI = (66, 59, 503, 419)

# 由 23cm 新支架 5 点实测手眼标定解算（ST7701 IDE 480x640 -> 640x480: u=y_ide, v=480-x_ide）
# TL(199,186)->(20,130), TR(406,185)->(140,130), BR(405,434)->(140,25), BL(206,437)->(20,25), MID(308,314)->(83.7,75)
HOMOGRAPHY_H = (
    0.57291806, -0.01584760, -91.50824321,
    -0.00345472, -0.41537486, 205.43053136,
    0.00001001, -0.00011357,
)
HOMOGRAPHY_H_INV = (
    1.64703559, -0.11023766, 173.36351393,
    -0.02315618, -2.41075995, 493.12471579,
    -0.00001912, -0.00027268,
)
# CoreXY 实际软限位（发给 STM32 时钳制在此范围内，STM32 端还会按实测标定行程二次钳制并贴边）
PHYS_X_MIN_MM = 0.0
PHYS_X_MAX_MM = 180.0
PHYS_Y_MIN_MM = 0.0
PHYS_Y_MAX_MM = 155.0
# 视觉可达判定放宽 25mm 边缘冗余（最边缘棋子不被误判为红圈不可达，发串口时自动钳制回软限位）
WORK_X_MIN_MM = -25.0
WORK_X_MAX_MM = 193.0
WORK_Y_MIN_MM = -25.0
WORK_Y_MAX_MM = 175.0

# ===== 2. 24E 联调模式配置 =====
ROBOT_COLOR = "B"             # 由 START <seq> <who> <first> 动态切换（who=0 机器执黑，who=1 机器执白）
AI_FIRST = True               # 仅作上电默认，实际由 STM32 START 指令指定
TURN_SETTLE_FRAMES = 6        # 本地 HUD 稳态帧数
UART_ENABLE = True            # 阶段 6 默认开启串口联调（115200 8N1）
UART_BAUDRATE = 115200
UART_TX_PIN = 9               # Yahboom K230 IO9 -> UART1_TXD (接 STM32 PB11 RX)
UART_RX_PIN = 10              # Yahboom K230 IO10 -> UART1_RXD (接 STM32 PB10 TX)
UART_SETTLE_FRAMES = 2        # CHECK / DONE 收到后连续稳定 2 帧即立刻回报 STM32（更迅速响应）
UART_REQ_TIMEOUT_MS = 5000    # 等待锁盘/稳态的最长超时（ms）
SUPPLY_MARGIN_X_MIN = WORK_X_MIN_MM
SUPPLY_MARGIN_X_MAX = WORK_X_MAX_MM
SUPPLY_MARGIN_Y_MIN = WORK_Y_MIN_MM
SUPPLY_MARGIN_Y_MAX = WORK_Y_MAX_MM

# ===== 3. 紫色棋盘与 9 格判色参数（兼容木桌与蓝色防反光垫） =====
# 实测：蓝垫 A=-14..-12，紫棋盘（含暗区左列）A=+14..+24，设 A_min=4 可彻底切掉蓝色背景！
BOARD_PURPLE_LAB = (40, 94, 4, 45, -55, -12)
BOARD_PIXELS_MIN = 400
BOARD_MERGE_MARGIN = 4
SCAN_LINES = 14
SCAN_STEP = 3
BOARD_SIDE_MIN_MM = 72.0
BOARD_SIDE_MAX_MM = 122.0
BOARD_SQUARE_MAX_RATIO = 1.25
BOARD_LOCK_FRAMES = 5
BOARD_LOCK_MIN_SIDE = 86.0
BOARD_UNLOCK_SHIFT_MM = 14.0
BOARD_UNLOCK_MISS_FRAMES = 18
SMOOTH_ALPHA = 0.35
MAX_JUMP_MM = 22.0
BOARD_HOLD_FRAMES = 5

CELL_ROI_HALF = 10
CELL_WHITE_L_MIN = 80
CELL_BLACK_L_MAX = 56         # 实测反光下哑光黑棋 L 可达 49；紫格靠 B<=-12 优先判空，互不冲突
CELL_NEUTRAL_A_MAX = 22
CELL_PURPLE_B_MAX = -12
CELL_PURPLE_A_MIN = 4
CELL_STABLE_FRAMES = 2

# ===== 4. 盘外取子区白棋 & 黑棋参数 =====
# 实测 5 颗白棋 LAB：L=73~86, A=-14~+2, B=+6~+18；放宽 L_min=70, B_max=22 避免暖光下漏白棋
WHITE_LAB = (70, 100, -22, 15, -18, 22)
# 实测 5 颗哑光黑棋 LAB：L=18~50, A=-10~+4, B=-4~+8；L_min=15 兼顾最下方暗区黑棋并切掉更暗木桌阴影
BLACK_LAB = (15, 58, -14, 6, -10, 9)
DIAM_MIN_PX = 24
DIAM_MAX_PX = 76
MAX_ASPECT_RATIO = 1.80
FILL_MIN = 0.50
FILL_MAX = 0.96
PIXELS_MIN = 350
MAX_SUPPLY_PIECES = 5
SUPPLY_STABLE_FRAMES = 2
SUPPLY_HOLD_MISSES = 3
SUPPLY_SMOOTH_ALPHA = 0.15
SUPPLY_MATCH_DIST_PX = 22
SUPPLY_DEADBAND_PX = 3.0      # 小于 3 px (~1.2 mm) 的帧间抖动直接锁死不动
BOARD_EXCLUDE_MARGIN_MM = 1.5
DEBUG_BLACK = False           # 已校准 BLACK_LAB，关闭黄框保持画面清爽

# ===== 4.1 自定义 K230 YOLO (.kmodel) 棋子检测（最抗光照/阴影/粘连/旋转，默认开启） =====
# 请将解压后的 mp_deployment_source 整个文件夹拷到 K230 SD 卡根目录：/sdcard/mp_deployment_source/
USE_YOLO_PIECES = True        # True = 用自训 .kmodel 同时识别盘内9格 + 盘外黑白棋；False = 用传统 find_blobs 模式
YOLO_MODEL_DIRS = ("/sdcard/mp_deployment_source/", "/data/mp_deployment_source/")
YOLO_CONF_THRES = 0.55        # 置信度阈值（滤除棋子缝隙处的低置信度重影框）
YOLO_NMS_THRES = 0.30         # 更严格的 NMS 重叠抑制阈值
YOLO_CELL_MATCH_MM = 16.0     # 棋盘内 YOLO 中心距离格子中心 <= 16mm 即判定落在该格
YOLO_DEDUP_MM = 18.0          # 真实棋子直径 24mm，圆心距 < 18mm 必为同一颗棋子的重复框

# ===== 4.5 基于紫棋盘的光照自适应校准（换教室/开关灯自动补偿黑白阈值） =====
AUTO_LIGHT_CAL = True         # True：以空紫格实测平均亮度 L_ref 为基准自动补偿黑白阈值
BASE_PURPLE_L = 72.0          # 当前实测标定基准紫格亮度
BASE_PURPLE_B = -30.0         # 当前实测标定基准紫格 B 通道（防暖/冷色温漂移）
LIGHT_EMA_ALPHA = 0.12        # 光照变化平滑跟踪系数（约 1 秒平稳适应开关灯）

REPORT_INTERVAL_MS = 500
# ===== 配置结束 =====

WIN_LINES = (
    (0, 1, 2), (3, 4, 5), (6, 7, 8),
    (0, 3, 6), (1, 4, 7), (2, 5, 8),
    (0, 4, 8), (2, 4, 6),
)


def pixel_to_mm(u, v):
    h0, h1, h2, h3, h4, h5, h6, h7 = HOMOGRAPHY_H
    w = h6 * u + h7 * v + 1.0
    if abs(w) < 1e-9:
        return None, None
    return (h0 * u + h1 * v + h2) / w, (h3 * u + h4 * v + h5) / w


def mm_to_pixel(xm, ym):
    h0, h1, h2, h3, h4, h5, h6, h7 = HOMOGRAPHY_H_INV
    w = h6 * xm + h7 * ym + 1.0
    if abs(w) < 1e-9:
        return None, None
    return (h0 * xm + h1 * ym + h2) / w, (h3 * xm + h4 * ym + h5) / w


def dist2d(a, b):
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return math.sqrt(dx * dx + dy * dy)


# ----------------- 三子棋胜负判定、Minimax AI 与回合差分 -----------------

def check_winner(grid):
    """返回 'W' / 'B' / 'DRAW' / None（进行中）。grid 为 9 元素列表。"""
    for a, b, c in WIN_LINES:
        if grid[a] != "." and grid[a] == grid[b] == grid[c]:
            return grid[a]
    if "." not in grid:
        return "DRAW"
    return None


def _minimax(grid, is_max, robot, human, depth):
    w = check_winner(grid)
    if w == robot:
        return 10 - depth
    if w == human:
        return depth - 10
    if w == "DRAW":
        return 0
    if is_max:
        best = -100
        for i in range(9):
            if grid[i] == ".":
                grid[i] = robot
                val = _minimax(grid, False, robot, human, depth + 1)
                grid[i] = "."
                if val > best:
                    best = val
        return best
    else:
        best = 100
        for i in range(9):
            if grid[i] == ".":
                grid[i] = human
                val = _minimax(grid, True, robot, human, depth + 1)
                grid[i] = "."
                if val < best:
                    best = val
        return best


def choose_ai_move(grid, robot_color=ROBOT_COLOR):
    """Minimax 必不败落子；返回 1~9 格号，若终局返回 None。"""
    if check_winner(grid) is not None:
        return None
    # 空盘直接抢中心 5 号格，省去 9! 搜索耗时
    if all(c == "." for c in grid):
        return 5
    human = "B" if robot_color == "W" else "W"
    work = list(grid)
    best_score = -100
    best_idx = None
    # 同分优先中心(4) > 四角(0,2,6,8) > 四边(1,3,5,7)
    for idx in (4, 0, 2, 6, 8, 1, 3, 5, 7):
        if work[idx] == ".":
            work[idx] = robot_color
            sc = _minimax(work, False, robot_color, human, 0)
            work[idx] = "."
            if sc > best_score:
                best_score = sc
                best_idx = idx
    return (best_idx + 1) if best_idx is not None else None


def diff_board_states(prev_grid, curr_grid):
    """对比上一稳态棋局与当前棋局，识别正常落子、违规挪子或清盘。

    返回字典：
      {"event": "IDLE"}
      {"event": "RESET"}  (清空棋盘)
      {"event": "ADDED", "cell": 1..9, "color": "B"|"W"}
      {"event": "CHEAT_MOVED", "from_cell": 1..9, "to_cell": 1..9, "color": "B"|"W"}
      {"event": "MULTI", "changes": [...]}
    """
    if prev_grid == curr_grid:
        return {"event": "IDLE"}
    if all(c == "." for c in curr_grid):
        return {"event": "RESET"}

    added = []
    removed = []
    changed = []
    for i in range(9):
        p, c = prev_grid[i], curr_grid[i]
        if p == c:
            continue
        changed.append((i + 1, p, c))
        if p == "." and c in ("B", "W"):
            added.append((i + 1, c))
        elif p in ("B", "W") and c == ".":
            removed.append((i + 1, p))

    # 正常新落 1 颗子
    if len(changed) == 1 and len(added) == 1:
        return {"event": "ADDED", "cell": added[0][0], "color": added[0][1]}

    # 违规挪子：同一颜色的 1 颗棋子从原格消失、出现在另一空格
    if len(changed) == 2 and len(removed) == 1 and len(added) == 1 and removed[0][1] == added[0][1]:
        return {
            "event": "CHEAT_MOVED",
            "from_cell": removed[0][0],
            "to_cell": added[0][0],
            "color": removed[0][1],
        }

    return {"event": "MULTI", "changes": changed}


def format_pick_cmd(sx_mm, sy_mm, tx_mm, ty_mm):
    """生成发给 STM32 USART3 的标准 0.01mm 整数抓放指令。"""
    return "PICK %d,%d,%d,%d" % (
        int(round(sx_mm * 100.0)),
        int(round(sy_mm * 100.0)),
        int(round(tx_mm * 100.0)),
        int(round(ty_mm * 100.0)),
    )


def grid_to_hmi_str(grid_states):
    """将内部 ['.', 'B', 'W']*9 转为串口屏/STM32 编码：0空 1黑 2白。"""
    mp = {".": "0", "B": "1", "W": "2"}
    return "".join(mp.get(c, "0") for c in grid_states)


def pick_reachable_supply(supply):
    """从盘外取子区挑选最上方且严格位于软限位安全边距内的棋子。"""
    cands = [
        p for p in supply
        if p.get("ok")
        and SUPPLY_MARGIN_X_MIN <= p["xm"] <= SUPPLY_MARGIN_X_MAX
        and SUPPLY_MARGIN_Y_MIN <= p["ym"] <= SUPPLY_MARGIN_Y_MAX
    ]
    if not cands:
        return None
    cands.sort(key=lambda p: p["ym"], reverse=True)
    return cands[0]


def format_mm100(val_mm, lo_mm, hi_mm):
    clamped = lo_mm if val_mm < lo_mm else (hi_mm if val_mm > hi_mm else val_mm)
    return int(round(clamped * 100.0))


class UartGameController:
    """面向 STM32 USART3 的请求-应答控制器，严格对齐串口屏摆子与对弈状态机。"""
    def __init__(self):
        self.robot = "B"
        self.human = "W"
        self.ref_grid = ["."] * 9
        self.pending = None          # {"cmd":..., "seq":..., "args":..., "start_ms":..., "cand":..., "streak":0}
        self.last_rx = ""
        self.last_tx = ""
        self.plan = None
        self.winner = None

    def enqueue_line(self, line, now_ms):
        """解析来自 STM32 的一行命令；PING/CANCEL 立即回复，其余挂起等稳态帧回复。"""
        text = line.strip()
        if not text:
            return None
        parts = text.split()
        cmd = parts[0].upper()
        self.last_rx = text

        if cmd == "PING":
            return "PONG_NOW"

        if cmd == "CANCEL":
            seq = int(parts[1]) if len(parts) >= 2 and parts[1].isdigit() else 0
            self.pending = None
            self.plan = None
            self.winner = None
            self.ref_grid = ["."] * 9
            reply = "OK %d" % seq
            self.last_tx = reply
            return reply

        if cmd in ("PLACE", "START", "CHECK", "DONE") and len(parts) >= 2:
            try:
                seq = int(parts[1])
                args = [int(x) for x in parts[2:]]
            except Exception:
                reply = "ERR 0 BAD_ARGS"
                self.last_tx = reply
                return reply
            self.pending = {
                "cmd": cmd, "seq": seq, "args": args,
                "start_ms": now_ms, "cand": None, "streak": 0,
            }
            return None

        return None

    def poll(self, board, grid_states, supply_w, supply_b, now_ms, immediate_ping=False):
        """每帧视觉更新后调用；若有回复行则返回字符串，否则返回 None。"""
        bstr = grid_to_hmi_str(grid_states) if board is not None else "000000000"
        if immediate_ping:
            reply = "PONG %s %d %d" % (bstr, len(supply_w), len(supply_b))
            self.last_tx = reply
            return reply

        req = self.pending
        if req is None:
            return None

        elapsed = now_ms - req["start_ms"]
        if elapsed < 0:
            elapsed = 0
        if elapsed >= UART_REQ_TIMEOUT_MS:
            seq = req["seq"]
            cmd_t = req["cmd"]
            self.pending = None
            # CHECK 超时一律回 RETRY 让玩家再点一次，不强行中断对弈报异常！
            if cmd_t == "CHECK":
                return self._tx("RETRY %d %s" % (seq, bstr))
            if cmd_t == "DONE" and board is not None:
                self.ref_grid = list(grid_states)
                return self._tx("WAIT %d %s" % (seq, bstr))
            reason = "NO_BOARD" if (board is None or not board["locked"]) else "UNSTABLE"
            reply = "ERR %d %s" % (seq, reason)
            self.last_tx = reply
            return reply

        if board is None or not board["locked"]:
            return None

        cmd = req["cmd"]
        seq = req["seq"]
        args = req["args"]

        # PLACE：只需锁盘 + 选一颗可达棋子即可立刻回复
        if cmd == "PLACE":
            if len(args) < 2:
                self.pending = None
                return self._tx("ERR %d BAD_ARGS" % seq)
            color, cell = args[0], args[1]
            if color not in (1, 2) or not (1 <= cell <= 9):
                self.pending = None
                return self._tx("ERR %d BAD_ARGS" % seq)
            supply = supply_b if color == 1 else supply_w
            src = pick_reachable_supply(supply)
            if src is None:
                return None  # 等到有稳定棋子或超时
            dst = board["cells"][cell - 1]
            self.pending = None
            self._set_plan("PLACE", src["x"], src["y"], dst["u"], dst["v"], target_cell=cell)
            return self._tx(self._fmt_move("MOVE", seq, bstr, src["xm"], src["ym"], dst["xm"], dst["ym"]))

        # START / CHECK / DONE：都需要 9 格连续稳定 UART_SETTLE_FRAMES 帧（防手/龙门余影）
        need_streak = 3 if cmd == "START" else UART_SETTLE_FRAMES
        if grid_states == req["cand"]:
            req["streak"] += 1
        else:
            req["cand"] = list(grid_states)
            req["streak"] = 1
        if req["streak"] < need_streak:
            return None

        if cmd == "START":
            if len(args) < 2:
                self.pending = None
                return self._tx("ERR %d BAD_ARGS" % seq)
            who, first = args[0], args[1]
            self.robot = "B" if who == 0 else "W"
            self.human = "W" if who == 0 else "B"
            self.ref_grid = list(grid_states)
            self.winner = None
            self.plan = None
            if who == 1:
                self.pending = None
                return self._tx("WAIT %d %s" % (seq, bstr))
            # 机器执黑先手
            target_cell = first if (1 <= first <= 9) else (choose_ai_move(grid_states, self.robot) or 5)
            src = pick_reachable_supply(supply_b)
            if src is None:
                return None
            dst = board["cells"][target_cell - 1]
            self.pending = None
            self._set_plan("AI", src["x"], src["y"], dst["u"], dst["v"], target_cell=target_cell)
            return self._tx(self._fmt_move("MOVE", seq, bstr, src["xm"], src["ym"], dst["xm"], dst["ym"]))

        if cmd == "DONE":
            self.ref_grid = list(grid_states)
            self.plan = None
            self.pending = None
            win = check_winner(grid_states)
            self.winner = win
            if win == self.human:
                return self._tx("END %d %s 4" % (seq, bstr))
            if win == self.robot:
                return self._tx("END %d %s 5" % (seq, bstr))
            if win == "DRAW":
                return self._tx("END %d %s 6" % (seq, bstr))
            return self._tx("WAIT %d %s" % (seq, bstr))

        if cmd == "CHECK":
            diff = diff_board_states(self.ref_grid, grid_states)
            if diff["event"] == "CHEAT_MOVED":
                self.pending = None
                src_c = board["cells"][diff["to_cell"] - 1]
                dst_c = board["cells"][diff["from_cell"] - 1]
                self._set_plan(
                    "FIX", src_c["u"], src_c["v"], dst_c["u"], dst_c["v"],
                    from_cell=diff["to_cell"], to_cell=diff["from_cell"],
                )
                return self._tx(self._fmt_move("FIX", seq, bstr, src_c["xm"], src_c["ym"], dst_c["xm"], dst_c["ym"]))

            cnt_h = sum(1 for c in grid_states if c == self.human)
            cnt_r = sum(1 for c in grid_states if c == self.robot)
            # 若玩家在龙门回撤期间就提前放下了子，DONE 会把该子记入 ref_grid 导致 diff=IDLE；
            # 只要盘面黑白子数明确轮到机器走（玩家先手 cnt_h==cnt_r+1；机器先手 cnt_h==cnt_r 且 >0），直接判有效！
            early_placed = (
                diff["event"] == "IDLE"
                and ((self.human == "B" and cnt_h == cnt_r + 1) or (self.human == "W" and cnt_h == cnt_r and cnt_h > 0))
            )
            if (diff["event"] == "ADDED" and diff["color"] == self.human) or early_placed:
                win = check_winner(grid_states)
                if win == self.human:
                    self.pending = None
                    self.ref_grid = list(grid_states)
                    self.winner = win
                    self.plan = None
                    return self._tx("END %d %s 4" % (seq, bstr))
                if win == "DRAW":
                    self.pending = None
                    self.ref_grid = list(grid_states)
                    self.winner = win
                    self.plan = None
                    return self._tx("END %d %s 6" % (seq, bstr))
                target_cell = choose_ai_move(grid_states, self.robot)
                if target_cell is None:
                    self.pending = None
                    self.ref_grid = list(grid_states)
                    self.plan = None
                    return self._tx("END %d %s 6" % (seq, bstr))
                supply = supply_b if self.robot == "B" else supply_w
                src = pick_reachable_supply(supply)
                if src is None:
                    # 盘外棋子可能正被手瞬间挡住，留到下一帧再试（直到超时回 RETRY），绝不直接报 ERR 断局！
                    return None
                self.pending = None
                self.ref_grid = list(grid_states)
                self.winner = win
                dst = board["cells"][target_cell - 1]
                self._set_plan("AI", src["x"], src["y"], dst["u"], dst["v"], target_cell=target_cell)
                return self._tx(self._fmt_move("MOVE", seq, bstr, src["xm"], src["ym"], dst["xm"], dst["ym"]))

            # 未检测到合法新落子（例如手挡了一下、误按按钮、摆错颜色）-> 让玩家继续落子，不报错退局
            self.pending = None
            return self._tx("RETRY %d %s" % (seq, bstr))

        return None

    def _fmt_move(self, tag, seq, bstr, sx, sy, tx, ty):
        return "%s %d %s %d %d %d %d" % (
            tag, seq, bstr,
            format_mm100(sx, PHYS_X_MIN_MM, PHYS_X_MAX_MM),
            format_mm100(sy, PHYS_Y_MIN_MM, PHYS_Y_MAX_MM),
            format_mm100(tx, PHYS_X_MIN_MM, PHYS_X_MAX_MM),
            format_mm100(ty, PHYS_Y_MIN_MM, PHYS_Y_MAX_MM),
        )

    def _set_plan(self, kind, su, sv, tu, tv, target_cell=None, from_cell=None, to_cell=None):
        self.plan = {
            "kind": kind, "su": su, "sv": sv, "tu": tu, "tv": tv,
            "target_cell": target_cell, "from_cell": from_cell, "to_cell": to_cell,
        }

    def _tx(self, reply):
        self.last_tx = reply
        return reply


class GameBrain:
    """结合稳态去抖、回合差分、违规挪子纠错与 Minimax AI 的对弈状态机。"""
    def __init__(self, robot_color=ROBOT_COLOR, ai_first=AI_FIRST):
        self.robot = robot_color
        self.human = "B" if robot_color == "W" else "W"
        self.ai_first = ai_first
        self.ref_grid = None          # 上一已确认棋局
        self.candidate = None
        self.streak = 0
        self.last_event = {"event": "WAIT_LOCK"}
        self.plan = None              # 当前建议动作：{"kind": "AI"|"FIX", ...}
        self.winner = None

    def reset(self):
        self.ref_grid = ["."] * 9
        self.candidate = None
        self.streak = 0
        self.last_event = {"event": "RESET"}
        self.winner = None
        self.plan = None

    def update(self, board, grid_states, supply_w, supply_b=()):
        if board is None or not board["locked"]:
            self.last_event = {"event": "WAIT_LOCK"}
            self.plan = None
            return self.last_event, None

        my_supply = supply_w if self.robot == "W" else supply_b

        # 首次锁盘：以当前稳态作为初始参考棋局
        if self.ref_grid is None:
            self.ref_grid = list(grid_states)
            self.last_event = {"event": "READY"}
            self._refresh_plan(board, self.ref_grid, my_supply)
            return self.last_event, self.plan

        # 整体 9 格需连续稳定 TURN_SETTLE_FRAMES 帧再触发差分
        if grid_states == self.candidate:
            self.streak += 1
        else:
            self.candidate = list(grid_states)
            self.streak = 1

        if self.streak < TURN_SETTLE_FRAMES:
            return self.last_event, self.plan

        diff = diff_board_states(self.ref_grid, self.candidate)
        if diff["event"] == "IDLE":
            if self.plan is not None and self.plan["kind"] == "AI":
                self._refresh_plan(board, self.ref_grid, my_supply)
            return self.last_event, self.plan

        self.last_event = diff
        if diff["event"] == "RESET":
            self.reset()
            self._refresh_plan(board, self.ref_grid, my_supply)
            return self.last_event, self.plan

        if diff["event"] == "CHEAT_MOVED":
            src_c = board["cells"][diff["to_cell"] - 1]
            dst_c = board["cells"][diff["from_cell"] - 1]
            self.plan = {
                "kind": "FIX",
                "from_cell": diff["to_cell"],
                "to_cell": diff["from_cell"],
                "su": src_c["u"], "sv": src_c["v"],
                "tu": dst_c["u"], "tv": dst_c["v"],
                "cmd": format_pick_cmd(src_c["xm"], src_c["ym"], dst_c["xm"], dst_c["ym"]),
            }
            return self.last_event, self.plan

        self.ref_grid = list(self.candidate)
        self.winner = check_winner(self.ref_grid)
        self.plan = None
        if self.winner is None:
            self._refresh_plan(board, self.ref_grid, my_supply)
        return self.last_event, self.plan

    def _refresh_plan(self, board, grid, supply_w):
        if check_winner(grid) is not None:
            self.plan = None
            return
        cnt_r = sum(1 for c in grid if c == self.robot)
        cnt_h = sum(1 for c in grid if c == self.human)
        robot_turn = (cnt_r <= cnt_h) if self.ai_first else (cnt_r < cnt_h)
        if not robot_turn:
            self.plan = None
            return
        target_cell = choose_ai_move(grid, self.robot)
        if target_cell is None:
            self.plan = None
            return
        dst_c = board["cells"][target_cell - 1]
        # 从盘外可达取子区选第一颗白棋（按 Y 从上到下优先）
        reachable = [p for p in supply_w if p["ok"]]
        if not reachable:
            self.plan = {
                "kind": "AI", "target_cell": target_cell,
                "su": None, "sv": None, "tu": dst_c["u"], "tv": dst_c["v"],
                "cmd": None, "note": "NO_SUPPLY",
            }
            return
        reachable.sort(key=lambda p: p["y"])
        src_p = reachable[0]
        self.plan = {
            "kind": "AI",
            "target_cell": target_cell,
            "supply_id": src_p["id"],
            "su": src_p["x"], "sv": src_p["y"],
            "tu": dst_c["u"], "tv": dst_c["v"],
            "cmd": format_pick_cmd(src_p["xm"], src_p["ym"], dst_c["xm"], dst_c["ym"]),
        }


# ----------------- 阶段 4 已验通的棋盘与白棋底层检测模块 -----------------

def is_purple_pixel(px):
    if isinstance(px, int):
        return False
    r, g, b = px[0], px[1], px[2]
    return (b >= 120) and (r >= 100) and (g >= 60) and ((b - g) >= 20) and ((r - g) >= -12)


def scan_purple_boundary_px(img, rect):
    bx, by, bw, bh = rect
    x0 = max(0, int(bx))
    y0 = max(0, int(by))
    x1 = min(FRAME_WIDTH - 1, int(bx + bw - 1))
    y1 = min(FRAME_HEIGHT - 1, int(by + bh - 1))
    if x1 - x0 < 10 or y1 - y0 < 10:
        return []
    pts = []
    step = SCAN_STEP
    for i in range(SCAN_LINES):
        y = y0 + (y1 - y0) * i // max(1, SCAN_LINES - 1)
        x = x0
        while x < x1:
            if is_purple_pixel(img.get_pixel(x, y)) and is_purple_pixel(img.get_pixel(x + 1, y)):
                pts.append((x, y))
                break
            x += step
        x = x1
        while x > x0:
            if is_purple_pixel(img.get_pixel(x, y)) and is_purple_pixel(img.get_pixel(x - 1, y)):
                pts.append((x, y))
                break
            x -= step
    for i in range(SCAN_LINES):
        x = x0 + (x1 - x0) * i // max(1, SCAN_LINES - 1)
        y = y0
        while y < y1:
            if is_purple_pixel(img.get_pixel(x, y)) and is_purple_pixel(img.get_pixel(x, y + 1)):
                pts.append((x, y))
                break
            y += step
        y = y1
        while y > y0:
            if is_purple_pixel(img.get_pixel(x, y)) and is_purple_pixel(img.get_pixel(x, y - 1)):
                pts.append((x, y))
                break
            y -= step
    return pts


def order_mm_corners_tl_tr_br_bl(mm_corners):
    cx = sum(p[0] for p in mm_corners) * 0.25
    cy = sum(p[1] for p in mm_corners) * 0.25
    items = [(math.atan2(p[1] - cy, p[0] - cx), p) for p in mm_corners]
    items.sort(key=lambda t: t[0], reverse=True)
    target = 0.75 * math.pi
    best_i, best_diff = 0, 1e9
    for i, (ang, _) in enumerate(items):
        diff = abs(ang - target)
        if diff > math.pi:
            diff = 2.0 * math.pi - diff
        if diff < best_diff:
            best_diff, best_i = diff, i
    ordered = items[best_i:] + items[:best_i]
    return [t[1] for t in ordered]


def align_corners_to_prev(prev_mm, new_mm):
    best_shifted, best_cost = new_mm, 1e18
    for shift in range(4):
        cand = new_mm[shift:] + new_mm[:shift]
        cost = sum(dist2d(prev_mm[i], cand[i]) for i in range(4))
        if cost < best_cost:
            best_cost, best_shifted = cost, cand
    max_jump = max(dist2d(prev_mm[i], best_shifted[i]) for i in range(4))
    return best_shifted, max_jump


def fit_min_rect_mm(mm_pts):
    def eval_angle(deg):
        rad = math.radians(deg)
        c, s = math.cos(rad), math.sin(rad)
        min_x = min_y = 1e9
        max_x = max_y = -1e9
        for x, y in mm_pts:
            rx = x * c + y * s
            ry = -x * s + y * c
            if rx < min_x: min_x = rx
            if rx > max_x: max_x = rx
            if ry < min_y: min_y = ry
            if ry > max_y: max_y = ry
        w, h = max_x - min_x, max_y - min_y
        return w * h, w, h, min_x, max_x, min_y, max_y, c, s

    best_deg, best_area = 0.0, 1e18
    for step in range(45):
        deg = step * 2.0
        area = eval_angle(deg)[0]
        if area < best_area:
            best_area, best_deg = area, deg
    best_res = eval_angle(best_deg)
    for k in range(-8, 9):
        res = eval_angle(best_deg + k * 0.25)
        if res[0] < best_res[0]:
            best_res = res
    _, w, h, x0, x1, y0, y1, c, s = best_res
    rect_rot = ((x0, y1), (x1, y1), (x1, y0), (x0, y0))
    corners = [(rx * c - ry * s, rx * s + ry * c) for rx, ry in rect_rot]
    return order_mm_corners_tl_tr_br_bl(corners), w, h


def fit_board_from_merged_blob(img, blobs):
    if not blobs:
        return None, "no_purple"
    ordered = sorted(blobs, key=lambda b: int(b.pixels()), reverse=True)
    last_info, last_reason = None, "no_board"
    for cand in ordered[:4]:
        bcx_m, bcy_m = pixel_to_mm(cand.cx(), cand.cy())
        px_pts = scan_purple_boundary_px(img, (cand.x(), cand.y(), cand.w(), cand.h()))
        if len(px_pts) < 12:
            last_reason = "pts"
            continue
        mm_pts = [pixel_to_mm(u, v) for u, v in px_pts]
        mm_pts = [p for p in mm_pts if p[0] is not None]
        if len(mm_pts) < 12:
            last_reason = "proj"
            continue
        mm_corners, w, h = fit_min_rect_mm(mm_pts)
        s_min, s_max, s_avg = min(w, h), max(w, h), 0.5 * (w + h)
        if s_min < BOARD_SIDE_MIN_MM or s_max > BOARD_SIDE_MAX_MM:
            last_info, last_reason = {"center_mm": (bcx_m, bcy_m), "side_mm": round(s_avg, 1)}, "size"
            continue
        if s_min <= 1e-6 or (s_max / s_min) > BOARD_SQUARE_MAX_RATIO:
            last_info, last_reason = {"center_mm": (bcx_m, bcy_m), "side_mm": round(s_avg, 1)}, "sq"
            continue
        return {
            "mm": mm_corners, "side_mm": round(s_avg, 1),
            "center_mm": (sum(p[0] for p in mm_corners) * 0.25, sum(p[1] for p in mm_corners) * 0.25),
        }, "ok"
    return last_info, last_reason


def bilinear(corners, u, v):
    tl, tr, br, bl = corners
    w00, w10, w11, w01 = (1.0 - u) * (1.0 - v), u * (1.0 - v), u * v, (1.0 - u) * v
    return (
        w00 * tl[0] + w10 * tr[0] + w11 * br[0] + w01 * bl[0],
        w00 * tl[1] + w10 * tr[1] + w11 * br[1] + w01 * bl[1],
    )


def point_in_board_mm(xm, ym, mm_corners, margin_mm=BOARD_EXCLUDE_MARGIN_MM):
    tl, tr, br, bl = mm_corners
    ex, ey = tr[0] - tl[0], tr[1] - tl[1]
    fx, fy = bl[0] - tl[0], bl[1] - tl[1]
    le, lf = math.sqrt(ex * ex + ey * ey), math.sqrt(fx * fx + fy * fy)
    if le < 1e-6 or lf < 1e-6:
        return False
    dx, dy = xm - tl[0], ym - tl[1]
    pe = (dx * ex + dy * ey) / le
    pf = (dx * fx + dy * fy) / lf
    return (-margin_mm <= pe <= le + margin_mm) and (-margin_mm <= pf <= lf + margin_mm)


class BoardLockTracker:
    def __init__(self):
        self.mm = None
        self.locked = False
        self.stable_count = 0
        self.misses = 0

    def update(self, fitted, reason):
        if self.locked:
            if fitted is None:
                self.misses += 1
                if self.misses > BOARD_UNLOCK_MISS_FRAMES:
                    self.mm = None
                    self.locked = False
                    self.stable_count = 0
                return self._build()
            self.misses = 0
            cur_c = (sum(p[0] for p in self.mm) * 0.25, sum(p[1] for p in self.mm) * 0.25)
            new_c = fitted.get("center_mm")
            if new_c and new_c[0] is not None and dist2d(cur_c, new_c) > BOARD_UNLOCK_SHIFT_MM:
                self.locked = False
                self.stable_count = 0
                if reason == "ok":
                    self.mm = [(float(p[0]), float(p[1])) for p in fitted["mm"]]
                return self._build()
            if reason == "ok" and fitted["side_mm"] >= BOARD_LOCK_MIN_SIDE:
                _, jump = align_corners_to_prev(self.mm, fitted["mm"])
                if jump > 10.0:
                    self.locked = False
                    self.stable_count = 0
                    self.mm = [(float(p[0]), float(p[1])) for p in fitted["mm"]]
            return self._build()

        if reason != "ok" or fitted is None:
            self.stable_count = 0
            if self.mm is not None and self.misses < BOARD_HOLD_FRAMES:
                self.misses += 1
            else:
                self.mm = None
            return self._build()

        new_mm = fitted["mm"]
        if self.mm is None:
            self.mm = [(float(p[0]), float(p[1])) for p in new_mm]
            self.stable_count = 1
        else:
            aligned, jump = align_corners_to_prev(self.mm, new_mm)
            if jump > MAX_JUMP_MM:
                self.mm = [(float(p[0]), float(p[1])) for p in new_mm]
                self.stable_count = 1
            else:
                a = SMOOTH_ALPHA
                self.mm = [
                    (self.mm[i][0] * (1.0 - a) + aligned[i][0] * a,
                     self.mm[i][1] * (1.0 - a) + aligned[i][1] * a)
                    for i in range(4)
                ]
                if jump < 3.0 and fitted["side_mm"] >= BOARD_LOCK_MIN_SIDE:
                    self.stable_count += 1
                    if self.stable_count >= BOARD_LOCK_FRAMES:
                        self.locked = True
                else:
                    self.stable_count = 0
        self.misses = 0
        return self._build()

    def _build(self):
        if self.mm is None:
            return None
        px = []
        for xm, ym in self.mm:
            u, v = mm_to_pixel(xm, ym)
            if u is None:
                return None
            px.append((int(round(u)), int(round(v))))
        sides = [dist2d(self.mm[i], self.mm[(i + 1) % 4]) for i in range(4)]
        dx, dy = self.mm[1][0] - self.mm[0][0], self.mm[1][1] - self.mm[0][1]
        cells = []
        idx = 1
        for r in range(3):
            vf = (r + 0.5) / 3.0
            for c in range(3):
                uf = (c + 0.5) / 3.0
                xm, ym = bilinear(self.mm, uf, vf)
                pu, pv = mm_to_pixel(xm, ym)
                ok = (WORK_X_MIN_MM <= xm <= WORK_X_MAX_MM) and (WORK_Y_MIN_MM <= ym <= WORK_Y_MAX_MM)
                cells.append({
                    "cell": idx, "u": int(round(pu)) if pu is not None else 0,
                    "v": int(round(pv)) if pv is not None else 0,
                    "xm": round(xm, 1), "ym": round(ym, 1), "ok": ok,
                })
                idx += 1
        return {
            "px": px, "raw_mm": self.mm,
            "side_mm": round(sum(sides) * 0.25, 1),
            "angle_deg": round(math.degrees(math.atan2(dy, dx)), 1),
            "cells": cells, "locked": self.locked,
        }


def clamp_val(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class AutoLightCalibrator:
    """以空紫格作为天然色卡，实时补偿环境光照亮暗与冷暖色温变化。"""
    def __init__(self):
        self.ref_l = BASE_PURPLE_L
        self.ref_b = BASE_PURPLE_B
        self.initialized = False
        self.delta_l = 0.0
        self.delta_b = 0.0
        self.white_lab = WHITE_LAB
        self.black_lab = BLACK_LAB
        self.cell_white_l = CELL_WHITE_L_MIN
        self.cell_black_l = CELL_BLACK_L_MAX

    def update(self, purple_samples):
        """purple_samples: 当前帧空紫格 (L, A, B) 列表；至少 3 个空紫格才更新基准。"""
        if not AUTO_LIGHT_CAL or len(purple_samples) < 3:
            return
        ls = sorted(s[0] for s in purple_samples)
        bs = sorted(s[2] for s in purple_samples)
        med_l = float(ls[len(ls) // 2])
        med_b = float(bs[len(bs) // 2])
        if not self.initialized:
            self.ref_l = med_l
            self.ref_b = med_b
            self.initialized = True
        else:
            a = LIGHT_EMA_ALPHA
            self.ref_l = self.ref_l * (1.0 - a) + med_l * a
            self.ref_b = self.ref_b * (1.0 - a) + med_b * a

        self.delta_l = clamp_val(self.ref_l - BASE_PURPLE_L, -20.0, 16.0)
        self.delta_b = clamp_val((self.ref_b - BASE_PURPLE_B) * 0.4, -6.0, 6.0)
        dl = int(round(self.delta_l * 0.85))
        db = int(round(self.delta_b))

        w_l_min = int(clamp_val(WHITE_LAB[0] + dl, 58, 90))
        b_l_max = int(clamp_val(BLACK_LAB[1] + dl, 32, 68))
        if b_l_max > w_l_min - 14:
            b_l_max = w_l_min - 14

        self.white_lab = (
            w_l_min, WHITE_LAB[1],
            WHITE_LAB[2], WHITE_LAB[3],
            int(clamp_val(WHITE_LAB[4] + db, -28, -4)),
            int(clamp_val(WHITE_LAB[5] + db, 8, 28)),
        )
        self.black_lab = (
            BLACK_LAB[0], b_l_max,
            BLACK_LAB[2], BLACK_LAB[3],
            int(clamp_val(BLACK_LAB[4] + db, -22, 0)),
            int(clamp_val(BLACK_LAB[5] + db, 4, 16)),
        )
        self.cell_white_l = int(clamp_val(CELL_WHITE_L_MIN + dl, 62, 92))
        self.cell_black_l = int(clamp_val(CELL_BLACK_L_MAX + dl, 32, 68))
        if self.cell_black_l > self.cell_white_l - 14:
            self.cell_black_l = self.cell_white_l - 14


def classify_cell_lab(l_val, a_val, b_val, white_l_min=CELL_WHITE_L_MIN, black_l_max=CELL_BLACK_L_MAX):
    if b_val <= CELL_PURPLE_B_MAX and a_val >= CELL_PURPLE_A_MIN:
        return "."
    if l_val >= white_l_min and abs(a_val) <= CELL_NEUTRAL_A_MAX and b_val >= CELL_PURPLE_B_MAX:
        return "W"
    if l_val <= black_l_max and abs(a_val) <= CELL_NEUTRAL_A_MAX and b_val >= -14:
        return "B"
    return "?"


class CellStateDebouncer:
    def __init__(self):
        self.confirmed = ["."] * 9
        self.pending = ["."] * 9
        self.streak = [0] * 9

    def update(self, raw_states):
        for i in range(9):
            st = raw_states[i]
            if st == "?":
                self.streak[i] = 0
                continue
            if st == self.pending[i]:
                self.streak[i] += 1
            else:
                self.pending[i] = st
                self.streak[i] = 1
            if self.streak[i] >= CELL_STABLE_FRAMES:
                self.confirmed[i] = st
        return list(self.confirmed)


def sample_board_cells(img, board, light_cal=None):
    """采样 9 格中心 LAB；同时收集空紫格样本用于动态光照补偿。"""
    w_min = light_cal.cell_white_l if light_cal is not None else CELL_WHITE_L_MIN
    b_max = light_cal.cell_black_l if light_cal is not None else CELL_BLACK_L_MAX
    raw = []
    purple_samples = []
    for cell in board["cells"]:
        u, v = cell["u"], cell["v"]
        x0 = max(0, min(FRAME_WIDTH - 2 * CELL_ROI_HALF - 1, u - CELL_ROI_HALF))
        y0 = max(0, min(FRAME_HEIGHT - 2 * CELL_ROI_HALF - 1, v - CELL_ROI_HALF))
        try:
            st = img.get_statistics(roi=(x0, y0, 2 * CELL_ROI_HALF + 1, 2 * CELL_ROI_HALF + 1))
            lv, av, bv = st.l_mean(), st.a_mean(), st.b_mean()
            lbl = classify_cell_lab(lv, av, bv, w_min, b_max)
            raw.append(lbl)
            if lbl == ".":
                purple_samples.append((lv, av, bv))
        except Exception:
            raw.append("?")
    if light_cal is not None and purple_samples:
        light_cal.update(purple_samples)
    return raw


def detect_supply_pieces(blobs, board_mm):
    """通用盘外取子区棋子几何筛选（白棋与黑棋共用），返回 (accepted, rejected)。"""
    accepted = []
    rejected = []
    for b in blobs:
        w, h = int(b.w()), int(b.h())
        if w <= 0 or h <= 0:
            continue
        cx, cy, pixels = int(b.cx()), int(b.cy()), int(b.pixels())
        d_min, d_max = (w, h) if w < h else (h, w)
        ratio = float(d_max) / float(d_min)
        fill = float(pixels) / float(w * h)
        xm, ym = pixel_to_mm(cx, cy)
        if xm is None:
            continue
        if board_mm is not None and point_in_board_mm(xm, ym, board_mm):
            continue
        diam = int(round((w + h) * 0.5))
        reason = "ok"
        if pixels < PIXELS_MIN or d_min < DIAM_MIN_PX or d_max > DIAM_MAX_PX:
            reason = "size"
        elif ratio > MAX_ASPECT_RATIO:
            reason = "ratio"
        elif fill < FILL_MIN or fill > FILL_MAX:
            reason = "fill"
        if reason != "ok":
            # 盘外棋槽中多颗黑/白棋因阴影粘连成一根竖条时，按物理间距 (27.5mm) 自动拆分成单颗棋子
            if (
                reason in ("size", "ratio")
                and DIAM_MIN_PX <= w <= DIAM_MAX_PX + 10
                and h > w * 1.55
                and fill >= 0.45
                and pixels >= int(PIXELS_MIN * 1.5)
            ):
                bx, by = int(b.x()), int(b.y())
                _, ym_top = pixel_to_mm(cx, by)
                _, ym_bot = pixel_to_mm(cx, by + h)
                if ym_top is not None and ym_bot is not None:
                    span_mm = abs(ym_top - ym_bot)
                    n_split = max(2, min(MAX_SUPPLY_PIECES, int(round((span_mm - 24.0) / 27.5)) + 1))
                    slot_h = float(h) / float(n_split)
                    sub_r = min(25, max(18, int(round(w * 0.45))))
                    sub_d = sub_r * 2
                    for k in range(n_split):
                        sy = by + (k + 0.5) * slot_h
                        sxm, sym = pixel_to_mm(cx, sy)
                        if sxm is None:
                            continue
                        if board_mm is not None and point_in_board_mm(sxm, sym, board_mm):
                            continue
                        sok = (WORK_X_MIN_MM <= sxm <= WORK_X_MAX_MM) and (WORK_Y_MIN_MM <= sym <= WORK_Y_MAX_MM)
                        accepted.append({
                            "x": float(cx), "y": float(sy), "r": sub_r, "d": sub_d,
                            "xm": sxm, "ym": sym, "ok": sok, "score": 60.0,
                        })
                    continue
            rejected.append({"rect": (int(b.x()), int(b.y()), w, h), "d": diam, "reason": reason})
            continue
        ok = (WORK_X_MIN_MM <= xm <= WORK_X_MAX_MM) and (WORK_Y_MIN_MM <= ym <= WORK_Y_MAX_MM)
        score = 100.0 - abs(ratio - 1.0) * 40.0 - abs(fill - 0.785) * 80.0
        accepted.append({
            "x": float(cx), "y": float(cy), "r": max(1, diam // 2), "d": diam,
            "xm": xm, "ym": ym, "ok": ok, "score": score,
        })
    accepted.sort(key=lambda p: p["score"], reverse=True)
    unique = []
    for p in accepted:
        if any((p["x"] - q["x"]) ** 2 + (p["y"] - q["y"]) ** 2 < (0.65 * (p["r"] + q["r"])) ** 2 for q in unique):
            continue
        unique.append(p)
        if len(unique) >= MAX_SUPPLY_PIECES:
            break
    return unique, rejected


class K230YoloPieceDetector:
    """加载嘉楠在线平台训练的 AnchorBaseDet .kmodel（nncase 2.9.0），在 K230 KPU 上实时检测黑白棋。"""
    def __init__(self, model_dirs=YOLO_MODEL_DIRS, conf_override=YOLO_CONF_THRES, nms_override=YOLO_NMS_THRES):
        import aicube
        import nncase_runtime as nn
        import ujson
        import ulab.numpy as np

        self._aicube = aicube
        self._nn = nn
        self._np = np
        self.ready = False
        self.root_path = None
        self.kpu = None
        self.ai2d_builder = None
        self.ai2d_out_tensor = None
        self.labels = ["white", "black"]
        self.img_size = [320, 320]
        self.frame_size = [FRAME_WIDTH, FRAME_HEIGHT]
        self.strides = [8, 16, 32]
        self.anchors = []
        self.num_classes = 2
        self.conf_thres = conf_override
        self.nms_thres = nms_override
        self.nms_option = False

        def _is_chess_cfg(path):
            try:
                with open(path, "r") as f:
                    c = ujson.load(f)
                cats = [str(x).lower() for x in c.get("categories", [])]
                return ("white" in cats) and ("black" in cats)
            except Exception:
                return False

        cfg_path = None
        # 先查常见路径，找不到则自动递归搜索 /sdcard 与 /data（只认含 white & black 的棋子模型，跳过出厂障碍物等无关模型）
        search_dirs = list(model_dirs) + ["/sdcard/", "/data/"]
        for d in search_dirs:
            p = d + "deploy_config.json"
            if _is_chess_cfg(p):
                self.root_path = d
                cfg_path = p
                break
        if cfg_path is None:
            def _scan_dir(base, depth):
                if depth <= 0:
                    return None, None
                try:
                    entries = os.listdir(base)
                except OSError:
                    return None, None
                if "deploy_config.json" in entries:
                    b = base if base.endswith("/") else (base + "/")
                    cp = b + "deploy_config.json"
                    if _is_chess_cfg(cp):
                        return b, cp
                for name in entries:
                    if name.startswith(".") or name in ("app", "examples", "stage01", "chess_yolo_ds"):
                        continue
                    sub = (base.rstrip("/") + "/" + name)
                    r, cp = _scan_dir(sub, depth - 1)
                    if cp is not None:
                        return r, cp
                return None, None
            for root_d in ("/sdcard", "/data"):
                r, cp = _scan_dir(root_d, 3)
                if cp is not None:
                    self.root_path, cfg_path = r, cp
                    break
        if cfg_path is None:
            try:
                sd_ls = os.listdir("/sdcard")
            except OSError:
                sd_ls = []
            print("YOLO SKIP: chess deploy_config.json (white/black) not found! /sdcard contains:", sd_ls)
            return

        with open(cfg_path, "r") as f:
            cfg = ujson.load(f)
        self.labels = cfg.get("categories", ["white", "black"])
        self.num_classes = int(cfg.get("num_classes", len(self.labels)))
        self.img_size = list(cfg.get("img_size", [320, 320]))
        self.conf_thres = float(conf_override if conf_override is not None else cfg.get("confidence_threshold", 0.4))
        self.nms_thres = float(nms_override if nms_override is not None else cfg.get("nms_threshold", 0.45))
        self.nms_option = bool(cfg.get("nms_option", False))
        anc = cfg.get("anchors", [])
        if len(anc) == 3:
            self.anchors = anc[0] + anc[1] + anc[2]
        kmodel_path = self.root_path + cfg["kmodel_path"]

        # Letterbox 等比例缩放 + 114 灰边填充（与官方 det_video_1_2_2.py 完全一致）
        rw = float(self.img_size[0]) / float(self.frame_size[0])
        rh = float(self.img_size[1]) / float(self.frame_size[1])
        ratio = rw if rw < rh else rh
        new_w = int(ratio * self.frame_size[0])
        new_h = int(ratio * self.frame_size[1])
        dw = (self.img_size[0] - new_w) / 2.0
        dh = (self.img_size[1] - new_h) / 2.0
        top = int(round(dh - 0.1))
        bottom = int(round(dh + 0.1))
        left = int(round(dw - 0.1))
        right = int(round(dw - 0.1))

        self.kpu = nn.kpu()
        self.kpu.load_kmodel(kmodel_path)
        ai2d = nn.ai2d()
        ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
        ai2d.set_pad_param(True, [0, 0, 0, 0, top, bottom, left, right], 0, [114, 114, 114])
        ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
        self.ai2d_builder = ai2d.build(
            [1, 3, self.frame_size[1], self.frame_size[0]],
            [1, 3, self.img_size[1], self.img_size[0]],
        )
        out_buf = np.ones((1, 3, self.img_size[1], self.img_size[0]), dtype=np.uint8)
        self.ai2d_out_tensor = nn.from_numpy(out_buf)
        self.ready = True
        print("YOLO READY:", kmodel_path, "labels=", self.labels, "size=", self.img_size)

    def detect(self, rgb888p_img):
        """返回 [(cls_char, score, cx, cy, r), ...]，cls_char 为 'W' 或 'B'。"""
        if not self.ready or rgb888p_img is None:
            return []
        ai2d_in = self._nn.from_numpy(rgb888p_img.to_numpy_ref())
        self.ai2d_builder.run(ai2d_in, self.ai2d_out_tensor)
        self.kpu.set_input_tensor(0, self.ai2d_out_tensor)
        self.kpu.run()
        results = []
        for i in range(self.kpu.outputs_size()):
            out_t = self.kpu.get_output_tensor(i)
            arr = out_t.to_numpy()
            arr = arr.reshape((arr.shape[0] * arr.shape[1] * arr.shape[2] * arr.shape[3]))
            del out_t
            results.append(arr)
        del ai2d_in

        det_boxes = self._aicube.anchorbasedet_post_process(
            results[0], results[1], results[2],
            self.img_size, self.frame_size, self.strides,
            self.num_classes, self.conf_thres, self.nms_thres,
            self.anchors, self.nms_option,
        )
        out = []
        if det_boxes:
            for b in det_boxes:
                cid = int(b[0])
                score = float(b[1])
                x1, y1, x2, y2 = float(b[2]), float(b[3]), float(b[4]), float(b[5])
                cx = (x1 + x2) * 0.5
                cy = (y1 + y2) * 0.5
                r = max(12, min(32, int(round(((x2 - x1) + (y2 - y1)) * 0.25))))
                lbl = self.labels[cid] if 0 <= cid < len(self.labels) else ""
                ch = "W" if "white" in lbl.lower() else ("B" if "black" in lbl.lower() else "")
                if ch:
                    out.append((ch, score, cx, cy, r))
        return out

    def deinit(self):
        try:
            self.ai2d_out_tensor = None
            self.ai2d_builder = None
            self.kpu = None
            gc.collect()
            self._nn.shrink_memory_pool()
        except Exception:
            pass


def split_yolo_detections(yolo_dets, board):
    """将 YOLO 检测到的全部黑白棋分配到：① 9 宫格盘面状态；② 盘外白棋列表；③ 盘外黑棋列表。"""
    raw_grid = ["."] * 9
    cell_scores = [-1.0] * 9
    w_dets = []
    b_dets = []
    board_mm = board["raw_mm"] if board is not None else None
    cells = board["cells"] if board is not None else None

    for ch, score, cx, cy, r in yolo_dets:
        # 过滤掉 ROI 外极边缘的误检
        if not (ROI[0] <= cx <= ROI[0] + ROI[2] and ROI[1] <= cy <= ROI[1] + ROI[3]):
            continue
        xm, ym = pixel_to_mm(cx, cy)
        if xm is None:
            continue
        if board_mm is not None and point_in_board_mm(xm, ym, board_mm, margin_mm=3.0):
            # 找最近的棋盘格
            best_i = -1
            best_d = YOLO_CELL_MATCH_MM
            for idx, cell in enumerate(cells):
                d = dist2d((xm, ym), (cell["xm"], cell["ym"]))
                if d < best_d:
                    best_d = d
                    best_i = idx
            if best_i >= 0 and score > cell_scores[best_i]:
                raw_grid[best_i] = ch
                cell_scores[best_i] = score
        else:
            ok = (WORK_X_MIN_MM <= xm <= WORK_X_MAX_MM) and (WORK_Y_MIN_MM <= ym <= WORK_Y_MAX_MM)
            item = {
                "x": float(cx), "y": float(cy), "r": r, "d": r * 2,
                "xm": xm, "ym": ym, "ok": ok, "score": score * 100.0,
            }
            if ch == "W":
                w_dets.append(item)
            else:
                b_dets.append(item)
    def _dedup_supply(dets):
        dets.sort(key=lambda p: p["score"], reverse=True)
        out = []
        for p in dets:
            if any(dist2d((p["xm"], p["ym"]), (q["xm"], q["ym"])) < YOLO_DEDUP_MM for q in out):
                continue
            out.append(p)
            if len(out) >= MAX_SUPPLY_PIECES:
                break
        return out

    return raw_grid, _dedup_supply(w_dets), _dedup_supply(b_dets)


class SupplyTracker:
    def __init__(self):
        self.tracks = []
        self.next_id = 1

    def update(self, detections):
        old = self.tracks
        used, updated, visible = set(), [], []
        max_d2 = SUPPLY_MATCH_DIST_PX * SUPPLY_MATCH_DIST_PX
        a = SUPPLY_SMOOTH_ALPHA
        for piece in detections:
            best, best_d2 = None, max_d2 + 1
            for i, tr in enumerate(old):
                if i in used:
                    continue
                dx = tr["piece"]["x"] - piece["x"]
                dy = tr["piece"]["y"] - piece["y"]
                d2 = dx * dx + dy * dy
                if d2 <= max_d2 and d2 < best_d2:
                    best, best_d2 = i, d2
            if best is None:
                tr = {"id": self.next_id, "streak": 1, "misses": 0, "confirmed": False, "piece": dict(piece)}
                self.next_id += 1
            else:
                used.add(best)
                tr = old[best]
                prev = tr["piece"]
                tr["streak"] += 1
                tr["misses"] = 0
                if tr["streak"] >= SUPPLY_STABLE_FRAMES:
                    tr["confirmed"] = True
                sm = dict(prev)
                sm["ok"] = piece["ok"]
                if best_d2 > SUPPLY_DEADBAND_PX * SUPPLY_DEADBAND_PX:
                    sm["x"] = prev["x"] * (1.0 - a) + piece["x"] * a
                    sm["y"] = prev["y"] * (1.0 - a) + piece["y"] * a
                    sm["r"] = int(round(prev["r"] * (1.0 - a) + piece["r"] * a))
                    sm["xm"] = prev["xm"] * (1.0 - a) + piece["xm"] * a
                    sm["ym"] = prev["ym"] * (1.0 - a) + piece["ym"] * a
                tr["piece"] = sm
            updated.append(tr)
            if tr["confirmed"]:
                visible.append(self._export(tr))
        for i, tr in enumerate(old):
            if i not in used:
                tr["misses"] += 1
                if tr["confirmed"] and tr["misses"] <= SUPPLY_HOLD_MISSES:
                    updated.append(tr)
                    visible.append(self._export(tr))
                elif not tr["confirmed"] and tr["misses"] <= 1:
                    tr["streak"] = 0
                    updated.append(tr)
        self.tracks = updated
        visible.sort(key=lambda p: p["id"])
        return visible

    def _export(self, tr):
        p = tr["piece"]
        return {
            "id": tr["id"], "x": int(round(p["x"])), "y": int(round(p["y"])),
            "r": p["r"], "d": p["d"], "xm": round(p["xm"], 1), "ym": round(p["ym"], 1), "ok": p["ok"],
        }


def draw_overlay(img, board, grid_states, supply_w, supply_b, b_rej, ctrl, light_cal, fps, yolo_on=False):
    img.draw_rectangle(ROI[0], ROI[1], ROI[2], ROI[3], color=(255, 60, 60), thickness=2)

    if DEBUG_BLACK:
        for item in b_rej:
            rx, ry, rw, rh = item["rect"]
            img.draw_rectangle(rx, ry, rw, rh, color=(255, 190, 0), thickness=1)
            img.draw_string_advanced(max(0, min(FRAME_WIDTH - 80, rx)), max(24, ry - 13),
                                     11, "B:%s d%d" % (item["reason"], item["d"]), color=(255, 190, 0))

    if board is not None:
        pts = board["px"]
        edge_col = (0, 255, 255) if board["locked"] else (0, 255, 120)
        for i in range(4):
            p1, p2 = pts[i], pts[(i + 1) % 4]
            img.draw_line(p1[0], p1[1], p2[0], p2[1], color=edge_col, thickness=2)
        for i, cell in enumerate(board["cells"]):
            st = grid_states[i]
            u, v = cell["u"], cell["v"]
            if st == "W":
                img.draw_circle(u, v, 17, color=(0, 255, 120), thickness=2)
                img.draw_string_advanced(u - 12, max(24, v - 8), 14, "%dW" % cell["cell"], color=(0, 255, 120))
            elif st == "B":
                img.draw_circle(u, v, 17, color=(255, 120, 0), thickness=2)
                img.draw_string_advanced(u - 12, max(24, v - 8), 14, "%dB" % cell["cell"], color=(255, 120, 0))
            else:
                img.draw_cross(u, v, color=(0, 220, 255), size=4)
                img.draw_string_advanced(u + 4, max(24, v - 8), 13, str(cell["cell"]), color=(0, 220, 255))

    for p in supply_w:
        c = (0, 200, 255) if p["ok"] else (255, 80, 80)
        img.draw_circle(p["x"], p["y"], p["r"], color=c, thickness=2)
        img.draw_cross(p["x"], p["y"], color=c, size=4)
        tx = max(0, min(FRAME_WIDTH - 120, p["x"] - p["r"]))
        ty = max(24, p["y"] - p["r"] - 14)
        img.draw_string_advanced(tx, ty, 11, "SW(%.0f,%.0f)" % (p["xm"], p["ym"]), color=c)

    for p in supply_b:
        c = (255, 130, 0) if p["ok"] else (255, 60, 60)
        img.draw_circle(p["x"], p["y"], p["r"], color=c, thickness=2)
        img.draw_cross(p["x"], p["y"], color=c, size=4)
        tx = max(0, min(FRAME_WIDTH - 120, p["x"] - p["r"]))
        ty = max(24, p["y"] - p["r"] - 14)
        img.draw_string_advanced(tx, ty, 11, "SB(%.0f,%.0f)" % (p["xm"], p["ym"]), color=c)

    plan = ctrl.plan
    if plan is not None and plan.get("su") is not None:
        col = (255, 50, 50) if plan["kind"] == "FIX" else (255, 230, 0)
        img.draw_line(plan["su"], plan["sv"], plan["tu"], plan["tv"], color=col, thickness=3)
        img.draw_circle(plan["tu"], plan["tv"], 10, color=col, thickness=2)

    img.draw_rectangle(0, 0, FRAME_WIDTH, 22, color=(0, 0, 0), fill=True)
    if ctrl.pending is not None:
        status = "WAIT:%s" % ctrl.pending["cmd"]
    elif board is not None and board["locked"]:
        status = "LOCK"
    else:
        status = "FIND"
    mode_tag = "YOLO" if yolo_on else "CV"
    hdr = "%s|%s|SW:%d SB:%d FPS:%.1f|%s" % (
        status, mode_tag, len(supply_w), len(supply_b), fps,
        ctrl.last_rx[:18] if ctrl.last_rx else "UART_RDY",
    )
    img.draw_string_advanced(4, 2, 13, hdr, color=(255, 255, 255))


def cleanup(sensor, display_ready, media_ready, uart):
    for fn in ([sensor.stop] if sensor is not None else []) + ([Display.deinit] if display_ready else []) + ([uart.deinit] if uart is not None else []):
        try:
            fn()
        except Exception as exc:
            print("CLEANUP:", exc)
    try:
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
    except Exception:
        pass
    if media_ready:
        try:
            MediaManager.deinit()
        except Exception as exc:
            print("CLEANUP:", exc)


def main():
    board_tracker = BoardLockTracker()
    cell_debouncer = CellStateDebouncer()
    supply_w_tracker = SupplyTracker()
    supply_b_tracker = SupplyTracker()
    light_cal = AutoLightCalibrator()
    ctrl = UartGameController()
    sensor, uart, yolo_det = None, None, None
    display_ready = media_ready = False
    rx_buf = ""
    try:
        print("STAGE06_UART: HMI+STM32 USART3 bridge (UART=%s, baud=%d, YOLO=%s)" % (UART_ENABLE, UART_BAUDRATE, USE_YOLO_PIECES))
        if USE_YOLO_PIECES:
            try:
                yolo_det = K230YoloPieceDetector()
                if not yolo_det.ready:
                    yolo_det = None
            except Exception as exc:
                print("YOLO INIT FALLBACK:", exc)
                yolo_det = None

        sensor = Sensor(id=SENSOR_ID)
        sensor.reset()
        sensor.set_framesize(width=FRAME_WIDTH, height=FRAME_HEIGHT, chn=CAM_CHN_ID_0)
        sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
        if yolo_det is not None:
            sensor.set_framesize(width=FRAME_WIDTH, height=FRAME_HEIGHT, chn=CAM_CHN_ID_2)
            sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_2)
        sensor.set_hmirror(HMIRROR)
        sensor.set_vflip(VFLIP)
        display_type = Display.ST7701 if DISPLAY_MODE == "LCD" else Display.VIRT
        Display.init(display_type, width=FRAME_WIDTH, height=FRAME_HEIGHT, to_ide=True)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()
        if UART_ENABLE:
            from machine import FPIOA, UART
            fpioa = FPIOA()
            fpioa.set_function(UART_TX_PIN, FPIOA.UART1_TXD)
            fpioa.set_function(UART_RX_PIN, FPIOA.UART1_RXD)
            uart = UART(
                UART.UART1,
                baudrate=UART_BAUDRATE,
                bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE,
                stop=UART.STOPBITS_ONE,
            )
            print("UART1 READY: TX=IO%d RX=IO%d %d 8N1" % (UART_TX_PIN, UART_RX_PIN, UART_BAUDRATE))

        clock = time.clock()
        frame = 0
        last_report = time.ticks_ms()
        last_beacon = time.ticks_ms()
        while True:
            os.exitpoint()
            clock.tick()
            try:
                img = sensor.snapshot(chn=CAM_CHN_ID_0)
                rgb888p_img = sensor.snapshot(chn=CAM_CHN_ID_2) if yolo_det is not None else None
            except RuntimeError as exc:
                print("SNAP RETRY:", exc)
                time.sleep_ms(20)
                continue
            frame += 1
            now = time.ticks_ms()
            board = None
            grid_states = ["."] * 9
            supply_w, supply_b, b_rej = [], [], []
            want_ping = False

            # 0) 读取 STM32 发来的串口指令行（直接非阻塞 read，避免部分固件 uart.any() 恒为 0）
            if uart is not None:
                raw = uart.read()
                if raw:
                    if isinstance(raw, bytes):
                        chunk = raw.decode("ascii", "ignore")
                    else:
                        chunk = str(raw)
                    print("UART RX:", repr(chunk))
                    rx_buf += chunk
                    if len(rx_buf) > 256:
                        rx_buf = rx_buf[-128:]
                    while "\n" in rx_buf:
                        line, rx_buf = rx_buf.split("\n", 1)
                        res = ctrl.enqueue_line(line, now)
                        if res == "PONG_NOW":
                            want_ping = True
                        elif res is not None:
                            uart.write((res + "\r\n").encode("ascii"))
                            print("UART TX:", res)

            if frame > WARMUP_FRAMES:
                # 1) 棋盘检测：锁盘后仅每 15 帧重检一次
                if board_tracker.locked and (frame % 15 != 0):
                    board = board_tracker._build()
                else:
                    p_blobs = img.find_blobs(
                        [BOARD_PURPLE_LAB], roi=ROI,
                        x_stride=3, y_stride=3,
                        pixels_threshold=BOARD_PIXELS_MIN, area_threshold=BOARD_PIXELS_MIN,
                        merge=True, margin=BOARD_MERGE_MARGIN,
                    )
                    fitted, reason = fit_board_from_merged_blob(img, p_blobs)
                    board = board_tracker.update(fitted, reason)

                if yolo_det is not None:
                    # 2A) K230 KPU YOLO 模式：盘内 9 格 + 盘外黑白棋全部由自训 .kmodel 一次检出！
                    yolo_dets = yolo_det.detect(rgb888p_img)
                    rgb888p_img = None
                    raw_grid, w_dets, b_dets = split_yolo_detections(yolo_dets, board)
                    if board is not None:
                        grid_states = cell_debouncer.update(raw_grid)
                    supply_w = supply_w_tracker.update(w_dets)
                    supply_b = supply_b_tracker.update(b_dets)
                else:
                    if board is not None:
                        grid_states = cell_debouncer.update(sample_board_cells(img, board, light_cal))

                    # 2B) 备用模式：传统 find_blobs（已彻底移除固定定槽）
                    board_mm = board["raw_mm"] if board is not None else None
                    all_blobs = img.find_blobs(
                        [light_cal.white_lab, light_cal.black_lab], roi=ROI,
                        x_stride=2, y_stride=2,
                        pixels_threshold=PIXELS_MIN, area_threshold=PIXELS_MIN, merge=False,
                    )
                    w_blobs = [b for b in all_blobs if (b.code() & 1)]
                    b_blobs = [b for b in all_blobs if (b.code() & 2)]

                    w_dets, _ = detect_supply_pieces(w_blobs, board_mm)
                    supply_w = supply_w_tracker.update(w_dets)

                    b_dets, b_rej = detect_supply_pieces(b_blobs, board_mm)
                    supply_b = supply_b_tracker.update(b_dets)

                # 3) 处理挂起的 STM32 视觉/AI 请求
                reply = ctrl.poll(board, grid_states, supply_w, supply_b, now, immediate_ping=want_ping)
                if reply is not None:
                    print("UART TX:", reply)
                    if uart is not None:
                        uart.write((reply + "\r\n").encode("ascii"))
            elif want_ping:
                reply = "PONG 000000000 0 0"
                if uart is not None:
                    uart.write((reply + "\r\n").encode("ascii"))

            fps = clock.fps()
            draw_overlay(img, board, grid_states, supply_w, supply_b, b_rej, ctrl, light_cal, fps, yolo_det is not None)
            Display.show_image(img)

            if time.ticks_diff(now, last_beacon) >= 2000 and uart is not None and ctrl.pending is None:
                bstr = grid_to_hmi_str(grid_states) if board is not None else "000000000"
                uart.write(("PONG %s %d %d\r\n" % (bstr, len(supply_w), len(supply_b))).encode("ascii"))
                last_beacon = now

            if time.ticks_diff(now, last_report) >= REPORT_INTERVAL_MS:
                print("S06", json.dumps({
                    "frame": frame, "fps": round(fps, 1),
                    "grid": grid_to_hmi_str(grid_states) if board else None,
                    "sw": len(supply_w), "sb": len(supply_b),
                    "rx": ctrl.last_rx, "tx": ctrl.last_tx,
                }))
                last_report = now

            if frame % 30 == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("STAGE06_UART STOPPED")
    except Exception as exc:
        sys.print_exception(exc)
        raise
    finally:
        if yolo_det is not None:
            yolo_det.deinit()
        cleanup(sensor, display_ready, media_ready, uart)


if __name__ == "__main__":
    main()
