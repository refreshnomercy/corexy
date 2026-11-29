/* 三子棋业务后端：
 *   - 通过 HMI_ChessBind() 接收串口屏的摆子、开局、落子确认与取消回调；
 *   - 通过 USART3 (PB10/PB11, 115200 8N1) 与 K230 阶段 6 通信获取坐标、核验棋局与纠错指令；
 *   - 驱动 CoreXY + 升降舵机 + 电磁铁完成非阻塞抓放，并回传 HMI_ChessPublish()。
 */
#include "chess.h"
#include "hmi.h"
#include "usart.h"
#include "corexy.h"
#include "motion.h"
#include "servo.h"
#include "magnet.h"
#include "bt.h"
#include <stdio.h>
#include <string.h>

#define CHESS_TRAVEL_FEED      45.0f  /* mm/s 空载快速移动（Motion_SubmitXY 上限 50.0f） */
#define CHESS_CARRY_FEED       40.0f  /* mm/s 吸棋搬运速度 */
#define CHESS_PARK_X_MM        80.0f  /* 拍照避让停泊点 X（居中） */
#define CHESS_PARK_Y_MM         2.0f  /* 拍照避让停泊点 Y（最底边，完全在 K230 ROI 外） */
#define CHESS_PARK_CLEAR_Y_MM  10.0f  /* Y <= 此值视为已在视觉区外，无需重复避让 */
#define CHESS_EDGE_SNAP_MM     22.0f  /* 盘外取子（非纠错）距离左右限位 <=22mm 时强制贴紧极限边缘下落 */
#define CHESS_EDGE_COMP_MM      5.0f  /* 边缘偏心吸子落棋反向补偿(mm)：左取子落子+5mm，右取子落子-5mm */
#define CHESS_MAG_GRAB_MS     350u    /* 电磁铁落底后吸合保持时间 */
#define CHESS_MAG_RELEASE_MS  250u    /* 电磁铁消磁释放等待 */
#define CHESS_SERVO_DOWN_US   500u    /* 抓放棋子时的舵机下降脉宽 (us) */
#define CHESS_SERVO_SWEEP_MS  550u    /* 大行程升降 (2250<->500us) 到位等待 */
#define CHESS_K230_TIMEOUT_MS 8000u   /* 等待 K230 应答超时 */
#define CHESS_RX_CAP          128u
#define CHESS_LINE_CAP         96u

typedef enum
{
    CHESS_MODE_IDLE = 0,
    CHESS_MODE_PLACE,
    CHESS_MODE_GAME
} ChessMode_t;

typedef enum
{
    CHESS_ST_IDLE = 0,
    CHESS_ST_PRE_PARK,       /* 请求 K230 前先将龙门移到相机 ROI 外 */
    CHESS_ST_WAIT_K230,      /* 已发送请求，等待 K230 应答 */
    CHESS_ST_PICKING,        /* 正在执行抓放动作（含末尾避让） */
    CHESS_ST_WAIT_PLAYER     /* 等待玩家落子并点击「我已落子」 */
} ChessState_t;

typedef enum
{
    PICK_IDLE = 0,
    PICK_LIFT_INIT,
    PICK_MOVE_SRC,
    PICK_DOWN_SRC,
    PICK_MAG_ON,
    PICK_UP_SRC,
    PICK_MOVE_DST,
    PICK_DOWN_DST,
    PICK_MAG_OFF,
    PICK_UP_DST,
    PICK_PARK,
    PICK_DONE
} PickPhase_t;

typedef enum
{
    REQ_NONE = 0,
    REQ_PLACE,
    REQ_START,
    REQ_CHECK,
    REQ_DONE
} K230ReqKind_t;

static uint8_t s_rx_buf[CHESS_RX_CAP];
static volatile uint16_t s_rx_head, s_rx_tail, s_rx_len;
static volatile uint32_t s_rx_byte_cnt, s_rx_err_cnt;
static char s_line[CHESS_LINE_CAP];
static uint8_t s_line_len;
static uint8_t s_k230_linked;
static uint32_t s_ping_tick;
static uint32_t s_ping_cnt;

static struct
{
    ChessMode_t mode;
    ChessState_t state;
    PickPhase_t pick;
    K230ReqKind_t req_kind;
    uint8_t sid;
    uint8_t seq;
    uint8_t cells[9];
    /* Place 任务参数 */
    uint8_t place_total;
    uint8_t place_idx;
    uint8_t place_color[4];
    uint8_t place_cell[4];
    /* Game 任务参数 */
    uint8_t game_who;
    uint8_t game_first;
    uint8_t is_fix_move;
    /* 当前抓放坐标 (mm) */
    float sx, sy, tx, ty;
    uint32_t phase_tick;
    uint32_t req_tick;
    uint32_t step_start_tick;
    int32_t last_step_ms;
} s_c;

/* ===== USART3 (K230) 收发 ===== */
static void k230_rx_clear(void)
{
    uint32_t lock = __get_PRIMASK();
    __disable_irq();
    s_rx_head = s_rx_tail = s_rx_len = 0u;
    __set_PRIMASK(lock);
    s_line_len = 0u;
}

static void k230_send(const char *cmd)
{
    size_t len = strlen(cmd);
    if (len > 0u)
        (void)HAL_UART_Transmit(&huart3, (uint8_t *)cmd, (uint16_t)len, 50u);
    BT_Puts("K230 TX: ");
    BT_Puts(cmd);
    BT_NewLine();
}

static uint8_t k230_next_seq(void)
{
    s_c.seq++;
    if (s_c.seq == 0u) s_c.seq = 1u;
    return s_c.seq;
}

static uint8_t parse_board9(const char *str, uint8_t out[9])
{
    uint8_t i;
    if (!str || strlen(str) < 9u) return 0u;
    for (i = 0u; i < 9u; ++i)
    {
        if (str[i] < '0' || str[i] > '2') return 0u;
        out[i] = (uint8_t)(str[i] - '0');
    }
    return 1u;
}

static uint8_t chess_hw_ready(void)
{
    return corexy_is_calibrated() && corexy_is_enabled() &&
           !corexy_watch_stalled() && !Servo_BootLiftPending();
}

static void chess_abort_error(const char *reason)
{
    uint8_t sid = s_c.sid;
    uint8_t err_state = (s_c.mode == CHESS_MODE_PLACE) ?
                        (uint8_t)HMI_CHESS_PLACE_ERROR : (uint8_t)HMI_CHESS_GAME_ERROR;
    uint8_t step = (s_c.mode == CHESS_MODE_PLACE) ? (uint8_t)(s_c.place_idx + 1u) : 0u;

    Magnet_Set(0u);
    (void)Servo_MoveToLimit(0u);
    BT_Puts("CHESS ERR: ");
    BT_Puts(reason);
    BT_NewLine();
    s_c.mode = CHESS_MODE_IDLE;
    s_c.state = CHESS_ST_IDLE;
    s_c.pick = PICK_IDLE;
    s_c.req_kind = REQ_NONE;
    if (sid != 0u)
        (void)HMI_ChessPublish(sid, s_c.cells, err_state, -1, step);
}

static void chess_send_pending_request(void)
{
    char buf[48];
    uint8_t seq = k230_next_seq();

    if (s_c.req_kind == REQ_PLACE)
    {
        (void)snprintf(buf, sizeof(buf), "PLACE %u %u %u\r\n",
                       (unsigned)seq,
                       (unsigned)s_c.place_color[s_c.place_idx],
                       (unsigned)s_c.place_cell[s_c.place_idx]);
    }
    else if (s_c.req_kind == REQ_START)
    {
        (void)snprintf(buf, sizeof(buf), "START %u %u %u\r\n",
                       (unsigned)seq, (unsigned)s_c.game_who, (unsigned)s_c.game_first);
    }
    else if (s_c.req_kind == REQ_CHECK)
    {
        (void)snprintf(buf, sizeof(buf), "CHECK %u\r\n", (unsigned)seq);
    }
    else if (s_c.req_kind == REQ_DONE)
    {
        (void)snprintf(buf, sizeof(buf), "DONE %u\r\n", (unsigned)seq);
    }
    else
    {
        return;
    }

    s_c.state = CHESS_ST_WAIT_K230;
    s_c.req_tick = HAL_GetTick();
    k230_send(buf);
}

static void chess_request_after_park(K230ReqKind_t kind)
{
    float x = 0.0f, y = 0.0f;
    s_c.req_kind = kind;
    corexy_get_pos(&x, &y);
    if (y > CHESS_PARK_CLEAR_Y_MM)
    {
        Magnet_Set(0u);
        (void)Servo_MoveToLimit(0u);
        s_c.state = CHESS_ST_PRE_PARK;
        s_c.pick = PICK_LIFT_INIT;
    }
    else
    {
        chess_send_pending_request();
    }
}

static void chess_start_pick(float sx, float sy, float tx, float ty)
{
    float xm = 0.0f, ym = 0.0f;
    corexy_get_area(&xm, &ym);
    /* 盘外取子（MOVE）：强制贴紧左右极限边缘（X=0 或 X=xm）下落吸子，
     * 并因偏心吸取对落子点 tx 做反向补偿（左取子落子 +5mm，右取子落子 -5mm）；
     * 违规纠错（FIX）是在棋盘内取子，保持精确原坐标不贴边也不补偿。 */
    if (!s_c.is_fix_move && xm > 2.0f * CHESS_EDGE_SNAP_MM)
    {
        if (sx <= CHESS_EDGE_SNAP_MM)
        {
            sx = 0.0f;
            tx += CHESS_EDGE_COMP_MM;
        }
        else if (sx >= xm - CHESS_EDGE_SNAP_MM)
        {
            sx = xm;
            tx -= CHESS_EDGE_COMP_MM;
        }
    }
    if (sx < 0.0f) sx = 0.0f;
    if (sy < 0.0f) sy = 0.0f;
    if (tx < 0.0f) tx = 0.0f;
    if (ty < 0.0f) ty = 0.0f;
    if (sx > xm) sx = xm;
    if (sy > ym) sy = ym;
    if (tx > xm) tx = xm;
    if (ty > ym) ty = ym;

    s_c.sx = sx;
    s_c.sy = sy;
    s_c.tx = tx;
    s_c.ty = ty;
    s_c.state = CHESS_ST_PICKING;
    s_c.pick = PICK_LIFT_INIT;
    s_c.step_start_tick = HAL_GetTick();
    Magnet_Set(0u);
    (void)Servo_MoveToLimit(0u);
}

/* ===== 非阻塞抓放子状态机 ===== */
static void chess_poll_pick(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_c.pick)
    {
    case PICK_LIFT_INIT:
        if (!Servo_IsSettled()) return;
        if (!Motion_SubmitXY(s_c.sx, s_c.sy, CHESS_TRAVEL_FEED, "CHESS"))
        {
            chess_abort_error("move src rejected");
            return;
        }
        s_c.pick = PICK_MOVE_SRC;
        break;

    case PICK_MOVE_SRC:
        if (Motion_IsBusy() || !Servo_IsSettled()) return;
        Magnet_Set(1u);
        BT_Tag("CHESS MAG ON (PA1=1)");
        if (Servo_CalibratePulse(CHESS_SERVO_DOWN_US) != HAL_OK) { chess_abort_error("servo down src"); return; }
        s_c.phase_tick = now;
        s_c.pick = PICK_DOWN_SRC;
        break;

    case PICK_DOWN_SRC:
        if (now - s_c.phase_tick < CHESS_SERVO_SWEEP_MS) return;
        Magnet_Set(1u);
        s_c.phase_tick = now;
        s_c.pick = PICK_MAG_ON;
        break;

    case PICK_MAG_ON:
        if (now - s_c.phase_tick < CHESS_MAG_GRAB_MS) return;
        if (Servo_MoveToLimit(0u) != HAL_OK) { chess_abort_error("servo up src"); return; }
        s_c.phase_tick = now;
        s_c.pick = PICK_UP_SRC;
        break;

    case PICK_UP_SRC:
        if (now - s_c.phase_tick < CHESS_SERVO_SWEEP_MS) return;
        if (!Motion_SubmitXY(s_c.tx, s_c.ty, CHESS_CARRY_FEED, "CHESS"))
        {
            chess_abort_error("move dst rejected");
            return;
        }
        s_c.pick = PICK_MOVE_DST;
        break;

    case PICK_MOVE_DST:
        if (Motion_IsBusy() || !Servo_IsSettled()) return;
        if (Servo_CalibratePulse(CHESS_SERVO_DOWN_US) != HAL_OK) { chess_abort_error("servo down dst"); return; }
        s_c.phase_tick = now;
        s_c.pick = PICK_DOWN_DST;
        break;

    case PICK_DOWN_DST:
        if (now - s_c.phase_tick < CHESS_SERVO_SWEEP_MS) return;
        Magnet_Set(0u);
        BT_Tag("CHESS MAG OFF (PA1=0)");
        s_c.phase_tick = now;
        s_c.pick = PICK_MAG_OFF;
        break;

    case PICK_MAG_OFF:
        if (now - s_c.phase_tick < CHESS_MAG_RELEASE_MS) return;
        if (Servo_MoveToLimit(0u) != HAL_OK) { chess_abort_error("servo up dst"); return; }
        s_c.phase_tick = now;
        s_c.pick = PICK_UP_DST;
        break;

    case PICK_UP_DST:
        if (now - s_c.phase_tick < CHESS_SERVO_SWEEP_MS) return;
        if (!Motion_SubmitXY(CHESS_PARK_X_MM, CHESS_PARK_Y_MM, CHESS_TRAVEL_FEED, "CHESS"))
        {
            chess_abort_error("park rejected");
            return;
        }
        s_c.pick = PICK_PARK;
        break;

    case PICK_PARK:
        if (Motion_IsBusy()) return;
        s_c.pick = PICK_DONE;
        break;

    default:
        break;
    }
}

static void chess_on_pick_finished(void)
{
    int32_t ms = (int32_t)(HAL_GetTick() - s_c.step_start_tick);
    s_c.last_step_ms = ms;
    s_c.pick = PICK_IDLE;

    if (s_c.mode == CHESS_MODE_PLACE)
    {
        uint8_t cell = s_c.place_cell[s_c.place_idx];
        uint8_t color = s_c.place_color[s_c.place_idx];
        uint8_t step = (uint8_t)(s_c.place_idx + 1u);
        if (cell >= 1u && cell <= 9u)
            s_c.cells[cell - 1u] = color;

        if (s_c.place_idx + 1u >= s_c.place_total)
        {
            (void)HMI_ChessPublish(s_c.sid, s_c.cells, HMI_CHESS_PLACE_DONE, ms, step);
            s_c.mode = CHESS_MODE_IDLE;
            s_c.state = CHESS_ST_IDLE;
            BT_Tag("CHESS PLACE DONE");
        }
        else
        {
            (void)HMI_ChessPublish(s_c.sid, s_c.cells, HMI_CHESS_PLACE_RUNNING, ms, step);
            s_c.place_idx++;
            s_c.req_kind = REQ_PLACE;
            chess_send_pending_request();
        }
    }
    else if (s_c.mode == CHESS_MODE_GAME)
    {
        /* 机器落子或纠错完成后，龙门已在底部避让位，发 DONE 让 K230 核验棋局与胜负 */
        s_c.req_kind = REQ_DONE;
        chess_send_pending_request();
    }
}

/* ===== 解析 K230 应答行 ===== */
static void chess_handle_k230_line(const char *line)
{
    char tag[16], bstr[16], err_reason[24];
    unsigned seq = 0u, end_st = 0u;
    int sx = 0, sy = 0, tx = 0, ty = 0;

    if (strncmp(line, "PONG", 4u) == 0)
    {
        if (!s_k230_linked)
        {
            s_k230_linked = 1u;
            BT_Tag("=== K230 UART LINK OK (USART3 BIDIRECTIONAL) ===");
            BT_Puts("K230 RX: ");
            BT_Tag(line);
        }
        return;
    }

    BT_Puts("K230 RX: ");
    BT_Tag(line);

    if (!s_k230_linked)
    {
        s_k230_linked = 1u;
        BT_Tag("=== K230 UART LINK OK (USART3 BIDIRECTIONAL) ===");
    }

    if (s_c.state != CHESS_ST_WAIT_K230 || s_c.mode == CHESS_MODE_IDLE)
        return;

    if (sscanf(line, "%15s %u", tag, &seq) < 2)
        return;
    if ((uint8_t)seq != s_c.seq)
        return;

    if (strcmp(tag, "MOVE") == 0 || strcmp(tag, "FIX") == 0)
    {
        if (sscanf(line, "%15s %u %15s %d %d %d %d", tag, &seq, bstr, &sx, &sy, &tx, &ty) == 7 &&
            parse_board9(bstr, s_c.cells))
        {
            s_c.is_fix_move = (uint8_t)(strcmp(tag, "FIX") == 0);
            if (s_c.mode == CHESS_MODE_PLACE)
            {
                (void)HMI_ChessPublish(s_c.sid, s_c.cells, HMI_CHESS_PLACE_RUNNING,
                                       -1, (uint8_t)(s_c.place_idx + 1u));
            }
            else
            {
                uint8_t st = s_c.is_fix_move ? (uint8_t)HMI_CHESS_GAME_RESTORE :
                                               (uint8_t)HMI_CHESS_GAME_MACHINE;
                (void)HMI_ChessPublish(s_c.sid, s_c.cells, st, -1, 0u);
            }
            chess_start_pick((float)sx * 0.01f, (float)sy * 0.01f,
                             (float)tx * 0.01f, (float)ty * 0.01f);
        }
        else
        {
            chess_abort_error("bad MOVE/FIX format");
        }
        return;
    }

    if (strcmp(tag, "WAIT") == 0 || strcmp(tag, "RETRY") == 0)
    {
        if (sscanf(line, "%15s %u %15s", tag, &seq, bstr) == 3 &&
            parse_board9(bstr, s_c.cells))
        {
            int32_t ms = (strcmp(tag, "WAIT") == 0 && s_c.req_kind == REQ_DONE) ?
                         s_c.last_step_ms : -1;
            s_c.state = CHESS_ST_WAIT_PLAYER;
            s_c.req_kind = REQ_NONE;
            (void)HMI_ChessPublish(s_c.sid, s_c.cells, HMI_CHESS_GAME_PLAYER, ms, 0u);
        }
        else
        {
            chess_abort_error("bad WAIT/RETRY format");
        }
        return;
    }

    if (strcmp(tag, "END") == 0)
    {
        if (sscanf(line, "%15s %u %15s %u", tag, &seq, bstr, &end_st) == 4 &&
            parse_board9(bstr, s_c.cells) &&
            end_st >= (unsigned)HMI_CHESS_GAME_PLAYER_WON &&
            end_st <= (unsigned)HMI_CHESS_GAME_DRAW)
        {
            int32_t ms = (s_c.req_kind == REQ_DONE) ? s_c.last_step_ms : -1;
            (void)HMI_ChessPublish(s_c.sid, s_c.cells, (uint8_t)end_st, ms, 0u);
            s_c.mode = CHESS_MODE_IDLE;
            s_c.state = CHESS_ST_IDLE;
            s_c.req_kind = REQ_NONE;
        }
        else
        {
            chess_abort_error("bad END format");
        }
        return;
    }

    if (strcmp(tag, "ERR") == 0)
    {
        err_reason[0] = '\0';
        (void)sscanf(line, "%15s %u %23s", tag, &seq, err_reason);
        chess_abort_error(err_reason[0] ? err_reason : "k230 err");
    }
}

static void k230_poll_rx(void)
{
    for (;;)
    {
        uint8_t ch;
        uint32_t lock = __get_PRIMASK();
        __disable_irq();
        if (s_rx_len == 0u) { __set_PRIMASK(lock); return; }
        ch = s_rx_buf[s_rx_head];
        s_rx_head = (uint16_t)((s_rx_head + 1u) % CHESS_RX_CAP);
        s_rx_len--;
        __set_PRIMASK(lock);

        if (ch == '\r' || ch == '\n')
        {
            if (s_line_len > 0u)
            {
                s_line[s_line_len] = '\0';
                chess_handle_k230_line(s_line);
                s_line_len = 0u;
            }
        }
        else if (s_line_len < (uint8_t)(CHESS_LINE_CAP - 1u))
        {
            s_line[s_line_len++] = (char)ch;
        }
        else
        {
            s_line_len = 0u;
        }
    }
}

/* ===== HMI_ChessBind 回调 ===== */
static uint8_t chess_cb_start_place(uint8_t sid, uint8_t mode, const uint8_t targets[4])
{
    if (!chess_hw_ready() || Motion_IsBusy())
    {
        BT_Tag("CHESS PLACE REJECT: not calibrated or busy");
        return 0u;
    }
    memset(s_c.cells, 0, sizeof(s_c.cells));
    s_c.sid = sid;
    s_c.mode = CHESS_MODE_PLACE;
    s_c.pick = PICK_IDLE;
    s_c.place_idx = 0u;
    s_c.last_step_ms = -1;

    if (mode == 0u)
    {
        s_c.place_total = 1u;
        s_c.place_color[0] = 1u; /* 黑棋 */
        s_c.place_cell[0] = 5u;  /* 5 号中心格 */
    }
    else
    {
        s_c.place_total = 4u;
        s_c.place_color[0] = 1u; s_c.place_cell[0] = targets[0]; /* 黑 1 */
        s_c.place_color[1] = 2u; s_c.place_cell[1] = targets[1]; /* 白 1 */
        s_c.place_color[2] = 1u; s_c.place_cell[2] = targets[2]; /* 黑 2 */
        s_c.place_color[3] = 2u; s_c.place_cell[3] = targets[3]; /* 白 2 */
    }

    BT_Tag("CHESS PLACE START");
    chess_request_after_park(REQ_PLACE);
    return 1u;
}

static uint8_t chess_cb_start_game(uint8_t sid, uint8_t who, uint8_t first)
{
    if (!chess_hw_ready() || Motion_IsBusy())
    {
        BT_Tag("CHESS GAME REJECT: not calibrated or busy");
        return 0u;
    }
    memset(s_c.cells, 0, sizeof(s_c.cells));
    s_c.sid = sid;
    s_c.mode = CHESS_MODE_GAME;
    s_c.pick = PICK_IDLE;
    s_c.game_who = who;
    s_c.game_first = first;
    s_c.last_step_ms = -1;

    BT_Tag("CHESS GAME START");
    chess_request_after_park(REQ_START);
    return 1u;
}

static void chess_cb_confirm_player(uint8_t sid)
{
    if (s_c.mode != CHESS_MODE_GAME || s_c.sid != sid || s_c.state != CHESS_ST_WAIT_PLAYER)
        return;
    s_c.req_kind = REQ_CHECK;
    chess_send_pending_request();
}

static void chess_cb_cancel(uint8_t sid)
{
    char buf[24];
    (void)sid;
    Magnet_Set(0u);
    (void)Servo_MoveToLimit(0u);
    s_c.mode = CHESS_MODE_IDLE;
    s_c.state = CHESS_ST_IDLE;
    s_c.pick = PICK_IDLE;
    s_c.req_kind = REQ_NONE;
    (void)snprintf(buf, sizeof(buf), "CANCEL %u\r\n", (unsigned)k230_next_seq());
    k230_send(buf);
    BT_Tag("CHESS CANCEL");
}

static const HMI_ChessBackend_t s_chess_backend =
{
    chess_cb_start_place,
    chess_cb_start_game,
    chess_cb_confirm_player,
    chess_cb_cancel
};

void Chess_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    memset(&s_c, 0, sizeof(s_c));
    s_k230_linked = 0u;
    s_rx_byte_cnt = s_rx_err_cnt = s_ping_cnt = 0u;
    s_ping_tick = HAL_GetTick();
    k230_rx_clear();

    /* 给 PB11 (USART3_RX) 加上内部上拉，防止悬空引入帧错误干扰 */
    gpio.Pin = CAM_RX_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(CAM_RX_GPIO_Port, &gpio);

    /* 清掉残留状态位，直接开寄存器级 RXNE 中断（彻底避开 HAL_LOCK 与 Transmit 冲突） */
    (void)USART3->SR;
    (void)USART3->DR;
    USART3->CR1 |= USART_CR1_RXNEIE;

    HAL_NVIC_SetPriority(USART3_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    HMI_ChessBind(&s_chess_backend);
    BT_Tag("CHESS BACKEND READY (USART3 115200 RXNE direct)");
}

void Chess_Poll(void)
{
    k230_poll_rx();

    if (s_c.mode == CHESS_MODE_IDLE)
    {
        if (!s_k230_linked && HAL_GetTick() - s_ping_tick >= 2000u)
        {
            static const char k_ping[] = "PING\r\n";
            s_ping_tick = HAL_GetTick();
            s_ping_cnt++;
            (void)HAL_UART_Transmit(&huart3, (uint8_t *)k_ping, (uint16_t)(sizeof(k_ping) - 1u), 50u);
        }
        return;
    }

    if (!chess_hw_ready())
    {
        chess_abort_error("hw fault/uncalibrated");
        return;
    }

    if (s_c.state == CHESS_ST_PRE_PARK)
    {
        if (s_c.pick == PICK_LIFT_INIT)
        {
            if (!Servo_IsSettled()) return;
            if (!Motion_SubmitXY(CHESS_PARK_X_MM, CHESS_PARK_Y_MM, CHESS_TRAVEL_FEED, "CHESS"))
            {
                chess_abort_error("pre-park rejected");
                return;
            }
            s_c.pick = PICK_PARK;
        }
        else if (s_c.pick == PICK_PARK && !Motion_IsBusy())
        {
            s_c.pick = PICK_IDLE;
            chess_send_pending_request();
        }
        return;
    }

    if (s_c.state == CHESS_ST_WAIT_K230)
    {
        if (HAL_GetTick() - s_c.req_tick >= CHESS_K230_TIMEOUT_MS)
            chess_abort_error("k230 timeout");
        return;
    }

    if (s_c.state == CHESS_ST_PICKING)
    {
        chess_poll_pick();
        if (s_c.pick == PICK_DONE)
            chess_on_pick_finished();
    }
}

void Chess_Usart3Irq(void)
{
    uint32_t sr = USART3->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        uint8_t ch = (uint8_t)(USART3->DR & 0xFFu);
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
            s_rx_err_cnt++;
        if (sr & USART_SR_RXNE)
        {
            s_rx_byte_cnt++;
            if (s_rx_len < CHESS_RX_CAP)
            {
                s_rx_buf[s_rx_tail] = ch;
                s_rx_tail = (uint16_t)((s_rx_tail + 1u) % CHESS_RX_CAP);
                s_rx_len++;
            }
        }
    }
}

void Chess_UartRxCallback(UART_HandleTypeDef *huart)
{
    (void)huart;
}

void Chess_UartErrorCallback(UART_HandleTypeDef *huart)
{
    (void)huart;
}
