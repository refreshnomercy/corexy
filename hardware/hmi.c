#include "hmi.h"
#include "tjc_usart_hmi.h"
#include "corexy.h"
#include "bt.h"
#include "motion.h"
#include "magnet.h"
#include "servo.h"
#include <float.h>
#include <math.h>

#if HMI_TOUCH_WIDTH < 2u || HMI_TOUCH_HEIGHT < 2u
#error Touch region must contain at least two pixels per axis
#endif

static uint8_t s_position_requested, s_position_view_seen,s_cal_requested;
static uint32_t s_position_tick;
static uint8_t s_panel_status_requested;

static const HMI_ChessBackend_t *s_chess_backend;
enum { CHESS_CONFIRM_NONE, CHESS_CONFIRM_WAIT_TX, CHESS_CONFIRM_READY };
static struct
{
    uint32_t board;
    int32_t ms;
    uint8_t sid, place, state, step;
    uint8_t active, dirty, can_confirm, confirm_pending;
    uint8_t tx_current, tx_state;
} s_chess;

void HMI_ChessBind(const HMI_ChessBackend_t *backend)
{
    s_chess_backend = backend;
}

static void HMI_ChessFailed(void)
{
    s_chess.state = s_chess.place ? HMI_CHESS_PLACE_ERROR : HMI_CHESS_GAME_ERROR;
    s_chess.active = 0u;
    s_chess.can_confirm = 0u;
    s_chess.dirty = 1u;
}

/* Invalidate the old snapshot before calling the backend, which may itself
 * report that a motion stopped. Leave an already in-flight UART buffer alone. */
static void HMI_ChessCancel(void)
{
    if (!s_chess.active) return;
    s_chess.active = 0u;
    s_chess.dirty = s_chess.can_confirm = s_chess.confirm_pending = s_chess.tx_current = 0u;
    s_chess_backend->cancel(s_chess.sid);
}

static void HMI_ChessBegin(const TJC_Event_t *event)
{
    uint8_t accepted = 0u;

    if (event->sid == s_chess.sid) return;
    HMI_ChessCancel();
    s_chess.sid = event->sid;
    s_chess.place = event->type == TJC_EVENT_CHESS_PLACE;
    s_chess.board = 0u;
    s_chess.ms = -1;
    s_chess.state = s_chess.step = 0u;
    s_chess.tx_current = s_chess.can_confirm = s_chess.confirm_pending = 0u;
    s_chess.active = s_chess.dirty = 1u;
    if (s_chess_backend && s_chess_backend->cancel)
    {
        if (s_chess.place && s_chess_backend->start_place)
            accepted = s_chess_backend->start_place(event->sid, event->mode, event->targets);
        else if (!s_chess.place && s_chess_backend->start_game && s_chess_backend->confirm_player)
            accepted = s_chess_backend->start_game(event->sid, event->mode, event->first);
    }
    if (!accepted) HMI_ChessFailed();
}

uint8_t HMI_ChessPublish(uint8_t sid, const uint8_t cells[9], uint8_t state,
                         int32_t ms, uint8_t step)
{
    uint32_t board = 0u;
    uint8_t i;

    if (!s_chess.active || sid != s_chess.sid || !cells || s_chess.confirm_pending || ms < -1)
        return 0u;
    if (s_chess.place ? (state > HMI_CHESS_PLACE_ERROR || step > 4u) :
                       (state > HMI_CHESS_GAME_RESTORE || step != 0u)) return 0u;
    for (i = 0u; i < 9u; ++i)
    {
        if (cells[i] > 2u) return 0u;
        board = board * 10u + cells[i];
    }
    s_chess.board = board;
    s_chess.state = state;
    s_chess.ms = ms;
    s_chess.step = step;
    if (s_chess.place ? (state >= HMI_CHESS_PLACE_DONE) :
                        (state >= HMI_CHESS_GAME_PLAYER_WON && state <= HMI_CHESS_GAME_ERROR))
        s_chess.active = 0u;
    if (s_chess.place || state != HMI_CHESS_GAME_PLAYER) s_chess.can_confirm = 0u;
    s_chess.dirty = 1u;
    return 1u;
}

static void HMI_ChessEvent(const TJC_Event_t *event)
{
    if (event->type == TJC_EVENT_CHESS_PLACE || event->type == TJC_EVENT_CHESS_START)
    {
        HMI_ChessBegin(event);
        return;
    }
    if (!s_chess.active || event->sid != s_chess.sid) return;
    if (event->type == TJC_EVENT_CHESS_CANCEL) HMI_ChessCancel();
    else if (event->type == TJC_EVENT_CHESS_CONFIRM && s_chess.can_confirm)
    {
        s_chess.can_confirm = 0u;
        s_chess.confirm_pending = CHESS_CONFIRM_WAIT_TX;
        s_chess.state = HMI_CHESS_GAME_CHECKING;
        s_chess.dirty = 1u;
    }
}

static void HMI_ChessFinishTx(void)
{
    TJC_ChessTxResult_t result;

    if (!s_chess.tx_current) return;
    result = tjc_chess_tx_result();
    if (result == TJC_CHESS_TX_PENDING) return;
    s_chess.tx_current = 0u;
    if (result == TJC_CHESS_TX_ABORTED) s_chess.dirty = 1u;
    if (result != TJC_CHESS_TX_COMPLETE || !s_chess.active || s_chess.place) return;
    if (s_chess.confirm_pending == CHESS_CONFIRM_WAIT_TX && s_chess.tx_state == HMI_CHESS_GAME_CHECKING)
    {
        /* The display must see a non-player state before another state=2. */
        s_chess.confirm_pending = CHESS_CONFIRM_READY;
    }
    else if (s_chess.tx_state == HMI_CHESS_GAME_PLAYER && s_chess.state == s_chess.tx_state)
        s_chess.can_confirm = 1u;
}

static void HMI_ChessSendPending(void)
{
    int8_t step = s_chess.place ? (int8_t)s_chess.step : -1;

    if (!s_chess.dirty || s_chess.tx_current ||
        !tjc_send_chess_snapshot(s_chess.sid, s_chess.board, s_chess.state, s_chess.ms, step)) return;
    s_chess.dirty = 0u;
    s_chess.tx_current = 1u;
    s_chess.tx_state = s_chess.state;
}

/* 与 page1 圆形摇杆一致。中心死区与松手帧都请求零速度。 */
#define HMI_JOY_X          215
#define HMI_JOY_Y          247
#define HMI_JOY_WIDTH      800u
#define HMI_JOY_HEIGHT     480u
#define HMI_JOY_DEADZONE   18

static void HMI_Jog(uint16_t px, uint16_t py)
{
    int32_t dx = (int32_t)px - HMI_JOY_X;
    int32_t dy = HMI_JOY_Y - (int32_t)py;
    float scale;

    /* 屏端只从摇杆热区开始发送；按下后，屏幕内的坐标只决定方向。 */
    if (px == 0u || px >= HMI_JOY_WIDTH || py == 0u || py >= HMI_JOY_HEIGHT ||
        dx * dx + dy * dy <= HMI_JOY_DEADZONE * HMI_JOY_DEADZONE || s_cal_requested)
    {
        Motion_SetJogVelocity(0.0f, 0.0f);
        return;
    }

    scale = COREXY_JOG_MAX_FEED / sqrtf((float)(dx * dx + dy * dy));
    Motion_SetJogVelocity(scale * (float)dx, scale * (float)dy);
}

static void HMI_PanelAction(uint16_t action)
{
    if (action == TJC_PANEL_MAGNET_STATUS)
        s_panel_status_requested = 1u;
    else if (action == TJC_PANEL_MAGNET_TOGGLE)
    {
        Magnet_Set((uint8_t)!Magnet_IsOn());
        s_panel_status_requested = 1u;
    }
    else if (!s_cal_requested && corexy_get_cal_state() != COREXY_CAL_RUNNING &&
             Servo_MoveToLimit((uint8_t)(action == TJC_PANEL_SERVO_DOWN)) != HAL_OK)
        BT_Tag("HMI SERVO REJECT");
}

static uint8_t HMI_Inside(uint16_t px, uint16_t py)
{
    return px >= HMI_TOUCH_X && px < HMI_TOUCH_X + HMI_TOUCH_WIDTH &&
           py >= HMI_TOUCH_Y && py < HMI_TOUCH_Y + HMI_TOUCH_HEIGHT;
}

/* 屏幕左上角为零，滑块左下角为零：扣除热区偏移并翻转Y。
 * 上限使用本次自检的软限位，不使用屏幕像素或历史行程代替。 */
uint8_t HMI_MapTouch(uint16_t px, uint16_t py, float x_max, float y_max,
                     float *x_mm, float *y_mm)
{
    if (x_mm == 0 || y_mm == 0 || HMI_Inside(px, py) == 0u ||
        !(x_max > 0.0f) || !(y_max > 0.0f)) return 0u;

    *x_mm = (float)(px - HMI_TOUCH_X) * x_max / (float)(HMI_TOUCH_WIDTH - 1u);
    *y_mm = (float)(HMI_TOUCH_Y + HMI_TOUCH_HEIGHT - 1u - py) * y_max /
            (float)(HMI_TOUCH_HEIGHT - 1u);
    return 1u;
}

/* 将编码器实际mm反向映射到同一热区；半毫米边缘误差只钳制显示。
 * 明显超出标定范围、NaN/无穷大不显示，不改变定位任务或目标。 */
uint8_t HMI_MapActualPosition(float x_mm, float y_mm, float x_max, float y_max,
                              uint16_t *px, uint16_t *py)
{
    if (px == 0 || py == 0 ||
        !(x_max > 0.0f && x_max < FLT_MAX && y_max > 0.0f && y_max < FLT_MAX) ||
        !(x_mm >= -COREXY_POSITION_TOL_MM && x_mm <= x_max + COREXY_POSITION_TOL_MM &&
          y_mm >= -COREXY_POSITION_TOL_MM && y_mm <= y_max + COREXY_POSITION_TOL_MM))
        return 0u;
    if (x_mm < 0.0f) x_mm = 0.0f;
    if (y_mm < 0.0f) y_mm = 0.0f;
    if (x_mm > x_max) x_mm = x_max;
    if (y_mm > y_max) y_mm = y_max;
    *px = (uint16_t)(HMI_TOUCH_X +
                    (uint16_t)(x_mm / x_max * (HMI_TOUCH_WIDTH - 1u) + 0.5f));
    *py = (uint16_t)(HMI_TOUCH_Y + HMI_TOUCH_HEIGHT - 1u -
                    (uint16_t)(y_mm / y_max * (HMI_TOUCH_HEIGHT - 1u) + 0.5f));
    return 1u;
}

/* 只响应新UI的取样请求。双轴新鲜反馈、有效标定才显示绿点。
 * UART忙保留一个请求，稍后重读最新位置；不排队旧位置，不等待发送。 */
void HMI_PublishPosition(void)
{
    float x, y, xm, ym;
    uint16_t px = 0u, py = 0u;
    uint8_t valid = 0u;
    uint32_t now = HAL_GetTick();
    if (!s_position_requested || now - s_position_tick < HMI_POSITION_PERIOD_MS) return;
    if (corexy_is_calibrated() && !corexy_watch_stalled() &&
        corexy_get_actual_pos_fresh(&x, &y, HMI_POSITION_MAX_AGE_MS))
    {
        corexy_get_area(&xm, &ym);
        valid = HMI_MapActualPosition(x, y, xm, ym, &px, &py);
    }
    if (tjc_send_position(px, py, valid))
    {
        s_position_requested = 0u;
        s_position_tick = now;
    }
}

/* 收到有效帧先报告原始像素；仅CAL_DONE且位于热区内才计算目标。
 * 有效目标交给普通定位任务，运行中再次点击由任务模块保留最后一次。 */
static void HMI_ReportTouch(uint16_t px, uint16_t py)
{
    float x_max, y_max, x_mm, y_mm;

    BT_Puts("HMI TOUCH PX="); BT_PutInt(px);
    BT_Puts(" PY="); BT_PutInt(py);
    if (HMI_Inside(px, py) == 0u)
        BT_Puts(" -> REJECT: outside touch region");
    else if (corexy_is_calibrated() == 0u)
        BT_Puts(" -> TARGET UNAVAILABLE: run KEY1 calibration");
    else
    {
        corexy_get_area(&x_max, &y_max);
        if (HMI_MapTouch(px, py, x_max, y_max, &x_mm, &y_mm) == 0u)
            BT_Puts(" -> REJECT: invalid calibrated range");
        else
        {
            BT_Puts(" -> TARGET X="); BT_PutMm(x_mm);
            BT_Puts("mm Y="); BT_PutMm(y_mm);
            BT_Puts("mm"); BT_NewLine();
            (void)Motion_SubmitXY(x_mm, y_mm, HMI_MOVE_FEED, "HMI");
            return;
        }
    }
    BT_NewLine();
}

void HMI_Init(void)
{
    s_position_requested = s_position_view_seen = s_cal_requested = 0u;
    s_panel_status_requested = 0u;
    s_chess.sid = s_chess.active = s_chess.dirty = s_chess.tx_current = 0u;
    s_chess.can_confirm = s_chess.confirm_pending = 0u;
    s_position_tick = HAL_GetTick() - HMI_POSITION_PERIOD_MS;
    BT_Puts("HMI POSITION: direct line, "); BT_PutMm(HMI_MOVE_FEED);
    BT_Puts("mm/s; latest pending click wins"); BT_NewLine();
    BT_Puts("HMI REGION X="); BT_PutInt(HMI_TOUCH_X);
    BT_Puts(" Y="); BT_PutInt(HMI_TOUCH_Y);
    BT_Puts(" W="); BT_PutInt(HMI_TOUCH_WIDTH);
    BT_Puts(" H="); BT_PutInt(HMI_TOUCH_HEIGHT);
    BT_NewLine();
    BT_Tag("HMI ACTUAL MARKER: request 55 50 01, encoder feedback, 100ms");
}

/* 自检前后或停止时丢弃旧点击，防止动作结束后突然执行缓存目标。 */
void HMI_DiscardInput(void)
{
    initRingBuffer();
    Motion_SetJogVelocity(0.0f, 0.0f);
    s_position_requested = 0u;
    s_panel_status_requested = 0u;
    s_cal_requested = 0u;
    if (s_chess.active)
    {
        HMI_ChessCancel();
        HMI_ChessFailed();
    }
    if (s_position_view_seen) (void)tjc_send_position(0u, 0u, 0u);
}

/* 在App主循环消费事件；UART中断仅收字节，不做换算或蓝牙发送。 */
void HMI_Poll(void)
{
    TJC_Event_t event;
    uint8_t have_jog = 0u;
    uint16_t jog_x = 0u, jog_y = 0u;

    HMI_ChessFinishTx();
    while (tjc_take_event(&event) != 0u)
    {
        if (event.type == TJC_EVENT_OK) BT_Tag("ok");
        else if (event.type == TJC_EVENT_TOUCH) HMI_ReportTouch(event.x, event.y);
        else if (event.type == TJC_EVENT_PANEL_ACTION) HMI_PanelAction(event.x);
        else if (event.type == TJC_EVENT_JOYSTICK)
        {
            have_jog = 1u;
            jog_x = event.x;
            jog_y = event.y;
        }
        else if (event.type == TJC_EVENT_POSITION_REQUEST)
        {
            s_position_requested = 1u;
            s_position_view_seen = 1u;
        }
        else if (event.type == TJC_EVENT_CALIBRATE)
        {
            s_cal_requested = 1u;
            BT_Tag("HMI CAL REQUEST");
            break;
        }
        else HMI_ChessEvent(&event);
    }
    if (have_jog) HMI_Jog(jog_x, jog_y);
    if (s_chess.confirm_pending == CHESS_CONFIRM_READY && !s_cal_requested)
    {
        s_chess.confirm_pending = CHESS_CONFIRM_NONE;
        s_chess_backend->confirm_player(s_chess.sid);
    }
    /* GB2312 编码：已吸合 / 已释放。串口屏按当前输出状态显示。 */
    if (s_panel_status_requested &&
        tjc_send_string(Magnet_IsOn() ? "bMag.txt=\"\xD2\xD1\xCE\xFC\xBA\xCF\"" :
                                       "bMag.txt=\"\xD2\xD1\xCA\xCD\xB7\xC5\""))
        s_panel_status_requested = 0u;
    HMI_ChessSendPending();
}
uint8_t HMI_TakeCalibrationRequest(void)
{
    uint8_t requested = s_cal_requested;

    s_cal_requested = 0u;
    return requested;
}
