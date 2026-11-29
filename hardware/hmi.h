/* 屏幕触摸坐标→标定后的滑块目标→异步定位任务。 */
#ifndef __HMI_H
#define __HMI_H

#include "main.h"

/* 必须与屏幕m0的x/y/w/h一致；像素范围含两个端点。 */
#define HMI_TOUCH_X       20u
#define HMI_TOUCH_Y       20u
#define HMI_TOUCH_WIDTH   470u
#define HMI_TOUCH_HEIGHT  420u
#define HMI_MOVE_FEED     20.0f /* mm/s，屏幕与网页定位低速试运行 */
#define HMI_POSITION_PERIOD_MS 100u
#define HMI_POSITION_MAX_AGE_MS 300u

void HMI_Init(void);
void HMI_Poll(void);
void HMI_DiscardInput(void);
void HMI_PublishPosition(void);
uint8_t HMI_MapTouch(uint16_t px, uint16_t py, float x_max, float y_max,
                     float *x_mm, float *y_mm);
uint8_t HMI_MapActualPosition(float x_mm, float y_mm, float x_max, float y_max,
                              uint16_t *px, uint16_t *py);
uint8_t HMI_TakeCalibrationRequest(void);

typedef enum
{
    HMI_CHESS_PLACE_WAIT = 0,
    HMI_CHESS_PLACE_RUNNING,
    HMI_CHESS_PLACE_DONE,
    HMI_CHESS_PLACE_ERROR
} HMI_ChessPlaceState_t;

typedef enum
{
    HMI_CHESS_GAME_WAIT = 0,
    HMI_CHESS_GAME_MACHINE,
    HMI_CHESS_GAME_PLAYER,
    HMI_CHESS_GAME_CHECKING,
    HMI_CHESS_GAME_PLAYER_WON,
    HMI_CHESS_GAME_MACHINE_WON,
    HMI_CHESS_GAME_DRAW,
    HMI_CHESS_GAME_ERROR,
    HMI_CHESS_GAME_RESTORE
} HMI_ChessGameState_t;

/* Foreground, nonblocking callbacks. Start returns 1 if accepted; copy targets
 * before returning. Cancel must stop the work owned by that session. */
typedef struct
{
    uint8_t (*start_place)(uint8_t sid, uint8_t mode, const uint8_t targets[4]);
    uint8_t (*start_game)(uint8_t sid, uint8_t who, uint8_t first);
    void (*confirm_player)(uint8_t sid);
    void (*cancel)(uint8_t sid);
} HMI_ChessBackend_t;

/* Bind a static backend at initialization, or NULL for unavailable. */
void HMI_ChessBind(const HMI_ChessBackend_t *backend);
/* Foreground only. Cells are 1..9 in row order (0 empty, 1 black, 2 white).
 * ms=-1 means unavailable. step=0 for game, 0..4 for place. A zero return
 * means the update was discarded (invalid data, stale sid, or checking pending). */
uint8_t HMI_ChessPublish(uint8_t sid, const uint8_t cells[9], uint8_t state,
                         int32_t ms, uint8_t step);
#endif
