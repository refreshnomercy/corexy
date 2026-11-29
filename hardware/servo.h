#ifndef SERVO_H
#define SERVO_H

#include "main.h"

/* ================= 舵机配置区 =================
 * 信号脚已选定：PB3 / TIM2_CH2，不在这里另分配 GPIO。
 * 保留 0～40 的旧软件目标映射，升降端点使用实测脉宽。
 */
#define SERVO_OPEN_ANGLE_DEG       0u
#define SERVO_CLOSE_ANGLE_DEG      40u

/* 下面是“软件角度 -> 脉宽”的两个标定点，单位 us。
 * 软件 0 度设在 1500us 中位附近，是装配零点，不是舵机机械最左端。
 * 40 度暂用 1944us（按约 11.11us/度估算）；这只是待实测的初值。
 * SG90 批次/型号的角度与脉宽关系可能不同，实际 40 度需要测量校准。
 * 不要为了寻找机械端点直接让夹爪顶死。
 */
#define SERVO_PULSE_AT_0_DEG_US    1500u
#define SERVO_PULSE_AT_40_DEG_US   1944u
/* 写字机默认端点。减小脉宽时下行。Fusion 联动为 180° / 25 mm，
 * 2 mm 对应 14.4°，按 11.1 us/° 估算增量 160 us。500 us 沿用已测下端点，
 * 660 us 为待实测的抬笔位置，上电 PWM 从该抬笔位置开始。
 */
#ifndef SERVO_DEFAULT_UP_US
#define SERVO_DEFAULT_UP_US        660u
#endif
#ifndef SERVO_DEFAULT_DOWN_US
#define SERVO_DEFAULT_DOWN_US       500u
#endif
#define SERVO_CAL_MIN_US           500u
#define SERVO_CAL_MAX_US           2500u
#define SERVO_CAL_STEP_US          25

/* Zero selects saved pen-up; nonzero selects a separate installation position. */
#ifndef SERVO_STARTUP_US
#define SERVO_STARTUP_US 0u
#endif
#ifndef SERVO_CALIBRATION_TAG
#define SERVO_CALIBRATION_TAG 0x5343u
#endif
uint16_t Servo_GetStartupPulse(void);
#ifndef SERVO_BOOT_LIFT_DELAY_MS
#define SERVO_BOOT_LIFT_DELAY_MS 0u
#endif
#ifndef SERVO_BOOT_LIFT_US
#define SERVO_BOOT_LIFT_US 2250u
#endif
/* HAL_BUSY while holding the installation position, then one automatic lift. */
HAL_StatusTypeDef Servo_PollBootLift(void);
uint8_t Servo_BootLiftPending(void);

#ifdef SERVO_FLASH_CALIBRATION
/* Calibration uses the same pulse guard as manual jogging. Mechanical travel
 * must still be checked on the assembled rack. */
#define SERVO_WEB_MIN_US          SERVO_CAL_MIN_US
#define SERVO_WEB_MAX_US          SERVO_CAL_MAX_US
uint8_t Servo_CalibrationAvailable(void);
uint8_t Servo_CalibrationSaved(void);
HAL_StatusTypeDef Servo_CalibratePulse(uint16_t pulse_us);
HAL_StatusTypeDef Servo_SaveCalibration(uint16_t up, uint16_t down);
#endif

/* 下发新目标后预留的机械动作时间，属于估计，不是到位/夹紧反馈。
 * 后续取放流程可轮询 Servo_IsSettled()，本驱动不调用 HAL_Delay。
 */
#define SERVO_SETTLE_MS           300u
#define SERVO_WRITING_WAIT_MS     80u /* Includes PWM frame; verify loaded pen on hardware. */
uint8_t Servo_IsWritingReady(void);
uint32_t Servo_GetWritingWaitMs(void);

/* 配合现有 CubeMX 配置：72MHz / (71+1) = 1MHz，1 个计数 = 1us；
 * ARR=19999，因此周期 20000us，频率 50Hz。TIM2 由本舵机独占。
 */
#define SERVO_MAX_ANGLE_DEG        40u

/* 必须在 MX_TIM2_Init() 后调用；先装入配置的启动脉宽，再开启 PWM。
 * SERVO_STARTUP_US 非零时使用独立装笔位置，否则使用保存的抬笔位置。
 * 成功返回 HAL_OK；配置不符或 PWM 启动失败返回 HAL_ERROR/具体 HAL 错误。
 * 初始化成功后重复调用不会改变当前角度。
 */
HAL_StatusTypeDef Servo_Init(void);
/* 冷启动试机：1500 us 保持 800 ms，切至 2000 us。保留已保存的标定。 */
HAL_StatusTypeDef Servo_RunStartupTest(void);

/* 保留 0~40 的原脉宽映射。目标须落在当前工作端点内。
 * 成功仅表示指令已提交，脉宽在下个 PWM 周期生效。
 */
HAL_StatusTypeDef Servo_SetAngle(int32_t angle_deg);
HAL_StatusTypeDef Servo_Open(void);   /* 张开 / 松开棋子 */
HAL_StatusTypeDef Servo_Close(void);  /* 合拢 / 夹住棋子 */

/* 点动允许越过工作端点，两次点动间等待预设时间。标定值保留到下次复位。 */
HAL_StatusTypeDef Servo_Jog(uint8_t down);
HAL_StatusTypeDef Servo_SaveLimit(uint8_t down);
HAL_StatusTypeDef Servo_MoveToLimit(uint8_t down);
uint16_t Servo_GetPulse(void);
uint16_t Servo_GetLimit(uint8_t down);

/* 将当前脉宽换算成旧软件目标，超出旧范围时返回最近的端点。 */
uint8_t Servo_GetAngle(void);

/* 初始化前返回 0；动作等待时间经过后返回 1（不证明夹住/松开成功）。 */
uint8_t Servo_IsSettled(void);

#endif
