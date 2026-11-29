/* 应用调度：按键、自检提示、串口屏、CAN健康与蓝牙。 */
#include "app.h"
#include "main.h"
#include "can.h"
#include "LED.h"
#include "Key.h"
#include "Buzzer.h"
#include "corexy.h"
#include "bt.h"
#include "tjc_usart_hmi.h"
#include "hmi.h"
#include "motion.h"
#include "magnet.h"
#include "servo.h"
#include "chess.h"

#define CAN_CHECK_PERIOD_MS  200u

static uint32_t s_can_tick;
static uint32_t s_can_error_seen, s_recovery_error_seen;

static void App_Beep(uint32_t ms)
{
  Buzzer_On();
  HAL_Delay(ms);
  Buzzer_Off();
}

/* 仅自检前恢复；累计错误用已处理基准比较，旧错误不反复撤销标定。 */
static uint8_t App_RecoverIfNeeded(void)
{
  uint32_t tx_error = CAN_TxErrorCount();
  uint8_t recovered = CAN_HealthRecover();

  if (tx_error != s_recovery_error_seen || corexy_watch_stalled() != 0u) recovered = 1u;
  if (recovered != 0u) corexy_rearm_drivers();
  s_recovery_error_seen = s_can_error_seen = CAN_TxErrorCount();
  return recovered;
}

/* KEY1启动阻塞自检；仅返回DONE时点亮LED。 */
/* 0 = full sweep, 1 = manual home with pen lift, 2 = boot home after timed lift. */
static void App_RunCalibration(uint8_t mode)
{
  LED_Off();
  Motion_Stop();
  HMI_DiscardInput();
  (void)BT_TakeCalibrationRequest(); /* 吞掉提示/恢复期间重复请求，不能排队再自检一次。 */
  if ((mode==2u ? corexy_home_saved_at_boot() : mode==1u ? corexy_home_saved() : corexy_home_and_calibrate()) == COREXY_CAL_DONE) LED_On();
  HMI_DiscardInput(); BT_Poll();
}

/* KEY1必须空闲时启动自检；KEY2（PA5）按下时切换电磁铁。 */
static void App_HandleKey(KEY_Event_t event, uint8_t home_only)
{
  uint32_t stop_sequence;
  if (event != KEY1_PRESS && event != KEY2_PRESS) return;

  if (event == KEY1_PRESS)
  {
    if (Motion_IsBusy()) { BT_Tag("CAL REJECT: moving, send S first"); return; }
    stop_sequence = BT_StopSequence();
    App_Beep(30u);
    if (App_RecoverIfNeeded() != 0u) BT_Tag("-- recovered (CAN re-armed) --");
    BT_Poll();
    if (BT_StopSequence() != stop_sequence)
    {
      corexy_clear_area();
      BT_Tag("== CAL CANCELLED: stopped before calibration ==");
      return;
    }
    App_RunCalibration(home_only);
  }
  else
  {
    uint8_t on = (uint8_t)(Magnet_IsOn() == 0u);
    Magnet_Set(on);
    BT_Tag(on ? "KEY2 MAG PA1=HIGH" : "KEY2 MAG PA1=LOW");
  }
}

/* BOFF恢复后立即停止卸力并撤销标定；运动中新发送错误同样锁存故障。
 * 普通失联由位置监视300ms门限处理，不因历史错误反复重配驱动器。 */
static void App_CheckCan(void)
{
  if (HAL_GetTick() - s_can_tick < CAN_CHECK_PERIOD_MS) return;
  s_can_tick = HAL_GetTick();
  if (CAN_IsBusOff())
  {
    (void)CAN_HealthRecover();
    corexy_fault_stop(7u);
    HMI_DiscardInput();
  }
  else if (CAN_TxErrorCount() != s_can_error_seen && Motion_IsBusy())
    corexy_fault_stop(7u);
  s_can_error_seen = CAN_TxErrorCount();
  if (!Motion_IsBusy() && !corexy_feedback_ok()) CAN_Unwedge();
}

/* 初始化提示设备/串口/任务层→配置电机→CAN诊断；上电仍须KEY1自检。 */
void App_Init(void)
{
  float saved_x, saved_y;
  uint32_t startup_stop;
  HAL_StatusTypeDef lift_result;
  s_can_tick = 0u;
  s_can_error_seen = s_recovery_error_seen = 0u;
  LED_Init();
  KEY_Init();
  Buzzer_Init();
  tjc_init();
  BT_Init();
  startup_stop=BT_StopSequence();
  Motion_Init();
  BT_Tag("=== COREXY BOOT ===");
  HMI_Init();
  Chess_Init();
  BT_Tag("CMDS: C=cal G<x100>,<y100>=XY V=web X<mm> Y<mm> S=stop R=status H=help");
  App_Beep(100u);
  /* Five seconds are measured from the first PWM frame, not from BT init.
   * UART S is still processed; no XY targets are executed during installation. */
  while((lift_result=Servo_PollBootLift())==HAL_BUSY) { BT_Poll(); HAL_Delay(10u); }
  if(lift_result!=HAL_OK) { BT_Tag("BOOT LIFT FAILED: XY startup disabled"); return; }
  while(!Servo_IsSettled()) { BT_Poll(); HAL_Delay(10u); }
  BT_ReportServo();
  corexy_init();
  CAN_Health_Init();
  BT_Status();

  if(BT_StopSequence()!=startup_stop) {
    corexy_clear_area(); BT_Tag("BOOT HOME CANCELLED: stop received during installation"); return;
  }
  if(corexy_get_saved_area(&saved_x,&saved_y)) {
    BT_Tag("TRAVEL FOUND: automatic origin-only homing after startup servo sequence");
    App_RunCalibration(2u);
  } else BT_Tag("TRAVEL NONE: run full four-side calibration once to save travel");
}

/* 已收到的S先于轨迹更新；ACK等待期间新收到的S也先于待执行任务启动。
 * 普通定位持续轮询，自检仍为阻塞调用，前后丢弃缓存输入。 */
void App_Poll(void)
{KEY_Event_t key_event;
  uint8_t screen_cal, serial_cal, home_only=0u;
  BT_Poll();
HMI_Poll();
  corexy_poll_status();

key_event = KEY_Scan();

/* 两个请求都必须消费，避免短路遗留请求造成第二次自检。 */
screen_cal=HMI_TakeCalibrationRequest(); serial_cal=BT_TakeCalibrationRequest();
if ((screen_cal | serial_cal) != 0u)
{
    home_only=(uint8_t)(!screen_cal && key_event!=KEY1_PRESS && serial_cal==2u);
    key_event = KEY1_PRESS;
}

App_HandleKey(key_event,home_only);
  if (corexy_take_boundary_hit() != 0u)
  {
    BT_Tag("-- BOUNDARY REACHED: current > threshold, stopped and retreated --");
    BT_Status();
    App_Beep(150u);
  }
  App_CheckCan();
  BT_Poll();
  Motion_Poll();
  Chess_Poll();
  if (!corexy_is_calibrated()) LED_Off();
  HMI_PublishPosition();
}
