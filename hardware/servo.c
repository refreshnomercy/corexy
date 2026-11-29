/* 舵机：PB3 / TIM2_CH2，硬件 PWM，支持标定齿条升降端点。
 * 舵机信号接 PB3；红线接合适的独立约 5V 电源，棕线与 STM32 共地。
 * 舵机不能由 GPIO 或 STM32 的 3.3V 引脚供电。
 */
#include "servo.h"
#include "tim.h"

#if (SERVO_OPEN_ANGLE_DEG > 40u) || (SERVO_CLOSE_ANGLE_DEG > 40u)
#error "SG90 gripper angles must stay within 0..40 degrees"
#endif
#if (SERVO_PULSE_AT_0_DEG_US < SERVO_CAL_MIN_US) || \
    (SERVO_PULSE_AT_40_DEG_US > SERVO_CAL_MAX_US) || \
    (SERVO_PULSE_AT_0_DEG_US >= SERVO_PULSE_AT_40_DEG_US)
#error "Check the legacy servo pulse mapping and calibration bounds"
#endif
#if (SERVO_DEFAULT_DOWN_US < SERVO_CAL_MIN_US) || \
    (SERVO_DEFAULT_UP_US > SERVO_CAL_MAX_US) || \
    (SERVO_DEFAULT_DOWN_US >= SERVO_DEFAULT_UP_US)
#error "Check the calibrated rack endpoints"
#endif
#if (SERVO_MAX_ANGLE_DEG != 40u)
#error "This gripper is limited to 0..40 degrees"
#endif
#if SERVO_STARTUP_US != 0u && (SERVO_STARTUP_US < SERVO_CAL_MIN_US || SERVO_STARTUP_US > SERVO_CAL_MAX_US)
#error "Startup pulse outside servo guard"
#endif
#if SERVO_BOOT_LIFT_DELAY_MS != 0u && (SERVO_BOOT_LIFT_US < SERVO_CAL_MIN_US || SERVO_BOOT_LIFT_US > SERVO_CAL_MAX_US)
#error "Automatic startup lift outside servo guard"
#endif

static uint8_t s_initialized = 0u;
static uint16_t s_pulse_us = SERVO_DEFAULT_UP_US;
static uint16_t s_up_us = SERVO_DEFAULT_UP_US;
static uint16_t s_down_us = SERVO_DEFAULT_DOWN_US;
static uint32_t s_command_tick = 0u;
static uint32_t s_startup_tick = 0u;
static uint8_t s_boot_lift_done = (SERVO_BOOT_LIFT_DELAY_MS == 0u);

#ifdef SERVO_FLASH_CALIBRATION
/* Dedicated pages F800/FC00; travel store owns F000/F400. */
#define SERVO_FLASH_FIRST     0x0800F800u
#define SERVO_FLASH_COMMITTED SERVO_CALIBRATION_TAG
#if FLASH_PAGE_SIZE != 0x400u
#error "Servo calibration expects 1 KiB STM32F103 flash pages"
#endif
#ifndef SERVO_FLASH_READ
#define SERVO_FLASH_READ(address) (*(volatile const uint16_t *)(uintptr_t)(address))
#endif

typedef struct {
  uint16_t seq, up, down, crc;
} Servo_Record;

static uint8_t Servo_WebPulse(uint16_t pulse_us)
{
  return pulse_us >= SERVO_WEB_MIN_US && pulse_us <= SERVO_WEB_MAX_US;
}

uint8_t Servo_CalibrationAvailable(void)
{
  uint16_t size_kb = SERVO_FLASH_READ(FLASHSIZE_BASE);
  return size_kb == 64u || size_kb == 128u;
}

static uint16_t Servo_RecordCrc(uint16_t seq, uint16_t up, uint16_t down)
{
  uint16_t crc = 0xffffu;
  uint16_t words[3] = {seq, up, down};
  uint8_t i, bit;
  for (i = 0u; i < 3u; ++i) {
    crc ^= words[i];
    for (bit = 0u; bit < 16u; ++bit)
      crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
  }
  return crc;
}

static uint8_t Servo_ReadRecord(uint32_t address, Servo_Record *record)
{
  record->seq = SERVO_FLASH_READ(address);
  record->up = SERVO_FLASH_READ(address + 2u);
  record->down = SERVO_FLASH_READ(address + 4u);
  record->crc = SERVO_FLASH_READ(address + 6u);
  return SERVO_FLASH_READ(address + 8u) == SERVO_FLASH_COMMITTED &&
         Servo_WebPulse(record->up) && Servo_WebPulse(record->down) && record->up != record->down &&
         record->crc == Servo_RecordCrc(record->seq, record->up, record->down);
}

static uint32_t Servo_LatestRecord(Servo_Record *record)
{
  Servo_Record second;
  uint8_t first_valid, second_valid;
  if (!Servo_CalibrationAvailable()) return 0u;
  first_valid = Servo_ReadRecord(SERVO_FLASH_FIRST, record);
  second_valid = Servo_ReadRecord(SERVO_FLASH_FIRST + FLASH_PAGE_SIZE, &second);
  if (second_valid && (!first_valid || (uint16_t)(second.seq - record->seq) < 0x8000u)) {
    *record = second;
    return SERVO_FLASH_FIRST + FLASH_PAGE_SIZE;
  }
  return first_valid ? SERVO_FLASH_FIRST : 0u;
}

uint8_t Servo_CalibrationSaved(void)
{
  Servo_Record record;
  return Servo_LatestRecord(&record) != 0u && record.up == s_up_us && record.down == s_down_us;
}

HAL_StatusTypeDef Servo_SaveCalibration(uint16_t up, uint16_t down)
{
  Servo_Record record;
  uint16_t words[5];
  uint32_t previous, next, page_error;
  FLASH_EraseInitTypeDef erase = {0};
  HAL_StatusTypeDef result;
  uint8_t i;

  if (!Servo_CalibrationAvailable() || !Servo_WebPulse(up) || !Servo_WebPulse(down) ||
      up == down || s_pulse_us != up) return HAL_ERROR;
  if (!Servo_IsSettled()) return HAL_BUSY;
  previous = Servo_LatestRecord(&record);
  if (previous && record.up == up && record.down == down) {
    s_up_us = up;
    s_down_us = down;
    return HAL_OK;
  }
  next = previous == SERVO_FLASH_FIRST ? SERVO_FLASH_FIRST + FLASH_PAGE_SIZE : SERVO_FLASH_FIRST;
  words[0] = previous ? (uint16_t)(record.seq + 1u) : 0u;
  words[1] = up;
  words[2] = down;
  words[3] = Servo_RecordCrc(words[0], up, down);
  words[4] = SERVO_FLASH_COMMITTED;
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = next;
  erase.NbPages = 1u;
  if (HAL_FLASH_Unlock() != HAL_OK) return HAL_ERROR;
  result = HAL_FLASHEx_Erase(&erase, &page_error);
  /* Commit marker is programmed last, so an incomplete write cannot replace the old record. */
  for (i = 0u; i < 5u && result == HAL_OK; ++i)
    result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, next + 2u * i, words[i]);
  (void)HAL_FLASH_Lock();
  if (!Servo_ReadRecord(next, &record) || record.seq != words[0] || record.up != up || record.down != down)
    return HAL_ERROR;
  s_up_us = up;
  s_down_us = down;
  return HAL_OK;
}
#endif

/* 两点插值并四舍五入。
 * 现有定时器每个计数为 1us，所以结果可以直接写 CCR2。
 */
static uint32_t Servo_AngleToPulse(uint32_t angle_deg)
{
  return ((SERVO_MAX_ANGLE_DEG - angle_deg) * SERVO_PULSE_AT_0_DEG_US +
          angle_deg * SERVO_PULSE_AT_40_DEG_US + SERVO_MAX_ANGLE_DEG / 2u) /
         SERVO_MAX_ANGLE_DEG;
}

static HAL_StatusTypeDef Servo_Start(uint16_t startup_us)
{
  HAL_StatusTypeDef result;
#ifdef SERVO_FLASH_CALIBRATION
  Servo_Record saved;
#endif

  if (s_initialized != 0u)
  {
    return HAL_OK;
  }

  /* 若 CubeMX 配置后来被改了，拒绝把“微秒值”当成其他计数单位输出。
   * 此检查基于工程当前 72MHz TIM2 时钟；修改系统时钟时须一起复核。
   */
  if ((htim2.Instance != TIM2) || (htim2.Init.Prescaler != 71u) ||
      (htim2.Init.Period != 19999u) ||
      (htim2.Init.CounterMode != TIM_COUNTERMODE_UP))
  {
    return HAL_ERROR;
  }

#ifdef SERVO_FLASH_CALIBRATION
  if (Servo_LatestRecord(&saved)) {
    s_up_us = saved.up;
    s_down_us = saved.down;
  }
#endif
  if (startup_us == 0u) startup_us = s_up_us;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, startup_us);
  /* HAL 已启用 CCR2 预装载。启动前触发更新，确保第一帧使用选定的启动脉宽，
   * 避免先输出 CubeMX 中的旧脉宽；UG 也会重新初始化计数器/预分频器。
   */
  htim2.Instance->EGR = TIM_EVENTSOURCE_UPDATE;
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

  result = HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  if (result != HAL_OK)
  {
    return result;
  }

  s_pulse_us = startup_us;
  s_command_tick = HAL_GetTick();
  s_startup_tick = s_command_tick;
  s_boot_lift_done = (SERVO_BOOT_LIFT_DELAY_MS == 0u);
  s_initialized = 1u;
  return HAL_OK;
}

HAL_StatusTypeDef Servo_Init(void)
{
  return Servo_Start(SERVO_STARTUP_US);
}

uint16_t Servo_GetStartupPulse(void)
{
  return SERVO_STARTUP_US != 0u ? SERVO_STARTUP_US : s_up_us;
}

static HAL_StatusTypeDef Servo_SetPulse(uint16_t pulse_us)
{
  if (s_initialized == 0u || pulse_us < SERVO_CAL_MIN_US || pulse_us > SERVO_CAL_MAX_US)
  {
    return HAL_ERROR;
  }

  /* 重复同一目标不重置等待时间，允许上层在轮询中重复请求同一状态。 */
  if (pulse_us != s_pulse_us)
  {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse_us);
    s_pulse_us = pulse_us;
    s_command_tick = HAL_GetTick();
  }
  return HAL_OK;
}

uint8_t Servo_BootLiftPending(void)
{
  return (uint8_t)(s_initialized && !s_boot_lift_done);
}

HAL_StatusTypeDef Servo_PollBootLift(void)
{
  HAL_StatusTypeDef result;
  uint32_t delay_ms=SERVO_BOOT_LIFT_DELAY_MS;
  if(!s_initialized) return HAL_ERROR;
  if(s_boot_lift_done) return HAL_OK;
  if((uint32_t)(HAL_GetTick()-s_startup_tick)<delay_ms) return HAL_BUSY;
  result=Servo_SetPulse(SERVO_BOOT_LIFT_US);
  if(result==HAL_OK) s_boot_lift_done=1u;
  return result;
}

HAL_StatusTypeDef Servo_RunStartupTest(void)
{
  HAL_StatusTypeDef result;
  if (s_initialized) return HAL_BUSY;
  result = Servo_Start(1500u);
  if (result != HAL_OK) return result;
  HAL_Delay(800u);
  return Servo_SetPulse(2000u);
}

#ifdef SERVO_FLASH_CALIBRATION
HAL_StatusTypeDef Servo_CalibratePulse(uint16_t pulse_us)
{
  if (!Servo_CalibrationAvailable() || !Servo_WebPulse(pulse_us)) return HAL_ERROR;
  if (!Servo_IsSettled()) return HAL_BUSY;
  return Servo_SetPulse(pulse_us);
}
#endif

HAL_StatusTypeDef Servo_SetAngle(int32_t angle_deg)
{
  uint32_t pulse_us;
  if (angle_deg < 0 || angle_deg > (int32_t)SERVO_MAX_ANGLE_DEG) return HAL_ERROR;
  pulse_us = Servo_AngleToPulse((uint32_t)angle_deg);
  if ((pulse_us < s_down_us && pulse_us < s_up_us) || (pulse_us > s_up_us && pulse_us > s_down_us))
    return HAL_ERROR;
  return Servo_SetPulse((uint16_t)pulse_us);
}

HAL_StatusTypeDef Servo_Jog(uint8_t down)
{
  int32_t pulse_us = (int32_t)s_pulse_us + (down ? -SERVO_CAL_STEP_US : SERVO_CAL_STEP_US);
  if (!Servo_IsSettled()) return HAL_BUSY;
  if (pulse_us < (int32_t)SERVO_CAL_MIN_US || pulse_us > (int32_t)SERVO_CAL_MAX_US)
    return HAL_ERROR;
  return Servo_SetPulse((uint16_t)pulse_us);
}

HAL_StatusTypeDef Servo_SaveLimit(uint8_t down)
{
  if (!Servo_IsSettled()) return HAL_BUSY;
  if (down)
  {
    if (s_pulse_us >= s_up_us) return HAL_ERROR;
    s_down_us = s_pulse_us;
  }
  else
  {
    if (s_pulse_us <= s_down_us) return HAL_ERROR;
    s_up_us = s_pulse_us;
  }
  return HAL_OK;
}

HAL_StatusTypeDef Servo_MoveToLimit(uint8_t down)
{
  return Servo_SetPulse(Servo_GetLimit(down));
}

uint16_t Servo_GetPulse(void)
{
  return s_pulse_us;
}

uint16_t Servo_GetLimit(uint8_t down)
{
  return down ? s_down_us : s_up_us;
}

HAL_StatusTypeDef Servo_Open(void)
{
  return Servo_SetAngle(SERVO_OPEN_ANGLE_DEG);
}

HAL_StatusTypeDef Servo_Close(void)
{
  return Servo_SetAngle(SERVO_CLOSE_ANGLE_DEG);
}

uint8_t Servo_GetAngle(void)
{
  const uint32_t span = SERVO_PULSE_AT_40_DEG_US - SERVO_PULSE_AT_0_DEG_US;
  if (s_pulse_us <= SERVO_PULSE_AT_0_DEG_US) return 0u;
  if (s_pulse_us >= SERVO_PULSE_AT_40_DEG_US) return SERVO_MAX_ANGLE_DEG;
  return (uint8_t)(((s_pulse_us - SERVO_PULSE_AT_0_DEG_US) * SERVO_MAX_ANGLE_DEG + span / 2u) / span);
}

uint8_t Servo_IsSettled(void)
{
  /* 预留一帧时间给 CCR2 在下个更新事件生效；无符号减法兼容 Tick 回绕。 */
  return (uint8_t)((s_initialized != 0u) &&
         ((uint32_t)(HAL_GetTick() - s_command_tick) >= SERVO_SETTLE_MS + 20u));
}

uint8_t Servo_IsWritingReady(void)
{
  return (uint8_t)(s_initialized && !Servo_BootLiftPending() &&
      (uint32_t)(HAL_GetTick()-s_command_tick)>=Servo_GetWritingWaitMs());
}
uint32_t Servo_GetWritingWaitMs(void)
{
  uint32_t delta=s_up_us>s_down_us?s_up_us-s_down_us:s_down_us-s_up_us;
  uint32_t wait=((delta+99u)/100u)*20u+20u;
  return wait<SERVO_WRITING_WAIT_MS?SERVO_WRITING_WAIT_MS:wait;
}
