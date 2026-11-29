/* USART1蓝牙控制台：ASCII命令行与状态/运动报告。 */
#include "bt.h"
#include "usart.h"
#include "corexy.h"
#include "can.h"
#include "Buzzer.h"
#include "motion.h"
#include "hmi.h"
#include "magnet.h"
#include "servo.h"
#include "Key.h"
#include "line_plan.h"

static char    s_buf[208]; /* Full WEB STATE incl. all task limits and saved spans. */
static uint8_t s_len = 0u;

static char    s_line[24];
static uint8_t s_lineLen = 0u;
static uint8_t s_line_drop;
static uint8_t s_cal_requested, s_web_telemetry;
static uint32_t s_web_tick;
static uint32_t s_stop_sequence;
static uint16_t s_web_feed = (uint16_t)HMI_MOVE_FEED;
static uint16_t s_writing_feed=120u,s_writing_acc=4000u;
static void bt_path_config(void);
#define BT_RX_CAPACITY 128u
static uint8_t s_rx_byte, s_rx[BT_RX_CAPACITY];
static volatile uint16_t s_rx_head, s_rx_tail, s_rx_len;
static volatile uint8_t s_rx_lost;

static void bt_ch(char c)
{
  if (s_len < (uint8_t)(sizeof(s_buf) - 2u))
  {
    s_buf[s_len++] = c;
  }
}

static void bt_flush(void)
{
  if (s_len > 0u)
  {
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)s_buf, (uint16_t)s_len, 100u);
  }
  s_len = 0u;
}

void BT_Puts(const char *s)
{
  while (*s != '\0') bt_ch(*s++);
}

void BT_PutInt(int32_t v)
{
  char     tmp[12];
  uint8_t  n = 0u;
  uint32_t u;

  if (v < 0) { bt_ch('-'); u = (uint32_t)(-v); }
  else       { u = (uint32_t)v; }

  do
  {
    tmp[n++] = (char)('0' + (u % 10u));
    u /= 10u;
  } while ((u != 0u) && (n < 11u));

  while (n > 0u) bt_ch(tmp[--n]);
}

void BT_Tag(const char *tag)
{
  s_len = 0u;
  BT_Puts(tag);
  bt_ch('\r');
  bt_ch('\n');
  bt_flush();
}

void BT_NewLine(void)
{
  bt_ch('\r');
  bt_ch('\n');
  bt_flush();
}

void BT_PutCm(float mm)
{
  int32_t v = (int32_t)(mm + 0.5f);

  if (v < 0)
  {
    bt_ch('-');
    v = -v;
  }

  BT_PutInt(v / 10);
  bt_ch('.');
  BT_PutInt(v % 10);
}

/* 统一位置报告的毫米格式，兼容实际编码器坐标的轻微负值。 */
void BT_PutMm(float mm)
{
  int32_t value, fraction;
  if (mm < 0.0f) { bt_ch('-'); mm = -mm; }
  value = (int32_t)(mm * 100.0f + 0.5f);
  fraction = value % 100;
  BT_PutInt(value / 100); bt_ch('.');
  if (fraction < 10) bt_ch('0');
  BT_PutInt(fraction);
}

/* 输出电流、标定范围、回包年龄与边界/故障原因BR。 */
void BT_Status(void)
{
  float xm, ym;

  corexy_get_area(&xm, &ym);

  s_len = 0u;
  BT_Puts("CA=");   BT_PutInt((int32_t)corexy_get_a_current());
  BT_Puts(" CB=");  BT_PutInt((int32_t)corexy_get_b_current());
  BT_Puts(" CAL="); BT_PutInt((int32_t)corexy_is_calibrated());
  BT_Puts(" X=");   BT_PutCm(xm);
  BT_Puts("cm Y="); BT_PutCm(ym);

  BT_Puts("cm SA="); BT_PutInt((int32_t)corexy_get_a_silent_ms());
  BT_Puts(" SB=");   BT_PutInt((int32_t)corexy_get_b_silent_ms());
  BT_Puts(" BR=");   BT_PutInt((int32_t)corexy_get_bound_reason());
  BT_Puts(" PA=");   BT_PutInt((int32_t)corexy_get_a_pos_age_ms());
  BT_Puts(" PB=");   BT_PutInt((int32_t)corexy_get_b_pos_age_ms());
  BT_Puts(" TH=");   BT_PutInt((int32_t)corexy_get_current_limit());
  BT_Puts(" BTH=");  BT_PutInt((int32_t)COREXY_BOUND_CURRENT_MA);
  BT_Puts(" MTH=");  BT_PutInt((int32_t)COREXY_MOVE_CURRENT_MA);
  BT_Puts(" WTH=");  BT_PutInt((int32_t)COREXY_WRITING_CURRENT_MA);
  bt_ch('\r');
  bt_ch('\n');
  bt_flush();
}

void BT_Dimensions(void)
{
  float xm, ym;

  corexy_get_area(&xm, &ym);

  s_len = 0u;
  BT_Puts("DIM ");

  if (corexy_is_calibrated() != 0u)
  {
    BT_Puts("X=");  BT_PutCm(xm);  BT_Puts("cm  Y=");  BT_PutCm(ym);  BT_Puts("cm");
  }
  else
  {
    BT_Puts("not calibrated");
  }

  bt_ch('\r');
  bt_ch('\n');
  bt_flush();
}

/* 报告命令/编码器增量、模型坐标和BR；命令接受不表示实际到位。 */
void BT_ReportMove(const char *what, int32_t a0, int32_t b0, int32_t ea0, int32_t eb0)
{
  float x, y;

  corexy_get_pos(&x, &y);

  s_len = 0u;
  BT_Puts("MOVE ");
  BT_Puts(what);
  BT_Puts(" cmdA="); BT_PutInt(corexy_get_a_pulse() - a0);
  BT_Puts(" cmdB="); BT_PutInt(corexy_get_b_pulse() - b0);
  BT_Puts(" encA="); BT_PutInt(corexy_get_a_read() - ea0);
  BT_Puts(" encB="); BT_PutInt(corexy_get_b_read() - eb0);
  BT_Puts(" -> x="); BT_PutInt((int32_t)(x * 100.0f));
  BT_Puts("/100 y="); BT_PutInt((int32_t)(y * 100.0f));
  BT_Puts("/100 BR="); BT_PutInt((int32_t)corexy_get_bound_reason());
  bt_ch('\r');
  bt_ch('\n');
  bt_flush();
}

/* 仅复用已有位置快照，不向CAN增加读命令。网页须先用V确认协议版本。 */
static void bt_web_snapshot(void)
{
  float x, y, xm, ym, sx=0.0f, sy=0.0f;
  uint8_t valid, saved;
  saved=corexy_get_saved_area(&sx,&sy);
  corexy_get_area(&xm, &ym);
  BT_Puts("WEB STATE CAL="); BT_PutInt((int32_t)corexy_get_cal_state());
  BT_Puts(" BUSY="); BT_PutInt((int32_t)Motion_IsBusy());
  BT_Puts(" FAULT="); BT_PutInt((int32_t)corexy_watch_stalled());
  BT_Puts(" ENABLED="); BT_PutInt((int32_t)corexy_is_enabled());
  BT_Puts(" XMAX="); BT_PutMm(xm); BT_Puts("mm YMAX="); BT_PutMm(ym);
  BT_Puts("mm CTH="); BT_PutInt((int32_t)COREXY_BOUND_CURRENT_MA);
  BT_Puts(" MTH="); BT_PutInt((int32_t)COREXY_MOVE_CURRENT_MA);
  BT_Puts(" WTH="); BT_PutInt((int32_t)COREXY_WRITING_CURRENT_MA);
  BT_Puts(" TH="); BT_PutInt((int32_t)corexy_get_current_limit());
  BT_Puts(" FEED="); BT_PutInt((int32_t)s_web_feed);
  BT_Puts(" SAVED="); BT_PutInt(saved);
  BT_Puts(" REF="); BT_PutInt(corexy_is_origin_only() ? 2 : 4);
  BT_Puts(" SXMAX="); BT_PutMm(sx); BT_Puts("mm SYMAX="); BT_PutMm(sy); BT_Puts("mm"); BT_NewLine();
  valid = (corexy_is_calibrated() && !corexy_watch_stalled() &&
           corexy_get_actual_pos_fresh(&x, &y, 300u)) ? 1u : 0u;
  BT_Puts("WEB POS VALID="); BT_PutInt((int32_t)valid);
  if (valid)
  {
    BT_Puts(" X="); BT_PutMm(x); BT_Puts("mm Y="); BT_PutMm(y); BT_Puts("mm");
  }
  BT_NewLine();
}

uint8_t BT_TakeCalibrationRequest(void)
{
  uint8_t requested = s_cal_requested;
  s_cal_requested = 0u;
  return requested;
}

uint32_t BT_StopSequence(void) { return s_stop_sequence; }

/* G以0.01mm整数编码：G9896,3848，严格两数，不使用不受限sscanf/浮点解析。 */
static uint8_t bt_coordinate(const char **cursor, uint32_t *value)
{
  const char *p = *cursor;
  uint8_t digits = 0u;
  uint32_t v = 0u;
  while (*p >= '0' && *p <= '9')
  {
    if (++digits > 5u) return 0u;
    v = v * 10u + (uint32_t)(*p++ - '0');
    if (v > 30000u) return 0u;
  }
  if (digits == 0u) return 0u;
  *cursor = p; *value = v;
  return 1u;
}

void BT_ReportServo(void)
{
  BT_Puts("SERVO US="); BT_PutInt((int32_t)Servo_GetPulse());
  BT_Puts(" UP="); BT_PutInt((int32_t)Servo_GetLimit(0u));
  BT_Puts(" DOWN="); BT_PutInt((int32_t)Servo_GetLimit(1u)); BT_NewLine();
  BT_Puts("SERVO BOOT_WAIT="); BT_PutInt(Servo_BootLiftPending()); BT_NewLine();
}

static void bt_servo(void)
{
  const char *end = &s_line[1];
  HAL_StatusTypeDef result;
  uint32_t target;
#ifdef SERVO_FLASH_CALIBRATION
  uint32_t down;
  uint8_t stored = 0u;
#endif
  if(Motion_PathPending() && !(s_lineLen==2u && s_line[1]=='?') &&
      (Motion_PathRunning() || !(s_lineLen==2u && (s_line[1]=='U' || s_line[1]=='D'))))
  { BT_Tag("SERVO BUSY: stroke owns motion");return; }

  if(!(s_lineLen==2u && s_line[1]=='?') && Servo_BootLiftPending())
  { BT_Tag("SERVO BUSY: holding startup installation position"); return; }
  if (s_lineLen == 2u && s_line[1] == '?')
  {
    BT_Puts("SERVO TARGET="); BT_PutInt((int32_t)Servo_GetAngle()); BT_NewLine();
  }
  else if (s_lineLen == 2u && (s_line[1] == 'U' || s_line[1] == 'D'))
  {
    result = Servo_MoveToLimit((uint8_t)(s_line[1] == 'D'));
    if (result != HAL_OK) { BT_Tag("SERVO REJECT: driver unavailable"); return; }
  }
  else if (s_lineLen == 2u && (s_line[1] == '+' || s_line[1] == '-'))
  {
    result = Servo_Jog((uint8_t)(s_line[1] == '-'));
    if (result == HAL_BUSY) { BT_Tag("SERVO BUSY: wait before jogging"); return; }
    if (result != HAL_OK) { BT_Tag("SERVO REJECT: calibration pulse range"); return; }
  }
  else if (s_lineLen == 3u && s_line[1] == 'S' && (s_line[2] == 'U' || s_line[2] == 'D'))
  {
    result = Servo_SaveLimit((uint8_t)(s_line[2] == 'D'));
    if (result == HAL_BUSY) { BT_Tag("SERVO BUSY: wait before saving"); return; }
    if (result != HAL_OK) { BT_Tag("SERVO REJECT: UP pulse must be greater than DOWN"); return; }
  }
#ifdef SERVO_FLASH_CALIBRATION
  else if (s_line[1] == 'P' || s_line[1] == 'W')
  {
    if (Motion_IsBusy()) { BT_Tag("SERVO BUSY: XY motion active"); return; }
    end = &s_line[2];
    if (!bt_coordinate(&end, &target)) { BT_Tag("SERVO REJECT: invalid PWM"); return; }
    if (s_line[1] == 'P') {
      if (*end != '\0') { BT_Tag("SERVO REJECT: use TP<pulse>"); return; }
      result = Servo_CalibratePulse((uint16_t)target);
    } else {
      if (*end++ != ',' || !bt_coordinate(&end, &down) || *end != '\0') {
        BT_Tag("SERVO REJECT: use TW<up>,<down>"); return;
      }
      result = Servo_SaveCalibration((uint16_t)target, (uint16_t)down);
      stored = (uint8_t)(result == HAL_OK);
    }
    if (result == HAL_BUSY) { BT_Tag("SERVO BUSY: wait for PWM to settle"); return; }
    if (result != HAL_OK) { BT_Tag("SERVO REJECT: PWM range or FLASH save failed"); return; }
  }
#endif
  else
  {
    if (!bt_coordinate(&end, &target) || end != &s_line[s_lineLen] || target > SERVO_MAX_ANGLE_DEG)
    { BT_Tag("SERVO REJECT: use TU TD T+ T- TSU TSD T? or T0..T40"); return; }
    if (Servo_SetAngle((int32_t)target) != HAL_OK)
    { BT_Tag("SERVO REJECT: driver unavailable or outside saved limits"); return; }
    BT_Puts("SERVO TARGET="); BT_PutInt((int32_t)Servo_GetAngle()); BT_NewLine();
    return;
  }

  BT_ReportServo();
#ifdef SERVO_FLASH_CALIBRATION
  if ((s_line[1] == '?' || stored) && Servo_CalibrationAvailable()) {
    BT_Puts("SERVO BOOT="); BT_PutInt(Servo_GetStartupPulse()); BT_NewLine();
    BT_Puts("SERVO AUTO_UP="); BT_PutInt(SERVO_BOOT_LIFT_US);
    BT_Puts(" DELAY="); BT_PutInt(SERVO_BOOT_LIFT_DELAY_MS); BT_NewLine();
    BT_Puts("SERVO CAL MIN="); BT_PutInt(SERVO_WEB_MIN_US);
    BT_Puts(" MAX="); BT_PutInt(SERVO_WEB_MAX_US);
    BT_Puts(" SAVED="); BT_PutInt(Servo_CalibrationSaved()); BT_NewLine();
  }
  if (stored) {
    BT_Puts("SERVO STORED UP="); BT_PutInt(Servo_GetLimit(0u));
    BT_Puts(" DOWN="); BT_PutInt(Servo_GetLimit(1u)); BT_NewLine();
  }
  if(s_line[1]=='?' || stored)bt_path_config();
#endif
}

/* 普通运动提交异步任务；状态/停止命令不恢复使能，也不解除故障。 */
static void bt_path_config(void)
{
  BT_Puts("PATH CONFIG V=1 MAX=");BT_PutInt(PATH_PLAN_MAX);
  BT_Puts(" FEED=");BT_PutInt(s_writing_feed);
  BT_Puts(" ACC=");BT_PutInt(s_writing_acc);
  BT_Puts(" PEN=");BT_PutInt((int32_t)Servo_GetWritingWaitMs());BT_NewLine();
}
static void bt_exec(void)
{
  char     cmd = s_line[0];
  int32_t  v   = 0;
  uint8_t  i   = 1u;
  uint8_t  neg = 0u;
  const char *p;
  uint32_t gx, gy, gi;

  if (cmd == 'M' || cmd == 'm')
  {
    if (s_lineLen != 2u || (s_line[1] != '0' && s_line[1] != '1' && s_line[1] != '?'))
    { BT_Tag("CMD REJECT: use M1, M0, or M?"); return; }
    if (s_line[1] != '?') Magnet_Set(s_line[1] == '1');
    BT_Tag(Magnet_IsOn() ? "MAG PA1=HIGH" : "MAG PA1=LOW");
    return;
  }

  if (cmd == 'K' || cmd == 'k')
  {
    if (s_lineLen != 2u || s_line[1] != '?')
    { BT_Tag("CMD REJECT: use K?"); return; }
    BT_Tag(HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == GPIO_PIN_SET ?
           "KEY2 PA5=HIGH" : "KEY2 PA5=LOW");
    return;
  }

  if (cmd == 'V' || cmd == 'v')
  {
    if (s_line[1] != '\0') { BT_Tag("CMD REJECT: V takes no arguments"); return; }
    s_web_telemetry = 1u;
    BT_Tag("WEB PROTO V=1 CAL=1 XY=1 POS=1 STOP=1 HOME=1 FEED=1 PATH=1");
    bt_path_config();
    bt_web_snapshot(); s_web_tick = HAL_GetTick();
    return;
  }
  if (cmd == 'C' || cmd == 'c' || cmd == 'O' || cmd == 'o')
  {
    if (s_line[1] != '\0') { BT_Tag("CMD REJECT: C/O take no arguments"); return; }
    if (s_cal_requested || corexy_get_cal_state() == COREXY_CAL_RUNNING || Motion_IsBusy())
    { BT_Tag("CAL REJECT: busy, send S first"); return; }
    s_cal_requested = (uint8_t)((cmd=='O' || cmd=='o') ? 2u : 1u);
    BT_Tag(s_cal_requested==2u ? "WEB HOME REQUEST" : "WEB CAL REQUEST");
    return;
  }
  if ((corexy_get_cal_state() == COREXY_CAL_RUNNING || s_cal_requested) &&
      cmd != 'S' && cmd != 's' && cmd != 'R' && cmd != 'r' &&
      cmd != 'D' && cmd != 'd' && cmd != 'H' && cmd != 'h')
  { BT_Tag("CMD REJECT: calibration active/pending"); return; }
  if (cmd == 'T' || cmd == 't')
  {
    s_len = 0u;
    bt_servo();
    return;
  }
  if(cmd=='W') {
    if(s_lineLen==2u && s_line[1]=='?') { bt_path_config();return; }
    p=&s_line[2];
    if(s_line[1]=='G' && bt_coordinate(&p,&gx) && *p++==',' && bt_coordinate(&p,&gy)) {
      gi=0u;
      if(*p==',') { ++p;if(!bt_coordinate(&p,&gi))gi=9u; }
      if(*p=='\0' && (gi==0u || gi==2u)) {
        Motion_PathTravel((uint16_t)gx,(uint16_t)gy,(float)s_writing_feed,(float)s_writing_acc,(uint8_t)gi);return;
      }
    }
    p=&s_line[2];
    if(s_line[1]=='F' && bt_coordinate(&p,&gx) && *p++==',' &&
        bt_coordinate(&p,&gy) && *p=='\0' && gx>=5u && gx<=150u && gy>=100u && gy<=4000u) {
      if(Motion_IsBusy()) { BT_Tag("PATH REJECT: wait until idle before settings");return; }
      s_writing_feed=(uint16_t)gx;s_writing_acc=(uint16_t)gy;bt_path_config();return;
    }
    p=&s_line[2];
    if(s_line[1]=='B' && bt_coordinate(&p,&gx)) {
      gy=0u;
      if(*p==',') { ++p;if(!bt_coordinate(&p,&gy))gy=9u; }
      if(*p=='\0' && gy<=1u) {
        Motion_PathBegin((uint16_t)gx,(float)s_writing_feed,(float)s_writing_acc,(uint8_t)gy);return;
      }
    }
    p=&s_line[2];
    if(s_line[1]=='P' && bt_coordinate(&p,&gi) && *p++==',' &&
        bt_coordinate(&p,&gx) && *p++==',' && bt_coordinate(&p,&gy) && *p=='\0') {
      Motion_PathPoint((uint16_t)gi,(uint16_t)gx,(uint16_t)gy);return;
    }
    p=&s_line[2];
    if(s_line[1]=='E' && bt_coordinate(&p,&gx) && *p=='\0') {
      Motion_PathCommit((uint16_t)gx);return;
    }
    if(Motion_PathPending())Motion_Stop();
    BT_Tag("PATH REJECT: malformed W command");return;
  }
  if (cmd == 'F' || cmd == 'f')
  {
    p=&s_line[1];
    if(!bt_coordinate(&p,&gx) || *p!='\0' || gx<5u || gx>50u)
    { BT_Tag("CMD REJECT: F<5..50> integer mm/s required"); return; }
    if(Motion_IsBusy() || corexy_move_busy())
    { BT_Tag("CMD REJECT: wait until motion is idle before changing feed"); return; }
    s_web_feed=(uint16_t)gx;
    BT_Puts("WEB FEED="); BT_PutInt(s_web_feed); BT_Puts(" MIN=5 MAX=50"); BT_NewLine();
    bt_web_snapshot();
    return;
  }
  if (cmd == 'G' || cmd == 'g')
  {
    p = &s_line[1];
    if (!bt_coordinate(&p, &gx) || *p++ != ',' ||
        !bt_coordinate(&p, &gy) || *p != '\0')
    { BT_Tag("CMD REJECT: use G<x100>,<y100>, range 0..30000"); return; }
    (void)Motion_SubmitXY((float)gx / 100.0f, (float)gy / 100.0f, (float)s_web_feed, "WEB/XY");
    return;
  }

  while (s_line[i] == ' ') i++;
  if (s_line[i] == '-')      { neg = 1u; i++; }
  else if (s_line[i] == '+') { i++; }

  while ((s_line[i] >= '0') && (s_line[i] <= '9'))
  {
    if (v > 300 || v * 10 + (int32_t)(s_line[i] - '0') > 300)
    { BT_Tag("CMD REJECT: distance exceeds 300mm"); return; }
    v = (v * 10) + (int32_t)(s_line[i] - '0');
    i++;
  }
  if (neg != 0u) v = -v;

  while (s_line[i] == ' ') ++i;
  if (s_line[i] != '\0')
  { BT_Tag("CMD REJECT: integer distance required"); return; }

  switch (cmd)
  {
    case 'X': case 'x':
      (void)Motion_SubmitRelative((float)v, 0.0f, 20.0f, "BT/X");
      break;

    case 'Y': case 'y':
      (void)Motion_SubmitRelative(0.0f, (float)v, 20.0f, "BT/Y");
      break;

    case 'A': case 'a':
      (void)Motion_JogMotor(EMM_ADDR_A, (int32_t)((float)v * PULSE_PER_MM), 100u);
      break;

    case 'B': case 'b':
      (void)Motion_JogMotor(EMM_ADDR_B, (int32_t)((float)v * PULSE_PER_MM), 100u);
      break;

    case 'S': case 's':
      ++s_stop_sequence;
      s_cal_requested = 0u;
      corexy_cancel_calibration();
      Motion_Stop();
      HMI_DiscardInput();
      BT_DiscardInput();
      BT_Tag("STOP: pending cleared");
      break;

    case 'Z': case 'z':
      Motion_Stop();
      HMI_DiscardInput();
      BT_DiscardInput();
      if (corexy_watch_stalled()) { BT_Tag("ZERO REJECT: stop/fault not cleared"); break; }
      corexy_set_zero();
      BT_Tag("ZERO");
      break;

    case 'D': case 'd':
      BT_Dimensions();
      break;

    case 'R': case 'r':
      BT_Status();
      if (s_web_telemetry) bt_web_snapshot();
      break;

    case 'H': case 'h':
    default:
      BT_Tag("CMDS: C=cal G<x100>,<y100>=XY V=web X<mm> Y<mm> A<mm> B<mm> S=stop Z=zero D=dimensions R=status H=help");
      BT_Tag("MAGNET: M1=on M0=off M?=read PA1");
      BT_Tag("KEY2: K?=read PA5");
      BT_Tag("SERVO: T0..T40=set target T?=read target");
      BT_Tag("SERVO LIMITS: TU=up TD=down T+=jog up T-=jog down TSU=save up TSD=save down (until reset)");
      break;
  }
}

/* USART1中断只入队并重挂接收；主循环解析，避免ACK短等待丢掉停止命令。 */
void BT_UartRxCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance != huart1.Instance) return;
  if (s_rx_len < BT_RX_CAPACITY)
  {
    s_rx[s_rx_tail] = s_rx_byte;
    s_rx_tail = (s_rx_tail + 1u) % BT_RX_CAPACITY;
    ++s_rx_len;
  }
  else s_rx_lost = 1u;
  (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

void BT_UartErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance != huart1.Instance) return;
  s_rx_lost = 1u;
  (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

void BT_DiscardInput(void)
{
  uint32_t lock = __get_PRIMASK(); __disable_irq();
  s_rx_head = s_rx_tail = s_rx_len = 0u;
  s_rx_lost = s_lineLen = s_line_drop = 0u;
  s_cal_requested = 0u;
  __set_PRIMASK(lock);
}

/* 丢字节/超长行不能拼成另一条运动命令；清队列并取消活动任务。 */
static void bt_rx(void)
{
  uint8_t ch;
  uint32_t lock;
  for (;;)
  {
    lock = __get_PRIMASK(); __disable_irq();
    if (s_rx_lost)
    {
      s_rx_head = s_rx_tail = s_rx_len = 0u;
      s_rx_lost = 0u; s_lineLen = 0u; s_line_drop = 1u;
      __set_PRIMASK(lock);
      ++s_stop_sequence;
      s_cal_requested = 0u;
      corexy_cancel_calibration();
      Motion_Stop(); HMI_DiscardInput();
      BT_Tag("BT RX LOST: stopped; send a new line");
      return;
    }
    if (s_rx_len == 0u) { __set_PRIMASK(lock); return; }
    ch = s_rx[s_rx_head]; s_rx_head = (s_rx_head + 1u) % BT_RX_CAPACITY;
    --s_rx_len;
    __set_PRIMASK(lock);

#if BT_ECHO

    if (((ch >= 32u) && (ch < 127u)) || (ch == (uint8_t)'\r') || (ch == (uint8_t)'\n'))
    {
      (void)HAL_UART_Transmit(&huart1, &ch, 1u, 20u);
    }
#endif

    if ((ch == (uint8_t)'\r') || (ch == (uint8_t)'\n'))
    {
      if (!s_line_drop && s_lineLen > 0u)
      {
        s_line[s_lineLen] = '\0';
        bt_exec();
        s_lineLen = 0u;
      }
      s_lineLen = s_line_drop = 0u;
    }
    else if (!s_line_drop && s_lineLen < (uint8_t)(sizeof(s_line) - 1u))
    {
      s_line[s_lineLen++] = (char)ch;
    }
    else
    {
      s_lineLen = 0u; s_line_drop = 1u;
    }
  }
}

/* USART1固定115200，等待蓝牙上电稳定，不再扫描波特率。 */
void BT_Init(void)
{
  huart1.Init.BaudRate = BT_BAUD;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_Delay(600);
  s_web_telemetry = 0u; s_web_tick = 0u; s_stop_sequence = 0u;
  s_web_feed=(uint16_t)HMI_MOVE_FEED;
  s_writing_feed=120u;s_writing_acc=4000u;
  s_rx_head = s_rx_tail = s_rx_len = 0u;
  s_rx_lost = s_lineLen = s_line_drop = 0u;
  HAL_NVIC_SetPriority(USART1_IRQn, 5u, 0u);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

/* 接收命令并每500ms输出状态；阻塞自检期间不会持续执行。 */
void BT_Poll(void)
{
  static uint32_t statusTick = 0u;

  bt_rx();

  if (s_web_telemetry && HAL_GetTick() - s_web_tick >= 200u)
  {
    s_web_tick = HAL_GetTick();
    bt_web_snapshot();
  }

  if ((HAL_GetTick() - statusTick) >= BT_STATUS_PERIOD_MS)
  {
    statusTick = HAL_GetTick();
    BT_Status();
  }
}
