#include "progress_lights.h"
#include "stm32f1xx.h"

/* ============================================================================
 *  RGB 氛围/流水灯快捷配置区（只需修改下面 3 个宏即可，无需改逻辑代码）
 * ============================================================================
 *  PROGRESS_LIGHTS_RAINBOW 可选配色方案：
 *    0 = 原版紫色依次呼吸进度灯（保留原始单色呼吸代码）
 *    1 = 全彩彩虹流水灯      （360° 全色相彩虹顺向流光 + 亮度波浪）
 *    2 = 赛博霓虹紫流水灯    （深紫 <-> 电光紫 <-> 品红，最搭紫色棋盘/PCB）
 *    3 = 极光青蓝流水灯      （冰蓝 <-> 翡翠青 <-> 深海蓝，清爽科技感）
 *    4 = 落日熔岩橙流水灯    （暖金 <-> 夕阳橙 <-> 烈焰红，热血电竞风）
 *    5 = 樱花粉紫流水灯      （樱花粉 <-> 玫瑰粉 <-> 薰衣草紫，柔和氛围感）
 *    6 = 森林薄荷绿流水灯    （薄荷青 <-> 翡翠绿 <-> 嫩叶黄绿，清新护眼）
 *    7 = 冰火双色流水灯      （电光冰蓝 <-> 烈焰红交替流淌，强对比）
 *    8 = 极简暖白流水灯      （柔和暖白光顺向波浪呼吸，桌面常亮不刺眼）
 * ============================================================================ */
#define PROGRESS_LIGHTS_RAINBOW     2

/* 全局亮度百分比（0 ~ 100）：
 *   0       = 熄灭
 *   15 ~ 35 = 桌面柔和不刺眼（推荐日常/防干扰 K230 识别）
 *   50 ~ 70 = 明亮鲜艳（适合比赛展台展示）
 *   100     = 硬件满亮度（255） */
#define PROGRESS_LIGHTS_BRIGHTNESS  35

/* 流水灯一整圈动画周期（毫秒）：数值越小流速越快，越大越舒缓（推荐 2000 ~ 6000） */
#define PROGRESS_LIGHTS_SPEED_MS    3600

enum
{
  LED_COUNT = 3,
  BITS_PER_LED = 24,
  DATA_SLOTS = LED_COUNT * BITS_PER_LED,
  RESET_SLOTS = 320,            /* 400 us low after the last data bit. */
  WS2812_BIT_HZ = 800000,
  CYCLE_MS = 10000,
  HALF_CYCLE_MS = CYCLE_MS / 2,
  FRAME_MS = 20
};

static uint16_t s_slots[DATA_SLOTS + RESET_SLOTS];
static uint16_t s_zero_high;
static uint16_t s_one_high;
#if PROGRESS_LIGHTS_RAINBOW == 0
static ProgressLightColor s_color;
#endif
static uint32_t s_cycle_start;
static uint32_t s_last_frame;
static volatile bool s_ready;

static uint32_t apply_global_brightness(uint32_t val_255)
{
  uint32_t pct = (uint32_t)PROGRESS_LIGHTS_BRIGHTNESS;
  if (pct > 100u) pct = 100u;
  return (val_255 * pct + 50u) / 100u;
}

#if PROGRESS_LIGHTS_RAINBOW == 0
/* ==================== 0：原版紫色依次呼吸进度灯代码（完整保留） ==================== */
static uint32_t smooth_level(uint32_t time_ms, uint32_t span_ms)
{
  const uint32_t x = time_ms * 255u / span_ms;
  return (x * x * (765u - 2u * x) + 32512u) / 65025u;
}

static uint32_t led_level(uint32_t phase, uint32_t led_index)
{
  const uint32_t rise_start = led_index * HALF_CYCLE_MS / LED_COUNT;
  const uint32_t rise_end = (led_index + 1u) * HALF_CYCLE_MS / LED_COUNT;
  const uint32_t fall_start = HALF_CYCLE_MS + rise_start;
  const uint32_t fall_end = HALF_CYCLE_MS + rise_end;
  const uint32_t duration = rise_end - rise_start;

  if (phase < rise_start || phase >= fall_end) return 0u;
  if (phase < rise_end) return smooth_level(phase - rise_start, duration);
  if (phase < fall_start) return 255u;
  return 255u - smooth_level(phase - fall_start, duration);
}

static uint32_t scaled_channel(uint8_t channel, uint32_t level)
{
  return apply_global_brightness((channel * level + 127u) / 255u);
}

static void encode_frame(uint32_t phase)
{
  uint16_t *slot = s_slots;

  /* Cascade order is LED1, LED5, LED6. Put the GRB bytes on the wire MSB first. */
  for (uint32_t i = 0; i < LED_COUNT; i++)
  {
    const uint32_t level = led_level(phase, i);
    const uint32_t grb = (scaled_channel(s_color.green, level) << 16) |
                         (scaled_channel(s_color.red, level) << 8) |
                          scaled_channel(s_color.blue, level);
    for (uint32_t mask = 1u << (BITS_PER_LED - 1u); mask; mask >>= 1)
    {
      *slot++ = (grb & mask) ? s_one_high : s_zero_high;
    }
  }
}
#else
/* ==================== 1~8：多配色丝滑流水灯引擎 ==================== */
static uint32_t pack_grb_scaled(uint32_t r, uint32_t g, uint32_t b, uint32_t wave_255)
{
  const uint32_t rr = apply_global_brightness((r * wave_255 + 127u) / 255u);
  const uint32_t gg = apply_global_brightness((g * wave_255 + 127u) / 255u);
  const uint32_t bb = apply_global_brightness((b * wave_255 + 127u) / 255u);
  return (gg << 16) | (rr << 8) | bb;
}

#if PROGRESS_LIGHTS_RAINBOW >= 2
/* 两色线性插值（t: 0~255） */
static uint32_t lerp_u8(uint32_t a, uint32_t b, uint32_t t)
{
  return (a * (255u - t) + b * t + 127u) / 255u;
}

/* 三色循环调色板插值（pos: 0~359） */
static uint32_t palette3_grb(uint32_t pos_deg, uint32_t wave_255,
                             uint8_t r0, uint8_t g0, uint8_t b0,
                             uint8_t r1, uint8_t g1, uint8_t b1,
                             uint8_t r2, uint8_t g2, uint8_t b2)
{
  const uint32_t p = pos_deg % 360u;
  uint32_t r, g, b;
  if (p < 120u)
  {
    const uint32_t t = (p * 255u) / 120u;
    r = lerp_u8(r0, r1, t); g = lerp_u8(g0, g1, t); b = lerp_u8(b0, b1, t);
  }
  else if (p < 240u)
  {
    const uint32_t t = ((p - 120u) * 255u) / 120u;
    r = lerp_u8(r1, r2, t); g = lerp_u8(g1, g2, t); b = lerp_u8(b1, b2, t);
  }
  else
  {
    const uint32_t t = ((p - 240u) * 255u) / 120u;
    r = lerp_u8(r2, r0, t); g = lerp_u8(g2, g0, t); b = lerp_u8(b2, b0, t);
  }
  return pack_grb_scaled(r, g, b, wave_255);
}
#endif

#if PROGRESS_LIGHTS_RAINBOW == 1
/* 纯整数 HSV (H:0~359, S=255, V=255) -> GRB 24-bit */
static uint32_t hsv_grb(uint32_t hue_deg, uint32_t wave_255)
{
  const uint32_t h = hue_deg % 360u;
  const uint32_t region = h / 60u;
  const uint32_t rem = h % 60u;
  const uint32_t rising = (255u * rem + 30u) / 60u;
  const uint32_t falling = 255u - rising;
  uint32_t r = 0u, g = 0u, b = 0u;

  switch (region)
  {
    case 0u: r = 255u;    g = rising;  b = 0u;      break;
    case 1u: r = falling; g = 255u;    b = 0u;      break;
    case 2u: r = 0u;      g = 255u;    b = rising;  break;
    case 3u: r = 0u;      g = falling; b = 255u;    break;
    case 4u: r = rising;  g = 0u;      b = 255u;    break;
    default: r = 255u;    g = 0u;      b = falling; break;
  }
  return pack_grb_scaled(r, g, b, wave_255);
}
#endif

static uint32_t theme_grb(uint32_t pos_deg, uint32_t wave_255)
{
#if PROGRESS_LIGHTS_RAINBOW == 1
  /* 1：全彩彩虹流水灯 */
  return hsv_grb(pos_deg, wave_255);
#elif PROGRESS_LIGHTS_RAINBOW == 2
  /* 2：赛博霓虹紫流水灯（深紫 <-> 电光紫 <-> 品红） */
  return palette3_grb(pos_deg, wave_255,
                      90u, 0u, 255u,
                      180u, 20u, 255u,
                      255u, 0u, 150u);
#elif PROGRESS_LIGHTS_RAINBOW == 3
  /* 3：极光青蓝流水灯（深海蓝 <-> 冰蓝 <-> 翡翠青） */
  return palette3_grb(pos_deg, wave_255,
                      0u, 60u, 255u,
                      0u, 190u, 255u,
                      0u, 255u, 170u);
#elif PROGRESS_LIGHTS_RAINBOW == 4
  /* 4：落日熔岩橙流水灯（暖金 <-> 夕阳橙 <-> 烈焰红） */
  return palette3_grb(pos_deg, wave_255,
                      255u, 180u, 0u,
                      255u, 80u, 0u,
                      255u, 10u, 10u);
#elif PROGRESS_LIGHTS_RAINBOW == 5
  /* 5：樱花粉紫流水灯（樱花粉 <-> 玫瑰粉 <-> 薰衣草紫） */
  return palette3_grb(pos_deg, wave_255,
                      255u, 110u, 180u,
                      255u, 40u, 140u,
                      170u, 70u, 255u);
#elif PROGRESS_LIGHTS_RAINBOW == 6
  /* 6：森林薄荷绿流水灯（薄荷青 <-> 翡翠绿 <-> 嫩叶黄绿） */
  return palette3_grb(pos_deg, wave_255,
                      40u, 255u, 180u,
                      0u, 255u, 70u,
                      160u, 255u, 20u);
#elif PROGRESS_LIGHTS_RAINBOW == 7
  /* 7：冰火双色流水灯（电光冰蓝 <-> 烈焰红 <-> 暗紫过渡） */
  return palette3_grb(pos_deg, wave_255,
                      0u, 180u, 255u,
                      255u, 20u, 10u,
                      130u, 0u, 200u);
#elif PROGRESS_LIGHTS_RAINBOW == 8
  /* 8：极简暖白流水灯（暖白 <-> 纯白 <-> 柔和香槟金） */
  return palette3_grb(pos_deg, wave_255,
                      255u, 200u, 130u,
                      255u, 235u, 200u,
                      255u, 170u, 90u);
#else
  #error "PROGRESS_LIGHTS_RAINBOW 仅支持 0 ~ 8，请检查顶部配色说明"
#endif
}

static void encode_frame(uint32_t phase)
{
  uint16_t *slot = s_slots;
  const uint32_t base_pos = (phase * 360u) / PROGRESS_LIGHTS_SPEED_MS;
  /* 亮度波峰沿 LED1 -> LED5 -> LED6 流动，波谷保留约 35% 底亮，流畅不闪烁 */
  const uint32_t wave_pos = (phase * 360u) / (PROGRESS_LIGHTS_SPEED_MS / 2u);

  for (uint32_t i = 0; i < LED_COUNT; i++)
  {
    const uint32_t pos = (base_pos + 360u - (i * 72u) % 360u) % 360u;
    const uint32_t wdeg = (wave_pos + 360u - (i * 120u) % 360u) % 360u;
    const uint32_t tri = (wdeg < 180u) ? wdeg : (360u - wdeg); /* 0..180 三角波 */
    const uint32_t wave_255 = 90u + (165u * tri) / 180u;      /* 90..255 平滑起伏 */
    const uint32_t grb = theme_grb(pos, wave_255);

    for (uint32_t mask = 1u << (BITS_PER_LED - 1u); mask; mask >>= 1)
    {
      *slot++ = (grb & mask) ? s_one_high : s_zero_high;
    }
  }
}
#endif

static void frame_start(void)
{
  /* End with CCR1 = 0 even if the previous DMA transfer encountered an error. */
  TIM4->DIER = 0;
  TIM4->CR1 &= ~TIM_CR1_CEN;
  DMA1_Channel7->CCR &= ~DMA_CCR_EN;
  DMA1->IFCR = DMA_IFCR_CGIF7;
  TIM4->CCR1 = 0;
  TIM4->EGR = TIM_EGR_UG;

  DMA1_Channel7->CNDTR = sizeof(s_slots) / sizeof(s_slots[0]);
  __DMB();
  DMA1_Channel7->CCR |= DMA_CCR_EN;
  /* Every Update copies the preloaded CCR into the active register, then DMA
     writes the following CCR. The initial zero prevents a truncated first bit. */
  TIM4->DIER = TIM_DIER_UDE;
  TIM4->CR1 |= TIM_CR1_CEN;
}

bool ProgressLights_Init(uint32_t timer_hz, ProgressLightColor color, uint32_t now_ms)
{
  const uint32_t period = (timer_hz + WS2812_BIT_HZ / 2u) / WS2812_BIT_HZ;
  if (timer_hz < 24000000u || timer_hz > 72000000u || s_ready) return false;

  RCC->APB2ENR |= RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
  (void)RCC->APB2ENR;
  if ((AFIO->MAPR & AFIO_MAPR_TIM4_REMAP) != 0u) return false;

  RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
  RCC->AHBENR |= RCC_AHBENR_DMA1EN;
  (void)RCC->APB1ENR;
  (void)RCC->AHBENR;

#if PROGRESS_LIGHTS_RAINBOW == 0
  s_color = color;
#else
  (void)color;
#endif
  s_zero_high = (uint16_t)((period + 2u) / 4u);
  s_one_high = (uint16_t)((period * 65u + 50u) / 100u);
  s_cycle_start = now_ms;
  s_last_frame = now_ms - FRAME_MS;

  TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_URS;
  TIM4->DIER = 0;
  TIM4->CCER = 0;
  TIM4->PSC = 0;
  TIM4->ARR = period - 1u;
  TIM4->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
  TIM4->CCR1 = 0;
  TIM4->EGR = TIM_EGR_UG;
  TIM4->CCER = TIM_CCER_CC1E;
  /* CRL[27:24] configures PB6 as 50 MHz alternate function push-pull. */
  GPIOB->CRL = (GPIOB->CRL & ~(0xFu << 24)) | (0xBu << 24);

  DMA1_Channel7->CCR = 0;
  DMA1_Channel7->CPAR = (uint32_t)(uintptr_t)&TIM4->CCR1;
  DMA1_Channel7->CMAR = (uint32_t)(uintptr_t)s_slots;
  DMA1_Channel7->CCR = DMA_CCR_DIR | DMA_CCR_MINC |
                       DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_PL_1;
  __DMB();
  s_ready = true;
  return true;
}

void ProgressLights_Tick(uint32_t now_ms)
{
  uint32_t elapsed;
  uint32_t phase;

  if (!s_ready || now_ms - s_last_frame < FRAME_MS) return;
  s_last_frame = now_ms;

  elapsed = now_ms - s_cycle_start;
#if PROGRESS_LIGHTS_RAINBOW == 0
  phase = elapsed % CYCLE_MS;
#else
  phase = elapsed % PROGRESS_LIGHTS_SPEED_MS;
#endif
  s_cycle_start += elapsed - phase;

  /* At 50 Hz the previous transfer has had 20 ms to complete (<500 us nominal).
     Stop any outstanding DMA before writing into its buffer. */
  TIM4->DIER = 0;
  DMA1_Channel7->CCR &= ~DMA_CCR_EN;
  encode_frame(phase);
  frame_start();
}
