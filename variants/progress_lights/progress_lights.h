#ifndef PROGRESS_LIGHTS_H
#define PROGRESS_LIGHTS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint8_t red;
  uint8_t green;
  uint8_t blue;
} ProgressLightColor;

/* Reserve PB6 (TIM4_CH1, default mapping), TIM4 and DMA1 Channel 7. */
bool ProgressLights_Init(uint32_t timer_hz, ProgressLightColor color, uint32_t now_ms);

/* Call from the 1 ms system tick after initializing the driver. */
void ProgressLights_Tick(uint32_t now_ms);

#endif
