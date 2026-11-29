#include "magnet.h"

#define MAGNET_PORT GPIOA
#define MAGNET_PIN  GPIO_PIN_1

void Magnet_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  /* 先将输出寄存器置低，再配置推挽输出。A1 高电平点亮 U7。 */
  Magnet_Set(0u);
  gpio.Pin = MAGNET_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MAGNET_PORT, &gpio);
}

void Magnet_Set(uint8_t on)
{
  HAL_GPIO_WritePin(MAGNET_PORT, MAGNET_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

uint8_t Magnet_IsOn(void)
{
  return (HAL_GPIO_ReadPin(MAGNET_PORT, MAGNET_PIN) == GPIO_PIN_SET) ? 1u : 0u;
}
