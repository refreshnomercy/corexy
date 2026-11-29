#ifndef HOST_MAIN_H
#define HOST_MAIN_H
#include <stdint.h>
typedef struct { uint32_t odr; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
extern GPIO_TypeDef host_gpio_a;
#define GPIOA (&host_gpio_a)
#define GPIO_PIN_1 (1u << 1)
#define B2_Pin (1u << 5)
#define B2_GPIO_Port GPIOA
#define GPIO_MODE_OUTPUT_PP 1u
#define GPIO_NOPULL 0u
#define GPIO_SPEED_FREQ_LOW 2u
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *config);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
typedef struct { void *Instance; struct { uint32_t BaudRate; } Init; } UART_HandleTypeDef;
#define USART1 ((void *)1)
#define USART1_IRQn 37
#define USART2 ((void *)2)
#define USART3 ((void *)3)
#define USART2_IRQn 38
#define UART_FLAG_TC 1
#define RESET 0
#define __HAL_UART_GET_FLAG(u, f) 1
void HAL_NVIC_SetPriority(int irq, int priority, int sub);
void HAL_NVIC_EnableIRQ(int irq);
int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len);
int HAL_UART_Init(UART_HandleTypeDef *uart);
int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout);
typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2 } HAL_StatusTypeDef;
void Error_Handler(void);
#define __IO volatile
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
static uint32_t __get_PRIMASK(void) { return 0u; }
static void __disable_irq(void) { }
static void __set_PRIMASK(uint32_t v) { (void)v; }
#endif
