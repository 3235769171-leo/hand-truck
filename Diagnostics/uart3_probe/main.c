/* Standalone UART3 probe. Build separately; do not add to the vehicle target. */
#include "stm32f4xx_hal.h"

#ifndef UART3_PROBE_USE_HSI
#define UART3_PROBE_USE_HSI 0
#endif

static UART_HandleTypeDef probe_uart;
volatile HAL_StatusTypeDef uart3_probe_status = HAL_OK;
volatile uint32_t uart3_probe_count;

static void ProbeError(void)
{
  __disable_irq();
  for (;;) {}
}

static void ProbeClockInit(void)
{
  RCC_OscInitTypeDef oscillator = {0};
  RCC_ClkInitTypeDef clocks = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
#if UART3_PROBE_USE_HSI
  oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  oscillator.HSIState = RCC_HSI_ON;
  oscillator.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  oscillator.PLL.PLLM = 8U;
#else
  oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  oscillator.HSEState = RCC_HSE_ON;
  oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  oscillator.PLL.PLLM = 4U;
#endif
  oscillator.PLL.PLLState = RCC_PLL_ON;
  oscillator.PLL.PLLN = 168U;
  oscillator.PLL.PLLP = RCC_PLLP_DIV2;
  oscillator.PLL.PLLQ = 4U;
  if (HAL_RCC_OscConfig(&oscillator) != HAL_OK) { ProbeError(); }

  clocks.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                     RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clocks.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clocks.APB1CLKDivider = RCC_HCLK_DIV4;
  clocks.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_5) != HAL_OK) { ProbeError(); }
}

void HAL_UART_MspInit(UART_HandleTypeDef *uart)
{
  GPIO_InitTypeDef gpio = {0};
  if (uart->Instance != USART3) { return; }
  __HAL_RCC_USART3_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &gpio);
}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

int main(void)
{
  static const uint8_t message[] = "UUUU UART3 123456789\r\n";
  GPIO_InitTypeDef gpio = {0};

  (void)HAL_Init();
  /* Preserve the requested PD10 high level, without enabling motor outputs. */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_SET);
  gpio.Pin = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &gpio);

  ProbeClockInit();
  probe_uart.Instance = USART3;
  probe_uart.Init.BaudRate = 115200U;
  probe_uart.Init.WordLength = UART_WORDLENGTH_8B;
  probe_uart.Init.StopBits = UART_STOPBITS_1;
  probe_uart.Init.Parity = UART_PARITY_NONE;
  probe_uart.Init.Mode = UART_MODE_TX_RX;
  probe_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  probe_uart.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&probe_uart) != HAL_OK) { ProbeError(); }

  for (;;)
  {
    __HAL_UART_CLEAR_OREFLAG(&probe_uart);
    uart3_probe_status = HAL_UART_Transmit(&probe_uart, message,
                                          sizeof(message) - 1U, 100U);
    uart3_probe_count++;
    HAL_Delay(500U);
  }
}
