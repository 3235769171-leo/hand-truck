#ifndef Y42_HOST_PLATFORM_H
#define Y42_HOST_PLATFORM_H

/* Compile the real driver while replacing only HAL and FreeRTOS boundaries. */
#define __MAIN_H
#define __USART_H__
#define INC_FREERTOS_H
#define INC_TASK_H
#define SEMAPHORE_H

#include <assert.h>
#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct {
  uint16_t RxXferCount;
  uint32_t ErrorCode;
  uint8_t *buffer;
  uint16_t size;
} UART_HandleTypeDef;
typedef struct { unsigned int mutex, available; } StaticSemaphore_t;
typedef StaticSemaphore_t *SemaphoreHandle_t;
typedef int BaseType_t;

extern UART_HandleTypeDef huart2, huart3;
#define USART2_IRQn 2
#define USART3_IRQn 3
#define HAL_UART_ERROR_NONE 0U
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) (ms)
#define configASSERT(condition) assert(condition)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define portYIELD_FROM_ISR(woken) ((void)(woken))
#define __HAL_UART_CLEAR_OREFLAG(uart) ((void)(uart))

SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *storage);
SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *storage);
BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, uint32_t timeout);
BaseType_t xSemaphoreGive(SemaphoreHandle_t sem);
BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t sem, BaseType_t *woken);
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t subpriority);
void HAL_NVIC_EnableIRQ(int irq);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                    uint16_t length, uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data,
                                      uint16_t length);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);

#endif
