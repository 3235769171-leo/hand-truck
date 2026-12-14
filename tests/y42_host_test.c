#include "zdt_y42.h"
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart2, huart3;
static UART_HandleTypeDef *active_uart;
static uint8_t reply[16];
static uint16_t reply_length;
static unsigned int delayed_reply, wrong_bus, receive_calls, transmit_calls;
static unsigned int blocked_waits;
static unsigned int uart_error;
static HAL_StatusTypeDef tx_result, rx_result;

SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *storage)
{
  storage->mutex = 1U; storage->available = 1U; return storage;
}
SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *storage)
{
  storage->mutex = 0U; storage->available = 0U; return storage;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t sem)
{
  assert(!sem->available); sem->available = 1U; return pdTRUE;
}
BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t sem, BaseType_t *woken)
{
  assert(!sem->mutex); *woken = pdTRUE;
  sem->available = 1U; return pdTRUE;
}
static void deliver_reply(void)
{
  UART_HandleTypeDef *uart = active_uart;
  assert(uart != NULL && uart->buffer != NULL && reply_length <= uart->size);
  memcpy(uart->buffer, reply, reply_length);
  uart->RxXferCount = (uint16_t)(uart->size - reply_length);
  uart->ErrorCode = uart_error;
  if (uart->RxXferCount == 0U || uart->ErrorCode != HAL_UART_ERROR_NONE)
    Y42_RxEventFromISR(uart);
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, uint32_t timeout)
{
  if (sem->mutex) assert(sem->available && timeout == portMAX_DELAY);
  if (!sem->mutex && timeout != 0U) {
    assert(timeout == 20U || timeout == 40U);
    if (!sem->available) blocked_waits++;
    if (delayed_reply) { delayed_reply = 0U; deliver_reply(); }
  }
  if (!sem->available) return pdFALSE;
  sem->available = 0U; return pdTRUE;
}
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t subpriority)
{ (void)irq; assert(priority >= 5U && subpriority == 0U); }
void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data,
                                      uint16_t length)
{
  receive_calls++;
  if (rx_result != HAL_OK) return rx_result;
  assert(uart->buffer == NULL);
  uart->buffer = data; uart->size = length; uart->RxXferCount = length;
  uart->ErrorCode = HAL_UART_ERROR_NONE;
  active_uart = uart; return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                    uint16_t length, uint32_t timeout)
{
  transmit_calls++;
  assert(data != NULL && length > 0U && timeout == 100U);
  if (tx_result != HAL_OK) return tx_result;
  if (uart->buffer != NULL) {
    /* Verify that the receiver was armed before even the earliest reply. */
    assert(active_uart == uart);
    if (wrong_bus) Y42_RxEventFromISR(uart == &huart2 ? &huart3 : &huart2);
    else if (!delayed_reply) deliver_reply();
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{ uart->buffer = NULL; uart->RxXferCount = 0U; return HAL_OK; }

static void reset(void)
{
  assert(huart2.buffer == NULL && huart3.buffer == NULL);
  tx_result = rx_result = HAL_OK;
  delayed_reply = wrong_bus = receive_calls = transmit_calls = blocked_waits = 0U;
  uart_error = 0U;
  active_uart = NULL;
  reply[0] = 2U; reply[1] = 0xF3U; reply[2] = 0x02U; reply[3] = 0x6BU;
  reply_length = 4U;
  Y42_SetResponseEnabled(1U);
}
static HAL_StatusTypeDef enable(UART_HandleTypeDef *uart)
{ return Y42_SendEnableOn(uart, 2U, 1U, 0U); }

int main(void)
{
  uint8_t actual[16];
  HAL_StatusTypeDef status;
  Y42_Init();
  reset();
  assert(enable(&huart3) == HAL_OK && blocked_waits == 0U);
  assert(Y42_GetLastRx(actual, sizeof(actual), &status) == 4U);
  assert(status == HAL_OK && memcmp(reply, actual, 4U) == 0);
  puts("PASS: fast reply during TX is retained; receive is armed first");

  reset(); delayed_reply = 1U;
  assert(enable(&huart3) == HAL_OK && blocked_waits == 1U);
  puts("PASS: delayed reply wakes a blocked transaction");

  reset(); reply_length = 0U;
  assert(enable(&huart3) == HAL_TIMEOUT && huart3.buffer == NULL);
  reset(); reply_length = 2U;
  assert(enable(&huart3) == HAL_TIMEOUT && huart3.buffer == NULL);
  assert(Y42_GetLastRx(actual, sizeof(actual), &status) == 2U);
  assert(status == HAL_TIMEOUT && memcmp(reply, actual, 2U) == 0);
  reset(); assert(enable(&huart3) == HAL_OK);
  puts("PASS: missing/partial replies time out, RX is cancelled, retry succeeds");

  reset(); reply[1] = 0xF6U; assert(enable(&huart3) == HAL_ERROR);
  reset(); reply[0] = 3U; assert(enable(&huart3) == HAL_ERROR);
  reset(); reply[2] = 0xEEU; assert(enable(&huart3) == HAL_ERROR);
  reset(); reply[3] = 0U; assert(enable(&huart3) == HAL_ERROR);
  puts("PASS: wrong function/address/status/tail cannot acknowledge a command");

  reset(); uart_error = 1U; reply_length = 1U;
  assert(enable(&huart3) == HAL_ERROR && huart3.buffer == NULL);
  reset(); assert(enable(&huart3) == HAL_OK);
  puts("PASS: UART error wakes the waiter, cancels RX and permits retry");

  reset(); wrong_bus = 1U;
  assert(enable(&huart3) == HAL_TIMEOUT);
  reset(); delayed_reply = 1U;
  assert(enable(&huart2) == HAL_OK && blocked_waits == 1U);
  puts("PASS: UART buses have separate completion signals; stale signals drain");

  reset(); tx_result = HAL_BUSY;
  assert(enable(&huart3) == HAL_BUSY && huart3.buffer == NULL);
  reset(); rx_result = HAL_BUSY;
  assert(enable(&huart3) == HAL_BUSY && transmit_calls == 0U);
  reset(); assert(enable(&huart3) == HAL_OK);
  puts("PASS: HAL failures release bus ownership and allow the next request");

  reset(); Y42_SetResponseEnabled(0U);
  assert(enable(&huart3) == HAL_OK && receive_calls == 0U);
  assert(Y42_GetLastRx(actual, sizeof(actual), &status) == 0U && status == HAL_TIMEOUT);
  puts("PASS: explicit no-reply mode reports TX success without claiming an ACK");

  reset(); reply[0] = 1U; reply[1] = 0x3AU; reply[2] = 0x05U;
  assert(Y42_ReadStatus(actual, 40U) == HAL_OK && actual[0] == 0x05U);
  assert(huart2.buffer == NULL && huart3.buffer == NULL);
  puts("PASS: status queries use the same interrupt-driven receive path");
  return 0;
}
