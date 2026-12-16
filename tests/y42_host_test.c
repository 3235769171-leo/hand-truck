#include "zdt_y42.h"
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart2, huart3;
static UART_HandleTypeDef *active_uart;
static uint8_t reply[16];
static uint16_t reply_length;
static uint8_t tail_reply[8];
static uint16_t tail_reply_length;
static uint8_t last_tx[16];
static uint16_t last_tx_length;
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
    assert(timeout == 20U || timeout == 40U || timeout == 50U || timeout == 100U);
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
  active_uart = uart;
  if (tail_reply_length != 0U && receive_calls > 1U) {
    uint16_t copy = (tail_reply_length <= length) ? tail_reply_length : length;
    memcpy(uart->buffer, tail_reply, copy);
    uart->RxXferCount = (uint16_t)(length - copy);
    tail_reply_length = 0U;
    if (uart->RxXferCount == 0U) Y42_RxEventFromISR(uart);
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                    uint16_t length, uint32_t timeout)
{
  transmit_calls++;
  assert(data != NULL && length > 0U && timeout == 100U);
  last_tx_length = (length <= sizeof(last_tx)) ? length : (uint16_t)sizeof(last_tx);
  memcpy(last_tx, data, last_tx_length);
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
  tail_reply_length = 0U;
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

  reset();
  reply[0] = 4U; reply[1] = 0xD5U; reply[2] = 0x02U; reply[3] = 0x6BU;
  assert(Y42_SendSetFirmwareTypeOn(&huart3, 4U, 1U, 1U) == HAL_OK);
  {
    const uint8_t expected[6] = {0x04U, 0xD5U, 0x69U, 0x01U, 0x01U, 0x6BU};
    assert(last_tx_length == 6U && memcmp(last_tx, expected, 6U) == 0);
  }
  assert(Y42_SendSetFirmwareTypeOn(&huart3, 4U, 1U, 3U) == HAL_ERROR);
  puts("PASS: 0xD5 0x69 firmware switch sends exact 6-byte frame and validates mode");

  reset();
  reply[0] = 0x00U; reply[1] = 2U; reply[2] = 0xF3U; reply[3] = 0x02U;
  tail_reply[0] = 0x6BU; tail_reply_length = 1U;
  assert(enable(&huart3) == HAL_OK && receive_calls == 2U);
  assert(Y42_GetLastRx(actual, sizeof(actual), &status) == 4U);
  assert(status == HAL_OK && actual[0] == 2U && actual[1] == 0xF3U &&
         actual[2] == 0x02U && actual[3] == 0x6BU);
  puts("PASS: leading bus-glitch byte resynchronizes cleanly and pulls missing tail");
  return 0;
}
