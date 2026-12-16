/* USER CODE BEGIN Header */
/**
  * @file freertos.c
  * @brief Native FreeRTOS task and synchronization setup.
  */
/* USER CODE END Header */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "jc014.h"
#include "motor_control.h"
#include "servo.h"
#include "task_basis.h"
#include "usart.h"
#include "zdt_y42.h"
#include "app_priorities.h"
#include "wt61.h"
#include "vision_uart.h"

/* Holds more than two maximum-size QR frames during short scheduling delays. */
#define LUBANCAT_RX_QUEUE_LENGTH 256U
#define LUBANCAT_PAYLOAD_BUFFER_SIZE (JC014_QR_PAYLOAD_MAX_BYTES + 1U)

static TaskHandle_t keyTaskHandle;
static TaskHandle_t displayTaskHandle;
static TaskHandle_t wt61TaskHandle;
static QueueHandle_t wt61RxQueue;
static uint8_t wt61RxByte;
static volatile uint8_t wt61RxLost;
static volatile uint8_t wt61RxRetry;
static WT61_Parser_t wt61Parser;
static TaskHandle_t lubanCatRxTaskHandle;
static TaskHandle_t lubanCatDisplayTaskHandle;
static QueueHandle_t lubanCatRxQueue;
static QueueHandle_t lubanCatDisplayQueue;
static uint8_t lubanCatRxByte;
static volatile uint8_t lubanCatRxLost;
static volatile uint8_t lubanCatRxRetry;

typedef enum
{
  LUBANCAT_WAIT_HEADER_AA = 0U,
  LUBANCAT_WAIT_HEADER_55,
  LUBANCAT_IN_PAYLOAD
} LubanCatRxState_t;

static StaticTask_t idleTaskTcb;
static StackType_t idleTaskStack[configMINIMAL_STACK_SIZE];

static void StartWt61Task(void *argument);
static void StartLubanCatRxTask(void *argument);
static void StartLubanCatDisplayTask(void *argument);
static uint8_t IsValidUtf8(const uint8_t *text, uint16_t length);
static void AppendLubanCatPayloadByte(uint8_t byte, uint8_t *payload,
                                     uint16_t *length, uint8_t *overflowed);
static void PublishLubanCatPayload(uint8_t *payload, uint16_t *length,
                                   uint8_t *overflowed);

void MX_FREERTOS_Init(void)
{
  TaskBasis_Init();
  Motor_Init();
  configASSERT(Servo1_Init() == HAL_OK);
  /* Align the turntable's logical zero to the servo's calibrated midpoint. */
  configASSERT(Servo1_MoveToCenter() == HAL_OK);

  lubanCatRxQueue = xQueueCreate(LUBANCAT_RX_QUEUE_LENGTH, sizeof(uint8_t));
  lubanCatDisplayQueue = xQueueCreate(1U, LUBANCAT_PAYLOAD_BUFFER_SIZE);
  configASSERT(lubanCatRxQueue != NULL);
  configASSERT(lubanCatDisplayQueue != NULL);
  JC014_Init();
  Vision_Init(&huart1);
  wt61RxQueue = xQueueCreate(256U, sizeof(uint8_t));
  configASSERT(wt61RxQueue != NULL);

  configASSERT(xTaskCreate(StartKeyTask, "keys", 256U, NULL,
                           APP_PRIORITY_KEYS, &keyTaskHandle) == pdPASS);
  configASSERT(xTaskCreate(StartOledTask, "display", 512U, NULL,
                           APP_PRIORITY_DISPLAY, &displayTaskHandle) == pdPASS);
  configASSERT(xTaskCreate(StartWt61Task, "wt61_rx", 256U, NULL,
                           APP_PRIORITY_RX, &wt61TaskHandle) == pdPASS);
  configASSERT(xTaskCreate(StartLubanCatRxTask, "lubancat_rx", 256U, NULL,
                           APP_PRIORITY_RX,
                           &lubanCatRxTaskHandle) == pdPASS);
  configASSERT(xTaskCreate(StartLubanCatDisplayTask, "screen_value", 256U,
                           NULL, APP_PRIORITY_DISPLAY,
                           &lubanCatDisplayTaskHandle) == pdPASS);
}

void WT61_GetSample(WT61_Sample_t *sample)
{
  taskENTER_CRITICAL();
  *sample = wt61Parser.sample;
  taskEXIT_CRITICAL();
}

static void StartWt61Task(void *argument)
{
  uint8_t byte;
  uint8_t updated;
  uint8_t group;
  (void)argument;
  __HAL_UART_CLEAR_OREFLAG(&huart5);
  wt61RxRetry = (HAL_UART_Receive_IT(&huart5, &wt61RxByte, 1U) != HAL_OK);
  for (;;)
  {
    taskENTER_CRITICAL();
    if (wt61RxLost != 0U)
    {
      (void)xQueueReset(wt61RxQueue);
      wt61Parser.length = 0U;
      wt61Parser.sample.valid = 0U;
      wt61RxLost = 0U;
    }
    if (wt61RxRetry != 0U)
    {
      wt61RxRetry = (HAL_UART_Receive_IT(&huart5, &wt61RxByte, 1U) != HAL_OK);
    }
    taskEXIT_CRITICAL();
    if (xQueueReceive(wt61RxQueue, &byte, pdMS_TO_TICKS(20U)) == pdPASS)
    {
      taskENTER_CRITICAL();
      if (wt61RxLost == 0U)
      {
        updated = WT61_Feed(&wt61Parser, byte);
        for (group = 0U; group < 3U; group++)
        {
          if ((updated & (1U << group)) != 0U)
          {
            wt61Parser.sample.updated_ms[group] = HAL_GetTick();
          }
        }
      }
      taskEXIT_CRITICAL();
    }
  }
}

static uint8_t IsValidUtf8(const uint8_t *text, uint16_t length)
{
  uint16_t index = 0U;
  uint8_t first;
  uint8_t second;
  uint8_t continuation_count;
  uint8_t second_min;
  uint8_t second_max;

  while (index < length)
  {
    first = text[index];
    if (first <= 0x7FU)
    {
      if ((first == 0U) || (first < 0x20U) || (first == 0x7FU))
      {
        return 0U;
      }
      index++;
      continue;
    }

    second_min = 0x80U;
    second_max = 0xBFU;
    if ((first >= 0xC2U) && (first <= 0xDFU))
    {
      continuation_count = 1U;
    }
    else if ((first >= 0xE0U) && (first <= 0xEFU))
    {
      continuation_count = 2U;
      if (first == 0xE0U)
      {
        second_min = 0xA0U;
      }
      else if (first == 0xEDU)
      {
        second_max = 0x9FU;
      }
    }
    else if ((first >= 0xF0U) && (first <= 0xF4U))
    {
      continuation_count = 3U;
      if (first == 0xF0U)
      {
        second_min = 0x90U;
      }
      else if (first == 0xF4U)
      {
        second_max = 0x8FU;
      }
    }
    else
    {
      return 0U;
    }

    if ((uint16_t)(index + continuation_count) >= length)
    {
      return 0U;
    }
    second = text[index + 1U];
    if ((second < second_min) || (second > second_max))
    {
      return 0U;
    }

    for (uint8_t offset = 2U; offset <= continuation_count; offset++)
    {
      if ((uint16_t)(index + offset) >= length ||
          (text[index + offset] < 0x80U) ||
          (text[index + offset] > 0xBFU))
      {
        return 0U;
      }
    }

    index = (uint16_t)(index + continuation_count + 1U);
  }

  return 1U;
}

static void AppendLubanCatPayloadByte(uint8_t byte, uint8_t *payload,
                                     uint16_t *length, uint8_t *overflowed)
{
  if (*length < JC014_QR_PAYLOAD_MAX_BYTES)
  {
    payload[*length] = byte;
    (*length)++;
  }
  else
  {
    *overflowed = 1U;
  }
}

static void PublishLubanCatPayload(uint8_t *payload, uint16_t *length,
                                   uint8_t *overflowed)
{
  if ((*length > 0U) && (*overflowed == 0U) &&
      (IsValidUtf8(payload, *length) != 0U))
  {
    payload[*length] = '\0';
    (void)xQueueOverwrite(lubanCatDisplayQueue, payload);
    TaskBasis_PublishPayload((const char *)payload);
  }

  *length = 0U;
  *overflowed = 0U;
}

static void StartLubanCatRxTask(void *argument)
{
  uint8_t payload[LUBANCAT_PAYLOAD_BUFFER_SIZE];
  uint16_t payload_length = 0U;
  uint8_t overflowed = 0U;
  uint8_t character;
  uint8_t trailing_55 = 0U;
  LubanCatRxState_t state = LUBANCAT_WAIT_HEADER_AA;

  (void)argument;
  lubanCatRxRetry =
      (HAL_UART_Receive_IT(&huart1, &lubanCatRxByte, 1U) != HAL_OK);

  for (;;)
  {
    /* Never publish a frame assembled across a lost byte or UART error. */
    taskENTER_CRITICAL();
    if (lubanCatRxLost != 0U)
    {
      (void)xQueueReset(lubanCatRxQueue);
      lubanCatRxLost = 0U;
      state = LUBANCAT_WAIT_HEADER_AA;
      payload_length = 0U;
      overflowed = 0U;
      trailing_55 = 0U;
      Vision_OnRxError();
    }
    if (lubanCatRxRetry != 0U)
    {
      lubanCatRxRetry =
          (HAL_UART_Receive_IT(&huart1, &lubanCatRxByte, 1U) != HAL_OK);
    }
    taskEXIT_CRITICAL();
    if (xQueueReceive(lubanCatRxQueue, &character, pdMS_TO_TICKS(20U)) == pdPASS)
    {
      if (lubanCatRxLost != 0U) { continue; }
      /* A binary X/Y or float payload can contain AA 55. Do not reinterpret
       * those bytes as the start of a text QR message. */
      if ((state != LUBANCAT_IN_PAYLOAD) && Vision_OnRxByte(character))
      {
        state = LUBANCAT_WAIT_HEADER_AA;
        continue;
      }
      if (state == LUBANCAT_WAIT_HEADER_AA)
      {
        if (character == 0xAAU)
        {
          state = LUBANCAT_WAIT_HEADER_55;
        }
      }
      else if (state == LUBANCAT_WAIT_HEADER_55)
      {
        if (character == 0x55U)
        {
          state = LUBANCAT_IN_PAYLOAD;
          payload_length = 0U;
          overflowed = 0U;
          trailing_55 = 0U;
        }
        else if (character != 0xAAU)
        {
          state = LUBANCAT_WAIT_HEADER_AA;
        }
      }
      else if (trailing_55 != 0U)
      {
        if (character == 0xAAU)
        {
          PublishLubanCatPayload(payload, &payload_length, &overflowed);
          state = LUBANCAT_WAIT_HEADER_AA;
          trailing_55 = 0U;
        }
        else
        {
          AppendLubanCatPayloadByte(0x55U, payload,
                                    &payload_length, &overflowed);
          trailing_55 = (character == 0x55U) ? 1U : 0U;
          if (trailing_55 == 0U)
          {
            AppendLubanCatPayloadByte(character, payload,
                                      &payload_length, &overflowed);
          }
        }
      }
      else if (character == 0x55U)
      {
        trailing_55 = 1U;
      }
      else
      {
        AppendLubanCatPayloadByte(character, payload,
                                  &payload_length, &overflowed);
      }
    }
  }
}

static void StartLubanCatDisplayTask(void *argument)
{
  char payload[LUBANCAT_PAYLOAD_BUFFER_SIZE];

  (void)argument;
  /* This task owns UART4, including its startup white background. */
  vTaskDelay(pdMS_TO_TICKS(1000U));
  (void)JC014_ClearScreen();
  for (;;)
  {
    if (xQueueReceive(lubanCatDisplayQueue, payload, portMAX_DELAY) == pdPASS)
    {
      (void)JC014_ShowQrPayload(payload);
    }
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  BaseType_t higherPriorityTaskWoken = pdFALSE;

  if (huart->Instance == USART1)
  {
    uint8_t received = lubanCatRxByte;
    lubanCatRxRetry =
        (HAL_UART_Receive_IT(&huart1, &lubanCatRxByte, 1U) != HAL_OK);
    if (xQueueSendFromISR(lubanCatRxQueue, &received,
                          &higherPriorityTaskWoken) != pdPASS)
    {
      lubanCatRxLost = 1U;
    }
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
  }
  else if (huart->Instance == UART5)
  {
    uint8_t received = wt61RxByte;
    wt61RxRetry = (HAL_UART_Receive_IT(&huart5, &wt61RxByte, 1U) != HAL_OK);
    if (xQueueSendFromISR(wt61RxQueue, &received,
                          &higherPriorityTaskWoken) != pdPASS)
    {
      wt61RxLost = 1U;
    }
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
  }
  else
  {
    Y42_RxEventFromISR(huart);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == UART5)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    wt61RxLost = 1U;
    wt61RxRetry = (HAL_UART_Receive_IT(&huart5, &wt61RxByte, 1U) != HAL_OK);
  }
  else if (huart->Instance == USART1)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    lubanCatRxLost = 1U;
    lubanCatRxRetry =
        (HAL_UART_Receive_IT(&huart1, &lubanCatRxByte, 1U) != HAL_OK);
  }
  else
  {
    Y42_RxEventFromISR(huart);
  }
}

void vApplicationGetIdleTaskMemory(StaticTask_t **tcb,
                                   StackType_t **stack,
                                   uint32_t *stackSize)
{
  *tcb = &idleTaskTcb;
  *stack = idleTaskStack;
  *stackSize = configMINIMAL_STACK_SIZE;
}
