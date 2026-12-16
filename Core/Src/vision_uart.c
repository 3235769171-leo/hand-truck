#include "vision_uart.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <stddef.h>
#include <string.h>

#define VISION_TX_HEADER    0xAAU
#define VISION_TX_TAIL      0xBBU
#define VISION_RX_HEADER    0xCCU
#define VISION_RX_TAIL      0xDDU
#define VISION_TX_TIMEOUT   30U

static UART_HandleTypeDef *vision_huart;
static SemaphoreHandle_t vision_tx_mutex;
static StaticSemaphore_t vision_tx_mutex_storage;
static VisionParser_t vision_parser;

static uint8_t Vision_FrameLengthForCmd(uint8_t cmd)
{
  if (cmd == VISION_RX_MATERIAL_COLOR)
  {
    return 6U;
  }
  if (cmd == VISION_RX_TURNTABLE)
  {
    return 7U;
  }
  if ((cmd == VISION_RX_RING) || (cmd == VISION_RX_MATERIAL_ALIGN))
  {
    return 11U;
  }
  return 0U;
}

static void Vision_ResyncBuffer(VisionParser_t *parser)
{
  uint8_t i;

  for (i = 1U; i < parser->idx; i++)
  {
    if (parser->buf[i] == VISION_RX_HEADER)
    {
      uint8_t remaining = (uint8_t)(parser->idx - i);
      (void)memmove(parser->buf, &parser->buf[i], remaining);
      parser->idx = remaining;
      if (parser->idx >= 2U)
      {
        parser->need = Vision_FrameLengthForCmd(parser->buf[1]);
        if (parser->need == 0U)
        {
          /* Recursively skip if the byte after 0xCC isn't a valid command. */
          Vision_ResyncBuffer(parser);
        }
      }
      else
      {
        parser->need = 0U;
      }
      return;
    }
  }
  parser->idx = 0U;
  parser->need = 0U;
}

void Vision_ParserReset(VisionParser_t *parser)
{
  if (parser == NULL)
  {
    return;
  }
  parser->idx = 0U;
  parser->need = 0U;
}

uint8_t Vision_FeedByte(VisionParser_t *parser, uint8_t byte, uint32_t now_ms)
{
  uint8_t cmd;

  if (parser == NULL)
  {
    return 0U;
  }

  if (parser->idx == 0U)
  {
    if (byte == VISION_RX_HEADER)
    {
      parser->buf[0] = byte;
      parser->idx = 1U;
      parser->need = 0U;
    }
    return 0U;
  }

  if (parser->idx == 1U)
  {
    uint8_t expected = Vision_FrameLengthForCmd(byte);
    if (expected != 0U)
    {
      parser->buf[1] = byte;
      parser->idx = 2U;
      parser->need = expected;
    }
    else if (byte == VISION_RX_HEADER)
    {
      /* Keep consecutive 0xCC as a fresh frame header. */
      parser->buf[0] = VISION_RX_HEADER;
      parser->idx = 1U;
      parser->need = 0U;
    }
    else
    {
      parser->idx = 0U;
      parser->need = 0U;
    }
    return 0U;
  }

  if (parser->idx < VISION_FRAME_MAX_LEN)
  {
    parser->buf[parser->idx++] = byte;
  }
  if (parser->idx < parser->need)
  {
    return 0U;
  }

  if (parser->buf[parser->need - 1U] != VISION_RX_TAIL)
  {
    Vision_ResyncBuffer(parser);
    return 0U;
  }

  cmd = parser->buf[1];
  if (cmd == VISION_RX_MATERIAL_COLOR)
  {
    parser->data.mat_left = parser->buf[2];
    parser->data.mat_right = parser->buf[3];
    parser->data.mat_down = parser->buf[4];
    parser->data.mat_updated = 1U;
    parser->data.mat_updated_ms = now_ms;
  }
  else if (cmd == VISION_RX_TURNTABLE)
  {
    parser->data.turntable_x =
        (uint16_t)(parser->buf[2] | ((uint16_t)parser->buf[3] << 8));
    parser->data.turntable_y =
        (uint16_t)(parser->buf[4] | ((uint16_t)parser->buf[5] << 8));
    parser->data.turntable_yaw_deg = 999.0f;
    parser->data.turntable_updated = 1U;
    parser->data.turntable_updated_ms = now_ms;
  }
  else if (cmd == VISION_RX_MATERIAL_ALIGN)
  {
    float yaw = 0.0f;
    parser->data.turntable_x =
        (uint16_t)(parser->buf[2] | ((uint16_t)parser->buf[3] << 8));
    parser->data.turntable_y =
        (uint16_t)(parser->buf[4] | ((uint16_t)parser->buf[5] << 8));
    (void)memcpy(&yaw, &parser->buf[6], sizeof(yaw));
    parser->data.turntable_yaw_deg = yaw;
    parser->data.turntable_updated = 1U;
    parser->data.turntable_updated_ms = now_ms;
  }
  else if (cmd == VISION_RX_RING)
  {
    float yaw = 0.0f;
    parser->data.ring_x =
        (uint16_t)(parser->buf[2] | ((uint16_t)parser->buf[3] << 8));
    parser->data.ring_y =
        (uint16_t)(parser->buf[4] | ((uint16_t)parser->buf[5] << 8));
    (void)memcpy(&yaw, &parser->buf[6], sizeof(yaw));
    parser->data.ring_yaw_deg = yaw;
    parser->data.ring_updated = 1U;
    parser->data.ring_updated_ms = now_ms;
  }
  else
  {
    parser->idx = 0U;
    parser->need = 0U;
    return 0U;
  }

  parser->data.last_rx_cmd = cmd;
  parser->data.rx_frame_count++;
  parser->idx = 0U;
  parser->need = 0U;
  return cmd;
}

void Vision_Init(UART_HandleTypeDef *huart)
{
  vision_huart = huart;
  if (vision_tx_mutex == NULL)
  {
    vision_tx_mutex = xSemaphoreCreateMutexStatic(&vision_tx_mutex_storage);
  }
  (void)memset(&vision_parser, 0, sizeof(vision_parser));
}

uint8_t Vision_OnRxByte(uint8_t byte)
{
  uint32_t now = HAL_GetTick();
  uint8_t consumed;
  taskENTER_CRITICAL();
  consumed = Vision_FeedByte(&vision_parser, byte, now);
  consumed = ((consumed != 0U) || (vision_parser.idx != 0U)) ? 1U : 0U;
  taskEXIT_CRITICAL();
  return consumed;
}

void Vision_OnRxError(void)
{
  taskENTER_CRITICAL();
  Vision_ParserReset(&vision_parser);
  vision_parser.data.mat_updated = 0U;
  vision_parser.data.ring_updated = 0U;
  vision_parser.data.turntable_updated = 0U;
  vision_parser.data.rx_error_count++;
  taskEXIT_CRITICAL();
}

void Vision_GetData(VisionData_t *out)
{
  if (out == NULL)
  {
    return;
  }
  taskENTER_CRITICAL();
  *out = vision_parser.data;
  taskEXIT_CRITICAL();
}

void Vision_ClearUpdatedFlags(uint8_t cmd_mask)
{
  taskENTER_CRITICAL();
  if ((cmd_mask & (1U << VISION_RX_MATERIAL_COLOR)) != 0U)
  {
    vision_parser.data.mat_updated = 0U;
  }
  if ((cmd_mask & (1U << VISION_RX_RING)) != 0U)
  {
    vision_parser.data.ring_updated = 0U;
  }
  if ((cmd_mask & ((1U << VISION_RX_TURNTABLE) |
                   (1U << VISION_RX_MATERIAL_ALIGN))) != 0U)
  {
    vision_parser.data.turntable_updated = 0U;
  }
  taskEXIT_CRITICAL();
}

static HAL_StatusTypeDef Vision_TransmitLocked(const uint8_t *frame,
                                               uint16_t length)
{
  HAL_StatusTypeDef status;

  if ((vision_huart == NULL) || (frame == NULL) || (length == 0U))
  {
    return HAL_ERROR;
  }
  if (vision_tx_mutex != NULL)
  {
    if (xSemaphoreTake(vision_tx_mutex, portMAX_DELAY) != pdTRUE)
    {
      return HAL_ERROR;
    }
  }
  status = HAL_UART_Transmit(vision_huart, (uint8_t *)frame, length,
                             VISION_TX_TIMEOUT);
  if (vision_tx_mutex != NULL)
  {
    (void)xSemaphoreGive(vision_tx_mutex);
  }
  return status;
}

HAL_StatusTypeDef Vision_SendCmd(uint8_t cmd)
{
  uint8_t frame[3];
  HAL_StatusTypeDef status;

  frame[0] = VISION_TX_HEADER;
  frame[1] = cmd;
  frame[2] = VISION_TX_TAIL;
  status = Vision_TransmitLocked(frame, sizeof(frame));
  if (cmd == VISION_CMD_MATERIAL_COLOR || cmd == VISION_CMD_MATERIAL_ALIGN ||
      cmd == VISION_CMD_RING_EMPTY || cmd == VISION_CMD_RING_STACK ||
      cmd == VISION_CMD_IDLE)
  {
    /* No partial frame or ready bit may survive a detector change. */
    taskENTER_CRITICAL();
    Vision_ParserReset(&vision_parser);
    vision_parser.data.mat_updated = 0U;
    vision_parser.data.ring_updated = 0U;
    vision_parser.data.turntable_updated = 0U;
    taskEXIT_CRITICAL();
  }
  return status;
}

HAL_StatusTypeDef Vision_SendTaskCode(const char task15[VISION_TASK_CODE_LEN])
{
  uint8_t frame[18];

  if (task15 == NULL)
  {
    return HAL_ERROR;
  }
  frame[0] = VISION_TX_HEADER;
  frame[1] = VISION_CMD_TASK_CODE;
  (void)memcpy(&frame[2], task15, VISION_TASK_CODE_LEN);
  frame[17] = VISION_TX_TAIL;
  return Vision_TransmitLocked(frame, sizeof(frame));
}
