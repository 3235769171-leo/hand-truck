#ifndef __VISION_UART_H
#define __VISION_UART_H

#include "main.h"
#include <stdint.h>

/* STM32 -> LubanCat (/dev/ttyS9, 115200 8N1) command codes. */
#define VISION_CMD_IDLE            0x01U
#define VISION_CMD_MATERIAL_COLOR  0x02U
#define VISION_CMD_RING_EMPTY      0x03U
#define VISION_CMD_RING_STACK      0x04U
#define VISION_CMD_TURNTABLE       0x05U
#define VISION_CMD_TASK_CODE       0x06U
#define VISION_CMD_MATERIAL_ALIGN  0x07U
#define VISION_CMD_REPORT_CONT     0x14U
#define VISION_CMD_REPORT_ONCE     0x15U

/* LubanCat -> STM32 reply function codes (0xCC <cmd> ... 0xDD). */
#define VISION_RX_MATERIAL_COLOR   0x02U /* 6 bytes:  CC 02 L R D DD */
#define VISION_RX_RING             0x03U /* 11 bytes: CC 03 X(2) Y(2) ANG(4) DD */
#define VISION_RX_TURNTABLE        0x05U /* 7 bytes:  CC 05 X(2) Y(2) DD */
#define VISION_RX_MATERIAL_ALIGN   0x07U /* 11 bytes: CC 07 X(2) Y(2) ANG(4) DD */

/* Material color IDs (0x02 frame). */
#define VISION_COLOR_EMPTY         0U
#define VISION_COLOR_RED           1U
#define VISION_COLOR_YELLOW        2U
#define VISION_COLOR_BLUE          3U
#define VISION_COLOR_GREEN         4U
#define VISION_COLOR_BLACK         5U
#define VISION_COLOR_LIGHT_BLUE    6U

#define VISION_TASK_CODE_LEN       15U
#define VISION_FRAME_MAX_LEN       18U
#define VISION_ROUTE_CMD           0x31U
#define VISION_ROUTE_MAX           96U

typedef struct {
  uint16_t x_mm, y_mm; /* ROS field coordinates, origin at bottom left. */
  uint16_t dock;        /* 0 for a via point, 1..8 for ordered leg ends. */
} VisionRoutePoint_t;

typedef enum { ROUTE_OFF, ROUTE_WAIT, ROUTE_READY, ROUTE_INVALID } VisionRouteState_t;
HAL_StatusTypeDef Vision_RequestRoute(uint8_t zone);
VisionRouteState_t Vision_RouteState(void);
/* A complete route is immutable until cancelled or superseded by a new request. */
const VisionRoutePoint_t *Vision_GetRoute(uint8_t *count);
void Vision_CancelRoute(void);

typedef struct
{
  uint8_t mat_left;
  uint8_t mat_right;
  uint8_t mat_down;
  uint8_t mat_updated;
  uint32_t mat_updated_ms;

  uint16_t turntable_x;
  uint16_t turntable_y;
  float turntable_yaw_deg;
  uint8_t turntable_updated;
  uint32_t turntable_updated_ms;

  uint16_t ring_x;
  uint16_t ring_y;
  float ring_yaw_deg;
  uint8_t ring_updated;
  uint32_t ring_updated_ms;

  uint8_t last_rx_cmd;
  uint32_t rx_frame_count;
  uint32_t rx_error_count;
} VisionData_t;

typedef struct
{
  uint8_t buf[VISION_FRAME_MAX_LEN];
  uint8_t idx;
  uint8_t need;
  VisionData_t data;
} VisionParser_t;

/* Pure byte-stream parser (no HAL/RTOS dependency; unit-testable on host). */
void Vision_ParserReset(VisionParser_t *parser);
/* Returns 0x02/0x03/0x05 when a complete valid frame is parsed, else 0. */
uint8_t Vision_FeedByte(VisionParser_t *parser, uint8_t byte, uint32_t now_ms);

/* STM32 FreeRTOS / HAL interface on USART1. */
void Vision_Init(UART_HandleTypeDef *huart);
/* Returns 1 for bytes consumed by a binary frame (including AA 55 in floats). */
uint8_t Vision_OnRxByte(uint8_t byte);
void Vision_OnRxError(void);
void Vision_GetData(VisionData_t *out);
void Vision_ClearUpdatedFlags(uint8_t cmd_mask);

HAL_StatusTypeDef Vision_SendCmd(uint8_t cmd);
HAL_StatusTypeDef Vision_SendTaskCode(const char task15[VISION_TASK_CODE_LEN]);

#endif /* __VISION_UART_H */
