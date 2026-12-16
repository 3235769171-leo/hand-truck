#include "vision_uart.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t last_tx[32];
static uint16_t last_tx_len;
static uint32_t fake_tick;

uint32_t HAL_GetTick(void) { return fake_tick; }

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *data,
                                    uint16_t size, uint32_t timeout)
{
  (void)huart;
  assert(data != NULL && size > 0U && size <= sizeof(last_tx) && timeout == 30U);
  memcpy(last_tx, data, size);
  last_tx_len = size;
  return HAL_OK;
}

static void FeedFrame(VisionParser_t *p, const uint8_t *bytes, size_t len,
                      uint32_t tick, uint8_t expect_cmd)
{
  uint8_t got = 0U;
  for (size_t i = 0U; i < len; i++)
  {
    got = Vision_FeedByte(p, bytes[i], tick);
    if (i + 1U < len) { assert(got == 0U); }
  }
  assert(got == expect_cmd);
}

int main(void)
{
  UART_HandleTypeDef huart1 = {0};
  VisionParser_t p;
  VisionData_t snap;
  memset(&p, 0, sizeof(p));

  /* 1. PDF Section 4.1 example: CC 02 01 00 03 DD (L=1 red, R=0 empty, D=3 blue). */
  const uint8_t mat_frame[] = {0xCCU, 0x02U, 0x01U, 0x00U, 0x03U, 0xDDU};
  FeedFrame(&p, mat_frame, sizeof(mat_frame), 100U, VISION_RX_MATERIAL_COLOR);
  assert(p.data.mat_left == 1U && p.data.mat_right == 0U && p.data.mat_down == 3U);
  assert(p.data.mat_updated == 1U && p.data.mat_updated_ms == 100U);

  /* 2. PDF Section 4.2 example: (320, 240) -> CC 05 40 01 F0 00 DD. */
  const uint8_t tt_frame[] = {0xCCU, 0x05U, 0x40U, 0x01U, 0xF0U, 0x00U, 0xDDU};
  FeedFrame(&p, tt_frame, sizeof(tt_frame), 200U, VISION_RX_TURNTABLE);
  assert(p.data.turntable_x == 320U && p.data.turntable_y == 240U);
  assert(fabsf(p.data.turntable_yaw_deg - 999.0f) < 1e-4f);

  /* 2b. Extended 11-byte material-align frame with border line angle:
   *     (642, 358), +2.50 deg -> CC 07 82 02 66 01 00 00 20 40 DD. */
  const uint8_t mat_align_frame[] = {
    0xCCU, 0x07U, 0x82U, 0x02U, 0x66U, 0x01U, 0x00U, 0x00U, 0x20U, 0x40U, 0xDDU
  };
  FeedFrame(&p, mat_align_frame, sizeof(mat_align_frame), 250U, VISION_RX_MATERIAL_ALIGN);
  assert(p.data.turntable_x == 642U && p.data.turntable_y == 358U);
  assert(fabsf(p.data.turntable_yaw_deg - 2.50f) < 1e-5f);
  assert(p.data.turntable_updated == 1U && p.data.turntable_updated_ms == 250U);

  /* 3. PDF Section 4.3 example: (633, 321), -1.25 deg -> CC 03 79 02 41 01 00 00 A0 BF DD. */
  const uint8_t ring_frame[] = {
    0xCCU, 0x03U, 0x79U, 0x02U, 0x41U, 0x01U, 0x00U, 0x00U, 0xA0U, 0xBFU, 0xDDU
  };
  FeedFrame(&p, ring_frame, sizeof(ring_frame), 300U, VISION_RX_RING);
  assert(p.data.ring_x == 633U && p.data.ring_y == 321U);
  assert(fabsf(p.data.ring_yaw_deg - (-1.25f)) < 1e-5f);

  /* 4. Consecutive 0xCC header and corrupt frame resync. */
  assert(Vision_FeedByte(&p, 0xCCU, 400U) == 0U);
  FeedFrame(&p, mat_frame, sizeof(mat_frame), 400U, VISION_RX_MATERIAL_COLOR);

  const uint8_t corrupt_then_tt[] = {
    0xCCU, 0x02U, 0x99U, 0xCCU, 0x05U, 0x40U, 0x01U, 0xF0U, 0x00U, 0xDDU
  };
  FeedFrame(&p, corrupt_then_tt, sizeof(corrupt_then_tt), 500U, VISION_RX_TURNTABLE);
  assert(p.data.turntable_x == 320U && p.data.turntable_y == 240U);

  /* 5. TX frames match PDF Section 3.1 and 3.2 byte-for-byte. */
  Vision_Init(&huart1);
  assert(Vision_SendCmd(VISION_CMD_REPORT_ONCE) == HAL_OK);
  assert(last_tx_len == 3U && last_tx[0] == 0xAAU &&
         last_tx[1] == 0x15U && last_tx[2] == 0xBBU);

  const uint8_t expect_task[] = {
    0xAAU, 0x06U, 0x31U, 0x35U, 0x36U, 0x2BU, 0x31U, 0x32U, 0x33U,
    0x2BU, 0x36U, 0x35U, 0x31U, 0x2BU, 0x32U, 0x31U, 0x33U, 0xBBU
  };
  assert(Vision_SendTaskCode("156+123+651+213") == HAL_OK);
  assert(last_tx_len == 18U && memcmp(last_tx, expect_task, 18U) == 0);

  /* 6. Thread-safe snapshot via Vision_OnRxByte / Vision_GetData. */
  fake_tick = 777U;
  for (size_t i = 0U; i < sizeof(ring_frame); i++)
  {
    Vision_OnRxByte(ring_frame[i]);
  }
  Vision_GetData(&snap);
  assert(snap.ring_updated == 1U && snap.ring_x == 633U && snap.ring_y == 321U);
  assert(fabsf(snap.ring_yaw_deg - (-1.25f)) < 1e-5f);
  assert(snap.ring_updated_ms == 777U);

  /* 7. A new pickup must ignore a prior result and any prior partial frame. */
  for (size_t i = 0; i < sizeof(mat_frame); i++) { Vision_OnRxByte(mat_frame[i]); }
  for (size_t i = 0; i < 3; i++) { Vision_OnRxByte(mat_frame[i]); }
  assert(Vision_SendCmd(VISION_CMD_MATERIAL_COLOR) == HAL_OK);
  assert(last_tx_len == 3U && last_tx[0] == 0xAAU && last_tx[1] == 0x02U &&
         last_tx[2] == 0xBBU);
  for (size_t i = 3; i < sizeof(mat_frame); i++) { Vision_OnRxByte(mat_frame[i]); }
  Vision_GetData(&snap);
  assert(snap.mat_updated == 0U);
  for (size_t i = 0; i < sizeof(mat_frame); i++) { Vision_OnRxByte(mat_frame[i]); }
  Vision_GetData(&snap);
  assert(snap.mat_updated == 1U && snap.mat_down == 3U);
  /* Switching mode or a receive fault must invalidate all frame types. */
  for (size_t i=0; i<sizeof(tt_frame); ++i) { Vision_OnRxByte(tt_frame[i]); }
  for (size_t i=0; i<sizeof(ring_frame); ++i) { Vision_OnRxByte(ring_frame[i]); }
  Vision_OnRxError();
  Vision_GetData(&snap);
  assert(!snap.mat_updated && !snap.ring_updated && !snap.turntable_updated && snap.rx_error_count == 1U);
  for (size_t i=0; i<4; ++i) { Vision_OnRxByte(ring_frame[i]); }
  assert(Vision_SendCmd(VISION_CMD_RING_EMPTY)==HAL_OK);
  for (size_t i=4; i<sizeof(ring_frame); ++i) { Vision_OnRxByte(ring_frame[i]); }
  Vision_GetData(&snap);
  assert(!snap.ring_updated);
  /* AA 55 inside an angle belongs to the binary frame, never to QR text. */
  const uint8_t mixed[] = {0xcc,3,128,2,104,1,0xaa,0x55,0,0x3f,0xdd};
  for (size_t i=0; i<sizeof(mixed); ++i) { assert(Vision_OnRxByte(mixed[i])); }
  Vision_GetData(&snap);
  assert(snap.ring_updated && snap.ring_yaw_deg > 0.5f && snap.ring_yaw_deg < 0.51f);
  const uint8_t mixed_mat[] = {0xcc,7,128,2,104,1,0xaa,0x55,0,0x3f,0xdd};
  for (size_t i=0; i<sizeof(mixed_mat); ++i) { assert(Vision_OnRxByte(mixed_mat[i])); }
  Vision_GetData(&snap);
  assert(snap.turntable_updated && snap.turntable_yaw_deg > 0.5f && snap.turntable_yaw_deg < 0.51f);
  assert(!Vision_OnRxByte(0xaa) && !Vision_OnRxByte(0x55));
  puts("Vision UART: fresh material requests, RX resync, 0xAA TX and 18B task code passed");
  return 0;
}
