"""Run the dual-task K1 mechanism cycle + K2/K3 IMU chassis closed-loop + K4 estop tests."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from run_vision_uart_tests import stubs

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc")
if not compiler:
    raise SystemExit("GCC is required")
source = (root / "Core/Src/task_basis.c").read_text(encoding="utf-8")
constants = source[
    source.index("#define KEY_SCAN_PERIOD_MS") : source.index(
        "QueueHandle_t g_key_event_queue"
    )
]
key_task = source[source.index("void StartKeyTask(void *argument)"):]
mech_state = source[source.index("static MatchCalibration_t match_cal"):source.index("static TaskHandle_t chassis_task_handle;")]
start = source.index("static void ReportMechResult(")
tasks = source[start : source.index("static void DrawWt61Data", start)]

harness_code = (
    r'''
#include "chassis_kinematics.h"
#include "chassis_control.h"
#include "mech_control.h"
#include "vision_uart.h"
#include "match_flow.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
typedef enum { MOTOR_ID_1=1, MOTOR_ID_2, MOTOR_ID_3, MOTOR_ID_4, MOTOR_ID_5, MOTOR_ID_6, MOTOR_ID_7 } MotorId_t;
typedef void *TaskHandle_t;
#define pdTRUE 1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) (ms)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
'''
    + constants
    + r'''
'''
    + mech_state
    + r'''
typedef unsigned TickType_t;
typedef struct { unsigned key, pressed, reserved, count; } KeyEvent_t;
static unsigned scan, mask, held, scan_limit;
static jmp_buf key_done;
static uint8_t KeyIsPressed(unsigned i) {
  return (scan >= 6 && scan < held + 6 && (mask & (1U<<i))) ? 1U : 0U;
}
#define g_key_event_queue 1
static int xQueueSend(int q, KeyEvent_t *e, int t) { (void)q; (void)e; (void)t; return 1; }
static TickType_t xTaskGetTickCount(void) { return scan * 10; }
static void vTaskDelayUntil(TickType_t *last, TickType_t dt) {
  *last += dt; if (++scan == scan_limit) longjmp(key_done,1);
}
void StartKeyTask(void *);
static void KeyPress(unsigned keys, unsigned ticks) {
  scan = 0; mask = keys; held = ticks; scan_limit = held + 14;
  if (setjmp(key_done)==0) StartKeyTask(NULL);
}
static unsigned teaches;
static float expected_height = 11.57f;

static TaskHandle_t chassis_task_handle = (void *)2;
static ChassisController_t g_chassis;
static volatile uint8_t chassis_busy;
static volatile uint8_t chassis_owns_arm;
static volatile uint8_t chassis_start_pending;
static volatile uint8_t chassis_stop_requested;
static volatile uint8_t chassis_estop_pending;
static uint8_t chassis_preset_index;
static uint8_t chassis_active_preset;
static char chassis_status_line[24];

static jmp_buf finished;
static unsigned top_waits, servo_polls, chassis_stops, mech_estops, zeroes, pan_saves;
static unsigned linear_moves, yaw_turns, heading_captures;
static unsigned map_zone, map_leg, map_stations, map_stop_at_pause;
static int map_x, map_y;
static unsigned map_stop_on_turn_leg;
static unsigned drive_enables, align_twists, align_cmd_03, align_cmd_07, align_cmd_14, align_cmd_01;
static unsigned align_step;
static uint8_t align_mode;
static uint8_t ring_align_mode;
static unsigned ring_align_step;
static ChassisTwist_t last_align_twist;
static uint8_t last_align_accel;
static int claw_open;
static uint8_t full_flow_mode;
static unsigned full_flow_02_count;
static unsigned full_flow_turns;
static float full_flow_drive_dx;
static float full_flow_drive_yaw;
static float full_flow_yaws[2];
static unsigned full_flow_pan45;
static unsigned full_flow_pan0;
static float full_flow_last_lift_down;
static float full_flow_last_lift_up;
static char mech_trace[64];
static unsigned trace_len;
static UART_HandleTypeDef uart;
static uint32_t now_ms;
static unsigned queries, pending_reply;
enum Scenario { NO_REPLY, DOWN_ONLY, EMPTY_THEN_BLUE, INVALID, TX_FAIL, CANCEL, RED_TWICE, STALE, OPEN_TIMEOUT, CANCEL_OPEN };
static enum Scenario scenario;
static void RequestGlobalEstop(void);
static void RequestRunOrStopChassis(void);
uint32_t HAL_GetTick(void) { return now_ms; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u, uint8_t *p, uint16_t n, uint32_t timeout)
{
  assert(!map_zone); /* No vision commands, even IDLE, during a map trial. */
  assert(u == &uart && timeout > 0 && n == 3 && p[0] == 0xAA && p[2] == 0xBB);
  if (p[1] == 0x01) { pending_reply = 0; align_cmd_01++; return HAL_OK; }
  if (p[1] == 0x03) { assert(claw_open == 1 && servo_polls == 0); align_cmd_03++; return HAL_OK; }
  if (p[1] == 0x07) { assert(claw_open == 1 && servo_polls == 0); align_cmd_07++; return HAL_OK; }
  if (p[1] == 0x14) { align_cmd_14++; return HAL_OK; }
  if (full_flow_mode != 0U) {
    assert(p[1] == 0x02 && claw_open == 1 && servo_polls == 0);
    full_flow_02_count++;
    pending_reply = 1;
    return HAL_OK;
  }
  assert(p[1] == 0x02 && strcmp(mech_trace, "O") == 0);
  assert(claw_open == 1 && servo_polls == 0 && !g_mech.abort_requested);
  assert(++queries <= 2);
  if (scenario == TX_FAIL) { return HAL_ERROR; }
  pending_reply = 1;
  return HAL_OK;
}
static void FeedCenter(uint16_t x, uint16_t y)
{
  const uint8_t frame[] = {
    0xCC, 5, (uint8_t)(x & 0xFFU), (uint8_t)(x >> 8),
    (uint8_t)(y & 0xFFU), (uint8_t)(y >> 8), 0xDD
  };
  for (unsigned i=0; i<sizeof(frame); ++i) { Vision_OnRxByte(frame[i]); }
}
static void FeedRing(uint16_t x, uint16_t y, float ang_deg)
{
  uint8_t ab[4];
  memcpy(ab, &ang_deg, 4);
  const uint8_t frame[] = {
    0xCC, 3, (uint8_t)(x & 0xFFU), (uint8_t)(x >> 8),
    (uint8_t)(y & 0xFFU), (uint8_t)(y >> 8),
    ab[0], ab[1], ab[2], ab[3], 0xDD
  };
  for (unsigned i=0; i<sizeof(frame); ++i) { Vision_OnRxByte(frame[i]); }
}
static void FeedSlots(uint8_t left, uint8_t down)
{
  const uint8_t frame[] = {0xCC, 2, left, 0, down, 0xDD};
  for (unsigned i=0; i<sizeof(frame); ++i) { Vision_OnRxByte(frame[i]); }
}

static void Push(char c) { assert(trace_len < 63U); mech_trace[trace_len++] = c; mech_trace[trace_len] = '\0'; }
static int xTaskNotifyGive(TaskHandle_t h) { assert(h != NULL); return pdTRUE; }
static unsigned ulTaskNotifyTake(unsigned clear, uint32_t timeout)
{
  assert(clear == pdTRUE);
  if (timeout == portMAX_DELAY) {
    if (top_waits++ != 0U) { longjmp(finished, 1); }
  } else if (map_zone) {
    if (timeout == MAP_STATION_PAUSE_MS) {
      static const char *const stations[] = {"QR","RAW","ROUGH","STORE","RAW","ROUGH","STORE"};
      static const int x[] = {2100,1200,1200,350,1200,1200,350};
      static const int y[] = {1200,380,2050,1200,380,2050,1200};
      assert(map_stations < 7U && strstr(chassis_status_line, stations[map_stations]));
      assert(map_x == x[map_stations] && map_y == y[map_stations]);
      /* Absolute directions in the drawing, measured CCW from map-down.
       * A right-facing gripper points UP at raw, DOWN at rough, LEFT at store. */
      const float start = map_zone == 1U ? 0.0f : 180.0f;
      const float heading[] = {start, -90, 90, 0, -90, 90, 0};
      assert(fabsf(Chassis_WrapDeg180(start + g_chassis.last_yaw_rel_deg -
                                      heading[map_stations])) < 0.01f);
      map_stations++;
      if (map_stop_at_pause) { KeyPress(map_stop_at_pause, 10); }
    } else {
      assert(timeout == CHASSIS_SQR_PAUSE_MS);
    }
  } else if (align_mode != 0U && align_cmd_03 == 0U) {
    now_ms += timeout;
    align_step++;
    if (align_step == 1U) {
      /* Target right & below center -> err_x=-80, err_y=-80 -> vx>0, vy<0. */
      FeedCenter(720U, 440U);
    } else if (align_step == 2U) {
      /* Target left & above center -> err_x=+80, err_y=+80 -> vx<0, vy>0. */
      assert(last_align_twist.vx_mps > 0.0f && last_align_twist.vy_mps < 0.0f);
      assert(last_align_accel == MAT_ALIGN_ACCEL);
      FeedCenter(560U, 280U);
    } else if (align_step == 3U) {
      assert(last_align_twist.vx_mps < 0.0f && last_align_twist.vy_mps > 0.0f);
      /* Simulate stale gap (> 350 ms) to verify brake protection. */
      now_ms += 400U;
    } else if (align_step >= 4U) {
      if (align_step == 4U) {
        assert(last_align_twist.vx_mps == 0.0f && last_align_twist.vy_mps == 0.0f);
        assert(last_align_accel == MAT_ALIGN_BRAKE_ACCEL);
      }
      /* Inside +-8 px deadzone -> settles after 4 frames. */
      FeedCenter(642U, 358U);
    }
  } else if (ring_align_mode != 0U) {
    now_ms += timeout;
    ring_align_step++;
    if (ring_align_step == 1U) {
      /* Positive image line angle (+5 deg, down-right) requires CW turn (wz < 0). */
      FeedRing(10720U, 440U, 5.0f);
    } else if (ring_align_step == 2U) {
      assert(last_align_twist.wz_radps < 0.0f &&
             last_align_twist.vx_mps == 0.0f &&
             last_align_twist.vy_mps == 0.0f);
      FeedRing(10720U, 440U, 0.2f);
    } else if (ring_align_step <= 4U) {
      FeedRing(10720U, 440U, 0.2f);
    } else if (ring_align_step == 5U) {
      /* Stage 2 blue coarse (720, 440) -> err_x=-80, err_y=-80 -> vx>0, vy<0. */
      FeedRing(10720U, 440U, 0.1f);
    } else if (ring_align_step == 6U) {
      assert(last_align_twist.vx_mps > 0.0f && last_align_twist.vy_mps < 0.0f &&
             last_align_twist.wz_radps == 0.0f);
      /* Blue centered settles over 10 frames unless red refined center arrives first. */
      FeedRing(10640U, 360U, 0.1f);
    } else if (ring_align_step == 7U) {
      assert(strcmp(chassis_status_line, "S2: COARSE OK...") == 0);
      FeedRing(642U, 358U, 0.1f);
    } else {
      FeedRing(642U, 358U, 0.1f);
    }
  }
  return 1U;
}
static void vTaskDelay(uint32_t ticks)
{
  now_ms += ticks;
  if (pending_reply) {
    pending_reply = 0;
    if (full_flow_mode != 0U) {
      FeedSlots(0, (full_flow_02_count == 4U) ? 1 : 3);
    } else {
      assert(strcmp(mech_trace, "O") == 0 && claw_open == 1);
      RequestRunOrStopChassis();
      assert(!chassis_busy);
      switch (scenario) {
        case DOWN_ONLY: FeedSlots(0, 3); break;
        case EMPTY_THEN_BLUE: FeedSlots(4, queries == 1 ? 0 : 3); break;
        case RED_TWICE: FeedSlots(4, 1); FeedSlots(4, 1); break;
        case STALE: FeedSlots(4, 1); now_ms += 1000; break;
        case INVALID: FeedSlots(7, 1); break;
        case CANCEL: FeedSlots(4, 1); RequestGlobalEstop(); break;
        default: break;
      }
    }
  }
  if (servo_polls > 0U && scenario == CANCEL_OPEN) { RequestGlobalEstop(); }
  if (servo_polls > 0U && scenario != OPEN_TIMEOUT) { servo_polls--; }
}
static void SetMechStatus(const char *t) { snprintf(mech_status_line, 24, "%s", t); }
static void SetChassisStatus(const char *t) { snprintf(chassis_status_line, 24, "%s", t); }

void Servo1_RequestHold(void) { servo_polls=0U; }
uint8_t Servo1_LastMoveOK(void) { return 1U; }
uint8_t Servo1_IsBusy(void) { return servo_polls > 0U ? 1U : 0U; }
void Servo1_RequestCenter0(void) { claw_open = 2; servo_polls = 1U; Push('Z'); }
void Servo1_RequestLeft40(void) { claw_open = 3; servo_polls = 1U; Push('D'); }
void Servo1_RequestLeft90(void) { claw_open = 1; servo_polls = 1U; Push('O'); }
void Servo1_RequestRight12(void) { claw_open = 0; servo_polls = 1U; Push('C'); }

void Mech_Init(MechController_t *c) { memset(c, 0, sizeof(*c)); c->current.lift_mm = 90.0f; }
void Mech_RequestAbort(MechController_t *c) { c->abort_requested = 1U; }
MechStatus_t Mech_EmergencyStop(MechController_t *c) { c->homed = 0U; mech_estops++; return MECH_OK; }
MechStatus_t Mech_SavePanZeroOrigin(MechController_t *c)
{ pan_saves++; c->homed = 1U; c->current = (MechPose_t){0.0f, 90.0f, 0.0f}; return MECH_OK; }
MechStatus_t Mech_HomePanAndZeroAll(MechController_t *c, uint32_t ms)
{ assert(ms == 5000U); zeroes++; c->abort_requested = 0U; c->homed = 1U; c->current = (MechPose_t){0.0f, 90.0f, 0.0f}; return MECH_OK; }
MechStatus_t Mech_RoughVertical(MechController_t *c, float target, float measured)
{
  (void)c; (void)target; (void)measured; assert(0); return MECH_ERR_ABORTED;
}
MechStatus_t Mech_JogLiftDown(MechController_t *c,const volatile uint8_t *stop,float *drop,MechDropReport_t report)
{
  (void)c; (void)stop; (void)drop; (void)report; assert(0); return MECH_ERR_ABORTED;
}
HAL_StatusTypeDef Motor_UART_ProbeAddress(MotorId_t bus_motor, uint8_t address,
                                          uint8_t *status_flags, uint32_t timeout)
{
  (void)bus_motor; (void)address; (void)status_flags; (void)timeout;
  return HAL_TIMEOUT;
}
HAL_StatusTypeDef Motor_UART_SetFirmwareType(MotorId_t motor, uint8_t store,
                                             uint8_t fw_type)
{
  (void)motor; (void)store; (void)fw_type;
  return HAL_OK;
}
HAL_StatusTypeDef Motor_UART_SetSpeed(MotorId_t motor, uint8_t direction,
                                      uint16_t speed_rpm, uint8_t acceleration,
                                      uint8_t sync)
{
  (void)motor; (void)direction; (void)speed_rpm; (void)acceleration; (void)sync;
  return HAL_OK;
}
uint8_t Motor_UART_GetLastRx(uint8_t *buffer, uint8_t capacity,
                             HAL_StatusTypeDef *status)
{
  (void)buffer; (void)capacity;
  if (status) *status = HAL_TIMEOUT;
  return 0U;
}
MechStatus_t Mech_TeachLiftDrop(MechController_t *c, const volatile uint8_t *stop, float *drop)
{
  assert(c->homed && !*stop && trace_len == 0 && mech_busy);
  teaches++;
  RequestRunOrStopChassis();
  assert(!chassis_busy);
  KeyPress(1U, 10);
  assert(*stop && !c->abort_requested);
  assert(c->current.lift_mm == 90.0f);
  *drop = 55.5f;
  c->current.lift_mm = 26.5f;
  return MECH_OK;
}
MechStatus_t Mech_MoveToSafe(MechController_t *c, const MechPose_t *t, uint32_t ms)
{
  assert(c->homed == 1U && ms == 8000U);
  if (full_flow_mode != 0U) {
    if (fabsf(t->pan_deg - c->current.pan_deg) > 0.1f) {
      assert(c->current.lift_mm >= 75.0f && t->lift_mm >= 75.0f);
      if (fabsf(t->pan_deg - 45.0f) < 0.1f) { full_flow_pan45++; Push('>'); }
      else if (fabsf(t->pan_deg - 0.0f) < 0.1f) { full_flow_pan0++; Push('<'); }
      else { assert(0 && "unexpected pan target"); }
    } else if (t->lift_mm < c->current.lift_mm) {
      full_flow_last_lift_down = c->current.lift_mm - t->lift_mm;
      assert(fabsf(full_flow_last_lift_down - 78.43f) < 0.02f);
      Push(claw_open == 1 ? 'P' : 'D');
    } else if (t->lift_mm > c->current.lift_mm) {
      full_flow_last_lift_up = t->lift_mm - c->current.lift_mm;
      assert(fabsf(full_flow_last_lift_up - 78.43f) < 0.02f);
      assert(fabsf(full_flow_last_lift_up - full_flow_last_lift_down) < 0.01f);
      Push(claw_open == 0 ? 'L' : 'R');
    }
    c->current = *t;
    return MECH_OK;
  }
  assert(t->pan_deg == c->current.pan_deg && t->ext_mm == c->current.ext_mm);
  if (fabsf(t->lift_mm - expected_height) < 0.02f) { assert(claw_open == 1); Push('P'); }
  else if (t->lift_mm == 90.0f && c->current.lift_mm == 26.5f && claw_open == 0 && trace_len == 0) { Push('U'); }
  else if (t->lift_mm == 90.0f) { assert(claw_open == 0); Push('L'); }
  else { assert(0 && "unexpected move target"); }
  c->current = *t;
  return MECH_OK;
}

void Chassis_Init(ChassisController_t *c) { memset(c, 0, sizeof(*c)); }
void Chassis_RequestAbort(ChassisController_t *c) { c->abort_requested = 1U; }
void Chassis_StopImmediate(ChassisController_t *c) { (void)c; chassis_stops++; }
ChassisStatus_t Chassis_EnableDrive(ChassisController_t *c) { (void)c; drive_enables++; return CHASSIS_OK; }
ChassisStatus_t Chassis_SendTwist(ChassisController_t *c, const ChassisTwist_t *t, uint8_t accel)
{
  (void)c;
  align_twists++;
  last_align_twist = *t;
  last_align_accel = accel;
  return CHASSIS_OK;
}
float Chassis_ComputeYawRateCmd(const ChassisControlParams_t *p, float target, float cur, float gz, float dt, float *i_state, uint8_t turn)
{
  (void)p; (void)target; (void)cur; (void)gz; (void)dt; (void)i_state; (void)turn;
  return 0.0f;
}
float Chassis_WrapDeg180(float angle_deg)
{
  while (angle_deg > 180.0f) { angle_deg -= 360.0f; }
  while (angle_deg <= -180.0f) { angle_deg += 360.0f; }
  return angle_deg;
}
ChassisStatus_t Chassis_CaptureHeadingZero(ChassisController_t *c)
{
  heading_captures++;
  c->abort_requested = 0U; /* same reset as Chassis_CaptureHeadingZero */
  c->heading_zero_valid = 1U;
  c->last_yaw_rel_deg = 0.0f;
  return CHASSIS_OK;
}
ChassisStatus_t Chassis_UpdateImu(ChassisController_t *c) { (void)c; return CHASSIS_OK; }
ChassisStatus_t Chassis_MoveLinear(ChassisController_t *c, float dx, float dy, float yaw, uint32_t ms)
{
  if (full_flow_mode != 0U) {
    assert(c->heading_zero_valid == 1U && ms == 20000U);
    full_flow_drive_dx = dx;
    full_flow_drive_yaw = yaw;
    assert(dy == 0.0f);
    linear_moves++;
    c->last_yaw_rel_deg = yaw;
    return CHASSIS_OK;
  }
  assert(c->heading_zero_valid == 1U && ms == 20000U);
  if (map_zone) {
    /* Project the commanded body move back onto the field independently. */
    float rad = (c->last_yaw_rel_deg + (map_zone == 1U ? 0.0f : 180.0f)) *
                (3.14159265f / 180.0f);
    assert(!chassis_stop_requested && !chassis_estop_pending);
    assert(fabsf(Chassis_WrapDeg180(yaw - c->last_yaw_rel_deg)) < 0.01f);
    int next_x = map_x + (int)lroundf((dx * sinf(rad) + dy * cosf(rad)) * 1000.0f);
    int next_y = map_y + (int)lroundf((dx * cosf(rad) - dy * sinf(rad)) * 1000.0f);
    if (map_leg == 4U || map_leg == 10U) {
      /* One uninterrupted forward move through the crossing, in both batches. */
      assert(map_x == 1200 && map_y == 380 && next_x == 1200 && next_y == 2000);
      assert(fabsf(dx - 1.620f) < 0.0001f && dy == 0.0f);
    } else if (map_leg == 5U || map_leg == 11U) {
      assert(dx == 0.0f && fabsf(dy + 0.050f) < 0.0001f);
    } else if (map_leg == 14U) {
      assert(map_x == 350 && map_y == 1200 && next_x == 2100 && next_y == 1200);
    }
    /* Sweep a folded 300 mm square, including the diagonal entry/exit. */
    int left = (map_x < next_x ? map_x : next_x) - 150;
    int right = (map_x > next_x ? map_x : next_x) + 150;
    int top = (map_y < next_y ? map_y : next_y) - 150;
    int bottom = (map_y > next_y ? map_y : next_y) + 150;
    assert(left >= 0 && right <= 2400 && top >= 0 && bottom <= 2400);
    assert(right <= 550 || (left >= 1000 && right <= 1400) || left >= 1850 ||
           bottom <= 550 || (top >= 1000 && bottom <= 1400) || top >= 1850);
    assert(left >= 150 || bottom <= 910 || top >= 1490); /* storage */
    assert(bottom <= 2250 || right <= 910 || left >= 1490); /* rough */
    assert(top >= 85 || right <= 950 || left >= 1450); /* turntable */
    map_x = next_x;
    map_y = next_y;
    map_leg++;
  } else {
    assert(yaw == 0.0f);
    c->last_yaw_rel_deg = 0.1f;
  }
  linear_moves++;
  return CHASSIS_OK;
}
ChassisStatus_t Chassis_TurnToYaw(ChassisController_t *c, float yaw, uint32_t ms)
{
  if (full_flow_mode != 0U) {
    assert(c->heading_zero_valid == 1U && ms == 8000U && full_flow_turns < 2U);
    full_flow_yaws[full_flow_turns++] = yaw;
    yaw_turns++;
    c->last_yaw_rel_deg = yaw;
    return CHASSIS_OK;
  }
  if (map_zone) {
    assert(c->heading_zero_valid && ms == 8000U && strstr(chassis_status_line, "TURN"));
    assert(!chassis_stop_requested && !chassis_estop_pending);
    const float angle = fabsf(Chassis_WrapDeg180(yaw - c->last_yaw_rel_deg));
    if (map_leg == 4U || map_leg == 10U) {
      assert(map_x == 1200 && map_y == 380);  /* turn on arrival and departure */
    } else if (map_leg == 5U || map_leg == 11U) {
      assert(map_x == 1200 && map_y == 2000);
    } else if (map_leg == 7U || map_leg == 13U) {
      assert(map_x == 350 && map_y == 2050);
    } else {
      assert(map_zone == 2U && map_leg == 15U && map_x == 2100 && map_y == 1200);
    }
    assert(angle == (map_leg == 15U ? 180.0f : 90.0f));
    yaw_turns++;
    if (map_stop_on_turn_leg && map_stop_on_turn_leg == map_leg) {
      KeyPress(4U, 10);
      return CHASSIS_ERR_ABORTED;
    }
    c->last_yaw_rel_deg = yaw;
    return CHASSIS_OK;
  }
  assert(c->heading_zero_valid == 1U && yaw == 90.0f && ms == 8000U);
  yaw_turns++;
  c->last_yaw_rel_deg = 90.0f;
  return CHASSIS_OK;
}
'''
    + tasks
    + key_task
    + r'''
static void RunMechOnce(void)
{ top_waits = queries = trace_len = 0U; mech_trace[0] = 0; if (setjmp(finished) == 0) { StartMechTask(NULL); } }
static void RunChassisOnce(void)
{ top_waits = 0U; if (setjmp(finished) == 0) { StartChassisTask(NULL); } }

int main(void)
{
  mech_task_handle = (void *)1;
  Mech_Init(&g_mech);
  Chassis_Init(&g_chassis);
  Vision_Init(&uart);

  RequestMechSavePanZero();
  RunMechOnce();
  assert(pan_saves == 1U && g_mech.homed == 1U);
  assert(strcmp(mech_status_line, "M5 ZERO SAVED! OK") == 0);

  g_mech.homed = 0U;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(zeroes == 1U && g_mech.homed == 1U && queries == 0 && trace_len == 0);
  assert(strcmp(mech_status_line, "ARM: HOMED (K1:GO)") == 0);

  /* First pick after boot: DOWN blue only, in-place descend + grip + lift 82mm. */
  scenario = DOWN_ONLY;
  KeyPress(1U, 10);
  RunMechOnce();
  assert(queries == 1 && !teaches && strcmp(mech_trace, "OPCL") == 0);
  assert(g_mech.current.pan_deg == 0.0f && g_mech.current.lift_mm == 90.0f && g_mech.current.ext_mm == 0.0f);
  assert(claw_open == 0 && strcmp(mech_status_line, "ARM: LIFTED 90mm") == 0);

  /* A real long press and release starts calibration, never vision. */
  KeyPress(1U, 212);
  assert(mech_busy);
  RunMechOnce();
  assert(teaches == 1 && !queries && trace_len == 0 && !mech_busy);
  assert(g_mech.current.lift_mm == 26.5f && strstr(mech_status_line, "55.5"));
  assert(g_mech.current.ext_mm == 0.0f && claw_open == 0 && !pending_mech_action);
  assert(pan_saves == 1U);
  expected_height = 26.5f;
  KeyPress(1U, 10);
  RunMechOnce();
  assert(!queries && strcmp(mech_trace,"U")==0 && g_mech.current.lift_mm==90.0f && g_mech.current.ext_mm==0.0f);

  FeedSlots(4, 3);
  now_ms = UINT32_MAX - 200;
  scenario = NO_REPLY;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(queries == 1 && strcmp(mech_trace, "O") == 0 && !mech_busy);
  scenario = STALE;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(queries == 1 && strcmp(mech_trace, "O") == 0);
  scenario = INVALID;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(queries == 1 && strcmp(mech_trace, "O") == 0);
  scenario = TX_FAIL;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(queries == 1 && strcmp(mech_trace, "O") == 0);
  scenario = EMPTY_THEN_BLUE;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(queries == 2 && strcmp(mech_trace, "OPCL") == 0);
  scenario = RED_TWICE;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(queries == 1 && strcmp(mech_trace, "OPCL") == 0);
  assert(claw_open == 0 && g_mech.current.lift_mm == 90.0f && g_mech.current.ext_mm == 0.0f);
  assert(strcmp(mech_status_line, "ARM: LIFTED 90mm") == 0);

  /* Preset 2/9: Strafe left 1.50 m with Yaw lock */
  SelectNextChassisPreset();
  assert(chassis_preset_index == 1U);
  RequestRunOrStopChassis();
  RequestMechZeroOrCycle();
  assert(!mech_busy);
  RunChassisOnce();
  assert(linear_moves == 1U && heading_captures == 1U);
  assert(strcmp(chassis_status_line, "2/20 OK Y:+0.1d") == 0);

  /* Preset 3/9: Turn +90 deg */
  SelectNextChassisPreset();
  assert(chassis_preset_index == 2U);
  RequestRunOrStopChassis();
  RunChassisOnce();
  assert(yaw_turns == 1U && heading_captures == 2U);
  assert(strcmp(chassis_status_line, "3/20 Y:+90.0d") == 0);

  /* Preset 4/9: Closed-loop 1.00 m square (4 legs sharing single heading capture) */
  SelectNextChassisPreset();
  assert(chassis_preset_index == 3U);
  RequestRunOrStopChassis();
  RunChassisOnce();
  assert(linear_moves == 5U && heading_captures == 3U);
  assert(strcmp(chassis_status_line, "SQR OK Y:+0.1d") == 0);

  /* Preset 5/9: Material-center visual alignment (opens claw -90 first, signs, stale brake, settle) */
  SelectNextChassisPreset();
  assert(chassis_preset_index == 4U);
  assert(strcmp(chassis_status_line, "5/20 MAT ALIGN") == 0);
  claw_open = 2;
  trace_len = 0U;
  mech_trace[0] = '\0';
  align_mode = 1U;
  align_step = 0U;
  align_cmd_07 = align_cmd_14 = align_cmd_01 = 0U;
  now_ms = 5000U;
  RequestRunOrStopChassis();
  RunChassisOnce();
  align_mode = 0U;
  assert(claw_open == 1 && strcmp(mech_trace, "O") == 0);
  assert(drive_enables == 1U && heading_captures == 4U);
  assert(align_cmd_07 == 1U && align_cmd_14 == 1U && align_cmd_01 == 1U);
  assert(align_twists >= 3U && strcmp(chassis_status_line, "MAT ALIGN DONE!") == 0);

  /* Preset 6/9: Ring_2 + black-line visual alignment (opens claw -90, sends 0x03+0x14, levels, aligns red, sends 0x01) */
  SelectNextChassisPreset();
  assert(chassis_preset_index == 5U);
  assert(strcmp(chassis_status_line, "6/20 RING ALIGN") == 0);
  claw_open = 2;
  trace_len = 0U;
  mech_trace[0] = '\0';
  ring_align_mode = 1U;
  ring_align_step = 0U;
  align_cmd_03 = align_cmd_14 = align_cmd_01 = 0U;
  now_ms = 9000U;
  RequestRunOrStopChassis();
  RunChassisOnce();
  ring_align_mode = 0U;
  assert(claw_open == 1 && strcmp(mech_trace, "O") == 0);
  assert(drive_enables == 2U && heading_captures == 5U);
  assert(align_cmd_03 == 1U && align_cmd_14 == 1U && align_cmd_01 == 1U);
  assert(strcmp(chassis_status_line, "RING ALIGN DONE!") == 0);

  /* Preset 7/9: Full autonomous flow */
  SelectNextChassisPreset();
  assert(chassis_preset_index == 6U);
  assert(strcmp(chassis_status_line, "7/20 FULL FLOW") == 0);
  /* Refuses cleanly if arm is not homed. */
  g_mech.homed = 0U;
  RequestRunOrStopChassis();
  RunChassisOnce();
  assert(strcmp(chassis_status_line, "FULL: HOME K1 FIRST") == 0);

  /* Full run: mat align -> 3x (pick->same-dist lift->left 45->drop->pan 0) -> +90 -> 1.67m -> +90 -> ring align -> left 45 -> grab. */
  g_mech.homed = 1U;
  g_mech.current = (MechPose_t){0.0f, 90.0f, 0.0f};
  pose_front_pick.lift_mm = 11.57f;
  claw_open = 2;
  trace_len = 0U;
  mech_trace[0] = '\0';
  full_flow_mode = 1U;
  align_mode = 1U;
  align_step = 0U;
  ring_align_mode = 1U;
  ring_align_step = 0U;
  full_flow_02_count = full_flow_turns = full_flow_pan45 = full_flow_pan0 = 0U;
  align_cmd_03 = align_cmd_07 = align_cmd_14 = align_cmd_01 = 0U;
  now_ms = 12000U;
  RequestRunOrStopChassis();
  RunChassisOnce();
  full_flow_mode = 0U;
  align_mode = 0U;
  ring_align_mode = 0U;
  assert(align_cmd_07 == 1U && align_cmd_03 == 1U && align_cmd_14 == 2U && align_cmd_01 >= 6U);
  assert(full_flow_02_count == 4U);
  assert(full_flow_pan45 == 4U && full_flow_pan0 == 4U);
  assert(full_flow_turns == 2U && fabsf(full_flow_yaws[0] - 90.0f) < 0.01f);
  assert(fabsf(fabsf(full_flow_yaws[1]) - 180.0f) < 0.01f);
  assert(fabsf(full_flow_drive_dx - 1.67f) < 0.001f && fabsf(full_flow_drive_yaw - 90.0f) < 0.01f);
  assert(strcmp(mech_trace, "OPCL>O<OPCL>O<OPCL>O<O>OPCL<DOR") == 0);
  assert(strcmp(chassis_status_line, "FULL FLOW DONE!") == 0);
  chassis_stops = 0U;

  RequestGlobalEstop();
  RunMechOnce();
  RunChassisOnce();
  assert(mech_estops == 1U && chassis_stops == 1U && g_mech.homed == 0U);
  assert(strcmp(mech_status_line, "ARM: ESTOP (K1:0)") == 0);
  assert(strcmp(chassis_status_line, "CAR: STOPPED") == 0);

  RequestMechZeroOrCycle();
  RunMechOnce();
  scenario = CANCEL;
  RequestMechZeroOrCycle();
  RunMechOnce();
  RunChassisOnce();
  assert(queries == 1 && strcmp(mech_trace, "O") == 0 && !g_mech.homed && !mech_busy);
  assert(mech_estops == 2 && chassis_stops == 2);
  /* No material query or movement on an opening timeout or K4 while opening. */
  RequestMechZeroOrCycle();
  RunMechOnce();
  scenario = OPEN_TIMEOUT;
  RequestMechZeroOrCycle();
  RunMechOnce();
  assert(!queries && strcmp(mech_trace, "O") == 0 && !mech_busy);
  servo_polls = 0U;
  scenario = CANCEL_OPEN;
  RequestMechZeroOrCycle();
  RunMechOnce();
  RunChassisOnce();
  assert(!queries && strcmp(mech_trace, "O") == 0 && !g_mech.homed && !mech_busy);
  assert(mech_estops == 3 && chassis_stops == 3);
  puts("K1 vision: open before query, opening timeout, stale, invalid, TX error, empty retry, duplicate, K4 and chassis interlock passed");

  /* Both zones: turn the right-hand gripper toward every station without vision or homing. */
  assert(g_mech.homed == 0U);
  for (map_zone = 1U; map_zone <= 2U; map_zone++) {
    unsigned captures = heading_captures, turns = yaw_turns;
    map_leg = map_stations = trace_len = 0U;
    map_x = 2250;
    map_y = map_zone == 1U ? 150 : 2250;
    KeyPress(2U, 10);
    assert(strcmp(chassis_status_line, map_zone == 1U ? "8/20 MAP Z1 DOWN" : "9/20 MAP Z2 UP") == 0);
    KeyPress(4U, 10);
    RunChassisOnce();
    assert(map_stations == 7U && map_leg == 17U && heading_captures == captures + 1U);
    assert(map_x == 2250 && map_y == (map_zone == 1U ? 150 : 2250));
    assert(!trace_len && !mech_busy && !chassis_busy);
    assert(yaw_turns - turns == (map_zone == 1U ? 8U : 9U));
    assert(g_chassis.last_yaw_rel_deg == 0.0f);
    assert(strcmp(chassis_status_line, map_zone == 1U ? "Z1 HOME OK" : "Z2 HOME OK") == 0);
  }
  map_zone = 2U;
  /* K3 during the turn at RAW, the turn before ROUGH or Z2's return U-turn. */
  for (unsigned i = 0U; i < 3U; ++i) {
    static const unsigned legs[] = {4U, 5U, 15U};
    static const unsigned stops[] = {1U, 2U, 7U};
    map_stop_on_turn_leg = legs[i];
    map_x = map_y = 2250;
    map_leg = map_stations = chassis_stops = 0U;
    KeyPress(4U, 10);
    RunChassisOnce();
    assert(map_leg == legs[i] && map_stations == stops[i] && chassis_stops == 1U);
    assert(!chassis_busy && strcmp(chassis_status_line, "CAR: STOPPED") == 0);
  }
  map_stop_on_turn_leg = 0U;
  for (map_stop_at_pause = 4U; map_stop_at_pause <= 8U; map_stop_at_pause *= 2U) {
    map_x = map_y = 2250;
    map_leg = map_stations = chassis_stops = 0U;
    KeyPress(4U, 10);
    RunChassisOnce();
    assert(map_leg == 2U && map_stations == 1U && !chassis_busy && chassis_stops == 1U);
    assert(strcmp(chassis_status_line, "CAR: STOPPED") == 0);
  }
  map_zone = 0U;
  RunMechOnce(); /* consume the K4 arm stop */
  assert(mech_estops == 4U && !mech_busy);
  for (unsigned i = 9; i < CHASSIS_PRESET_COUNT; i++) {
    KeyPress(2U, 10);
    assert(chassis_preset_index == i);
  }
  KeyPress(2U, 10);
  assert(chassis_preset_index == 0U && strcmp(chassis_status_line, CHASSIS_INIT_PROMPT) == 0);
  puts("Map Z1/Z2: station turns, straight crossing, 50 mm approach, right-facing stops, return, no vision/arm, K3/K4 passed");
  return 0;
}
'''
)

def run_harness(harness_code):
    with tempfile.TemporaryDirectory(prefix="motor-task-tests-") as output_dir:
        out = Path(output_dir)
        for name, content in stubs.items():
            (out / name).write_text(content, encoding="utf-8")
        src = out / "motor_task_test.c"
        src.write_text(harness_code, encoding="utf-8")
        binary = out / ("motor_task_test.exe" if os.name == "nt" else "motor_task_test")
        subprocess.run(
            [
                compiler,
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-include", str(out / "main.h"),
                "-I" + str(out),
                "-I" + str(root / "Core/Inc"),
                str(root / "Core/Src/vision_uart.c"),
                str(root / "Core/Src/match_flow.c"),
                str(root / "Core/Src/chassis_kinematics.c"),
                str(src),
                "-lm",
                "-o",
                str(binary),
            ],
            check=True,
            cwd=root,
        )
        raise SystemExit(subprocess.call([str(binary)], cwd=root))

if __name__ == "__main__":
    run_harness(harness_code)
