#include "mech_control.h"
#include "motor_control.h"
#include "zdt_y42.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t fake_status_flags[3];
static unsigned status_polls;
static unsigned stop_calls;
static unsigned zero_calls;
static unsigned enable_calls;
static unsigned move_calls;
static unsigned set_origin_calls;
static unsigned home_calls;
static unsigned abort_on_poll;
static uint32_t total_delay_ms;
static MechController_t *active_ctrl;

typedef struct
{
  MotorId_t motor;
  uint8_t dir;
  uint32_t pulses;
  uint8_t mode;
} MoveRecord_t;

static MoveRecord_t moves[128];
static unsigned is_jog, fine_moves;
static float displayed;
static uint8_t teaching, freeze, fail_read, fail_stop;
static uint8_t force_no_in_pos, status_fail_budget;
static int64_t mock_enc[3];
static volatile uint8_t press_stop;
static unsigned encoder_reads, stopped_samples;
static int64_t encoder, target_count, stop_at;
static unsigned lift_stops;

HAL_StatusTypeDef Motor_UART_ReadEncoderCounts(MotorId_t motor, int64_t *counts,
                                               uint32_t timeout)
{
  assert(motor >= MOTOR_ID_5 && motor <= MOTOR_ID_7 && timeout > 0U);
  if (!teaching)
  {
    *counts = mock_enc[motor - MOTOR_ID_5];
    return HAL_OK;
  }
  assert(motor == MOTOR_ID_6);
  encoder_reads++;
  if (fail_read && move_calls) return HAL_TIMEOUT;
  *counts = -encoder;  /* A negative encoder polarity is also admissible. */
  if (lift_stops) stopped_samples++;
  return HAL_OK;
}

void vTaskDelay(uint32_t ticks)
{
  total_delay_ms += ticks;
  if (teaching && !freeze && target_count > encoder)
  {
    encoder += (int64_t)ticks * 65536 * 3 / 45000;
    if (encoder > target_count) encoder = target_count;
    if (stop_at && encoder >= stop_at) press_stop = 1U;
  }
  status_polls++;
  if ((abort_on_poll != 0U) && (status_polls == abort_on_poll))
  {
    Mech_RequestAbort(active_ctrl);
  }
  if (!force_no_in_pos && (status_polls >= 2U) &&
      ((fake_status_flags[1] & Y42_STATUS_STALL_PROTECT) == 0U))
  {
    fake_status_flags[0] = Y42_STATUS_ENABLED | Y42_STATUS_IN_POSITION;
    fake_status_flags[1] = Y42_STATUS_ENABLED | Y42_STATUS_IN_POSITION;
    fake_status_flags[2] = Y42_STATUS_ENABLED | Y42_STATUS_IN_POSITION;
  }
}

HAL_StatusTypeDef Motor_UART_ZeroPosition(MotorId_t motor)
{
  assert(motor >= MOTOR_ID_5 && motor <= MOTOR_ID_7);
  zero_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_SetZeroOrigin(MotorId_t motor, uint8_t store)
{
  assert(motor == MOTOR_ID_5 && store == 1U);
  set_origin_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_Home(MotorId_t motor, uint8_t home_mode,
                                  uint8_t sync)
{
  assert(motor == MOTOR_ID_5 && home_mode == 0U && sync == 0U);
  home_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_ReadHomeStatus(MotorId_t motor,
                                            uint8_t *home_flags,
                                            uint32_t timeout)
{
  assert(motor == MOTOR_ID_5 && timeout == 50U);
  *home_flags = (status_polls >= 2U) ? 0x03U : 0x07U;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_Enable(MotorId_t motor, uint8_t enable,
                                    uint8_t sync)
{
  assert(motor >= MOTOR_ID_5 && motor <= MOTOR_ID_7);
  assert(enable == 1U && sync == 0U);
  enable_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_Stop(MotorId_t motor, uint8_t sync)
{
  assert(motor >= MOTOR_ID_5 && motor <= MOTOR_ID_7 && sync == 0U);
  if (teaching && motor == MOTOR_ID_6)
  {
    lift_stops++;
    if (fail_stop) return HAL_ERROR;
    if (press_stop) encoder += 110; /* Small residual movement at stop. */
    target_count = encoder;
  }
  stop_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_MovePulses(MotorId_t motor, uint8_t direction,
                                        uint16_t speed_rpm,
                                        uint8_t acceleration, uint32_t pulses,
                                        uint8_t mode, uint8_t sync)
{
  assert(motor >= MOTOR_ID_5 && motor <= MOTOR_ID_7);
  assert(speed_rpm > 0U && acceleration > 0U && mode == 1U && sync == 0U);
  if (is_jog && speed_rpm == 150U)
  {
    assert(motor==MOTOR_ID_6 && direction==0);
    encoder=target_count=((int64_t)pulses*65536+1600)/3200;
    return HAL_OK;
  }
  if (teaching)
  {
    assert(motor == MOTOR_ID_6 && direction == 0U);
    if (is_jog && encoder>=113597) {
      assert(speed_rpm==1U);
      assert(pulses <= (uint32_t)(encoder * 3200 / 65536) + 37U);
      fine_moves++;
    } else assert(speed_rpm == 4U);
    assert(!press_stop && !lift_stops && pulses <= (is_jog ? 8200U : 6044U));
    assert(pulses <= (uint32_t)(encoder * 3200 / 65536) + 145U);
    target_count = ((int64_t)pulses * 65536 + 1600) / 3200;
    assert(target_count > encoder);
  }
  assert(move_calls < 128U);
  moves[move_calls++] = (MoveRecord_t){motor, direction, pulses, mode};
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_ReadStatus(MotorId_t motor, uint8_t *status_flags,
                                        uint32_t timeout)
{
  assert(motor >= MOTOR_ID_5 && motor <= MOTOR_ID_7 && timeout == 50U);
  if (status_fail_budget > 0U)
  {
    status_fail_budget--;
    return HAL_TIMEOUT;
  }
  *status_flags = fake_status_flags[motor - MOTOR_ID_5];
  return HAL_OK;
}

static void ResetMocks(void)
{
  status_polls = stop_calls = zero_calls = enable_calls = move_calls = 0U;
  set_origin_calls = home_calls = 0U;
  abort_on_poll = 0U;
  total_delay_ms = 0U;
  force_no_in_pos = 0U;
  status_fail_budget = 0U;
  mock_enc[0] = mock_enc[1] = mock_enc[2] = 0;
  fake_status_flags[0] = Y42_STATUS_ENABLED;
  fake_status_flags[1] = Y42_STATUS_ENABLED;
  fake_status_flags[2] = Y42_STATUS_ENABLED;
}

static void InitTeach(MechController_t *c, int64_t start)
{
  ResetMocks();
  Mech_Init(c);
  c->homed = 1;
  c->current.ext_mm = is_jog ? 0.0f : 8.0f;
  c->lidar_retracted=1;
  c->current.lift_mm = 90.0f - (float)start * 45.0f / 65536.0f;
  c->last_pulses[2] = is_jog ? 0 : 640;
  c->last_pulses[1] = (uint32_t)(start * 3200 / 65536);
  teaching = 1;
  press_stop = freeze = fail_read = fail_stop = 0;
  encoder = target_count = start;
  encoder_reads = stopped_samples = lift_stops = 0;
  stop_at = 0;
}

static void Readout(float mm) { displayed = mm; }

static void TestJog(MechController_t *c)
{
  float delta=-1.0f;
  is_jog=1;
  InitTeach(c,0);
  stop_at=123590;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_OK);
  assert(fine_moves>0 && displayed>84.8f && displayed<85.1f);
  assert(fabsf(c->current.lift_mm+displayed-90)<0.001f && c->homed);
  float first=displayed;
  press_stop=0;lift_stops=0;stop_at=127000;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_OK);
  assert(displayed>87 && displayed<87.5f && fabsf(first+delta-displayed)<0.005f);
  assert(lift_stops==1 && c->homed);
  press_stop=0;lift_stops=0;stop_at=148000;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_OK);
  assert(displayed>101.6f && displayed<102.0f && c->homed && lift_stops==1);
  assert(c->current.lift_mm<0.0f && c->config.lift_min_mm==5.0f);
  printf("M6 supervised release/resume to %.3f mm passed\n",displayed);
  assert(Mech_RoughVertical(c,displayed+1.0f,displayed)==MECH_ERR_INVALID_ARG);
  c->current.pan_deg=85.0f;
  assert(Mech_RoughVertical(c,0,displayed)==MECH_ERR_OUT_OF_RANGE);
  c->current.pan_deg=45.0f; c->last_pulses[0]=1200U; c->last_dir[0]=1U;
  assert(Mech_RoughVertical(c,0,displayed)==MECH_OK && c->current.lift_mm==90.0f && c->last_pulses[0]==1200U);
  assert(Mech_RoughVertical(c,180.4f,180.4f)==MECH_OK && fabsf(c->current.lift_mm-(90.0f-180.4f))<0.01f);
  assert(Mech_RoughVertical(c,0,180.4f)==MECH_OK && c->current.lift_mm==90.0f && c->last_pulses[0]==1200U);
  c->current.pan_deg=0; c->last_pulses[0]=0U;
  assert(c->config.speed_rpm[1]==MECH_DEFAULT_LIFT_SPEED_RPM);
  assert(Mech_RoughVertical(c,180.4f,180.4f)==MECH_OK && fabsf(c->current.lift_mm-(90.0f-180.4f))<0.01f);
  assert(Mech_RoughVertical(c,0,180.4f)==MECH_OK && c->current.lift_mm==90.0f);
  InitTeach(c,0);press_stop=1;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_ERR_DROP_CANCELLED && !move_calls);
  InitTeach(c,0);abort_on_poll=6;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_ERR_ABORTED && !c->homed);
  InitTeach(c,0);fail_read=1;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_ERR_UART && !c->homed);
  InitTeach(c,0);fake_status_flags[1]=Y42_STATUS_STALLED;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_ERR_MOTOR_STALL && !c->homed);
  InitTeach(c,0);freeze=1;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_ERR_TIMEOUT && !c->homed);
  InitTeach(c,0);encoder=131400;c->config.lift_min_mm=0;
  assert(Mech_JogLiftDown(c,&press_stop,&delta,Readout)==MECH_ERR_OUT_OF_RANGE && !c->homed);
  is_jog=teaching=0;
}

static void TestTeach(MechController_t *c)
{
  float drop = -1.0f;
  InitTeach(c, 0);
  c->homed = 0;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_ERR_NOT_HOMED);
  assert(!move_calls && drop == -1.0f);

  InitTeach(c, 11651);
  stop_at = 44000;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_OK);
  assert(move_calls > 5 && lift_stops == 1 && stop_calls == 1 && stopped_samples >= 2);
  assert(encoder >= 44110 && encoder < 44400);
  assert(fabsf(drop - (encoder-11651)*45.0f/65536.0f) < 0.005f);
  assert(fabsf(c->current.lift_mm - (90.0f-encoder*45.0f/65536.0f)) < 0.005f);
  assert(c->last_pulses[1] == (uint32_t)((encoder*3200+32768)/65536));
  assert(c->current.ext_mm==8.0f && c->last_pulses[2]==640 && c->homed);
  assert(c->config.speed_rpm[1]==MECH_DEFAULT_LIFT_SPEED_RPM);

  drop = -1.0f;
  InitTeach(c, 0);
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_ERR_DROP_LIMIT);
  assert(c->homed && c->current.lift_mm >= 5.0f && c->current.lift_mm < 5.2f);
  assert(lift_stops==1 && drop==-1.0f && total_delay_ms < 35000U);
  InitTeach(c, 0);
  abort_on_poll=5;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_ERR_ABORTED);
  assert(!c->homed && lift_stops && drop==-1.0f);
  InitTeach(c, 0);
  freeze=1;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_ERR_TIMEOUT);
  assert(!c->homed && lift_stops && move_calls==1 && total_delay_ms < 4000U);
  InitTeach(c, 0);
  fail_read=1;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_ERR_UART);
  assert(!c->homed && lift_stops && drop==-1.0f);
  InitTeach(c, 0);
  stop_at=800; fail_stop=1;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_ERR_UART);
  assert(!c->homed && lift_stops && drop==-1.0f);
  InitTeach(c, 0);
  fake_status_flags[1]=Y42_STATUS_STALL_PROTECT;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)==MECH_ERR_MOTOR_STALL);
  assert(!c->homed && lift_stops && drop==-1.0f);
  InitTeach(c, 0);
  encoder=400000;
  assert(Mech_TeachLiftDrop(c,&press_stop,&drop)!=MECH_OK);
  assert(!move_calls && !c->homed && drop==-1.0f);
  teaching=0;
  TestJog(c);
  puts("M6 slow descent: measured drop, hold, soft limit, abort, stall and UART errors passed");
}

int main(void)
{
  MechController_t ctrl;
  MechPlan_t plan;
  MechPose_t cur;
  MechPose_t tgt;

  Mech_Init(&ctrl);
  active_ctrl = &ctrl;

  /* 1. Soft limits: [-160..+90], [5..90] (top zero), [0..175]. */
  cur = (MechPose_t){0.0f, 90.0f, 0.0f};
  tgt = (MechPose_t){-161.0f, 80.0f, 0.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) ==
         MECH_ERR_OUT_OF_RANGE);
  tgt = (MechPose_t){91.0f, 80.0f, 0.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) ==
         MECH_ERR_OUT_OF_RANGE);
  tgt = (MechPose_t){0.0f, 4.0f, 0.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) ==
         MECH_ERR_OUT_OF_RANGE);
  tgt = (MechPose_t){0.0f, 91.0f, 0.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) ==
         MECH_ERR_OUT_OF_RANGE);
  tgt = (MechPose_t){0.0f, 80.0f, 176.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) ==
         MECH_ERR_OUT_OF_RANGE);

  /* 2. Tray zone collision guard: pan=-90 deg with lift < 70 mm blocked. */
  tgt = (MechPose_t){-90.0f, 40.0f, 20.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) ==
         MECH_ERR_REAR_LOW_COLLISION);

  /* 3. Lidar extended blocks pan rotation. */
  tgt = (MechPose_t){-90.0f, 80.0f, 0.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 0U, &plan) ==
         MECH_ERR_LIDAR_EXTENDED);

  /* 4. Parallel lift+ext during Step 1 when target.ext <= 45mm (2 steps total!). */
  cur = (MechPose_t){0.0f, 15.0f, 100.0f};
  tgt = (MechPose_t){-90.0f, 80.0f, 40.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) == MECH_OK);
  assert(plan.step_count == 2U);
  /* Step 1: pan=0, lift -> 80mm (drop 10mm = 711p, dir 0), ext -> 40mm (3200p) */
  assert(plan.steps[0].pulses[0] == 0U);
  assert(plan.steps[0].dir[1] == 0U && plan.steps[0].pulses[1] == 711U);
  assert(plan.steps[0].dir[2] == 1U && plan.steps[0].pulses[2] == 3200U);
  /* Step 2: rotate pan -> -90 (dir 0 CW, 2400p) directly at 80mm, 40mm */
  assert(plan.steps[1].dir[0] == 0U && plan.steps[1].pulses[0] == 2400U);
  assert(plan.steps[1].dir[1] == 0U && plan.steps[1].pulses[1] == 711U);
  assert(plan.steps[1].pulses[2] == 3200U);

  /* 4b. Rising from (0, 15, 8) to (-90, 80, 40) extends M7 while lifting M6! */
  cur = (MechPose_t){0.0f, 15.0f, 8.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) == MECH_OK);
  assert(plan.step_count == 2U);
  assert(plan.steps[0].pulses[1] == 711U && plan.steps[0].pulses[2] == 3200U);

  /* 4c. At 40 mm, turn at the existing safe extension before reaching out. */
  cur = (MechPose_t){-90.0f, 80.0f, 40.0f};
  tgt = (MechPose_t){0.0f, 15.0f, 100.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) == MECH_OK);
  assert(plan.step_count == 2U && plan.steps[0].pulses[2] == 3200U);
  assert(plan.steps[0].pose.lift_mm == 80.0f && plan.steps[0].pose.pan_deg == 0.0f);

  /* 4d. The actual tray pose is beyond 45 mm and requires retraction. */
  cur = (MechPose_t){-90.0f, 80.0f, 60.0f};
  assert(Mech_PlanSafeMove(&ctrl.config, &cur, &tgt, 1U, &plan) == MECH_OK);
  assert(plan.step_count == 3U);
  assert(plan.steps[0].pulses[2] == 640U); /* retracts to 8 mm before turning */

  /* 5. Zeroing sets current pose to (0, 90, 0) with 0 pulses on all axes. */
  ResetMocks();
  assert(Mech_ZeroHereAndEnable(&ctrl) == MECH_OK);
  assert(zero_calls == 3U && enable_calls == 3U && ctrl.homed == 1U);
  assert(fabsf(ctrl.current.lift_mm - 90.0f) < 1e-4f);

  /* 6. Mid-move abort stops all 3 motors immediately and clears homed. */
  ResetMocks();
  abort_on_poll = 1U;
  tgt = (MechPose_t){0.0f, 15.0f, 100.0f};
  assert(Mech_MoveToSafe(&ctrl, &tgt, 1000U) == MECH_ERR_ABORTED);
  assert(stop_calls == 3U && ctrl.homed == 0U);

  /* 7. Permanent single-turn origin save (0x93) and auto near-homing (0x9A). */
  ResetMocks();
  assert(Mech_SavePanZeroOrigin(&ctrl) == MECH_OK);
  assert(set_origin_calls == 1U && ctrl.homed == 1U);

  ResetMocks();
  assert(Mech_HomePanAndZeroAll(&ctrl, 2000U) == MECH_OK);
  assert(home_calls == 1U && zero_calls == 3U && ctrl.homed == 1U);
  assert(fabsf(ctrl.current.pan_deg) < 1e-4f &&
         fabsf(ctrl.current.lift_mm - 90.0f) < 1e-4f);

  /* A stop between recognition and the first move must not be lost. */
  ResetMocks();
  Mech_RequestAbort(&ctrl);
  assert(Mech_MoveToSafe(&ctrl, &tgt, 1000U) == MECH_ERR_ABORTED);
  assert(move_calls == 0U && stop_calls == 3U && ctrl.homed == 0U);
  TestTeach(&ctrl);

  /* 8. Transient UART status glitches recover without aborting. */
  ResetMocks();
  assert(Mech_ZeroHereAndEnable(&ctrl) == MECH_OK);
  status_fail_budget = 3U;
  tgt = (MechPose_t){45.0f, 90.0f, 0.0f};
  assert(Mech_MoveToSafe(&ctrl, &tgt, 3000U) == MECH_OK);

  /* 9. Encoder settled-arrival fallback recovers when IN_POSITION never sets
   *    at top mechanical stop / slight pan friction, while real stalls timeout. */
  ResetMocks();
  force_no_in_pos = 1U;
  mock_enc[0] = -24400; /* +45 deg = 24576 counts, within 2 deg tolerance */
  tgt = (MechPose_t){45.0f, 90.0f, 0.0f};
  ctrl.current = (MechPose_t){0.0f, 90.0f, 0.0f};
  ctrl.last_pulses[0] = 0U; ctrl.last_dir[0] = 1U;
  assert(Mech_MoveToSafe(&ctrl, &tgt, 3000U) == MECH_OK);
  assert(total_delay_ms >= 800U && total_delay_ms < 1500U);

  ResetMocks();
  force_no_in_pos = 1U;
  mock_enc[0] = -10000; /* Stuck far from 24576 -> must NOT falsely settle */
  tgt = (MechPose_t){45.0f, 90.0f, 0.0f};
  ctrl.current = (MechPose_t){0.0f, 90.0f, 0.0f};
  ctrl.last_pulses[0] = 0U; ctrl.last_dir[0] = 1U;
  assert(Mech_MoveToSafe(&ctrl, &tgt, 1500U) == MECH_ERR_TIMEOUT);
  assert(!ctrl.homed && ctrl.fault_motor == (uint8_t)MOTOR_ID_5);

  puts("Mech control: top-zero M6, -90 tray 3-step interlock, 0x93/0x9A pan homing, UART retry, settled arrival and estop passed");
  return 0;
}
