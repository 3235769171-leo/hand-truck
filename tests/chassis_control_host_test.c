#include "chassis_control.h"
#include "motor_control.h"
#include "wt61.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Simulated hardware plant state (4 Mecanum wheels + WT61 6-axis IMU). */
static uint32_t sim_now_ms;
static WT61_Sample_t sim_wt61;
static int64_t sim_enc_counts[CHASSIS_WHEEL_COUNT];
static uint8_t sim_queued_dir[CHASSIS_WHEEL_COUNT];
static uint16_t sim_queued_rpm[CHASSIS_WHEEL_COUNT];
static uint8_t sim_active_dir[CHASSIS_WHEEL_COUNT];
static uint16_t sim_active_rpm[CHASSIS_WHEEL_COUNT];
static float sim_true_yaw_deg;
static float sim_true_gz_dps;
static float sim_raw_gz_offset_dps = -1.05f; /* Mimics user's -1 d/s raw Gz */
static float sim_yaw_disturbance_dps;
static uint8_t sim_freeze_imu;
static uint32_t sim_stop_calls;
static uint8_t sim_invert_m4_enc;
static float sim_wheel_gain[CHASSIS_WHEEL_COUNT];
static float sim_x_m, sim_y_m, sim_peak_m;
static uint8_t sim_read_fault;
static uint8_t sim_read_glitch_budget;
static uint8_t sim_check_first_turn;
static unsigned sim_check_spin;
static int sim_ccw;
static uint8_t sim_stuck_encoder;
static unsigned sim_read_ms;
static ChassisController_t *sim_abort_target;
static uint32_t sim_abort_after_ms;

uint32_t HAL_GetTick(void)
{
  return sim_now_ms;
}

void WT61_GetSample(WT61_Sample_t *sample)
{
  *sample = sim_wt61;
}

static void Sim_SyncImuRegisters(void)
{
  float wrapped_yaw = Chassis_WrapDeg180(sim_true_yaw_deg);
  float raw_gz = sim_true_gz_dps + sim_raw_gz_offset_dps;
  int32_t yaw_i = (int32_t)lroundf(wrapped_yaw * 32768.0f / 180.0f);
  int32_t gz_i = (int32_t)lroundf(raw_gz * 32768.0f / 2000.0f);

  if (yaw_i > 32767) { yaw_i = 32767; }
  if (yaw_i < -32768) { yaw_i = -32768; }
  if (gz_i > 32767) { gz_i = 32767; }
  if (gz_i < -32768) { gz_i = -32768; }

  sim_wt61.raw[2][2] = (int16_t)yaw_i;
  sim_wt61.raw[1][2] = (int16_t)gz_i;
  if (sim_freeze_imu == 0U)
  {
    sim_wt61.valid = (1U << 2) | (1U << 1);
    sim_wt61.updated_ms[2] = sim_now_ms;
    sim_wt61.updated_ms[1] = sim_now_ms;
  }
}

uint32_t ulTaskNotifyTake(int clear_on_exit, uint32_t ticks_to_wait)
{
  static const uint8_t forward[4] = {0, 0, 0, 1};
  ChassisTwist_t body_twist;
  float signed_wheel_rpm[CHASSIS_WHEEL_COUNT];
  float dt_s = (float)ticks_to_wait * 0.001f;
  uint8_t i;

  (void)clear_on_exit;

  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    /* ZDT Emm: dir=0 increments (+), dir=1 decrements (-). */
    float enc_sign = (sim_active_dir[i] == 0U) ? 1.0f : -1.0f;
    float actual_rpm = (float)sim_active_rpm[i] * sim_wheel_gain[i];
    float d_rev = (actual_rpm / 60.0f) * dt_s;
    int64_t d_counts = (int64_t)llroundf(enc_sign * d_rev * 65536.0f);
    uint8_t is_fwd = (sim_active_dir[i] == forward[i]) ? 1U : 0U;

    if (sim_stuck_encoder != i + 1U || sim_now_ms < 1500U) {
      sim_enc_counts[i] += d_counts;
    }
    signed_wheel_rpm[i] = is_fwd ? actual_rpm : -actual_rpm;
  }

  /* Independent plant: left wheels M1/M2, right wheels M4/M3.
   * Do not use the controller's own forward matrix to simulate the IMU. */
  const float fl = signed_wheel_rpm[0], rl = signed_wheel_rpm[1];
  const float rr = signed_wheel_rpm[2], fr = signed_wheel_rpm[3];
  const float scale = 3.14159265f * 0.076f / 240.0f;
  body_twist.vx_mps = scale * (fl + rl + rr + fr);
  body_twist.vy_mps = scale * ((fr + rl) - (fl + rr));
  body_twist.wz_radps = scale * ((fr + rr) - (fl + rl)) / 0.21375f;
  const float step_x = body_twist.vx_mps * dt_s;
  const float step_y = body_twist.vy_mps * dt_s;
  const float theta = sim_true_yaw_deg * (3.14159265f / 180.0f);
  sim_x_m += step_x * cosf(theta) - step_y * sinf(theta);
  sim_y_m += step_x * sinf(theta) + step_y * cosf(theta);
  sim_peak_m = fmaxf(sim_peak_m, hypotf(sim_x_m, sim_y_m));
  sim_true_gz_dps = body_twist.wz_radps * (180.0f / 3.14159265358979323846f) +
                    sim_yaw_disturbance_dps;
  sim_true_yaw_deg = Chassis_WrapDeg180(sim_true_yaw_deg + sim_true_gz_dps * dt_s);
  sim_now_ms += ticks_to_wait;
  Sim_SyncImuRegisters();

  if ((sim_abort_target != NULL) && (sim_now_ms >= sim_abort_after_ms))
  {
    Chassis_RequestAbort(sim_abort_target);
  }
  return 0U;
}

HAL_StatusTypeDef Motor_UART_Enable(MotorId_t motor, uint8_t enable, uint8_t sync)
{
  assert(motor >= MOTOR_ID_1 && motor <= MOTOR_ID_4);
  assert(enable == 1U && sync == 0U);
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_SetSpeed(MotorId_t motor, uint8_t direction,
                                      uint16_t speed_rpm, uint8_t acceleration,
                                      uint8_t sync)
{
  uint8_t idx = (uint8_t)(motor - MOTOR_ID_1);
  assert(motor >= MOTOR_ID_1 && motor <= MOTOR_ID_4);
  assert(direction <= 1U && acceleration > 0U && sync == 1U);
  sim_queued_dir[idx] = direction;
  sim_queued_rpm[idx] = speed_rpm;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_StartSyncedBus(MotorId_t motor)
{
  uint8_t i;
  assert(motor == MOTOR_ID_1);
  if (sim_check_spin && (sim_queued_rpm[0] || sim_queued_rpm[1] ||
                         sim_queued_rpm[2] || sim_queued_rpm[3])) {
    /* Check every synchronized command of the balanced +90 test, including M4. */
    assert(sim_queued_dir[0] == 1 && sim_queued_dir[1] == 1);
    assert(sim_queued_dir[2] == 0 && sim_queued_dir[3] == 1);
    for (i = 0U; i < 4U; ++i) {
      assert(sim_queued_rpm[i] > 0 && sim_queued_rpm[i] == sim_queued_rpm[0]);
    }
    ++sim_check_spin;
  }
  if (sim_check_first_turn && sim_queued_rpm[0]) {
    /* Left = M1/M2, right = M4/M3. Protocol bits use forward 0001. */
    static const uint8_t ccw[4] = {1, 1, 0, 1};
    for (i = 0U; i < 4U; ++i) {
      assert(sim_queued_dir[i] == (ccw[i] ^ (sim_ccw ? 0U : 1U)));
      assert(sim_queued_rpm[i] == sim_queued_rpm[0]);
    }
    sim_check_first_turn = 0U;
  }
  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    sim_active_dir[i] = sim_queued_dir[i];
    sim_active_rpm[i] = sim_queued_rpm[i];
  }
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_Stop(MotorId_t motor, uint8_t sync)
{
  uint8_t idx = (uint8_t)(motor - MOTOR_ID_1);
  assert(motor >= MOTOR_ID_1 && motor <= MOTOR_ID_4 && sync <= 1U);
  sim_queued_rpm[idx] = 0U;
  if (sync == 0U)
  {
    sim_active_rpm[idx] = 0U;
  }
  sim_stop_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef Motor_UART_ReadEncoderCounts(MotorId_t motor,
                                               int64_t *signed_counts,
                                               uint32_t timeout)
{
  uint8_t idx = (uint8_t)(motor - MOTOR_ID_1);
  assert(motor >= MOTOR_ID_1 && motor <= MOTOR_ID_4 && timeout > 0U);
  if (sim_read_ms) { (void)ulTaskNotifyTake(1, sim_read_ms); }
  if (sim_read_fault == motor && sim_now_ms >= 1400U) { return HAL_ERROR; }
  if (sim_read_glitch_budget > 0U && motor == MOTOR_ID_4)
  {
    sim_read_glitch_budget--;
    return HAL_TIMEOUT;
  }
  *signed_counts = ((idx == 3U) && (sim_invert_m4_enc != 0U)) ?
                   -sim_enc_counts[idx] : sim_enc_counts[idx];
  return HAL_OK;
}

static void Sim_Reset(float initial_yaw_deg)
{
  memset(&sim_wt61, 0, sizeof(sim_wt61));
  memset(sim_enc_counts, 0, sizeof(sim_enc_counts));
  memset(sim_queued_dir, 0, sizeof(sim_queued_dir));
  memset(sim_queued_rpm, 0, sizeof(sim_queued_rpm));
  memset(sim_active_dir, 0, sizeof(sim_active_dir));
  memset(sim_active_rpm, 0, sizeof(sim_active_rpm));
  sim_now_ms = 1000U;
  sim_true_yaw_deg = initial_yaw_deg;
  sim_true_gz_dps = 0.0f;
  sim_yaw_disturbance_dps = 0.0f;
  sim_freeze_imu = 0U;
  sim_stop_calls = 0U;
  sim_invert_m4_enc = 0U;
  for (unsigned i = 0; i < 4; i++) { sim_wheel_gain[i] = 1.0f; }
  sim_x_m = sim_y_m = sim_peak_m = 0.0f;
  sim_read_fault = sim_read_glitch_budget = sim_check_first_turn = sim_stuck_encoder = 0U;
  sim_read_ms = 0U;
  sim_check_spin = 0U;
  sim_abort_target = NULL;
  sim_abort_after_ms = 0U;
  Sim_SyncImuRegisters();
}

int main(void)
{
  ChassisController_t ctrl;
  ChassisKinematicsConfig_t cfg;
  float wheel_circ_m;
  float s0, s1, s2, s3, dx_actual, dy_actual;

  ChassisKinematics_GetDefaultConfig(&cfg);
  wheel_circ_m = 2.0f * 3.14159265358979323846f * cfg.wheel_radius_m;

  /* 1. Angle wrapping across +-180 deg seam. */
  assert(fabsf(Chassis_WrapDeg180(0.0f)) < 1e-4f);
  assert(fabsf(Chassis_WrapDeg180(185.0f) - (-175.0f)) < 1e-4f);
  assert(fabsf(Chassis_WrapDeg180(-185.0f) - 175.0f) < 1e-4f);
  assert(fabsf(Chassis_WrapDeg180(540.0f) - (-180.0f)) < 1e-4f);

  /* 2. Stationary zero capture cancels arbitrary startup Yaw & -1 d/s Gz bias. */
  Chassis_Init(&ctrl);
  Sim_Reset(-13.2f);
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
  assert(fabsf(ctrl.yaw_zero_deg - (-13.2f)) < 0.05f);
  assert(fabsf(ctrl.gz_bias_dps - (-1.05f)) < 0.1f);
  assert(Chassis_UpdateImu(&ctrl) == CHASSIS_OK);
  assert(fabsf(ctrl.last_yaw_rel_deg) < 0.05f);
  assert(fabsf(ctrl.last_gz_clean_dps) < 0.05f);

  /* 3. Strafe left 1.50 m under continuous rotational slip disturbance. */
  sim_yaw_disturbance_dps = -4.0f; /* Simulates roller asymmetry pulling CW */
  assert(Chassis_MoveLinear(&ctrl, 0.0f, 1.50f, 0.0f, 20000U) == CHASSIS_OK);
  s0 = (float)( sim_enc_counts[0]) / 65536.0f * wheel_circ_m;
  s1 = (float)( sim_enc_counts[1]) / 65536.0f * wheel_circ_m;
  s2 = (float)( sim_enc_counts[2]) / 65536.0f * wheel_circ_m;
  s3 = (float)(-sim_enc_counts[3]) / 65536.0f * wheel_circ_m;
  dx_actual = 0.25f * (s0 + s1 + s2 + s3);
  dy_actual = 0.25f * (-s0 + s1 - s2 + s3);
  assert(fabsf(dx_actual) < 0.01f);
  assert(fabsf(dy_actual - 1.50f) < 0.015f);
  assert(fabsf(ctrl.last_yaw_rel_deg) < 0.6f);

  /* 3b. Forward 1.00 m with M4 encoder sign inverted still stops at 1.00 m. */
  Chassis_Init(&ctrl);
  Sim_Reset(0.0f);
  sim_invert_m4_enc = 1U;
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
  assert(Chassis_MoveLinear(&ctrl, 1.00f, 0.0f, 0.0f, 20000U) == CHASSIS_OK);
  s0 = (float)( sim_enc_counts[0]) / 65536.0f * wheel_circ_m;
  s1 = (float)( sim_enc_counts[1]) / 65536.0f * wheel_circ_m;
  s2 = (float)( sim_enc_counts[2]) / 65536.0f * wheel_circ_m;
  s3 = (float)(-sim_enc_counts[3]) / 65536.0f * wheel_circ_m;
  dx_actual = 0.25f * (s0 + s1 + s2 + s3);
  assert(fabsf(dx_actual - 1.00f) < 0.015f);

  /* 4. In-place +90 deg turn crossing the +180/-180 wrap seam! */
  Chassis_Init(&ctrl);
  Sim_Reset(135.0f); /* 135 + 90 = +225 -> wraps to -135 deg in raw WT61! */
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
  assert(Chassis_TurnToYaw(&ctrl, 90.0f, 8000U) == CHASSIS_OK);
  assert(Chassis_UpdateImu(&ctrl) == CHASSIS_OK);
  assert(fabsf(ctrl.last_yaw_rel_deg - 90.0f) <= 0.35f);

  /* Sequential UART samples during acceleration must not make a balanced car creep. */
  Chassis_Init(&ctrl);
  Sim_Reset(0.0f);
  sim_read_ms = 3U;
  sim_check_spin = 1U;
  assert(Chassis_TurnToYaw(&ctrl, 90.0f, 8000U) == CHASSIS_OK);
  assert(sim_check_spin > 10U && sim_enc_counts[3] < 0);
  assert(sim_peak_m < 0.0005f);

  /* Wheel mismatch can translate the centre even when the gyro reaches its target. */
  for (unsigned i = 0; i < 3; ++i) {
    const float target[] = {90.0f, -90.0f, 180.0f};
    Chassis_Init(&ctrl);
    Sim_Reset(i == 1 ? -142.0f : 146.0f);
    sim_invert_m4_enc = (i == 1);
    sim_ccw = (i == 0);
    sim_check_first_turn = 1U;
    if (i == 0) {
      sim_wheel_gain[0] = sim_wheel_gain[1] = 0.90f;
    } else {
      sim_wheel_gain[2] = 0.80f;
    }
    assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
    assert(Chassis_TurnToYaw(&ctrl, target[i], 8000U) == CHASSIS_OK);
    assert(!sim_check_first_turn);
    assert(fabsf(Chassis_WrapDeg180(ctrl.last_yaw_rel_deg - target[i])) <= 0.31f);
    assert(sim_peak_m < 0.005f && hypotf(sim_x_m, sim_y_m) < 0.003f);
    for (unsigned j = 0; j < 4; j++) { assert(!sim_active_rpm[j]); }
  }

  /* Transient 2-packet M4 UART glitch recovers cleanly via retry. */
  Chassis_Init(&ctrl);
  Sim_Reset(0.0f);
  sim_read_glitch_budget = 2U;
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
  assert(Chassis_MoveLinear(&ctrl, 0.30f, 0.0f, 0.0f, 10000U) == CHASSIS_OK);
  assert(sim_read_glitch_budget == 0U);

  Chassis_Init(&ctrl);
  Sim_Reset(0.0f);
  sim_read_fault = MOTOR_ID_3;
  assert(Chassis_TurnToYaw(&ctrl, 90.0f, 8000U) == CHASSIS_ERR_UART);
  assert(ctrl.fault_motor == MOTOR_ID_3);
  for (unsigned j = 0; j < 4; j++) { assert(!sim_active_rpm[j]); }

  /* A successful UART reply may still contain a stuck wheel count. */
  for (int motor = MOTOR_ID_1; motor <= MOTOR_ID_4; ++motor) {
    Chassis_Init(&ctrl);
    Sim_Reset(0.0f);
    sim_stuck_encoder = motor;
    assert(Chassis_TurnToYaw(&ctrl, 90.0f, 8000U) == CHASSIS_ERR_TURN_DRIFT);
    assert(ctrl.fault_motor == motor && sim_now_ms < 1800U);
    for (unsigned j = 0; j < 4; j++) { assert(!sim_active_rpm[j]); }
  }

  /* One repeated, in-tolerance IMU sample must not count as five settled frames. */
  Chassis_Init(&ctrl);
  Sim_Reset(0.0f);
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
  sim_freeze_imu = 1U;
  assert(Chassis_TurnToYaw(&ctrl, 0.0f, 8000U) == CHASSIS_ERR_IMU_TIMEOUT);
  for (unsigned j = 0; j < 4; j++) { assert(!sim_active_rpm[j]); }

  /* 5. Safety: IMU timeout mid-move immediately stops all 4 wheels. */
  Chassis_Init(&ctrl);
  Sim_Reset(0.0f);
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
  sim_freeze_imu = 1U;
  assert(Chassis_MoveLinear(&ctrl, 1.50f, 0.0f, 0.0f, 20000U) ==
         CHASSIS_ERR_IMU_TIMEOUT);
  assert(sim_active_rpm[0] == 0U && sim_active_rpm[3] == 0U);

  /* 6. Mid-run abort stops immediately and returns CHASSIS_ERR_ABORTED. */
  Chassis_Init(&ctrl);
  Sim_Reset(0.0f);
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_OK);
  sim_abort_target = &ctrl;
  sim_abort_after_ms = sim_now_ms + 200U;
  assert(Chassis_MoveLinear(&ctrl, 1.50f, 0.0f, 0.0f, 20000U) ==
         CHASSIS_ERR_ABORTED);
  assert(sim_active_rpm[0] == 0U && sim_active_rpm[2] == 0U);
  assert(sim_stop_calls >= 4U);

  /* A stop in the gap between map legs must survive a new motion call. */
  assert(Chassis_MoveLinear(&ctrl, 0.08f, 0, 0, 20000U) == CHASSIS_ERR_ABORTED);
  assert(Chassis_TurnToYaw(&ctrl, 90, 8000U) == CHASSIS_ERR_ABORTED);
  assert(Chassis_CaptureHeadingZero(&ctrl) == CHASSIS_ERR_ABORTED);
  puts("Chassis control: wrap180, -1d/s Gz bias cancel, 1.5m strafe, centre hold on +/-90 and 180, encoder/IMU faults & abort passed");
  return 0;
}
