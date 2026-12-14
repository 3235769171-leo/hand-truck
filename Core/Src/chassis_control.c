#include "chassis_control.h"
#include "motor_control.h"
#include "wt61.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define CHASSIS_TWO_PI            6.28318530717958647692f
#define CHASSIS_STICTION_GZ_DPS   5.0f
#define CHASSIS_TURN_I_ZONE_DEG   8.0f
#define CHASSIS_ZERO_AVG_SAMPLES  10U
#define CHASSIS_ZERO_SAMPLE_MS    15U
#define CHASSIS_END_TRIM_TIMEOUT  1500U

static float Chassis_Clamp(float value, float low, float high)
{
  if (value < low)
  {
    return low;
  }
  if (value > high)
  {
    return high;
  }
  return value;
}

float Chassis_WrapDeg180(float angle_deg)
{
  float wrapped;

  if (!isfinite(angle_deg))
  {
    return 0.0f;
  }
  wrapped = fmodf(angle_deg + 180.0f, 360.0f);
  if (wrapped < 0.0f)
  {
    wrapped += 360.0f;
  }
  return wrapped - 180.0f;
}

void ChassisControl_GetDefaultParams(ChassisControlParams_t *params)
{
  if (params == NULL)
  {
    return;
  }
  params->cruise_speed_mps = CHASSIS_DEFAULT_CRUISE_MPS;
  params->min_linear_mps = CHASSIS_DEFAULT_MIN_MPS;
  params->linear_kp = CHASSIS_DEFAULT_LINEAR_KP;
  params->pos_tolerance_m = CHASSIS_DEFAULT_POS_TOL_M;
  params->max_turn_wz_radps = CHASSIS_DEFAULT_MAX_TURN_WZ;
  params->max_hold_wz_radps = CHASSIS_DEFAULT_MAX_HOLD_WZ;
  params->min_turn_wz_radps = CHASSIS_DEFAULT_MIN_TURN_WZ;
  params->yaw_kp_radps_per_deg = CHASSIS_DEFAULT_YAW_KP;
  params->yaw_ki_radps_per_deg_s = CHASSIS_DEFAULT_YAW_KI;
  params->yaw_kd_radps_per_dps = CHASSIS_DEFAULT_YAW_KD;
  params->yaw_i_limit_deg_s = CHASSIS_DEFAULT_YAW_I_LIMIT;
  params->hold_deadband_deg = CHASSIS_DEFAULT_HOLD_DEADBAND_DEG;
  params->turn_tolerance_deg = CHASSIS_DEFAULT_TURN_TOL_DEG;
  params->turn_settle_dps = CHASSIS_DEFAULT_TURN_SETTLE_DPS;
  params->turn_settle_ticks = CHASSIS_DEFAULT_TURN_SETTLE_TICKS;
  params->motor_accel = CHASSIS_DEFAULT_MOTOR_ACCEL;
  params->control_period_ms = CHASSIS_DEFAULT_PERIOD_MS;
  params->imu_timeout_ms = CHASSIS_DEFAULT_IMU_TIMEOUT_MS;
  params->uart_timeout_ms = CHASSIS_DEFAULT_UART_TIMEOUT_MS;
}

void Chassis_Init(ChassisController_t *ctrl)
{
  if (ctrl == NULL)
  {
    return;
  }
  (void)memset(ctrl, 0, sizeof(*ctrl));
  ChassisKinematics_GetDefaultConfig(&ctrl->kinematics);
  ChassisControl_GetDefaultParams(&ctrl->params);
}

void Chassis_RequestAbort(ChassisController_t *ctrl)
{
  if (ctrl != NULL)
  {
    ctrl->abort_requested = 1U;
  }
}

void Chassis_StopImmediate(ChassisController_t *ctrl)
{
  uint8_t motor;
  uint8_t sync_ok = 1U;

  (void)ctrl;
  /* Queue synchronized 0xFE stops so all 4 wheels brake at the same instant. */
  for (motor = MOTOR_ID_1; motor <= MOTOR_ID_4; motor++)
  {
    if (Motor_UART_Stop((MotorId_t)motor, 1U) != HAL_OK)
    {
      sync_ok = 0U;
    }
  }
  if ((sync_ok != 0U) && (Motor_UART_StartSyncedBus(MOTOR_ID_1) == HAL_OK))
  {
    return;
  }
  /* Fallback: force immediate per-motor stop if any bus ACK failed. */
  for (motor = MOTOR_ID_1; motor <= MOTOR_ID_4; motor++)
  {
    (void)Motor_UART_Stop((MotorId_t)motor, 0U);
  }
}

float Chassis_ComputeYawRateCmd(const ChassisControlParams_t *params,
                                float target_yaw_deg,
                                float current_yaw_rel_deg,
                                float gz_clean_dps,
                                float dt_s,
                                float *yaw_err_int_deg_s,
                                uint8_t is_turn_in_place)
{
  float err_deg;
  float i_term = 0.0f;
  float wz;

  if (params == NULL)
  {
    return 0.0f;
  }
  err_deg = Chassis_WrapDeg180(target_yaw_deg - current_yaw_rel_deg);

  if (is_turn_in_place == 0U)
  {
    if ((yaw_err_int_deg_s != NULL) && (dt_s > 0.0f))
    {
      if (fabsf(err_deg) > params->hold_deadband_deg)
      {
        *yaw_err_int_deg_s = Chassis_Clamp(
            *yaw_err_int_deg_s + err_deg * dt_s,
            -params->yaw_i_limit_deg_s, params->yaw_i_limit_deg_s);
      }
      i_term = params->yaw_ki_radps_per_deg_s * (*yaw_err_int_deg_s);
    }
    if ((fabsf(err_deg) <= params->hold_deadband_deg) && (fabsf(i_term) < 1e-4f))
    {
      return 0.0f;
    }
    wz = params->yaw_kp_radps_per_deg * err_deg + i_term -
         params->yaw_kd_radps_per_dps * gz_clean_dps;
    return Chassis_Clamp(wz, -params->max_hold_wz_radps,
                         params->max_hold_wz_radps);
  }

  if (fabsf(err_deg) <= params->turn_tolerance_deg)
  {
    return 0.0f;
  }

  /* Integral separation during turns avoids windup on large 90/180 deg slews. */
  if ((yaw_err_int_deg_s != NULL) && (dt_s > 0.0f))
  {
    if (fabsf(err_deg) <= CHASSIS_TURN_I_ZONE_DEG)
    {
      *yaw_err_int_deg_s = Chassis_Clamp(
          *yaw_err_int_deg_s + err_deg * dt_s,
          -params->yaw_i_limit_deg_s, params->yaw_i_limit_deg_s);
      i_term = params->yaw_ki_radps_per_deg_s * (*yaw_err_int_deg_s);
    }
    else
    {
      *yaw_err_int_deg_s = 0.0f;
    }
  }

  wz = params->yaw_kp_radps_per_deg * err_deg + i_term -
       params->yaw_kd_radps_per_dps * gz_clean_dps;

  /* Overcome roller static friction only if nearly stopped outside window. */
  if ((fabsf(gz_clean_dps) < CHASSIS_STICTION_GZ_DPS) &&
      (fabsf(wz) < params->min_turn_wz_radps))
  {
    wz = (err_deg > 0.0f) ? params->min_turn_wz_radps :
                            -params->min_turn_wz_radps;
  }
  return Chassis_Clamp(wz, -params->max_turn_wz_radps,
                       params->max_turn_wz_radps);
}

static ChassisStatus_t Chassis_SampleWt61(const ChassisController_t *ctrl,
                                          float *raw_yaw_deg,
                                          float *raw_gz_dps,
                                          uint8_t *gz_fresh)
{
  WT61_Sample_t sample;
  uint32_t now_ms;

  WT61_GetSample(&sample);
  now_ms = HAL_GetTick();

  if ((sample.valid & (1U << 2)) == 0U)
  {
    return CHASSIS_ERR_IMU_WAIT;
  }
  if ((uint32_t)(now_ms - sample.updated_ms[2]) > ctrl->params.imu_timeout_ms)
  {
    return CHASSIS_ERR_IMU_TIMEOUT;
  }

  *raw_yaw_deg = (float)sample.raw[2][2] * (180.0f / 32768.0f);
  if (((sample.valid & (1U << 1)) != 0U) &&
      ((uint32_t)(now_ms - sample.updated_ms[1]) <= ctrl->params.imu_timeout_ms))
  {
    *raw_gz_dps = (float)sample.raw[1][2] * (2000.0f / 32768.0f);
    *gz_fresh = 1U;
  }
  else
  {
    *raw_gz_dps = 0.0f;
    *gz_fresh = 0U;
  }
  return CHASSIS_OK;
}

ChassisStatus_t Chassis_CaptureHeadingZero(ChassisController_t *ctrl)
{
  float ref_yaw = 0.0f;
  float sum_yaw_delta = 0.0f;
  float sum_gz = 0.0f;
  uint8_t gz_count = 0U;
  uint8_t sample_idx;
  ChassisStatus_t status;

  if (ctrl == NULL)
  {
    return CHASSIS_ERR_PARAM;
  }
  ctrl->abort_requested = 0U;

  for (sample_idx = 0U; sample_idx < CHASSIS_ZERO_AVG_SAMPLES; sample_idx++)
  {
    float raw_yaw = 0.0f;
    float raw_gz = 0.0f;
    uint8_t gz_fresh = 0U;

    if (ctrl->abort_requested != 0U)
    {
      return CHASSIS_ERR_ABORTED;
    }
    status = Chassis_SampleWt61(ctrl, &raw_yaw, &raw_gz, &gz_fresh);
    if (status != CHASSIS_OK)
    {
      return status;
    }
    if (sample_idx == 0U)
    {
      ref_yaw = raw_yaw;
    }
    else
    {
      sum_yaw_delta += Chassis_WrapDeg180(raw_yaw - ref_yaw);
    }
    if (gz_fresh != 0U)
    {
      sum_gz += raw_gz;
      gz_count++;
    }
    if ((sample_idx + 1U) < CHASSIS_ZERO_AVG_SAMPLES)
    {
      (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CHASSIS_ZERO_SAMPLE_MS));
    }
  }

  ctrl->yaw_zero_deg = Chassis_WrapDeg180(
      ref_yaw + sum_yaw_delta / (float)CHASSIS_ZERO_AVG_SAMPLES);
  ctrl->gz_bias_dps = (gz_count > 0U) ? (sum_gz / (float)gz_count) : 0.0f;
  ctrl->last_yaw_rel_deg = 0.0f;
  ctrl->last_gz_clean_dps = 0.0f;
  ctrl->heading_zero_valid = 1U;
  return CHASSIS_OK;
}

ChassisStatus_t Chassis_UpdateImu(ChassisController_t *ctrl)
{
  float raw_yaw = 0.0f;
  float raw_gz = 0.0f;
  uint8_t gz_fresh = 0U;
  ChassisStatus_t status;

  if (ctrl == NULL)
  {
    return CHASSIS_ERR_PARAM;
  }
  if (ctrl->heading_zero_valid == 0U)
  {
    return Chassis_CaptureHeadingZero(ctrl);
  }
  status = Chassis_SampleWt61(ctrl, &raw_yaw, &raw_gz, &gz_fresh);
  if (status != CHASSIS_OK)
  {
    return status;
  }

  ctrl->last_yaw_rel_deg = Chassis_WrapDeg180(raw_yaw - ctrl->yaw_zero_deg);
  ctrl->last_gz_clean_dps = (gz_fresh != 0U) ?
                            (raw_gz - ctrl->gz_bias_dps) : 0.0f;
  return CHASSIS_OK;
}

static ChassisStatus_t Chassis_EnableWheels(ChassisController_t *ctrl)
{
  uint8_t motor;

  for (motor = MOTOR_ID_1; motor <= MOTOR_ID_4; motor++)
  {
    if (Motor_UART_Enable((MotorId_t)motor, 1U, 0U) != HAL_OK)
    {
      ctrl->fault_motor = motor;
      return CHASSIS_ERR_UART;
    }
  }
  return CHASSIS_OK;
}

static ChassisStatus_t Chassis_ReadWheelCounts(ChassisController_t *ctrl,
                                               int64_t counts[CHASSIS_WHEEL_COUNT])
{
  uint8_t i;

  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    uint8_t motor = (uint8_t)(MOTOR_ID_1 + i);
    if (Motor_UART_ReadEncoderCounts((MotorId_t)motor, &counts[i],
                                     ctrl->params.uart_timeout_ms) != HAL_OK)
    {
      ctrl->fault_motor = motor;
      return CHASSIS_ERR_UART;
    }
  }
  return CHASSIS_OK;
}

/*
 * Compute along-track distance (m) from 4-wheel encoder deltas using absolute
 * per-wheel travel weighted by the unit-direction wheel speeds. This is immune
 * to individual motor Mot_Dir polarity inversions on 0x36 while cancelling +-wz.
 */
static float Chassis_CountsToAlongDist(const ChassisKinematicsConfig_t *kin,
                                       const int64_t start_counts[CHASSIS_WHEEL_COUNT],
                                       const int64_t cur_counts[CHASSIS_WHEEL_COUNT],
                                       float ux,
                                       float uy)
{
  float wheel_circumference_m = (CHASSIS_TWO_PI * kin->wheel_radius_m) /
                                kin->gear_ratio;
  float meters_per_count = wheel_circumference_m / CHASSIS_ENC_COUNTS_PER_REV;
  float w[CHASSIS_WHEEL_COUNT];
  float sum_w = 0.0f;
  float sum_s = 0.0f;
  uint8_t i;

  w[0] = fabsf(ux - uy); /* M1 FL */
  w[1] = fabsf(ux + uy); /* M2 FR */
  w[2] = fabsf(ux - uy); /* M3 RR */
  w[3] = fabsf(ux + uy); /* M4 RL */

  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    int64_t delta = cur_counts[i] - start_counts[i];
    if (w[i] > 1e-3f)
    {
      float abs_s = (float)((delta < 0) ? -delta : delta) * meters_per_count;
      sum_s += abs_s;
      sum_w += w[i];
    }
  }
  return (sum_w > 1e-4f) ? (sum_s / sum_w) : 0.0f;
}

ChassisStatus_t Chassis_EnableDrive(ChassisController_t *ctrl)
{
  if (ctrl == NULL)
  {
    return CHASSIS_ERR_PARAM;
  }
  return Chassis_EnableWheels(ctrl);
}

ChassisStatus_t Chassis_SendTwist(ChassisController_t *ctrl,
                                  const ChassisTwist_t *twist,
                                  uint8_t accel)
{
  ChassisWheelCommand_t cmd;
  uint8_t eff_accel;
  uint8_t i;

  if ((ctrl == NULL) || (twist == NULL))
  {
    return CHASSIS_ERR_PARAM;
  }
  if (!ChassisKinematics_Inverse(&ctrl->kinematics, twist, &cmd))
  {
    return CHASSIS_ERR_PARAM;
  }
  eff_accel = (accel != 0U) ? accel : ctrl->params.motor_accel;
  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    uint8_t motor = (uint8_t)(MOTOR_ID_1 + i);
    if (Motor_UART_SetSpeed((MotorId_t)motor, cmd.dir[i], cmd.speed_rpm[i],
                            eff_accel, 1U) != HAL_OK)
    {
      ctrl->fault_motor = motor;
      return CHASSIS_ERR_UART;
    }
  }
  if (Motor_UART_StartSyncedBus(MOTOR_ID_1) != HAL_OK)
  {
    ctrl->fault_motor = MOTOR_ID_1;
    return CHASSIS_ERR_UART;
  }
  return CHASSIS_OK;
}

static ChassisStatus_t Chassis_ApplyTwist(ChassisController_t *ctrl,
                                          const ChassisTwist_t *twist)
{
  return Chassis_SendTwist(ctrl, twist, ctrl->params.motor_accel);
}

static void Chassis_WaitNextPeriod(uint32_t tick_start_ms, uint16_t period_ms)
{
  uint32_t spent_ms = (uint32_t)(HAL_GetTick() - tick_start_ms);
  uint32_t wait_ms = (spent_ms < (uint32_t)period_ms) ?
                     ((uint32_t)period_ms - spent_ms) : 1U;
  (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
}

ChassisStatus_t Chassis_MoveLinear(ChassisController_t *ctrl,
                                   float dx_m,
                                   float dy_m,
                                   float hold_yaw_deg,
                                   uint32_t timeout_ms)
{
  int64_t start_counts[CHASSIS_WHEEL_COUNT];
  int64_t cur_counts[CHASSIS_WHEEL_COUNT];
  float target_dist;
  float ux;
  float uy;
  uint32_t start_ms;
  ChassisStatus_t status;

  if ((ctrl == NULL) || !isfinite(dx_m) || !isfinite(dy_m) ||
      !isfinite(hold_yaw_deg))
  {
    return CHASSIS_ERR_PARAM;
  }

  ctrl->abort_requested = 0U;
  ctrl->fault_motor = 0U;
  ctrl->yaw_err_int_deg_s = 0.0f;
  target_dist = hypotf(dx_m, dy_m);
  if (target_dist <= ctrl->params.pos_tolerance_m)
  {
    return CHASSIS_OK;
  }
  ux = dx_m / target_dist;
  uy = dy_m / target_dist;

  if (ctrl->heading_zero_valid == 0U)
  {
    status = Chassis_CaptureHeadingZero(ctrl);
    if (status != CHASSIS_OK)
    {
      return status;
    }
  }

  status = Chassis_EnableWheels(ctrl);
  if (status != CHASSIS_OK)
  {
    return status;
  }
  status = Chassis_ReadWheelCounts(ctrl, start_counts);
  if (status != CHASSIS_OK)
  {
    Chassis_StopImmediate(ctrl);
    return status;
  }

  start_ms = HAL_GetTick();
  for (;;)
  {
    uint32_t tick_ms = HAL_GetTick();
    float along_m;
    float rem_along_m;
    float v_cmd;
    ChassisTwist_t twist;

    if (ctrl->abort_requested != 0U)
    {
      Chassis_StopImmediate(ctrl);
      return CHASSIS_ERR_ABORTED;
    }

    status = Chassis_UpdateImu(ctrl);
    if (status != CHASSIS_OK)
    {
      Chassis_StopImmediate(ctrl);
      return status;
    }

    status = Chassis_ReadWheelCounts(ctrl, cur_counts);
    if (status != CHASSIS_OK)
    {
      Chassis_StopImmediate(ctrl);
      return status;
    }

    along_m = Chassis_CountsToAlongDist(&ctrl->kinematics, start_counts,
                                        cur_counts, ux, uy);
    rem_along_m = target_dist - along_m;
    if (rem_along_m <= ctrl->params.pos_tolerance_m)
    {
      Chassis_StopImmediate(ctrl);
      if ((ctrl->abort_requested == 0U) &&
          (Chassis_UpdateImu(ctrl) == CHASSIS_OK) &&
          (fabsf(Chassis_WrapDeg180(hold_yaw_deg - ctrl->last_yaw_rel_deg)) >
           ctrl->params.turn_tolerance_deg))
      {
        status = Chassis_TurnToYaw(ctrl, hold_yaw_deg, CHASSIS_END_TRIM_TIMEOUT);
        if (status == CHASSIS_ERR_ABORTED)
        {
          return status;
        }
      }
      return CHASSIS_OK;
    }

    if ((uint32_t)(HAL_GetTick() - start_ms) >= timeout_ms)
    {
      Chassis_StopImmediate(ctrl);
      return CHASSIS_ERR_TIMEOUT;
    }

    v_cmd = Chassis_Clamp(ctrl->params.linear_kp * rem_along_m,
                          ctrl->params.min_linear_mps,
                          ctrl->params.cruise_speed_mps);
    twist.vx_mps = v_cmd * ux;
    twist.vy_mps = v_cmd * uy;
    twist.wz_radps = Chassis_ComputeYawRateCmd(
        &ctrl->params, hold_yaw_deg, ctrl->last_yaw_rel_deg,
        ctrl->last_gz_clean_dps, (float)ctrl->params.control_period_ms * 0.001f,
        &ctrl->yaw_err_int_deg_s, 0U);

    status = Chassis_ApplyTwist(ctrl, &twist);
    if (status != CHASSIS_OK)
    {
      Chassis_StopImmediate(ctrl);
      return status;
    }

    Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
    if (ctrl->abort_requested != 0U)
    {
      Chassis_StopImmediate(ctrl);
      return CHASSIS_ERR_ABORTED;
    }
  }
}

ChassisStatus_t Chassis_TurnToYaw(ChassisController_t *ctrl,
                                  float target_yaw_deg,
                                  uint32_t timeout_ms)
{
  uint8_t settled_count = 0U;
  uint32_t start_ms;
  ChassisStatus_t status;

  if ((ctrl == NULL) || !isfinite(target_yaw_deg))
  {
    return CHASSIS_ERR_PARAM;
  }

  ctrl->abort_requested = 0U;
  ctrl->fault_motor = 0U;
  ctrl->yaw_err_int_deg_s = 0.0f;

  if (ctrl->heading_zero_valid == 0U)
  {
    status = Chassis_CaptureHeadingZero(ctrl);
    if (status != CHASSIS_OK)
    {
      return status;
    }
  }

  status = Chassis_EnableWheels(ctrl);
  if (status != CHASSIS_OK)
  {
    return status;
  }

  start_ms = HAL_GetTick();
  for (;;)
  {
    uint32_t tick_ms = HAL_GetTick();
    float err_deg;
    ChassisTwist_t twist = {0.0f, 0.0f, 0.0f};

    if (ctrl->abort_requested != 0U)
    {
      Chassis_StopImmediate(ctrl);
      return CHASSIS_ERR_ABORTED;
    }

    status = Chassis_UpdateImu(ctrl);
    if (status != CHASSIS_OK)
    {
      Chassis_StopImmediate(ctrl);
      return status;
    }

    err_deg = Chassis_WrapDeg180(target_yaw_deg - ctrl->last_yaw_rel_deg);
    if ((fabsf(err_deg) <= ctrl->params.turn_tolerance_deg) &&
        (fabsf(ctrl->last_gz_clean_dps) <= ctrl->params.turn_settle_dps))
    {
      settled_count++;
      if (settled_count >= ctrl->params.turn_settle_ticks)
      {
        Chassis_StopImmediate(ctrl);
        return CHASSIS_OK;
      }
    }
    else
    {
      settled_count = 0U;
    }

    if ((uint32_t)(HAL_GetTick() - start_ms) >= timeout_ms)
    {
      Chassis_StopImmediate(ctrl);
      return CHASSIS_ERR_TIMEOUT;
    }

    twist.wz_radps = Chassis_ComputeYawRateCmd(
        &ctrl->params, target_yaw_deg, ctrl->last_yaw_rel_deg,
        ctrl->last_gz_clean_dps, (float)ctrl->params.control_period_ms * 0.001f,
        &ctrl->yaw_err_int_deg_s, 1U);
    status = Chassis_ApplyTwist(ctrl, &twist);
    if (status != CHASSIS_OK)
    {
      Chassis_StopImmediate(ctrl);
      return status;
    }

    Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
    if (ctrl->abort_requested != 0U)
    {
      Chassis_StopImmediate(ctrl);
      return CHASSIS_ERR_ABORTED;
    }
  }
}
