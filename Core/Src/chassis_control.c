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
#define CHASSIS_TURN_ACCEL_RADPS2  2.5f
#define CHASSIS_TURN_CENTER_KP     10.0f
#define CHASSIS_TURN_DEADBAND_M    0.0005f
#define CHASSIS_TURN_CORRECTION_MPS 0.035f
#define CHASSIS_TURN_DRIFT_LIMIT_M 0.040f
#define CHASSIS_TURN_START_GAP_M   0.025f
#define CHASSIS_UART_RETRIES       5U
#define CHASSIS_UART_RETRY_MS      3U
#define CHASSIS_UART_FAULT_TICKS   3U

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

static ChassisStatus_t Chassis_SampleWt61(ChassisController_t *ctrl,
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

  ctrl->last_yaw_ms = sample.updated_ms[2];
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
  /* Only accepting a new K3 run clears an abort. Never lose a stop that
   * arrived between two segments or before starting an end trim. */
  if (ctrl->abort_requested) { return CHASSIS_ERR_ABORTED; }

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
    uint8_t attempt;
    HAL_StatusTypeDef st = HAL_ERROR;
    for (attempt = 0U; attempt < CHASSIS_UART_RETRIES; attempt++)
    {
      if (ctrl->abort_requested != 0U)
      {
        return CHASSIS_ERR_ABORTED;
      }
      st = Motor_UART_Enable((MotorId_t)motor, 1U, 0U);
      if (st == HAL_OK)
      {
        break;
      }
      if ((attempt + 1U) < CHASSIS_UART_RETRIES)
      {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CHASSIS_UART_RETRY_MS));
      }
    }
    if (st != HAL_OK)
    {
      ctrl->fault_motor = motor;
      return CHASSIS_ERR_UART;
    }
  }
  return CHASSIS_OK;
}

static ChassisStatus_t Chassis_ReadWheelCounts(ChassisController_t *ctrl,
                                               int64_t counts[CHASSIS_WHEEL_COUNT],
                                               uint32_t *read_ms)
{
  uint8_t i;

  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    uint8_t motor = (uint8_t)(MOTOR_ID_1 + i);
    uint8_t attempt;
    HAL_StatusTypeDef st = HAL_ERROR;
    for (attempt = 0U; attempt < CHASSIS_UART_RETRIES; attempt++)
    {
      if (ctrl->abort_requested != 0U)
      {
        return CHASSIS_ERR_ABORTED;
      }
      st = Motor_UART_ReadEncoderCounts((MotorId_t)motor, &counts[i],
                                        ctrl->params.uart_timeout_ms);
      if (st == HAL_OK)
      {
        break;
      }
      if ((attempt + 1U) < CHASSIS_UART_RETRIES)
      {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CHASSIS_UART_RETRY_MS));
      }
    }
    if (st != HAL_OK)
    {
      ctrl->fault_motor = motor;
      return CHASSIS_ERR_UART;
    }
    if (read_ms != NULL)
    {
      read_ms[i] = HAL_GetTick();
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

  w[0] = fabsf(ux - uy); /* M1 */
  w[1] = fabsf(ux + uy); /* M2 */
  w[2] = fabsf(ux - uy); /* M3 */
  w[3] = fabsf(ux + uy); /* M4 */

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
    uint8_t attempt;
    HAL_StatusTypeDef st = HAL_ERROR;
    for (attempt = 0U; attempt < CHASSIS_UART_RETRIES; attempt++)
    {
      if (ctrl->abort_requested) { return CHASSIS_ERR_ABORTED; }
      st = Motor_UART_SetSpeed((MotorId_t)motor, cmd.dir[i], cmd.speed_rpm[i],
                               eff_accel, 1U);
      if (st == HAL_OK)
      {
        break;
      }
      if ((attempt + 1U) < CHASSIS_UART_RETRIES)
      {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CHASSIS_UART_RETRY_MS));
      }
    }
    if (st != HAL_OK)
    {
      ctrl->fault_motor = motor;
      return CHASSIS_ERR_UART;
    }
  }
  {
    uint8_t attempt;
    HAL_StatusTypeDef st = HAL_ERROR;
    for (attempt = 0U; attempt < CHASSIS_UART_RETRIES; attempt++)
    {
      if (ctrl->abort_requested) { return CHASSIS_ERR_ABORTED; }
      st = Motor_UART_StartSyncedBus(MOTOR_ID_1);
      if (st == HAL_OK)
      {
        break;
      }
      if ((attempt + 1U) < CHASSIS_UART_RETRIES)
      {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CHASSIS_UART_RETRY_MS));
      }
    }
    if (st != HAL_OK)
    {
      ctrl->fault_motor = MOTOR_ID_1;
      return CHASSIS_ERR_UART;
    }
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
  uint8_t uart_fault_ticks = 0U;
  ChassisStatus_t status;

  if ((ctrl == NULL) || !isfinite(dx_m) || !isfinite(dy_m) ||
      !isfinite(hold_yaw_deg))
  {
    return CHASSIS_ERR_PARAM;
  }

  /* Only accepting a new K3 run clears an abort. Never lose a stop that
   * arrived between two segments or before starting an end trim. */
  if (ctrl->abort_requested) { return CHASSIS_ERR_ABORTED; }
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
  status = Chassis_ReadWheelCounts(ctrl, start_counts, NULL);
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

    status = Chassis_ReadWheelCounts(ctrl, cur_counts, NULL);
    if (status == CHASSIS_ERR_UART)
    {
      if (++uart_fault_ticks < CHASSIS_UART_FAULT_TICKS)
      {
        Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
        continue;
      }
      Chassis_StopImmediate(ctrl);
      return status;
    }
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
      if (ctrl->abort_requested != 0U)
      {
        return CHASSIS_ERR_ABORTED;
      }
      status = Chassis_UpdateImu(ctrl);
      if ((status == CHASSIS_OK) &&
          (fabsf(Chassis_WrapDeg180(hold_yaw_deg - ctrl->last_yaw_rel_deg)) >
           ctrl->params.turn_tolerance_deg))
      {
        return Chassis_TurnToYaw(ctrl, hold_yaw_deg, CHASSIS_END_TRIM_TIMEOUT);
      }
      return status;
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
    if (status == CHASSIS_ERR_UART)
    {
      if (++uart_fault_ticks < CHASSIS_UART_FAULT_TICKS)
      {
        Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
        continue;
      }
      Chassis_StopImmediate(ctrl);
      return status;
    }
    if (status != CHASSIS_OK)
    {
      Chassis_StopImmediate(ctrl);
      return status;
    }
    uart_fault_ticks = 0U;

    Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
    if (ctrl->abort_requested != 0U)
    {
      Chassis_StopImmediate(ctrl);
      return CHASSIS_ERR_ABORTED;
    }
  }
}

/* Encoder position reports can have a different polarity from the motor DIR
 * setting. Learn their signs from the initial pure spin, before any correction. */
typedef struct
{
  int64_t counts[CHASSIS_WHEEL_COUNT];
  int8_t sign[CHASSIS_WHEEL_COUNT];
  uint8_t stalled[CHASSIS_WHEEL_COUNT];
  uint32_t sample_ms;
  float speed_mps;
  float yaw_deg;
  float x_m;
  float y_m;
} TurnCenter_t;

static ChassisStatus_t Chassis_UpdateTurnCenter(ChassisController_t *ctrl,
                                                TurnCenter_t *center,
                                                float last_wz)
{
  int64_t counts[CHASSIS_WHEEL_COUNT];
  uint32_t read_ms[CHASSIS_WHEEL_COUNT];
  float rpm[CHASSIS_WHEEL_COUNT];
  ChassisTwist_t measured;
  ChassisStatus_t status;
  const float m_per_count = CHASSIS_TWO_PI * ctrl->kinematics.wheel_radius_m /
      (CHASSIS_ENC_COUNTS_PER_REV * ctrl->kinematics.gear_ratio);
  float shortest = 1.0f;
  float longest = 0.0f;

  /* Use the latest yaw available after the four serial position queries. */
  status = Chassis_ReadWheelCounts(ctrl, counts, read_ms);
  if (status == CHASSIS_OK)
  {
    status = Chassis_UpdateImu(ctrl);
  }
  if (status != CHASSIS_OK)
  {
    return status;
  }
  if ((center->sign[0] == 0) && (last_wz == 0.0f))
  {
    center->sample_ms = read_ms[0];
    center->yaw_deg = ctrl->last_yaw_rel_deg;
    (void)memcpy(center->counts, counts, sizeof(center->counts));
    return CHASSIS_OK;
  }

  /* Use the actual observation interval, including the first few samples
   * collected while identifying encoder polarity. */
  const uint32_t interval_ms = read_ms[0] - center->sample_ms;
  const float dt_s = (float)interval_ms * 0.001f;
  if (interval_ms == 0U)
  {
    return CHASSIS_OK;
  }
  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
  {
    float delta = (float)(counts[i] - center->counts[i]);
    /* Interpolate to the first reply's timestamp. The UART reads are sequential. */
    const uint32_t span = read_ms[i] - center->sample_ms;
    if ((read_ms[i] != read_ms[0]) && (span != 0U))
    {
      delta = roundf(delta * (float)interval_ms / (float)span);
      counts[i] = center->counts[i] + (int64_t)delta;
    }
    const float travel = fabsf(delta) * m_per_count;
    shortest = fminf(shortest, travel);
    longest = fmaxf(longest, travel);
    /* At normal turn speed even the largest correction leaves every wheel
     * moving. Reject a stuck encoder before it causes a false translation. */
    if ((fabsf(last_wz) >= 0.40f) && (travel < 0.0001f))
    {
      if (++center->stalled[i] >= 3U)
      {
        ctrl->fault_motor = (uint8_t)(MOTOR_ID_1 + i);
        ctrl->turn_drift_mm = 0U;
        return CHASSIS_ERR_TURN_DRIFT;
      }
    }
    else
    {
      center->stalled[i] = 0U;
    }
    rpm[i] = delta * (60.0f / (CHASSIS_ENC_COUNTS_PER_REV * dt_s));
  }

  if (center->sign[0] == 0)
  {
    const ChassisTwist_t spin = {0.0f, 0.0f, last_wz};
    ChassisWheelCommand_t expected;
    if (shortest < CHASSIS_TURN_DEADBAND_M)
    {
      /* Keep the original counts until all four have moved past start-up jitter. */
      if (longest > CHASSIS_TURN_START_GAP_M)
      {
        ctrl->fault_motor = 0U;
        ctrl->turn_drift_mm = (uint16_t)(longest * 1000.0f + 0.5f);
        return CHASSIS_ERR_TURN_DRIFT;
      }
      return CHASSIS_OK;
    }
    if (!ChassisKinematics_Inverse(&ctrl->kinematics, &spin, &expected))
    {
      return CHASSIS_ERR_PARAM;
    }
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
      center->sign[i] = (rpm[i] * expected.signed_rpm[i] > 0.0f) ? 1 : -1;
    }
  }

  center->sample_ms = read_ms[0];
  /* Keep the learned signs even when one or more wheels reverse during braking. */
  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
  {
    rpm[i] *= center->sign[i];
    center->counts[i] = counts[i];
  }
  if (!ChassisKinematics_Forward(&ctrl->kinematics, rpm, &measured))
  {
    return CHASSIS_ERR_PARAM;
  }
  center->speed_mps = hypotf(measured.vx_mps, measured.vy_mps);

  /* Express the accumulated position error in the rotating body frame.
   * Split this sample's translation across the two headings. */
  const float step = Chassis_WrapDeg180(ctrl->last_yaw_rel_deg - center->yaw_deg) *
                     (CHASSIS_TWO_PI / 360.0f);
  const float c = cosf(step);
  const float s = sinf(step);
  const float hx = measured.vx_mps * dt_s * 0.5f;
  const float hy = measured.vy_mps * dt_s * 0.5f;
  const float x = center->x_m + hx;
  const float y = center->y_m + hy;
  center->x_m = c * x + s * y + hx;
  center->y_m = c * y - s * x + hy;
  center->yaw_deg = ctrl->last_yaw_rel_deg;
  return CHASSIS_OK;
}

ChassisStatus_t Chassis_TurnToYaw(ChassisController_t *ctrl,
                                  float target_yaw_deg,
                                  uint32_t timeout_ms)
{
  TurnCenter_t center = {0};
  float previous_wz = 0.0f;
  uint8_t settled_count = 0U;
  uint8_t uart_fault_ticks = 0U;
  uint32_t settled_ms = 0U;
  uint32_t start_ms;
  uint32_t prev_ms;
  ChassisStatus_t status;

  if ((ctrl == NULL) || !isfinite(target_yaw_deg))
  {
    return CHASSIS_ERR_PARAM;
  }

  /* Only accepting a new K3 run clears an abort. Never lose a stop that
   * arrived between two segments or before starting an end trim. */
  if (ctrl->abort_requested) { return CHASSIS_ERR_ABORTED; }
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

  start_ms = HAL_GetTick();
  status = Chassis_EnableWheels(ctrl);
  if (status != CHASSIS_OK)
  {
    Chassis_StopImmediate(ctrl);
    return status;
  }
  prev_ms = HAL_GetTick() - ctrl->params.control_period_ms;
  for (;;)
  {
    uint32_t tick_ms = HAL_GetTick();
    ChassisTwist_t twist = {0.0f, 0.0f, 0.0f};
    float err_deg, offset, dt_s, rate_step;

    if (ctrl->abort_requested != 0U)
    {
      status = CHASSIS_ERR_ABORTED;
      break;
    }

    dt_s = Chassis_Clamp((float)(tick_ms - prev_ms) * 0.001f, 0.001f, 0.100f);
    prev_ms = tick_ms;
    status = Chassis_UpdateTurnCenter(ctrl, &center, previous_wz);
    if (status == CHASSIS_ERR_UART)
    {
      if (++uart_fault_ticks < CHASSIS_UART_FAULT_TICKS)
      {
        Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
        continue;
      }
      break;
    }
    if (status != CHASSIS_OK)
    {
      break;
    }
    if (ctrl->abort_requested != 0U)
    {
      status = CHASSIS_ERR_ABORTED;
      break;
    }
    if ((uint32_t)(HAL_GetTick() - start_ms) >= timeout_ms)
    {
      status = CHASSIS_ERR_TIMEOUT;
      break;
    }

    err_deg = Chassis_WrapDeg180(target_yaw_deg - ctrl->last_yaw_rel_deg);
    offset = hypotf(center.x_m, center.y_m);
    if (offset > CHASSIS_TURN_DRIFT_LIMIT_M)
    {
      ctrl->fault_motor = 0U;
      ctrl->turn_drift_mm = (uint16_t)(offset * 1000.0f + 0.5f);
      status = CHASSIS_ERR_TURN_DRIFT;
      break;
    }
    if ((fabsf(err_deg) <= ctrl->params.turn_tolerance_deg) &&
        (fabsf(ctrl->last_gz_clean_dps) <= ctrl->params.turn_settle_dps) &&
        (offset <= ctrl->params.pos_tolerance_m) && (center.speed_mps <= 0.010f))
    {
      /* A repeated WT61 frame is not another settled measurement. */
      if ((settled_count == 0U) || (settled_ms != ctrl->last_yaw_ms))
      {
        settled_ms = ctrl->last_yaw_ms;
        if (++settled_count >= ctrl->params.turn_settle_ticks)
        {
          break;
        }
      }
    }
    else
    {
      settled_count = 0U;
    }

    /* Anticipate one command interval plus half a sample when approaching.
     * Always use the measured yaw (above) to decide when we have arrived. */
    float predicted_yaw = ctrl->last_yaw_rel_deg;
    if (err_deg * ctrl->last_gz_clean_dps > 0.0f)
    {
      const float age_s = (float)(HAL_GetTick() - ctrl->last_yaw_ms) * 0.001f;
      const float advance = ctrl->last_gz_clean_dps * (age_s + 1.5f * dt_s);
      predicted_yaw += Chassis_Clamp(advance, -fabsf(err_deg), fabsf(err_deg));
    }
    twist.wz_radps = Chassis_ComputeYawRateCmd(
        &ctrl->params, target_yaw_deg, predicted_yaw, ctrl->last_gz_clean_dps,
        dt_s, &ctrl->yaw_err_int_deg_s, 1U);
    /* At the 180-degree seam, gyro noise must not reverse the initial spin. */
    if ((fabsf(err_deg) > 177.0f) && (previous_wz * twist.wz_radps < 0.0f))
    {
      twist.wz_radps = -twist.wz_radps;
    }
    /* Ramp up gently. Keep braking and stop commands responsive. */
    rate_step = CHASSIS_TURN_ACCEL_RADPS2 * dt_s;
    twist.wz_radps = Chassis_Clamp(twist.wz_radps, fminf(0.0f, previous_wz) - rate_step,
                                   fmaxf(0.0f, previous_wz) + rate_step);
    previous_wz = twist.wz_radps;
    if (offset > CHASSIS_TURN_DEADBAND_M)
    {
      float gain = fminf(CHASSIS_TURN_CENTER_KP, CHASSIS_TURN_CORRECTION_MPS / offset);
      if (twist.wz_radps != 0.0f)
      {
        /* Keep at least half the spin speed on every wheel during a turn.
         * The largest contribution from translation is |vx| + |vy|. */
        const float k = ctrl->kinematics.half_length_m + ctrl->kinematics.half_width_m;
        const float limit = 0.5f * k * fabsf(twist.wz_radps);
        gain = fminf(gain, limit / (fabsf(center.x_m) + fabsf(center.y_m)));
      }
      twist.vx_mps = -gain * center.x_m;
      twist.vy_mps = -gain * center.y_m;
    }

    status = Chassis_ApplyTwist(ctrl, &twist);
    if (status == CHASSIS_ERR_UART)
    {
      if (++uart_fault_ticks < CHASSIS_UART_FAULT_TICKS)
      {
        Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
        continue;
      }
      break;
    }
    if (status != CHASSIS_OK)
    {
      break;
    }
    uart_fault_ticks = 0U;
    Chassis_WaitNextPeriod(tick_ms, ctrl->params.control_period_ms);
  }
  Chassis_StopImmediate(ctrl);
  return status;
}
