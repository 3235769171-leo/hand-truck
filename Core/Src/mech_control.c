#include "mech_control.h"
#include "motor_control.h"
#include "zdt_y42.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define MECH_EMM_MODE_ABSOLUTE       1U
#define MECH_POLL_INTERVAL_MS        20U
#define MECH_STATUS_TIMEOUT_MS       50U
#define MECH_POS_EPSILON             0.05f
#define MECH_UART_MOVE_RETRIES       6U
#define MECH_UART_CMD_RETRIES        5U
#define MECH_UART_STATUS_MAX_ERRS    10U
#define MECH_STEP_SETTLE_GAP_MS      20U
#define MECH_SETTLE_CHECK_START_MS   600U
#define MECH_SETTLE_CHECK_STEP_MS    100U
#define MECH_SETTLE_MOTION_COUNTS    40LL
#define MECH_SETTLE_HITS_REQUIRED    2U
#define MECH_ROUGH_ENCODER_TOL_MM    2.5f
#define MECH_ROUGH_LIFT_SPEED_RPM    150U

static const MotorId_t mech_motors[MECH_AXIS_COUNT] =
{
  MOTOR_ID_5, /* Pan */
  MOTOR_ID_6, /* Lift */
  MOTOR_ID_7  /* Horizontal extension */
};

static uint8_t Mech_IsConfigValid(const MechConfig_t *config)
{
  uint8_t i;

  if (config == NULL)
  {
    return 0U;
  }
  if (!isfinite(config->pulses_per_rev) || (config->pulses_per_rev <= 0.0f) ||
      !isfinite(config->pan_gear_ratio) || (config->pan_gear_ratio <= 0.0f) ||
      !isfinite(config->lift_mm_per_rev) || (config->lift_mm_per_rev <= 0.0f) ||
      !isfinite(config->ext_mm_per_rev) || (config->ext_mm_per_rev <= 0.0f) ||
      !isfinite(config->pan_min_deg) || !isfinite(config->pan_max_deg) ||
      (config->pan_min_deg > 0.0f) || (config->pan_max_deg < 0.0f) ||
      !isfinite(config->lift_min_mm) || !isfinite(config->lift_max_mm) ||
      (config->lift_min_mm < 0.0f) ||
      (config->lift_max_mm <= config->lift_min_mm) ||
      !isfinite(config->ext_max_mm) || (config->ext_max_mm <= 0.0f) ||
      !isfinite(config->safe_turn_lift_mm) ||
      (config->safe_turn_lift_mm < config->lift_min_mm) ||
      (config->safe_turn_lift_mm > config->lift_max_mm) ||
      !isfinite(config->safe_retract_ext_mm) ||
      (config->safe_retract_ext_mm < 0.0f) ||
      !isfinite(config->safe_turn_ext_mm) ||
      (config->safe_turn_ext_mm < config->safe_retract_ext_mm) ||
      (config->safe_turn_ext_mm > config->ext_max_mm) ||
      !isfinite(config->pan_turn_deadband_deg) ||
      (config->pan_turn_deadband_deg < 0.0f) ||
      !isfinite(config->rear_zone_abs_deg) ||
      (config->rear_zone_abs_deg < 0.0f) ||
      !isfinite(config->rear_min_lift_mm) ||
      (config->rear_min_lift_mm < config->lift_min_mm) ||
      (config->rear_min_lift_mm > config->lift_max_mm))
  {
    return 0U;
  }
  for (i = 0U; i < MECH_AXIS_COUNT; i++)
  {
    if ((config->speed_rpm[i] == 0U) || (config->accel[i] == 0U))
    {
      return 0U;
    }
  }
  return 1U;
}

static MechStatus_t Mech_CheckPoseLimits(const MechConfig_t *config,
                                         const MechPose_t *pose)
{
  if ((pose == NULL) || !isfinite(pose->pan_deg) ||
      !isfinite(pose->lift_mm) || !isfinite(pose->ext_mm))
  {
    return MECH_ERR_INVALID_ARG;
  }
  if ((pose->pan_deg < config->pan_min_deg) ||
      (pose->pan_deg > config->pan_max_deg) ||
      (pose->lift_mm < config->lift_min_mm) ||
      (pose->lift_mm > config->lift_max_mm) ||
      (pose->ext_mm < MECH_EXT_MIN_MM) ||
      (pose->ext_mm > config->ext_max_mm))
  {
    return MECH_ERR_OUT_OF_RANGE;
  }
  if ((fabsf(pose->pan_deg) >= config->rear_zone_abs_deg) &&
      (pose->lift_mm < config->rear_min_lift_mm))
  {
    return MECH_ERR_REAR_LOW_COLLISION;
  }
  return MECH_OK;
}

void Mech_GetDefaultConfig(MechConfig_t *config)
{
  if (config == NULL)
  {
    return;
  }
  config->pulses_per_rev = MECH_DEFAULT_PULSES_PER_REV;
  config->pan_gear_ratio = MECH_DEFAULT_PAN_GEAR_RATIO;
  config->lift_mm_per_rev = MECH_DEFAULT_LIFT_MM_PER_REV;
  config->ext_mm_per_rev = MECH_DEFAULT_EXT_MM_PER_REV;
  config->pan_min_deg = MECH_PAN_MIN_DEG;
  config->pan_max_deg = MECH_PAN_MAX_DEG;
  config->lift_min_mm = MECH_LIFT_MIN_MM;
  config->lift_max_mm = MECH_LIFT_MAX_MM;
  config->ext_max_mm = MECH_EXT_MAX_MM;
  config->safe_turn_lift_mm = MECH_SAFE_TURN_LIFT_MM;
  config->safe_retract_ext_mm = MECH_SAFE_RETRACT_EXT_MM;
  config->safe_turn_ext_mm = MECH_SAFE_TURN_EXT_MM;
  config->pan_turn_deadband_deg = MECH_PAN_TURN_DEADBAND_DEG;
  config->rear_zone_abs_deg = MECH_REAR_ZONE_ABS_DEG;
  config->rear_min_lift_mm = MECH_REAR_MIN_LIFT_MM;
  config->speed_rpm[0] = MECH_DEFAULT_PAN_SPEED_RPM;
  config->speed_rpm[1] = MECH_DEFAULT_LIFT_SPEED_RPM;
  config->speed_rpm[2] = MECH_DEFAULT_EXT_SPEED_RPM;
  config->accel[0] = MECH_DEFAULT_PAN_ACCEL;
  config->accel[1] = MECH_DEFAULT_LIFT_ACCEL;
  config->accel[2] = MECH_DEFAULT_EXT_ACCEL;
}

MechStatus_t Mech_PoseToStep(const MechConfig_t *config,
                             const MechPose_t *pose,
                             MechStep_t *step)
{
  float pulses_per_deg;
  float drop_from_top_mm;
  uint32_t pan_pulses;
  MechStatus_t status;

  if (step != NULL)
  {
    (void)memset(step, 0, sizeof(*step));
  }
  if (!Mech_IsConfigValid(config) || (step == NULL))
  {
    return MECH_ERR_INVALID_ARG;
  }
  status = Mech_CheckPoseLimits(config, pose);
  if (status != MECH_OK)
  {
    return status;
  }

  pulses_per_deg = (config->pulses_per_rev * config->pan_gear_ratio) / 360.0f;
  pan_pulses = (uint32_t)(fabsf(pose->pan_deg) * pulses_per_deg + 0.5f);

  step->pose = *pose;
  /* M5: +pan_deg (CCW/left) is dir 1; -pan_deg (CW/right) is dir 0. */
  step->pulses[0] = pan_pulses;
  step->dir[0] = ((pan_pulses == 0U) || (pose->pan_deg >= 0.0f)) ? 1U : 0U;

  /* M6: Zero is at TOP (lift_max_mm); lowering uses calibrated dir 0. */
  drop_from_top_mm = config->lift_max_mm - pose->lift_mm;
  step->pulses[1] = (uint32_t)((drop_from_top_mm * config->pulses_per_rev) /
                               config->lift_mm_per_rev + 0.5f);
  step->dir[1] = 0U;

  /* M7: Zero is fully retracted (0 mm); extending uses calibrated dir 1. */
  step->pulses[2] = (uint32_t)((pose->ext_mm * config->pulses_per_rev) /
                               config->ext_mm_per_rev + 0.5f);
  step->dir[2] = 1U;
  return MECH_OK;
}

MechStatus_t Mech_PlanSafeMove(const MechConfig_t *config,
                               const MechPose_t *current,
                               const MechPose_t *target,
                               uint8_t lidar_retracted,
                               MechPlan_t *plan)
{
  MechStatus_t status;
  float pan_delta;

  if (plan != NULL)
  {
    (void)memset(plan, 0, sizeof(*plan));
  }
  if (!Mech_IsConfigValid(config) || (current == NULL) || (plan == NULL))
  {
    return MECH_ERR_INVALID_ARG;
  }
  if (!isfinite(current->pan_deg) || !isfinite(current->lift_mm) ||
      !isfinite(current->ext_mm) ||
      (current->pan_deg < config->pan_min_deg) ||
      (current->pan_deg > config->pan_max_deg) ||
      (current->lift_mm < config->lift_min_mm) ||
      (current->lift_mm > config->lift_max_mm) ||
      (current->ext_mm < MECH_EXT_MIN_MM) ||
      (current->ext_mm > config->ext_max_mm))
  {
    return MECH_ERR_OUT_OF_RANGE;
  }
  status = Mech_CheckPoseLimits(config, target);
  if (status != MECH_OK)
  {
    return status;
  }

  pan_delta = fabsf(target->pan_deg - current->pan_deg);
  if ((pan_delta > config->pan_turn_deadband_deg) ||
      (fabsf(target->pan_deg) >= config->rear_zone_abs_deg))
  {
    if (lidar_retracted == 0U)
    {
      return MECH_ERR_LIDAR_EXTENDED;
    }
  }

  if (pan_delta <= config->pan_turn_deadband_deg)
  {
    status = Mech_PoseToStep(config, target, &plan->steps[0]);
    if (status == MECH_OK)
    {
      plan->step_count = 1U;
    }
    return status;
  }

  {
    float safe_lift = current->lift_mm;
    float turn_ext;
    uint8_t count = 0U;
    MechPose_t waypoint;

    if (target->lift_mm > safe_lift)
    {
      safe_lift = target->lift_mm;
    }
    if (config->safe_turn_lift_mm > safe_lift)
    {
      safe_lift = config->safe_turn_lift_mm;
    }

    /*
     * Allow M7 to move directly to target.ext_mm while M6 rises whenever
     * target.ext_mm is within safe_turn_ext_mm; otherwise retract to
     * safe_retract_ext_mm before rotating pan.
     */
    if (target->ext_mm <= config->safe_turn_ext_mm)
    {
      turn_ext = target->ext_mm;
    }
    else if (current->ext_mm > config->safe_turn_ext_mm)
    {
      turn_ext = config->safe_retract_ext_mm;
    }
    else
    {
      turn_ext = current->ext_mm;
    }

    if ((current->ext_mm > config->safe_turn_ext_mm) ||
        (current->lift_mm < config->safe_turn_lift_mm) ||
        (fabsf(turn_ext - current->ext_mm) > MECH_POS_EPSILON))
    {
      waypoint.pan_deg = current->pan_deg;
      waypoint.lift_mm = safe_lift;
      waypoint.ext_mm = turn_ext;
      status = Mech_PoseToStep(config, &waypoint, &plan->steps[count++]);
      if (status != MECH_OK)
      {
        return status;
      }
    }

    waypoint.pan_deg = target->pan_deg;
    waypoint.lift_mm = safe_lift;
    waypoint.ext_mm = turn_ext;
    status = Mech_PoseToStep(config, &waypoint, &plan->steps[count++]);
    if (status != MECH_OK)
    {
      return status;
    }

    if ((fabsf(target->lift_mm - safe_lift) > MECH_POS_EPSILON) ||
        (fabsf(target->ext_mm - turn_ext) > MECH_POS_EPSILON))
    {
      status = Mech_PoseToStep(config, target, &plan->steps[count++]);
      if (status != MECH_OK)
      {
        return status;
      }
    }

    plan->step_count = count;
  }
  return MECH_OK;
}

void Mech_Init(MechController_t *ctrl)
{
  if (ctrl == NULL)
  {
    return;
  }
  (void)memset(ctrl, 0, sizeof(*ctrl));
  Mech_GetDefaultConfig(&ctrl->config);
  ctrl->current.lift_mm = ctrl->config.lift_max_mm;
  ctrl->lidar_retracted = 1U;
}

void Mech_SetLidarRetracted(MechController_t *ctrl, uint8_t retracted)
{
  if (ctrl != NULL)
  {
    ctrl->lidar_retracted = retracted ? 1U : 0U;
  }
}

void Mech_RequestAbort(MechController_t *ctrl)
{
  if (ctrl != NULL)
  {
    ctrl->abort_requested = 1U;
  }
}

static HAL_StatusTypeDef Mech_ZeroPositionRetry(MotorId_t motor)
{
  uint8_t attempt;
  HAL_StatusTypeDef st = HAL_ERROR;
  for (attempt = 0U; attempt < MECH_UART_CMD_RETRIES; attempt++)
  {
    st = Motor_UART_ZeroPosition(motor);
    if (st == HAL_OK) { return HAL_OK; }
    if ((attempt + 1U) < MECH_UART_CMD_RETRIES) { vTaskDelay(pdMS_TO_TICKS(5U)); }
  }
  return st;
}

static HAL_StatusTypeDef Mech_EnableRetry(MotorId_t motor)
{
  uint8_t attempt;
  HAL_StatusTypeDef st = HAL_ERROR;
  for (attempt = 0U; attempt < MECH_UART_CMD_RETRIES; attempt++)
  {
    st = Motor_UART_Enable(motor, 1U, 0U);
    if (st == HAL_OK) { return HAL_OK; }
    if ((attempt + 1U) < MECH_UART_CMD_RETRIES) { vTaskDelay(pdMS_TO_TICKS(5U)); }
  }
  return st;
}

MechStatus_t Mech_EmergencyStop(MechController_t *ctrl)
{
  uint8_t i;
  MechStatus_t result = MECH_OK;

  if (ctrl != NULL)
  {
    ctrl->homed = 0U;
  }
  /* Hold torque enabled (0xFE stop, never disable) so M6 belt will not drop. */
  for (i = 0U; i < MECH_AXIS_COUNT; i++)
  {
    if ((Motor_UART_Stop(mech_motors[i], 0U) != HAL_OK) &&
        (Motor_UART_Stop(mech_motors[i], 0U) != HAL_OK))
    {
      result = MECH_ERR_UART;
    }
  }
  return result;
}

MechStatus_t Mech_ZeroHereAndEnable(MechController_t *ctrl)
{
  uint8_t i;

  if (ctrl == NULL)
  {
    return MECH_ERR_INVALID_ARG;
  }
  ctrl->homed = 0U;
  ctrl->abort_requested = 0U;
  ctrl->fault_motor = 0U;
  ctrl->fault_flags = 0U;
  for (i = 0U; i < MECH_AXIS_COUNT; i++)
  {
    if (Mech_ZeroPositionRetry(mech_motors[i]) != HAL_OK)
    {
      ctrl->fault_motor = (uint8_t)mech_motors[i];
      return MECH_ERR_UART;
    }
    if (Mech_EnableRetry(mech_motors[i]) != HAL_OK)
    {
      ctrl->fault_motor = (uint8_t)mech_motors[i];
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_UART;
    }
    ctrl->last_pulses[i] = 0U;
  }
  ctrl->last_dir[0] = 1U;
  ctrl->last_dir[1] = 0U;
  ctrl->last_dir[2] = 1U;
  ctrl->current.pan_deg = 0.0f;
  ctrl->current.lift_mm = ctrl->config.lift_max_mm;
  ctrl->current.ext_mm = 0.0f;
  ctrl->homed = 1U;
  return MECH_OK;
}

MechStatus_t Mech_SavePanZeroOrigin(MechController_t *ctrl)
{
  MechStatus_t status;

  if (ctrl == NULL)
  {
    return MECH_ERR_INVALID_ARG;
  }
  /* First lock M6/M7 at top/retracted and enable M5 so nothing drifts. */
  status = Mech_ZeroHereAndEnable(ctrl);
  if (status != MECH_OK)
  {
    return status;
  }
  {
    uint8_t attempt;
    HAL_StatusTypeDef st = HAL_ERROR;
    for (attempt = 0U; attempt < MECH_UART_CMD_RETRIES; attempt++)
    {
      st = Motor_UART_SetZeroOrigin(MOTOR_ID_5, 1U);
      if (st == HAL_OK) { break; }
      if ((attempt + 1U) < MECH_UART_CMD_RETRIES) { vTaskDelay(pdMS_TO_TICKS(5U)); }
    }
    if (st != HAL_OK)
    {
      ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
      return MECH_ERR_UART;
    }
  }
  if (Mech_ZeroPositionRetry(MOTOR_ID_5) != HAL_OK)
  {
    ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
    return MECH_ERR_UART;
  }
  return MECH_OK;
}

MechStatus_t Mech_HomePanAndZeroAll(MechController_t *ctrl,
                                    uint32_t home_timeout_ms)
{
  uint8_t i;
  uint8_t uart_errs = 0U;
  uint32_t waited_ms = 0U;

  if (ctrl == NULL)
  {
    return MECH_ERR_INVALID_ARG;
  }
  ctrl->homed = 0U;
  ctrl->abort_requested = 0U;
  ctrl->fault_motor = 0U;
  ctrl->fault_flags = 0U;

  /* 1. Lock M6 (top) and M7 (retracted) first so the user can let go safely. */
  for (i = 1U; i < MECH_AXIS_COUNT; i++)
  {
    if (Mech_ZeroPositionRetry(mech_motors[i]) != HAL_OK)
    {
      ctrl->fault_motor = (uint8_t)mech_motors[i];
      return MECH_ERR_UART;
    }
    if (Mech_EnableRetry(mech_motors[i]) != HAL_OK)
    {
      ctrl->fault_motor = (uint8_t)mech_motors[i];
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_UART;
    }
    ctrl->last_pulses[i] = 0U;
  }

  /* 2. Enable M5 and trigger single-turn nearest homing (0x9A, mode = 0). */
  if (Mech_EnableRetry(MOTOR_ID_5) != HAL_OK)
  {
    ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
    (void)Mech_EmergencyStop(ctrl);
    return MECH_ERR_UART;
  }
  {
    uint8_t attempt;
    HAL_StatusTypeDef st = HAL_ERROR;
    for (attempt = 0U; attempt < MECH_UART_CMD_RETRIES; attempt++)
    {
      st = Motor_UART_Home(MOTOR_ID_5, 0U, 0U);
      if (st == HAL_OK) { break; }
      if ((attempt + 1U) < MECH_UART_CMD_RETRIES) { vTaskDelay(pdMS_TO_TICKS(5U)); }
    }
    if (st != HAL_OK)
    {
      ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_UART;
    }
  }

  /* 3. Wait for M5 single-turn homing to complete and shaft to settle. */
  vTaskDelay(pdMS_TO_TICKS(50U));
  waited_ms = 50U;
  for (;;)
  {
    uint8_t home_flags = 0U;
    uint8_t motor_flags = 0U;

    if (ctrl->abort_requested != 0U)
    {
      ctrl->abort_requested = 0U;
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_ABORTED;
    }
    if ((Motor_UART_ReadHomeStatus(MOTOR_ID_5, &home_flags,
                                   MECH_STATUS_TIMEOUT_MS) != HAL_OK) ||
        (Motor_UART_ReadStatus(MOTOR_ID_5, &motor_flags,
                               MECH_STATUS_TIMEOUT_MS) != HAL_OK))
    {
      if (++uart_errs >= MECH_UART_STATUS_MAX_ERRS)
      {
        ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
        (void)Mech_EmergencyStop(ctrl);
        return MECH_ERR_UART;
      }
      if (waited_ms >= home_timeout_ms)
      {
        ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
        ctrl->fault_flags = 0xFFU;
        (void)Mech_EmergencyStop(ctrl);
        return MECH_ERR_TIMEOUT;
      }
      vTaskDelay(pdMS_TO_TICKS(30U));
      waited_ms += 30U;
      continue;
    }
    uart_errs = 0U;
    if ((motor_flags & Y42_STATUS_STALL_PROTECT) != 0U)
    {
      ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
      ctrl->fault_flags = motor_flags;
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_MOTOR_STALL;
    }
    if (((home_flags & Y42_HOME_BUSY_OR_FAIL) == 0U) &&
        ((motor_flags & Y42_STATUS_IN_POSITION) != 0U))
    {
      break;
    }
    if (waited_ms >= home_timeout_ms)
    {
      ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
      ctrl->fault_flags = home_flags;
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_TIMEOUT;
    }
    vTaskDelay(pdMS_TO_TICKS(30U));
    waited_ms += 30U;
  }

  if (Mech_ZeroPositionRetry(MOTOR_ID_5) != HAL_OK)
  {
    ctrl->fault_motor = (uint8_t)MOTOR_ID_5;
    (void)Mech_EmergencyStop(ctrl);
    return MECH_ERR_UART;
  }
  ctrl->last_pulses[0] = 0U;
  ctrl->last_dir[0] = 1U;
  ctrl->last_dir[1] = 0U;
  ctrl->last_dir[2] = 1U;
  ctrl->current.pan_deg = 0.0f;
  ctrl->current.lift_mm = ctrl->config.lift_max_mm;
  ctrl->current.ext_mm = 0.0f;
  ctrl->homed = 1U;
  return MECH_OK;
}

static int64_t Mech_AbsI64(int64_t value)
{
  return (value < 0) ? -value : value;
}

static int64_t Mech_AxisSettleTolCounts(const MechConfig_t *config, uint8_t axis)
{
  if (axis == 0U)
  {
    /* 3.0 deg on pan output shaft. */
    return (int64_t)((3.0f * config->pan_gear_ratio / 360.0f) * 65536.0f + 0.5f);
  }
  if (axis == 1U)
  {
    /* 3.5 mm on lift pulley (tolerates minor load droop at top stop). */
    return (int64_t)((3.5f / config->lift_mm_per_rev) * 65536.0f + 0.5f);
  }
  /* 3.5 mm on extension pulley. */
  return (int64_t)((3.5f / config->ext_mm_per_rev) * 65536.0f + 0.5f);
}

static MechStatus_t Mech_ExecuteStep(MechController_t *ctrl,
                                     const MechStep_t *step,
                                     uint32_t timeout_ms)
{
  uint8_t i;
  uint8_t moving_mask = 0U;
  uint8_t arrived_mask = 0U;
  uint8_t prev_dir[MECH_AXIS_COUNT];
  uint32_t prev_pulses[MECH_AXIS_COUNT];
  uint8_t uart_errs[MECH_AXIS_COUNT] = {0U, 0U, 0U};
  uint8_t has_counts[MECH_AXIS_COUNT] = {0U, 0U, 0U};
  uint8_t settle_hits[MECH_AXIS_COUNT] = {0U, 0U, 0U};
  int64_t prev_counts[MECH_AXIS_COUNT] = {0, 0, 0};
  uint32_t waited_ms = 0U;

  if (ctrl->abort_requested != 0U)
  {
    ctrl->abort_requested = 0U;
    (void)Mech_EmergencyStop(ctrl);
    return MECH_ERR_ABORTED;
  }

  for (i = 0U; i < MECH_AXIS_COUNT; i++)
  {
    prev_dir[i] = ctrl->last_dir[i];
    prev_pulses[i] = ctrl->last_pulses[i];
    if ((step->pulses[i] != ctrl->last_pulses[i]) ||
        ((step->pulses[i] != 0U) && (step->dir[i] != ctrl->last_dir[i])))
    {
      uint8_t attempt;
      HAL_StatusTypeDef tx_status = HAL_ERROR;
      /* Absolute position commands are idempotent; retry transient bus glitches. */
      for (attempt = 0U; attempt < MECH_UART_MOVE_RETRIES; attempt++)
      {
        if (ctrl->abort_requested != 0U)
        {
          ctrl->abort_requested = 0U;
          (void)Mech_EmergencyStop(ctrl);
          return MECH_ERR_ABORTED;
        }
        tx_status = Motor_UART_MovePulses(mech_motors[i], step->dir[i],
                                          ctrl->config.speed_rpm[i],
                                          ctrl->config.accel[i],
                                          step->pulses[i],
                                          MECH_EMM_MODE_ABSOLUTE, 0U);
        if (tx_status == HAL_OK)
        {
          break;
        }
        vTaskDelay(pdMS_TO_TICKS(15U));
      }
      if (tx_status != HAL_OK)
      {
        ctrl->fault_motor = (uint8_t)mech_motors[i];
        (void)Mech_EmergencyStop(ctrl);
        return MECH_ERR_UART;
      }
      ctrl->last_dir[i] = step->dir[i];
      ctrl->last_pulses[i] = step->pulses[i];
      moving_mask |= (uint8_t)(1U << i);
    }
  }

  if (moving_mask == 0U)
  {
    ctrl->current = step->pose;
    return MECH_OK;
  }

  for (;;)
  {
    uint8_t pending_motor = 0U;
    uint8_t pending_flags = 0U;

    vTaskDelay(pdMS_TO_TICKS(MECH_POLL_INTERVAL_MS));
    waited_ms += MECH_POLL_INTERVAL_MS;

    if (ctrl->abort_requested != 0U)
    {
      ctrl->abort_requested = 0U;
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_ABORTED;
    }

    for (i = 0U; i < MECH_AXIS_COUNT; i++)
    {
      uint8_t bit = (uint8_t)(1U << i);
      uint8_t flags = 0U;
      if (((moving_mask & bit) == 0U) || ((arrived_mask & bit) != 0U))
      {
        continue;
      }
      if (Motor_UART_ReadStatus(mech_motors[i], &flags,
                                MECH_STATUS_TIMEOUT_MS) != HAL_OK)
      {
        uart_errs[i]++;
        if (uart_errs[i] >= MECH_UART_STATUS_MAX_ERRS)
        {
          ctrl->fault_motor = (uint8_t)mech_motors[i];
          (void)Mech_EmergencyStop(ctrl);
          return MECH_ERR_UART;
        }
        if (pending_motor == 0U)
        {
          pending_motor = (uint8_t)mech_motors[i];
          pending_flags = 0xFFU;
        }
        continue;
      }
      uart_errs[i] = 0U;
      /* Check bit3 (Cgp_TF stall protection) so brief load lag won't abort. */
      if ((flags & Y42_STATUS_STALL_PROTECT) != 0U)
      {
        ctrl->fault_motor = (uint8_t)mech_motors[i];
        ctrl->fault_flags = flags;
        (void)Mech_EmergencyStop(ctrl);
        return MECH_ERR_MOTOR_STALL;
      }
      if ((flags & Y42_STATUS_IN_POSITION) != 0U)
      {
        arrived_mask |= bit;
        continue;
      }
      /* Fallback: if the motor physically settled right at target (e.g. top
       * mechanical stop or minor load friction) without asserting IN_POSITION,
       * confirm via encoder position stability so the arm does not hang. */
      if ((waited_ms >= MECH_SETTLE_CHECK_START_MS) &&
          ((waited_ms % MECH_SETTLE_CHECK_STEP_MS) == 0U) &&
          ((prev_pulses[i] == 0U) || (step->pulses[i] == 0U) ||
           (step->dir[i] == prev_dir[i])))
      {
        int64_t counts = 0;
        if (Motor_UART_ReadEncoderCounts(mech_motors[i], &counts,
                                         MECH_STATUS_TIMEOUT_MS) == HAL_OK)
        {
          int64_t target_counts = (int64_t)(((double)step->pulses[i] * 65536.0) /
                                            (double)ctrl->config.pulses_per_rev + 0.5);
          int64_t err_counts = Mech_AbsI64(Mech_AbsI64(counts) - target_counts);
          int64_t tol_counts = Mech_AxisSettleTolCounts(&ctrl->config, i);
          if (err_counts <= tol_counts)
          {
            if ((has_counts[i] != 0U) &&
                (Mech_AbsI64(counts - prev_counts[i]) <= MECH_SETTLE_MOTION_COUNTS))
            {
              settle_hits[i]++;
              if (settle_hits[i] >= MECH_SETTLE_HITS_REQUIRED)
              {
                arrived_mask |= bit;
                continue;
              }
            }
            else
            {
              settle_hits[i] = 0U;
            }
          }
          else
          {
            settle_hits[i] = 0U;
          }
          prev_counts[i] = counts;
          has_counts[i] = 1U;
        }
      }
      if (pending_motor == 0U)
      {
        pending_motor = (uint8_t)mech_motors[i];
        pending_flags = flags;
      }
    }
    if ((arrived_mask & moving_mask) == moving_mask)
    {
      ctrl->current = step->pose;
      /* Brief post-step settle so braking current/bus noise clears before next axis. */
      vTaskDelay(pdMS_TO_TICKS(MECH_STEP_SETTLE_GAP_MS));
      return MECH_OK;
    }
    if (waited_ms >= timeout_ms)
    {
      ctrl->fault_motor = pending_motor;
      ctrl->fault_flags = pending_flags;
      (void)Mech_EmergencyStop(ctrl);
      return MECH_ERR_TIMEOUT;
    }
  }
}

MechStatus_t Mech_MoveToSafe(MechController_t *ctrl, const MechPose_t *target,
                             uint32_t step_timeout_ms)
{
  MechPlan_t plan;
  MechStatus_t status;
  uint8_t s;

  if (ctrl == NULL)
  {
    return MECH_ERR_INVALID_ARG;
  }
  if (ctrl->homed == 0U)
  {
    return MECH_ERR_NOT_HOMED;
  }
  /* Mech_ExecuteStep must see an abort latched before the first move. */
  ctrl->fault_motor = 0U;
  ctrl->fault_flags = 0U;

  status = Mech_PlanSafeMove(&ctrl->config, &ctrl->current, target,
                             ctrl->lidar_retracted, &plan);
  if (status != MECH_OK)
  {
    return status;
  }

  for (s = 0U; s < plan.step_count; s++)
  {
    status = Mech_ExecuteStep(ctrl, &plan.steps[s], step_timeout_ms);
    if (status != MECH_OK)
    {
      return status;
    }
  }
  return MECH_OK;
}

/* At 45 mm/rev, 4 rpm is 3 mm/s. Limit each absolute command to another
 * 2 mm so a broken UART cannot leave a full-stroke speed command running. */
#define TEACH_SPEED_RPM        4U
#define TEACH_STEP_MM          2.0f
#define TEACH_STEP_TIMEOUT_MS  2000U
#define TEACH_COUNTS_PER_REV   65536.0f

static MechStatus_t Mech_ReadLiftTravelEx(MechController_t *ctrl, float *travel,
                                          uint8_t manual, uint8_t strict_stall)
{
  uint8_t status;
  int64_t counts;
  uint8_t stall_mask = strict_stall ?
      (uint8_t)(Y42_STATUS_STALL_PROTECT | Y42_STATUS_STALLED) :
      (uint8_t)Y42_STATUS_STALL_PROTECT;
  if (Motor_UART_ReadStatus(MOTOR_ID_6, &status, MECH_STATUS_TIMEOUT_MS) != HAL_OK)
  {
    return MECH_ERR_UART;
  }
  if ((status & stall_mask) != 0U)
  {
    ctrl->fault_flags = status;
    return MECH_ERR_MOTOR_STALL;
  }
  if ((status & Y42_STATUS_ENABLED) == 0U ||
      Motor_UART_ReadEncoderCounts(MOTOR_ID_6, &counts, MECH_STATUS_TIMEOUT_MS) != HAL_OK)
  {
    return MECH_ERR_UART;
  }

  /* M6 was zeroed at the top. The encoder polarity depends on motor setup. */
  *travel = fabsf((float)counts) * ctrl->config.lift_mm_per_rev / TEACH_COUNTS_PER_REV;
  if (!isfinite(*travel) || (!manual && *travel > ctrl->config.lift_max_mm - ctrl->config.lift_min_mm + MECH_POS_EPSILON))
  {
    return MECH_ERR_OUT_OF_RANGE;
  }
  return MECH_OK;
}

static MechStatus_t Mech_ReadLiftTravel(MechController_t *ctrl, float *travel, uint8_t manual)
{
  return Mech_ReadLiftTravelEx(ctrl, travel, manual, 1U);
}

static MechStatus_t Mech_ReadLiftTravelRetry(MechController_t *ctrl, float *travel)
{
  uint8_t attempt;
  MechStatus_t st = MECH_ERR_UART;
  for (attempt = 0U; attempt < MECH_UART_MOVE_RETRIES; attempt++)
  {
    st = Mech_ReadLiftTravelEx(ctrl, travel, 1U, 0U);
    if (st != MECH_ERR_UART)
    {
      return st;
    }
    vTaskDelay(pdMS_TO_TICKS(15U));
  }
  return st;
}

static MechStatus_t TeachLiftDrop(MechController_t *ctrl,
                                  const volatile uint8_t *stop_requested,
                                  float *drop_mm, MechDropReport_t report)
{
  MechPose_t target;
  MechStep_t step;
  MechStatus_t status;
  float start, travel, previous, limit, goal;
  const uint8_t manual = report != NULL;
  uint8_t feedback_div = 0U;
  uint32_t waited = 0U;
  uint8_t stable = 0U;

  if (ctrl == NULL || stop_requested == NULL || drop_mm == NULL ||
      !Mech_IsConfigValid(&ctrl->config))
  {
    return MECH_ERR_INVALID_ARG;
  }
  if (!ctrl->homed) { return MECH_ERR_NOT_HOMED; }
  if (manual && (!ctrl->lidar_retracted || !isfinite(ctrl->current.pan_deg) ||
                 !isfinite(ctrl->current.ext_mm) || !isfinite(ctrl->current.lift_mm) ||
                 fabsf(ctrl->current.pan_deg) >= ctrl->config.rear_zone_abs_deg ||
                 fabsf(ctrl->current.ext_mm) > MECH_POS_EPSILON))
  {
    return MECH_ERR_OUT_OF_RANGE;
  }
  target = ctrl->current;
  target.lift_mm = ctrl->config.lift_min_mm;
  status = Mech_PoseToStep(&ctrl->config, &target, &step);
  if (status != MECH_OK) { return status; }
  ctrl->fault_flags = 0U;
  if (ctrl->abort_requested) { goto aborted; }
  if (*stop_requested) { return MECH_ERR_DROP_CANCELLED; }

  limit = ctrl->config.lift_max_mm - ctrl->config.lift_min_mm;
  status = Mech_ReadLiftTravel(ctrl, &start, manual);
  if (status != MECH_OK) { goto fault; }
  if (fabsf(ctrl->config.lift_max_mm - ctrl->current.lift_mm - start) > 0.5f)
  {
    status = MECH_ERR_OUT_OF_RANGE;
    goto fault;
  }

  /* Hold-to-run is supervised by the local key, with one short absolute
   * command outstanding. A release never starts another segment. */
  travel = goal = start;
  while (manual || travel < limit - MECH_POS_EPSILON)
  {
    if (ctrl->abort_requested) { goto aborted; }
    if (*stop_requested) { break; }
    if (travel >= goal - MECH_POS_EPSILON && (manual || goal < limit))
    {
      const uint8_t fine = manual && travel >= 78.0f;
      goal = travel + (fine ? 0.50f : TEACH_STEP_MM);
      if (manual)
      {
        const float pulses = goal * ctrl->config.pulses_per_rev / ctrl->config.lift_mm_per_rev;
        if (!isfinite(pulses) || pulses >= 4294967296.0f || goal <= travel)
        {
          status = MECH_ERR_OUT_OF_RANGE;
          goto fault;
        }
        step.pulses[1] = (uint32_t)(pulses + 0.5f);
        step.dir[1] = 0U;
      }
      else
      {
        if (goal > limit) { goal = limit; }
        target.lift_mm = ctrl->config.lift_max_mm - goal;
        status = Mech_PoseToStep(&ctrl->config, &target, &step);
        if (status != MECH_OK) { goto fault; }
      }
      if (ctrl->abort_requested) { goto aborted; }
      if (*stop_requested) { break; }
      if (Motor_UART_MovePulses(MOTOR_ID_6, step.dir[1], fine ? 1U : TEACH_SPEED_RPM,
                                ctrl->config.accel[1], step.pulses[1],
                                MECH_EMM_MODE_ABSOLUTE, 0U) != HAL_OK)
      {
        status = MECH_ERR_UART;
        goto fault;
      }
      waited = 0U;
    }
    vTaskDelay(pdMS_TO_TICKS(MECH_POLL_INTERVAL_MS));
    waited += MECH_POLL_INTERVAL_MS;
    if (ctrl->abort_requested) { goto aborted; }
    if (*stop_requested) { break; }
    status = Mech_ReadLiftTravel(ctrl, &travel, manual);
    if (status != MECH_OK) { goto fault; }
    if (travel < start - MECH_POS_EPSILON || travel > goal + 0.25f)
    {
      status = MECH_ERR_OUT_OF_RANGE;
      goto fault;
    }
    if (report != NULL && ++feedback_div >= 4U)
    {
      feedback_div = 0U;
      report(travel);
    }
    if (waited >= TEACH_STEP_TIMEOUT_MS)
    {
      status = MECH_ERR_TIMEOUT;
      goto fault;
    }
  }

  /* 0xFE holds torque. Sample AFTER braking, never infer height from time. */
  if (Motor_UART_Stop(MOTOR_ID_6, 0U) != HAL_OK)
  {
    status = MECH_ERR_UART;
    goto fault;
  }
  previous = -1.0f;
  for (waited = 0U; waited < 500U; waited += MECH_POLL_INTERVAL_MS)
  {
    vTaskDelay(pdMS_TO_TICKS(MECH_POLL_INTERVAL_MS));
    if (ctrl->abort_requested) { goto aborted; }
    status = Mech_ReadLiftTravel(ctrl, &travel, manual);
    if (status != MECH_OK) { goto fault; }
    if (travel < start - MECH_POS_EPSILON || travel > goal + 0.25f)
    {
      status = MECH_ERR_OUT_OF_RANGE;
      goto fault;
    }
    stable = (fabsf(previous - travel) <= 0.02f) ? (uint8_t)(stable + 1U) : 0U;
    if (stable >= 2U) { break; }
    previous = travel;
  }
  if (stable < 2U)
  {
    status = MECH_ERR_TIMEOUT;
    goto fault;
  }
  if (ctrl->abort_requested) { goto aborted; }
  if (manual)
  {
    /* A negative legacy coordinate here is a measured distance past 90 mm,
     * never an instruction to the general pose planner. */
    ctrl->current.lift_mm = ctrl->config.lift_max_mm - travel;
    ctrl->last_pulses[1] = (uint32_t)(travel * ctrl->config.pulses_per_rev /
                                     ctrl->config.lift_mm_per_rev + 0.5f);
    ctrl->last_dir[1] = 0U;
    ctrl->fault_motor = 0U;
    report(travel);
    *drop_mm = travel - start;
    return MECH_OK;
  }
  if (travel > limit) { travel = limit; }
  target.lift_mm = ctrl->config.lift_max_mm - travel;
  status = Mech_PoseToStep(&ctrl->config, &target, &step);
  if (status != MECH_OK) { goto fault; }
  ctrl->current.lift_mm = target.lift_mm;
  ctrl->last_pulses[1] = step.pulses[1];
  ctrl->last_dir[1] = step.dir[1];
  ctrl->fault_motor = 0U;
  if (travel >= limit - MECH_POS_EPSILON) { return MECH_ERR_DROP_LIMIT; }
  if (travel <= start + MECH_POS_EPSILON) { return MECH_ERR_DROP_CANCELLED; }
  *drop_mm = travel - start;
  return MECH_OK;

aborted:
  status = MECH_ERR_ABORTED;
fault:
  ctrl->fault_motor = (uint8_t)MOTOR_ID_6;
  (void)Mech_EmergencyStop(ctrl);
  return status;
}

MechStatus_t Mech_TeachLiftDrop(MechController_t *ctrl,
                                const volatile uint8_t *stop_requested,
                                float *drop_mm)
{
  return TeachLiftDrop(ctrl, stop_requested, drop_mm, NULL);
}

MechStatus_t Mech_JogLiftDown(MechController_t *ctrl,
                              const volatile uint8_t *stop_requested,
                              float *drop_mm, MechDropReport_t report)
{
  if (report == NULL) { return MECH_ERR_INVALID_ARG; }
  return TeachLiftDrop(ctrl, stop_requested, drop_mm, report);
}

/* Only M6 may move. Requested travel is either the confirmed rough pickup
 * measurement or zero (return). Never relax the general motion planner. */
MechStatus_t Mech_RoughVertical(MechController_t *ctrl, float target_mm, float measured_mm)
{
  MechStep_t step = {0};
  MechStatus_t st;
  float actual;
  float pulses;
  uint16_t normal_speed;
  if (!ctrl || !Mech_IsConfigValid(&ctrl->config) || !isfinite(target_mm) ||
      !isfinite(measured_mm) || measured_mm < 0.0f || target_mm < 0.0f ||
      target_mm > measured_mm) { return MECH_ERR_INVALID_ARG; }
  if (!ctrl->homed) { return MECH_ERR_NOT_HOMED; }
  if (ctrl->abort_requested) { return MECH_ERR_ABORTED; }
  if (!ctrl->lidar_retracted || !isfinite(ctrl->current.pan_deg) ||
      !isfinite(ctrl->current.ext_mm) || !isfinite(ctrl->current.lift_mm) ||
      fabsf(ctrl->current.pan_deg) >= ctrl->config.rear_zone_abs_deg ||
      fabsf(ctrl->current.ext_mm) > MECH_POS_EPSILON ||
      ctrl->last_pulses[2]) { return MECH_ERR_OUT_OF_RANGE; }
  st = Mech_ReadLiftTravelRetry(ctrl, &actual);
  if (st != MECH_OK) { goto fail; }
  if (fabsf(actual - (ctrl->config.lift_max_mm - ctrl->current.lift_mm)) > MECH_ROUGH_ENCODER_TOL_MM ||
      (target_mm > 0.0f && actual > MECH_ROUGH_ENCODER_TOL_MM) ||
      actual > measured_mm + MECH_ROUGH_ENCODER_TOL_MM)
  {
    st = MECH_ERR_OUT_OF_RANGE;
    goto fail;
  }
  pulses = target_mm * ctrl->config.pulses_per_rev / ctrl->config.lift_mm_per_rev;
  if (!isfinite(pulses) || pulses >= 4294967296.0f) { return MECH_ERR_OUT_OF_RANGE; }
  step.pose = ctrl->current;
  step.pose.lift_mm = ctrl->config.lift_max_mm - target_mm;
  step.dir[0] = ctrl->last_dir[0];
  step.pulses[0] = ctrl->last_pulses[0];
  step.dir[1] = 0U;
  step.pulses[1] = (uint32_t)(pulses + 0.5f);
  step.dir[2] = ctrl->last_dir[2];
  step.pulses[2] = ctrl->last_pulses[2];
  normal_speed = ctrl->config.speed_rpm[1];
  if (normal_speed > MECH_ROUGH_LIFT_SPEED_RPM)
  {
    ctrl->config.speed_rpm[1] = MECH_ROUGH_LIFT_SPEED_RPM;
  }
  st = Mech_ExecuteStep(ctrl, &step, 15000U);
  ctrl->config.speed_rpm[1] = normal_speed;
  if (st != MECH_OK) { return st; }
  if (ctrl->abort_requested) { return MECH_ERR_ABORTED; }
  st = Mech_ReadLiftTravelRetry(ctrl, &actual);
  if (st != MECH_OK) { goto fail; }
  if (fabsf(actual - target_mm) <= MECH_ROUGH_ENCODER_TOL_MM) { return MECH_OK; }
  st = MECH_ERR_OUT_OF_RANGE;
fail:
  ctrl->fault_motor = (uint8_t)MOTOR_ID_6;
  (void)Mech_EmergencyStop(ctrl);
  return st;
}
