#include "chassis_kinematics.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define CHASSIS_TWO_PI 6.28318530717958647692f

static uint8_t ChassisKinematics_IsConfigValid(
    const ChassisKinematicsConfig_t *config)
{
  if (config == NULL)
  {
    return 0U;
  }
  if (!isfinite(config->wheel_radius_m) || (config->wheel_radius_m <= 0.0f) ||
      !isfinite(config->half_length_m) || (config->half_length_m < 0.0f) ||
      !isfinite(config->half_width_m) || (config->half_width_m < 0.0f) ||
      ((config->half_length_m + config->half_width_m) <= 0.0f) ||
      !isfinite(config->gear_ratio) || (config->gear_ratio <= 0.0f) ||
      !isfinite(config->max_wheel_rpm) || (config->max_wheel_rpm <= 0.0f) ||
      (config->max_wheel_rpm > CHASSIS_EMM_PROTOCOL_MAX_RPM))
  {
    return 0U;
  }
  return 1U;
}

void ChassisKinematics_GetDefaultConfig(ChassisKinematicsConfig_t *config)
{
  if (config == NULL)
  {
    return;
  }
  config->wheel_radius_m = CHASSIS_WHEEL_RADIUS_M;
  config->half_length_m = CHASSIS_HALF_L_M;
  config->half_width_m = CHASSIS_HALF_W_M;
  config->gear_ratio = CHASSIS_GEAR_RATIO;
  config->max_wheel_rpm = CHASSIS_DEFAULT_MAX_WHEEL_RPM;
  /*
   * Hardware-verified on top-view X-type rollers:
   *   Forward (+x): dir {0, 0, 0, 1}
   *   Left    (+y): dir {1, 0, 1, 1} (matches README)
   *   Right   (-y): dir {0, 1, 0, 0} (matches README)
   *   CCW    (+wz): dir {1, 0, 0, 0} (verified by 3/4 +90 deg turn)
   */
  config->forward_dir_bits[0] = 0U; /* M1: FL */
  config->forward_dir_bits[1] = 0U; /* M2: FR */
  config->forward_dir_bits[2] = 0U; /* M3: RR */
  config->forward_dir_bits[3] = 1U; /* M4: RL */
}

uint8_t ChassisKinematics_Inverse(const ChassisKinematicsConfig_t *config,
                                  const ChassisTwist_t *twist,
                                  ChassisWheelCommand_t *command)
{
  float k;
  float mps_to_rpm;
  float wheel_mps[CHASSIS_WHEEL_COUNT];
  float max_abs_rpm = 0.0f;
  float scale = 1.0f;
  uint8_t i;

  if (command != NULL)
  {
    (void)memset(command, 0, sizeof(*command));
  }
  if (!ChassisKinematics_IsConfigValid(config) || (twist == NULL) ||
      (command == NULL))
  {
    return 0U;
  }
  if (!isfinite(twist->vx_mps) || !isfinite(twist->vy_mps) ||
      !isfinite(twist->wz_radps))
  {
    return 0U;
  }

  k = config->half_length_m + config->half_width_m;
  mps_to_rpm = (60.0f * config->gear_ratio) /
               (CHASSIS_TWO_PI * config->wheel_radius_m);

  /* Top-view X-type mecanum inverse kinematics (ROS2 REP-103, +wz = CCW). */
  wheel_mps[0] = twist->vx_mps - twist->vy_mps - k * twist->wz_radps; /* M1 FL */
  wheel_mps[1] = twist->vx_mps + twist->vy_mps + k * twist->wz_radps; /* M2 FR */
  wheel_mps[2] = twist->vx_mps - twist->vy_mps + k * twist->wz_radps; /* M3 RR */
  wheel_mps[3] = twist->vx_mps + twist->vy_mps - k * twist->wz_radps; /* M4 RL */

  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    float rpm = wheel_mps[i] * mps_to_rpm;
    float abs_rpm = fabsf(rpm);
    command->signed_rpm[i] = rpm;
    if (abs_rpm > max_abs_rpm)
    {
      max_abs_rpm = abs_rpm;
    }
  }

  if (max_abs_rpm > config->max_wheel_rpm)
  {
    scale = config->max_wheel_rpm / max_abs_rpm;
    command->saturated = 1U;
  }

  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    float scaled_rpm = command->signed_rpm[i] * scale;
    float abs_rpm = fabsf(scaled_rpm);
    uint8_t fwd_bit = config->forward_dir_bits[i] ? 1U : 0U;
    uint16_t rounded = (uint16_t)(abs_rpm + 0.5f);

    command->signed_rpm[i] = scaled_rpm;
    command->speed_rpm[i] = rounded;
    if (rounded == 0U)
    {
      command->dir[i] = fwd_bit;
    }
    else if (scaled_rpm >= 0.0f)
    {
      command->dir[i] = fwd_bit;
    }
    else
    {
      command->dir[i] = (uint8_t)(fwd_bit ^ 1U);
    }
  }

  return 1U;
}

uint8_t ChassisKinematics_Forward(const ChassisKinematicsConfig_t *config,
                                  const float wheel_rpm[CHASSIS_WHEEL_COUNT],
                                  ChassisTwist_t *twist)
{
  float k;
  float rpm_to_mps;
  float v[CHASSIS_WHEEL_COUNT];
  uint8_t i;

  if (twist != NULL)
  {
    (void)memset(twist, 0, sizeof(*twist));
  }
  if (!ChassisKinematics_IsConfigValid(config) || (wheel_rpm == NULL) ||
      (twist == NULL))
  {
    return 0U;
  }

  k = config->half_length_m + config->half_width_m;
  rpm_to_mps = (CHASSIS_TWO_PI * config->wheel_radius_m) /
               (60.0f * config->gear_ratio);

  for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++)
  {
    if (!isfinite(wheel_rpm[i]))
    {
      return 0U;
    }
    v[i] = wheel_rpm[i] * rpm_to_mps;
  }

  twist->vx_mps = 0.25f * (v[0] + v[1] + v[2] + v[3]);
  twist->vy_mps = 0.25f * (-v[0] + v[1] - v[2] + v[3]);
  twist->wz_radps = (-v[0] + v[1] + v[2] - v[3]) / (4.0f * k);
  return 1U;
}
