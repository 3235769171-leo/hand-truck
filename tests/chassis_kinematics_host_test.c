#include "chassis_kinematics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void AssertNear(float actual, float expected, float tol)
{
  assert(fabsf(actual - expected) <= tol);
}

int main(void)
{
  ChassisKinematicsConfig_t cfg;
  ChassisTwist_t twist;
  ChassisTwist_t recovered;
  ChassisWheelCommand_t cmd;

  ChassisKinematics_GetDefaultConfig(&cfg);
  AssertNear(cfg.wheel_radius_m, 0.038f, 1e-6f);
  AssertNear(cfg.half_length_m, 0.10875f, 1e-6f);
  AssertNear(cfg.half_width_m, 0.105f, 1e-6f);
  AssertNear(cfg.gear_ratio, 1.0f, 1e-6f);

  /* 1. Pure strafe right (-y): must match hardware-verified {0, 1, 0, 0}. */
  twist.vx_mps = 0.0f;
  twist.vy_mps = -0.318348f; /* ~80 RPM for D=76mm */
  twist.wz_radps = 0.0f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 1U);
  assert(cmd.saturated == 0U);
  assert(cmd.dir[0] == 0U && cmd.dir[1] == 1U &&
         cmd.dir[2] == 0U && cmd.dir[3] == 0U);
  assert(cmd.speed_rpm[0] == 80U && cmd.speed_rpm[1] == 80U &&
         cmd.speed_rpm[2] == 80U && cmd.speed_rpm[3] == 80U);

  /* 2. Pure strafe left (+y): must match {1, 0, 1, 1}. */
  twist.vy_mps = 0.318348f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 1U);
  assert(cmd.dir[0] == 1U && cmd.dir[1] == 0U &&
         cmd.dir[2] == 1U && cmd.dir[3] == 1U);
  assert(cmd.speed_rpm[0] == 80U && cmd.speed_rpm[1] == 80U &&
         cmd.speed_rpm[2] == 80U && cmd.speed_rpm[3] == 80U);

  /* 3. Pure forward (+x): all wheels positive -> forward_dir_bits {0,0,0,1}. */
  twist.vx_mps = 0.5f;
  twist.vy_mps = 0.0f;
  twist.wz_radps = 0.0f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 1U);
  assert(cmd.saturated == 0U);
  assert(cmd.dir[0] == 0U && cmd.dir[1] == 0U &&
         cmd.dir[2] == 0U && cmd.dir[3] == 1U);
  /* 0.5 / (pi * 0.076) * 60 = 125.649 RPM -> 126 */
  assert(cmd.speed_rpm[0] == 126U && cmd.speed_rpm[1] == 126U &&
         cmd.speed_rpm[2] == 126U && cmd.speed_rpm[3] == 126U);

  /* Reverse (+x inverted) must change all four direction bits. */
  twist.vx_mps = -0.5f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 1U);
  assert(cmd.dir[0] == 1U && cmd.dir[1] == 1U &&
         cmd.dir[2] == 1U && cmd.dir[3] == 0U);

  /* Wheel order FL, RL, RR, FR. Both left wheels reverse for a CCW turn. */
  for (int sign = -1; sign <= 1; sign += 2)
  {
    const uint8_t ccw_dir[4] = {1U, 1U, 0U, 1U};
    const float wheel_rpm = 60.0f * 0.21375f / (3.14159265f * 0.076f) * sign;
    const float measured[4] = {-wheel_rpm, -wheel_rpm, wheel_rpm, wheel_rpm};
    twist.vx_mps = 0.0f;
    twist.vy_mps = 0.0f;
    twist.wz_radps = (float)sign;
    assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd));
    for (int i = 0; i < 4; ++i)
    {
      assert(cmd.dir[i] == (ccw_dir[i] ^ (sign < 0)));
      assert(cmd.speed_rpm[i] == 54U);
      AssertNear(cmd.signed_rpm[i], measured[i], 1e-5f);
    }
    /* Use analytically computed input, independent of the inverse output. */
    assert(ChassisKinematics_Forward(&cfg, measured, &recovered));
    AssertNear(recovered.vx_mps, 0.0f, 1e-6f);
    AssertNear(recovered.vy_mps, 0.0f, 1e-6f);
    AssertNear(recovered.wz_radps, (float)sign, 1e-6f);
  }

  /* 5. Combined motion + Forward(Inverse(twist)) round-trip. */
  twist.vx_mps = 0.35f;
  twist.vy_mps = -0.20f;
  twist.wz_radps = 0.75f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 1U);
  assert(cmd.saturated == 0U);
  assert(ChassisKinematics_Forward(&cfg, cmd.signed_rpm, &recovered) == 1U);
  AssertNear(recovered.vx_mps, twist.vx_mps, 1e-5f);
  AssertNear(recovered.vy_mps, twist.vy_mps, 1e-5f);
  AssertNear(recovered.wz_radps, twist.wz_radps, 1e-5f);

  /* 6. Proportional saturation preserves motion direction ratios. */
  twist.vx_mps = 2.0f;
  twist.vy_mps = 1.0f;
  twist.wz_radps = 2.0f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 1U);
  assert(cmd.saturated == 1U);
  assert(cmd.speed_rpm[3] == 300U); /* M4 has max magnitude vx + vy + K*wz */
  assert(ChassisKinematics_Forward(&cfg, cmd.signed_rpm, &recovered) == 1U);
  AssertNear(recovered.vy_mps / recovered.vx_mps,
             twist.vy_mps / twist.vx_mps, 1e-5f);
  AssertNear(recovered.wz_radps / recovered.vx_mps,
             twist.wz_radps / twist.vx_mps, 1e-5f);

  /* 7. Zero command and invalid inputs (NaN / Inf / bad config). */
  twist.vx_mps = 0.0f;
  twist.vy_mps = 0.0f;
  twist.wz_radps = 0.0f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 1U);
  assert(cmd.speed_rpm[0] == 0U && cmd.speed_rpm[1] == 0U &&
         cmd.speed_rpm[2] == 0U && cmd.speed_rpm[3] == 0U);

  twist.vx_mps = NAN;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 0U);
  assert(cmd.speed_rpm[0] == 0U);

  cfg.wheel_radius_m = 0.0f;
  twist.vx_mps = 0.1f;
  assert(ChassisKinematics_Inverse(&cfg, &twist, &cmd) == 0U);

  puts("Chassis kinematics: X-type inverse/forward, dir bits, proportional saturation and validation passed");
  return 0;
}
