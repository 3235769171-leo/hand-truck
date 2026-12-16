#ifndef __CHASSIS_KINEMATICS_H
#define __CHASSIS_KINEMATICS_H

#include <stdint.h>

/*
 * Body frame: +x forward, +y left, +wz counter-clockwise.
 * Wheel arrays use motor address order M1..M4. Viewed from above:
 *              front (+x)
 *   left (+y)  M1     M4   right
 *              M2     M3
 * Emm DIR bits in address order, with M4 wired for forward = 1:
 *   forward 0001, reverse 1110, strafe left 1011, strafe right 0100.
 *   centre turn left 1101, centre turn right 0010.
 */
#define CHASSIS_WHEEL_COUNT           4U
#define CHASSIS_WHEEL_DIAMETER_M      0.076f
#define CHASSIS_WHEEL_RADIUS_M        (CHASSIS_WHEEL_DIAMETER_M * 0.5f)
#define CHASSIS_WHEELBASE_L_M         0.2175f
#define CHASSIS_TRACK_WIDTH_W_M       0.210f
#define CHASSIS_HALF_L_M              (CHASSIS_WHEELBASE_L_M * 0.5f)
#define CHASSIS_HALF_W_M              (CHASSIS_TRACK_WIDTH_W_M * 0.5f)
#define CHASSIS_GEAR_RATIO            1.0f

/* Safe default cap for 76 mm direct-drive wheels (~1.19 m/s at 300 RPM). */
#define CHASSIS_DEFAULT_MAX_WHEEL_RPM 300.0f
#define CHASSIS_EMM_PROTOCOL_MAX_RPM  3000.0f

typedef struct
{
  float wheel_radius_m;
  float half_length_m;
  float half_width_m;
  float gear_ratio;
  float max_wheel_rpm;
  /* Direction bit (0 or 1) that drives each wheel forward (+x), order M1..M4. */
  uint8_t forward_dir_bits[CHASSIS_WHEEL_COUNT];
} ChassisKinematicsConfig_t;

typedef struct
{
  float vx_mps;
  float vy_mps;
  float wz_radps;
} ChassisTwist_t;

typedef struct
{
  /* Signed wheel speeds in RPM (+ pushes car forward), order M1..M4. */
  float signed_rpm[CHASSIS_WHEEL_COUNT];
  /* ZDT Emm direction bits (0 or 1) and rounded RPM commands, order M1..M4. */
  uint8_t dir[CHASSIS_WHEEL_COUNT];
  uint16_t speed_rpm[CHASSIS_WHEEL_COUNT];
  /* 1 if proportional scaling was applied to respect max_wheel_rpm. */
  uint8_t saturated;
} ChassisWheelCommand_t;

void ChassisKinematics_GetDefaultConfig(ChassisKinematicsConfig_t *config);

/*
 * Inverse kinematics: target body twist -> 4-wheel RPM and Emm direction bits.
 * Returns 1 on success, 0 if arguments or config are invalid.
 */
uint8_t ChassisKinematics_Inverse(const ChassisKinematicsConfig_t *config,
                                  const ChassisTwist_t *twist,
                                  ChassisWheelCommand_t *command);

/*
 * Forward kinematics: signed wheel RPMs (+ pushes forward, order M1..M4)
 * -> body twist (vx, vy, wz).
 * Returns 1 on success, 0 if arguments or config are invalid.
 */
uint8_t ChassisKinematics_Forward(const ChassisKinematicsConfig_t *config,
                                  const float wheel_rpm[CHASSIS_WHEEL_COUNT],
                                  ChassisTwist_t *twist);

#endif /* __CHASSIS_KINEMATICS_H */
