#ifndef __CHASSIS_CONTROL_H
#define __CHASSIS_CONTROL_H

#include "chassis_kinematics.h"
#include <stdint.h>

/*
 * Closed-loop Mecanum chassis controller combining:
 *   - ZDT Y42/Emm 16-bit encoder position feedback (0x36, 65536 counts/rev)
 *   - ZDT synchronized speed commands (0xF6 + 0xFF 0x66)
 *   - WitMotion WT61 Yaw + Gz heading lock / in-place turn PD control
 *
 * Coordinate convention matches ROS2 REP-103 and WT61 hardware polarity:
 *   +x  : forward (m)
 *   +y  : left    (m)
 *   +yaw: CCW / turn left (deg)
 */
#define CHASSIS_ENC_COUNTS_PER_REV        65536.0f

#define CHASSIS_DEFAULT_CRUISE_MPS        0.38f
#define CHASSIS_DEFAULT_MIN_MPS           0.045f
#define CHASSIS_DEFAULT_LINEAR_KP         1.50f
#define CHASSIS_DEFAULT_POS_TOL_M         0.003f

#define CHASSIS_DEFAULT_MAX_TURN_WZ       0.95f
#define CHASSIS_DEFAULT_MAX_HOLD_WZ       0.50f
#define CHASSIS_DEFAULT_MIN_TURN_WZ       0.050f
#define CHASSIS_DEFAULT_YAW_KP            0.080f
#define CHASSIS_DEFAULT_YAW_KI            0.020f
#define CHASSIS_DEFAULT_YAW_KD            0.0035f
#define CHASSIS_DEFAULT_YAW_I_LIMIT       12.0f
#define CHASSIS_DEFAULT_HOLD_DEADBAND_DEG 0.05f
#define CHASSIS_DEFAULT_TURN_TOL_DEG      0.30f
#define CHASSIS_DEFAULT_TURN_SETTLE_DPS   2.0f
#define CHASSIS_DEFAULT_TURN_SETTLE_TICKS 5U

#define CHASSIS_DEFAULT_MOTOR_ACCEL       110U
#define CHASSIS_DEFAULT_PERIOD_MS         35U
#define CHASSIS_DEFAULT_IMU_TIMEOUT_MS    500U
#define CHASSIS_DEFAULT_UART_TIMEOUT_MS   50U

typedef enum
{
  CHASSIS_OK = 0U,
  CHASSIS_ERR_PARAM,
  CHASSIS_ERR_IMU_WAIT,
  CHASSIS_ERR_IMU_TIMEOUT,
  CHASSIS_ERR_UART,
  CHASSIS_ERR_TIMEOUT,
  CHASSIS_ERR_ABORTED,
  CHASSIS_ERR_TURN_DRIFT
} ChassisStatus_t;

typedef struct
{
  float cruise_speed_mps;
  float min_linear_mps;
  float linear_kp;
  float pos_tolerance_m;
  float max_turn_wz_radps;
  float max_hold_wz_radps;
  float min_turn_wz_radps;
  float yaw_kp_radps_per_deg;
  float yaw_ki_radps_per_deg_s;
  float yaw_kd_radps_per_dps;
  float yaw_i_limit_deg_s;
  float hold_deadband_deg;
  float turn_tolerance_deg;
  float turn_settle_dps;
  uint8_t turn_settle_ticks;
  uint8_t motor_accel;
  uint16_t control_period_ms;
  uint32_t imu_timeout_ms;
  uint32_t uart_timeout_ms;
} ChassisControlParams_t;

typedef struct
{
  ChassisKinematicsConfig_t kinematics;
  ChassisControlParams_t params;
  float yaw_zero_deg;
  float gz_bias_dps;
  float last_yaw_rel_deg;
  uint32_t last_yaw_ms;
  float last_gz_clean_dps;
  float yaw_err_int_deg_s;
  uint8_t heading_zero_valid;
  uint8_t fault_motor;
  uint16_t turn_drift_mm;
  volatile uint8_t abort_requested;
} ChassisController_t;

float Chassis_WrapDeg180(float angle_deg);

void ChassisControl_GetDefaultParams(ChassisControlParams_t *params);
void Chassis_Init(ChassisController_t *ctrl);
void Chassis_RequestAbort(ChassisController_t *ctrl);
void Chassis_StopImmediate(ChassisController_t *ctrl);
ChassisStatus_t Chassis_EnableDrive(ChassisController_t *ctrl);
ChassisStatus_t Chassis_SendTwist(ChassisController_t *ctrl,
                                  const ChassisTwist_t *twist,
                                  uint8_t accel);

/*
 * Pure yaw-rate PID law exposed for deterministic unit testing:
 *   is_turn_in_place = 0: linear heading hold (deadband + hold saturation)
 *   is_turn_in_place = 1: in-place turn (tolerance window + stiction floor)
 *   yaw_err_int_deg_s: optional integral state pointer (NULL = PD only)
 */
float Chassis_ComputeYawRateCmd(const ChassisControlParams_t *params,
                                float target_yaw_deg,
                                float current_yaw_rel_deg,
                                float gz_clean_dps,
                                float dt_s,
                                float *yaw_err_int_deg_s,
                                uint8_t is_turn_in_place);

/*
 * Capture stationary WT61 Yaw as 0.00 deg reference and current Gz as bias
 * (cancels the ~-1 d/s raw 0x52 offset while keeping filtered 0x53 Yaw).
 */
ChassisStatus_t Chassis_CaptureHeadingZero(ChassisController_t *ctrl);

/* Refresh ctrl->last_yaw_rel_deg and ctrl->last_gz_clean_dps from WT61. */
ChassisStatus_t Chassis_UpdateImu(ChassisController_t *ctrl);

/*
 * Closed-loop body-frame displacement (dx_m forward, dy_m left) while locking
 * car heading at hold_yaw_deg (relative to captured yaw_zero_deg).
 */
ChassisStatus_t Chassis_MoveLinear(ChassisController_t *ctrl,
                                   float dx_m,
                                   float dy_m,
                                   float hold_yaw_deg,
                                   uint32_t timeout_ms);

/*
 * Turn to target_yaw_deg relative to yaw_zero_deg. Hold the centre using
 * encoder odometry while WT61 controls heading.
 */
ChassisStatus_t Chassis_TurnToYaw(ChassisController_t *ctrl,
                                  float target_yaw_deg,
                                  uint32_t timeout_ms);

#endif /* __CHASSIS_CONTROL_H */
