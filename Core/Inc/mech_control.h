#ifndef __MECH_CONTROL_H
#define __MECH_CONTROL_H

#include <stdint.h>

/*
 * Upper 3-axis mechanism coordinate solver and anti-collision interlock:
 *   Axis [0] M5 (USART2 addr 1): Pan / turntable, deg (-160 .. +90, +CCW/left)
 *   Axis [1] M6 (USART2 addr 2): Vertical lift,   mm  (5 .. 90 above bottom)
 *   Axis [2] M7 (USART2 addr 3): Horizontal ext,  mm  (0 .. 175 from retracted)
 *
 * Physical zeroing posture (set by Mech_ZeroHereAndEnable):
 *   M5 facing straight forward  -> pan_deg = 0.0 deg (0 pulses)
 *   M6 held at TOP stop         -> lift_mm = 90.0 mm (0 pulses)
 *   M7 pushed fully retracted   -> ext_mm  = 0.0 mm  (0 pulses)
 */
#define MECH_AXIS_COUNT              3U
#define MECH_MAX_PLAN_STEPS          3U

#define MECH_DEFAULT_PULSES_PER_REV  3200.0f
#define MECH_DEFAULT_PAN_GEAR_RATIO  3.0f
#define MECH_DEFAULT_LIFT_MM_PER_REV 45.0f
#define MECH_DEFAULT_EXT_MM_PER_REV  40.0f

/* Verified travel limits with 5 mm bottom (5/90) and front (175/180) margins. */
#define MECH_PAN_MIN_DEG             (-160.0f)
#define MECH_PAN_MAX_DEG             90.0f
#define MECH_LIFT_MIN_MM             5.0f
#define MECH_LIFT_MAX_MM             90.0f
#define MECH_EXT_MIN_MM              0.0f
#define MECH_EXT_MAX_MM              175.0f

/*
 * Lift >= 70 mm clears body, tray and retracted lidar (+5 mm margin = 75 mm).
 * When turning pan at safe height, ext <= 45 mm is allowed so M7 can extend or
 * retract directly to the tray radius while M6 is rising.
 */
#define MECH_SAFE_TURN_LIFT_MM       75.0f
#define MECH_SAFE_RETRACT_EXT_MM     8.0f
#define MECH_SAFE_TURN_EXT_MM        45.0f
#define MECH_PAN_TURN_DEADBAND_DEG   3.0f
#define MECH_REAR_ZONE_ABS_DEG       80.0f
#define MECH_REAR_MIN_LIFT_MM        70.0f

#define MECH_DEFAULT_PAN_SPEED_RPM   90U
#define MECH_DEFAULT_LIFT_SPEED_RPM  150U
#define MECH_DEFAULT_EXT_SPEED_RPM   180U
#define MECH_DEFAULT_PAN_ACCEL       150U
#define MECH_DEFAULT_LIFT_ACCEL      180U
#define MECH_DEFAULT_EXT_ACCEL       190U

typedef enum
{
  MECH_OK = 0U,
  MECH_ERR_INVALID_ARG,
  MECH_ERR_NOT_HOMED,
  MECH_ERR_OUT_OF_RANGE,
  MECH_ERR_REAR_LOW_COLLISION,
  MECH_ERR_LIDAR_EXTENDED,
  MECH_ERR_ABORTED,
  MECH_ERR_UART,
  MECH_ERR_MOTOR_STALL,
  MECH_ERR_TIMEOUT,
  MECH_ERR_DROP_LIMIT,
  MECH_ERR_DROP_CANCELLED
} MechStatus_t;

typedef struct
{
  float pan_deg;
  float lift_mm;
  float ext_mm;
} MechPose_t;

typedef struct
{
  float pulses_per_rev;
  float pan_gear_ratio;
  float lift_mm_per_rev;
  float ext_mm_per_rev;
  float pan_min_deg;
  float pan_max_deg;
  float lift_min_mm;
  float lift_max_mm;
  float ext_max_mm;
  float safe_turn_lift_mm;
  float safe_retract_ext_mm;
  float safe_turn_ext_mm;
  float pan_turn_deadband_deg;
  float rear_zone_abs_deg;
  float rear_min_lift_mm;
  uint16_t speed_rpm[MECH_AXIS_COUNT];
  uint8_t accel[MECH_AXIS_COUNT];
} MechConfig_t;

typedef struct
{
  MechPose_t pose;
  uint8_t dir[MECH_AXIS_COUNT];
  uint32_t pulses[MECH_AXIS_COUNT];
} MechStep_t;

typedef struct
{
  uint8_t step_count;
  MechStep_t steps[MECH_MAX_PLAN_STEPS];
} MechPlan_t;

typedef struct
{
  MechConfig_t config;
  MechPose_t current;
  uint8_t last_dir[MECH_AXIS_COUNT];
  uint32_t last_pulses[MECH_AXIS_COUNT];
  uint8_t homed;
  uint8_t lidar_retracted;
  uint8_t fault_motor;
  uint8_t fault_flags;
  volatile uint8_t abort_requested;
} MechController_t;

void Mech_GetDefaultConfig(MechConfig_t *config);

/* Convert a validated physical pose into absolute Emm dir[3] and pulses[3]. */
MechStatus_t Mech_PoseToStep(const MechConfig_t *config,
                             const MechPose_t *pose,
                             MechStep_t *step);

/*
 * Plan a collision-free 1..3 step trajectory from current to target:
 *   Step 1 (if turning pan while low or extended): retract ext & raise lift
 *   Step 2: rotate pan at safe height
 *   Step 3: move lift & ext to target
 */
MechStatus_t Mech_PlanSafeMove(const MechConfig_t *config,
                               const MechPose_t *current,
                               const MechPose_t *target,
                               uint8_t lidar_retracted,
                               MechPlan_t *plan);

/* Stateful controller & USART2 hardware execution APIs. */
void Mech_Init(MechController_t *ctrl);
void Mech_SetLidarRetracted(MechController_t *ctrl, uint8_t retracted);
void Mech_RequestAbort(MechController_t *ctrl);
MechStatus_t Mech_ZeroHereAndEnable(MechController_t *ctrl);
/* Save M5's current magnetic encoder angle permanently to Flash (0x93) + zero. */
MechStatus_t Mech_SavePanZeroOrigin(MechController_t *ctrl);
/* Zero & lock M6/M7 immediately, then snap M5 to saved 0 deg via 0x9A mode 0. */
MechStatus_t Mech_HomePanAndZeroAll(MechController_t *ctrl,
                                    uint32_t home_timeout_ms);
MechStatus_t Mech_MoveToSafe(MechController_t *ctrl, const MechPose_t *target,
                             uint32_t step_timeout_ms);
/* Lower M6 only. On a normal key stop, report travel from the measured start
 * and leave current.lift_mm at the measured absolute height. */
MechStatus_t Mech_TeachLiftDrop(MechController_t *ctrl,
                                const volatile uint8_t *stop_requested,
                                float *drop_mm);
/* Hold-to-lower uses the actual encoder distance from the top. The caller
 * supplies a fresh stop latch for each press. Release stops even on re-press. */
typedef void (*MechDropReport_t)(float down_mm);
MechStatus_t Mech_JogLiftDown(MechController_t *ctrl,
                              const volatile uint8_t *stop_requested,
                              float *drop_mm, MechDropReport_t report);
MechStatus_t Mech_RoughVertical(MechController_t *ctrl, float target_mm, float measured_mm);
MechStatus_t Mech_EmergencyStop(MechController_t *ctrl);

#endif /* __MECH_CONTROL_H */
