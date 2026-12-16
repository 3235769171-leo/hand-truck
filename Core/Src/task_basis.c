#include "task_basis.h"
#include "main.h"
#include "st7735.h"
#include "jc014.h"
#include "motor_control.h"
#include "chassis_kinematics.h"
#include "chassis_control.h"
#include "mech_control.h"
#include "servo.h"
#include "zdt_y42.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_priorities.h"
#include "wt61.h"
#include "vision_uart.h"
#include "match_flow.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define KEY_SCAN_PERIOD_MS   10U
#define KEY_DEBOUNCE_SAMPLES 3U

#define KEY_GUIDE_LINE       "K1:ARM K2/3:IMU K4:!"
#define MECH_INIT_PROMPT     "ARM: HOLD TOP -> K1"
#define CHASSIS_INIT_PROMPT  "1/26 CL FWD 1.50m"

#define MECH_STEP_TIMEOUT_MS 8000U
#define MECH_HOME_TIMEOUT_MS 5000U
#define VISION_REPLY_TIMEOUT_MS 30000U
#define VISION_REPLY_MAX_AGE_MS 250U
#define K1_LONG_PRESS_TICKS  200U /* 200 * 10 ms = 2.0 s */
#define CHASSIS_MOVE_TIMEOUT 20000U
#define CHASSIS_TURN_TIMEOUT 8000U
#define CHASSIS_SQR_PAUSE_MS 250U
#define MAP_STATION_PAUSE_MS 1000U

/*
 * Visual material-center alignment (consumes CC 05 X Y DD on USART1):
 *   Translates (vx, vy) while locking heading via WT61 IMU so camera center
 *   (640, 360) lands on the detected material top center.
 *   Verified from live camera view (chassis wheel at TOP, turntable at BOTTOM,
 *   i.e. 180 deg rotated vs old ring_photos) with forward_dir_bits {0,0,0,1}:
 *   VX_SIGN=-1, VY_SIGN=+1.
 */
#define MAT_ALIGN_TARGET_X_PX   640.0f
#define MAT_ALIGN_TARGET_Y_PX   360.0f
#define MAT_ALIGN_DEADZONE_X_PX 8.0f
#define MAT_ALIGN_DEADZONE_Y_PX 8.0f
#define MAT_ALIGN_KP_VX         0.00028f
#define MAT_ALIGN_KD_VX         0.00020f
#define MAT_ALIGN_KP_VY         0.00032f
#define MAT_ALIGN_KD_VY         0.00022f
#define MAT_ALIGN_VX_SIGN       (-1.0f)
#define MAT_ALIGN_VY_SIGN       ( 1.0f)
#define MAT_ALIGN_MIN_VEL_MPS   0.006f
#define MAT_ALIGN_MAX_VEL_MPS   0.055f
#define MAT_ALIGN_ACCEL         75U
#define MAT_ALIGN_BRAKE_ACCEL   180U
#define MAT_ALIGN_LOOP_MS       50U
#define MAT_ALIGN_STALE_MS      350U
#define MAT_ALIGN_SETTLE_COUNT  4U
#define MAT_ALIGN_TIMEOUT_MS    30000U
#define MAT_ALIGN_IMU_DEADZONE_DEG 0.60f
#define MAT_ALIGN_IMU_RELEVEL_DEG  2.50f
#define MAT_ALIGN_IMU_KP_WZ        CHASSIS_DEFAULT_YAW_KP
#define MAT_ALIGN_IMU_MIN_WZ_RADPS CHASSIS_DEFAULT_MIN_TURN_WZ

/*
 * Two-stage ring_2 + black-line visual alignment (consumes CC 03 X Y ANG DD):
 *   Stage 1 (level line): rotate wz only (vx=vy=0) until thin black line
 *     endpoints are horizontal (|ANG| <= 0.8 deg; |ANG| > 90 deg = no line).
 *   Stage 2 (ring_2 center): translate vx + vy only (wz=0) so screen center
 *     (640, 360) lands on ring_2 red refined center.
 *       X == 0         : no ring_2 detected
 *       1..9999        : red refined center (eligible for final lock)
 *       >= 10000       : blue YOLO box center at (X - 10000, Y) (coarse only)
 *   VX_SIGN/VY_SIGN match MAT_ALIGN (current 180 deg rotated camera mount,
 *   forward_dir_bits {0,0,0,1}); WZ_SIGN=-1 because +wz (CCW) increases
 *   overhead image line angle atan2(dy, dx), so ANG > 0 requires wz < 0 (CW).
 */
#define RING_ALIGN_BLUE_X_OFFSET       10000U
#define RING_ALIGN_LINE_VALID_MAX_DEG  90.0f
#define RING_ALIGN_LEVEL_DEADZONE_DEG  0.8f
#define RING_ALIGN_RELEVEL_DEG         2.5f
#define RING_ALIGN_LEVEL_SETTLE_COUNT  3U
#define RING_ALIGN_KP_WZ               0.011f
#define RING_ALIGN_WZ_SIGN             (-1.0f)
#define RING_ALIGN_MIN_WZ_RADPS        0.025f
#define RING_ALIGN_MAX_WZ_RADPS        0.13f

#define RING_ALIGN_TARGET_X_PX         640.0f
#define RING_ALIGN_TARGET_Y_PX         360.0f
#define RING_ALIGN_DEADZONE_X_PX       8.0f
#define RING_ALIGN_DEADZONE_Y_PX       8.0f
#define RING_ALIGN_KP_VX               0.00028f
#define RING_ALIGN_KD_VX               0.00020f
#define RING_ALIGN_KP_VY               0.00032f
#define RING_ALIGN_KD_VY               0.00022f
#define RING_ALIGN_VX_SIGN             (-1.0f)
#define RING_ALIGN_VY_SIGN             ( 1.0f)
#define RING_ALIGN_MIN_VEL_MPS         0.006f
#define RING_ALIGN_MAX_VEL_MPS         0.055f
#define RING_ALIGN_ACCEL               75U
#define RING_ALIGN_BRAKE_ACCEL         180U
#define RING_ALIGN_LOOP_MS             50U
#define RING_ALIGN_STALE_MS            350U
#define RING_ALIGN_SETTLE_COUNT        4U
#define RING_ALIGN_COARSE_SETTLE_COUNT 10U
#define RING_ALIGN_TIMEOUT_MS          30000U

/* Full autonomous flow (7/17 FULL FLOW, triggered by K2 select + K3 start). */
#define PICK_TRAVEL_MM                 78.43f
#define FULL_FLOW_PICK_COUNT           3U
#define FULL_FLOW_PAN_LEFT_DEG         45.0f
#define FULL_FLOW_TURN_DEG             90.0f
#define FULL_FLOW_DRIVE_M              1.67f

typedef enum
{
  MECH_KEY_NONE = 0U,
  MECH_KEY_HOME_OR_CYCLE,
  MECH_KEY_SAVE_PAN_ZERO,
  MECH_KEY_TEACH_DROP,
  MECH_KEY_ESTOP
} MechKeyAction_t;

typedef enum
{
  CHASSIS_PRESET_LINEAR = 0U,
  CHASSIS_PRESET_TURN,
  CHASSIS_PRESET_SQUARE,
  CHASSIS_PRESET_MAT_ALIGN,
  CHASSIS_PRESET_RING_ALIGN,
  CHASSIS_PRESET_FULL_FLOW,
  CHASSIS_PRESET_MAP_ZONE1,
  CHASSIS_PRESET_MAP_ZONE2,
  CHASSIS_PRESET_VIS_ZONE1,
  CHASSIS_PRESET_VIS_ZONE2,
  CHASSIS_PRESET_MATCH_ZONE1,
  CHASSIS_PRESET_MATCH_ZONE2,
  CHASSIS_PRESET_CAL_TRAY,
  CHASSIS_PRESET_CAL_ROUGH_PUT,
  CHASSIS_PRESET_CAL_ROUGH_GET,
  CHASSIS_PRESET_CAL_STORE,
  CHASSIS_PRESET_TEST_ARM,
  CHASSIS_PRESET_SCAN_BUS,
  CHASSIS_PRESET_M4_EMM
} ChassisPresetKind_t;

typedef struct
{
  const char *label;
  const char *run_label;
  ChassisPresetKind_t kind;
  float dx_m;
  float dy_m;
  float yaw_deg;
} ChassisCalPreset_t;

static const MechPose_t pose_home_safe  = {  0.0f, MECH_LIFT_MAX_MM,   8.0f};
static MechPose_t pose_front_pick = {  0.0f, MECH_LIFT_MAX_MM - PICK_TRAVEL_MM, 0.0f};

#define ROS_FIRST_PRESET 20U /* zero-based index of ROS MAP Z1 */
static const ChassisCalPreset_t chassis_presets[] =
{
  {"1/26 CL FWD 1.50m", "RUN 1/26 FWD (K3:ST)", CHASSIS_PRESET_LINEAR,     1.50f, 0.00f,  0.0f},
  {"2/26 CL LFT 1.50m", "RUN 2/26 LFT (K3:ST)", CHASSIS_PRESET_LINEAR,     0.00f, 1.50f,  0.0f},
  {"3/26 4W TURN +90d", "RUN 3/26 4W (K3:ST)",  CHASSIS_PRESET_TURN,       0.00f, 0.00f, 90.0f},
  {"4/26 CL SQR 1.00m", "SQR 1/4 FWD 1.0m",    CHASSIS_PRESET_SQUARE,     1.00f, 0.00f,  0.0f},
  {"5/26 MAT ALIGN",    "MAT: WAIT VIS...",    CHASSIS_PRESET_MAT_ALIGN,  0.00f, 0.00f,  0.0f},
  {"6/26 RING ALIGN",   "S1: WAIT VIS...",     CHASSIS_PRESET_RING_ALIGN, 0.00f, 0.00f,  0.0f},
  {"7/26 FULL FLOW",    "FULL: START...",      CHASSIS_PRESET_FULL_FLOW,  0.00f, 0.00f,  0.0f},
  {"8/26 MAP Z1 DOWN",  "Z1",                  CHASSIS_PRESET_MAP_ZONE1,  0.00f, 0.00f,  0.0f},
  {"9/26 MAP Z2 UP",    "Z2",                  CHASSIS_PRESET_MAP_ZONE2,  0.00f, 0.00f,  0.0f},
  {"10/26 VIS Z1 DOWN", "V1", CHASSIS_PRESET_VIS_ZONE1,       0.0f, 0.0f, 0.0f},
  {"11/26 VIS Z2 UP",   "V2", CHASSIS_PRESET_VIS_ZONE2,       0.0f, 0.0f, 0.0f},
  {"12/26 RUN Z1 DOWN", "A1", CHASSIS_PRESET_MATCH_ZONE1,     0.0f, 0.0f, 0.0f},
  {"13/26 RUN Z2 UP",   "A2", CHASSIS_PRESET_MATCH_ZONE2,     0.0f, 0.0f, 0.0f},
  {"14/26 CAL TRAY GET", "CT", CHASSIS_PRESET_CAL_TRAY,       0.0f, 0.0f, 0.0f},
  {"15/26 CAL ROUGH PUT","CP", CHASSIS_PRESET_CAL_ROUGH_PUT,  0.0f, 0.0f, 0.0f},
  {"16/26 CAL ROUGH GET","CG", CHASSIS_PRESET_CAL_ROUGH_GET,  0.0f, 0.0f, 0.0f},
  {"17/26 CAL STORE PUT","CS", CHASSIS_PRESET_CAL_STORE,      0.0f, 0.0f, 0.0f},
  {"18/26 TEST PICK/PUT","TP", CHASSIS_PRESET_TEST_ARM,       0.0f, 0.0f, 0.0f},
  {"19/26 SCAN MOTOR ID","SC", CHASSIS_PRESET_SCAN_BUS,       0.0f, 0.0f, 0.0f},
  {"20/26 M5 -> EMM FW", "EM", CHASSIS_PRESET_M4_EMM,         0.0f, 0.0f, 0.0f},
  {"21/26 ROS MAP Z1", "RM1", CHASSIS_PRESET_MAP_ZONE1,       0.0f, 0.0f, 0.0f},
  {"22/26 ROS MAP Z2", "RM2", CHASSIS_PRESET_MAP_ZONE2,       0.0f, 0.0f, 0.0f},
  {"23/26 ROS VIS Z1", "RV1", CHASSIS_PRESET_VIS_ZONE1,       0.0f, 0.0f, 0.0f},
  {"24/26 ROS VIS Z2", "RV2", CHASSIS_PRESET_VIS_ZONE2,       0.0f, 0.0f, 0.0f},
  {"25/26 ROS RUN Z1", "RA1", CHASSIS_PRESET_MATCH_ZONE1,     0.0f, 0.0f, 0.0f},
  {"26/26 ROS RUN Z2", "RA2", CHASSIS_PRESET_MATCH_ZONE2,     0.0f, 0.0f, 0.0f}
};

#define CHASSIS_PRESET_COUNT \
  ((uint8_t)(sizeof(chassis_presets) / sizeof(chassis_presets[0])))

QueueHandle_t g_key_event_queue = NULL;
static QueueHandle_t oled_payload_queue;

/* Upper mechanism (USART2 + Servo1) state. */
static MatchCalibration_t match_cal = MATCH_CAL_DEFAULTS;
/* In CAL 14-17 the key scan task latches a release. A fresh press is required
 * after a stop, including a release during the motor acknowledgement. */
static volatile uint8_t jog_ready;
static volatile uint8_t jog_held;
static volatile uint8_t jog_stop;
static volatile uint8_t jog_waiting;
static volatile uint8_t jog_confirm;
static volatile uint8_t jog_lockout;
static uint8_t MatchOwnsArm(ChassisPresetKind_t kind);
static TaskHandle_t mech_task_handle;
static MechController_t g_mech;
static volatile uint8_t mech_busy;
static volatile uint8_t teach_active;
static volatile uint8_t teach_stop;
static volatile uint8_t teach_return_pending;
static float teach_start_lift_mm;
static volatile MechKeyAction_t pending_mech_action;
static char mech_status_line[24] = MECH_INIT_PROMPT;

/* Chassis (USART3 + WT61 IMU) state. */
static TaskHandle_t chassis_task_handle;
static ChassisController_t g_chassis;
static volatile uint8_t chassis_busy;
static volatile uint8_t chassis_owns_arm;
static volatile uint8_t chassis_start_pending;
static volatile uint8_t chassis_stop_requested;
static volatile uint8_t chassis_estop_pending;
static uint8_t chassis_preset_index;
static uint8_t chassis_active_preset;
static char chassis_status_line[24] = CHASSIS_INIT_PROMPT;

static void StartMechTask(void *argument);
static void StartChassisTask(void *argument);

static void SetMechStatus(const char *text)
{
  char line[sizeof(mech_status_line)] = {0};
  (void)snprintf(line, sizeof(line), "%s", text);
  taskENTER_CRITICAL();
  (void)memcpy(mech_status_line, line, sizeof(line));
  taskEXIT_CRITICAL();
}

static void SetChassisStatus(const char *text)
{
  char line[sizeof(chassis_status_line)] = {0};
  (void)snprintf(line, sizeof(line), "%s", text);
  taskENTER_CRITICAL();
  (void)memcpy(chassis_status_line, line, sizeof(line));
  taskEXIT_CRITICAL();
}

static GPIO_TypeDef *const key_ports[4] =
{
  K1_GPIO_Port, K2_GPIO_Port, K3_GPIO_Port, K4_GPIO_Port
};
static const uint16_t key_pins[4] = {K1_Pin, K2_Pin, K3_Pin, K4_Pin};

static uint8_t KeyIsPressed(uint8_t index)
{
  return (HAL_GPIO_ReadPin(key_ports[index], key_pins[index]) == GPIO_PIN_RESET) ? 1U : 0U;
}

static void ReportMechResult(MechStatus_t status, const char *ok_text)
{
  char diag[24];

  switch (status)
  {
    case MECH_OK:
      SetMechStatus(ok_text);
      break;
    case MECH_ERR_NOT_HOMED:
      SetMechStatus(MECH_INIT_PROMPT);
      break;
    case MECH_ERR_ABORTED:
      SetMechStatus("ARM: ESTOP (K1:0)");
      break;
    case MECH_ERR_MOTOR_STALL:
      (void)snprintf(diag, sizeof(diag), "STALL M%u F%02X (K1:0)",
                     (unsigned int)g_mech.fault_motor,
                     (unsigned int)g_mech.fault_flags);
      SetMechStatus(diag);
      break;
    case MECH_ERR_TIMEOUT:
      (void)snprintf(diag, sizeof(diag), "TMO M%u F%02X (K1:0)",
                     (unsigned int)g_mech.fault_motor,
                     (unsigned int)g_mech.fault_flags);
      SetMechStatus(diag);
      break;
    case MECH_ERR_LIDAR_EXTENDED:
      SetMechStatus("ARM: LIDAR BLOCK!");
      break;
    case MECH_ERR_REAR_LOW_COLLISION:
      SetMechStatus("ARM: TRAY LOW BLK!");
      break;
    case MECH_ERR_OUT_OF_RANGE:
      SetMechStatus("ARM: OUT OF RANGE!");
      break;
    default:
      (void)snprintf(diag, sizeof(diag), "ARM M%u UART ERR",
                     (unsigned int)g_mech.fault_motor);
      SetMechStatus(diag);
      break;
  }
}

static void RequestMechAction(MechKeyAction_t action)
{
  uint8_t notify = 0U;

  taskENTER_CRITICAL();
  if ((mech_busy == 0U) && (chassis_busy == 0U))
  {
    if (action == MECH_KEY_TEACH_DROP)
    {
      teach_stop = 0U;
      teach_active = 1U;
    }
    mech_busy = 1U;
    pending_mech_action = action;
    notify = 1U;
  }
  taskEXIT_CRITICAL();

  if ((notify != 0U) && (mech_task_handle != NULL))
  {
    (void)xTaskNotifyGive(mech_task_handle);
  }
}

static void RequestMechZeroOrCycle(void)
{
  RequestMechAction(MECH_KEY_HOME_OR_CYCLE);
}

static void RequestMechSavePanZero(void)
{
  RequestMechAction(MECH_KEY_SAVE_PAN_ZERO);
}

static void SelectNextChassisPreset(void)
{
  const char *label = NULL;

  taskENTER_CRITICAL();
  if (chassis_busy == 0U)
  {
    chassis_preset_index =
        (uint8_t)((chassis_preset_index + 1U) % CHASSIS_PRESET_COUNT);
    label = chassis_presets[chassis_preset_index].label;
  }
  taskEXIT_CRITICAL();

  if (label != NULL)
  {
    SetChassisStatus(label);
  }
}

static void RequestRunOrStopChassis(void)
{
  uint8_t notify = 0U;

  taskENTER_CRITICAL();
  if ((chassis_busy == 0U) && (mech_busy == 0U) && !teach_return_pending)
  {
    chassis_busy = 1U;
    chassis_start_pending = 1U;
    chassis_stop_requested = 0U;
    chassis_estop_pending = 0U;
    chassis_active_preset = chassis_preset_index;
    g_chassis.abort_requested = 0U;
    chassis_owns_arm = MatchOwnsArm(chassis_presets[chassis_active_preset].kind);
    if (chassis_owns_arm)
    {
      g_mech.abort_requested = 0U;
    }
    notify = 1U;
  }
  else if ((chassis_busy != 0U) && (chassis_stop_requested == 0U))
  {
    chassis_stop_requested = 1U;
    Chassis_RequestAbort(&g_chassis);
    if (chassis_owns_arm)
    {
      Mech_RequestAbort(&g_mech);
    }
    Servo1_RequestHold();
    notify = 1U;
  }
  else if ((chassis_busy == 0U) && (mech_busy != 0U))
  {
    taskEXIT_CRITICAL();
    SetChassisStatus("CAR: WAIT ARM");
    return;
  }
  else if ((chassis_busy == 0U) && teach_return_pending)
  {
    taskEXIT_CRITICAL();
    SetChassisStatus("CAR: ARM K1 UP");
    return;
  }
  taskEXIT_CRITICAL();

  if ((notify != 0U) && (chassis_task_handle != NULL))
  {
    (void)xTaskNotifyGive(chassis_task_handle);
  }
}

static void RequestGlobalEstop(void)
{
  uint8_t notify_mech = 0U;
  uint8_t notify_chassis = 0U;

  taskENTER_CRITICAL();
  Mech_RequestAbort(&g_mech);
  Servo1_RequestHold();
  if (!chassis_owns_arm &&
      ((mech_busy == 0U) || (pending_mech_action != MECH_KEY_NONE)))
  {
    mech_busy = 1U;
    pending_mech_action = MECH_KEY_ESTOP;
    notify_mech = 1U;
  }

  chassis_stop_requested = 1U;
  chassis_estop_pending = 1U;
  Chassis_RequestAbort(&g_chassis);
  if (chassis_busy == 0U)
  {
    chassis_busy = 1U;
    chassis_start_pending = 0U;
  }
  notify_chassis = 1U;
  taskEXIT_CRITICAL();

  if ((notify_mech != 0U) && (mech_task_handle != NULL))
  {
    (void)xTaskNotifyGive(mech_task_handle);
  }
  if ((notify_chassis != 0U) && (chassis_task_handle != NULL))
  {
    (void)xTaskNotifyGive(chassis_task_handle);
  }
}

static MechStatus_t RunServo1Blocking(void (*request_fn)(void))
{
  uint32_t waited_ms = 0U;

  while (Servo1_IsBusy() != 0U)
  {
    if (g_mech.abort_requested != 0U)
    {
      g_mech.abort_requested = 0U;
      (void)Mech_EmergencyStop(&g_mech);
      return MECH_ERR_ABORTED;
    }
    if (waited_ms >= MECH_STEP_TIMEOUT_MS)
    {
      return MECH_ERR_TIMEOUT;
    }
    vTaskDelay(pdMS_TO_TICKS(20U));
    waited_ms += 20U;
  }

  if (g_mech.abort_requested != 0U)
  {
    (void)Mech_EmergencyStop(&g_mech);
    return MECH_ERR_ABORTED;
  }
  request_fn();
  waited_ms = 0U;
  while (Servo1_IsBusy() != 0U)
  {
    if (g_mech.abort_requested != 0U)
    {
      g_mech.abort_requested = 0U;
      (void)Mech_EmergencyStop(&g_mech);
      return MECH_ERR_ABORTED;
    }
    if (waited_ms >= MECH_STEP_TIMEOUT_MS)
    {
      return MECH_ERR_TIMEOUT;
    }
    vTaskDelay(pdMS_TO_TICKS(20U));
    waited_ms += 20U;
  }
  return MECH_OK;
}

static void RunPickAndLiftCycle(void)
{
  MechPose_t pick_pose = g_mech.current;
  MechPose_t lift_pose = g_mech.current;
  MechStatus_t status;

  /* Keep current pan and extension unchanged; move M6 lift only. */
  pick_pose.lift_mm = pose_front_pick.lift_mm;
  lift_pose.lift_mm = pose_home_safe.lift_mm;

  /* 2. Descend straight down with gripper open to the calibrated height. */
  SetMechStatus("ARM 2/4 PICK DOWN");
  status = Mech_MoveToSafe(&g_mech, &pick_pose, MECH_STEP_TIMEOUT_MS);
  if (status != MECH_OK) { ReportMechResult(status, ""); return; }

  /* 3. Close gripper (+12 deg) firmly on material. */
  SetMechStatus("ARM 3/4 GRIP +12");
  status = RunServo1Blocking(Servo1_RequestRight12);
  if (status != MECH_OK) { ReportMechResult(status, ""); return; }

  /* 4. Lift straight up 78.43 mm back to 90 mm and hold closed. */
  SetMechStatus("ARM 4/4 LIFT 90mm");
  status = Mech_MoveToSafe(&g_mech, &lift_pose, MECH_STEP_TIMEOUT_MS);
  ReportMechResult(status, "ARM: LIFTED 90mm");
}

/* One K1 request permits one in-place vertical pick-and-lift at DOWN. */
static void RunVisionPick(void)
{
  VisionData_t vis;
  MechStatus_t status;
  uint32_t started;
  uint32_t now;

  /* 1. Clear the camera view once, before the first material query. */
  SetMechStatus("ARM 1/4 OPEN -90");
  status = RunServo1Blocking(Servo1_RequestLeft90);
  if (status != MECH_OK) { ReportMechResult(status, ""); return; }

  SetMechStatus("ARM: WAIT DOWN");
  while (g_mech.abort_requested == 0U)
  {
    /* Repeating 0x02 before a reply would reset the camera's motion history. */
    if (Vision_SendCmd(VISION_CMD_MATERIAL_COLOR) != HAL_OK)
    {
      SetMechStatus("ARM: VIS TX ERR");
      break;
    }
    started = HAL_GetTick();
    do
    {
      vTaskDelay(pdMS_TO_TICKS(10U));
      Vision_GetData(&vis);
      now = HAL_GetTick();
    } while ((vis.mat_updated == 0U) && (g_mech.abort_requested == 0U) &&
             ((uint32_t)(now - started) < VISION_REPLY_TIMEOUT_MS));

    if (g_mech.abort_requested != 0U) { break; }
    if ((vis.mat_updated == 0U) ||
        ((uint32_t)(now - vis.mat_updated_ms) > VISION_REPLY_MAX_AGE_MS))
    {
      SetMechStatus("ARM: VIS TIMEOUT K1");
      break;
    }
    if ((vis.mat_left > VISION_COLOR_LIGHT_BLUE) ||
        (vis.mat_right > VISION_COLOR_LIGHT_BLUE) ||
        (vis.mat_down > VISION_COLOR_LIGHT_BLUE))
    {
      SetMechStatus("ARM: VIS INVALID");
      break;
    }
    if (vis.mat_down == VISION_COLOR_EMPTY)
    {
      SetMechStatus("ARM: EMPTY -> WAIT");
      continue;
    }

    (void)Vision_SendCmd(VISION_CMD_IDLE);
    RunPickAndLiftCycle();
    return;
  }

  if (g_mech.abort_requested != 0U)
  {
    (void)Mech_EmergencyStop(&g_mech);
    ReportMechResult(MECH_ERR_ABORTED, "");
  }
  (void)Vision_SendCmd(VISION_CMD_IDLE);
}

static void RunLiftTeaching(void)
{
  float travel = 0.0f;
  char line[24];
  MechStatus_t status;

  teach_start_lift_mm = g_mech.current.lift_mm;
  SetMechStatus("DOWN 3mm/s K1:STOP");
  status = Mech_TeachLiftDrop(&g_mech, &teach_stop, &travel);
  if (g_mech.abort_requested)
  {
    (void)Mech_EmergencyStop(&g_mech);
    status = MECH_ERR_ABORTED;
  }
  if (status == MECH_OK)
  {
    uint16_t tenths = (uint16_t)(travel * 10.0f + 0.5f);
    /* Display relative travel, but the pick pose uses height above bottom. */
    pose_front_pick.lift_mm = g_mech.current.lift_mm;
    teach_return_pending = 1U;
    (void)snprintf(line, sizeof(line), "DROP %u.%umm K1:UP",
                   tenths / 10U, tenths % 10U);
    SetMechStatus(line);
  }
  else if (status == MECH_ERR_DROP_LIMIT)
  {
    teach_return_pending = 1U;
    SetMechStatus("LIMIT NO SAVE K1:UP");
  }
  else if (status == MECH_ERR_DROP_CANCELLED)
  {
    SetMechStatus("DROP NOT SAVED");
  }
  else
  {
    ReportMechResult(status, "");
  }
}

static void ReturnLiftAfterTeaching(void)
{
  MechPose_t start = g_mech.current;
  MechStatus_t status;
  start.lift_mm = teach_start_lift_mm;
  SetMechStatus("ARM: LIFT UP");
  status = Mech_MoveToSafe(&g_mech, &start, MECH_STEP_TIMEOUT_MS);
  if (status == MECH_OK) { teach_return_pending = 0U; }
  ReportMechResult(status, "ARM: UP (K1:GO)");
}

static void StartMechTask(void *argument)
{
  MechKeyAction_t action;
  MechStatus_t status;

  (void)argument;
  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    taskENTER_CRITICAL();
    action = pending_mech_action;
    pending_mech_action = MECH_KEY_NONE;
    taskEXIT_CRITICAL();

    if (action == MECH_KEY_HOME_OR_CYCLE)
    {
      if (g_mech.homed == 0U)
      {
        SetMechStatus("ARM: M5 HOMING...");
        status = Mech_HomePanAndZeroAll(&g_mech, MECH_HOME_TIMEOUT_MS);
        ReportMechResult(status, "ARM: HOMED (K1:GO)");
      }
      else if (teach_return_pending)
      {
        ReturnLiftAfterTeaching();
      }
      else
      {
        RunVisionPick();
      }
    }
    else if (action == MECH_KEY_TEACH_DROP)
    {
      RunLiftTeaching();
    }
    else if (action == MECH_KEY_SAVE_PAN_ZERO)
    {
      status = Mech_SavePanZeroOrigin(&g_mech);
      ReportMechResult(status, "M5 ZERO SAVED! OK");
    }
    else if (action == MECH_KEY_ESTOP)
    {
      (void)Mech_EmergencyStop(&g_mech);
      SetMechStatus("ARM: ESTOP (K1:0)");
    }

    taskENTER_CRITICAL();
    teach_active = 0U;
    if (!g_mech.homed) { teach_return_pending = 0U; }
    mech_busy = 0U;
    taskEXIT_CRITICAL();
  }
}

static void StopChassisImmediate(void)
{
  Chassis_StopImmediate(&g_chassis);
  SetChassisStatus("CAR: STOPPED");
}

static void ReportChassisError(ChassisStatus_t status)
{
  char diag[24];

  switch (status)
  {
    case CHASSIS_ERR_ABORTED:
      SetChassisStatus("CAR: STOPPED");
      break;
    case CHASSIS_ERR_TURN_DRIFT:
      if (g_chassis.fault_motor != 0U)
      {
        (void)snprintf(diag, sizeof(diag), "CAR M%u STALL!",
                       (unsigned int)g_chassis.fault_motor);
      }
      else
      {
        (void)snprintf(diag, sizeof(diag), "CAR DRIFT %umm!",
                       (unsigned int)g_chassis.turn_drift_mm);
      }
      SetChassisStatus(diag);
      break;
    case CHASSIS_ERR_IMU_WAIT:
      SetChassisStatus("CAR: IMU WAIT!");
      break;
    case CHASSIS_ERR_IMU_TIMEOUT:
      SetChassisStatus("CAR: IMU TIMEOUT!");
      break;
    case CHASSIS_ERR_TIMEOUT:
      SetChassisStatus("CAR: MOVE TIMEOUT!");
      break;
    case CHASSIS_ERR_UART:
      (void)snprintf(diag, sizeof(diag), "CAR M%u UART ERR",
                     (unsigned int)g_chassis.fault_motor);
      SetChassisStatus(diag);
      break;
    default:
      SetChassisStatus("CAR: PARAM ERR");
      break;
  }
}

static void FormatChassisDone(const char *prefix, float yaw_rel_deg)
{
  char text[24];
  int32_t yaw_x10 = (int32_t)((yaw_rel_deg >= 0.0f) ?
                              (yaw_rel_deg * 10.0f + 0.5f) :
                              (yaw_rel_deg * 10.0f - 0.5f));
  uint32_t mag = (uint32_t)((yaw_x10 < 0) ? -yaw_x10 : yaw_x10);

  (void)snprintf(text, sizeof(text), "%s Y:%c%lu.%lud",
                 prefix, (yaw_x10 < 0) ? '-' : '+',
                 (unsigned long)(mag / 10U), (unsigned long)(mag % 10U));
  SetChassisStatus(text);
}

static float MatAlign_ComputeAxisPD(float err, float *prev_err,
                                    uint8_t *has_prev, float kp, float kd,
                                    float sign, float deadzone,
                                    float min_out, float max_out)
{
  float d_err;
  float raw;
  float mag;

  if (fabsf(err) <= deadzone)
  {
    *prev_err = err;
    *has_prev = 1U;
    return 0.0f;
  }

  d_err = (*has_prev != 0U) ? (err - *prev_err) : 0.0f;
  *prev_err = err;
  *has_prev = 1U;

  raw = sign * (kp * err + kd * d_err);
  if ((raw * (sign * err)) <= 0.0f)
  {
    return 0.0f;
  }

  mag = fabsf(raw);
  if (mag < min_out)
  {
    return (raw >= 0.0f) ? min_out : -min_out;
  }
  if (mag > max_out)
  {
    return (raw >= 0.0f) ? max_out : -max_out;
  }
  return raw;
}

static uint8_t ChassisRunAborted(void)
{
  return ((chassis_estop_pending != 0U) || (chassis_stop_requested != 0U) ||
          (g_chassis.abort_requested != 0U)) ? 1U : 0U;
}

static uint8_t RunServo1ForChassis(void (*request_fn)(void), const char *timeout_msg)
{
  uint32_t waited_ms = 0U;

  while (Servo1_IsBusy() != 0U)
  {
    if (ChassisRunAborted() != 0U)
    {
      return 0U;
    }
    if (waited_ms >= MECH_STEP_TIMEOUT_MS)
    {
      SetChassisStatus(timeout_msg);
      return 0U;
    }
    vTaskDelay(pdMS_TO_TICKS(20U));
    waited_ms += 20U;
  }

  /* Avoid calling xTaskNotifyGive inside a critical section. */
  if (ChassisRunAborted() != 0U)
  {
    return 0U;
  }
  request_fn();
  if (ChassisRunAborted() != 0U)
  {
    Servo1_RequestHold();
    return 0U;
  }
  waited_ms = 0U;
  while (Servo1_IsBusy() != 0U)
  {
    if (ChassisRunAborted() != 0U)
    {
      return 0U;
    }
    if (waited_ms >= MECH_STEP_TIMEOUT_MS)
    {
      SetChassisStatus(timeout_msg);
      return 0U;
    }
    vTaskDelay(pdMS_TO_TICKS(20U));
    waited_ms += 20U;
  }
  if (ChassisRunAborted()) { return 0U; }
  if (!Servo1_LastMoveOK()) { SetChassisStatus("CLAW: PWM ERROR"); return 0U; }
  return 1U;
}

static uint8_t OpenClawForChassisAlign(void)
{
  return RunServo1ForChassis(Servo1_RequestLeft90, "MAT: CLAW TIMEOUT");
}


static float RingAlign_ApplyP(float err, float kp, float sign,
                              float deadzone, float min_cmd, float max_cmd)
{
  float mag;

  if (!isfinite(err) || (fabsf(err) <= deadzone))
  {
    return 0.0f;
  }
  mag = fabsf(err) * kp;
  if (mag < min_cmd)
  {
    mag = min_cmd;
  }
  if (mag > max_cmd)
  {
    mag = max_cmd;
  }
  return (err > 0.0f) ? (sign * mag) : (-sign * mag);
}

static uint8_t last_align_line_locked;

/* One alignment controller for bench presets and linked stops. Each fresh
 * camera sample can contribute at most ONE settle count. */
static uint8_t RunVisualAlignment(uint8_t ring, float hold_yaw, uint8_t open_claw,
                                  uint8_t linked)
{
  const uint32_t period = ring ? RING_ALIGN_LOOP_MS : MAT_ALIGN_LOOP_MS;
  const uint32_t timeout = ring ? RING_ALIGN_TIMEOUT_MS : MAT_ALIGN_TIMEOUT_MS;
  const uint32_t stale = ring ? RING_ALIGN_STALE_MS : MAT_ALIGN_STALE_MS;
  const uint8_t brake = ring ? RING_ALIGN_BRAKE_ACCEL : MAT_ALIGN_BRAKE_ACCEL;
  const uint8_t accel = ring ? RING_ALIGN_ACCEL : MAT_ALIGN_ACCEL;
  const uint8_t required = ring ? RING_ALIGN_SETTLE_COUNT : MAT_ALIGN_SETTLE_COUNT;
  const float target_x = ring ? RING_ALIGN_TARGET_X_PX : MAT_ALIGN_TARGET_X_PX;
  const float target_y = ring ? RING_ALIGN_TARGET_Y_PX : MAT_ALIGN_TARGET_Y_PX;
  const float dead_x = ring ? RING_ALIGN_DEADZONE_X_PX : MAT_ALIGN_DEADZONE_X_PX;
  const float dead_y = ring ? RING_ALIGN_DEADZONE_Y_PX : MAT_ALIGN_DEADZONE_Y_PX;
  const float min_v = ring ? RING_ALIGN_MIN_VEL_MPS : MAT_ALIGN_MIN_VEL_MPS;
  const float max_v = ring ? RING_ALIGN_MAX_VEL_MPS : MAT_ALIGN_MAX_VEL_MPS;
  const float entry_yaw = hold_yaw;
  float lock_yaw = hold_yaw;
  uint8_t leveling = ring;
  uint8_t line_calibrated = 0U, line_settle = 0U, imu_trimming = 0U;
  uint8_t stable = 0U, coarse_stable = 0U, moving = 0U, have_sample = 0U;
  uint8_t prev_x = 0U, prev_y = 0U, success = 0U;
  float old_x = 0.0f, old_y = 0.0f;
  float commanded_speed = 0.0f, commanded_turn = 0.0f;
  float path_m = 0.0f, rotation_deg = 0.0f;
  uint32_t started, previous, last_sample = 0U, rx_errors;
  ChassisStatus_t status = CHASSIS_OK;
  VisionData_t vis;
  const char *reason = NULL;

  last_align_line_locked = 0U;
  if (ChassisRunAborted()) { StopChassisImmediate(); return 0U; }
  g_chassis.fault_motor = 0U;
  g_chassis.yaw_err_int_deg_s = 0.0f;
  if (open_claw)
  {
    SetChassisStatus(ring ? "RING: OPEN -90" : "MAT: OPEN -90");
    if (!OpenClawForChassisAlign())
    {
      if (ChassisRunAborted()) { StopChassisImmediate(); }
      return 0U;
    }
  }

  if (ChassisRunAborted()) { StopChassisImmediate(); return 0U; }
  status = Chassis_EnableDrive(&g_chassis);
  if (status != CHASSIS_OK) { goto finish; }
  Vision_GetData(&vis);
  rx_errors = vis.rx_error_count;
  if (Vision_SendCmd(ring ? VISION_CMD_RING_EMPTY : VISION_CMD_MATERIAL_ALIGN) != HAL_OK)
  {
    reason = "ALIGN: VIS TX ERR";
    goto finish;
  }
  vTaskDelay(pdMS_TO_TICKS(20U));
  if (ChassisRunAborted()) { goto finish; }
  if (Vision_SendCmd(VISION_CMD_REPORT_CONT) != HAL_OK)
  {
    reason = "ALIGN: VIS TX ERR";
    goto finish;
  }
  /* Discard startup samples predating the continuous-report request. */
  Vision_ClearUpdatedFlags((uint8_t)(1U << (ring ? VISION_RX_RING : VISION_RX_TURNTABLE)));
  started = previous = HAL_GetTick();
  SetChassisStatus(ring ? "S1: WAIT VIS..." : "MAT: WAIT VIS...");

  for (;;)
  {
    ChassisTwist_t cmd = {0.0f, 0.0f, 0.0f};
    uint32_t now, sample;
    float dt, err_x, err_y, px, py, line_yaw, imu_yaw_err;
    uint8_t valid, coarse, px_valid, inside, line_valid;
    char diag[24];

    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(period));
    if (ChassisRunAborted()) { break; }
    now = HAL_GetTick();
    dt = (float)(uint32_t)(now - previous) * 0.001f;
    previous = now;
    path_m += commanded_speed * dt;
    rotation_deg += commanded_turn * dt * 57.2957795f;
    if ((uint32_t)(now - started) >= timeout)
    {
      reason = ring ? "RING ALIGN TIMEOUT" : "MAT ALIGN TIMEOUT";
      break;
    }
    status = Chassis_UpdateImu(&g_chassis);
    if (status != CHASSIS_OK) { break; }
    if (linked && ((path_m >= MATCH_ADJUST_PATH_M) ||
                   (rotation_deg >= MATCH_ADJUST_YAW_DEG) ||
                   (fabsf(Chassis_WrapDeg180(g_chassis.last_yaw_rel_deg - entry_yaw)) >
                    MATCH_ADJUST_YAW_DEG)))
    {
      reason = "ALIGN: LIMIT";
      break;
    }
    Vision_GetData(&vis);
    now = HAL_GetTick();
    if (vis.rx_error_count != rx_errors)
    {
      reason = "ALIGN: VIS RX ERR";
      break;
    }
    valid = ring ? vis.ring_updated : vis.turntable_updated;
    sample = ring ? vis.ring_updated_ms : vis.turntable_updated_ms;
    if (!valid || (uint32_t)(now - sample) > stale ||
        (uint32_t)(now - sample) > (uint32_t)(now - started) ||
        (linked && moving && (uint32_t)(now - sample) > 150U))
    {
      leveling = ring;
      imu_trimming = 0U;
      line_settle = stable = coarse_stable = 0U;
      SetChassisStatus(ring ? "S1: WAIT VIS..." : "MAT: WAIT VIS...");
      goto apply;
    }
    if (have_sample && sample == last_sample) { continue; }
    /* Reset the streak even if a new packet arrived just before a late poll. */
    if (have_sample && (uint32_t)(sample - last_sample) > stale)
    {
      line_settle = stable = coarse_stable = prev_x = prev_y = 0U;
      imu_trimming = 0U;
      leveling = ring;
    }
    have_sample = 1U;
    last_sample = sample;
    /* At RAW turntable, the field border line is occluded by the disc and thin;
     * rely on WT61 IMU lock + end-trim (MAT: IMU LEVEL). At ROUGH/STORE (ring=1),
     * use the unobstructed black line to level the chassis and update yaw_offset. */
    line_yaw = ring ? vis.ring_yaw_deg : 999.0f;
    line_valid = (ring && isfinite(line_yaw) &&
                  fabsf(line_yaw) <= RING_ALIGN_LINE_VALID_MAX_DEG) ? 1U : 0U;
    coarse = (ring && vis.ring_x >= RING_ALIGN_BLUE_X_OFFSET) ? 1U : 0U;
    px = ring ? (float)vis.ring_x - (coarse ? (float)RING_ALIGN_BLUE_X_OFFSET : 0.0f)
              : (float)vis.turntable_x;
    py = ring ? (float)vis.ring_y : (float)vis.turntable_y;
    px_valid = (px >= 1.0f && px < 1280.0f && py >= 1.0f && py < 720.0f) ? 1U : 0U;
    err_x = target_x - px;
    err_y = target_y - py;
    inside = (px_valid && fabsf(err_x) <= dead_x && fabsf(err_y) <= dead_y) ? 1U : 0U;
    imu_yaw_err = Chassis_WrapDeg180(lock_yaw - g_chassis.last_yaw_rel_deg);

    if (ring)
    {
      if (!line_valid)
      {
        leveling = 1U;
        line_settle = stable = coarse_stable = 0U;
        SetChassisStatus("S1: WAIT LINE...");
        goto apply;
      }
      if (!leveling &&
          (fabsf(line_yaw) > RING_ALIGN_RELEVEL_DEG ||
           (inside && fabsf(line_yaw) > RING_ALIGN_LEVEL_DEADZONE_DEG)))
      {
        leveling = 1U;
        line_settle = stable = coarse_stable = 0U;
        SetChassisStatus("S2 -> RE-LEVEL");
        goto apply;
      }
    }
    else if (line_valid)
    {
      imu_trimming = 0U;
      if (!leveling)
      {
        if (!line_calibrated)
        {
          leveling = 1U;
          line_settle = stable = 0U;
        }
        else if (fabsf(line_yaw) > RING_ALIGN_RELEVEL_DEG ||
                 (inside && fabsf(line_yaw) > RING_ALIGN_LEVEL_DEADZONE_DEG))
        {
          leveling = 1U;
          line_settle = stable = 0U;
          SetChassisStatus("MAT -> RE-LEVEL");
          goto apply;
        }
      }
    }
    else if (leveling)
    {
      /* Turntable border line vanished; fall back smoothly to IMU lock_yaw. */
      leveling = line_settle = 0U;
    }

    if (leveling)
    {
      /* Stage 1 allows a line without a visible label/material. No translation here. */
      if (fabsf(line_yaw) <= RING_ALIGN_LEVEL_DEADZONE_DEG)
      {
        if (++line_settle >= RING_ALIGN_LEVEL_SETTLE_COUNT)
        {
          leveling = line_settle = stable = 0U;
          line_calibrated = 1U;
          lock_yaw = g_chassis.last_yaw_rel_deg;
          SetChassisStatus(ring ? "S1 OK -> S2 RING" : "S1 OK -> MAT");
        }
        else { SetChassisStatus("S1: LEVELING..."); }
      }
      else
      {
        line_settle = 0U;
        cmd.wz_radps = RingAlign_ApplyP(line_yaw, RING_ALIGN_KP_WZ,
            RING_ALIGN_WZ_SIGN, RING_ALIGN_LEVEL_DEADZONE_DEG,
            RING_ALIGN_MIN_WZ_RADPS, RING_ALIGN_MAX_WZ_RADPS);
        SetChassisStatus("S1: TURN TO LINE");
      }
      goto apply;
    }
    if (!px_valid)
    {
      imu_trimming = 0U;
      stable = coarse_stable = 0U;
      SetChassisStatus(ring ? "S2: WAIT RING2..." : "MAT: WAIT VIS...");
      goto apply;
    }
    if (!ring && !line_valid)
    {
      if (!imu_trimming &&
          ((inside && fabsf(imu_yaw_err) > MAT_ALIGN_IMU_DEADZONE_DEG) ||
           (fabsf(imu_yaw_err) > MAT_ALIGN_IMU_RELEVEL_DEG)))
      {
        imu_trimming = 1U;
        stable = 0U;
      }
      if (imu_trimming)
      {
        if (fabsf(imu_yaw_err) <= MAT_ALIGN_IMU_DEADZONE_DEG)
        {
          imu_trimming = 0U;
        }
        else
        {
          stable = 0U;
          cmd.wz_radps = RingAlign_ApplyP(imu_yaw_err,
              MAT_ALIGN_IMU_KP_WZ, 1.0f,
              MAT_ALIGN_IMU_DEADZONE_DEG, MAT_ALIGN_IMU_MIN_WZ_RADPS,
              RING_ALIGN_MAX_WZ_RADPS);
          SetChassisStatus("MAT: IMU LEVEL");
          goto apply;
        }
      }
    }
    if (inside)
    {
      if (coarse)
      {
        stable = 0U;
        SetChassisStatus("S2: COARSE OK...");
        if (++coarse_stable >= RING_ALIGN_COARSE_SETTLE_COUNT)
        {
          success = 1U;
          break;
        }
      }
      else
      {
        coarse_stable = 0U;
        SetChassisStatus(ring ? "S2: SETTLING..." : "MAT: SETTLING...");
        if (++stable >= required) { success = 1U; break; }
      }
      goto apply;
    }
    stable = coarse_stable = 0U;
    cmd.vx_mps = MatAlign_ComputeAxisPD(err_x, &old_x, &prev_x,
        ring ? RING_ALIGN_KP_VX : MAT_ALIGN_KP_VX, ring ? RING_ALIGN_KD_VX : MAT_ALIGN_KD_VX,
        ring ? RING_ALIGN_VX_SIGN : MAT_ALIGN_VX_SIGN, dead_x, min_v, max_v);
    cmd.vy_mps = MatAlign_ComputeAxisPD(err_y, &old_y, &prev_y,
        ring ? RING_ALIGN_KP_VY : MAT_ALIGN_KP_VY, ring ? RING_ALIGN_KD_VY : MAT_ALIGN_KD_VY,
        ring ? RING_ALIGN_VY_SIGN : MAT_ALIGN_VY_SIGN, dead_y, min_v, max_v);
    if (!ring)
    {
      cmd.wz_radps = Chassis_ComputeYawRateCmd(&g_chassis.params, lock_yaw,
          g_chassis.last_yaw_rel_deg, g_chassis.last_gz_clean_dps,
          (float)period * 0.001f, &g_chassis.yaw_err_int_deg_s, 0U);
    }
    (void)snprintf(diag, sizeof(diag), "%s X:%+d Y:%+d",
                   ring ? (coarse ? "R2 B" : "R2 R") : "MAT", (int)err_x, (int)err_y);
    SetChassisStatus(diag);

apply:
    if (ChassisRunAborted()) { break; }
    commanded_speed = hypotf(cmd.vx_mps, cmd.vy_mps);
    if (linked && commanded_speed > MATCH_ADJUST_MAX_MPS)
    {
      cmd.vx_mps *= MATCH_ADJUST_MAX_MPS / commanded_speed;
      cmd.vy_mps *= MATCH_ADJUST_MAX_MPS / commanded_speed;
      commanded_speed = MATCH_ADJUST_MAX_MPS;
    }
    commanded_turn = fabsf(cmd.wz_radps);
    if (commanded_speed == 0.0f)
    {
      prev_x = prev_y = 0U;
      g_chassis.yaw_err_int_deg_s = 0.0f;
    }
    if (commanded_speed == 0.0f && commanded_turn == 0.0f)
    {
      if (!moving) { continue; }
      moving = 0U;
    }
    else { moving = 1U; }
    status = Chassis_SendTwist(&g_chassis, &cmd, moving ? accel : brake);
    if (status != CHASSIS_OK) { break; }
  }

finish:
  /* Brake first, even if the UART times out while sending IDLE. */
  Chassis_StopImmediate(&g_chassis);
  if (Vision_SendCmd(VISION_CMD_IDLE) != HAL_OK)
  {
    reason = "ALIGN: IDLE TX ERR";
    success = 0U;
  }
  if (ChassisRunAborted()) { SetChassisStatus("CAR: STOPPED"); return 0U; }
  if (status != CHASSIS_OK) { ReportChassisError(status); return 0U; }
  if (!success) { SetChassisStatus(reason ? reason : "ALIGN: STOP"); return 0U; }
  last_align_line_locked = (ring || line_calibrated) ? 1U : 0U;
  SetChassisStatus(ring ? "RING ALIGN DONE!" : "MAT ALIGN DONE!");
  return 1U;
}

static uint8_t RunChassisMatAlign(void)
{
  return RunVisualAlignment(0U, 0.0f, 1U, 0U);
}

static uint8_t RunChassisRingAlign(void)
{
  return RunVisualAlignment(1U, 0.0f, 1U, 0U);
}


static uint8_t MatchPause(uint32_t duration)
{
  uint32_t start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - start) < duration)
  {
    if (ChassisRunAborted()) { return 0U; }
    vTaskDelay(pdMS_TO_TICKS(10U));
  }
  return ChassisRunAborted() ? 0U : 1U;
}

static uint8_t MatchClaw(uint8_t close)
{
  SetMechStatus(close ? "ARM: GRIP +12" : "ARM: OPEN -90");
  if (!RunServo1ForChassis(close ? Servo1_RequestRight12 : Servo1_RequestLeft90,
                           "MATCH: CLAW TIMEOUT"))
  {
    return 0U;
  }
  return 1U;
}

/* All four station vertical travels may exceed 85 mm while moving M6 only. */
static uint8_t MatchPose(float pan, float down)
{
  const MechPose_t target = {pan, MECH_LIFT_MAX_MM - down, 0.0f};
  MechStatus_t status;
  const uint8_t deep_target = (down > MECH_LIFT_MAX_MM - MECH_LIFT_MIN_MM);
  const uint8_t deep_current = (g_mech.current.lift_mm < MECH_LIFT_MIN_MM);
  if (ChassisRunAborted() || g_mech.abort_requested) { return 0U; }
  if (deep_target || deep_current)
  {
    const float cur_down = MECH_LIFT_MAX_MM - g_mech.current.lift_mm;
    const float bound = deep_target ? down : cur_down;
    if (fabsf(pan - g_mech.current.pan_deg) > 0.05f ||
        fabsf(pan) >= MECH_REAR_ZONE_ABS_DEG ||
        fabsf(g_mech.current.ext_mm) > 0.05f ||
        (down != 0.0f && !Match_ValidHeight(MATCH_ROUGH_PICK, down)) ||
        (deep_current && down != 0.0f))
    {
      SetMechStatus("ARM: BAD TRAVEL");
      return 0U;
    }
    SetMechStatus(down > 0.0f ? "ARM: DOWN" : "ARM: UP");
    status = Mech_RoughVertical(&g_mech, down, bound);
  }
  else
  {
    if (down != 0.0f && !Match_ValidTravel(down))
    {
      SetMechStatus("ARM: BAD TRAVEL");
      return 0U;
    }
    if (down > 0.0f) { SetMechStatus("ARM: DOWN"); }
    else if (g_mech.current.lift_mm < MECH_LIFT_MAX_MM - 0.05f)
    {
      SetMechStatus("ARM: UP");
    }
    else { SetMechStatus(pan > 0.0f ? "ARM: TRAY +45" : "ARM: FRONT 0"); }
    status = Mech_MoveToSafe(&g_mech, &target, MECH_STEP_TIMEOUT_MS);
  }
  if (status != MECH_OK)
  {
    ReportMechResult(status, "");
    SetChassisStatus("MATCH: ARM ERROR");
    return 0U;
  }
  return ChassisRunAborted() ? 0U : 1U;
}

static uint8_t MatchAlign(MatchStation_t station, float yaw, uint8_t use_arm)
{
  if (use_arm && (g_mech.homed == 0U || g_mech.abort_requested ||
                  fabsf(g_mech.current.pan_deg) > 0.05f ||
                  fabsf(g_mech.current.ext_mm) > 0.05f ||
                  fabsf(g_mech.current.lift_mm - MECH_LIFT_MAX_MM) > 0.05f))
  {
    SetChassisStatus("MATCH: ARM POSE");
    return 0U;
  }
  return RunVisualAlignment(station != MATCH_RAW, yaw, use_arm, 1U);
}

/* Automatic k1_vision pickup returns once for each 0x02, then closes the
 * camera. A wrong color requests a NEW cycle only after that reply. */
static uint8_t MatchWaitColor(uint8_t wanted, uint8_t *received)
{
  static const char *const messages[] = {
    "TRAY: WAIT R/Y/B", "WAIT RED", "WAIT YELLOW", "WAIT BLUE"
  };
  VisionData_t vis;
  uint32_t started, sent, errors, now;
  uint8_t color;
  if (wanted > VISION_COLOR_BLUE || received == NULL) { return 0U; }
  *received = VISION_COLOR_EMPTY;
  SetChassisStatus(messages[wanted]);
  Vision_GetData(&vis);
  errors = vis.rx_error_count;
  started = HAL_GetTick();
  while (!ChassisRunAborted())
  {
    sent = HAL_GetTick();
    if ((uint32_t)(sent - started) >= MATCH_COLOR_TIMEOUT_MS) { break; }
    if (Vision_SendCmd(VISION_CMD_MATERIAL_COLOR) != HAL_OK)
    {
      SetChassisStatus("COLOR: TX ERROR");
      return 0U;
    }
    do
    {
      vTaskDelay(pdMS_TO_TICKS(10U));
      if (ChassisRunAborted()) { return 0U; }
      Vision_GetData(&vis);
      now = HAL_GetTick();
      if (vis.rx_error_count != errors) { SetChassisStatus("COLOR: RX ERROR"); return 0U; }
      if ((uint32_t)(now - started) >= MATCH_COLOR_TIMEOUT_MS)
      {
        SetChassisStatus("COLOR: TIMEOUT");
        return 0U;
      }
    } while (!vis.mat_updated);
    if ((uint32_t)(now - vis.mat_updated_ms) > VISION_REPLY_MAX_AGE_MS ||
        (uint32_t)(now - vis.mat_updated_ms) > (uint32_t)(now - sent) ||
        vis.mat_left > VISION_COLOR_LIGHT_BLUE || vis.mat_right > VISION_COLOR_LIGHT_BLUE ||
        vis.mat_down > VISION_COLOR_LIGHT_BLUE)
    {
      SetChassisStatus("COLOR: BAD FRAME");
      return 0U;
    }
    color = vis.mat_down;
    if (color >= VISION_COLOR_RED && color <= VISION_COLOR_BLUE &&
        (!wanted || wanted == color))
    {
      if (Vision_SendCmd(VISION_CMD_IDLE) != HAL_OK)
      {
        SetChassisStatus("COLOR: IDLE TX ERR");
        return 0U;
      }
      *received = color;
      return ChassisRunAborted() ? 0U : 1U;
    }
    /* Ignore duplicates buffered behind the last reply. No target substitution. */
    if (!MatchPause(100U)) { return 0U; }
  }
  SetChassisStatus("COLOR: TIMEOUT");
  return 0U;
}

static const MatchOps_t match_ops =
{
  MatchAlign, MatchWaitColor, MatchPose, MatchClaw, MatchPause, SetChassisStatus
};

/* The chassis task owns the arm during a match or a height measurement.
 * K4 latches the stop immediately, but never starts a second USART2 writer. */
static uint8_t MatchOwnsArm(ChassisPresetKind_t kind)
{
  return (kind == CHASSIS_PRESET_MATCH_ZONE1 || kind == CHASSIS_PRESET_MATCH_ZONE2 ||
          kind == CHASSIS_PRESET_CAL_TRAY || kind == CHASSIS_PRESET_CAL_ROUGH_PUT ||
          kind == CHASSIS_PRESET_CAL_ROUGH_GET || kind == CHASSIS_PRESET_CAL_STORE ||
          kind == CHASSIS_PRESET_TEST_ARM || kind == CHASSIS_PRESET_FULL_FLOW) ? 1U : 0U;
}

static uint8_t MatchReady(void)
{
  if (!g_mech.homed) { SetChassisStatus("MATCH: K1 HOME"); return 0U; }
  if (!g_mech.lidar_retracted) { SetChassisStatus("ARM: LIDAR BLOCK"); return 0U; }
  if (Servo1_IsBusy() || !isfinite(g_mech.current.pan_deg) ||
      !isfinite(g_mech.current.ext_mm) || !isfinite(g_mech.current.lift_mm) ||
      fabsf(g_mech.current.pan_deg) > 0.05f || fabsf(g_mech.current.ext_mm) > 0.05f ||
      fabsf(g_mech.current.lift_mm - MECH_LIFT_MAX_MM) > 0.05f)
  {
    SetChassisStatus("CHECK ARM HOME");
    return 0U;
  }
  return 1U;
}

static void ShowRoughDrop(float mm)
{
  char line[24];
  uint32_t n = (uint32_t)(mm * 100.0f + 0.5f);
  (void)snprintf(line, sizeof(line), "M6 %lu.%02lu mm",
                 (unsigned long)(n / 100U), (unsigned long)(n % 100U));
  SetMechStatus(line);
}

/* Hold-to-lower calibration shared by CAL 14-17 (all allow > 85 mm).
 * Never infer distance from time. Keep the live reading and final result
 * referenced to home even after several independent jogs. */
static void MeasureMatchHeight(MatchHeight_t which)
{
  char prompt[24];
  float distance = 0.0f;
  float increment = 0.0f;
  MechStatus_t status;
  const float pan = (which == MATCH_TRAY_PICK) ? MATCH_TRAY_PAN_DEG : 0.0f;
  uint8_t limit = 0U;
  uint8_t accepted = 0U;
  if ((unsigned int)which >= MATCH_HEIGHT_COUNT || !MatchReady()) { return; }
  if (!MatchClaw(0U) || !MatchPose(pan, 0.0f)) { goto fail; }
  ShowRoughDrop(0.0f);
  (void)snprintf(prompt, sizeof(prompt), "%u HOLD K2 DOWN",
                 (unsigned int)(14U + (unsigned int)which));
  SetChassisStatus(prompt);
  taskENTER_CRITICAL();
  jog_confirm = 0U;
  jog_stop = 1U;
  jog_held = 0U;
  jog_lockout = 0U;
  jog_ready = 1U;
  jog_waiting = 1U;
  taskEXIT_CRITICAL();
  for (;;)
  {
    uint8_t begin = 0U;
    if (ChassisRunAborted() || g_mech.abort_requested) { goto fail; }
    taskENTER_CRITICAL();
    if (jog_confirm || (jog_held && !jog_stop && !limit))
    {
      jog_waiting = 0U;
      begin = 1U;
    }
    taskEXIT_CRITICAL();
    if (!begin) { vTaskDelay(pdMS_TO_TICKS(10U)); continue; }
    if (jog_confirm) { break; }
    SetChassisStatus("RELEASE K2 TO STOP");
    status = Mech_JogLiftDown(&g_mech, &jog_stop, &increment, ShowRoughDrop);
    if (ChassisRunAborted() || g_mech.abort_requested) { goto fail; }
    if (status != MECH_OK && status != MECH_ERR_DROP_LIMIT &&
        status != MECH_ERR_DROP_CANCELLED)
    {
      ReportMechResult(status, "");
      goto fail;
    }
    distance = MECH_LIFT_MAX_MM - g_mech.current.lift_mm;
    limit = (status == MECH_ERR_DROP_LIMIT);
    accepted = !limit && distance > 0.05f && Match_ValidHeight(which, distance);
    ShowRoughDrop(distance);
    SetChassisStatus(limit ? "LIMIT K1 UP NO SAVE" :
                     (accepted ? "K2 DOWN K1 SAVE+UP" : prompt));
    taskENTER_CRITICAL();
    jog_stop = 1U;
    jog_held = 0U;
    jog_lockout = limit;
    jog_waiting = 1U;
    taskEXIT_CRITICAL();
  }
  jog_ready = 0U;
  if (ChassisRunAborted()) { goto fail; }
  SetChassisStatus("M6 RETURN TOP");
  status = Mech_RoughVertical(&g_mech, 0.0f, distance);
  if (status != MECH_OK || ChassisRunAborted())
  {
    if (status != MECH_OK) { ReportMechResult(status, ""); }
    goto fail;
  }
  if (pan != 0.0f && !MatchPose(0.0f, 0.0f)) { goto fail; }
  taskENTER_CRITICAL();
  if (accepted && !ChassisRunAborted())
  {
    match_cal.travel_mm[which] = distance;
  }
  taskEXIT_CRITICAL();
  if (ChassisRunAborted()) { goto fail; }
  ShowRoughDrop(distance);
  SetChassisStatus(accepted ? "CAL OK (RAM)" : "CAL NOT SAVED");
  return;
fail:
  jog_ready = jog_waiting = jog_held = 0U;
  jog_stop = 1U;
  Servo1_RequestHold();
  (void)Mech_EmergencyStop(&g_mech);
  SetChassisStatus("CAL STOP K1 HOME");
}

/* Standalone in-place arm verification (18/18 TEST PICK/PUT):
 * Place 1 material straight ahead (0 deg, turntable height) and clear front
 * during the 2s pause after Step 1 so Steps 2-4 can lower 180.40 mm to ground.
 * Step 1: RAW pick (78.43) -> lift -> pan +45 -> drop on tray -> pan 0
 * Step 2: pan +45 -> 14 TRAY GET (78.43) -> pan 0 -> 15 ROUGH PUT (180.40)
 * Step 3: 16 ROUGH GET (180.40) -> lift -> pan +45 -> drop on tray -> pan 0
 * Step 4: pan +45 -> 14 TRAY GET (78.43) -> pan 0 -> 17 STORE PUT (180.40) */
static void RunArmPickPlaceTest(void)
{
  const float *mm = match_cal.travel_mm;
  unsigned int i;

  if (!MatchReady()) { return; }
  if (!Match_ValidTravel(MATCH_RAW_PICK_MM))
  {
    SetChassisStatus("TEST: BAD HEIGHT");
    return;
  }
  for (i = 0U; i < MATCH_HEIGHT_COUNT; ++i)
  {
    if (!Match_ValidHeight((MatchHeight_t)i, mm[i]))
    {
      SetChassisStatus("TEST: BAD HEIGHT");
      return;
    }
  }

  /* 1. Pick straight ahead (0 deg, 78.43 mm), lift to top, pan +45 to drop on tray, return 0. */
  SetChassisStatus("T1/4 RAW->TRAY");
  if (!MatchClaw(0U) || !MatchPose(0.0f, MATCH_RAW_PICK_MM) || !MatchClaw(1U) ||
      !MatchPose(0.0f, 0.0f) || !MatchPose(MATCH_TRAY_PAN_DEG, 0.0f) ||
      !MatchClaw(0U) || !MatchPose(0.0f, 0.0f))
  {
    goto fail;
  }
  SetChassisStatus("T1 OK CLEAR 2s");
  if (!MatchPause(2000U)) { goto fail; }

  /* 2. Pan +45 to pick from tray (14), return 0, place onto ground (15). */
  SetChassisStatus("T2/4 TRAY->RGH");
  if (!MatchPose(MATCH_TRAY_PAN_DEG, 0.0f) ||
      !MatchPose(MATCH_TRAY_PAN_DEG, mm[MATCH_TRAY_PICK]) || !MatchClaw(1U) ||
      !MatchPose(MATCH_TRAY_PAN_DEG, 0.0f) || !MatchPose(0.0f, 0.0f) ||
      !MatchPose(0.0f, mm[MATCH_ROUGH_PLACE]) || !MatchClaw(0U) ||
      !MatchPose(0.0f, 0.0f) || !MatchPause(MATCH_PROCESS_WAIT_MS))
  {
    goto fail;
  }

  /* 3. Pick back up from ground (16), lift, pan +45 to drop on tray, return 0. */
  SetChassisStatus("T3/4 RGH->TRAY");
  if (!MatchPose(0.0f, mm[MATCH_ROUGH_PICK]) || !MatchClaw(1U) ||
      !MatchPose(0.0f, 0.0f) || !MatchPose(MATCH_TRAY_PAN_DEG, 0.0f) ||
      !MatchClaw(0U) || !MatchPose(0.0f, 0.0f) || !MatchPause(MATCH_PROCESS_WAIT_MS))
  {
    goto fail;
  }

  /* 4. Re-pick from tray (14) and place onto ground (17). */
  SetChassisStatus("T4/4 TRAY->STR");
  if (!MatchPose(MATCH_TRAY_PAN_DEG, 0.0f) ||
      !MatchPose(MATCH_TRAY_PAN_DEG, mm[MATCH_TRAY_PICK]) || !MatchClaw(1U) ||
      !MatchPose(MATCH_TRAY_PAN_DEG, 0.0f) || !MatchPose(0.0f, 0.0f) ||
      !MatchPose(0.0f, mm[MATCH_STORE_PLACE]) || !MatchClaw(0U) ||
      !MatchPose(0.0f, 0.0f))
  {
    goto fail;
  }

  SetMechStatus("ARM: TOP, FRONT");
  SetChassisStatus("TEST PICK/PUT OK");
  return;

fail:
  Servo1_RequestHold();
  if (g_mech.homed)
  {
    (void)Mech_EmergencyStop(&g_mech);
    SetMechStatus("ARM STOP K1:HOME");
  }
  if (ChassisRunAborted()) { SetChassisStatus("CAR: STOPPED"); }
}

/* Read-only UART address scan (19/19 SCAN MOTOR ID):
 * Sends 0x3A read-status across addresses 1..32 on USART3 (chassis wheels) and
 * 1..16 on USART2 (arm axes), displaying online IDs on the ST7735 OLED lines. */
static void ScanMotorBusToLine(MotorId_t bus_motor, const char *prefix,
                               uint8_t max_addr, char out[24])
{
  uint8_t found[16];
  uint8_t first_flags = 0U;
  uint8_t count = 0U;
  uint8_t addr;

  for (addr = 1U; addr <= max_addr; addr++)
  {
    uint8_t flags = 0U;
    if (ChassisRunAborted())
    {
      (void)snprintf(out, 24U, "%s: ABORTED", prefix);
      return;
    }
    if (Motor_UART_ProbeAddress(bus_motor, addr, &flags, 20U) == HAL_OK)
    {
      if (count == 0U) { first_flags = flags; }
      if (count < (uint8_t)(sizeof(found) / sizeof(found[0])))
      {
        found[count] = addr;
      }
      count++;
    }
  }

  if (count == 0U)
  {
    (void)snprintf(out, 24U, "%s: NONE (0)", prefix);
  }
  else if (count == 1U)
  {
    (void)snprintf(out, 24U, "%s: ID=%u F=%02X", prefix,
                   (unsigned int)found[0], (unsigned int)first_flags);
  }
  else
  {
    size_t pos = (size_t)snprintf(out, 24U, "%s:", prefix);
    uint8_t i;
    uint8_t shown = (count < (uint8_t)(sizeof(found) / sizeof(found[0]))) ?
                    count : (uint8_t)(sizeof(found) / sizeof(found[0]));
    for (i = 0U; i < shown && pos < 20U; i++)
    {
      int n = snprintf(&out[pos], 24U - pos, " %u", (unsigned int)found[i]);
      if (n <= 0 || (pos + (size_t)n) >= 21U) { break; }
      pos += (size_t)n;
    }
  }
}

static void RunMotorBusScan(void)
{
  char u3_line[24] = {0};
  char u2_line[24] = {0};

  SetChassisStatus("SCAN U3 (1..32)...");
  ScanMotorBusToLine(MOTOR_ID_1, "U3", 32U, u3_line);
  SetChassisStatus(u3_line);
  if (ChassisRunAborted()) { return; }

  SetMechStatus("SCAN U2 (1..16)...");
  ScanMotorBusToLine(MOTOR_ID_5, "U2", 16U, u2_line);
  SetMechStatus(u2_line);
}

static void FormatLastRxHex(const char *tag, char out[24])
{
  uint8_t rx[8] = {0U};
  HAL_StatusTypeDef rx_st = HAL_TIMEOUT;
  uint8_t len = Motor_UART_GetLastRx(rx, sizeof(rx), &rx_st);

  if (len == 0U)
  {
    (void)snprintf(out, 24U, "%s RX:TIMEOUT", tag);
    return;
  }
  if (len > 4U) { len = 4U; }
  {
    size_t pos = (size_t)snprintf(out, 24U, "%s RX:", tag);
    uint8_t i;
    for (i = 0U; i < len && pos < 21U; i++)
    {
      int n = snprintf(&out[pos], 24U - pos, (i == 0U) ? "%02X" : " %02X",
                       (unsigned int)rx[i]);
      if (n <= 0 || (pos + (size_t)n) >= 24U) { break; }
      pos += (size_t)n;
    }
  }
}

/* Switch M5 (USART2 addr 1, pan motor) from X firmware to Emm firmware
 * (01 D5 69 01 01 6B), wait 350 ms, then probe status (0x3A) and safe 0-RPM
 * Emm speed (0xF6). */
static void RunSwitchM4ToEmm(void)
{
  char detail[24] = {0};
  uint8_t flags = 0U;
  HAL_StatusTypeDef st;

  SetChassisStatus("M5->EMM: SEND D5...");
  SetMechStatus("WAIT M5 REPLY...");

  st = Motor_UART_SetFirmwareType(MOTOR_ID_5, 1U, 1U);
  if (st != HAL_OK)
  {
    FormatLastRxHex("D5", detail);
    SetChassisStatus("M5 D5 ERR (NO EMM)");
    SetMechStatus(detail);
    return;
  }

  vTaskDelay(pdMS_TO_TICKS(350U));
  if (ChassisRunAborted()) { return; }

  st = Motor_UART_ProbeAddress(MOTOR_ID_5, 1U, &flags, 40U);
  if (Motor_UART_SetSpeed(MOTOR_ID_5, 0U, 0U, 0U, 0U) == HAL_OK)
  {
    SetChassisStatus("M5->EMM OK! F6:OK");
    if (st == HAL_OK)
    {
      (void)snprintf(detail, sizeof(detail), "M5 F=%02X REBOOT CAR",
                     (unsigned int)flags);
    }
    else
    {
      (void)snprintf(detail, sizeof(detail), "M5 EMM REBOOT CAR");
    }
    SetMechStatus(detail);
  }
  else
  {
    FormatLastRxHex("F6", detail);
    SetChassisStatus("M5 D5 OK -> REBOOT");
    SetMechStatus(detail);
  }
}



static uint8_t FullFlow_AbortNow(void)
{
  if (ChassisRunAborted() != 0U)
  {
    (void)Vision_SendCmd(VISION_CMD_IDLE);
    (void)Mech_EmergencyStop(&g_mech);
    StopChassisImmediate();
    return 1U;
  }
  return 0U;
}

static void FullFlow_ReportMechErr(MechStatus_t status)
{
  char diag[24];
  if (status == MECH_ERR_ABORTED)
  {
    (void)Vision_SendCmd(VISION_CMD_IDLE);
    (void)Mech_EmergencyStop(&g_mech);
    StopChassisImmediate();
    return;
  }
  (void)Vision_SendCmd(VISION_CMD_IDLE);
  Chassis_StopImmediate(&g_chassis);
  if (status == MECH_ERR_OUT_OF_RANGE)
  {
    SetChassisStatus("FULL: ARM RANGE ERR");
  }
  else
  {
    (void)snprintf(diag, sizeof(diag), "FULL M%u E%u F%02X",
                   (unsigned int)g_mech.fault_motor,
                   (unsigned int)status,
                   (unsigned int)g_mech.fault_flags);
    SetChassisStatus(diag);
  }
}

static uint8_t FullFlow_WaitMaterialInBox(const char *tag)
{
  char msg[24];

  (void)snprintf(msg, sizeof(msg), "%s: WAIT MAT...", tag);
  SetChassisStatus(msg);

  for (;;)
  {
    VisionData_t vis;
    uint32_t started;
    uint32_t now;

    if (FullFlow_AbortNow() != 0U) { return 0U; }

    Vision_ClearUpdatedFlags((uint8_t)(1U << VISION_RX_MATERIAL_COLOR));
    if (Vision_SendCmd(VISION_CMD_MATERIAL_COLOR) != HAL_OK)
    {
      SetChassisStatus("FULL: VIS TX ERR");
      return 0U;
    }

    started = HAL_GetTick();
    do
    {
      vTaskDelay(pdMS_TO_TICKS(10U));
      Vision_GetData(&vis);
      now = HAL_GetTick();
    } while ((vis.mat_updated == 0U) && (ChassisRunAborted() == 0U) &&
             ((uint32_t)(now - started) < VISION_REPLY_TIMEOUT_MS));

    if (FullFlow_AbortNow() != 0U) { return 0U; }

    if ((vis.mat_updated == 0U) ||
        ((uint32_t)(now - vis.mat_updated_ms) > VISION_REPLY_MAX_AGE_MS))
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      SetChassisStatus("FULL: VIS TIMEOUT");
      return 0U;
    }
    if ((vis.mat_left > VISION_COLOR_LIGHT_BLUE) ||
        (vis.mat_right > VISION_COLOR_LIGHT_BLUE) ||
        (vis.mat_down > VISION_COLOR_LIGHT_BLUE))
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      SetChassisStatus("FULL: VIS INVALID");
      return 0U;
    }
    if (vis.mat_down == VISION_COLOR_EMPTY)
    {
      continue;
    }
    (void)Vision_SendCmd(VISION_CMD_IDLE);
    return 1U;
  }
}

static uint8_t FullFlow_GrabReturnSameDist(const MechPose_t *work_pose,
                                           const char *tag)
{
  MechPose_t down_pose = *work_pose;
  MechStatus_t mstat;
  char msg[24];

  down_pose.lift_mm = work_pose->lift_mm - PICK_TRAVEL_MM;

  /* 1. Descend straight down to calibrated pick height. */
  (void)snprintf(msg, sizeof(msg), "%s: DOWN", tag);
  SetChassisStatus(msg);
  mstat = Mech_MoveToSafe(&g_mech, &down_pose, MECH_STEP_TIMEOUT_MS);
  if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return 0U; }
  if (FullFlow_AbortNow() != 0U) { return 0U; }

  /* 2. Close claw (+12 deg). */
  (void)snprintf(msg, sizeof(msg), "%s: GRIP", tag);
  SetChassisStatus(msg);
  if (RunServo1ForChassis(Servo1_RequestRight12, "FULL: CLAW TIMEOUT") == 0U)
  {
    if (FullFlow_AbortNow() != 0U) { return 0U; }
    return 0U;
  }

  /* 3. Ascend exact same vertical distance back to work_pose->lift_mm. */
  (void)snprintf(msg, sizeof(msg), "%s: UP", tag);
  SetChassisStatus(msg);
  mstat = Mech_MoveToSafe(&g_mech, work_pose, MECH_STEP_TIMEOUT_MS);
  if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return 0U; }
  if (FullFlow_AbortNow() != 0U) { return 0U; }
  return 1U;
}

static void RunFullFlow(void)
{
  MechPose_t base_pose;
  MechPose_t drop_pose;
  MechStatus_t mstat;
  ChassisStatus_t cstat;
  uint8_t i;
  float yaw1;
  float yaw2;
  char tag[8];
  char msg[24];

  if (g_mech.homed == 0U)
  {
    SetChassisStatus("FULL: HOME K1 FIRST");
    return;
  }

  base_pose = g_mech.current;
  base_pose.lift_mm = MECH_LIFT_MAX_MM;
  drop_pose = base_pose;
  drop_pose.pan_deg = base_pose.pan_deg + FULL_FLOW_PAN_LEFT_DEG;

  if ((drop_pose.pan_deg > MECH_PAN_MAX_DEG) ||
      (drop_pose.pan_deg < MECH_PAN_MIN_DEG))
  {
    SetChassisStatus("FULL: ARM POSE ERR");
    return;
  }

  if (FullFlow_AbortNow()) { return; }

  /* Ensure M6 starts at 90.00 mm so every pick descends & ascends 78.43 mm. */
  if (fabsf(g_mech.current.lift_mm - base_pose.lift_mm) > 0.05f)
  {
    SetChassisStatus("FULL: LIFT 90mm");
    mstat = Mech_MoveToSafe(&g_mech, &base_pose, MECH_STEP_TIMEOUT_MS);
    if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return; }
    if (FullFlow_AbortNow() != 0U) { return; }
  }

  /* Phase 1: Align chassis to turntable material first, then grab/drop 3 materials. */
  if (RunChassisMatAlign() == 0U) { return; }
  if (FullFlow_AbortNow() != 0U) { return; }

  for (i = 0U; i < FULL_FLOW_PICK_COUNT; i++)
  {
    (void)snprintf(tag, sizeof(tag), "P%u/3", (unsigned int)(i + 1U));

    if (i > 0U)
    {
      (void)snprintf(msg, sizeof(msg), "%s: OPEN", tag);
      SetChassisStatus(msg);
      if (RunServo1ForChassis(Servo1_RequestLeft90, "FULL: CLAW TIMEOUT") == 0U)
      {
        (void)FullFlow_AbortNow();
        return;
      }
    }

    if (FullFlow_WaitMaterialInBox(tag) == 0U) { return; }
    if (FullFlow_GrabReturnSameDist(&base_pose, tag) == 0U) { return; }

    /* Turn arm left 45 deg and release material onto tray. */
    (void)snprintf(msg, sizeof(msg), "%s: PAN +45", tag);
    SetChassisStatus(msg);
    mstat = Mech_MoveToSafe(&g_mech, &drop_pose, MECH_STEP_TIMEOUT_MS);
    if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return; }
    if (FullFlow_AbortNow() != 0U) { return; }

    (void)snprintf(msg, sizeof(msg), "%s: DROP", tag);
    SetChassisStatus(msg);
    if (RunServo1ForChassis(Servo1_RequestLeft90, "FULL: CLAW TIMEOUT") == 0U)
    {
      (void)FullFlow_AbortNow();
      return;
    }

    /* Return arm to base pan (0 deg) for next pick / clear camera before driving. */
    (void)snprintf(msg, sizeof(msg), "%s: PAN 0", tag);
    SetChassisStatus(msg);
    mstat = Mech_MoveToSafe(&g_mech, &base_pose, MECH_STEP_TIMEOUT_MS);
    if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return; }
    if (FullFlow_AbortNow() != 0U) { return; }
  }

  /* Phase 2: Gyro +90 deg -> straight 1.67 m -> gyro +90 deg. */
  SetChassisStatus("FULL: TURN +90 (1)");
  cstat = Chassis_UpdateImu(&g_chassis);
  if (cstat != CHASSIS_OK) { ReportChassisError(cstat); return; }
  yaw1 = Chassis_WrapDeg180(g_chassis.last_yaw_rel_deg + FULL_FLOW_TURN_DEG);
  cstat = Chassis_TurnToYaw(&g_chassis, yaw1, CHASSIS_TURN_TIMEOUT);
  if (cstat != CHASSIS_OK) { ReportChassisError(cstat); return; }
  if (FullFlow_AbortNow() != 0U) { return; }

  SetChassisStatus("FULL: DRIVE 1.67m");
  cstat = Chassis_MoveLinear(&g_chassis, FULL_FLOW_DRIVE_M, 0.0f,
                             yaw1, CHASSIS_MOVE_TIMEOUT);
  if (cstat != CHASSIS_OK) { ReportChassisError(cstat); return; }
  if (FullFlow_AbortNow() != 0U) { return; }

  SetChassisStatus("FULL: TURN +90 (2)");
  cstat = Chassis_UpdateImu(&g_chassis);
  if (cstat != CHASSIS_OK) { ReportChassisError(cstat); return; }
  yaw2 = Chassis_WrapDeg180(g_chassis.last_yaw_rel_deg + FULL_FLOW_TURN_DEG);
  cstat = Chassis_TurnToYaw(&g_chassis, yaw2, CHASSIS_TURN_TIMEOUT);
  if (cstat != CHASSIS_OK) { ReportChassisError(cstat); return; }
  if (FullFlow_AbortNow() != 0U) { return; }

  /* Phase 3: Enable ring_2 recognition and align using black line + ring_2 center. */
  if (RunChassisRingAlign() == 0U) { return; }
  if (FullFlow_AbortNow() != 0U) { return; }

  /* Phase 4: Turn arm left 45 deg and grab directly when material is in DOWN box (no chassis move). */
  SetChassisStatus("FINAL: PAN +45");
  mstat = Mech_MoveToSafe(&g_mech, &drop_pose, MECH_STEP_TIMEOUT_MS);
  if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return; }
  if (FullFlow_AbortNow() != 0U) { return; }

  if (RunServo1ForChassis(Servo1_RequestLeft90, "FULL: CLAW TIMEOUT") == 0U)
  {
    (void)FullFlow_AbortNow();
    return;
  }
  if (FullFlow_WaitMaterialInBox("FINAL") == 0U) { return; }
  if (FullFlow_GrabReturnSameDist(&drop_pose, "FINAL") == 0U) { return; }

  /* Phase 5: Turn arm back to 0 deg over ring_2, descend 78.43 mm, place, and ascend 78.43 mm. */
  SetChassisStatus("PLACE: PAN 0");
  mstat = Mech_MoveToSafe(&g_mech, &base_pose, MECH_STEP_TIMEOUT_MS);
  if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return; }
  if (FullFlow_AbortNow() != 0U) { return; }

  {
    MechPose_t place_down = base_pose;
    place_down.lift_mm = base_pose.lift_mm - PICK_TRAVEL_MM;

    SetChassisStatus("PLACE: DOWN");
    mstat = Mech_MoveToSafe(&g_mech, &place_down, MECH_STEP_TIMEOUT_MS);
    if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return; }
    if (FullFlow_AbortNow() != 0U) { return; }

    SetChassisStatus("PLACE: DROP");
    if (RunServo1ForChassis(Servo1_RequestLeft90, "FULL: CLAW TIMEOUT") == 0U)
    {
      (void)FullFlow_AbortNow();
      return;
    }

    SetChassisStatus("PLACE: UP");
    mstat = Mech_MoveToSafe(&g_mech, &base_pose, MECH_STEP_TIMEOUT_MS);
    if (mstat != MECH_OK) { FullFlow_ReportMechErr(mstat); return; }
    if (FullFlow_AbortNow() != 0U) { return; }
  }

  SetChassisStatus("FULL FLOW DONE!");
}

static uint8_t TurnMapChassis(const char *label, unsigned int leg,
                              unsigned int legs, float yaw)
{
  ChassisStatus_t status;
  char text[24];

  (void)snprintf(text, sizeof(text), "%s %u/%u TURN", label, leg, legs);
  SetChassisStatus(text);
  if (ChassisRunAborted() != 0U)
  {
    StopChassisImmediate();
    return 0U;
  }
  status = Chassis_TurnToYaw(&g_chassis, yaw, CHASSIS_TURN_TIMEOUT);
  if ((status != CHASSIS_OK) || (ChassisRunAborted() != 0U))
  {
    Chassis_StopImmediate(&g_chassis);
    ReportChassisError(status == CHASSIS_OK ? CHASSIS_ERR_ABORTED : status);
    return 0U;
  }
  return 1U;
}

/* Fig. 1: vehicle centre in mm, X right and Y down from the upper left.
 * Each heading is the stopped orientation, CCW from map-down. */
static uint8_t RequestOpeningRoute(uint8_t zone)
{
  uint32_t started = HAL_GetTick();
  SetChassisStatus("ROS: SCAN...");
  if (Vision_RequestRoute(zone) != HAL_OK)
  {
    SetChassisStatus("ROS: TX ERROR");
    return 0U;
  }
  while (!ChassisRunAborted() && (HAL_GetTick()-started < 35000U))
  {
    VisionRouteState_t state = Vision_RouteState();
    if (state == ROUTE_READY) { return 1U; }
    if (state != ROUTE_WAIT) { break; }
    vTaskDelay(pdMS_TO_TICKS(10U));
  }
  SetChassisStatus(Vision_RouteState() == ROUTE_INVALID ? "ROS: NO ROUTE" : "ROS: TIMEOUT");
  Vision_CancelRoute();
  return 0U;
}

static void RunMapRoute(const ChassisCalPreset_t *preset, MatchRun_t *run)
{
  enum { FACE_LEFT = -90, FACE_DOWN = 0, FACE_RIGHT = 90, FACE_UP = 180 };
  typedef struct
  {
    int16_t x_mm;
    int16_t y_mm;
    int16_t heading_deg;
    const char *station;
  } MapPoint_t;

  const uint8_t zone1 = (preset->kind == CHASSIS_PRESET_MAP_ZONE1 ||
                         preset->kind == CHASSIS_PRESET_VIS_ZONE1 ||
                         preset->kind == CHASSIS_PRESET_MATCH_ZONE1);
  float yaw_offset = 0.0f;
  const int16_t start = zone1 ? FACE_DOWN : FACE_UP;
  const MapPoint_t home = {2250, zone1 ? 150 : 2250, start, NULL};
  const MapPoint_t entry = {2100, zone1 ? 300 : 2100, start, NULL};
  const MapPoint_t qr = {2100, 1200, start, "QR"};
  const MapPoint_t crossing = {1200, 1200, start, NULL};
  /* On return, Z2 restores its initial heading at the QR board. */
  static const MapPoint_t past_qr = {2100, 1200, FACE_DOWN, NULL};
  static const MapPoint_t raw = {1200, 380, FACE_LEFT, "RAW"};
  /* Turn 50 mm short of ROUGH to clear the bench with a folded 300 mm square. */
  static const MapPoint_t rough_approach = {1200, 2000, FACE_DOWN, NULL};
  static const MapPoint_t rough = {1200, 2050, FACE_RIGHT, "ROUGH"};
  static const MapPoint_t corner = {350, 2050, FACE_RIGHT, NULL};
  static const MapPoint_t store = {350, 1200, FACE_DOWN, "STORE"};
  static const MapPoint_t from_store = {1200, 1200, FACE_DOWN, NULL};
  /* Reuse the same stations in both batches without copying them onto the task stack. */
  const MapPoint_t *const fixed_path[] =
  {
    &home, &entry, &qr, &crossing,
    &raw, &rough_approach, &rough, &corner, &store, &from_store,
    &raw, &rough_approach, &rough, &corner, &store,
    &past_qr, &entry, &home
  };
  const MapPoint_t *const *path = fixed_path;
  unsigned int legs = sizeof(fixed_path) / sizeof(fixed_path[0]) - 1U;
  unsigned int i;
  char text[24];

  if (preset >= &chassis_presets[ROS_FIRST_PRESET])
  {
    /* Single chassis task. Keep the bounded route out of the FreeRTOS stack. */
    static MapPoint_t via[VISION_ROUTE_MAX];
    static const MapPoint_t *dynamic_path[VISION_ROUTE_MAX+1U];
    const MapPoint_t *const docks[] = {&qr,&raw,&rough,&store,&raw,&rough,&store,&home};
    const int16_t heading[] = {start,start,FACE_DOWN,FACE_RIGHT,FACE_DOWN,FACE_DOWN,FACE_RIGHT,FACE_DOWN};
    uint8_t n = 0U, next = 0U;
    const VisionRoutePoint_t *points = Vision_GetRoute(&n);
    dynamic_path[0] = &home;
    /* Check every point before the first wheel command, including both batches
     * and the last return. Reuse station pointers for turns and Match_Visit. */
    for (i = 0U; points != NULL && i < n && next < 8U; ++i)
    {
      const int x = points[i].x_mm;
      const int y = 2400 - (int)points[i].y_mm;
      const MapPoint_t *prev = dynamic_path[i];
      if (x < 150 || x > 2250 || y < 150 || y > 2250 ||
          (x == prev->x_mm && y == prev->y_mm)) { break; }
      if (points[i].dock)
      {
        const MapPoint_t *stop = docks[next];
        if (points[i].dock != next+1U || x != stop->x_mm || y != stop->y_mm ||
            (stop == &rough && (prev->x_mm != rough_approach.x_mm ||
                                prev->y_mm != rough_approach.y_mm))) { break; }
        dynamic_path[i+1U] = stop;
        ++next;
      }
      else
      {
        int16_t face = heading[next];
        if (next == 7U && x == entry.x_mm && y == entry.y_mm) { face = start; }
        via[i] = (MapPoint_t){(int16_t)x, (int16_t)y, face, NULL};
        dynamic_path[i+1U] = &via[i];
      }
    }
    Vision_CancelRoute();
    if (i != n || next != 8U)
    {
      SetChassisStatus("ROS: BAD PATH");
      return;
    }
    path = dynamic_path;
    legs = n;
  }

  for (i = 1U; i <= legs; i++)
  {
    ChassisStatus_t status;
    const MapPoint_t *to = path[i];
    const MapPoint_t *from = path[i - 1U];
    const float dx = (to->x_mm - from->x_mm) * 0.001f;
    const float dy = (to->y_mm - from->y_mm) * 0.001f;
    /* At RAW, approach without turning at the crossing. Face the gripper
     * toward the turntable on arrival, then turn again after the dwell. */
    const int16_t travel = (to == &raw) ? from->heading_deg : to->heading_deg;
    const float yaw = Chassis_WrapDeg180((float)(travel - start) + yaw_offset);
    float forward, left;

    if ((travel != from->heading_deg) &&
        (TurnMapChassis(preset->run_label, i, legs, yaw) == 0U))
    {
      return;
    }

    /* Map displacement -> body forward / left; yaw is relative to start. */
    switch (travel)
    {
      case FACE_DOWN:  forward =  dy; left =  dx; break;
      case FACE_UP:    forward = -dy; left = -dx; break;
      case FACE_LEFT:  forward = -dx; left =  dy; break;
      case FACE_RIGHT: forward =  dx; left = -dy; break;
      default: ReportChassisError(CHASSIS_ERR_PARAM); return;
    }
    (void)snprintf(text, sizeof(text), "%s %u/%u %s", preset->run_label,
                   i, legs, to->station ? to->station : (i == legs ? "HOME" : "MOVE"));
    SetChassisStatus(text);
    if (ChassisRunAborted() != 0U)
    {
      StopChassisImmediate();
      return;
    }
    status = Chassis_MoveLinear(&g_chassis, forward, left, yaw, CHASSIS_MOVE_TIMEOUT);
    if (status != CHASSIS_OK)
    {
      Chassis_StopImmediate(&g_chassis);
      ReportChassisError(status);
      return;
    }
    if (travel != to->heading_deg)
    {
      const float stop_yaw = Chassis_WrapDeg180((float)(to->heading_deg - start) + yaw_offset);
      if (TurnMapChassis(preset->run_label, i, legs, stop_yaw) == 0U)
      {
        return;
      }
      SetChassisStatus(text);
    }
    if (run != NULL && (to == &raw || to == &rough || to == &store))
    {
      const MatchStation_t station = (to == &raw) ? MATCH_RAW :
                                     ((to == &rough) ? MATCH_ROUGH : MATCH_STORE);
      const float nominal = (float)(to->heading_deg - start);
      const float facing = Chassis_WrapDeg180(nominal + yaw_offset);
      /* The turn on arrival at RAW is finished before the first camera request. */
      (void)snprintf(text, sizeof(text), "%s B%u %s", preset->run_label,
                     (unsigned int)(1U + run->completed / 3U), to->station);
      SetChassisStatus(text);
      if (ChassisRunAborted() || !MatchPause(MATCH_ARM_SETTLE_MS)) { return; }
      if (!Match_Visit(run, station, facing, &match_ops)) { return; }
      if (ChassisRunAborted()) { return; }
      if ((station != MATCH_RAW) || (last_align_line_locked != 0U))
      {
        /* Preserve the latest line-corrected heading in the start frame.
         * Replacing this offset avoids adding the same bias every visit. */
        status = Chassis_UpdateImu(&g_chassis);
        if (status != CHASSIS_OK) { ReportChassisError(status); return; }
        if (fabsf(Chassis_WrapDeg180(g_chassis.last_yaw_rel_deg - facing)) >
            MATCH_ADJUST_YAW_DEG)
        {
          SetChassisStatus("MATCH: YAW DRIFT");
          return;
        }
        yaw_offset = Chassis_WrapDeg180(g_chassis.last_yaw_rel_deg - nominal);
      }
      if (run->use_arm)
      {
        if (!MatchReady()) { return; }
        SetMechStatus("ARM: TOP, FRONT");
      }
      if (!MatchPause(CHASSIS_SQR_PAUSE_MS)) { return; }
    }
    else if (i < legs)
    {
      uint32_t pause_ms = to->station ? MAP_STATION_PAUSE_MS : CHASSIS_SQR_PAUSE_MS;
      (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(pause_ms));
    }
  }

  if (ChassisRunAborted() != 0U)
  {
    StopChassisImmediate();
    return;
  }
  if (run != NULL)
  {
    if (!Match_Done(run)) { SetChassisStatus("MATCH: INCOMPLETE"); return; }
    run->returned_home = 1U;
    (void)snprintf(text, sizeof(text), "%s HOME 6/6 OK", preset->run_label);
    SetChassisStatus(text);
  }
  else { SetChassisStatus(zone1 ? "Z1 HOME OK" : "Z2 HOME OK"); }
}

static void RunChassisPreset(uint8_t preset_index)
{
  static const float square_dx[4] = { 1.00f,  0.00f, -1.00f,  0.00f};
  static const float square_dy[4] = { 0.00f,  1.00f,  0.00f, -1.00f};
  static const char *const square_labels[4] =
  {
    "SQR 1/4 FWD 1.0m",
    "SQR 2/4 LFT 1.0m",
    "SQR 3/4 BCK 1.0m",
    "SQR 4/4 RGT 1.0m"
  };
  const ChassisCalPreset_t *preset;
  ChassisStatus_t status;
  char prefix[12];

  if (preset_index >= CHASSIS_PRESET_COUNT)
  {
    return;
  }
  preset = &chassis_presets[preset_index];

  if (ChassisRunAborted()) { StopChassisImmediate(); return; }
  if (preset->kind == CHASSIS_PRESET_SCAN_BUS)
  {
    RunMotorBusScan();
    return;
  }
  if (preset->kind == CHASSIS_PRESET_M4_EMM)
  {
    RunSwitchM4ToEmm();
    return;
  }
  if (preset->kind == CHASSIS_PRESET_TEST_ARM)
  {
    RunArmPickPlaceTest();
    return;
  }
  if (preset->kind >= CHASSIS_PRESET_CAL_TRAY &&
      preset->kind <= CHASSIS_PRESET_CAL_STORE)
  {
    MeasureMatchHeight((MatchHeight_t)(preset->kind - CHASSIS_PRESET_CAL_TRAY));
    return;
  }
  if (preset_index >= ROS_FIRST_PRESET)
  {
    uint8_t zone = (preset->kind == CHASSIS_PRESET_MAP_ZONE1 ||
                    preset->kind == CHASSIS_PRESET_VIS_ZONE1 ||
                    preset->kind == CHASSIS_PRESET_MATCH_ZONE1) ? 1U : 2U;
    if (MatchOwnsArm(preset->kind) && !MatchReady()) { return; }
    if (!RequestOpeningRoute(zone) || ChassisRunAborted()) { return; }
  }
  /* Capture current stationary heading as 0.00 deg and Gz stationary bias. */
  status = Chassis_CaptureHeadingZero(&g_chassis);
  if (status != CHASSIS_OK)
  {
    ReportChassisError(status);
    return;
  }

  if (preset->kind == CHASSIS_PRESET_MAT_ALIGN)
  {
    (void)RunChassisMatAlign();
    return;
  }
  if (preset->kind == CHASSIS_PRESET_RING_ALIGN)
  {
    (void)RunChassisRingAlign();
    return;
  }
  if (preset->kind == CHASSIS_PRESET_FULL_FLOW)
  {
    RunFullFlow();
    return;
  }

  if ((preset->kind == CHASSIS_PRESET_MAP_ZONE1) ||
      (preset->kind == CHASSIS_PRESET_MAP_ZONE2))
  {
    RunMapRoute(preset, NULL);
    return;
  }
  if (preset->kind == CHASSIS_PRESET_VIS_ZONE1 || preset->kind == CHASSIS_PRESET_VIS_ZONE2 ||
      preset->kind == CHASSIS_PRESET_MATCH_ZONE1 || preset->kind == CHASSIS_PRESET_MATCH_ZONE2)
  {
    MatchRun_t run;
    const uint8_t use_arm = MatchOwnsArm(preset->kind);
    if (use_arm && !MatchReady()) { return; }
    if (!Match_Begin(&run, &match_cal, use_arm, &match_ops)) { return; }
    if (ChassisRunAborted()) { StopChassisImmediate(); return; }
    if (Vision_SendCmd(VISION_CMD_IDLE) != HAL_OK)
    {
      SetChassisStatus("MATCH: VIS TX ERR");
      return;
    }
    RunMapRoute(preset, &run);
    Chassis_StopImmediate(&g_chassis);
    if (Vision_SendCmd(VISION_CMD_IDLE) != HAL_OK)
    {
      SetChassisStatus("MATCH: IDLE ERROR");
    }
    if (use_arm && !run.returned_home)
    {
      Servo1_RequestHold();
      if (g_mech.homed)
      {
        (void)Mech_EmergencyStop(&g_mech);
        SetMechStatus("ARM STOP K1:HOME");
      }
    }
    return;
  }

  if (preset->kind == CHASSIS_PRESET_SQUARE)
  {
    uint8_t leg;
    for (leg = 0U; leg < 4U; leg++)
    {
      SetChassisStatus(square_labels[leg]);
      status = Chassis_MoveLinear(&g_chassis,
                                  square_dx[leg] * preset->dx_m,
                                  square_dy[leg] * preset->dx_m,
                                  0.0f, CHASSIS_MOVE_TIMEOUT);
      if (status != CHASSIS_OK)
      {
        ReportChassisError(status);
        return;
      }
      if (leg < 3U)
      {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CHASSIS_SQR_PAUSE_MS));
        if ((chassis_estop_pending != 0U) || (chassis_stop_requested != 0U))
        {
          StopChassisImmediate();
          return;
        }
      }
    }
    (void)Chassis_UpdateImu(&g_chassis);
    FormatChassisDone("SQR OK", g_chassis.last_yaw_rel_deg);
    return;
  }

  SetChassisStatus(preset->run_label);
  if (preset->kind == CHASSIS_PRESET_TURN)
  {
    status = Chassis_TurnToYaw(&g_chassis, preset->yaw_deg,
                               CHASSIS_TURN_TIMEOUT);
  }
  else
  {
    status = Chassis_MoveLinear(&g_chassis, preset->dx_m, preset->dy_m,
                                preset->yaw_deg, CHASSIS_MOVE_TIMEOUT);
  }
  if (status != CHASSIS_OK)
  {
    ReportChassisError(status);
    return;
  }

  (void)Chassis_UpdateImu(&g_chassis);
  if (preset->kind == CHASSIS_PRESET_TURN)
  {
    /* Only heading has been measured externally to the wheel encoders. */
    FormatChassisDone("3/26", g_chassis.last_yaw_rel_deg);
    return;
  }
  (void)snprintf(prefix, sizeof(prefix), "%u/%u OK",
                 (unsigned int)(preset_index + 1U),
                 (unsigned int)CHASSIS_PRESET_COUNT);
  FormatChassisDone(prefix, g_chassis.last_yaw_rel_deg);
}

static void StartChassisTask(void *argument)
{
  uint8_t should_run;
  uint8_t do_estop;
  uint8_t preset;

  (void)argument;
  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    should_run = 0U;
    do_estop = 0U;
    preset = 0U;

    taskENTER_CRITICAL();
    if (chassis_estop_pending != 0U)
    {
      chassis_estop_pending = 0U;
      chassis_start_pending = 0U;
      do_estop = 1U;
    }
    else if (chassis_start_pending != 0U)
    {
      chassis_start_pending = 0U;
      preset = chassis_active_preset;
      should_run = 1U;
    }
    taskEXIT_CRITICAL();

    if (do_estop != 0U)
    {
      StopChassisImmediate();
    }
    else if (should_run != 0U)
    {
      RunChassisPreset(preset);
    }

    taskENTER_CRITICAL();
    if (chassis_estop_pending || chassis_stop_requested)
    {
      const uint8_t owns_arm = chassis_owns_arm;
      taskEXIT_CRITICAL();
      if (owns_arm && g_mech.homed)
      {
        (void)Mech_EmergencyStop(&g_mech);
        SetMechStatus("ARM STOP K1:HOME");
      }
      SetChassisStatus("CAR: STOPPED");
      taskENTER_CRITICAL();
    }
    chassis_estop_pending = 0U;
    chassis_stop_requested = 0U;
    chassis_owns_arm = 0U;
    chassis_busy = 0U;
    taskEXIT_CRITICAL();
  }
}

static void DrawWt61Data(void)
{
  static const char *const labels[3][3] =
  {
    {"Ax", "Ay", "Az"}, {"Gx", "Gy", "Gz"}, {"Roll", "Pitch", "Yaw"}
  };
  static const char *const units[3] = {"g", "d/s", "deg"};
  static const int32_t ranges[3] = {1600, 200000, 18000};
  static const uint16_t colors[3] = {ST7735_GREEN, ST7735_YELLOW, ST7735_CYAN};
  static char previous[9][22];
  WT61_Sample_t sample;
  char line[22];
  uint8_t row;
  uint8_t group;
  uint8_t axis;
  uint32_t now;

  WT61_GetSample(&sample);
  now = HAL_GetTick();
  for (row = 0U; row < 9U; row++)
  {
    /* Show angles first, then angular rates and acceleration. */
    group = (uint8_t)(2U - row / 3U);
    axis = (uint8_t)(row % 3U);
    if ((sample.valid & (1U << group)) == 0U)
    {
      (void)snprintf(line, sizeof(line), "%s: WAIT", labels[group][axis]);
    }
    else if ((uint32_t)(now - sample.updated_ms[group]) > 1000U)
    {
      (void)snprintf(line, sizeof(line), "%s: TIMEOUT", labels[group][axis]);
    }
    else
    {
      int32_t value = (int32_t)((int64_t)sample.raw[group][axis] * ranges[group] / 32768);
      uint32_t magnitude = (uint32_t)((value < 0) ? -value : value);
      (void)snprintf(line, sizeof(line), "%s:%c%lu.%02lu %s",
                     labels[group][axis], (value < 0) ? '-' : '+',
                     (unsigned long)(magnitude / 100U),
                     (unsigned long)(magnitude % 100U), units[group]);
    }
    if (strcmp(previous[row], line) != 0)
    {
      uint16_t y = (uint16_t)(36U + row * 8U);
      ST7735_FillRect(0U, y, ST7735_WIDTH, 8U, ST7735_BLACK);
      ST7735_DrawString(4U, y, line, colors[group], ST7735_BLACK, 1U);
      (void)snprintf(previous[row], sizeof(previous[row]), "%s", line);
    }
  }
}

static void DrawJc014Status(JC014_Status_t status)
{
  const char *text;
  uint16_t color;

  switch (status)
  {
    case JC014_STATUS_OK:
      text = "JC024 TX: SENT";
      color = ST7735_GREEN;
      break;
    case JC014_STATUS_NO_ACK:
      text = "JC024: NO ACK";
      color = ST7735_RED;
      break;
    case JC014_STATUS_UART_ERROR:
      text = "JC024: UART ERR";
      color = ST7735_RED;
      break;
    default:
      text = "JC024: WAITING";
      color = ST7735_YELLOW;
      break;
  }

  ST7735_FillRect(0U, 132U, ST7735_WIDTH, 8U, ST7735_BLACK);
  ST7735_DrawString(4U, 132U, text, color, ST7735_BLACK, 1U);
}

static void DrawVisionData(void)
{
  static char prev_line[22] = "";
  VisionData_t vis;
  char line[22];

  Vision_GetData(&vis);
  if (vis.last_rx_cmd == VISION_RX_MATERIAL_COLOR)
  {
    (void)snprintf(line, sizeof(line), "VIS M:L%u R%u D%u",
                   (unsigned int)vis.mat_left,
                   (unsigned int)vis.mat_right,
                   (unsigned int)vis.mat_down);
  }
  else if (vis.last_rx_cmd == VISION_RX_TURNTABLE)
  {
    (void)snprintf(line, sizeof(line), "VIS T:%u,%u",
                   (unsigned int)vis.turntable_x,
                   (unsigned int)vis.turntable_y);
  }
  else if (vis.last_rx_cmd == VISION_RX_MATERIAL_ALIGN)
  {
    if (!isfinite(vis.turntable_yaw_deg) || fabsf(vis.turntable_yaw_deg) > 90.0f)
    {
      vis.turntable_yaw_deg = 999.0f;
    }
    int32_t yaw_x10 = (int32_t)((vis.turntable_yaw_deg >= 0.0f) ?
                                (vis.turntable_yaw_deg * 10.0f + 0.5f) :
                                (vis.turntable_yaw_deg * 10.0f - 0.5f));
    uint32_t mag = (uint32_t)((yaw_x10 < 0) ? -yaw_x10 : yaw_x10);
    (void)snprintf(line, sizeof(line), "VIS A:%u,%u %c%lu.%lu",
                   (unsigned int)vis.turntable_x, (unsigned int)vis.turntable_y,
                   (yaw_x10 < 0) ? '-' : '+',
                   (unsigned long)(mag / 10U), (unsigned long)(mag % 10U));
  }
  else if (vis.last_rx_cmd == VISION_RX_RING)
  {
    if (!isfinite(vis.ring_yaw_deg) || fabsf(vis.ring_yaw_deg) > 90.0f)
    {
      vis.ring_yaw_deg = 999.0f;
    }
    int32_t yaw_x10 = (int32_t)((vis.ring_yaw_deg >= 0.0f) ?
                                (vis.ring_yaw_deg * 10.0f + 0.5f) :
                                (vis.ring_yaw_deg * 10.0f - 0.5f));
    uint32_t mag = (uint32_t)((yaw_x10 < 0) ? -yaw_x10 : yaw_x10);
    (void)snprintf(line, sizeof(line), "VIS R:%u,%u %c%lu.%lu",
                   (unsigned int)vis.ring_x, (unsigned int)vis.ring_y,
                   (yaw_x10 < 0) ? '-' : '+',
                   (unsigned long)(mag / 10U), (unsigned long)(mag % 10U));
  }
  else
  {
    (void)snprintf(line, sizeof(line), "VIS: WAIT (USART1)");
  }

  if (strcmp(prev_line, line) != 0)
  {
    ST7735_FillRect(0U, 122U, ST7735_WIDTH, 8U, ST7735_BLACK);
    ST7735_DrawString(4U, 122U, line, ST7735_MAGENTA, ST7735_BLACK, 1U);
    (void)snprintf(prev_line, sizeof(prev_line), "%s", line);
  }
}

static size_t Utf8SequenceLength(uint8_t first_byte)
{
  if ((first_byte & 0xE0U) == 0xC0U)
  {
    return 2U;
  }
  if ((first_byte & 0xF0U) == 0xE0U)
  {
    return 3U;
  }
  if ((first_byte & 0xF8U) == 0xF0U)
  {
    return 4U;
  }
  return 1U;
}

static void DrawPayloadOnOled(const char *payload)
{
  char display_text[JC014_QR_PAYLOAD_MAX_BYTES + 1U];
  size_t source_index = 0U;
  size_t destination_index = 0U;
  size_t payload_length = strlen(payload);

  while ((source_index < payload_length) &&
         (destination_index < JC014_QR_PAYLOAD_MAX_BYTES))
  {
    uint8_t character = (uint8_t)payload[source_index];

    if ((character >= 0x20U) && (character <= 0x7EU))
    {
      display_text[destination_index++] = (char)character;
      source_index++;
    }
    else
    {
      size_t sequence_length = Utf8SequenceLength(character);
      display_text[destination_index++] = '?';
      source_index += sequence_length;
    }
  }
  display_text[destination_index] = '\0';

  ST7735_FillRect(0U, 140U, ST7735_WIDTH, 20U, ST7735_BLACK);
  if (destination_index > 40U)
  {
    destination_index = 37U;
    display_text[destination_index++] = '.';
    display_text[destination_index++] = '.';
    display_text[destination_index++] = '.';
    display_text[destination_index] = '\0';
  }

  ST7735_DrawString(4U, 140U, display_text,
                    ST7735_CYAN, ST7735_BLACK, 1U);
}

void TaskBasis_Init(void)
{
  if (g_key_event_queue == NULL)
  {
    g_key_event_queue = xQueueCreate(KEY_EVENT_QUEUE_LENGTH, sizeof(KeyEvent_t));
    configASSERT(g_key_event_queue != NULL);
  }
  oled_payload_queue = xQueueCreate(1U,
                                    JC014_QR_PAYLOAD_MAX_BYTES + 1U);
  configASSERT(oled_payload_queue != NULL);
  Mech_Init(&g_mech);
  Chassis_Init(&g_chassis);
  configASSERT(xTaskCreate(StartMechTask, "mech_uart", 384U, NULL,
                           APP_PRIORITY_MOTOR,
                           &mech_task_handle) == pdPASS);
  configASSERT(xTaskCreate(StartChassisTask, "chassis_uart", 640U, NULL,
                           APP_PRIORITY_MOTOR,
                           &chassis_task_handle) == pdPASS);
}

void TaskBasis_PublishPayload(const char *payload)
{
  if ((oled_payload_queue != NULL) && (payload != NULL))
  {
    (void)xQueueOverwrite(oled_payload_queue, payload);
  }
}

void StartOledTask(void *argument)
{
  KeyEvent_t event;
  char payload[JC014_QR_PAYLOAD_MAX_BYTES + 1U];
  char last_line[20];
  char mech_line[24] = "";
  char prev_mech_line[24] = MECH_INIT_PROMPT;
  char car_line[24] = "";
  char prev_car_line[24] = CHASSIS_INIT_PROMPT;
  uint8_t key_changed;
  uint32_t wt61_refresh_ms = 0U;
  JC014_Status_t jc_status = JC014_STATUS_WAITING;

  (void)argument;
  ST7735_Init();
  ST7735_FillScreen(ST7735_BLACK);
  ST7735_DrawString(4U, 4U, "WT61 UART5 115200", ST7735_WHITE,
                    ST7735_BLACK, 1U);
  ST7735_DrawString(4U, 12U, KEY_GUIDE_LINE, ST7735_YELLOW,
                    ST7735_BLACK, 1U);
  ST7735_DrawString(4U, 20U, MECH_INIT_PROMPT, ST7735_CYAN,
                    ST7735_BLACK, 1U);
  ST7735_DrawString(4U, 28U, CHASSIS_INIT_PROMPT, ST7735_ORANGE,
                    ST7735_BLACK, 1U);
  DrawWt61Data();
  ST7735_DrawString(4U, 112U, "LAST: NONE", ST7735_GREEN,
                    ST7735_BLACK, 1U);
  DrawVisionData();
  DrawJc014Status(jc_status);

  for (;;)
  {
    taskENTER_CRITICAL();
    (void)memcpy(mech_line, mech_status_line, sizeof(mech_line));
    (void)memcpy(car_line, chassis_status_line, sizeof(car_line));
    taskEXIT_CRITICAL();

    if (strcmp(mech_line, prev_mech_line) != 0)
    {
      ST7735_FillRect(0U, 20U, ST7735_WIDTH, 8U, ST7735_BLACK);
      ST7735_DrawString(4U, 20U, mech_line, ST7735_CYAN, ST7735_BLACK, 1U);
      (void)memcpy(prev_mech_line, mech_line, sizeof(mech_line));
    }
    if (strcmp(car_line, prev_car_line) != 0)
    {
      ST7735_FillRect(0U, 28U, ST7735_WIDTH, 8U, ST7735_BLACK);
      ST7735_DrawString(4U, 28U, car_line, ST7735_ORANGE, ST7735_BLACK, 1U);
      (void)memcpy(prev_car_line, car_line, sizeof(car_line));
    }

    key_changed = 0U;
    while (xQueueReceive(g_key_event_queue, &event, 0U) == pdPASS)
    {
      key_changed = 1U;
    }
    if (key_changed != 0U)
    {
      (void)snprintf(last_line, sizeof(last_line), "LAST K%u %s",
                     (unsigned int)event.key,
                     event.pressed ? "DOWN" : "UP");
      ST7735_FillRect(0U, 112U, ST7735_WIDTH, 8U, ST7735_BLACK);
      ST7735_DrawString(4U, 112U, last_line,
                        event.pressed ? ST7735_YELLOW : ST7735_GREEN,
                        ST7735_BLACK, 1U);
    }

    if ((uint32_t)(HAL_GetTick() - wt61_refresh_ms) >= 100U)
    {
      wt61_refresh_ms = HAL_GetTick();
      DrawWt61Data();
      DrawVisionData();
    }

    if (xQueueReceive(oled_payload_queue, payload, 0U) == pdPASS)
    {
      DrawPayloadOnOled(payload);
    }

    if (jc_status != JC014_GetStatus())
    {
      jc_status = JC014_GetStatus();
      DrawJc014Status(jc_status);
    }

    vTaskDelay(pdMS_TO_TICKS(20U));
  }
}

void StartKeyTask(void *argument)
{
  TickType_t last_scan = xTaskGetTickCount();
  uint8_t raw_state[4] = {0U, 0U, 0U, 0U};
  uint8_t stable_state[4] = {0U, 0U, 0U, 0U};
  uint8_t stable_samples[4] = {0U, 0U, 0U, 0U};
  uint32_t press_count[4] = {0U, 0U, 0U, 0U};
  uint16_t k1_hold_ticks = 0U;
  uint8_t k1_long_handled = 0U;
  uint8_t key_armed = 1U;
  uint8_t index;
  uint8_t pressed;

  (void)argument;
  for (index = 0U; index < 4U; index++)
  {
    pressed = KeyIsPressed(index);
    raw_state[index] = pressed;
    stable_state[index] = pressed;
    if (pressed != 0U)
    {
      key_armed = 0U;
    }
  }

  for (;;)
  {
    for (index = 0U; index < 4U; index++)
    {
      pressed = KeyIsPressed(index);
      if (jog_ready && index == 1U && !pressed)
      {
        /* Raw release is a stop, never debounce a stop request. */
        jog_stop = 1U;
        jog_held = 0U;
      }
      if (pressed == raw_state[index])
      {
        if (stable_samples[index] < KEY_DEBOUNCE_SAMPLES)
        {
          stable_samples[index]++;
        }
      }
      else
      {
        raw_state[index] = pressed;
        stable_samples[index] = 0U;
      }

      if ((stable_samples[index] >= KEY_DEBOUNCE_SAMPLES) &&
          (stable_state[index] != raw_state[index]))
      {
        KeyEvent_t event;
        stable_state[index] = raw_state[index];
        if ((key_armed != 0U) && (stable_state[index] != 0U))
        {
          press_count[index]++;
          if (index == 0U)
          {
            k1_hold_ticks = 0U;
            /* Stop on the debounced DOWN edge. Consume the matching release,
             * even if the motor task has finished by the time it arrives. */
            k1_long_handled = (teach_active || mech_busy || chassis_busy || stable_state[3]);
            if (teach_active) { teach_stop = 1U; }
            if (jog_ready)
            {
              if (jog_waiting && !jog_held && !stable_state[1] && !KeyIsPressed(1U))
              {
                jog_confirm = 1U;
              }
              jog_stop = 1U;
            }
          }
          else if (index == 1U)
          {
            if (jog_ready)
            {
              if (jog_waiting && !jog_confirm && !jog_lockout &&
                  !stable_state[0] && !stable_state[2] && !stable_state[3] &&
                  !KeyIsPressed(0U) && !KeyIsPressed(2U) && !KeyIsPressed(3U))
              {
                jog_stop = 0U;
                jog_held = 1U;
              }
            }
            else { SelectNextChassisPreset(); }
          }
          else if (index == 2U)
          {
            RequestRunOrStopChassis();
          }
          else
          {
            k1_long_handled = 1U;
            RequestGlobalEstop();
          }
        }
        else if ((key_armed != 0U) && (index == 0U) && (stable_state[0] == 0U))
        {
          if (k1_long_handled == 0U)
          {
            if (k1_hold_ticks >= K1_LONG_PRESS_TICKS && g_mech.homed)
            {
              if (!teach_return_pending) { RequestMechAction(MECH_KEY_TEACH_DROP); }
            }
            else
            {
              RequestMechZeroOrCycle();
            }
          }
          k1_hold_ticks = 0U;
          k1_long_handled = 0U;
        }
        if (key_armed != 0U)
        {
          event.key = (uint8_t)(index + 1U);
          event.pressed = stable_state[index];
          event.reserved = 0U;
          event.count = press_count[index];
          (void)xQueueSend(g_key_event_queue, &event, 0U);
        }
      }
    }

    if ((key_armed != 0U) && (stable_state[0] != 0U) && (k1_long_handled == 0U))
    {
      if (k1_hold_ticks < K1_LONG_PRESS_TICKS)
      {
        k1_hold_ticks++;
        if (k1_hold_ticks == K1_LONG_PRESS_TICKS && g_mech.homed &&
            !teach_return_pending && !mech_busy && !chassis_busy)
        {
          SetMechStatus("RELEASE K1: DOWN");
        }
      }
      if ((k1_hold_ticks >= K1_LONG_PRESS_TICKS) && (g_mech.homed == 0U))
      {
        k1_long_handled = 1U;
        RequestMechSavePanZero();
      }
    }

    if (key_armed == 0U)
    {
      key_armed = 1U;
      for (index = 0U; index < 4U; index++)
      {
        if (stable_state[index] != 0U)
        {
          key_armed = 0U;
        }
      }
    }
    vTaskDelayUntil(&last_scan, pdMS_TO_TICKS(KEY_SCAN_PERIOD_MS));
  }
}
