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
#include <math.h>
#include <stdio.h>
#include <string.h>

#define KEY_SCAN_PERIOD_MS   10U
#define KEY_DEBOUNCE_SAMPLES 3U

#define KEY_GUIDE_LINE       "K1:ARM K2/3:IMU K4:!"
#define MECH_INIT_PROMPT     "ARM: HOLD TOP -> K1"
#define CHASSIS_INIT_PROMPT  "1/7 CL FWD 1.50m"

#define MECH_STEP_TIMEOUT_MS 8000U
#define MECH_HOME_TIMEOUT_MS 5000U
#define VISION_REPLY_TIMEOUT_MS 30000U
#define VISION_REPLY_MAX_AGE_MS 250U
#define K1_LONG_PRESS_TICKS  200U /* 200 * 10 ms = 2.0 s */
#define CHASSIS_MOVE_TIMEOUT 20000U
#define CHASSIS_TURN_TIMEOUT 8000U
#define CHASSIS_SQR_PAUSE_MS 250U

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
#define RING_ALIGN_TIMEOUT_MS          30000U

/* Full autonomous flow (7/7 FULL FLOW, triggered by K2 select + K3 start). */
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
  CHASSIS_PRESET_FULL_FLOW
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

static const ChassisCalPreset_t chassis_presets[] =
{
  {"1/7 CL FWD 1.50m", "RUN 1/7 FWD (K3:ST)", CHASSIS_PRESET_LINEAR,     1.50f, 0.00f,  0.0f},
  {"2/7 CL LFT 1.50m", "RUN 2/7 LFT (K3:ST)", CHASSIS_PRESET_LINEAR,     0.00f, 1.50f,  0.0f},
  {"3/7 CL TURN +90d", "RUN 3/7 +90 (K3:ST)", CHASSIS_PRESET_TURN,       0.00f, 0.00f, 90.0f},
  {"4/7 CL SQR 1.00m", "SQR 1/4 FWD 1.0m",    CHASSIS_PRESET_SQUARE,     1.00f, 0.00f,  0.0f},
  {"5/7 MAT ALIGN",    "MAT: WAIT VIS...",    CHASSIS_PRESET_MAT_ALIGN,  0.00f, 0.00f,  0.0f},
  {"6/7 RING ALIGN",   "S1: WAIT VIS...",     CHASSIS_PRESET_RING_ALIGN, 0.00f, 0.00f,  0.0f},
  {"7/7 FULL FLOW",    "FULL: START...",      CHASSIS_PRESET_FULL_FLOW,  0.00f, 0.00f,  0.0f}
};

#define CHASSIS_PRESET_COUNT \
  ((uint8_t)(sizeof(chassis_presets) / sizeof(chassis_presets[0])))

QueueHandle_t g_key_event_queue = NULL;
static QueueHandle_t oled_payload_queue;

/* Upper mechanism (USART2 + Servo1) state. */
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
    notify = 1U;
  }
  else if ((chassis_busy != 0U) && (chassis_stop_requested == 0U))
  {
    chassis_stop_requested = 1U;
    Chassis_RequestAbort(&g_chassis);
    Mech_RequestAbort(&g_mech);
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
  if ((mech_busy == 0U) || (pending_mech_action != MECH_KEY_NONE))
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

  if (ChassisRunAborted() != 0U)
  {
    return 0U;
  }
  request_fn();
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
  return 1U;
}

static uint8_t OpenClawForChassisAlign(void)
{
  return RunServo1ForChassis(Servo1_RequestLeft90, "MAT: CLAW TIMEOUT");
}

static uint8_t RunChassisMatAlign(void)
{
  static const ChassisTwist_t zero_twist = {0.0f, 0.0f, 0.0f};
  uint8_t settle_count = 0U;
  uint8_t moving = 0U;
  uint8_t has_prev_x = 0U;
  uint8_t has_prev_y = 0U;
  float prev_err_x = 0.0f;
  float prev_err_y = 0.0f;
  uint32_t elapsed_ms = 0U;
  ChassisStatus_t status;

  g_chassis.abort_requested = 0U;
  g_chassis.fault_motor = 0U;
  g_chassis.yaw_err_int_deg_s = 0.0f;

  /* Open gripper (-90 deg) first so it does not block the overhead camera. */
  SetChassisStatus("MAT: OPEN -90");
  if (OpenClawForChassisAlign() == 0U)
  {
    if ((chassis_estop_pending != 0U) || (chassis_stop_requested != 0U) ||
        (g_chassis.abort_requested != 0U))
    {
      StopChassisImmediate();
    }
    return 0U;
  }

  status = Chassis_EnableDrive(&g_chassis);
  if (status != CHASSIS_OK)
  {
    ReportChassisError(status);
    return 0U;
  }

  Vision_ClearUpdatedFlags((uint8_t)(1U << VISION_RX_TURNTABLE));
  if (Vision_SendCmd(VISION_CMD_MATERIAL_ALIGN) != HAL_OK)
  {
    SetChassisStatus("MAT: VIS TX ERR");
    return 0U;
  }
  vTaskDelay(pdMS_TO_TICKS(20U));
  if (Vision_SendCmd(VISION_CMD_REPORT_CONT) != HAL_OK)
  {
    (void)Vision_SendCmd(VISION_CMD_IDLE);
    SetChassisStatus("MAT: VIS TX ERR");
    return 0U;
  }
  SetChassisStatus("MAT: WAIT VIS...");

  for (;;)
  {
    VisionData_t vis;
    uint32_t now_ms;
    float err_x;
    float err_y;
    ChassisTwist_t twist;
    char diag[24];

    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MAT_ALIGN_LOOP_MS));
    elapsed_ms += MAT_ALIGN_LOOP_MS;

    if ((chassis_estop_pending != 0U) || (chassis_stop_requested != 0U) ||
        (g_chassis.abort_requested != 0U))
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      StopChassisImmediate();
      return 0U;
    }

    if (elapsed_ms >= MAT_ALIGN_TIMEOUT_MS)
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      Chassis_StopImmediate(&g_chassis);
      SetChassisStatus("MAT ALIGN TIMEOUT");
      return 0U;
    }

    status = Chassis_UpdateImu(&g_chassis);
    if (status != CHASSIS_OK)
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      Chassis_StopImmediate(&g_chassis);
      ReportChassisError(status);
      return 0U;
    }

    Vision_GetData(&vis);
    now_ms = HAL_GetTick();
    if ((vis.turntable_updated == 0U) ||
        ((uint32_t)(now_ms - vis.turntable_updated_ms) > MAT_ALIGN_STALE_MS) ||
        ((vis.turntable_x == 0U) && (vis.turntable_y == 0U)))
    {
      settle_count = 0U;
      has_prev_x = 0U;
      has_prev_y = 0U;
      g_chassis.yaw_err_int_deg_s = 0.0f;
      if (moving != 0U)
      {
        (void)Chassis_SendTwist(&g_chassis, &zero_twist, MAT_ALIGN_BRAKE_ACCEL);
        moving = 0U;
      }
      SetChassisStatus("MAT: WAIT VIS...");
      continue;
    }

    err_x = MAT_ALIGN_TARGET_X_PX - (float)vis.turntable_x;
    err_y = MAT_ALIGN_TARGET_Y_PX - (float)vis.turntable_y;

    if ((fabsf(err_x) <= MAT_ALIGN_DEADZONE_X_PX) &&
        (fabsf(err_y) <= MAT_ALIGN_DEADZONE_Y_PX))
    {
      has_prev_x = 0U;
      has_prev_y = 0U;
      if (moving != 0U)
      {
        status = Chassis_SendTwist(&g_chassis, &zero_twist,
                                   MAT_ALIGN_BRAKE_ACCEL);
        if (status != CHASSIS_OK)
        {
          (void)Vision_SendCmd(VISION_CMD_IDLE);
          Chassis_StopImmediate(&g_chassis);
          ReportChassisError(status);
          return 0U;
        }
        moving = 0U;
      }
      settle_count++;
      if (settle_count >= MAT_ALIGN_SETTLE_COUNT)
      {
        (void)Vision_SendCmd(VISION_CMD_IDLE);
        Chassis_StopImmediate(&g_chassis);
        SetChassisStatus("MAT ALIGN DONE!");
        return 1U;
      }
      SetChassisStatus("MAT: SETTLING...");
      continue;
    }

    settle_count = 0U;
    twist.vx_mps = MatAlign_ComputeAxisPD(
        err_x, &prev_err_x, &has_prev_x,
        MAT_ALIGN_KP_VX, MAT_ALIGN_KD_VX, MAT_ALIGN_VX_SIGN,
        MAT_ALIGN_DEADZONE_X_PX, MAT_ALIGN_MIN_VEL_MPS, MAT_ALIGN_MAX_VEL_MPS);
    twist.vy_mps = MatAlign_ComputeAxisPD(
        err_y, &prev_err_y, &has_prev_y,
        MAT_ALIGN_KP_VY, MAT_ALIGN_KD_VY, MAT_ALIGN_VY_SIGN,
        MAT_ALIGN_DEADZONE_Y_PX, MAT_ALIGN_MIN_VEL_MPS, MAT_ALIGN_MAX_VEL_MPS);
    twist.wz_radps = Chassis_ComputeYawRateCmd(
        &g_chassis.params, 0.0f, g_chassis.last_yaw_rel_deg,
        g_chassis.last_gz_clean_dps, (float)MAT_ALIGN_LOOP_MS * 0.001f,
        &g_chassis.yaw_err_int_deg_s, 0U);

    status = Chassis_SendTwist(
        &g_chassis, &twist,
        ((twist.vx_mps == 0.0f) && (twist.vy_mps == 0.0f)) ?
        MAT_ALIGN_BRAKE_ACCEL : MAT_ALIGN_ACCEL);
    if (status != CHASSIS_OK)
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      Chassis_StopImmediate(&g_chassis);
      ReportChassisError(status);
      return 0U;
    }
    moving = ((twist.vx_mps != 0.0f) || (twist.vy_mps != 0.0f) ||
              (twist.wz_radps != 0.0f)) ? 1U : 0U;

    {
      int32_t dx_i = (int32_t)((err_x >= 0.0f) ? (err_x + 0.5f) : (err_x - 0.5f));
      int32_t dy_i = (int32_t)((err_y >= 0.0f) ? (err_y + 0.5f) : (err_y - 0.5f));
      (void)snprintf(diag, sizeof(diag), "MAT X:%+ld Y:%+ld",
                     (long)dx_i, (long)dy_i);
      SetChassisStatus(diag);
    }
  }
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

static uint8_t RunChassisRingAlign(void)
{
  static const ChassisTwist_t zero_twist = {0.0f, 0.0f, 0.0f};
  uint8_t stage = 0U; /* 0: level black line (wz only), 1: translate to ring_2 (vx+vy) */
  uint8_t level_settle = 0U;
  uint8_t settle_count = 0U;
  uint8_t moving = 0U;
  uint8_t has_prev_x = 0U;
  uint8_t has_prev_y = 0U;
  float prev_err_x = 0.0f;
  float prev_err_y = 0.0f;
  uint32_t elapsed_ms = 0U;
  ChassisStatus_t status;

  g_chassis.abort_requested = 0U;
  g_chassis.fault_motor = 0U;
  g_chassis.yaw_err_int_deg_s = 0.0f;

  /* Open gripper (-90 deg) first so it does not block the overhead camera. */
  SetChassisStatus("RING: OPEN -90");
  if (OpenClawForChassisAlign() == 0U)
  {
    if ((chassis_estop_pending != 0U) || (chassis_stop_requested != 0U) ||
        (g_chassis.abort_requested != 0U))
    {
      StopChassisImmediate();
    }
    return 0U;
  }

  status = Chassis_EnableDrive(&g_chassis);
  if (status != CHASSIS_OK)
  {
    ReportChassisError(status);
    return 0U;
  }

  Vision_ClearUpdatedFlags((uint8_t)(1U << VISION_RX_RING));
  if (Vision_SendCmd(VISION_CMD_RING_EMPTY) != HAL_OK)
  {
    SetChassisStatus("RING: VIS TX ERR");
    return 0U;
  }
  vTaskDelay(pdMS_TO_TICKS(20U));
  if (Vision_SendCmd(VISION_CMD_REPORT_CONT) != HAL_OK)
  {
    (void)Vision_SendCmd(VISION_CMD_IDLE);
    SetChassisStatus("RING: VIS TX ERR");
    return 0U;
  }
  SetChassisStatus("S1: WAIT VIS...");

  for (;;)
  {
    VisionData_t vis;
    uint32_t now_ms;
    uint8_t line_valid;
    ChassisTwist_t twist = {0.0f, 0.0f, 0.0f};
    char diag[24];

    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(RING_ALIGN_LOOP_MS));
    elapsed_ms += RING_ALIGN_LOOP_MS;

    if ((chassis_estop_pending != 0U) || (chassis_stop_requested != 0U) ||
        (g_chassis.abort_requested != 0U))
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      StopChassisImmediate();
      return 0U;
    }

    if (elapsed_ms >= RING_ALIGN_TIMEOUT_MS)
    {
      (void)Vision_SendCmd(VISION_CMD_IDLE);
      Chassis_StopImmediate(&g_chassis);
      SetChassisStatus("RING ALIGN TIMEOUT");
      return 0U;
    }

    Vision_GetData(&vis);
    now_ms = HAL_GetTick();
    if ((vis.ring_updated == 0U) ||
        ((uint32_t)(now_ms - vis.ring_updated_ms) > RING_ALIGN_STALE_MS))
    {
      level_settle = 0U;
      settle_count = 0U;
      has_prev_x = 0U;
      has_prev_y = 0U;
      if (moving != 0U)
      {
        (void)Chassis_SendTwist(&g_chassis, &zero_twist, RING_ALIGN_BRAKE_ACCEL);
        moving = 0U;
      }
      SetChassisStatus((stage == 0U) ? "S1: WAIT VIS..." : "S2: WAIT VIS...");
      continue;
    }

    line_valid = (isfinite(vis.ring_yaw_deg) &&
                  (fabsf(vis.ring_yaw_deg) <= RING_ALIGN_LINE_VALID_MAX_DEG)) ? 1U : 0U;

    /* Stage 1: rotate in place until black line endpoints are horizontal. */
    if (stage == 0U)
    {
      float err_ang;
      float wz;
      int32_t ang_x10;
      uint32_t amag;

      if (line_valid == 0U)
      {
        level_settle = 0U;
        if (moving != 0U)
        {
          (void)Chassis_SendTwist(&g_chassis, &zero_twist, RING_ALIGN_BRAKE_ACCEL);
          moving = 0U;
        }
        SetChassisStatus("S1: WAIT LINE...");
        continue;
      }

      err_ang = vis.ring_yaw_deg;
      if (fabsf(err_ang) <= RING_ALIGN_LEVEL_DEADZONE_DEG)
      {
        if (moving != 0U)
        {
          status = Chassis_SendTwist(&g_chassis, &zero_twist, RING_ALIGN_BRAKE_ACCEL);
          if (status != CHASSIS_OK)
          {
            (void)Vision_SendCmd(VISION_CMD_IDLE);
            Chassis_StopImmediate(&g_chassis);
            ReportChassisError(status);
            return 0U;
          }
          moving = 0U;
        }
        level_settle++;
        if (level_settle >= RING_ALIGN_LEVEL_SETTLE_COUNT)
        {
          stage = 1U;
          level_settle = 0U;
          settle_count = 0U;
          has_prev_x = 0U;
          has_prev_y = 0U;
          SetChassisStatus("S1 OK -> S2 RING");
        }
        else
        {
          SetChassisStatus("S1: LEVELING...");
        }
        continue;
      }

      level_settle = 0U;
      wz = RingAlign_ApplyP(err_ang, RING_ALIGN_KP_WZ, RING_ALIGN_WZ_SIGN,
                            RING_ALIGN_LEVEL_DEADZONE_DEG,
                            RING_ALIGN_MIN_WZ_RADPS, RING_ALIGN_MAX_WZ_RADPS);
      twist.wz_radps = wz;
      status = Chassis_SendTwist(
          &g_chassis, &twist,
          (wz == 0.0f) ? RING_ALIGN_BRAKE_ACCEL : RING_ALIGN_ACCEL);
      if (status != CHASSIS_OK)
      {
        (void)Vision_SendCmd(VISION_CMD_IDLE);
        Chassis_StopImmediate(&g_chassis);
        ReportChassisError(status);
        return 0U;
      }
      moving = (wz != 0.0f) ? 1U : 0U;
      ang_x10 = (int32_t)((err_ang >= 0.0f) ?
                          (err_ang * 10.0f + 0.5f) :
                          (err_ang * 10.0f - 0.5f));
      amag = (uint32_t)((ang_x10 < 0) ? -ang_x10 : ang_x10);
      (void)snprintf(diag, sizeof(diag), "S1 LVL A:%c%lu.%lu",
                     (ang_x10 < 0) ? '-' : '+',
                     (unsigned long)(amag / 10U), (unsigned long)(amag % 10U));
      SetChassisStatus(diag);
      continue;
    }

    /* Stage 2: pure (vx, vy) translation to put screen center onto ring_2 center. */
    if ((line_valid != 0U) && (fabsf(vis.ring_yaw_deg) > RING_ALIGN_RELEVEL_DEG))
    {
      stage = 0U;
      level_settle = 0U;
      settle_count = 0U;
      has_prev_x = 0U;
      has_prev_y = 0U;
      if (moving != 0U)
      {
        (void)Chassis_SendTwist(&g_chassis, &zero_twist, RING_ALIGN_BRAKE_ACCEL);
        moving = 0U;
      }
      SetChassisStatus("S2 -> RE-LEVEL");
      continue;
    }

    {
      uint8_t ring_state; /* 0: none, 1: blue coarse, 2: red refined */
      float ring_x_px = 0.0f;
      float ring_y_px = (float)vis.ring_y;
      float err_x;
      float err_y;
      int32_t dx_i;
      int32_t dy_i;

      if (vis.ring_x == 0U)
      {
        ring_state = 0U;
      }
      else if (vis.ring_x >= RING_ALIGN_BLUE_X_OFFSET)
      {
        ring_state = 1U;
        ring_x_px = (float)(vis.ring_x - RING_ALIGN_BLUE_X_OFFSET);
      }
      else
      {
        ring_state = 2U;
        ring_x_px = (float)vis.ring_x;
      }

      if (ring_state == 0U)
      {
        settle_count = 0U;
        has_prev_x = 0U;
        has_prev_y = 0U;
        if (moving != 0U)
        {
          (void)Chassis_SendTwist(&g_chassis, &zero_twist, RING_ALIGN_BRAKE_ACCEL);
          moving = 0U;
        }
        SetChassisStatus("S2: WAIT RING2...");
        continue;
      }

      err_x = RING_ALIGN_TARGET_X_PX - ring_x_px;
      err_y = RING_ALIGN_TARGET_Y_PX - ring_y_px;

      if ((fabsf(err_x) <= RING_ALIGN_DEADZONE_X_PX) &&
          (fabsf(err_y) <= RING_ALIGN_DEADZONE_Y_PX))
      {
        has_prev_x = 0U;
        has_prev_y = 0U;
        if (moving != 0U)
        {
          status = Chassis_SendTwist(&g_chassis, &zero_twist, RING_ALIGN_BRAKE_ACCEL);
          if (status != CHASSIS_OK)
          {
            (void)Vision_SendCmd(VISION_CMD_IDLE);
            Chassis_StopImmediate(&g_chassis);
            ReportChassisError(status);
            return 0U;
          }
          moving = 0U;
        }
        if (ring_state == 2U)
        {
          settle_count++;
          if (settle_count >= RING_ALIGN_SETTLE_COUNT)
          {
            (void)Vision_SendCmd(VISION_CMD_IDLE);
            Chassis_StopImmediate(&g_chassis);
            SetChassisStatus("RING ALIGN DONE!");
            return 1U;
          }
          SetChassisStatus("S2: SETTLING...");
        }
        else
        {
          settle_count = 0U;
          SetChassisStatus("S2: WAIT RED...");
        }
        continue;
      }

      settle_count = 0U;
      twist.vx_mps = MatAlign_ComputeAxisPD(
          err_x, &prev_err_x, &has_prev_x,
          RING_ALIGN_KP_VX, RING_ALIGN_KD_VX, RING_ALIGN_VX_SIGN,
          RING_ALIGN_DEADZONE_X_PX, RING_ALIGN_MIN_VEL_MPS, RING_ALIGN_MAX_VEL_MPS);
      twist.vy_mps = MatAlign_ComputeAxisPD(
          err_y, &prev_err_y, &has_prev_y,
          RING_ALIGN_KP_VY, RING_ALIGN_KD_VY, RING_ALIGN_VY_SIGN,
          RING_ALIGN_DEADZONE_Y_PX, RING_ALIGN_MIN_VEL_MPS, RING_ALIGN_MAX_VEL_MPS);

      status = Chassis_SendTwist(
          &g_chassis, &twist,
          ((twist.vx_mps == 0.0f) && (twist.vy_mps == 0.0f)) ?
          RING_ALIGN_BRAKE_ACCEL : RING_ALIGN_ACCEL);
      if (status != CHASSIS_OK)
      {
        (void)Vision_SendCmd(VISION_CMD_IDLE);
        Chassis_StopImmediate(&g_chassis);
        ReportChassisError(status);
        return 0U;
      }
      moving = ((twist.vx_mps != 0.0f) || (twist.vy_mps != 0.0f)) ? 1U : 0U;

      dx_i = (int32_t)((err_x >= 0.0f) ? (err_x + 0.5f) : (err_x - 0.5f));
      dy_i = (int32_t)((err_y >= 0.0f) ? (err_y + 0.5f) : (err_y - 0.5f));
      (void)snprintf(diag, sizeof(diag), "S2 %c X:%+ld Y:%+ld",
                     (ring_state == 2U) ? 'R' : 'B',
                     (long)dx_i, (long)dy_i);
      SetChassisStatus(diag);
    }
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

  g_mech.abort_requested = 0U;
  g_chassis.abort_requested = 0U;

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
    chassis_estop_pending = 0U;
    chassis_stop_requested = 0U;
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
  else if (vis.last_rx_cmd == VISION_RX_RING)
  {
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
  configASSERT(xTaskCreate(StartChassisTask, "chassis_uart", 384U, NULL,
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
          }
          else if (index == 1U)
          {
            SelectNextChassisPreset();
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
