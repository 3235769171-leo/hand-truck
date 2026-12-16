#include "servo.h"
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_priorities.h"
#include <math.h>

#define SERVO_TIMER_PERIOD     19999U
#define SERVO1_ZERO_PULSE_US   1500U
/* Measured travel was +91 deg and -182 deg for nominal 90/180 commands. */
#define SERVO1_RIGHT_90_US     2160U
#define SERVO1_LEFT_90_US      841U
/* Interpolate -40 deg (1500 - 659*40/90) and +12 deg (1500 + 660*12/90). */
#define SERVO1_LEFT_40_US      1207U
#define SERVO1_RIGHT_12_US     1588U
#define SERVO1_MIN_PULSE_US    SERVO1_LEFT_90_US
#define SERVO1_MAX_PULSE_US    SERVO1_RIGHT_90_US
/* Open-loop settling allowance, not an actual arrival indication. */
#define SERVO1_SETTLE_MS       1000U
/* Pulse-space limits: nominally 90 deg/s and 180 deg/s^2. */
#define SERVO1_MAX_SPEED_US_S  667.0f
#define SERVO1_ACCEL_US_S2     1334.0f
#define SERVO1_UPDATE_MS       20U

static uint8_t servo1_started;
static TaskHandle_t servo1_task;
static uint8_t servo1_busy;
static volatile uint8_t servo1_hold;
static volatile uint8_t servo1_last_ok;
static uint16_t servo1_target_us;
/* Last successfully commanded pulse, not measured shaft position. */
static uint16_t servo1_command_us;

static HAL_StatusTypeDef Servo1_MoveSmooth(uint16_t target_us)
{
  const uint16_t start_us = servo1_command_us;
  const int32_t delta = (int32_t)target_us - (int32_t)start_us;
  const float distance = (float)((delta < 0) ? -delta : delta);
  /* K1 reserves at least half of the travel for the constant-speed phase. */
  const float max_ramp_distance = distance *
      ((target_us == SERVO1_RIGHT_12_US) ? 0.25f : 0.5f);
  float ramp_time = SERVO1_MAX_SPEED_US_S / SERVO1_ACCEL_US_S2;
  float ramp_distance = 0.5f * SERVO1_ACCEL_US_S2 * ramp_time * ramp_time;
  float peak_speed = SERVO1_MAX_SPEED_US_S;
  float cruise_time;
  float total_time;
  TickType_t start_tick;
  TickType_t last_update;

  if ((servo1_started == 0U) || (target_us < SERVO1_MIN_PULSE_US) ||
      (target_us > SERVO1_MAX_PULSE_US))
  {
    return HAL_ERROR;
  }
  if (servo1_hold) { return HAL_ERROR; }
  if (delta == 0) { return HAL_OK; }
  if (ramp_distance > max_ramp_distance)
  {
    ramp_time = sqrtf(2.0f * max_ramp_distance / SERVO1_ACCEL_US_S2);
    peak_speed = SERVO1_ACCEL_US_S2 * ramp_time;
    ramp_distance = max_ramp_distance;
  }
  cruise_time = (distance - 2.0f * ramp_distance) / peak_speed;
  total_time = 2.0f * ramp_time + cruise_time;
  start_tick = xTaskGetTickCount();
  last_update = start_tick;
  for (;;)
  {
    float elapsed;
    float travelled;
    float remaining;
    uint16_t offset;
    uint16_t pulse;
    TickType_t now;
    HAL_StatusTypeDef status;

    vTaskDelayUntil(&last_update, pdMS_TO_TICKS(SERVO1_UPDATE_MS));
    if (servo1_hold) { return HAL_ERROR; }
    now = xTaskGetTickCount();
    /* After a scheduling overrun, skip missed samples instead of busy-catching up. */
    if ((TickType_t)(now - last_update) >= pdMS_TO_TICKS(SERVO1_UPDATE_MS))
    {
      last_update = now;
    }
    elapsed = (float)(TickType_t)(now - start_tick) /
              (float)configTICK_RATE_HZ;
    if (elapsed >= total_time) { break; }
    if (elapsed < ramp_time)
    {
      travelled = 0.5f * SERVO1_ACCEL_US_S2 * elapsed * elapsed;
    }
    else if (elapsed < ramp_time + cruise_time)
    {
      travelled = ramp_distance + peak_speed * (elapsed - ramp_time);
    }
    else
    {
      remaining = total_time - elapsed;
      travelled = distance - 0.5f * SERVO1_ACCEL_US_S2 * remaining * remaining;
    }
    offset = (uint16_t)(travelled + 0.5f);
    pulse = (uint16_t)((delta > 0) ? (start_us + offset) : (start_us - offset));
    taskENTER_CRITICAL();
    status = servo1_hold ? HAL_ERROR : Servo1_SetPulseUs(pulse);
    taskEXIT_CRITICAL();
    if (status != HAL_OK) { return status; }
  }
  {
    HAL_StatusTypeDef status;
    taskENTER_CRITICAL();
    status = servo1_hold ? HAL_ERROR : Servo1_SetPulseUs(target_us);
    taskEXIT_CRITICAL();
    return status;
  }
}

static void StartServo1Task(void *argument)
{
  (void)argument;
  /* Startup zero is commanded before the scheduler starts. */
  vTaskDelay(pdMS_TO_TICKS(SERVO1_SETTLE_MS));
  taskENTER_CRITICAL();
  servo1_busy = 0U;
  taskEXIT_CRITICAL();
  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    HAL_StatusTypeDef status = Servo1_MoveSmooth(servo1_target_us);
    if (status == HAL_OK)
    {
      vTaskDelay(pdMS_TO_TICKS(SERVO1_SETTLE_MS));
    }
    taskENTER_CRITICAL();
    servo1_last_ok = ((status == HAL_OK) && !servo1_hold) ? 1U : 0U;
    servo1_busy = 0U;
    taskEXIT_CRITICAL();
  }
}

static void Servo1_RequestPosition(uint16_t target_us)
{
  taskENTER_CRITICAL();
  if ((servo1_task == NULL) || (servo1_busy != 0U))
  {
    taskEXIT_CRITICAL();
    return;
  }
  servo1_hold = 0U;
  servo1_last_ok = 0U;
  servo1_target_us = target_us;
  servo1_busy = 1U;
  taskEXIT_CRITICAL();
  (void)xTaskNotifyGive(servo1_task);
}

void Servo1_RequestCenter0(void)
{
  Servo1_RequestPosition(SERVO1_ZERO_PULSE_US);
}

void Servo1_RequestRight12(void)
{
  Servo1_RequestPosition(SERVO1_RIGHT_12_US);
}

void Servo1_RequestLeft40(void)
{
  Servo1_RequestPosition(SERVO1_LEFT_40_US);
}

void Servo1_RequestLeft90(void)
{
  Servo1_RequestPosition(SERVO1_LEFT_90_US);
}

void Servo1_RequestHold(void)
{
  taskENTER_CRITICAL();
  if (servo1_busy) { servo1_hold = 1U; }
  taskEXIT_CRITICAL();
}

uint8_t Servo1_LastMoveOK(void)
{
  return servo1_last_ok;
}

uint8_t Servo1_IsBusy(void)
{
  uint8_t busy;

  taskENTER_CRITICAL();
  busy = servo1_busy;
  taskEXIT_CRITICAL();
  return busy;
}

HAL_StatusTypeDef Servo1_Init(void)
{
  uint32_t timer_clock = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U)
  {
    timer_clock *= 2U;
  }
  if ((timer_clock < 1000000U) || ((timer_clock % 1000000U) != 0U))
  {
    return HAL_ERROR;
  }
  servo1_started = 0U;
  servo1_command_us = 0U;
  __HAL_TIM_SET_PRESCALER(&htim4, timer_clock / 1000000U - 1U);
  __HAL_TIM_SET_AUTORELOAD(&htim4, SERVO_TIMER_PERIOD);
  __HAL_TIM_SET_COUNTER(&htim4, 0U);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
  if (HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE) != HAL_OK)
  {
    return HAL_ERROR;
  }
  servo1_busy = 1U;
  return (xTaskCreate(StartServo1Task, "servo1", 192U, NULL,
                       APP_PRIORITY_SERVO, &servo1_task) == pdPASS) ?
          HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Servo1_MoveToCenter(void)
{
  return Servo1_SetPulseUs(SERVO1_ZERO_PULSE_US);
}

HAL_StatusTypeDef Servo1_SetPulseUs(uint16_t pulse_us)
{
  if ((pulse_us < SERVO1_MIN_PULSE_US) ||
      (pulse_us > SERVO1_MAX_PULSE_US))
  {
    return HAL_ERROR;
  }

  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse_us);
  if (servo1_started == 0U)
  {
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK)
    {
      return HAL_ERROR;
    }
    servo1_started = 1U;
  }
  servo1_command_us = pulse_us;
  return HAL_OK;
}
