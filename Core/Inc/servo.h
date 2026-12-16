#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"

/* Call once before starting the scheduler; creates the servo owner task. */
HAL_StatusTypeDef Servo1_Init(void);
/* The turntable's logical zero is mechanically aligned to this midpoint. */
HAL_StatusTypeDef Servo1_MoveToCenter(void);
/* Pulse targets need physical calibration; only the servo owner should write. */
HAL_StatusTypeDef Servo1_SetPulseUs(uint16_t pulse_us);
/* Task context only. Requests during startup or motion are ignored. */
void Servo1_RequestCenter0(void);
void Servo1_RequestRight12(void);
void Servo1_RequestLeft40(void);
void Servo1_RequestLeft90(void);
uint8_t Servo1_IsBusy(void);
/* Cancel the ramp, keeping the most recent PWM. No position sensor is implied. */
void Servo1_RequestHold(void);
uint8_t Servo1_LastMoveOK(void);

#endif
