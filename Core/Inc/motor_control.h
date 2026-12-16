#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "main.h"
#include <stdint.h>

typedef enum
{
  MOTOR_ID_1 = 1U, /* Front-left wheel. */
  MOTOR_ID_2,      /* Rear-left wheel. */
  MOTOR_ID_3,      /* Rear-right wheel. */
  MOTOR_ID_4,      /* Front-right wheel. */
  MOTOR_ID_5,
  MOTOR_ID_6,
  MOTOR_ID_7
} MotorId_t;

#define MOTOR_PULSE_MIN_HZ  1U
#define MOTOR_PULSE_MAX_HZ  20000U

void Motor_Init(void);
/* USART3 motors 1-4 use addresses 1-4; USART2 motors 5-7 use 1,2,3. */
HAL_StatusTypeDef Motor_SetUartAddress(MotorId_t motor, uint8_t address);

HAL_StatusTypeDef Motor_UART_Enable(MotorId_t motor, uint8_t enable,
                                    uint8_t sync);
HAL_StatusTypeDef Motor_UART_SetSpeed(MotorId_t motor, uint8_t direction,
                                      uint16_t speed_rpm,
                                      uint8_t acceleration, uint8_t sync);
HAL_StatusTypeDef Motor_UART_MovePulses(MotorId_t motor, uint8_t direction,
                                        uint16_t speed_rpm,
                                        uint8_t acceleration, uint32_t pulses,
                                        uint8_t mode, uint8_t sync);
HAL_StatusTypeDef Motor_UART_Stop(MotorId_t motor, uint8_t sync);
HAL_StatusTypeDef Motor_UART_ZeroPosition(MotorId_t motor);
HAL_StatusTypeDef Motor_UART_SetZeroOrigin(MotorId_t motor, uint8_t store);
HAL_StatusTypeDef Motor_UART_Home(MotorId_t motor, uint8_t home_mode,
                                  uint8_t sync);
HAL_StatusTypeDef Motor_UART_ReadStatus(MotorId_t motor, uint8_t *status_flags,
                                        uint32_t timeout);
/* Probe an arbitrary UART address (1..255) on bus_motor's bus (U3 or U2). */
HAL_StatusTypeDef Motor_UART_ProbeAddress(MotorId_t bus_motor,
                                          uint8_t address,
                                          uint8_t *status_flags,
                                          uint32_t timeout);
/* Switch dual-firmware Y42/X42S mode (0xD5 0x69): fw_type 0=X, 1=Emm, 2=Turbo. */
HAL_StatusTypeDef Motor_UART_SetFirmwareType(MotorId_t motor, uint8_t store,
                                             uint8_t fw_type);
uint8_t Motor_UART_GetLastRx(uint8_t *buffer, uint8_t capacity,
                             HAL_StatusTypeDef *status);
HAL_StatusTypeDef Motor_UART_ReadHomeStatus(MotorId_t motor,
                                            uint8_t *home_flags,
                                            uint32_t timeout);
/* Read signed multi-turn encoder position (65536 counts/rev in Emm mode). */
HAL_StatusTypeDef Motor_UART_ReadEncoderCounts(MotorId_t motor,
                                               int64_t *signed_counts,
                                               uint32_t timeout);
/* Trigger queued moves on the entire UART bus containing this motor. */
HAL_StatusTypeDef Motor_UART_StartSyncedBus(MotorId_t motor);

/* direction_level is the electrical level placed on the DIR pin. */
HAL_StatusTypeDef Motor_PulseMove(MotorId_t motor, uint8_t direction_level,
                                  uint32_t pulse_count,
                                  uint32_t pulse_hz);
HAL_StatusTypeDef Motor_PulseStop(MotorId_t motor);
uint8_t Motor_PulseIsBusy(MotorId_t motor);

#endif
