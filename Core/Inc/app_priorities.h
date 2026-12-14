#ifndef APP_PRIORITIES_H
#define APP_PRIORITIES_H

/* Native FreeRTOS priorities: larger values run first. */
#define APP_PRIORITY_MOTOR    (tskIDLE_PRIORITY + 4U)
#define APP_PRIORITY_KEYS     (tskIDLE_PRIORITY + 3U)
#define APP_PRIORITY_RX       (tskIDLE_PRIORITY + 3U)
#define APP_PRIORITY_SERVO    (tskIDLE_PRIORITY + 2U)
#define APP_PRIORITY_DISPLAY  (tskIDLE_PRIORITY + 1U)
#define APP_PRIORITY_DIAG     (tskIDLE_PRIORITY + 1U)

#endif
