"""Build and run the LubanCat vision UART protocol tests without hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc")
if not compiler:
    raise SystemExit("GCC is required")

stubs = {
    "main.h": """#ifndef __MAIN_H
#define __MAIN_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef struct { int unused; } UART_HandleTypeDef;
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *data, uint16_t size, uint32_t timeout);
#endif
""",
    "FreeRTOS.h": """#ifndef FREERTOS_H
#define FREERTOS_H
#include <stdint.h>
#define pdTRUE 1
#define portMAX_DELAY UINT32_MAX
typedef int BaseType_t;
typedef void *SemaphoreHandle_t;
typedef struct { int unused; } StaticSemaphore_t;
#endif
""",
    "semphr.h": """#ifndef SEMPHR_H
#define SEMPHR_H
#include "FreeRTOS.h"
static inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *s) { return (SemaphoreHandle_t)s; }
static inline BaseType_t xSemaphoreTake(SemaphoreHandle_t s, uint32_t t) { (void)s; (void)t; return pdTRUE; }
static inline BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { (void)s; return pdTRUE; }
#endif
""",
    "task.h": """#ifndef INC_TASK_H
#define INC_TASK_H
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#endif
""",
}

def build_and_run(out):
    for name, content in stubs.items():
        (out / name).write_text(content, encoding="utf-8")
    binary = out / ("vision_uart_test.exe" if os.name == "nt" else "vision_uart_test")
    subprocess.run(
        [
            compiler,
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-include", str(out / "main.h"),
            "-I" + str(out),
            "-I" + str(root / "Core/Inc"),
            str(root / "Core/Src/vision_uart.c"),
            str(root / "tests/vision_uart_host_test.c"),
            "-lm",
            "-o",
            str(binary),
        ],
        check=True,
    )
    return subprocess.call([str(binary)])


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="vision-uart-tests-") as output_dir:
        raise SystemExit(build_and_run(Path(output_dir)))
