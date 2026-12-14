"""Build and run the closed-loop Mecanum + WT61 yaw chassis controller tests."""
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
#endif
""",
    "FreeRTOS.h": """#ifndef FREERTOS_H
#define FREERTOS_H
#include <stdint.h>
#define pdTRUE 1
#define pdMS_TO_TICKS(ms) (ms)
#endif
""",
    "task.h": """#ifndef INC_TASK_H
#define INC_TASK_H
#include <stdint.h>
uint32_t ulTaskNotifyTake(int clear_on_exit, uint32_t ticks_to_wait);
#endif
""",
}

with tempfile.TemporaryDirectory(prefix="chassis-control-tests-") as output_dir:
    out = Path(output_dir)
    for name, content in stubs.items():
        (out / name).write_text(content, encoding="utf-8")
    binary = out / (
        "chassis_control_test.exe" if os.name == "nt" else "chassis_control_test"
    )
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
            str(root / "Core/Src/chassis_kinematics.c"),
            str(root / "Core/Src/chassis_control.c"),
            str(root / "tests/chassis_control_host_test.c"),
            "-lm",
            "-o",
            str(binary),
        ],
        check=True,
    )
    raise SystemExit(subprocess.call([str(binary)]))
