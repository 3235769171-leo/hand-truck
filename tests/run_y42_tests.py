"""Exercise real Y42 transaction code with deterministic HAL/RTOS replies."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc")
if not compiler:
    raise SystemExit("GCC is required to run the Y42 host tests")

with tempfile.TemporaryDirectory(prefix="y42-tests-") as output_dir:
    binary = Path(output_dir) / ("y42_tests.exe" if os.name == "nt" else "y42_tests")
    command = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
               "-include", str(root / "tests/y42_host_platform.h"),
               "-I" + str(root / "Core/Inc"),
               "-I" + str(root / "Middlewares/Third_Party/FreeRTOS/Source/include"),
               str(root / "Core/Src/zdt_y42.c"),
               str(root / "tests/y42_host_test.c"), "-o", str(binary)]
    subprocess.run(command, check=True, cwd=str(root))
    raise SystemExit(subprocess.call([str(binary)], cwd=str(root)))
