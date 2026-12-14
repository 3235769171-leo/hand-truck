"""Build and run the production mecanum kinematics module without hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc")
if not compiler:
    raise SystemExit("GCC is required")

with tempfile.TemporaryDirectory(prefix="chassis-kinematics-tests-") as output_dir:
    binary = Path(output_dir) / (
        "chassis_kinematics_test.exe" if os.name == "nt" else "chassis_kinematics_test"
    )
    subprocess.run(
        [
            compiler,
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I" + str(root / "Core/Inc"),
            str(root / "Core/Src/chassis_kinematics.c"),
            str(root / "tests/chassis_kinematics_host_test.c"),
            "-lm",
            "-o",
            str(binary),
        ],
        check=True,
    )
    raise SystemExit(subprocess.call([str(binary)]))
