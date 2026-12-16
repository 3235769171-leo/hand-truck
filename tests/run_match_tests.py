"""Compile the production task entry points, map, USART1 parser and arm sequence."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
from run_vision_uart_tests import stubs

root = Path(__file__).resolve().parents[1]
src = (root / 'Core/Src/task_basis.c').read_text(encoding='utf8')
def extract(first, last):
    at = src.index(first)
    return src[at:src.index(last, at)]

with tempfile.TemporaryDirectory(prefix='match-tests-') as tmp:
    out = Path(tmp)
    for name, content in stubs.items():
        (out / name).write_text(content, encoding='utf8')
    definitions = extract("#define KEY_SCAN_PERIOD_MS", "QueueHandle_t g_key_event_queue")
    definitions += extract("static MatchCalibration_t match_cal", "static GPIO_TypeDef")
    tasks = extract("static void ReportMechResult(", "static void DrawWt61Data")
    tasks += src[src.index('void StartKeyTask(void *argument)'):]
    (out / 'match_definitions.inc').write_text(definitions, encoding='utf8')
    (out / 'match_tasks.inc').write_text(tasks, encoding='utf8')
    exe = out / ('match.exe' if os.name == 'nt' else 'match')
    compiler = shutil.which('gcc')
    if not compiler:
        raise SystemExit('GCC required')
    subprocess.run([compiler, '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-include', str(out / 'main.h'), '-I'+str(out), '-I'+str(root/'Core/Inc'),
                    str(root/'Core/Src/vision_uart.c'), str(root/'Core/Src/match_flow.c'),
                    str(root/'tests/match_route_host_test.c'), '-lm', '-o', str(exe)],
                   check=True, cwd=root)
    raise SystemExit(subprocess.call([str(exe)], cwd=root, timeout=15))
