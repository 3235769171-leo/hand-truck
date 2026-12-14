"""Build and run the production WT61 parser without hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc")
if not compiler:
    raise SystemExit("GCC is required")
with tempfile.TemporaryDirectory(prefix="wt61-tests-") as output_dir:
    binary = Path(output_dir) / ("wt61_test.exe" if os.name == "nt" else "wt61_test")
    subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(root / "Core/Inc"),
                    str(root / "Core/Src/wt61.c"),
                    str(root / "tests/wt61_host_test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
    source = (root / "Core/Src/task_basis.c").read_text(encoding="utf-8")
    display = source[source.index("static void DrawWt61Data(void)"):
                     source.index("static void DrawJc014Status")]
    harness = r'''
#include "wt61.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define ST7735_GREEN 1
#define ST7735_YELLOW 2
#define ST7735_CYAN 3
#define ST7735_BLACK 0
#define ST7735_WIDTH 128
static WT61_Sample_t sample;
static uint32_t now;
static char rows[9][22];
uint32_t HAL_GetTick(void) { return now; }
void WT61_GetSample(WT61_Sample_t *out) { *out = sample; }
static void ST7735_FillRect(unsigned x, unsigned y, unsigned w, unsigned h, unsigned c)
{ (void)x; (void)y; (void)w; (void)h; (void)c; }
static void ST7735_DrawString(unsigned x, unsigned y, const char *s, unsigned c, unsigned b, unsigned size)
{
  (void)x; (void)c; (void)b; (void)size;
  assert(y >= 36 && y <= 100 && strlen(s) <= 20);
  snprintf(rows[(y-36)/8], 22, "%s", s);
}
'''
    cases = r'''
int main(void) {
  DrawWt61Data(); assert(strcmp(rows[0], "Roll: WAIT") == 0);
  sample.valid = 7; now = 10;
  sample.raw[2][0] = -32768; sample.raw[2][1] = 16384;
  sample.raw[1][0] = -32768; sample.raw[1][1] = 32767;
  sample.raw[0][2] = 2048;
  DrawWt61Data();
  assert(strcmp(rows[0], "Roll:-180.00 deg") == 0);
  assert(strcmp(rows[1], "Pitch:+90.00 deg") == 0);
  assert(strcmp(rows[3], "Gx:-2000.00 d/s") == 0);
  assert(strcmp(rows[4], "Gy:+1999.93 d/s") == 0);
  assert(strcmp(rows[8], "Az:+1.00 g") == 0);
  now = 1001; sample.updated_ms[2] = now;
  DrawWt61Data();
  assert(strcmp(rows[3], "Gx: TIMEOUT") == 0);
  assert(strcmp(rows[0], "Roll:-180.00 deg") == 0);
  now = 20; sample.updated_ms[1] = UINT32_MAX-10;
  DrawWt61Data(); assert(strcmp(rows[3], "Gx:-2000.00 d/s") == 0);
  puts("WT61 display: signed units/ranges, row width, per-group timeout and tick wrap passed");
  return 0;
}
'''
    test_source = Path(output_dir) / "display_test.c"
    test_source.write_text(harness + display + cases, encoding="utf-8")
    subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(root / "Core/Inc"), str(test_source),
                    "-o", str(binary)], check=True)
    raise SystemExit(subprocess.call([str(binary)]))
