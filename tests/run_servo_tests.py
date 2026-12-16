"""Exercise the real servo trajectory and task with fake time/PWM, no hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc") or shutil.which("cl")
if not compiler:
    raise SystemExit("Run with GCC or from an MSVC developer command prompt")
source = "\n".join(line for line in (root / "Core/Src/servo.c").read_text(
    encoding="utf-8").splitlines() if not line.startswith("#include"))
platform = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <setjmp.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef uint32_t TickType_t;
typedef void *TaskHandle_t;
#define configTICK_RATE_HZ 1000U
#define pdMS_TO_TICKS(x) (x)
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY UINT32_MAX
#define APP_PRIORITY_SERVO 2
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define TIM_CHANNEL_1 0
#define TIM_EVENTSOURCE_UPDATE 1
#define RCC_CFGR_PPRE1 1
static struct { uint32_t CFGR; } rcc;
#define RCC (&rcc)
static int htim4;
static uint32_t prescaler, period, pwm, tick, overrun, start_failure;
static uint32_t hold_after;
void Servo1_RequestHold(void);
static uint32_t samples[1000], times[1000], count, notifications, takes;
static jmp_buf done;
static void (*request_position)(void);
#define __HAL_TIM_SET_PRESCALER(h,v) ((void)(h), prescaler=(v))
#define __HAL_TIM_SET_AUTORELOAD(h,v) ((void)(h), period=(v))
#define __HAL_TIM_SET_COUNTER(h,v) ((void)(h), (void)(v))
static void WritePwm(uint32_t v) {
  assert(count < 1000); samples[count]=v; times[count++]=tick; pwm=v;
}
#define __HAL_TIM_SET_COMPARE(h,c,v) ((void)(h), (void)(c), WritePwm(v))
static uint32_t HAL_RCC_GetPCLK1Freq(void) { return 42000000; }
static HAL_StatusTypeDef HAL_TIM_GenerateEvent(int *h, int e)
{ (void)h; (void)e; return HAL_OK; }
static HAL_StatusTypeDef HAL_TIM_PWM_Start(int *h, int c)
{ (void)h; (void)c; return start_failure ? HAL_ERROR : HAL_OK; }
static int xTaskCreate(void (*fn)(void *), const char *n, unsigned stack,
                       void *arg, unsigned priority, TaskHandle_t *handle)
{ (void)fn; (void)n; (void)arg; assert(stack==192 && priority==2);
  *handle=(void*)1; return pdPASS; }
static TickType_t xTaskGetTickCount(void) { return tick; }
static void vTaskDelayUntil(TickType_t *last, TickType_t period_ms)
{ *last+=period_ms; tick=*last+overrun; overrun=0; if(hold_after && count>=hold_after) Servo1_RequestHold(); }
static void vTaskDelay(TickType_t delay) { tick+=delay; }
static unsigned ulTaskNotifyTake(unsigned clear, TickType_t timeout)
{
  assert(clear==pdTRUE && timeout==portMAX_DELAY);
  if (takes++) longjmp(done,1);
  request_position();
  return 1;
}
static unsigned xTaskNotifyGive(TaskHandle_t h)
{ assert(h); return ++notifications; }
HAL_StatusTypeDef Servo1_SetPulseUs(uint16_t pulse_us);
'''
cases = r'''
static void Move(uint16_t start, uint16_t end, uint32_t start_time) {
  tick=start_time; assert(Servo1_SetPulseUs(start)==HAL_OK); count=0;
  assert(Servo1_MoveSmooth(end)==HAL_OK);
  assert(pwm==end && servo1_command_us==end);
  if (start==end) { assert(count==0); return; }
  assert(count>1 && count<1000);
  uint32_t prev=start, peak=0;
  for (uint32_t i=0;i<count;i++) {
    assert(samples[i]>=841 && samples[i]<=2160);
    assert(end>start ? samples[i]>=prev && samples[i]<=end :
                       samples[i]<=prev && samples[i]>=end);
    uint32_t step=end>start ? samples[i]-prev : prev-samples[i];
    assert(step<=14); if(step>peak) peak=step; prev=samples[i];
    if(i) assert(times[i]-times[i-1]==20);
    if(i>=10) {
      /* 100ms finite differences bound acceleration despite 1us quantization. */
      int32_t curvature=(int32_t)samples[i]-2*(int32_t)samples[i-5]+
                        (int32_t)samples[i-10];
      assert(curvature>=-16 && curvature<=16);
    }
  }
  uint32_t first=end>start ? samples[0]-start : start-samples[0];
  uint32_t last=end>start ? end-samples[count-2] : samples[count-2]-end;
  assert(first<peak && last<peak);
  uint32_t distance=end>start ? end-start : start-end;
  if(distance>=334) { assert(peak>=12); }
  else { assert(peak<13); }
  float total = distance>=334 ? (float)distance/667.0f+0.5f :
                               2.0f*sqrtf((float)distance/1334.0f);
  assert((float)(tick-start_time)>=total*1000-1);
  assert((float)(tick-start_time)<=total*1000+21);
}
static void RequestRight12ThenLeft90(void) {
  Servo1_RequestRight12();
  Servo1_RequestLeft90();
}
static void RunRequest(void (*request)(void)) {
  request_position=request;
  takes=0;
  count=0;
  if(!setjmp(done)) StartServo1Task(NULL);
  assert(servo1_busy==0);
}
int main(void) {
  rcc.CFGR=1; assert(Servo1_Init()==HAL_OK);
  assert(prescaler==83 && period==19999 && pwm==0);
  assert(Servo1_MoveSmooth(1500)==HAL_ERROR);
  start_failure=1;
  assert(Servo1_MoveToCenter()==HAL_ERROR && servo1_command_us==0);
  start_failure=0; assert(Servo1_MoveToCenter()==HAL_OK);
  Servo1_RequestRight12(); assert(notifications==0); /* Startup busy. */
  Move(1500,2160,0); Move(2160,841,0); Move(841,1500,0);
  Move(1500,1520,0); Move(1520,1500,0); Move(1500,1501,0);
  Move(1500,1500,0); Move(1500,2160,UINT32_MAX-100);
  count=0; assert(Servo1_SetPulseUs(840)==HAL_ERROR);
  assert(Servo1_MoveSmooth(2161)==HAL_ERROR && count==0);
  assert(Servo1_MoveToCenter()==HAL_OK); overrun=100; count=0;
  assert(Servo1_MoveSmooth(2160)==HAL_OK && pwm==2160);
  for(uint32_t i=1;i<count;i++) assert(times[i]-times[i-1]>=20);
  assert(Servo1_MoveToCenter()==HAL_OK);
  RunRequest(RequestRight12ThenLeft90);
  assert(pwm==1588 && count>18 && notifications==1);
  /* With 20 ms samples, 200–360 ms is the cruise phase of the 0 to +12 move. */
  for (uint32_t i=10; i<=17; i++) {
    assert(samples[i]-samples[i-1]>=4 && samples[i]-samples[i-1]<=5);
  }
  assert(samples[1]-samples[0]<4 && samples[count-1]-samples[count-2]<4);
  RunRequest(Servo1_RequestLeft90);
  assert(pwm==841 && count>1 && notifications==2);
  RunRequest(Servo1_RequestLeft90);
  assert(pwm==841 && count==0 && notifications==3);
  RunRequest(Servo1_RequestRight12);
  assert(pwm==1588 && count>1 && notifications==4);
  assert(Servo1_LastMoveOK());
  hold_after=6;
  RunRequest(Servo1_RequestLeft90);
  assert(!Servo1_LastMoveOK() && count==6 && pwm>841 && pwm<1588);
  hold_after=0;
  RunRequest(Servo1_RequestLeft90);
  assert(Servo1_LastMoveOK() && pwm==841);
  puts("Servo tests passed: +12 trapezoidal move, -90 target, bounds, timing and busy requests");
  return 0;
}
'''

# Keep all generated sources and binaries under the user's D:\Codex directory.
build_root = root.parent / "build" / "servo-trapezoid-tests"
build_root.mkdir(parents=True, exist_ok=True)
with tempfile.TemporaryDirectory(dir=build_root) as directory:
    directory = Path(directory)
    harness = directory / "servo_test.c"
    harness.write_text(platform + source + cases, encoding="utf-8")
    binary = directory / ("servo_test.exe" if os.name == "nt" else "servo_test")
    if Path(compiler).stem.lower() == "cl":
        command = [compiler, "/nologo", "/std:c11", "/W3", str(harness),
                   "/Fo" + str(directory / "servo_test.obj"), "/Fe" + str(binary)]
    else:
        command = [compiler, "-std=c11", "-Wall", "-Wextra", str(harness),
                   "-lm", "-o", str(binary)]
    subprocess.run(command, check=True, cwd=directory)
    raise SystemExit(subprocess.call([str(binary)], cwd=directory))
