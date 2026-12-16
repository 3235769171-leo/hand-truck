/* Offline only. Sensor samples, wheels, buttons and arm actuators are fakes.
 * Never use the fixture's four synthetic distances for actual hardware. */
#include "chassis_control.h"
#include "vision_uart.h"
#include "match_flow.h"
#include "mech_control.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef void *TaskHandle_t;
typedef uint32_t TickType_t;
typedef struct { unsigned key, pressed, reserved, count; } KeyEvent_t;
#define pdTRUE 1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) (ms)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define g_key_event_queue 1
#include "match_definitions.inc"

static void StartKeyTask(void *);
static void KeyPress(unsigned mask);
static jmp_buf finished, key_finished;
static unsigned top_waits, scan, keys, key_stop_at=24, jog_steps;
static uint32_t now_ms;
static UART_HandleTypeDef uart;
static unsigned zone, arm, leg, turns, count, raw_count, ring_count, queries;
static unsigned slot, req, frame, align_cmd, continuous, mode_active, ready_color;
static unsigned stop_count, emergency_count, opening, servo_busy, servo_requests;
static unsigned pan_ops, pose_ops, cal, returning, trace_n, grip_count, aborted;
static float correction;
static char trace[96];
static uint8_t held, tray_color, rough_color;
static const float taught[] = {37.25f, 52.5f, 101.75f, 42.125f};
static const unsigned stops[] = {4,6,8,10,12,14};
static const unsigned x[] = {2250,2100,2100,1200,1200,1200,1200,350,350,1200,1200,1200,1200,350,350,2100,2100,2250};
static const unsigned y[] = {0,0,1200,1200,380,2000,2050,2050,1200,1200,380,2000,2050,2050,1200,1200,0,0};

enum Fault {
  NORMAL, NO_COLOR, OLD_COLOR, BAD_COLOR, WRONG_FOREVER, WRONG_STORE, WRONG_REGRAB,
  K3_WAIT, K4_GRIP, K3_ROUGH, K4_RAW, K3_TURN, K4_COLOR, K3_AFTER_MOVE,
  SILENT, ONE_CENTER, ONE_RING, LOST_LINE, BAD_ANGLE, NO_RED, OUT_OF_IMAGE,
  NO_RING, DRIVE_AWAY, BRAKE_FAIL, RX_ERROR, IMU_FAIL, START_FAIL, MODE_FAIL,
  CONT_FAIL, COLOR_FAIL, IDLE_FAIL, ARM_FAIL, SERVO_FAIL, CAL_CANCEL, CAL_LIMIT
};
static enum Fault fault;
static float wrap(float v) {
  while (v>180) v-=360;
  while (v<=-180) v+=360;
  return v;
}
static int near(float a,float b) { return fabsf(a-b)<0.005f; }
static void Mark(char c) {
  assert(trace_n+1<sizeof(trace));
  trace[trace_n++]=c; trace[trace_n]=0;
}
static int raw(void) { return leg==4 || leg==10; }
static int rough(void) { return leg==6 || leg==12; }
static int store(void) { return leg==8 || leg==14; }
static int yy(unsigned i) {
  if (i==0 || i==17) return zone==1?150:2250;
  if (i==1 || i==16) return zone==1?300:2100;
  return (int)y[i];
}
static float heading(void) { return wrap(g_chassis.last_yaw_rel_deg+(zone==1?0:180)-correction); }
static void Feed(const uint8_t *data, unsigned n) {
  for (unsigned i=0;i<n;i++) Vision_OnRxByte(data[i]);
}
static void Center(unsigned px,unsigned py) {
  uint8_t f[]={0xcc,5,px&255,px>>8,py&255,py>>8,0xdd};
  Feed(f,sizeof(f));
}
static void Ring(unsigned px,unsigned py,float a) {
  uint8_t f[]={0xcc,3,px&255,px>>8,py&255,py>>8,0,0,0,0,0xdd};
  memcpy(f+6,&a,4);
  Feed(f,sizeof(f));
}
static void Color(unsigned color) {
  uint8_t f[]={0xcc,2,0,0,color,0xdd}; Feed(f,sizeof(f));
}
uint32_t HAL_GetTick(void) { return now_ms; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t ms) {
  assert(u==&uart && n==3 && p[0]==0xaa && p[2]==0xbb && ms==30);
  assert(!cal);
  unsigned cmd=p[1];
  if (cmd==1) {
    if (fault==START_FAIL && leg==0) return HAL_ERROR;
    if (fault==IDLE_FAIL && align_cmd) return HAL_ERROR;
    if (align_cmd && fault==NORMAL) {
      assert(frame>=(align_cmd==7?5U:9U));
    }
    mode_active=align_cmd=continuous=req=0;
    return HAL_OK;
  }
  assert(!aborted && (raw() || rough() || store()));
  assert(near(heading(),raw()?-90:(rough()?90:0)));
  if (arm) { assert(opening && g_mech.homed && near(g_mech.current.lift_mm,90)); }
  if (cmd==7 || cmd==3) {
    assert(!mode_active && count<6 && leg==stops[count]);
    assert((cmd==7)==raw());
    if (fault==MODE_FAIL) return HAL_ERROR;
    if (cmd==7) { ++raw_count; } else { ++ring_count; }
    count++;
    mode_active=align_cmd=cmd;
    frame=slot=0;
    return HAL_OK;
  }
  if (cmd==0x14) {
    assert(align_cmd && !continuous);
    continuous=1;
    return fault==CONT_FAIL?HAL_ERROR:HAL_OK;
  }
  assert(cmd==2 && !req && !align_cmd && (mode_active==0 || mode_active==2));
  if (fault==COLOR_FAIL) return HAL_ERROR;
  if (arm) {
    if (raw() || (rough() && slot==1)) assert(near(g_mech.current.pan_deg,0));
    else assert(near(g_mech.current.pan_deg,45));
  } else { assert(raw()); }
  mode_active=2;
  req=1; queries++;
  return HAL_OK;
}
static unsigned xTaskNotifyGive(TaskHandle_t t) { assert(t); return 1; }
static uint8_t KeyIsPressed(unsigned i) {
  return scan>=6 && scan<15 && (keys&(1U<<i))?1:0;
}
static int xQueueSend(int q,KeyEvent_t *e,int t) { (void)q;(void)e;(void)t;return 1; }
static TickType_t xTaskGetTickCount(void) { return scan*10; }
static void vTaskDelayUntil(TickType_t *last,TickType_t delta) {
  *last+=delta;
  if (++scan==key_stop_at) longjmp(key_finished,1);
}
static void KeyPress(unsigned mask) {
  scan=0; keys=mask;
  if (setjmp(key_finished)==0) StartKeyTask(NULL);
}
static void Abort(unsigned mask) { KeyPress(mask); aborted=1; }
static unsigned ulTaskNotifyTake(unsigned clear,uint32_t timeout) {
  assert(clear==pdTRUE);
  if (timeout==portMAX_DELAY) {
    if (top_waits++) longjmp(finished,1);
    return 1;
  }
  now_ms+=timeout;
  if (!continuous) {
    assert(timeout==CHASSIS_SQR_PAUSE_MS || (leg==2 && timeout==MAP_STATION_PAUSE_MS));
    return 0;
  }
  ++frame;
  if (fault==K3_WAIT) { Abort(4); return 1; }
  if (fault==SILENT) return 0;
  if (fault==RX_ERROR && frame==2) { Vision_OnRxError(); return 0; }
  if (align_cmd==7) {
    if (fault==ONE_CENTER) {
      if (frame==1) Center(640,360);
      else Ring(640,360,0.0f); /* wrong type cannot refresh the center */
    }
    else if (fault==DRIVE_AWAY) Center(1050,440);
    else if (fault==OUT_OF_IMAGE) Center(64999,360);
    else if (frame==1) Center(680,390);
    else Center(640,360);
  } else {
    assert(align_cmd==3);
    if (fault==ONE_RING && frame>4) return 0;
    if (frame==1) Ring(0,0,2.5f);
    else if (frame<=4 || fault==NO_RING) Ring(0,0,0.1f);
    else if (fault==LOST_LINE) Ring(640,360,999.0f);
    else if (fault==BAD_ANGLE) Ring(640,360,NAN);
    else if (fault==NO_RED) Ring(10640,360,0.1f);
    else if (frame==5) Ring(10680,389,0.1f);
    else Ring(642,358,0.1f);
  }
  return 0;
}
static void vTaskDelay(uint32_t ticks) {
  now_ms+=ticks;
  if (cal==3 && jog_ready && jog_waiting) {
    if (jog_steps<2) {
      key_stop_at=13; KeyPress(2); key_stop_at=24;
      assert(jog_held && !jog_stop);
    } else if(fault==CAL_CANCEL) Abort(4);
    else KeyPress(1);
    return;
  }
  if (cal && match_cal_active && returning) {
    returning=0;
    if (fault==CAL_CANCEL) Abort(4);
    else KeyPress(1);
    return;
  }
  if (servo_busy) {
    servo_busy=0;
    if (fault==K4_GRIP && !opening) { Abort(8); return; }
  }
  if (fault==K3_ROUGH && rough() && rough_color && !held && !mode_active &&
      near(g_mech.current.lift_mm,90)) { Abort(4); return; }
  if (!req) return;
  req=0;
  if (fault==K4_COLOR) { Abort(8); return; }
  if (fault==NO_COLOR) return;
  if (fault==BAD_COLOR) { Color(7); return; }
  if (fault==OLD_COLOR) { Color(1); now_ms+=300; return; }
  if (fault==WRONG_FOREVER) { Color(3); return; }
  /* First pass deliberately presents BLUE before RED. Waiting must not grip it.
   * The rough tray presents a different color on each batch. */
  if (raw() && queries==1) { Color(3); return; }
  if (raw()) {
    assert(slot<3);
    ready_color=++slot;
  } else if (rough() && slot==0) {
    slot=1;
    ready_color=(leg==6?2U:3U);
    tray_color=ready_color;
  } else if (rough()) {
    assert(rough_color && (slot==1 || fault==WRONG_REGRAB));
    if (fault==WRONG_REGRAB) { Color(1); return; }
    slot=2;
    ready_color=rough_color;
  } else {
    assert(store() && tray_color);
    if (fault==WRONG_STORE) { Color(1); return; }
    slot=1; ready_color=tray_color;
  }
  Color(ready_color);
}
void Servo1_RequestHold(void) { servo_busy=0; }
uint8_t Servo1_LastMoveOK(void) { return fault!=SERVO_FAIL; }
uint8_t Servo1_IsBusy(void) { return (uint8_t)servo_busy; }
void Servo1_RequestLeft90(void) {
  assert(arm && !aborted && !servo_busy);
  servo_busy=1; servo_requests++;
  if (held) {
    if (near(g_mech.current.pan_deg,45)) {
      assert(near(g_mech.current.lift_mm,90));
      assert(raw() || rough());
      tray_color=held;
    } else if (rough()) {
      assert(near(90-g_mech.current.lift_mm,taught[1]));
      rough_color=held; Mark('P');
    } else {
      assert(store() && near(90-g_mech.current.lift_mm,taught[3]));
      assert(held==(leg==8?2:3));
      Mark('S');
    }
    held=0;
  }
  opening=1;
}
void Servo1_RequestRight12(void) {
  assert(arm && !aborted && !held && opening && ready_color && !mode_active);
  assert(!near(g_mech.current.lift_mm,90));
  if (raw()) {
    assert(near(90-g_mech.current.lift_mm,78.43f) && near(g_mech.current.pan_deg,0));
    assert(ready_color==slot);
    Mark(" RYB"[ready_color]);
  } else if (near(g_mech.current.pan_deg,45)) {
    assert(near(90-g_mech.current.lift_mm,taught[0]) && ready_color==tray_color);
    Mark('T'); tray_color=0;
  } else {
    assert(rough() && ready_color==rough_color && near(90-g_mech.current.lift_mm,taught[2]));
    Mark('G'); rough_color=0;
  }
  held=(uint8_t)ready_color; ready_color=0;
  grip_count++; opening=0; servo_busy=1; servo_requests++;
}
void Mech_RequestAbort(MechController_t *c) { c->abort_requested=1; }
MechStatus_t Mech_EmergencyStop(MechController_t *c) { c->homed=0; emergency_count++;return MECH_OK; }
MechStatus_t Mech_HomePanAndZeroAll(MechController_t *c,uint32_t ms) {
  assert(ms==5000); c->homed=1; c->abort_requested=0;
  c->current=(MechPose_t){0,90,0};return MECH_OK;
}
MechStatus_t Mech_SavePanZeroOrigin(MechController_t *c) { (void)c; assert(0);return MECH_OK; }
MechStatus_t Mech_RoughVertical(MechController_t *c,float target,float measured) {
  assert(c->homed && c->lidar_retracted && !c->abort_requested && !aborted);
  assert(near(c->current.pan_deg,0) && near(c->current.ext_mm,0));
  assert(near(measured,taught[2]) && (near(target,0) || (rough() && near(target,taught[2]))));
  c->current.lift_mm=90-target;
  return MECH_OK;
}
MechStatus_t Mech_JogLiftDown(MechController_t *c, const volatile uint8_t *stop, float *drop, MechDropReport_t report) {
  assert(!*stop && cal==3 && jog_ready && jog_held && !jog_waiting);
  assert(c->homed && c->config.lift_min_mm==5 && near(c->current.pan_deg,0));
  ++jog_steps;
  *drop=jog_steps==1?32.0f:taught[2]-32.0f;
  c->current.lift_mm-=*drop;
  report(90-c->current.lift_mm);
  KeyPress(0);
  assert(*stop && !jog_held);
  return jog_steps==2 && fault==CAL_LIMIT?MECH_ERR_DROP_LIMIT:MECH_OK;
}
MechStatus_t Mech_TeachLiftDrop(MechController_t *c,const volatile uint8_t *stop,float *drop) {
  assert(cal>=1 && cal<=4 && match_cal_active && c->homed && !*stop);
  assert(near(c->current.pan_deg,cal==1?45:0) && near(c->current.lift_mm,90));
  KeyPress(1);
  assert(*stop);
  *drop=taught[cal-1];
  c->current.lift_mm=90-*drop;
  returning=1;
  return fault==CAL_LIMIT?MECH_ERR_DROP_LIMIT:MECH_OK;
}
MechStatus_t Mech_MoveToSafe(MechController_t *c,const MechPose_t *p,uint32_t ms) {
  assert(arm && c->homed && !aborted && !mode_active && !servo_busy && ms==8000);
  assert(near(p->ext_mm,0) && p->lift_mm>=5 && p->lift_mm<=90);
  if (!near(p->pan_deg,c->current.pan_deg)) {
    assert(near(p->lift_mm,90) && near(c->current.lift_mm,90));
    assert(near(p->pan_deg,45) || near(p->pan_deg,0));
    pan_ops++;
  }
  pose_ops++;
  if (fault==ARM_FAIL) return MECH_ERR_MOTOR_STALL;
  c->current=*p;
  return MECH_OK;
}
float Chassis_WrapDeg180(float a) { return wrap(a); }
void Chassis_RequestAbort(ChassisController_t *c) { c->abort_requested=1; }
void Chassis_StopImmediate(ChassisController_t *c) { (void)c;stop_count++; }
ChassisStatus_t Chassis_CaptureHeadingZero(ChassisController_t *c) {
  assert(!cal && !c->abort_requested); c->heading_zero_valid=1;c->last_yaw_rel_deg=0;return CHASSIS_OK;
}
ChassisStatus_t Chassis_UpdateImu(ChassisController_t *c) {
  (void)c;return fault==IMU_FAIL?CHASSIS_ERR_IMU_TIMEOUT:CHASSIS_OK;
}
ChassisStatus_t Chassis_EnableDrive(ChassisController_t *c) { assert(c->heading_zero_valid);return CHASSIS_OK; }
float Chassis_ComputeYawRateCmd(const ChassisControlParams_t *p,float target,float cur,float gz,
                                float dt,float *s,uint8_t turn) {
  (void)p;(void)gz;(void)dt;(void)s;(void)turn;
  assert(raw() && near(wrap(target-cur),0));
  return 0;
}
ChassisStatus_t Chassis_SendTwist(ChassisController_t *c,const ChassisTwist_t *t,uint8_t accel) {
  assert(!aborted && continuous && !held);
  assert(hypotf(t->vx_mps,t->vy_mps)<=MATCH_ADJUST_MAX_MPS+0.0001f);
  if (t->wz_radps!=0) {
    assert(align_cmd==3 && !t->vx_mps && !t->vy_mps && t->wz_radps<0);
    c->last_yaw_rel_deg=wrap(c->last_yaw_rel_deg-0.75f); correction-=0.75f;
  } else if (t->vx_mps!=0 || t->vy_mps!=0) {
    assert(t->vx_mps>0 && t->vy_mps<0);
    if (fault==K4_RAW) Abort(8);
  } else if (fault==BRAKE_FAIL && accel==MAT_ALIGN_BRAKE_ACCEL) return CHASSIS_ERR_UART;
  return CHASSIS_OK;
}
ChassisStatus_t Chassis_TurnToYaw(ChassisController_t *c,float yaw,uint32_t ms) {
  assert(!aborted && !mode_active && !held && ms==8000);
  assert(near(fabsf(wrap(yaw-c->last_yaw_rel_deg)),leg==15?180:90));
  if (fault==K3_TURN && leg==4) { Abort(4);return CHASSIS_ERR_ABORTED; }
  turns++;c->last_yaw_rel_deg=yaw;return CHASSIS_OK;
}
ChassisStatus_t Chassis_MoveLinear(ChassisController_t *c,float dx,float dy,float yaw,uint32_t ms) {
  assert(!aborted && !mode_active && !held && ms==20000 && leg<17);
  assert(near(wrap(yaw-c->last_yaw_rel_deg),0));
  if (arm) assert(near(g_mech.current.lift_mm,90) && near(g_mech.current.pan_deg,0));
  float r=heading()*0.01745329252f;
  assert((int)x[leg]+(int)lroundf(1000*(dx*sinf(r)+dy*cosf(r)))==(int)x[leg+1]);
  assert(yy(leg)+(int)lroundf(1000*(dx*cosf(r)-dy*sinf(r)))==yy(leg+1));
  leg++;
  if (leg==4 && fault==K3_AFTER_MOVE) Abort(4);
  return CHASSIS_OK;
}
#include "match_tasks.inc"

static void Run(void) {
  top_waits=0;
  KeyPress(4);
  assert(chassis_busy && chassis_start_pending);
  if (!setjmp(finished)) StartChassisTask(NULL);
  assert(!chassis_busy && !chassis_stop_requested && !match_cal_active);
}
static void Reset(unsigned z, unsigned use_arm, enum Fault how) {
  zone=z;arm=use_arm;fault=how;
  leg=turns=count=raw_count=ring_count=queries=slot=req=frame=align_cmd=continuous=0;
  mode_active=ready_color=stop_count=emergency_count=opening=servo_busy=servo_requests=0;
  pan_ops=pose_ops=cal=returning=trace_n=grip_count=aborted=0;
  trace[0]=0; correction=0; held=tray_color=rough_color=0;
  now_ms=UINT32_MAX-5800U;
  memset(&g_chassis,0,sizeof(g_chassis));
  memset(&g_mech,0,sizeof(g_mech));
  g_mech.homed=(uint8_t)arm;g_mech.lidar_retracted=1;
  g_mech.config.lift_min_mm=5;
  taught_rough_mm=taught[2];
  g_mech.current=(MechPose_t){0,90,0};
  Vision_Init(&uart);
  Center(640,360); Ring(640,360,0); Color(1);
  mech_busy=chassis_busy=chassis_start_pending=chassis_stop_requested=chassis_estop_pending=0;
  pending_mech_action=MECH_KEY_NONE;
  chassis_preset_index=(uint8_t)((arm?11:9)+zone-1);
  mech_task_handle=(void*)1;chassis_task_handle=(void*)2;
  for (unsigned i=0;i<4;i++) match_cal.travel_mm[i]=taught[i];
}
int main(void) {
  (void)StartMechTask;
  assert(CHASSIS_PRESET_COUNT==17);
  assert(!Match_ValidTravel(87) && Match_ValidHeight(MATCH_ROUGH_PICK,87));
  assert(Match_ValidHeight(MATCH_ROUGH_PICK,101.75f) && !Match_ValidHeight(MATCH_ROUGH_PLACE,87));
  assert(!Match_ValidHeight(MATCH_TRAY_PICK,87) && !Match_ValidHeight(MATCH_STORE_PLACE,87));
  for (unsigned i=0;i<4;i++) {
    Reset(1,1,NORMAL);
    match_cal.travel_mm[i]=0;
    Run();assert(!leg && !trace_n && !queries && !servo_requests && strstr(chassis_status_line,"CAL:"));
    Reset(1,1,NORMAL);
    match_cal.travel_mm[i]=i==0?NAN:i==1?INFINITY:i==2?-1.0f:85.01f;
    Run();assert(!leg && !servo_requests && strstr(chassis_status_line,"CAL:"));
  }
  Reset(1,1,NORMAL); taught_rough_mm=0; Run();
  assert(!leg && !servo_requests && strstr(chassis_status_line,"CAL: ROUGH"));
  Reset(1,1,NORMAL);g_mech.homed=0;Run();
  assert(!leg && !servo_requests && strstr(chassis_status_line,"K1 HOME"));
  Reset(2,1,NORMAL);g_mech.lidar_retracted=0;Run();assert(!leg && !servo_requests);
  Reset(2,1,NORMAL);g_mech.current.lift_mm=45;Run();assert(!leg && !servo_requests);
  for (unsigned i=0;i<4;i++) {
    for (unsigned j=0;j<3;j++) {
      Reset(1,1,j==0?NORMAL:j==1?CAL_CANCEL:CAL_LIMIT);
      jog_steps=0;cal=i+1;
      match_cal.travel_mm[i]=0;
      chassis_preset_index=(uint8_t)(13+i);
      Run();
      assert(!leg && !queries && !grip_count);
      if (cal==3) assert(jog_steps==2 && !jog_ready && near(g_mech.config.lift_min_mm,5));
      assert(near(match_cal.travel_mm[i],j==0?taught[i]:0));
      if (j==0) assert(!strcmp(chassis_status_line,"CAL OK (RAM)"));
      assert(!j ? near(g_mech.current.lift_mm,90) && near(g_mech.current.pan_deg,0) : 1);
      assert(j!=1 || !g_mech.homed);
    }
  }
  /* After CAL or RUN completes, K4 must have just one arm owner even if a
   * previous preset remains selected. Before dispatch the queued run owns it. */
  Reset(1,1,NORMAL);
  KeyPress(4); assert(chassis_owns_arm);
  KeyPress(8); assert(!mech_busy);
  top_waits=0;
  if (!setjmp(finished)) StartChassisTask(NULL);
  assert(!leg && !servo_requests && emergency_count==1 && !chassis_owns_arm);
  Reset(1,1,NORMAL);
  KeyPress(8); assert(mech_busy && !chassis_owns_arm);
  top_waits=0;
  if (!setjmp(finished)) StartChassisTask(NULL);
  assert(!emergency_count);
  top_waits=0;
  if (!setjmp(finished)) StartMechTask(NULL);
  assert(emergency_count==1 && !g_mech.homed && !mech_busy);
  puts("PASS | 4 independent CAL slots, return-to-top, cancel, limits, invalid travel, missing home, lidar flag");
  for (unsigned a=0;a<=1;a++) for (unsigned z=1;z<=2;z++) {
    Reset(z,a,NORMAL);Run();
    assert(leg==17 && count==6 && turns==(z==1?8U:9U) && !mode_active && !held);
    assert(near(heading(),z==1?0:180) && near(correction,-3.0f));
    assert(raw_count==2 && ring_count==4 && queries==(a?13U:7U));
    assert(strstr(chassis_status_line,"HOME 6/6 OK"));
    if (a) {
      assert(!strcmp(trace,"RYBTPGTSRYBTPGTS"));
      assert(grip_count==12 && pan_ops==24 && near(g_mech.current.pan_deg,0));
    } else { assert(!servo_requests && !pose_ops && !grip_count); }
    printf("PASS | %s Z%u | %u legs %u turns | %u RAW %u RING2 | %u color queries incl. wrong first | grips %u | %s\n",
           a?"RUN":"VIS",z,leg,turns,raw_count,ring_count,queries,grip_count,trace);
  }
  for (int f=NO_COLOR;f<=SERVO_FAIL;f++) {
    Reset(2,1,(enum Fault)f);Run();
    unsigned expected_leg=4, expected_grips=0;
    switch (f) {
      case START_FAIL: expected_leg=0;break;
      case WRONG_STORE: expected_leg=8;expected_grips=5;break;
      case WRONG_REGRAB: case K3_ROUGH: expected_leg=6;expected_grips=4;break;
      case ONE_RING: case LOST_LINE: case BAD_ANGLE: case NO_RED: case NO_RING:
        expected_leg=6;expected_grips=3;break;
      case K4_GRIP: expected_grips=1;break;
      default: break;
    }
    if (leg!=expected_leg || grip_count!=expected_grips) {
      fprintf(stderr,"Fault %d: leg %u grips %u status=%s arm=%s\n",f,leg,grip_count,chassis_status_line,mech_status_line);
    }
    assert(leg==expected_leg && grip_count==expected_grips && !strstr(chassis_status_line,"HOME 6/6"));
    assert(!mech_busy && !servo_busy);
    if (f!=START_FAIL) { assert(stop_count && !g_mech.homed); }
    if (f!=IDLE_FAIL) assert(!mode_active);
  }
  printf("PASS | %d injected route faults: color, lost/stale frame, no refined center, line, IMU, UART, motion, K3/K4, arm\n",SERVO_FAIL);
  return 0;
}
