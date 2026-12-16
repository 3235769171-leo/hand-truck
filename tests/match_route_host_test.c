/* Offline only. Sensor samples, wheels, buttons and arm actuators are fakes.
 * Never use the fixture's four synthetic distances for actual hardware. */
#include "chassis_control.h"
#include "motor_control.h"
#include "vision_uart.h"
#include "match_flow.h"
#include "mech_control.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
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
static unsigned pan_ops, pose_ops, cal, arm_test, returning, trace_n, grip_count, aborted;
static unsigned raw_line_mode;
static float correction;
static char trace[96];
static uint8_t held, tray_color, rough_color;
static const float taught[] = {78.43f, 180.40f, 180.40f, 180.40f};
static const unsigned stops[] = {4,6,8,10,12,14};
static const unsigned x[] = {2250,2100,2100,1200,1200,1200,1200,350,350,1200,1200,1200,1200,350,350,2100,2100,2250};
static const unsigned y[] = {0,0,1200,1200,380,2000,2050,2050,1200,1200,380,2000,2050,2050,1200,1200,0,0};

enum Fault {
  NORMAL, NO_COLOR, OLD_COLOR, BAD_COLOR, WRONG_FOREVER,
  K3_WAIT, K4_GRIP, K3_ROUGH, K4_RAW, K3_TURN, K4_COLOR, K3_AFTER_MOVE,
  SILENT, ONE_CENTER, ONE_RING, LOST_LINE, BAD_ANGLE, OUT_OF_IMAGE,
  NO_RING, DRIVE_AWAY, BRAKE_FAIL, RX_ERROR, IMU_FAIL, START_FAIL, MODE_FAIL,
  CONT_FAIL, COLOR_FAIL, IDLE_FAIL, ARM_FAIL, SERVO_FAIL, NO_RED, CAL_CANCEL, CAL_LIMIT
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
enum RouteCase { FIXED, DETOUR, CORRUPT, GAP, STALE, WRONG_ZONE, BAD_DOCK,
                 UNREACHABLE, INCOMPLETE, BAD_VIA, DROPPED_RX, WAIT_CANCEL, OVER_WIRE, EXTRA_VIA };
static enum RouteCase route_case;
static unsigned requests, via_visits;
static unsigned xx(unsigned i) {
  if (route_case && (i==7 || i==13)) return 1200;
  return x[i];
}
static int yy(unsigned i) {
  if (route_case && (i==7 || i==13)) return 1200;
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
static void MatAlign(unsigned px,unsigned py,float a) {
  uint8_t f[]={0xcc,7,px&255,px>>8,py&255,py>>8,0,0,0,0,0xdd};
  memcpy(f+6,&a,4);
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
static uint16_t check_crc(const uint8_t *p, unsigned n) {
  uint16_t crc=0xffff;
  for (unsigned i=0;i<n;i++) {
    crc^=(uint16_t)p[i]<<8;
    for (unsigned b=0;b<8;b++) crc=(crc&0x8000)?(crc<<1)^0x1021:crc<<1;
  }
  return crc;
}
static void Reply(const uint8_t *p) {
  static const uint8_t tags[]={0,0,1,0,2,0,3,0,4,0,5,0,6,0,7,0,0,8};
  assert(p[0]==0xaa && p[1]==0x31 && p[2]==zone && p[9]==0xbb && !leg && !turns);
  assert(check_crc(p+1,6)==(p[7]|p[8]<<8));
  ++requests;
  if (route_case==OVER_WIRE) {
    printf("WIRE ");
    for (unsigned i=0;i<10;i++) printf("%02x",p[i]);
    puts(""); fflush(stdout);
    for (unsigned i=0;i<17*17;i++) {
      unsigned byte;
      assert(scanf("%2x",&byte)==1);
      Vision_OnRxByte((uint8_t)byte);
    }
    return;
  }
  if (route_case==WAIT_CANCEL) return;
  for (unsigned i=1;i<=17;i++) {
    unsigned u=xx(i), v=2400-yy(i);
    uint8_t f[17]={0xcc,0x31,zone,p[3],p[4],p[5],p[6],17,i-1,tags[i],u,u>>8,v,v>>8,0,0,0xdd};
    if (route_case==EXTRA_VIA) {
      f[7]=18;
      if (i==3) {
        f[10]=1650&255; f[11]=1650>>8;
        uint16_t sum=check_crc(f+1,13);
        f[14]=sum; f[15]=sum>>8;
        Feed(f,sizeof f);
        f[10]=u; f[11]=u>>8;
      }
      if (i>=3) ++f[8];
    }
    if (route_case==BAD_VIA && i==13) { f[10]=0; f[11]=0; }
    if (route_case==DROPPED_RX && i==12) Vision_OnRxError();
    if (route_case==WRONG_ZONE) f[2]=3-zone;
    if (route_case==STALE) f[3]^=1;
    if (route_case==BAD_DOCK && i==14) f[10]++;
    if (route_case==UNREACHABLE) f[7]=0;
    if (route_case==INCOMPLETE && i==17) break;
    if (route_case==GAP && i==5) continue;
    uint16_t crc=check_crc(f+1,13);
    f[14]=crc;f[15]=crc>>8;
    if (route_case==CORRUPT && i==16) f[11]^=1;
    Feed(f,sizeof f);
    if (route_case==UNREACHABLE) break;
  }
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t ms) {
  if (n==10 && p[1]==0x31) { assert(route_case && u==&uart && ms==30); Reply(p); return HAL_OK; }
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
  assert(raw() && (!arm || near(g_mech.current.pan_deg,0)));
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
    assert(timeout==CHASSIS_SQR_PAUSE_MS || ((leg==2 || (route_case && (raw() || rough() || store()))) && timeout==MAP_STATION_PAUSE_MS));
    return 0;
  }
  ++frame;
  if (fault==K3_WAIT) { Abort(4); return 1; }
  if (fault==SILENT) return 0;
  if (fault==RX_ERROR && frame==2) { Vision_OnRxError(); return 0; }
  if (align_cmd==7) {
    if (raw_line_mode==1) {
      /* RAW CC 07 with non-999 border-line angle: RAW must ignore occluded line_yaw,
       * translate directly under WT61 IMU hold, and use MAT: IMU LEVEL end-trim without touching yaw_offset. */
      if (frame==1) MatAlign(680,390,2.5f);
      else MatAlign(640,360,2.2f);
    }
    else if (raw_line_mode==2) {
      /* RAW CC 07 with occluded line (999.0f) + Mecanum translation yaw skew -> MAT: IMU LEVEL end-trim. */
      if (frame==1) MatAlign(680,390,999.0f);
      else MatAlign(640,360,999.0f);
    }
    else if (fault==ONE_CENTER) {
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
  if (route_case==WAIT_CANCEL && requests && !aborted) Abort(4);
  if (cal>=1 && cal<=4 && jog_ready && jog_waiting) {
    if (jog_steps<2) {
      key_stop_at=13; KeyPress(2); key_stop_at=24;
      assert(jog_held && !jog_stop);
    } else if(fault==CAL_CANCEL) Abort(4);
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
  assert(raw() && slot<3);
  ready_color=++slot;
  Color(ready_color);
}
void Servo1_RequestHold(void) { servo_busy=0; }
uint8_t Servo1_LastMoveOK(void) { return fault!=SERVO_FAIL; }
uint8_t Servo1_IsBusy(void) { return (uint8_t)servo_busy; }
void Servo1_RequestLeft90(void) {
  assert(arm && !aborted && !servo_busy);
  servo_busy=1; servo_requests++;
  if (held) {
    if (arm_test) {
      if (near(g_mech.current.pan_deg,45)) {
        assert(near(g_mech.current.lift_mm,90));
        Mark('D');
      } else {
        assert(near(90-g_mech.current.lift_mm,taught[1]) || near(90-g_mech.current.lift_mm,taught[3]));
        Mark('P');
      }
    } else if (near(g_mech.current.pan_deg,45)) {
      assert(near(g_mech.current.lift_mm,90));
      assert(raw() || rough());
      tray_color=held;
    } else if (rough()) {
      assert(near(90-g_mech.current.lift_mm,taught[1]));
      rough_color=held; Mark('P');
    } else if (store()) {
      assert(near(90-g_mech.current.lift_mm,taught[3]));
      Mark('S');
    }
    held=0;
  }
  opening=1;
}
void Servo1_RequestRight12(void) {
  assert(arm && !aborted && !held && opening && (arm_test || !raw() || ready_color) && !mode_active);
  assert(!near(g_mech.current.lift_mm,90));
  if (arm_test) {
    if (near(g_mech.current.pan_deg,45)) {
      assert(near(90-g_mech.current.lift_mm,taught[0]));
      Mark('T');
    } else if (near(90-g_mech.current.lift_mm,MATCH_RAW_PICK_MM)) {
      Mark('R');
    } else {
      assert(near(90-g_mech.current.lift_mm,taught[2]));
      Mark('G');
    }
    held=1;
  } else if (raw()) {
    assert(near(90-g_mech.current.lift_mm,78.43f) && near(g_mech.current.pan_deg,0));
    assert(ready_color==slot);
    Mark(" RYB"[ready_color]);
    held=(uint8_t)ready_color; ready_color=0;
  } else if (near(g_mech.current.pan_deg,45)) {
    assert(near(90-g_mech.current.lift_mm,taught[0]) && tray_color);
    Mark('T');
    held=tray_color; tray_color=0;
  } else {
    assert(rough() && rough_color && near(90-g_mech.current.lift_mm,taught[2]));
    Mark('G');
    held=rough_color; rough_color=0;
  }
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
  assert(fabsf(c->current.pan_deg) < MECH_REAR_ZONE_ABS_DEG && near(c->current.ext_mm,0));
  assert(target >= 0.0f && target <= measured + 0.005f);
  if (target > 0.0f) {
    assert(near(target, taught[1]) || near(target, taught[2]) || near(target, taught[3]) || near(target, 96.5f));
  }
  c->current.lift_mm=90-target;
  return MECH_OK;
}
MechStatus_t Mech_JogLiftDown(MechController_t *c, const volatile uint8_t *stop, float *drop, MechDropReport_t report) {
  assert(!*stop && cal>=1 && cal<=4 && jog_ready && jog_held && !jog_waiting);
  assert(c->homed && c->config.lift_min_mm==5 && near(c->current.pan_deg, cal==1?45.0f:0.0f));
  ++jog_steps;
  *drop=jog_steps==1?32.0f:taught[cal-1]-32.0f;
  c->current.lift_mm-=*drop;
  report(90-c->current.lift_mm);
  KeyPress(0);
  assert(*stop && !jog_held);
  return jog_steps==2 && fault==CAL_LIMIT?MECH_ERR_DROP_LIMIT:MECH_OK;
}
MechStatus_t Mech_TeachLiftDrop(MechController_t *c,const volatile uint8_t *stop,float *drop) {
  (void)c; (void)stop; (void)drop;
  assert(0);
  return MECH_ERR_ABORTED;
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
static unsigned scan_u3_mask, scan_u2_mask;
static HAL_StatusTypeDef m4_fw_result = HAL_OK, m4_f6_result = HAL_OK;
static uint8_t m4_last_rx[8];
static uint8_t m4_last_rx_len;
static unsigned m4_fw_calls, m4_f6_calls;
HAL_StatusTypeDef Motor_UART_ProbeAddress(MotorId_t bus_motor, uint8_t address,
                                          uint8_t *status_flags, uint32_t timeout) {
  assert(address >= 1U && status_flags != NULL && (timeout == 20U || timeout == 40U));
  unsigned mask = (bus_motor == MOTOR_ID_1) ? scan_u3_mask : scan_u2_mask;
  if (address < 32U && ((mask & (1U << address)) != 0U)) {
    *status_flags = 0x03U;
    return HAL_OK;
  }
  return HAL_TIMEOUT;
}
HAL_StatusTypeDef Motor_UART_SetFirmwareType(MotorId_t motor, uint8_t store,
                                             uint8_t fw_type) {
  assert(motor == MOTOR_ID_5 && store == 1U && fw_type == 1U);
  m4_fw_calls++;
  return m4_fw_result;
}
HAL_StatusTypeDef Motor_UART_SetSpeed(MotorId_t motor, uint8_t direction,
                                      uint16_t speed_rpm, uint8_t acceleration,
                                      uint8_t sync) {
  assert(motor == MOTOR_ID_5 && direction == 0U && speed_rpm == 0U &&
         acceleration == 0U && sync == 0U);
  m4_f6_calls++;
  return m4_f6_result;
}
uint8_t Motor_UART_GetLastRx(uint8_t *buffer, uint8_t capacity,
                             HAL_StatusTypeDef *status) {
  uint8_t n = (m4_last_rx_len < capacity) ? m4_last_rx_len : capacity;
  if (buffer && n) memcpy(buffer, m4_last_rx, n);
  if (status) *status = m4_last_rx_len ? HAL_OK : HAL_TIMEOUT;
  return m4_last_rx_len;
}
ChassisStatus_t Chassis_CaptureHeadingZero(ChassisController_t *c) {
  assert(!cal && !arm_test && !c->abort_requested); c->heading_zero_valid=1;c->last_yaw_rel_deg=0;return CHASSIS_OK;
}
ChassisStatus_t Chassis_UpdateImu(ChassisController_t *c) {
  (void)c;return fault==IMU_FAIL?CHASSIS_ERR_IMU_TIMEOUT:CHASSIS_OK;
}
ChassisStatus_t Chassis_EnableDrive(ChassisController_t *c) { assert(c->heading_zero_valid);return CHASSIS_OK; }
float Chassis_ComputeYawRateCmd(const ChassisControlParams_t *p,float target,float cur,float gz,
                                float dt,float *s,uint8_t turn) {
  (void)p;(void)gz;(void)dt;(void)s;(void)turn;
  assert(raw());
  if (!raw_line_mode) assert(near(wrap(target-cur),0));
  return 0;
}
ChassisStatus_t Chassis_SendTwist(ChassisController_t *c,const ChassisTwist_t *t,uint8_t accel) {
  assert(!aborted && continuous && !held);
  assert(hypotf(t->vx_mps,t->vy_mps)<=MATCH_ADJUST_MAX_MPS+0.0001f);
  if (t->wz_radps!=0) {
    assert((align_cmd==3 || (align_cmd==7 && raw_line_mode)) && !t->vx_mps && !t->vy_mps && t->wz_radps<0);
    c->last_yaw_rel_deg=wrap(c->last_yaw_rel_deg-0.75f);
    if (!(align_cmd==7 && raw_line_mode)) correction-=0.75f;
  } else if (t->vx_mps!=0 || t->vy_mps!=0) {
    assert(t->vx_mps>0 && t->vy_mps<0);
    if (align_cmd==7 && raw_line_mode && frame==1) { c->last_yaw_rel_deg=wrap(c->last_yaw_rel_deg+1.50f); }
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
  if (route_case==EXTRA_VIA && leg==2) {
    assert(near(0,dx) && near(zone==1?-.45f:.45f,dy));
    if (++via_visits==1) return CHASSIS_OK;
    assert(via_visits==2);
  } else {
    assert((int)xx(leg)+(int)lroundf(1000*(dx*sinf(r)+dy*cosf(r)))==(int)xx(leg+1));
  }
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
  assert(!chassis_busy && !chassis_stop_requested && !jog_ready);
}
static void Reset(unsigned z, unsigned use_arm, enum Fault how) {
  zone=z;arm=use_arm;fault=how;
  leg=turns=count=raw_count=ring_count=queries=slot=req=frame=align_cmd=continuous=0;
  mode_active=ready_color=stop_count=emergency_count=opening=servo_busy=servo_requests=0;
  pan_ops=pose_ops=cal=arm_test=returning=trace_n=grip_count=aborted=0;
  raw_line_mode=0;
  trace[0]=0; correction=0; held=tray_color=rough_color=0;
  now_ms=UINT32_MAX-5800U;
  memset(&g_chassis,0,sizeof(g_chassis));
  memset(&g_mech,0,sizeof(g_mech));
  g_mech.homed=(uint8_t)arm;g_mech.lidar_retracted=1;
  g_mech.config.lift_min_mm=5;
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
  (void)returning;
  assert(CHASSIS_PRESET_COUNT==26);
  if (getenv("ROS_LINK_TEST")) {
    Reset(1,1,NORMAL);route_case=OVER_WIRE;chassis_preset_index=24;Run();
    assert(requests==1 && leg==17 && count==6 && grip_count==12 && strstr(chassis_status_line,"HOME 6/6 OK"));
    puts("PASS | PTY -> USART1 -> K3 full match, both 2-5-4, 6 visits, 12 grips and HOME");
    return 0;
  }
  for (unsigned mode=0;mode<3;mode++) for (unsigned z=1;z<=2;z++) {
    Reset(z,mode==2,NORMAL);requests=0;route_case=DETOUR;
    chassis_preset_index=20+mode*2+z-1;Run();
    assert(requests==1 && leg==17 && count==(mode?6U:0U) && grip_count==(arm?12U:0U));
    assert(strstr(chassis_status_line,"HOME") && !held && !mode_active);
  }
  for (unsigned z=1;z<=2;z++) {
    Reset(z,1,NORMAL);requests=via_visits=0;route_case=EXTRA_VIA;
    chassis_preset_index=24+z-1;Run();
    assert(requests==1 && via_visits==2 && leg==17 && count==6 && grip_count==12);
    assert(strstr(chassis_status_line,"HOME 6/6 OK"));
  }
  for (unsigned failure=CORRUPT;failure<=WAIT_CANCEL;failure++) {
    Reset(1,1,NORMAL);requests=0;route_case=(enum RouteCase)failure;
    chassis_preset_index=24;Run();
    assert(requests==1 && !leg && !turns && !count && !servo_requests && !trace_n);
    assert(failure==WAIT_CANCEL?aborted:(strstr(chassis_status_line,"ROS:")!=NULL));
  }
  route_case=FIXED;
  puts("PASS | ROS Z1+Z2 MAP/VIS/RUN, CRC, missing, stale, zone, dock, blocked, timeout, cancel");
  /* Verify compile-time hardcoded defaults directly before any Reset(). */
  assert(near(match_cal.travel_mm[MATCH_TRAY_PICK], 78.43f));
  assert(near(match_cal.travel_mm[MATCH_ROUGH_PLACE], 180.40f));
  assert(near(match_cal.travel_mm[MATCH_ROUGH_PICK], 180.40f));
  assert(near(match_cal.travel_mm[MATCH_STORE_PLACE], 180.40f));
  assert(!Match_ValidTravel(87) && Match_ValidHeight(MATCH_ROUGH_PICK, 180.40f));
  assert(Match_ValidHeight(MATCH_TRAY_PICK, 180.40f) && Match_ValidHeight(MATCH_ROUGH_PLACE, 180.40f));
  assert(Match_ValidHeight(MATCH_STORE_PLACE, 180.40f));
  for (unsigned i=0;i<4;i++) {
    Reset(1,1,NORMAL);
    match_cal.travel_mm[i]=0;
    Run();assert(!leg && !trace_n && !queries && !servo_requests && strstr(chassis_status_line,"CAL:"));
    Reset(1,1,NORMAL);
    match_cal.travel_mm[i]=i==0?NAN:i==1?INFINITY:i==2?-1.0f:0.0f;
    Run();assert(!leg && !servo_requests && strstr(chassis_status_line,"CAL:"));
  }
  /* Verify tray pick (CAL 14) also works > 85 mm via Mech_RoughVertical at +45 deg. */
  Reset(1,1,NORMAL);
  match_cal.travel_mm[MATCH_TRAY_PICK]=96.5f;
  assert(MatchPose(45.0f, 0.0f) && MatchPose(45.0f, 96.5f) && near(90.0f-g_mech.current.lift_mm, 96.5f));
  assert(MatchPose(45.0f, 0.0f) && near(g_mech.current.lift_mm, 90.0f) && MatchPose(0.0f, 0.0f));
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
      assert(jog_steps==2 && !jog_ready && near(g_mech.config.lift_min_mm,5));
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
  /* Verify 19/26 SCAN MOTOR ID probes U3 and U2 without IMU or arm home. */
  Reset(1,0,NORMAL);
  arm_test=1;
  scan_u3_mask = (1U<<1)|(1U<<2)|(1U<<3)|(1U<<5);
  scan_u2_mask = (1U<<2);
  chassis_preset_index=18;
  Run();
  assert(!strcmp(chassis_status_line, "U3: 1 2 3 5"));
  assert(!strcmp(mech_status_line, "U2: ID=2 F=03"));
  puts("PASS | 19/26 SCAN MOTOR ID probes USART3 (1..32) and USART2 (1..16) and displays on OLED");

  /* Verify 20/26 M5 -> EMM FW sends 0xD5 switch and verifies 0-RPM 0xF6 (and reports errors). */
  Reset(1,0,NORMAL);
  arm_test=1;
  scan_u2_mask = (1U<<1);
  m4_fw_calls=m4_f6_calls=0; m4_fw_result=HAL_OK; m4_f6_result=HAL_OK;
  chassis_preset_index=19;
  Run();
  assert(m4_fw_calls==1 && m4_f6_calls==1);
  assert(!strcmp(chassis_status_line, "M5->EMM OK! F6:OK"));
  assert(!strcmp(mech_status_line, "M5 F=03 REBOOT CAR"));
  Reset(1,0,NORMAL);
  arm_test=1;
  m4_fw_calls=m4_f6_calls=0; m4_fw_result=HAL_ERROR;
  m4_last_rx[0]=0x01; m4_last_rx[1]=0x00; m4_last_rx[2]=0xEE; m4_last_rx[3]=0x6B; m4_last_rx_len=4;
  chassis_preset_index=19;
  Run();
  assert(m4_fw_calls==1 && m4_f6_calls==0);
  assert(!strcmp(chassis_status_line, "M5 D5 ERR (NO EMM)"));
  assert(!strcmp(mech_status_line, "D5 RX:01 00 EE 6B"));
  puts("PASS | 20/26 M5 -> EMM FW switches M5 to Emm, probes 0-RPM 0xF6, and displays raw RX on error");

  /* Verify 18/18 TEST PICK/PUT runs standalone (no IMU, no chassis, no vision). */
  Reset(1,1,NORMAL);
  arm_test=1;
  chassis_preset_index=17;
  Run();
  assert(!leg && !turns && !queries && !count && !held);
  assert(!strcmp(trace,"RDTPGDTP") && grip_count==4 && pan_ops==8);
  assert(near(g_mech.current.pan_deg,0) && near(g_mech.current.lift_mm,90));
  assert(!strcmp(chassis_status_line,"TEST PICK/PUT OK"));
  puts("PASS | 18/18 TEST PICK/PUT standalone arm cycle: RAW(78.43)->TRAY->ROUGH(180.40)->GET(180.40)->TRAY->STORE(180.40)");
  puts("PASS | 4 independent CAL slots, return-to-top, cancel, limits, invalid travel, missing home, lidar flag");
  for (unsigned a=0;a<=1;a++) for (unsigned z=1;z<=2;z++) {
    Reset(z,a,NORMAL);Run();
    assert(leg==17 && count==6 && turns==(z==1?8U:9U) && !mode_active && !held);
    assert(near(heading(),z==1?0:180) && near(correction,-3.0f));
    assert(raw_count==2 && ring_count==4 && queries==7U);
    assert(strstr(chassis_status_line,"HOME 6/6 OK"));
    if (a) {
      assert(!strcmp(trace,"RYBTPGTSRYBTPGTS"));
      assert(grip_count==12 && pan_ops==24 && near(g_mech.current.pan_deg,0));
    } else { assert(!servo_requests && !pose_ops && !grip_count); }
    printf("PASS | %s Z%u | %u legs %u turns | %u RAW %u RING2 | %u color queries incl. wrong first | grips %u | %s\n",
           a?"RUN":"VIS",z,leg,turns,raw_count,ring_count,queries,grip_count,trace);
  }
  /* Verify YOLO coarse ring_2 center (without OpenCV red circle) completes full route after 10 settled frames. */
  Reset(1,1,NO_RED);Run();
  assert(leg==17 && count==6 && grip_count==12 && !strcmp(trace,"RYBTPGTSRYBTPGTS"));
  assert(strstr(chassis_status_line,"HOME 6/6 OK"));
  puts("PASS | YOLO coarse ring_2 center (no OpenCV red circle) settles after 10 frames and completes full match");

  /* Verify RAW CC 07 ignores occluded border-line yaw even when non-999, uses IMU end-trim, and never corrupts yaw_offset. */
  for (unsigned z=1;z<=2;z++) {
    Reset(z,1,NORMAL);
    raw_line_mode=1;
    Run();
    assert(leg==17 && count==6 && turns==(z==1?8U:9U) && grip_count==12 && !mode_active && !held);
    assert(near(heading(),z==1?0:180) && near(correction,-3.0f));
    assert(strstr(chassis_status_line,"HOME 6/6 OK"));
  }
  puts("PASS | RAW CC 07 ignores non-999 border-line yaw and completes with IMU end-trim + clean yaw_offset");

  /* Verify RAW IMU fallback end-trim corrects Mecanum translation skew when border line is occluded (999.0f). */
  Reset(1,1,NORMAL);
  raw_line_mode=2;
  Run();
  assert(leg==17 && count==6 && grip_count==12 && near(heading(),0) && near(correction,-3.0f));
  assert(strstr(chassis_status_line,"HOME 6/6 OK"));
  puts("PASS | RAW IMU fallback end-trim corrects Mecanum translation skew without corrupting yaw_offset");

  for (int f=NO_COLOR;f<=SERVO_FAIL;f++) {
    Reset(2,1,(enum Fault)f);Run();
    unsigned expected_leg=4, expected_grips=0;
    switch (f) {
      case START_FAIL: expected_leg=0;break;
      case K3_ROUGH: expected_leg=6;expected_grips=4;break;
      case ONE_RING: case LOST_LINE: case BAD_ANGLE: case NO_RING:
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
