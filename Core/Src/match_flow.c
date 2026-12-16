/* Competition sequence only. The original map owns all inter-station motion.
 * No color order, distances or headings come from the QR board in this mode. */
#include "match_flow.h"
#include "mech_control.h"
#include "vision_uart.h"
#include <math.h>
#include <stddef.h>

static const uint8_t order[] = {
  VISION_COLOR_RED, VISION_COLOR_YELLOW, VISION_COLOR_BLUE
};

const char *Match_HeightName(MatchHeight_t height)
{
  static const char *const names[MATCH_HEIGHT_COUNT] = {
    "TRAY GET", "ROUGH PUT", "ROUGH GET", "STORE PUT"
  };
  return ((unsigned int)height < MATCH_HEIGHT_COUNT) ? names[height] : "INVALID";
}

uint8_t Match_ValidTravel(float mm)
{
  return (isfinite(mm) && mm > 0.0f &&
          mm <= (MECH_LIFT_MAX_MM - MECH_LIFT_MIN_MM)) ? 1U : 0U;
}

uint8_t Match_ValidHeight(MatchHeight_t which, float mm)
{
  if ((unsigned int)which >= MATCH_HEIGHT_COUNT) { return 0U; }
  return (isfinite(mm) && mm > 0.0f && mm <= 4294967295.0f * MECH_DEFAULT_LIFT_MM_PER_REV / 65536.0f) ? 1U : 0U;
}

uint8_t Match_Begin(MatchRun_t *run, const MatchCalibration_t *cal,
                    uint8_t use_arm, const MatchOps_t *ops)
{
  unsigned int i;
  if (run == NULL || cal == NULL || ops == NULL) { return 0U; }
  run->cal = NULL;
  run->use_arm = use_arm;
  run->completed = 0U;
  run->returned_home = 0U;
  run->transfer_color = VISION_COLOR_EMPTY;
  if (use_arm)
  {
    if (!Match_ValidTravel(MATCH_RAW_PICK_MM) ||
        !isfinite(MATCH_TRAY_PAN_DEG) || MATCH_TRAY_PAN_DEG <= 0.0f ||
        MATCH_TRAY_PAN_DEG > MECH_PAN_MAX_DEG ||
        MATCH_TRAY_PAN_DEG >= MECH_REAR_ZONE_ABS_DEG)
    {
      ops->status("CHECK RAW/TRAY");
      return 0U;
    }
    for (i = 0U; i < MATCH_HEIGHT_COUNT; ++i)
    {
      if (!Match_ValidHeight((MatchHeight_t)i, cal->travel_mm[i]))
      {
        static const char *const errors[MATCH_HEIGHT_COUNT] = {
          "CAL: TRAY GET", "CAL: ROUGH PUT", "CAL: ROUGH GET", "CAL: STORE PUT"
        };
        ops->status(errors[i]);
        return 0U;
      }
    }
  }
  run->cal = cal;
  return 1U;
}

/* Start at the requested pan with lift at TOP. A grab ends high and closed,
 * a placement ends high and open. Never pan while the lift is down. */
static uint8_t VerticalAt(const MatchOps_t *ops, float pan, float mm, uint8_t grab, uint8_t allow_deep)
{
  if (!(allow_deep ? Match_ValidHeight(MATCH_ROUGH_PICK, mm) : Match_ValidTravel(mm))) { ops->status("ARM: BAD DROP"); return 0U; }
  if (!ops->pose(pan, mm) || !ops->claw(grab)) { return 0U; }
  return ops->pose(pan, 0.0f);
}

static uint8_t Vertical(const MatchOps_t *ops, float pan, float mm, uint8_t grab)
{
  return VerticalAt(ops, pan, mm, grab, 0U);
}

static uint8_t ToTray(const MatchOps_t *ops)
{
  /* Same high release as the original FULL FLOW. No tray indexing motor. */
  if (!ops->pose(MATCH_TRAY_PAN_DEG, 0.0f) || !ops->claw(0U)) { return 0U; }
  return ops->pose(0.0f, 0.0f);
}

static uint8_t Raw(MatchRun_t *run, const MatchOps_t *ops)
{
  unsigned int i;
  for (i = 0U; i < sizeof(order) / sizeof(order[0]); ++i)
  {
    uint8_t color = VISION_COLOR_EMPTY;
    if (!ops->wait_color(order[i], &color) || color != order[i]) { return 0U; }
    if (run->use_arm)
    {
      if (!Vertical(ops, 0.0f, MATCH_RAW_PICK_MM, 1U) || !ToTray(ops)) { return 0U; }
    }
  }
  return 1U;
}

static uint8_t PlaceOne(MatchRun_t *run, MatchStation_t station, const MatchOps_t *ops)
{
  const float *mm = run->cal->travel_mm;
  const uint8_t rough = (station == MATCH_ROUGH) ? 1U : 0U;
  if (!rough && (run->transfer_color < VISION_COLOR_RED ||
                 run->transfer_color > VISION_COLOR_BLUE))
  {
    ops->status("STORE: NO TRANSFER");
    return 0U;
  }

  /* Direct pick from fixed +45 deg car tray, then place at 0 deg over ring_2. */
  if (!ops->pose(MATCH_TRAY_PAN_DEG, 0.0f) ||
      !VerticalAt(ops, MATCH_TRAY_PAN_DEG, mm[MATCH_TRAY_PICK], 1U, 1U) ||
      !ops->pose(0.0f, 0.0f) ||
      !VerticalAt(ops, 0.0f, mm[rough ? MATCH_ROUGH_PLACE : MATCH_STORE_PLACE], 0U, 1U))
  {
    return 0U;
  }
  if (!rough)
  {
    run->transfer_color = VISION_COLOR_EMPTY;
    return 1U;
  }

  /* Dwell over ring_2 at ROUGH, then pick back up and return to +45 deg tray. */
  ops->status("ROUGH: PROCESS");
  if (!ops->pause(MATCH_PROCESS_WAIT_MS) ||
      !VerticalAt(ops, 0.0f, mm[MATCH_ROUGH_PICK], 1U, 1U) ||
      !ToTray(ops))
  {
    return 0U;
  }
  run->transfer_color = VISION_COLOR_RED;
  return 1U;
}

uint8_t Match_Visit(MatchRun_t *run, MatchStation_t station,
                    float yaw_deg, const MatchOps_t *ops)
{
  static const MatchStation_t route[] = {
    MATCH_RAW, MATCH_ROUGH, MATCH_STORE, MATCH_RAW, MATCH_ROUGH, MATCH_STORE
  };
  if (run == NULL || run->cal == NULL || ops == NULL) { return 0U; }
  if (run->completed >= sizeof(route) / sizeof(route[0]) ||
      route[run->completed] != station || !isfinite(yaw_deg))
  {
    ops->status("MATCH: SEQUENCE");
    run->cal = NULL;
    return 0U;
  }
  if (!ops->align(station, yaw_deg, run->use_arm) ||
      !ops->pause(MATCH_ARM_SETTLE_MS) ||
      (station == MATCH_RAW ? !Raw(run, ops) :
       (run->use_arm && !PlaceOne(run, station, ops))))
  {
    /* No resumption after a partially executed transfer. */
    run->cal = NULL;
    return 0U;
  }
  run->completed++;
  return 1U;
}

uint8_t Match_Done(const MatchRun_t *run)
{
  return (run != NULL && run->cal != NULL && run->completed == 6U &&
          run->transfer_color == VISION_COLOR_EMPTY) ? 1U : 0U;
}
