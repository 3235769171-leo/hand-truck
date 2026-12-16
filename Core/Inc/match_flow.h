#ifndef MATCH_FLOW_H
#define MATCH_FLOW_H

#include "match_config.h"
#include <stdint.h>

typedef enum
{
  MATCH_TRAY_PICK = 0,
  MATCH_ROUGH_PLACE,
  MATCH_ROUGH_PICK,
  MATCH_STORE_PLACE,
  MATCH_HEIGHT_COUNT
} MatchHeight_t;

typedef enum { MATCH_RAW, MATCH_ROUGH, MATCH_STORE } MatchStation_t;

typedef struct
{
  float travel_mm[MATCH_HEIGHT_COUNT];
} MatchCalibration_t;

#define MATCH_CAL_DEFAULTS {{MATCH_TRAY_PICK_MM, MATCH_ROUGH_PLACE_MM, \
                             MATCH_ROUGH_PICK_MM, MATCH_STORE_PLACE_MM}}

typedef struct
{
  const MatchCalibration_t *cal;
  uint8_t use_arm;
  uint8_t completed;
  uint8_t transfer_color;
  uint8_t returned_home;
} MatchRun_t;

/* Calls are synchronous. A failure ends the route, never retries an arm step.
 * wait_color(0, ...) accepts only a member of the red/yellow/blue batch. */
typedef struct
{
  uint8_t (*align)(MatchStation_t station, float yaw_deg, uint8_t use_arm);
  uint8_t (*wait_color)(uint8_t wanted, uint8_t *received);
  uint8_t (*pose)(float pan_deg, float down_mm);
  uint8_t (*claw)(uint8_t close);
  uint8_t (*pause)(uint32_t ms);
  void (*status)(const char *text);
} MatchOps_t;

const char *Match_HeightName(MatchHeight_t height);
uint8_t Match_ValidTravel(float down_mm);
uint8_t Match_ValidHeight(MatchHeight_t which, float down_mm);
uint8_t Match_Begin(MatchRun_t *run, const MatchCalibration_t *cal,
                    uint8_t use_arm, const MatchOps_t *ops);
uint8_t Match_Visit(MatchRun_t *run, MatchStation_t station,
                    float yaw_deg, const MatchOps_t *ops);
uint8_t Match_Done(const MatchRun_t *run);

#endif
