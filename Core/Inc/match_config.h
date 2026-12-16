#ifndef MATCH_CONFIG_H
#define MATCH_CONFIG_H

/* All travels are measured DOWN from the homed M6 top (90 mm).
 * 0 = not taught. Never substitute the turntable travel for another surface.
 * The four CAL HEIGHT measurements override these defaults in RAM only. */
#define MATCH_RAW_PICK_MM             78.43f
#define MATCH_TRAY_PICK_MM             0.0f
#define MATCH_ROUGH_PLACE_MM           0.0f
#define MATCH_ROUGH_PICK_MM            0.0f
#define MATCH_STORE_PLACE_MM           0.0f
#define MATCH_TRAY_PAN_DEG            45.0f
#define MATCH_PROCESS_WAIT_MS       1000U

/* Only the linked routes use these commissioning limits. Integrated commanded
 * speed is a travel budget, not an encoder or physical clearance measurement. */
#define MATCH_ADJUST_PATH_M            0.030f
#define MATCH_ADJUST_YAW_DEG           6.0f
#define MATCH_ADJUST_MAX_MPS           0.025f
#define MATCH_ARM_SETTLE_MS          250U
#define MATCH_COLOR_TIMEOUT_MS     30000U

#endif
