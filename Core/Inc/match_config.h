#ifndef MATCH_CONFIG_H
#define MATCH_CONFIG_H

/* All travels are measured DOWN from the homed M6 top (90 mm).
 * All four station heights may exceed 85 mm and can still be overridden in RAM
 * via menus 14-17 (hold K2 to lower, release to stop, K1 to save & return). */
#define MATCH_RAW_PICK_MM             78.43f
#define MATCH_TRAY_PICK_MM            78.43f
#define MATCH_ROUGH_PLACE_MM         180.40f
#define MATCH_ROUGH_PICK_MM          180.40f
#define MATCH_STORE_PLACE_MM         180.40f
#define MATCH_TRAY_PAN_DEG            45.0f
#define MATCH_PROCESS_WAIT_MS       1000U

/* Linked-route visual alignment safety bounds. Integrated commanded speed is a
 * travel budget, widened from the 30 mm bench cap for full-map station drift. */
#define MATCH_ADJUST_PATH_M            0.350f
#define MATCH_ADJUST_YAW_DEG          25.0f
#define MATCH_ADJUST_MAX_MPS           0.055f
#define MATCH_ARM_SETTLE_MS          250U
#define MATCH_COLOR_TIMEOUT_MS     30000U

#endif
