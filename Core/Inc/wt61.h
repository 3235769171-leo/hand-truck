#ifndef WT61_H
#define WT61_H

#include <stdint.h>

/* Groups: 0 = acceleration (16g), 1 = angular rate (2000 deg/s),
 * 2 = Roll/Pitch/Yaw (180 deg). All raw values are signed / 32768. */
typedef struct
{
  int16_t raw[3][3];
  uint32_t updated_ms[3];
  uint8_t valid;
} WT61_Sample_t;

typedef struct
{
  uint8_t frame[11];
  uint8_t length;
  WT61_Sample_t sample;
} WT61_Parser_t;

/* Returns the updated group's bit, or zero for incomplete/invalid frames. */
uint8_t WT61_Feed(WT61_Parser_t *parser, uint8_t byte);
void WT61_GetSample(WT61_Sample_t *sample);

#endif
