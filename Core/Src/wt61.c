#include "wt61.h"
#include <string.h>

uint8_t WT61_Feed(WT61_Parser_t *parser, uint8_t byte)
{
  uint8_t sum = 0U;
  uint8_t index;
  uint8_t group;
  uint8_t bit;

  if ((parser->length == 0U) && (byte != 0x55U)) { return 0U; }
  parser->frame[parser->length++] = byte;
  if (parser->length < sizeof(parser->frame)) { return 0U; }
  for (index = 0U; index < 10U; index++) { sum += parser->frame[index]; }
  if (sum != parser->frame[10])
  {
    /* Retain a possible header inside a corrupt/truncated frame. */
    for (index = 1U; index < 11U; index++)
    {
      if (parser->frame[index] == 0x55U) { break; }
    }
    parser->length = (uint8_t)(11U - index);
    (void)memmove(parser->frame, &parser->frame[index], parser->length);
    return 0U;
  }
  parser->length = 0U;
  if ((parser->frame[1] < 0x51U) || (parser->frame[1] > 0x53U))
  {
    return 0U;
  }
  group = (uint8_t)(parser->frame[1] - 0x51U);
  for (index = 0U; index < 3U; index++)
  {
    uint16_t value = (uint16_t)parser->frame[2U + index * 2U] |
                     ((uint16_t)parser->frame[3U + index * 2U] << 8);
    parser->sample.raw[group][index] = (int16_t)((value & 0x8000U) ?
                                                (int32_t)value - 65536 : value);
  }
  bit = (uint8_t)(1U << group);
  parser->sample.valid |= bit;
  return bit;
}
