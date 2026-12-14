#include "wt61.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void Frame(uint8_t *frame, uint8_t type, int16_t x, int16_t y, int16_t z)
{
  int16_t values[3] = {x, y, z};
  unsigned i;
  memset(frame, 0, 11);
  frame[0] = 0x55; frame[1] = type;
  for (i = 0; i < 3; i++)
  {
    frame[2+i*2] = (uint8_t)values[i];
    frame[3+i*2] = (uint8_t)((uint16_t)values[i] >> 8);
  }
  for (i = 0; i < 10; i++) { frame[10] += frame[i]; }
}

static uint8_t Feed(WT61_Parser_t *p, const uint8_t *bytes, unsigned length)
{
  uint8_t updated = 0;
  unsigned i;
  for (i = 0; i < length; i++) { updated |= WT61_Feed(p, bytes[i]); }
  return updated;
}

int main(void)
{
  WT61_Parser_t p = {0};
  uint8_t frame[11], corrupt[11], stream[33];
  unsigned group, cut;
  assert(WT61_Feed(&p, 0x80) == 0 && p.length == 0);
  for (group = 0; group < 3; group++)
  {
    Frame(frame, (uint8_t)(0x51+group), -32768, 32767, -1);
    assert(Feed(&p, frame, 10) == 0);
    assert(WT61_Feed(&p, frame[10]) == (1U << group));
    assert(p.sample.raw[group][0] == -32768);
    assert(p.sample.raw[group][1] == 32767);
    assert(p.sample.raw[group][2] == -1);
  }
  assert(p.sample.valid == 7);
  Frame(frame, 0x53, 16384, -16384, 0x5555);
  memcpy(corrupt, frame, 11); corrupt[10] ^= 0x80;
  assert(Feed(&p, corrupt, 11) == 0);
  assert(Feed(&p, frame, 11) == 4);
  assert(p.sample.raw[2][2] == 0x5555);
  /* Every truncation point must recover on following complete packets. */
  for (cut = 1; cut < 11; cut++)
  {
    memset(&p, 0, sizeof(p));
    Frame(frame, 0x51, 0, 0, 2048);
    memcpy(stream, frame, cut);
    memcpy(stream+cut, frame, 11);
    memcpy(stream+cut+11, frame, 11);
    assert(Feed(&p, stream, cut+22) == 1);
    assert(p.sample.raw[0][2] == 2048);
  }
  Frame(frame, 0x54, 1, 2, 3);
  assert(Feed(&p, frame, 11) == 0 && p.sample.valid == 1);
  puts("WT61: signed axes, split frames, checksums, embedded headers, all truncations and unknown types passed");
  return 0;
}
