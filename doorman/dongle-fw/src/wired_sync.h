/* SW3 phase monitor. All times are 1 MHz TIMER3 ticks, modulo 2^32.
   A capture register holds only the newest edge. Never interpret a missed
   edge as a request to lengthen the RF schedule. */
#pragma once
#include <stdint.h>

enum { WS_OFF, WS_MONITOR, WS_DRIVE, WS_TRACK };
typedef struct {
  uint32_t last, interval, samples, rejected, trims;
  int32_t error;
  uint8_t have, good;
} wire_state;

static inline int wire_allowed(unsigned id, unsigned mode)
{
  if (mode == WS_OFF) return 1;
  if (mode == WS_DRIVE) return id == 1;
  return (mode == WS_MONITOR || mode == WS_TRACK) && (id == 3 || id == 4);
}

static inline void wire_expire(wire_state *s, uint32_t now, uint32_t period)
{
  if (s->have && now - s->last > 3 * period) {
    s->have = s->good = 0;
    s->interval = 0;
    s->error = 0;
  }
}

/* Compare the planned next boundary (including any beacon adjustment)
   with the nearest grid point. Only trim an already compatible RF grid. */
static inline int32_t wire_sample(wire_state *s, uint32_t edge, uint32_t next,
                                  uint32_t period, int track)
{
  s->samples++;
  uint32_t dt = edge - s->last;
  s->last = edge;
  if (!s->have) { s->have = 1; return 0; }
  s->interval = dt;
  int32_t p = (int32_t)period;
  int32_t error = (int32_t)(next - edge) % p;
  if (error > p / 2) error -= p;
  if (error < -p / 2) error += p;
  s->error = error;
  if (dt < period - 8 || dt > period + 8 || error < -64 || error > 64) {
    s->good = 0;
    s->rejected++;
    return 0;
  }
  if (s->good < 3) s->good++;
  if (!track || s->good < 3) return 0;
  return error > 8 ? -4 : error < -8 ? 4 : -error / 2;
}
