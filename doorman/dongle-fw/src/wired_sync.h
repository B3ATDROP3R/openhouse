/* SW3 phase monitor. All times are 1 MHz TIMER3 ticks, modulo 2^32.
   A capture register holds only the newest edge. Never interpret a missed
   edge as a request to lengthen the RF schedule. */
#pragma once
#include <stdint.h>

enum { WS_OFF, WS_MONITOR, WS_DRIVE, WS_TRACK, WS_FULL, WS_RF1, WS_HYBRID };
typedef struct {
  uint32_t last, interval, samples, rejected, trims;
  int32_t error;
  uint8_t have, good;
} wire_state;

static inline int wire_allowed(unsigned id, unsigned mode)
{
  if (mode == WS_OFF) return 1;
  if (mode == WS_FULL || mode == WS_RF1 || mode == WS_HYBRID) return id == 1 || id == 3 || id == 4;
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

/* A known offset lets even a late planning pass arm the compare. It is
   shorter than the first poll, and the leader services every JOIN tail. */
#define WS_DELAY_US 240u

static inline int wire_source_ok(unsigned id, uint32_t own, uint32_t leader)
{
  return leader && ((id == 1) == (own == leader));
}

/* The last edge is normally from the preceding cycle. The period just
   completed can differ from the one the leader announced for this cycle.
   Project using that old period, never the possibly doubled capture delta. */
static inline int32_t wire_phase(uint32_t start, uint32_t edge, uint32_t previous, uint32_t period)
{
  int32_t p = (int32_t)period;
  int32_t m = (int32_t)(start - (edge - WS_DELAY_US + previous)) % p;
  if (m < -p / 2) m += p;
  if (m >= p / 2) m -= p;
  return m;
}

#define WS_SAVE 0xa5u
#define WS_MAGIC 0x33575348u
#define WS_FAIL_MS 1200u
static inline int wire_group_ok(unsigned id, uint32_t own, uint32_t master, uint32_t backup)
{
  return wire_allowed(id, WS_HYBRID) && master && backup && master != backup &&
         wire_source_ok(id, own, master) && ((id == 3) == (own == backup));
}

static inline int wire_agrees(int32_t phase, int32_t rf, uint32_t period)
{
  int32_t d = (phase - rf) % (int32_t)period;
  if (d < 0) d = -d;
  return d <= 48 || (uint32_t)d + 48 >= period;
}

/* Hybrid only. A 1 MHz capture can alternate between adjacent ticks.
   Keep the clock running unchanged inside the band. Outside it, move
   halfway back (round towards centre). Zero replays the old controller. */
#define WS_BAND_US 2u
static inline int32_t wire_hybrid_trim(int32_t error, unsigned band)
{
  if (!band) return error == 1 || error == -1 ? -error : -error / 2;
  if (error >= -(int32_t)band && error <= (int32_t)band) return 0;
  return (error < 0 ? 1 - error : -1 - error) / 2;
}
