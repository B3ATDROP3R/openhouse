#include <assert.h>
#include "../dongle-fw/src/wired_sync.h"

int main(void)
{
  for (unsigned i = 0; i < 8; ++i) {
    assert(wire_allowed(i, WS_OFF));
    assert(wire_allowed(i, WS_DRIVE) == (i == 1));
    assert(wire_allowed(i, WS_MONITOR) == (i == 3 || i == 4));
    assert(wire_allowed(i, WS_TRACK) == (i == 3 || i == 4));
    assert(wire_allowed(i, WS_FULL) == (i == 1 || i == 3 || i == 4));
    assert(wire_allowed(i, WS_RF1) == wire_allowed(i, WS_FULL));
    assert(wire_allowed(i, WS_HYBRID) == wire_allowed(i, WS_FULL));
    assert(!wire_allowed(i, 7));
  }
  assert(wire_source_ok(1, 42, 42) && wire_source_ok(3, 1, 42));
  assert(!wire_source_ok(1, 1, 42) && !wire_source_ok(4, 42, 42));
  assert(!wire_source_ok(3, 42, 0));
  for (int e = -900; e <= 900; ++e) {
    uint32_t edge = 0u - 500u + WS_DELAY_US;
    assert(wire_phase(1500u + e, edge, 2000, 1900) == e);
    assert(wire_phase(3500u + e, edge, 2000, 2000) == e);
  }
  assert(wire_group_ok(1, 17, 17, 3));
  assert(wire_group_ok(3, 3, 17, 3));
  assert(wire_group_ok(4, 4, 17, 3));
  assert(!wire_group_ok(4, 3, 17, 3));
  assert(!wire_group_ok(3, 3, 3, 3));
  assert(!wire_group_ok(2, 2, 17, 3));
  assert(!wire_group_ok(1, 17, 17, 0));
  assert(wire_agrees(-5, 1992, 2000));
  assert(wire_agrees(8, -40, 2000));
  assert(!wire_agrees(8, -41, 2000));
  for (int e = -64; e <= 64; ++e) {
    assert(wire_hybrid_trim(e, 0) == ((e == -1 || e == 1) ? -e : -e / 2));
    int c = wire_hybrid_trim(e, WS_BAND_US);
    assert(!c == (e >= -2 && e <= 2));
    assert(c == -wire_hybrid_trim(-e, WS_BAND_US));
    assert(!c || (e*c < 0 && (e+c)*(e+c) < e*e));
  }
  for (int sign = -1; sign <= 1; sign += 2) {
    int phase = sign * 64, changes = 0;
    for (int i = 0; i < 20000; ++i) {
      int c = wire_hybrid_trim(phase + (i & 1), WS_BAND_US);
      phase += c;
      if (c) changes++;
      if (i % 100 == 0) phase += sign;
      if (i > 10) assert(phase >= -4 && phase <= 4);
    }
    assert(changes < 120);
  }
  wire_state s = {0};
  unsigned p = 2000, t = 0u - 2*p;
  for (int i = 0; i < 4; i++, t += p)
    assert(!wire_sample(&s, t, t + 2*p + 24, p, 0)); /* monitor, wraps through zero */
  assert(s.good == 3 && s.error == 24);
  assert(wire_sample(&s, t, t + p + 24, p, 1) == -4);
  t += p;
  assert(wire_sample(&s, t, t + p - 6, p, 1) == 3);
  t += 2*p;
  assert(!wire_sample(&s, t, t + p, p, 1) && !s.good); /* missed edge */
  for (int i = 1; i <= 3; ++i) {
    t += p;
    assert(wire_sample(&s, t, t + p - 20, p, 1) == (i == 3 ? 4 : 0));
  }
  t += p;
  assert(!wire_sample(&s, t, t + p + 100, p, 1) && !s.good);
  t += p;
  assert(!wire_sample(&s, t, t + p, p + 500, 1) && !s.good);
  wire_expire(&s, t + 4*p, p);
  assert(!s.have && !s.interval);
  /* 50 ppm drift, both signs, starting near the capture limit. */
  for (int sign = -1; sign <= 1; sign += 2) {
    s = (wire_state){0};
    int phase = sign * 600;
    for (int i = 0; i < 10000; ++i) {
      t += p;
      int trim = wire_sample(&s, t, t + p + phase / 10, p, 1);
      assert(trim >= -4 && trim <= 4);
      phase += 10 * trim + sign;
      if (i > 24) assert(phase >= -20 && phase <= 20);
    }
    assert(s.good == 3 && !s.rejected);
    wire_expire(&s, t + 3*p + 1, p);
    assert(!s.have && !s.good);
  }
}
