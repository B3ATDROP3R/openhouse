# SW3 wired phase tracking — bench experiment

Based on B3ATDROP3R/openhouse tundra-syncing at f02dfd3. Only board 24
(nekovr_sync) is enabled. All modes reset to off on reboot. The USB tool
uses Linux hidraw and Python 3 with no third-party modules.

## What changed from the proposed patch

- A free-running compare at the *next* start can be overwritten before it
  fires. Arm the current start when at least 10 us remain, skip late
  starts and count them. PPI group 1 disarms the compare after one event.
- Only strap ID 1 can drive P1.05, using open drain and pull-ups. IDs 3
  and 4 only listen. Strap polarity and order match stock app 1635558315
  at 0x3e5e4. Physical routing, pull-up rise time and signal quality on
  this PCB still need measurement. P0.26 is untouched.
- A single capture cannot establish slot count, beacon turn, or repeater
  reserve. Preserve the RF schedule. A missing pulse never doubles a cycle.
  A valid sample needs spacing within 8 us of the local cycle and phase
  within 64 us. After three consecutive good intervals a tracking RF
  follower corrects half the residual error, at most 4 us per cycle.
  The limits are experimental. Three periods of silence expire confidence.
- The wire cannot establish an RF group or recover a lost RF leader by
  itself. If ID 1 follows another radio over RF, that RF leader remains
  uncorrected to prevent a feedback loop. Idle radios acting as repeaters
  do not run the main cycle. The wire does not solve idle interference.

## Build and test from the checkout root

    make -C doorman/dongle-fw DONGLES="nekovr_sync nekovr"
    cc -std=c11 -Wall -Wextra -Werror doorman/test/wired_sync_test.c -o /tmp/sw3-test
    /tmp/sw3-test
    python3 -B doorman/test/sw3_control_test.py

The local build without OPENHOUSE_SIGNING_KEY is unsigned and omits
firmware signature verification. Keep it confined to the spare bench board.
The packed install image and the two bank files serve different purposes.
Do not substitute them for one another. No flashing is part of these tests.

## Bench sequence after installing the test build on the spare SW3

1. Verify P1.05 continuity between modules with the board unpowered and
   check for any other drivers. Use only the isolated three-module SW3
   with matching test firmware. Leave the headset and other receivers out.
2. Run `python3 doorman/tools/sw3_sync.py status`. Check for IDs 1, 3, 4
   on a single hub. The hub is the part before the slash in the output.
   Stop if the straps or physical routing differ. Use that path for HUB below.
3. Keep channel settings, device distribution, positions and repeater
   settings fixed. Use active mains and record per-radio poll and missed
   reply counts for equal windows, e.g. 120 seconds per mode. Confirm
   RF membership first. Compare loss as missed replies divided by polls.
4. Run these in order, replacing HUB with the actual path.

       python3 doorman/tools/sw3_sync.py off --hub HUB
       python3 doorman/tools/sw3_sync.py monitor --hub HUB --seconds 15
       python3 doorman/tools/sw3_sync.py track --hub HUB --seconds 120
       python3 doorman/tools/sw3_sync.py off --hub HUB

   **Monitor enables the ID 1 output.** It leaves follower timing alone.
   Before tracking, check both input sample counts rise, interval follows
   plan, grid often reaches 3/3, and rejected/skipped counts stay low.
   Check rising and falling edges on a scope if available. Armed counts
   alone do not prove a signal. Stop if edges are absent or incompatible.
   Grid indicates recent agreement, not proof that correction ran.
   Trims counts applied adjustments. Status polling ends without changing
   the selected mode. Unplugging resets all three radios if control fails.
5. Repeat the off measurement. Compare per-radio loss, poll rate, RF
   resyncs and tracking dropouts. An unchanged loss rate with good
   alignment suggests looking at RF interference or channel allocation.
