# SW3 wired phase tracking — bench experiment

Based on B3ATDROP3R/openhouse tundra-syncing at f02dfd3. Only board 24
(nekovr_sync) is enabled. The default at boot is off until hybrid is saved. The USB tool
uses Linux hidraw and Python 3 with no third-party modules.

## Hybrid with RF backup (v3)

In Dongle Manager select the **Multi Receiver** and open **Overview**.
Check **Wired sync** under **Radios** for hybrid timing or clear it for
ordinary RF. The receiver saves the selection. Hover over a radio card
for its hardware ID, startup mode and follower timing counters. The firmware identifies
the three radios by hardware strap (1, 3, 4). USB port numbers may differ.
The panel groups radios by physical hub and requires three compatible mains
with distinct network addresses. Check the radio cards after saving. Writes are
per radio. If a radio disconnects during setup, reconnect it and apply the
selection again. Avoid unplugging during a save. The existing pairing page
holds an appended record and a page erase briefly interrupts polling.
Changing modes does not change channel policy.

From the checkout root, replace HUB with the path from status.

    python3 doorman/tools/sw3_sync.py status
    python3 doorman/tools/sw3_sync.py hybrid --hub HUB --save --seconds 10
    python3 doorman/tools/sw3_sync.py off --hub HUB --save

Without `--save`, CLI changes last until reboot. Only `hybrid` and `off`
support saving. The original hybrid experiment is still called `track`.

- ID 1 leads the RF schedule and is the only output on P1.05. IDs 3 and
  4 use wired phase after three acceptable captures. They reject spacing
  errors over 12 us and phase errors over 64 us. A fresh RF beacon checks
  the wired phase against the RF schedule with a 48 us tolerance.
- With missing or rejected edges, RF anchors correct timing while the wire
  reacquires. RF correction counts can rise even on a healthy receiver,
  especially on startup or a schedule change. They count beacon corrections,
  not disconnects. A wire fault alone leaves ID 1 leading.
- After 1.2 seconds without a valid primary JOIN, ID 3 leads by RF and
  ID 4 follows. The backup periodically scans for ID 1. Two primary JOINs
  within 400 ms restore the primary schedule. Reacquisition can take several
  seconds and scans can interrupt polls. No other pin becomes an output.
  Timing failover cannot transfer devices paired to a missing radio.
- Firmware 0x0058 alone does not identify this build. Command 0x45
  reply data byte 51 must equal 3. Mode 6 carries the primary and backup
  network bases at request bytes 5 and 9 (little endian, command at 0).
  Byte 13 equal to 0xA5 requests a save in modes 0 and 6. Reply offsets
  52–54 indicate saved hybrid, backup active and pending save. A 32-bit
  failover count starts at 55 and a 16-bit disagreement count at 59.
  Telemetry resets on mode changes. Older firmware can erase the appended
  settings if it writes the pairing page.

## Timing tolerance on hybrid followers

A qualified capture within ±2 us of the planned start counts as a valid
sample without moving the clock. Outside that band, the follower corrects
half the error, rounding the adjustment up to the next whole microsecond.
Qualification, RF recovery, the primary schedule and the other modes are
unchanged. The tolerance trades a small phase offset for fewer adjustments.
Read the cumulative counters while hybrid is running with

    python3 doorman/tools/sw3_sync.py status --hub HUB --timing

Compare deltas over the same interval. Divide absolute error sum by used
samples for mean absolute phase error. Held counts nonzero errors accepted
without a trim. Absolute trim sum measures the total clock movement. These
are unsigned 32-bit counters, reset on mode change. RF corrections are
reported separately. Timing diagnostics require the updated firmware.

The optional 0x45 follower subcommand uses payload bytes FE 53 ID VALUE
in a padded HID report. VALUE equal to FF reads, 0 restores the previous
controller and 1 to 3 select a tolerance in microseconds for testing.
This override is volatile. Re-entering hybrid restores the 2 us default.
The reply data begins with 53 04 ID VALUE and five little-endian u32
counters (held, absolute error, absolute trim, used samples, trims).

## Radio 1 as master

The new modes require the extended 0x45 reply on all three radios. Use
the same hub for every command and keep fixed channel groups enabled.

    python3 doorman/tools/sw3_sync.py off --hub HUB
    python3 doorman/tools/sw3_sync.py rf1 --hub HUB --seconds 15
    python3 doorman/tools/sw3_sync.py full --hub HUB --seconds 15
    python3 doorman/tools/sw3_sync.py off --hub HUB

The time limit controls status polling only. The last command restores
normal RF leader election. Power cycling restores the saved selection.

- `off` leaves Doorman's ordinary RF sync running.
- `rf1` forces ID 1 to lead by RF with the wire inactive.
- `full` keeps the same leader and uses the wire for cycle phase. ID 1
  toggles P1.05 at cycle start + 240 us. IDs 3 and 4 subtract that delay
  and project the last edge forward by the preceding period. The phase
  error adjusts the next start. A missed edge lets the clock coast.
  After three periods without a usable capture, RF can correct phase again.
  RF JOINs still establish the schedule, announce period changes and label
  the eight beacon turns. This mode requires working RF between radios.
  Use three mains with RF sync enabled. All fixed-leader modes suppress
  automatic repeater selection while active.

Check that RF roles are lead/follow/follow for IDs 1/3/4 and that all
three roots equal ID 1's base. In full mode the two follower `used`
counters should rise every cycle. Inspect `coast` and `fallback` deltas
for missed captures and RF corrections. A trim counts a nonzero timing
adjustment. Grid 3/3 indicates three recent accepted phase errors within
8 us. Wait for the roles and active slots to settle before sampling.

The command preserves the original 30-byte status prefix. Request modes
4 (full) and 5 (rf1) append ID 1's little-endian network base after the
expected strap. Reply data at offset 30 contains five little-endian
32-bit fields (own base, selected root, used, coast, fallback) followed
by extension version 2 at offset 50. Mode changes clear counters.

## Original monitor and track modes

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
   the selected mode. Rebooting loads the last saved setting.
5. Repeat the off measurement. Compare per-radio loss, poll rate, RF
   resyncs and tracking dropouts. An unchanged loss rate with good
   alignment suggests looking at RF interference or channel allocation.
