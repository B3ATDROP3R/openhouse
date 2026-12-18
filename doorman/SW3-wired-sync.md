# Tundra SW3 wired sync

This experimental build targets the SW3 with hardware IDs 1, 3 and 4 and a shared
P1.05 line. USB radio numbers can differ from those IDs. Board number 24 alone
doesn't identify this wiring. Don't install these images on NekoVR receivers or
other hardware with unverified wiring.

## Build and enable

Run `make -C doorman/dongle-fw sw3` with the usual dongle firmware toolchain.
The install image and bank images are in `doorman/dongle-fw/build/` as
`doorman_dongle_sw3.bin`, `doorman_dongle_sw3_a.bin` and `doorman_dongle_sw3_b.bin`.
The regular build and updater packages omit these images.

Use matching SW3 firmware on all three radios and the accompanying Dongle Manager.
The manager checks the SW3 signature in the normal sync status reply before
requesting wired status. Earlier experimental builds lack this signature.

On the receiver page, select **Wired sync** with all three radios in their
normal main role. The setting defaults to off and is saved on each radio.
Check all three cards after a restart. If a write fails, reconnect all three
radios and retry. Clear the checkbox to return to standard RF sync.

## Timing

Hardware ID 1 drives the open-drain line. IDs 3 and 4 capture its transitions.
RF JOINs still carry the schedule. Followers use qualified edges for phase
correction, ignore errors within ±2 µs and fall back to RF timing when edges
are missing or disagree with a fresh RF reference.

After 1.2 seconds without the primary's JOINs, ID 3 can lead over RF.
ID 4 follows it. Two primary JOINs within 400 ms restore the original leader.
Failover keeps the remaining radios in step. Devices paired to a failed radio
still need that radio to reconnect.

## Channels

When the three radios report the same hybrid group and are the only Doorman
dongles open, the driver assigns channels as slots become active and holds a
radio's share for 12 seconds after the last slot goes idle.

**Keep SW3 channel groups fixed** under **Channels** reserves all three shares
even when idle and stops automatic boundary changes. This host setting
(`doormanChannels.stableMultiReceiver`) defaults to off. With the default
channel rules the shares contain 5, 5 and 6 channels. Each radio can still
skip noisy channels within its share. Reserving idle shares leaves fewer
channels for active radios. Incomplete groups, mixed setups and standard
RF sync use the usual channel planner.
