#!/usr/bin/env python3
"""Linux SW3 bench control. Select one physical hub, verify all straps before driving."""
import argparse
import os
from pathlib import Path
import secrets
import select
import struct
import time
from contextlib import ExitStack

MODES = ('off', 'monitor', 'drive', 'track', 'full', 'rf1', 'hybrid')
RF = ('alone', 'lead', 'follow')
STATUS = struct.Struct('<6B4IiI')


def devices():
    for node in sorted(Path('/sys/class/hidraw').glob('hidraw*')):
        interface = (node / 'device').resolve().parent
        usb = interface.parent
        try:
            if (interface / 'bInterfaceNumber').read_text().strip() != '00':
                continue
            attrs = tuple((usb / key).read_text().strip() for key in ('idVendor', 'idProduct', 'product'))
            if attrs == ('6767', '0727', 'Doorman NekoVR Sync Radio'):
                yield usb.parent.name, usb.name, '/dev/' + node.name
        except FileNotFoundError:
            continue


def _exchange(fd, mode=255, expected=0, root=0, backup=0, save=False):
    seq = 128 + secrets.randbelow(128)
    packet = struct.pack('<6BIIB', 0, 0x45, seq, mode, 0x53, expected, root, backup, 0xa5 if save else 0).ljust(65, b'\0')
    if os.write(fd, packet) != len(packet):
        raise OSError('short HID write')
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        if not select.select([fd], [], [], max(0, deadline - time.monotonic()))[0]:
            break
        r = os.read(fd, 64)
        if not r:
            raise OSError('disconnected')
        if r[:2] != packet[1:3]:
            continue
        if mode == 0xfe:
            if len(r) < 27 or r[2:6] != bytes([0, 0x53, 4, expected]):
                raise OSError('expected hybrid follower timing diagnostics')
            return r[3:]
        if len(r) < 3 + STATUS.size or r[2:5] != b'\x00S\x01':
            raise OSError('expected SW3 test firmware v1, command rejected or unsupported')
        status = STATUS.unpack_from(r, 3)
        if mode != 255 and status[2:4] != (expected, mode):
            raise OSError('wrong strap ID or mode in reply')
        return r[3:]
    raise TimeoutError('no reply to 0x45')


def command(fd, mode=255, expected=0, root=0):
    return STATUS.unpack_from(_exchange(fd, mode, expected, root))


def extended(fd):
    d = _exchange(fd)
    if len(d) < 51 or d[50] != 2:
        raise OSError('full and rf1 require SW3 extended status v2')
    return struct.unpack_from('<5I', d, STATUS.size)


def show(path, status):
    _, _, strap, mode, good, rf, samples, rejected, interval, plan, error, trims = status
    counts = 'armed/skipped' if mode == 2 or (mode in (4, 6) and strap == 1) else 'samples/rejected'
    print(f'{path} id={strap} {MODES[mode]} RF={RF[rf]} {counts}={samples}/{rejected} '
          f'grid={good}/3 interval={interval}us plan={plan}us error={error:+}us trims={trims}')


def timing_status(fd, strap):
    if strap not in (3, 4):
        raise ValueError('timing counters require a follower')
    # Request byte 5 is 0xff for a read. Never change the live tolerance.
    data = _exchange(fd, 0xfe, strap, 0xff)
    return struct.unpack_from('<B5I', data, 3)


def hybrid_status(fd):
    data = _exchange(fd)
    if len(data) < 61 or data[51] != 3:
        raise OSError('hybrid requires v3 firmware on all radios')
    return struct.unpack_from('<3BIH', data, 52)


def configure(radios, action, save=False):
    if save and action not in ('off', 'hybrid'):
        raise ValueError('only hybrid and off can be saved')
    if action == 'status':
        return
    if (save or action != 'off') and sorted(i for i, fd in radios) != [1, 3, 4]:
        raise ValueError('expected all three strap IDs 1, 3, 4 on one SW3 hub')
    if save or action == 'hybrid':
        for i, fd in radios:
            hybrid_status(fd)
    root = backup = 0
    if action in ('full', 'rf1', 'hybrid'):
        bases = {i: extended(fd)[0] for i, fd in radios}
        if not all(bases.values()) or len(set(bases.values())) != 3:
            raise ValueError('expected three distinct nonzero network bases')
        root, backup = bases[1], bases[3]
    errors = []
    for i, fd in sorted(radios, key=lambda item: item[0] == 1 and action != 'off'):
        mode = 0 if action == 'off' else 2 if i == 1 else MODES.index(action)
        try:
            if save or action == 'hybrid':
                reply = _exchange(fd, MODES.index(action), i, root, backup, save)
                if len(reply) < 61 or reply[51] != 3 or struct.unpack_from('<I', reply, 34)[0] != root:
                    raise OSError('radio did not accept requested synchronization group')
                if save:
                    for _ in range(20):
                        time.sleep(.05)
                        saved, _, pending, _, _ = hybrid_status(fd)
                        if not pending and bool(saved) == bool(root):
                            break
                    else:
                        raise OSError('save not verified')
            elif root:
                command(fd, MODES.index(action), i, root)
                if extended(fd)[1] != root:
                    raise OSError('radio did not accept ID 1 as leader')
            else:
                command(fd, mode, i)
        except OSError as exc:
            errors.append(str(exc))
            if action != 'off':
                break
    if errors:
        if action != 'off':
            for i, fd in radios:
                try:
                    command(fd, 0, i)
                except OSError as exc:
                    errors.append(str(exc))
        raise OSError('; '.join(errors) + '. Check all radios and retry. Saved settings survive reboot.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', default='status', choices=['status', 'monitor', 'track', 'off', 'full', 'rf1', 'hybrid'],
                        help='monitor, track, hybrid and full enable ID 1 output. rf1 leads over RF only')
    parser.add_argument('--hub', help='exact USB hub path printed by status, e.g. 1-2.3')
    parser.add_argument('--save', action='store_true', help='save hybrid or off across resets')
    parser.add_argument('--timing', action='store_true', help='show hybrid follower timing counters')
    parser.add_argument('--seconds', type=float, default=0)
    args = parser.parse_args()
    if args.action != 'status' and not args.hub:
        parser.error('select a single SW3 with --hub')
    with ExitStack() as stack:
        radios = []
        for hub, path, node in devices():
            if args.hub and hub != args.hub:
                continue
            fd = os.open(node, os.O_RDWR | os.O_CLOEXEC)
            stack.callback(os.close, fd)
            status = command(fd)
            radios.append((hub + '/' + path, status[2], fd))
        if not radios:
            parser.error('no matching Doorman NekoVR Sync Radio interfaces')
        configure([(i, fd) for path, i, fd in radios], args.action, args.save)
        end = time.monotonic() + args.seconds
        while True:
            for path, i, fd in radios:
                status = command(fd)
                show(path, status)
                if status[3] in (4, 5, 6):
                    base, root, used, coast, fallback = extended(fd)
                    print(f'  base={base:08x} root={root:08x} used={used} coast={coast} fallback={fallback}')
                if status[3] == 6:
                    saved, standby, pending, failures, disagreements = hybrid_status(fd)
                    print(f'  saved={saved} backup={standby} pending={pending} failovers={failures} disagreements={disagreements}')
                    if args.timing and i in (3, 4):
                        band, held, error, movement, used, trims = timing_status(fd, i)
                        print(f'  tolerance={band}us held={held} abs_error_sum={error}us '
                              f'abs_trim_sum={movement}us samples={used} trims={trims}')
            if time.monotonic() >= end:
                break
            time.sleep(1)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
