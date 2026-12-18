#!/usr/bin/env python3
"""Manage lhviz profiles and guide a six-position calibration from lhcapture."""
import argparse
import csv
import json
from pathlib import Path
import time

import numpy as np

G = 9.81


def correction(bias, scale, source):
    b, s = np.asarray(bias, float), np.asarray(scale, float)
    if (b.shape != (3,) or s.shape != (3,) or not np.isfinite([b, s]).all()
            or np.max(abs(b)) > 1 or np.max(abs(s - 1)) > .1):
        raise ValueError("invalid accelerometer bias or scale")
    return dict(acc_bias=b.tolist(), acc_scale=s.tolist(), source=source)


def set_accel(profiles, serial, accel):
    old = profiles.get(serial, np.eye(3).tolist())
    entry = dict(old) if isinstance(old, dict) else {"matrix": old}
    entry.update(accel)
    profiles[serial] = entry


def imported(folder, serial):
    for path in sorted((folder / "device-configs").glob("device-*.json")):
        device = json.loads(path.read_text())
        if device.get("device_serial_number") == serial:
            imu = device.get("imu", {})
            if "acc_bias" in imu and "acc_scale" in imu:
                return correction(imu["acc_bias"], imu["acc_scale"], "device")
    db = folder / "lighthousedb.json"
    if db.exists():
        for obj in json.loads(db.read_text()).get("known_objects", []):
            if obj.get("serialNumber") == serial:
                imu = obj.get("imu", {})
                if "acc_bias" in imu and "acc_scale" in imu:
                    return correction(imu["acc_bias"], imu["acc_scale"], "database")
    raise ValueError(f"{serial}: no saved accelerometer calibration")


def fit(poses):
    # The shell need not line up with the IMU axes. Each stationary
    # acceleration supplies one constraint on the length of gravity.
    a = np.asarray(poses, dtype=float)
    if len(a) < 6:
        raise ValueError("need six distinct still orientations")
    directions = a / np.linalg.norm(a, axis=1)[:, None]
    if np.any(directions.min(0) > -.4) or np.any(directions.max(0) < .4):
        raise ValueError("turn the device over and cover both sides of each axis")
    design = np.column_stack((directions, directions**2))
    if np.linalg.cond(design) > 25:
        raise ValueError("need more varied tilts, including diagonal ones")
    b, s = np.zeros(3), np.ones(3)
    for _ in range(8):
        v = (a - b) * s
        length = np.linalg.norm(v, axis=1)
        unit = v / length[:, None]
        jac = np.column_stack((-unit * s, unit * (a - b)))
        # A weak scale prior limits amplification of noise on oblique faces.
        prior = np.diag([0.] * 3 + [2.] * 3)
        step = np.linalg.lstsq(np.vstack((jac, prior)), np.r_[G - length, np.zeros(3), 2*(1-s)],
                               rcond=None)[0]
        b += step[:3]
        s += step[3:]
    if np.max(abs(np.linalg.norm((a - b)*s, axis=1) - G)) > .15:
        raise ValueError("inconsistent holds, repeat with the device supported")
    return correction(b, s, "six-position")


class Holds:
    def __init__(self):
        self.window = []
        self.poses = []

    def add(self, row):
        t, x, y, z, gx, gy, gz, mask = row
        if (mask or not np.isfinite(row).all() or gx*gx + gy*gy + gz*gz > .65**2
                or not 8.8**2 < x*x+y*y+z*z < 10.8**2):
            self.window.clear()
            return
        if self.window and not 0 < t - self.window[-1][0] <= .03:
            self.window.clear()
        self.window.append(row)
        if t - self.window[0][0] < .55:
            return
        block = np.asarray(self.window)[:, 1:7]
        self.window = self.window[len(block)//2:]
        rms = np.linalg.norm(block.std(0).reshape(2, 3), axis=1)
        if np.linalg.norm(block[:, 3:].mean(0)) > .25 or rms[0] > .4 or rms[1] > .19:
            return
        a = block[:, :3].mean(0)
        if all(np.linalg.norm(a - p) > 4 for p in self.poses):
            self.poses.append(a)
            return True


def wizard(path, serials, follow):
    devices = {s: Holds() for s in serials}
    if follow:
        print("Hold each device still for 3 seconds per side. Try top, bottom, left, right, front, back.")
    with path.open(newline="") as stream:
        keys = next(csv.reader([stream.readline()]))
        idx = [keys.index(k) for k in ("device_s", "ax", "ay", "az", "gx", "gy", "gz", "saturated")]
        serial_idx = keys.index("serial")
        last_data = time.monotonic()
        while True:
            pos = stream.tell()
            line = stream.readline()
            if not line or (follow and not line.endswith("\n")):
                if not follow:
                    break
                if time.monotonic() - last_data > 10:
                    raise ValueError("capture stopped before enough steady directions were recorded")
                stream.seek(pos)
                time.sleep(.25)
                continue
            last_data = time.monotonic()
            row = next(csv.reader([line]))
            if len(row) != len(keys):
                raise ValueError("incomplete IMU row")
            serial = row[serial_idx]
            if serial not in devices or not devices[serial].add([float(row[i]) for i in idx]):
                continue
            holds = devices[serial]
            print(f"{serial}: {len(holds.poses)} holds, latest {holds.poses[-1].round(2)}", flush=True)
            if follow:
                try:
                    return {s: fit(h.poses) for s, h in devices.items()}
                except ValueError as exc:
                    print(f"{exc}. Change orientation and hold still.", flush=True)
    return {s: fit(h.poses) for s, h in devices.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--profiles", type=Path, help="existing gyro or combined JSON")
    ap.add_argument("--output", type=Path, help="new profile file")
    sub = ap.add_subparsers(dest="action", required=True)
    sub.add_parser("list")
    for action in ("import", "wizard", "remove"):
        cmd = sub.add_parser(action)
        if action == "import":
            cmd.add_argument("folder", type=Path)
        if action == "wizard":
            cmd.add_argument("csv", type=Path)
            cmd.add_argument("--follow", action="store_true", help="guide holds while recording")
        cmd.add_argument("serial", nargs="+")
    args = ap.parse_args()
    try:
        profiles = json.loads(args.profiles.read_text()) if args.profiles else {}
        if not isinstance(profiles, dict):
            raise ValueError("expected a serial-to-profile mapping")
        if args.action == "list":
            for key, value in profiles.items():
                entry = value if isinstance(value, dict) else {}
                print(key, "delay ms", entry.get("delay_ms", 0), "accel", entry.get("source", "none"))
            return
        if not args.output or args.output.exists():
            ap.error("provide a new --output path")
        if args.action == "remove":
            for key in args.serial:
                del profiles[key]
        else:
            additions = (wizard(args.csv, args.serial, args.follow) if args.action == "wizard"
                         else {s: imported(args.folder, s) for s in args.serial})
            for key, accel in additions.items():
                set_accel(profiles, key, accel)
        if not profiles:
            raise ValueError("empty profile, omit the viewer profile flag instead")
        text = json.dumps(profiles, indent=2, allow_nan=False)
        with args.output.open("x") as f:
            f.write(text + "\n")
    except (ValueError, KeyError, OSError, StopIteration) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()
