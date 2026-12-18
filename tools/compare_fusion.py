#!/usr/bin/env python3
"""Score lhviz replays on identical device timestamps and Lighthouse references."""
import argparse
import csv
from pathlib import Path

import numpy as np


def read(path, serial, keys):
    with path.open(newline="") as f:
        return np.asarray([[float(r[k]) for k in keys] for r in csv.DictReader(f)
                           if r["serial"] == serial and r[keys[0]]])


def compare(raw, serial, logs):
    x = read(raw, serial, ("device_s", "gx", "gy", "gz", "saturated"))
    if len(x) < 2 or np.any(np.diff(x[:, 0]) <= 0):
        raise ValueError("need a continuous recording for this serial")
    t = x[:, 0]
    gyro = x[:, 1:4]
    speed = np.linalg.norm(gyro - np.median(gyro[t < t[0]+3], axis=0), axis=1)
    step = np.diff(t)
    print(f"{serial}  {len(x)} samples, {1/step.mean():.2f} Hz, max interval "
          f"{step.max()*1000:.2f} ms, {np.count_nonzero(x[:, 4])} clipped")
    if not np.any(speed >= np.radians(20)):
        raise ValueError("no motion above 20 degrees/s")
    end = t[speed >= np.radians(20)][-1]
    streams = []
    for path in logs:
        with path.open(newline="") as f:
            holdout = "withheld" in next(csv.reader(f))
        fields = ("reference_s", "segment", "lh_w", "lh_x", "lh_y", "lh_z", "angle_deg",
                  "yaw_deg", "assisted_angle_deg", "assisted_yaw_deg", "calibration_updates")
        a = read(path, serial, fields + (("withheld",) if holdout else ()))
        if not len(a) or not np.isfinite(a).all() or len(np.unique(a[:, 1])) != 1 or np.any(np.diff(a[:, 0]) < 0):
            raise ValueError(f"{path}: need one continuous aligned segment")
        streams.append(a[np.unique(a[:, 0], return_index=True)[1]])
    r = streams[0][:, 0]
    for a in streams[1:]:
        r = np.intersect1d(r, a[:, 0])
    if not len(r) or r[0] < t[0] or r[-1] > t[-1]:
        raise ValueError("check raw and replay pairing")
    moving = np.interp(r, t, speed) >= np.radians(20)
    rest = (r >= end + 55) & (r < end + 60)
    if moving.sum() < 20:
        raise ValueError("insufficient common motion")
    print(f"{moving.sum()} shared moving poses, max reference gap {np.diff(r).max():.3f} s")
    ref = None
    for path, a in zip(logs, streams):
        v = a[np.searchsorted(a[:, 0], r)]
        if ref is None:
            ref = v[:, 2:6]
        if not np.allclose(ref, v[:, 2:6], rtol=0, atol=1e-7):
            raise ValueError("reference poses differ")
        mask = moving.copy()
        if v.shape[1] == 12:
            mask &= v[:, 11] == 1
            for group in np.split(a, np.where(np.diff(a[:, 11]) != 0)[0]+1):
                if group[0, 11] and np.ptp(group[:, 10]):
                    raise ValueError("calibration changed during holdout")
        if mask.sum() < 20:
            raise ValueError("not enough moving poses in this interval")
        print(f"{path.name} ({mask.sum()} poses)")
        for label, col in (("independent", 6), ("assisted", 8)):
            med, p95 = np.percentile(v[mask, col], [50, 95])
            yaw = "n/a"
            if rest.sum() >= 20 and v.shape[1] == 11:
                yaw = f"{np.median(abs(v[rest, col+1])):.3f}"
            print(f"  {label} median {med:.3f}, p95 {p95:.3f}, post-motion absolute yaw {yaw} degrees")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("raw", type=Path)
    ap.add_argument("serial")
    ap.add_argument("logs", type=Path, nargs="+")
    args = ap.parse_args()
    try:
        compare(args.raw, args.serial, args.logs)
    except (ValueError, OSError, KeyError) as exc:
        ap.error(str(exc))
