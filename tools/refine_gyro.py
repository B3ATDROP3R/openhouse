#!/usr/bin/env python3
"""Refine one serial's gyro matrix and delay on full-rate captures with optical references."""
import argparse
import csv
import ctypes
import json
from pathlib import Path

import numpy as np

from fit_gyro import inverse, multiply, rotation_vector


def native_replay(path, adaptive_accel=False):
    replay = ctypes.CDLL(str(path.resolve())).replay_gyro_v2
    array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags="C_CONTIGUOUS")
    replay.argtypes = [array, ctypes.c_size_t, array, array, ctypes.c_int]
    replay.restype = ctypes.c_int
    return lambda x, count, matrix, q: replay(x, count, matrix, q, adaptive_accel)


class Capture:
    def __init__(self, raw, reference, serial, replay):
        self.replay = replay
        with raw.open(newline="") as f:
            samples = [[float(row[k]) for k in ("device_s", "ax", "ay", "az", "gx", "gy", "gz", "saturated")]
                       for row in csv.DictReader(f) if row["serial"] == serial]
        samples = np.asarray(samples)
        if not len(samples) or not np.isfinite(samples).all():
            raise ValueError(f"{raw}: missing or invalid IMU data")
        # Bits 0–2 flag unusable acceleration. Preserve the gyro and pass
        # these masks to the live filter. Gyro clipping breaks integration.
        if not np.isin(samples[:, 7], np.arange(8)).all():
            raise ValueError(f"{raw}: clipped gyro or invalid saturation mask")
        self.x = np.ascontiguousarray(samples)
        self.t = self.x[:, 0]
        if np.any(np.diff(self.t) <= 0):
            raise ValueError(f"{raw}: non-increasing IMU timestamps")

        with reference.open(newline="") as f:
            rows = [r for r in csv.DictReader(f) if r["serial"] == serial and r["reference_s"]]
        if len({r["segment"] for r in rows}) != 1:
            raise ValueError(f"{reference}: need a single continuous alignment")
        poses = np.array([[float(row[k]) for k in ("reference_s", "elapsed_s", "lh_w", "lh_x", "lh_y", "lh_z")]
                          for row in rows])
        if not np.isfinite(poses).all() or np.any(np.diff(poses[:, 0]) < 0):
            raise ValueError(f"{reference}: invalid poses or clock")
        self.u, index = np.unique(poses[:, 0], return_index=True)
        self.optical = poses[index, 2:]
        self.align = poses[index, 1] < 1
        if (self.u[0] < self.t[0] + 3 or self.u[-1] > self.t[-1] - .01 or
                self.align.sum() < 20 or np.any(abs(np.linalg.norm(self.optical, axis=1) - 1) > 1e-5)):
            raise ValueError(f"{reference}: check capture pairing and initial alignment")
        gyro = self.x[:, 4:7]
        speed = np.linalg.norm(gyro - gyro[:700].mean(axis=0), axis=1)
        self.moving = np.interp(self.u, self.t, speed) > .349  # about 20 degrees/s
        if self.moving.sum() < 200:
            raise ValueError(f"{reference}: insufficient motion")
        self.end = self.t[speed > .349][-1]

    def differences(self, p):
        # p contains the row-major gyro matrix and a signed delay in milliseconds.
        q = np.empty((len(self.t), 4))
        matrix = np.ascontiguousarray(p[:9].reshape(3, 3))
        if self.replay(self.x, len(q), matrix, q):
            raise ValueError("IMU did not calibrate or reset during recording")
        u = self.u + p[9] * .001
        i = np.searchsorted(self.t, u)
        if i[0] == 0 or i[-1] == len(self.t):
            raise ValueError("delay exceeds available IMU history")
        # Normalized linear interpolation over one IMU sample interval.
        fraction = (u - self.t[i-1]) / (self.t[i] - self.t[i-1])
        b = q[i-1] + fraction[:, None] * (q[i] - q[i-1])
        b /= np.linalg.norm(b, axis=1, keepdims=True)
        offsets = multiply(self.optical[self.align], inverse(b[self.align]))
        h = (offsets * np.sign(offsets @ offsets[0])[:, None]).mean(axis=0)
        b = multiply(np.broadcast_to(h / np.linalg.norm(h), b.shape), b)
        return multiply(b, inverse(self.optical))

    def residual(self, p):
        return np.degrees(rotation_vector(self.differences(p)[self.moving]))

    def report(self, profile):
        # All three estimates use the same optical poses and motion mask.
        matrix = np.asarray(profile["matrix"]).ravel()
        rest = (self.u >= self.end + 10) & (self.u < self.end + 15)
        for label, params in (("original", np.r_[np.eye(3).ravel(), 0.]),
                              ("matrix", np.r_[matrix, 0.]),
                              ("matrix + delay", np.r_[matrix, profile["delay_ms"]])):
            q = self.differences(params)
            angle = np.degrees(np.linalg.norm(rotation_vector(q[self.moving]), axis=1))
            yaw = (np.degrees(2 * np.arctan2(q[:, 2], q[:, 0])) + 180) % 360 - 180
            post = f"{np.median(abs(yaw[rest])):.3f}" if rest.sum() >= 20 else "unavailable"
            print(f"{label}: moving median {np.median(angle):.3f}, p95 {np.percentile(angle, 95):.3f}, "
                  f"post-motion median absolute yaw {post} (degrees)")


def refine(captures, matrix):
    def errors(p):
        return np.vstack([c.residual(p) for c in captures])

    # Penalize departures from the initial fit to control poorly observed axes.
    # Initial lag is only a starting point. The data determines its final value.
    prior = np.r_[matrix.ravel(), 3.5]
    penalty = np.diag([1000.] * 9 + [.7])
    steps = np.diag([1e-5] * 9 + [.05])
    p = prior.copy()
    for _ in range(3):
        y = errors(p)
        jac = np.stack([(errors(p + step) - y) / step[i] for i, step in enumerate(steps)], axis=-1)
        for _ in range(5):
            # Robust linear solve at this integration, with a 0.6 degree Huber threshold.
            w = np.sqrt(np.minimum(1, .6 / np.maximum(np.linalg.norm(y, axis=1), .001)))
            design = (jac * w[:, None, None]).reshape(-1, 10)
            target = (-y * w[:, None]).ravel()
            step = np.linalg.lstsq(np.vstack((design, penalty)), np.r_[target, penalty @ (prior-p)], rcond=None)[0]
            p += step
            y += jac @ step
        if not np.isfinite(p).all() or abs(p[9]) > 10 or abs(p[:9] - np.eye(3).ravel()).max() > .05:
            raise ValueError("implausible correction, check the optical reference and motion coverage")
    return {"matrix": p[:9].reshape(3, 3).tolist(), "delay_ms": p[9]}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("library", type=Path)
    ap.add_argument("initial", type=Path)
    ap.add_argument("serial")
    ap.add_argument("output", type=Path)
    ap.add_argument("--capture", type=Path, nargs=2, action="append", required=True, metavar=("RAW", "OPTICAL"))
    ap.add_argument("--adaptive-accel", action="store_true", help="match lhviz adaptive tilt weighting")
    ap.add_argument("--validate", type=Path, nargs=2, metavar=("RAW", "OPTICAL"),
                    help="report errors on a separate recording without using it for fitting")
    ap.add_argument("--merge", type=Path, help="carry other devices from this viewer profile into the output")
    args = ap.parse_args()
    try:
        replay = native_replay(args.library, args.adaptive_accel)
        profiles = json.loads(args.merge.read_text()) if args.merge else {}
        if not isinstance(profiles, dict):
            ap.error("expected a serial to profile mapping")
        if args.validate and any(a.samefile(b) for pair in args.capture for a, b in zip(pair, args.validate)):
            ap.error("validation must use a different recording")
        m = np.asarray(json.loads(args.initial.read_text())[args.serial], dtype=float)
        if m.shape != (3, 3) or not np.isfinite(m).all() or abs(m - np.eye(3)).max() > .05:
            ap.error("expected a 3x3 starting matrix from fit_gyro.py")
        captures = [Capture(raw, opt, args.serial, replay) for raw, opt in args.capture]
        profile = refine(captures, m)
        if args.validate:
            Capture(*args.validate, args.serial, replay).report(profile)
        previous = profiles.get(args.serial)
        if isinstance(previous, dict):
            for key in ("acc_bias", "acc_scale", "source"):
                if key in previous:
                    profile[key] = previous[key]
        profiles[args.serial] = profile
    except (KeyError, ValueError, TypeError, OSError, AttributeError) as exc:
        ap.error(str(exc))
    with args.output.open("x") as stream:
        json.dump(profiles, stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    main()
