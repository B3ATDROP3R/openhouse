#!/usr/bin/env python3
"""Refine one serial's gyro matrix and delay on full-rate captures with optical references."""
import argparse
import csv
import ctypes
import json
from pathlib import Path

import numpy as np

from fit_gyro import inverse, multiply, rotation_vector


def native_replay(path):
    replay = ctypes.CDLL(str(path.resolve())).replay_gyro
    array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags="C_CONTIGUOUS")
    replay.argtypes = [array, ctypes.c_size_t, array, array]
    replay.restype = ctypes.c_int
    return replay


class Capture:
    def __init__(self, raw, reference, serial, replay):
        self.replay = replay
        with raw.open(newline="") as f:
            samples = [[float(row[k]) for k in ("device_s", "ax", "ay", "az", "gx", "gy", "gz", "saturated")]
                       for row in csv.DictReader(f) if row["serial"] == serial]
        samples = np.asarray(samples)
        if not len(samples) or not np.isfinite(samples).all() or samples[:, 7].any():
            raise ValueError(f"{raw}: missing, clipped or invalid IMU data")
        self.x = np.ascontiguousarray(samples[:, :7])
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

    def residual(self, p):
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
        return np.degrees(rotation_vector(multiply(b, inverse(self.optical))))[self.moving]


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
    args = ap.parse_args()
    replay = native_replay(args.library)
    try:
        m = np.asarray(json.loads(args.initial.read_text())[args.serial], dtype=float)
        if m.shape != (3, 3) or not np.isfinite(m).all() or abs(m - np.eye(3)).max() > .05:
            ap.error("expected a 3x3 starting matrix from fit_gyro.py")
        captures = [Capture(raw, opt, args.serial, replay) for raw, opt in args.capture]
        profile = refine(captures, m)
    except (KeyError, ValueError, TypeError) as exc:
        ap.error(str(exc))
    with args.output.open("x") as stream:
        json.dump({args.serial: profile}, stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    main()
