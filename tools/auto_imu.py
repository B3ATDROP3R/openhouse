#!/usr/bin/env python3
"""Propose per-device gyro profiles from Lighthouse recordings and check on a separate run."""
import argparse
import json
from pathlib import Path

import numpy as np

from fit_gyro import rotation_vector
from imu_profiles import correction
from refine_gyro import Capture, native_replay, refine


def metrics(capture, profile):
    p = np.r_[np.asarray(profile["matrix"]).ravel(), profile.get("delay_ms", 0.)]
    if p.shape != (10,) or not np.isfinite(p).all() or abs(p[9]) > 10 or max(abs(p[:9]-np.eye(3).ravel())) > .05:
        raise ValueError("invalid gyro calibration")
    q = capture.differences(p)
    error = np.degrees(np.linalg.norm(rotation_vector(q[capture.moving]), axis=1))
    rest = (capture.u >= capture.end + 10) & (capture.u < capture.end + 15)
    if rest.sum() < 100:
        raise ValueError("need optical coverage for 15 seconds after movement")
    yaw = (np.degrees(2 * np.arctan2(q[rest, 2], q[rest, 0])) + 180) % 360 - 180
    return np.array([np.median(error), np.percentile(error, 95), np.median(abs(yaw))])


def improves(old, new):
    # Require a visible gain without trading away tail accuracy or heading.
    return bool(np.isfinite([old, new]).all() and np.all(new <= old + .05)
                and (new[0] < old[0] - .05 or new[2] < old[2] - .1))


def propose(serial, current, train, validation, replay):
    if not isinstance(current, dict):
        current = {"matrix": current}
    seed = np.asarray(current["matrix"], dtype=float)
    if seed.shape != (3, 3) or not np.isfinite(seed).all() or np.max(abs(seed-np.eye(3))) > .05:
        raise ValueError("invalid starting matrix")

    def load(pair):
        c = Capture(*pair, serial, replay)
        if "acc_bias" in current or "acc_scale" in current:
            a = correction(current["acc_bias"], current["acc_scale"], "profile")
            c.x[:, 1:4] = (c.x[:, 1:4] - a["acc_bias"]) * a["acc_scale"]
        return c

    captures = [load(pair) for pair in train]
    rates = np.vstack([c.x[:, 4:7] - c.x[:700, 4:7].mean(0) for c in captures])
    if np.linalg.cond(rates) > 15:
        raise ValueError("rotate around all three axes during calibration")
    candidate = dict(current, **refine(captures, seed))
    check = load(validation)
    before, after = metrics(check, current), metrics(check, candidate)
    accept = improves(before, after)
    print(serial, "moving median / p95 / post-motion yaw (degrees)", before.round(3),
          "->", after.round(3), "accepted" if accept else "kept original")
    return candidate if accept else current


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("library", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("serial", nargs="+")
    ap.add_argument("--profiles", type=Path)
    ap.add_argument("--train", type=Path, nargs=2, action="append", required=True, metavar=("RAW", "OPTICAL"))
    ap.add_argument("--check", type=Path, nargs=2, required=True, metavar=("RAW", "OPTICAL"))
    args = ap.parse_args()
    try:
        if len(set(args.serial)) != len(args.serial):
            ap.error("duplicate serial")
        if any(a.samefile(b) for pair in args.train for a, b in zip(pair, args.check)):
            ap.error("use a different recording for checking")
        profiles = json.loads(args.profiles.read_text()) if args.profiles else {}
        replay = native_replay(args.library, adaptive_accel=True)
        for serial in args.serial:
            profiles[serial] = propose(serial, profiles.get(serial, np.eye(3).tolist()),
                                       args.train, args.check, replay)
        text = json.dumps(profiles, allow_nan=False, indent=2)
        with args.output.open("x") as output:
            output.write(text + "\n")
    except (OSError, KeyError, ValueError, TypeError, AttributeError, np.linalg.LinAlgError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()
