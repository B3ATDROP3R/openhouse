#!/usr/bin/env python3
"""Fit one device's near-identity gyro matrix from an uncalibrated lhviz log.

Requires NumPy. Use optical-only references and a separate recording for testing.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def multiply(q, r):
    a, b = q[:, :1], q[:, 1:]
    c, d = r[:, :1], r[:, 1:]
    return np.column_stack((a*c - (b*d).sum(1, keepdims=True), a*d + b*c + np.cross(b, d)))


def inverse(q):
    return q * [1, -1, -1, -1]


def rotation_vector(q):
    v = q[:, 1:] * np.where(q[:, :1] < 0, -1, 1)
    n = np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-12)
    return v * (2 * np.arctan2(n, abs(q[:, :1])) / n)


def rotations(q):
    # Columns are sensor unit axes expressed in the aligned world frame.
    axes = [multiply(multiply(q, np.tile(axis, (len(q), 1))), inverse(q))[:, 1:]
            for axis in np.eye(4)[1:]]
    return np.stack(axes, axis=2)


def fit(t, q, optical, diagonal=False):
    # A small matrix correction M changes each body-frame rotation d by M d.
    # Integrate R M d in world coordinates to get the first-order sensitivity
    # of the predicted orientation to each of the nine coefficients.
    delta = rotation_vector(multiply(inverse(q[:-1]), q[1:]))
    axes = rotations(q[:-1])
    jac = np.einsum('nij,nk->nijk', axes, delta).reshape(len(delta), 3, 9)
    integral = np.concatenate((np.zeros((1, 3, 9)), np.cumsum(jac, axis=0)))
    velocity = np.einsum('nij,nj->ni', axes, delta) / np.diff(t)[:, None]
    error = multiply(optical, inverse(q))

    # About half a second at the viewer's 50 Hz logging rate. Difference the
    # errors to cancel initial alignment and limit the influence of slow drift.
    a = np.arange(len(t) - 26)
    b = a + 25
    keep = ((t[b] - t[a] < 0.6) &
            (np.linalg.norm(integral[b] - integral[a], axis=(1, 2)) > 0.3))
    a, b = a[keep], b[keep]
    if len(a) < 200:
        raise ValueError("too few motion windows, record at least 30 seconds of turns")
    y = rotation_vector(multiply(inverse(error[a]), error[b]))
    # Fit a timing nuisance term so latency is not absorbed into the scales.
    # Only the matrix is exported. Pose timestamps stay unchanged.
    x = np.dstack((integral[b] - integral[a], velocity[b] - velocity[a]))
    if diagonal:
        x = x[:, :, [0, 4, 8, 9]]
    weights = np.ones(len(a))
    for _ in range(10):
        design = (weights[:, None, None] * x).reshape(-1, x.shape[2])
        p, _, rank, singular = np.linalg.lstsq(design, (weights[:, None] * y).ravel(), rcond=None)
        if rank < x.shape[2] or singular[0] > 200 * singular[-1]:
            raise ValueError("insufficient independent motion, rotate around all three axes")
        # Huber weights on vector residuals, threshold in radians.
        residual = np.linalg.norm(y - x @ p, axis=1)
        weights = np.sqrt(np.minimum(1, 0.004 / np.maximum(residual, 1e-9)))
    matrix = np.eye(3) + (np.diag(p[:3]) if diagonal else p[:9].reshape(3, 3))
    if not np.isfinite(matrix).all() or abs(matrix - np.eye(3)).max() > 0.05:
        raise ValueError("implausible correction, check tracking and calibration data")
    return matrix


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("serial")
    parser.add_argument("output", type=Path)
    parser.add_argument("--diagonal", action="store_true", help="fit scale only")
    args = parser.parse_args()
    with args.log.open(newline="") as stream:
        rows = [r for r in csv.DictReader(stream)
                if r["serial"] == args.serial and r["reference_s"]]
    if not rows or len({r["segment"] for r in rows}) != 1:
        parser.error("need one continuous aligned segment for the requested serial")
    t = np.array([float(row["reference_s"]) for row in rows])
    if not np.isfinite(t).all() or np.any(np.diff(t) < 0):
        parser.error("invalid reference clock")
    t, indices = np.unique(t, return_index=True)

    def quaternions(prefix):
        q = np.array([[float(r[prefix + k]) for k in "wxyz"] for r in rows])[indices]
        if not np.isfinite(q).all() or np.any(abs(np.linalg.norm(q, axis=1) - 1) > 1e-5):
            parser.error("invalid orientation")
        return q

    try:
        matrix = fit(t, quaternions("imu_"), quaternions("lh_"), args.diagonal)
    except ValueError as exc:
        parser.error(str(exc))
    with args.output.open("x") as stream:
        json.dump({args.serial: matrix.tolist()}, stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    main()
