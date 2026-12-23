#!/usr/bin/env python3
"""Tracking error of recorded odometry against the reference curves of the repo.

The curves are those of trajectory_publisher.cpp (circle R = 0.5 m and oval
1 x 2 m, both centred at (0, 0.5) and turned by -1.57 rad; figure-8
x = sin a, y = sin a cos a). The error is the distance from every recorded
position to the nearest point of the curve, without any alignment.
"""
import argparse
import csv

import numpy as np

ROTATION = -1.57


def reference(kind, points=20000):
    """Return the closed reference curve as an (N, 2) array."""
    a = np.linspace(0.0, 2.0 * np.pi, points)
    if kind == "fig8":
        return np.c_[np.sin(a), np.sin(a) * np.cos(a)]
    major, minor = (0.5, 0.5) if kind == "circle" else (0.5, 1.0)
    x, y = major * np.cos(a), minor * np.sin(a)
    c, s = np.cos(ROTATION), np.sin(ROTATION)
    return np.c_[x * c - y * s, x * s + y * c + 0.5]


def read_xy(path):
    """Return times (s) and positions of an odometry CSV."""
    with open(path, newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    x_key = next(k for k in rows[0] if k.endswith("position.x"))
    y_key = next(k for k in rows[0] if k.endswith("position.y"))
    t_key = next(iter(rows[0]))
    t = np.array([float(r[t_key]) for r in rows])
    xy = np.array([[float(r[x_key]), float(r[y_key])] for r in rows])
    if t[0] > 1e12:
        t = t * 1e-9
    return t - t[0], xy


def moving_window(t, xy, distance=0.05):
    """Slice from the first to the last time the robot leaves its rest poses."""
    start = np.argmax(np.hypot(*(xy - xy[0]).T) > distance)
    away = np.hypot(*(xy - xy[-1]).T) > distance
    end = len(xy) - np.argmax(away[::-1])
    return slice(max(start - 1, 0), min(end + 1, len(xy)))


def errors(xy, kind):
    """Distance of every position to the reference curve."""
    ref = reference(kind)
    return np.array([np.min(np.hypot(*(ref - p).T)) for p in xy])


def summary(path, kind):
    """Evaluate one CSV; returns a dictionary of numbers."""
    t, xy = read_xy(path)
    err = errors(xy, kind)
    win = moving_window(t, xy)
    length = np.sum(np.hypot(*np.diff(xy[win], axis=0).T))
    return {
        "samples": len(xy),
        "seconds": t[-1],
        "mean_all": err.mean(),
        "mean": err[win].mean(),
        "rmse": np.sqrt(np.mean(err[win] ** 2)),
        "peak": err[win].max(),
        "speed": length / max(t[win][-1] - t[win][0], 1e-9),
        "length": length,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", help="kind=path.csv")
    for item in parser.parse_args().runs:
        kind, path = item.split("=", 1)
        r = summary(path, kind)
        print(
            f"{kind:7s} n={r['samples']:5d} {r['seconds']:6.1f}s "
            f"mean={r['mean']:.4f} rmse={r['rmse']:.4f} peak={r['peak']:.4f} "
            f"whole-file mean={r['mean_all']:.4f} length={r['length']:.2f}m "
            f"speed={r['speed']:.3f}m/s  {path}"
        )


if __name__ == "__main__":
    main()
