#!/usr/bin/env python3
"""Check the results against the criterion fixed before the first run."""
import argparse
import os
import sys

import numpy as np

import map_metrics
import tracking_error

# mean and peak (m) digitised from the error curves of Figs. 3 and 4 of the paper
PAPER = {"fig8": (0.052, 0.119), "oval": (0.021, 0.092), "circle": (0.026, 0.054)}
CHECKS = []


def check(name, passed):
    """Print and store one check."""
    CHECKS.append(bool(passed))
    print(f"[demo] {name}: {'PASS' if passed else 'FAIL'}")


def bundled(folder):
    """C1, C2: the recordings of the 25 cm robot, i.e. the data of Figs. 3 and 4."""
    results = {}
    for kind, (mean, peak) in PAPER.items():
        r = tracking_error.summary(os.path.join(folder, kind, "odom.csv"), kind)
        results[kind] = r
        print(
            f"  {kind:6s} mean {r['mean']:.4f} m moving, {r['mean_all']:.4f} m whole file "
            f"(paper figure {mean:.3f}); peak {r['peak']:.4f} m (paper {peak:.3f})"
        )
    check(
        "C1 recordings match Figs. 3 and 4",
        all(
            abs(results[k]["mean"] - m) <= 0.015 and abs(results[k]["peak"] - p) <= 0.03
            for k, (m, p) in PAPER.items()
        ),
    )
    check("C2 figure-8 mean <= 0.10 m (Table I)", results["fig8"]["mean"] <= 0.10)


def closed_loop(out):
    """C6: own kinematic simulation of both controllers."""
    good = []
    for robot in ("16cm", "25cm"):
        for kind in PAPER:
            for tag in ("1.0_0.0", "0.9_0.2"):
                path = os.path.join(out, f"cl_{robot}_{kind}_{tag}.csv")
                r = tracking_error.summary(path, kind)
                ref = tracking_error.reference(kind)
                lap = np.sum(np.hypot(*np.diff(ref, axis=0).T))
                good.append(r["mean"] <= 0.10 and r["length"] >= 0.9 * lap)
                print(
                    f"  {robot} {kind:6s} gain_lag={tag} mean {r['mean']:.4f} m "
                    f"peak {r['peak']:.4f} m path {r['length']:.2f} of {lap:.2f} m"
                )
    check("C6 closed loop mean <= 0.10 m", all(good))


def lio_difference(out, data, run):
    """Mean distance between our FAST-LIO poses and the recorded /odom."""
    mine = np.loadtxt(os.path.join(out, f"lio_{run}.csv"), delimiter=",", skiprows=1)
    rec = np.genfromtxt(
        os.path.join(data, run, "odom.csv"), delimiter=",", names=True, deletechars=""
    )
    stamp = rec["header.stamp.sec"] + rec["header.stamp.nanosec"] * 1e-9
    first, last = max(stamp[0], mine[0, 0]), min(stamp[-1], mine[-1, 0])
    use = (mine[:, 0] >= first) & (mine[:, 0] <= last)
    diff = [
        np.interp(mine[use, 0], stamp, rec[f"pose.pose.position.{a}"]) - mine[use, i]
        for i, a in ((1, "x"), (2, "y"))
    ]
    dist = np.hypot(*diff)
    print(
        f"  {run}: {len(mine)} poses, {use.sum()} compared over {last - first:.1f} s, "
        f"mean {dist.mean():.4f} m, max {dist.max():.4f} m"
    )
    return dist.mean() if use.sum() > 100 else np.inf


def rest_motion(out, run):
    """Own control: same robot and number of scans, at rest and in motion."""
    points = np.load(os.path.join(out, f"lio_{run}.npy")).astype(float)
    sizes = np.loadtxt(os.path.join(out, f"lio_{run}.npy.sizes.csv"), delimiter=",")
    pose = np.loadtxt(os.path.join(out, f"lio_{run}.csv"), delimiter=",", skiprows=1)
    away = np.hypot(*(pose[:, 1:3] - pose[0, 1:3]).T) > 0.05
    r = map_metrics.rest_and_motion(
        points, sizes[:, 1].astype(int), sizes[:, 0], pose[np.argmax(away), 0]
    )
    if r:
        print(
            f"  {run}: floor coverage of {r[0]} scans at rest {100 * r[1]:.1f}%, "
            f"in motion median {100 * r[2]:.1f}% ({100 * r[3]:.1f}-{100 * r[4]:.1f}%)"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True)
    parser.add_argument("--data", required=True)
    parser.add_argument("--recordings", required=True)
    args = parser.parse_args()
    bundled(args.recordings)
    have = all(
        os.path.exists(os.path.join(args.out, f"lio_{r}.npy"))
        for r in ("haloball_fig8", "car_fig8")
    )
    if have:
        means = {}
        for run in ("haloball_fig8", "car_fig8"):
            r = tracking_error.summary(os.path.join(args.data, run, "odom.csv"), "fig8")
            means[run] = r["mean"]
            print(f"  {run}: mean {r['mean']:.4f} m to the repo's figure-8")
        check("C3 PERAL below Mecanum in the 2026 runs", means["haloball_fig8"] < means["car_fig8"])
        diffs = [lio_difference(args.out, args.data, r) for r in means]
        check("C4 FAST-LIO within 0.05 m of the recorded odometry", max(diffs) <= 0.05)
        for run in means:
            map_metrics.report(
                f"  authors' map {run}",
                map_metrics.read_pcd(os.path.join(args.data, run, "map.pcd")),
            )
        ours = [
            map_metrics.report(
                f"  our map {r}", np.load(os.path.join(args.out, f"lio_{r}.npy")).astype(float)
            )["coverage"]
            for r in means
        ]
        for run in means:
            rest_motion(args.out, run)
        check("C5 floor coverage PERAL > Mecanum (own metric)", ours[0] > ours[1])
    else:
        print("[demo] C3-C5 not evaluated: no bags")
    closed_loop(args.out)
    print(f"[demo] {sum(CHECKS)} of {len(CHECKS)} checks passed")
    note = "" if have else " (without the bags: C3-C5 not evaluated)"
    print(f"[demo] RESULT: {'PASS' if all(CHECKS) else 'FAIL'}{note}")
    return 0 if all(CHECKS) else 1


if __name__ == "__main__":
    sys.exit(main())
