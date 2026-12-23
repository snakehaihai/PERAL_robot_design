#!/usr/bin/env python3
"""Floor coverage of FAST-LIO maps (own metric, NOT the paper's completeness).

The paper compares voxels with a Leica scan that is not published. This script
fits the floor plane and reports the share of 0.1 m floor cells within 3 m of
the start that hold at least one point, and the share of points near the floor.
"""
import argparse

import numpy as np

CELL = 0.1
RADIUS = 3.0


def read_pcd(path):
    """Read x, y, z of a binary PCD whose fields are all 4-byte floats."""
    with open(path, "rb") as handle:
        fields = 0
        while True:
            line = handle.readline().decode("ascii", "replace").split()
            if line[0] == "FIELDS":
                fields = len(line) - 1
            if line[0] == "DATA":
                if line[1] != "binary":
                    raise ValueError("binary PCD expected")
                break
        data = np.frombuffer(handle.read(), dtype=np.float32)
    data = data[: len(data) // fields * fields].reshape(-1, fields)[:, :3]
    return data[np.isfinite(data).all(axis=1)].astype(float)


def count_cells(points):
    """Number of 0.1 m cells in the xy plane that hold a point."""
    ij = np.floor(points[:, :2] / CELL).astype(np.int64)
    return len(np.unique(ij[:, 0] * 100003 + ij[:, 1]))


def floor_plane(points, seed=0):
    """RANSAC plane below the sensor, scored by area and not by points.

    Counting points selects the scan lines on walls when the LiDAR sees little
    floor; counting occupied cells does not.
    """
    near = np.hypot(points[:, 0], points[:, 1]) < 8.0
    cand = points[near & (points[:, 2] < 0.0) & (points[:, 2] > -1.0)]
    rng = np.random.default_rng(seed)
    best, best_count = None, -1
    for _ in range(3000):
        a, b, c = cand[rng.choice(len(cand), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-6:
            continue
        normal = normal / norm * np.sign(normal[2] or 1.0)
        if normal[2] < np.cos(np.radians(5)):
            continue
        count = count_cells(cand[np.abs((cand - a) @ normal) < 0.03])
        if count > best_count:
            best, best_count = (normal, -a @ normal), count
    return best


def floor_coverage(points, plane):
    """Share of the 0.1 m floor cells within RADIUS that hold a point."""
    height = points @ plane[0] + plane[1]
    floor = points[np.abs(height) < 0.05]
    n = int(RADIUS / CELL)
    axis = (np.arange(-n, n) + 0.5) * CELL
    total = np.count_nonzero(np.hypot(*np.meshgrid(axis, axis)) < RADIUS)
    cells = np.unique(np.floor(floor[:, :2] / CELL).astype(int), axis=0)
    inside = np.hypot(*((cells + 0.5) * CELL).T) < RADIUS
    return np.count_nonzero(inside) / total


def metrics(points):
    """Return the floor coverage and related numbers of one map."""
    plane = floor_plane(points)
    height = points @ plane[0] + plane[1]
    radius = np.hypot(points[:, 0], points[:, 1])
    on_floor = radius[np.abs(height) < 0.05]
    return {
        "points": len(points),
        "sensor_height": plane[1],
        "floor_points": int(np.count_nonzero(on_floor < RADIUS)),
        "coverage": floor_coverage(points, plane),
        "plane": plane,
    }


def rest_and_motion(points, sizes, times, start):
    """Coverage of the scans before `start` and of equally many scans in motion."""
    plane = floor_plane(points)
    bounds = np.r_[0, sizes]
    k = int(np.count_nonzero(np.asarray(times) < start))
    if k < 2 or len(sizes) < 3 * k:
        return None
    rest = floor_coverage(points[: bounds[k]], plane)
    moving = [
        floor_coverage(points[bounds[i] : bounds[i + k]], plane)
        for i in range(k, len(sizes) - k + 1)
    ]
    return k, rest, float(np.median(moving)), min(moving), max(moving)


def report(name, points):
    """Print and return the metrics of one map."""
    m = metrics(points)
    print(
        f"{name}: points={m['points']} sensor height={m['sensor_height']:.3f} m "
        f"floor points={m['floor_points']} floor coverage={100 * m['coverage']:.1f}%"
    )
    return m


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("maps", nargs="+", help="name=map.pcd")
    for item in parser.parse_args().maps:
        name, path = item.split("=", 1)
        report(name, read_pcd(path))


if __name__ == "__main__":
    main()
