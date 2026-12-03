#!/usr/bin/env python3
"""Solve the four pulley positions from the six cable-measured 3D distances.

Reads the distances produced by calib_pair.py (a JSON file with the six
pair distances) plus the four laser-level pulley heights, projects each 3D
distance to horizontal using the height differences, and reconstructs the (x,y)
positions (closed-form seed + least-squares refine). Outputs the flat `anchors:`
line in slave order (mast1..mast4) for commission_field.py / the yaml.

The x,y frame is arbitrary (the FK is rigid-motion invariant — a rotation or
translation of the anchors just rotates/translates the FK estimate), so this
uses a simple centroid-centred frame; only the relative positions and the z
heights are physical. Re-run commission_field.py afterwards so the workspace
box and SDF follow the new anchors.

numpy is used (this runs on the laptop, not the Pi).
"""
import argparse
import json
import math
import sys

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--results", default="mast_calib_results.json",
                    help="JSON file written by calib_pair.py")
    ap.add_argument("--heights", required=True,
                    help="4 pulley heights [m], slave order mast1..mast4, e.g. '2.41 2.65 2.13 1.84'")
    ap.add_argument("--mirror", action="store_true",
                    help="reflect x -> -x (6 distances can't fix handedness; use this to match the existing yaml frame)")
    args = ap.parse_args()

    z = [float(v) for v in args.heights.split()]
    if len(z) != 4:
        sys.exit("--heights must have 4 values (mast1..mast4)")

    with open(args.results) as f:
        data = json.load(f)
    pairs = data["pairs"]

    # pair name -> (i, j) 0-based, and the mast_position.py-style key
    required = {
        "1-2": (0, 1), "2-3": (1, 2), "3-4": (2, 3),
        "4-1": (3, 0), "1-3": (0, 2), "2-4": (1, 3),
    }
    missing = [k for k in required if k not in pairs]
    if missing:
        sys.exit(f"missing pair distances: {', '.join(missing)} — measure them first")

    # 3D distance -> horizontal distance using the z difference (Pythagoras)
    def hdist(k):
        i, j = required[k]
        d3 = pairs[k]["distance_m"]
        dz = z[i] - z[j]
        h2 = d3 * d3 - dz * dz
        if h2 < -1e-6:
            sys.exit(f"pair {k}: distance {d3:.3f} m is shorter than height diff {abs(dz):.3f} m — inconsistent")
        return math.sqrt(max(0.0, h2))

    # horizontal distances in mast_position.py naming
    d01 = hdist("1-2")  # mast1-mast2
    d12 = hdist("2-3")  # mast2-mast3
    d23 = hdist("3-4")  # mast3-mast4
    d30 = hdist("4-1")  # mast4-mast1
    d02 = hdist("1-3")  # mast1-mast3
    d13 = hdist("2-4")  # mast2-mast4
    target = np.array([d01, d12, d23, d30, d02, d13])
    PAIRS = [(0, 1), (1, 2), (2, 3), (3, 0), (0, 2), (1, 3)]

    # closed-form seed: a0 at origin, a1 on +x, a2 in +y half-plane
    def place(r0, r1):
        x = (d01 * d01 + r0 * r0 - r1 * r1) / (2 * d01)
        yy = r0 * r0 - x * x
        if yy < -1e-9:
            sys.exit("triangle inequality violated — a distance is wrong")
        return x, math.sqrt(max(0.0, yy))

    x2, y2 = place(d02, d12)      # mast3
    x3, y3 = place(d30, d13)      # mast4 (two mirror solutions)
    a3p = np.array([x3, y3]); a3m = np.array([x3, -y3])
    a2 = np.array([x2, y2])
    a3 = a3p if abs(np.linalg.norm(a3p - a2) - d23) <= abs(np.linalg.norm(a3m - a2) - d23) else a3m
    xy = np.array([[0.0, 0.0], [d01, 0.0], [x2, y2], [a3[0], a3[1]]])

    # Gauss-Newton refine with the gauge pinned (mast1 at origin, mast2 on +x) so
    # the under-determined distance system (8 coords, 6 distances, 3 rigid-motion
    # gauge DOFs) is well-posed. The closed-form seed is already exact for
    # consistent distances; this only averages out small measurement noise.
    for _ in range(200):
        res = []; J = []
        for (i, j), t in zip(PAIRS, target):
            d = xy[j] - xy[i]
            dist = float(np.linalg.norm(d))
            if dist < 1e-9:
                continue
            res.append(dist - t)
            row = np.zeros(8)
            u = d / dist
            row[2 * i:2 * i + 2] = -u   # ∂dist/∂point_i = -u
            row[2 * j:2 * j + 2] = u    # ∂dist/∂point_j = +u
            J.append(row)
        res = np.array(res); J = np.array(J)
        if res.size < 3:
            break
        J[:, 0] = J[:, 1] = J[:, 3] = 0.0   # zero gauge columns (mast1 x,y; mast2 y)
        dp, *_ = np.linalg.lstsq(J, -res, rcond=None)
        dp[0] = dp[1] = dp[3] = 0.0         # don't move the gauge coords
        xy = xy + dp.reshape(4, 2)
        if float(np.linalg.norm(dp)) < 1e-9:
            break

    # centroid-centre (translation is FK-invariant, just cosmetic)
    xy = xy - xy.mean(axis=0)
    if args.mirror:
        xy[:, 0] = -xy[:, 0]

    # final fit residual
    fit = [float(np.linalg.norm(xy[j] - xy[i])) for (i, j) in PAIRS]
    print("pair     measured_h   fitted_h   resid")
    for (i, j), t, f in zip(PAIRS, target, fit):
        key = [k for k, v in required.items() if v == (i, j)][0]
        print(f"  {key}    {t:8.3f}  {f:8.3f}  {f - t:+7.3f}")

    anchors = []
    for (x, y), zi in zip(xy, z):
        anchors += [f"{x:.4f}", f"{y:.4f}", f"{zi:.4f}"]
    print("\nanchors (slave order mast1..mast4):")
    print(f"  anchors: [{', '.join(anchors)}]")


if __name__ == "__main__":
    main()
