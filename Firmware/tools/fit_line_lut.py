#!/usr/bin/env python3
"""Build the 9-point line LUT (measured centroid -> true offset) from a sweep.

Procedure (README section "Line LUT"): put the robot on a jig, slide a strip of
the 26 mm line sideways to known offsets (e.g. every 2 mm from -34 to +34 mm),
at each offset record ~2 s of 'TELEM 100 LINE' and note the true offset.
Write a CSV with two columns:  true_mm,e_raw_mm   (e_raw = mean of e_raw column)
or pass several logs as  offset=path  pairs:

  python fit_line_lut.py points.csv
  python fit_line_lut.py -12=logs/m12.csv -10=logs/m10.csv ... 12=logs/p12.csv

Prints SET lut0..lut8 commands (then send SAVE).
"""
import sys

import numpy as np

LUT_X = np.linspace(-34.0, 34.0, 9)  # must match LINE_LUT_POINTS / LINE_LUT_STEP_MM


def mean_e_raw(path: str) -> float:
    cols, vals = None, []
    with open(path, encoding="ascii", errors="replace") as f:
        for line in f:
            if line.startswith("#H,L,"):
                cols = line.strip().split(",")[2:]
            elif line.startswith("L,") and cols:
                p = line.strip().split(",")[1:]
                if len(p) == len(cols):
                    vals.append(float(p[cols.index("e_raw_cmm")]) / 100.0)
    if not vals:
        raise SystemExit(f"no L-profile rows in {path}")
    return float(np.mean(vals))


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    pts = []
    if len(sys.argv) == 2 and "=" not in sys.argv[1]:
        for line in open(sys.argv[1], encoding="ascii"):
            if line.strip() and not line.startswith(("#", "true")):
                t, m = line.split(",")[:2]
                pts.append((float(m), float(t)))
    else:
        for arg in sys.argv[1:]:
            off, path = arg.split("=", 1)
            pts.append((mean_e_raw(path), float(off)))
    pts.sort()
    meas = np.array([p[0] for p in pts])
    true = np.array([p[1] for p in pts])
    if np.any(np.diff(meas) <= 0):
        raise SystemExit("measured centroid is not monotonic: check the sweep / calibration")
    # LUT holds the true offset at each measured abscissa; extrapolate with slope 1.
    lut = np.interp(LUT_X, meas, true)
    lut = np.where(LUT_X < meas[0], true[0] + (LUT_X - meas[0]), lut)
    lut = np.where(LUT_X > meas[-1], true[-1] + (LUT_X - meas[-1]), lut)
    resid = np.interp(meas, LUT_X, lut) - true
    print(f"# {len(pts)} points, residual after LUT: max {np.max(np.abs(resid)):.2f} mm")
    print(f"# raw centroid error before LUT: max {np.max(np.abs(meas - true)):.2f} mm")
    for i, v in enumerate(lut):
        print(f"SET lut{i} {v:.3f}")
    print("SAVE")


if __name__ == "__main__":
    main()
