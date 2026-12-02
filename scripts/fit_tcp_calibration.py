"""Offline-only bridge from Task 12's saved flange poses to the supplied pivot fit."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from calibrate_tcp_xy import pivot_fit, pose_vector


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("frames", type=Path, nargs=6)
    args = parser.parse_args()
    poses = [pose_vector(path.read_text().splitlines()[0].split()) for path in args.frames]
    fit = pivot_fit(poses)
    reference = json.loads((ROOT / "src/main/resources/tools/PROBEBALL.json").read_text())
    result = {
        "name": "PROBEBALL",
        "accepted": bool(fit.ok),
        "frame": "flange",
        "units": "mm",
        "tcp_xyz_mm": fit.correction.tolist() if fit.ok else None,
        "seat_xyz_in_robot_root_mm": fit.seat.tolist(),
        "residuals_mm": fit.residuals.tolist(),
        "precision_xyz_mm": [float(v) if np.isfinite(v) else None for v in fit.precision],
        "reference": reference,
        "frame_files": [str(path.resolve()) for path in args.frames],
        "applied_to_robot": False,
    }
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("PROBEBALL TCP calibration (flange-relative; mm)")
    print("Seat residuals by pose [mm]:", ", ".join(f"{v:.2f}" for v in fit.residuals))
    print("Fit standard deviations [mm]:", ", ".join(f"{v:.2f}" for v in fit.precision))
    if not fit.ok:
        print("Fit rejected. Check the fixed seat and record larger tilts about different axes.")
        print("Saved result:", args.output)
        return 1
    x, y, z = fit.correction
    print(f"TCP offset from flange [mm]: X = {x:+.2f}, Y = {y:+.2f}, Z = {z:+.2f}")
    print(f"Photo reference Z: {reference['nominal_tcp_z_mm']:.2f} mm (not forced into the fit)")
    print("Saved PROBEBALL geometry:", args.output)
    print("Not applied to the robot. No load parameters were calculated or changed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
