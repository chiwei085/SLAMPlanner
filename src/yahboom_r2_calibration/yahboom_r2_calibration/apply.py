"""Make a calibration run the one mapping and teleop use.

    ros2 run yahboom_r2_calibration apply            # the latest run
    ros2 run yahboom_r2_calibration apply <run dir>

Copies the run's camera poses into <calib-dir>/camera_mounts.yaml, which
dual_rgbd_cameras.launch.py reads. Cameras missing from the run keep their
currently applied pose.
"""

import argparse
import glob
import os
import time

import yaml

from yahboom_r2_calibration.floor_calib import CALIB_DIR, POSE_AXES

MAX_RMS_PX = 1.0


def latest_run(calib_dir):
    runs = sorted(d for d in glob.glob(os.path.join(calib_dir, "runs", "*"))
                  if os.path.isfile(os.path.join(d, "camera_mounts.yaml")))
    if not runs:
        raise SystemExit(f"no calibration run with camera_mounts.yaml under {calib_dir}/runs")
    return runs[-1]


def merge(active, run, source, applied):
    """New active file contents: the run's cameras replace those in `active`."""
    cameras = dict((active or {}).get("cameras") or {})
    cameras.update(run["cameras"])
    return {"calibrated": run["calibrated"], "applied": applied, "source": source,
            "sheets": run.get("sheets"), "cameras": cameras}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run", nargs="?", help="run directory (default: the latest)")
    p.add_argument("--calib-dir", default=CALIB_DIR)
    p.add_argument("--force", action="store_true", help=f"apply even if a reprojection rms exceeds {MAX_RMS_PX} px")
    args = p.parse_args(argv)

    run_dir = os.path.abspath(args.run or latest_run(args.calib_dir))
    with open(os.path.join(run_dir, "camera_mounts.yaml")) as f:
        run = yaml.safe_load(f)
    bad = {n: c["reprojection_rms_px"] for n, c in run["cameras"].items() if c["reprojection_rms_px"] > MAX_RMS_PX}
    if bad and not args.force:
        raise SystemExit(f"{run_dir}: reprojection rms {bad} px > {MAX_RMS_PX}; check the sheet distances "
                         "or pass --force")

    target = os.path.join(args.calib_dir, "camera_mounts.yaml")
    active = None
    if os.path.isfile(target):
        with open(target) as f:
            active = yaml.safe_load(f)
    merged = merge(active, run, run_dir, time.strftime("%Y-%m-%dT%H:%M:%S%z"))
    tmp = target + ".tmp"
    with open(tmp, "w") as f:
        yaml.safe_dump(merged, f, sort_keys=False)
    os.replace(tmp, target)  # mapping never sees a half-written file

    print(f"applied {run_dir} -> {target}")
    old = (active or {}).get("cameras") or {}
    for name, cam in merged["cameras"].items():
        was = old.get(name)
        diff = "" if was is None else "  (was " + " ".join(f"{a}={was[a]:.4f}" for a in POSE_AXES) + ")"
        print(f"  {name}: " + " ".join(f"{a}={cam[a]:.4f}" for a in POSE_AXES) + diff)
    print("next mapping/teleop launch uses these poses")


if __name__ == "__main__":
    main()
