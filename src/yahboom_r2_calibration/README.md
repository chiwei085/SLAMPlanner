# yahboom_r2_calibration

Camera mount calibration from four A4 sheets on the floor. Camera intrinsics
are taken from each camera's own `camera_info`.

## Setup

1. Print `boards/floor_marker_0.png` .. `floor_marker_3.png` at 100 % and check
   the black square is 180 mm (otherwise pass `marker:=<metres>`).
2. Lay them flat on the car's centre line, FORWARD arrow pointing away from the
   car, corners taped down. Measure each sheet's NEAR line from the front axle.
   Tested layout: ID 0 / 1 / 2 / 3 at 0.40 / 0.80 / 1.60 / 2.00 m
   (D455 uses 0 and 1, Astra uses 2 and 3).

## Run

No other ROS launch may be running (the drivers need the cameras). Motors are not used.

```bash
ros2 launch yahboom_r2_calibration floor_calib.launch.py near:="0.40 0.80 1.60 2.00"
```

This starts both camera drivers (their own device TF only, no mount TF) and
the calibration; everything stops when it finishes.

A window per camera shows the detected sheets. When each camera has collected
its frames the tool prints the mount pose and saves `result.txt`,
`camera_mounts.yaml` and the last images to `calibration/runs/<time>/`
(repo root, git-ignored).

## Use the result

```bash
ros2 run yahboom_r2_calibration apply          # latest run; or: apply calibration/runs/<time>
```

This writes `calibration/camera_mounts.yaml`. `dual_rgbd_cameras.launch.py`
(and so teleop and exploration) reads it in dual mode; an explicit
`d455_x:=...` launch argument still wins. The launch log prints which file and
values it used, and each map's `session.yaml` records them. Cameras missing
from a run keep their applied pose; runs with rms above 1 px need `--force`. Sheets off the centre line: `lateral:="0 0 0 0"` (metres, left +);
other square size: `marker:=0.180`. If a camera reports no images, its driver
crashed at start (the Astra does this occasionally): run again.

Reprojection rms above 1 px usually means a sheet distance is wrong.
