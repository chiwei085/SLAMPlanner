"""Camera mount poses (base_link -> camera body) used by dual_rgbd_cameras.launch.py.

Each value comes from, in order: its launch argument (astra_x:=...), the
calibration file (dual mode only), MOUNT_DEFAULTS. The calibration file is
written by yahboom_r2_calibration (`ros2 run yahboom_r2_calibration apply`);
the two packages share only its format:

    calibrated: <time>          applied: <time>          source: <run dir>
    cameras:
      d455: {frame: d455_link, x: .., y: .., z: .., roll: .., pitch: .., yaw: ..}
      astra: {frame: camera_depth_frame, ...,
              depth_to_color: {child: camera_color_frame, x: .., y: .., z: .., qx: .., qy: .., qz: .., qw: ..},
              depth_half_fov_rad: ..}   # registered depth's measured half field of view (explorer views)

The Astra's depth -> colour transform is published here, not by its driver;
in dual mode it comes from the file when present (read from the device at
calibration), else ASTRA_DEPTH_TO_COLOR.
"""

import os

import yaml
from launch.substitutions import LaunchConfiguration

POSE_AXES = ("x", "y", "z", "roll", "pitch", "yaw")
MOUNT_FRAMES = {"astra": "camera_depth_frame", "d455": "d455_link"}
DEFAULT_MOUNTS_FILE = os.path.expanduser("~/SLAMPlanner/calibration/camera_mounts.yaml")

# Per-mode mount defaults, (x, y, z, roll, pitch, yaw) relative to base_link.
#
# dual -- x: ruler, both bodies centred 2 cm behind the
# front axle (URDF x=0.1192 -> 0.099). pitch and z: floor plane fitted in each
# camera's own depth frame (RANSAC on bottom image rows), which
# beats the ruler and the uncalibrated D455 IMU. z = optical
# centre height above floor minus base_link's 0.0215. y: the TF root is not
# the body centre -- Astra depth lens sits 2.5 cm right of its centred RGB
# lens; d455_link is the left IR lens, half the 95 mm baseline left.
# Roll measured < 1 deg, left at 0 (Astra; D455 see below).
#
# astra -- the original low mount: URDF camera_joint pose.
MOUNT_DEFAULTS = {
    "dual": {
        "astra": ("0.099", "-0.025", "0.870", "0", "0.165", "0"),
        # Floor fit: 0.193 m high, 5.7 deg down, 1.7 deg roll.
        "d455": ("0.099", "0.0475", "0.1712", "-0.030", "0.099", "0"),
    },
    "astra": {
        "astra": ("0.095117", "0", "0.09955", "0", "0.0057171", "0"),
    },
}


# Astra Pro Plus factory depth -> colour extrinsics, as its driver reports them (used without a calibration file).
ASTRA_DEPTH_TO_COLOR = {
    "xyz": [-0.002165860891342163, 0.025120487213134767, 0.00009495562314987182],
    "quat": [-0.0008345809765160083, -0.00009292588947573677, -0.0009316844516433775, 0.9999992251396179],
    "source": "default",
}
ASTRA_COLOR_FRAME = "camera_color_frame"


def load_calibration(path):
    """The calibration file's contents, or None if there is no file."""
    if not path or not os.path.isfile(path):
        return None
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    for camera, entry in (data.get("cameras") or {}).items():
        expected = MOUNT_FRAMES.get(camera)
        if expected and entry.get("frame") != expected:
            # A pose of another frame would silently shift the camera by the frame offset.
            raise ValueError(f"{path}: {camera} pose is for frame {entry.get('frame')!r}, expected {expected!r}")
    internal = ((data.get("cameras") or {}).get("astra") or {}).get("depth_to_color")
    if internal is not None and internal.get("child") != ASTRA_COLOR_FRAME:
        raise ValueError(f"{path}: astra depth_to_color is for {internal.get('child')!r}, expected {ASTRA_COLOR_FRAME!r}")
    return data


def resolve(mode, overrides, calibration):
    """{camera: {"pose": [x, y, z, roll, pitch, yaw], "source": str}} for the cameras of `mode`.

    overrides maps (camera, axis) to a launch argument string; empty means unset.
    """
    cameras = (calibration or {}).get("cameras") or {}
    resolved = {}
    for camera, default in MOUNT_DEFAULTS[mode].items():
        entry = cameras.get(camera) if mode == "dual" else None
        pose, sources = [], []
        for axis, fallback in zip(POSE_AXES, default):
            if overrides.get((camera, axis)):
                value, source = overrides[(camera, axis)], "launch argument"
            elif entry is not None:
                value, source = entry[axis], "calibration"
            else:
                value, source = fallback, "default"
            pose.append(float(value))
            if source not in sources:
                sources.append(source)
        resolved[camera] = {"pose": pose, "source": " + ".join(sources)}
    return resolved


def astra_depth_to_color(mode, calibration):
    """{"xyz": [..], "quat": [x, y, z, w], "source": str} for camera_depth_frame -> camera_color_frame."""
    entry = (((calibration or {}).get("cameras") or {}).get("astra") or {}).get("depth_to_color")
    if mode != "dual" or entry is None:
        return ASTRA_DEPTH_TO_COLOR
    return {"xyz": [float(entry[k]) for k in ("x", "y", "z")],
            "quat": [float(entry[k]) for k in ("qx", "qy", "qz", "qw")], "source": "calibration"}


def resolve_from_context(context, mode):
    """resolve() with this launch's arguments; also returns the file path and its contents."""
    path = LaunchConfiguration("camera_mounts_file", default=DEFAULT_MOUNTS_FILE).perform(context)
    overrides = {
        (camera, axis): LaunchConfiguration(f"{camera}_{axis}", default="").perform(context)
        for camera in MOUNT_FRAMES
        for axis in POSE_AXES
    }
    calibration = load_calibration(path)
    return resolve(mode, overrides, calibration), path, calibration


def astra_view_half_fov(context):
    """(half field of view in rad or None, file path): the Astra registered depth's
    calibrated half FOV, used by the explorer in dual mode instead of camera_info."""
    mode = LaunchConfiguration("camera_mode", default="dual").perform(context)
    path = LaunchConfiguration("camera_mounts_file", default=DEFAULT_MOUNTS_FILE).perform(context)
    calibration = load_calibration(path)
    if mode != "dual" or calibration is None:
        return None, path
    value = ((calibration.get("cameras") or {}).get("astra") or {}).get("depth_half_fov_rad")
    return (None if value is None else float(value)), path


def session_record(context, mode):
    """What session.yaml stores about the mounts a mapping run used."""
    resolved, path, calibration = resolve_from_context(context, mode)
    record = {"cameras": resolved, "astra_depth_to_color": astra_depth_to_color(mode, calibration)}
    if calibration is not None and mode == "dual":
        record.update(file=path, calibrated=calibration.get("calibrated"), applied=calibration.get("applied"))
    return record
