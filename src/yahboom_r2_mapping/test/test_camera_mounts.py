"""Mount pose precedence: launch argument > calibration file (dual only) > default."""

import pytest
import yaml

from yahboom_r2_mapping.camera_mounts import MOUNT_DEFAULTS, load_calibration, resolve

CALIBRATION = {
    "calibrated": "2026-12-21T16:35:24+0800",
    "cameras": {"d455": {"frame": "d455_link", "x": 0.0926, "y": 0.0534, "z": 0.1846,
                         "roll": -0.0172, "pitch": 0.0882, "yaw": -0.0205}},
}


def test_precedence_per_value():
    mounts = resolve("dual", {("d455", "yaw"): "0.01"}, CALIBRATION)
    assert mounts["d455"]["pose"] == [0.0926, 0.0534, 0.1846, -0.0172, 0.0882, 0.01]
    assert mounts["d455"]["source"] == "calibration + launch argument"
    # astra is not in the file: built-in defaults
    assert mounts["astra"]["pose"] == [float(v) for v in MOUNT_DEFAULTS["dual"]["astra"]]
    assert mounts["astra"]["source"] == "default"


def test_astra_mode_ignores_file():
    mounts = resolve("astra", {}, {"cameras": {"astra": {**CALIBRATION["cameras"]["d455"], "frame": "camera_depth_frame"}}})
    assert mounts["astra"]["pose"] == [float(v) for v in MOUNT_DEFAULTS["astra"]["astra"]]


def test_load_rejects_wrong_frame(tmp_path):
    path = tmp_path / "camera_mounts.yaml"
    bad = {"cameras": {"d455": {**CALIBRATION["cameras"]["d455"], "frame": "d455_color_optical_frame"}}}
    path.write_text(yaml.safe_dump(bad))
    with pytest.raises(ValueError):
        load_calibration(str(path))
    assert load_calibration(str(tmp_path / "missing.yaml")) is None


def test_astra_depth_to_color_from_file_in_dual_only():
    from yahboom_r2_mapping.camera_mounts import ASTRA_DEPTH_TO_COLOR, astra_depth_to_color
    internal = {"child": "camera_color_frame", "x": -0.002, "y": 0.025, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}
    calibration = {"cameras": {"astra": {"frame": "camera_depth_frame", "depth_to_color": internal}}}
    assert astra_depth_to_color("dual", calibration) == {"xyz": [-0.002, 0.025, 0.0], "quat": [0.0, 0.0, 0.0, 1.0],
                                                         "source": "calibration"}
    assert astra_depth_to_color("astra", calibration) is ASTRA_DEPTH_TO_COLOR
    assert astra_depth_to_color("dual", None) is ASTRA_DEPTH_TO_COLOR


def test_load_rejects_wrong_depth_to_color_child(tmp_path):
    path = tmp_path / "camera_mounts.yaml"
    path.write_text(yaml.safe_dump({"cameras": {"astra": {"frame": "camera_depth_frame",
                                                          "depth_to_color": {"child": "camera_color_optical_frame"}}}}))
    with pytest.raises(ValueError):
        load_calibration(str(path))


def test_astra_view_half_fov_from_file(tmp_path):
    from launch import LaunchContext
    from yahboom_r2_mapping.camera_mounts import astra_view_half_fov
    path = tmp_path / "camera_mounts.yaml"
    path.write_text(yaml.safe_dump({"cameras": {"astra": {"frame": "camera_depth_frame", "depth_half_fov_rad": 0.48}}}))
    context = LaunchContext()
    context.launch_configurations["camera_mounts_file"] = str(path)
    assert astra_view_half_fov(context) == (0.48, str(path))
    context.launch_configurations["camera_mode"] = "astra"
    assert astra_view_half_fov(context)[0] is None
    context.launch_configurations.update(camera_mode="dual", camera_mounts_file=str(tmp_path / "none.yaml"))
    assert astra_view_half_fov(context)[0] is None
