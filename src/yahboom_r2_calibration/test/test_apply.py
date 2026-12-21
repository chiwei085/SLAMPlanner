"""apply: the run's cameras replace the applied ones; other cameras are kept."""

from yahboom_r2_calibration.apply import merge

POSE = {"frame": "d455_link", "x": 0.09, "y": 0.05, "z": 0.18, "roll": 0.0, "pitch": 0.09, "yaw": -0.02,
        "reprojection_rms_px": 0.7}


def test_merge_keeps_cameras_not_in_run():
    active = {"cameras": {"astra": {**POSE, "frame": "camera_depth_frame"}, "d455": {**POSE, "x": 0.5}}}
    run = {"calibrated": "t1", "cameras": {"d455": POSE}}
    merged = merge(active, run, "runs/x", "t2")
    assert merged["cameras"]["d455"] == POSE
    assert merged["cameras"]["astra"]["frame"] == "camera_depth_frame"
    assert merged["calibrated"] == "t1" and merged["applied"] == "t2" and merged["source"] == "runs/x"


def test_merge_without_active_file():
    assert merge(None, {"calibrated": "t", "cameras": {"d455": POSE}}, "r", "a")["cameras"] == {"d455": POSE}
