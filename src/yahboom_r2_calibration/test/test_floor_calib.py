"""Round trip: project floor sheets through a known mount, solve it back."""

import cv2
import numpy as np

from yahboom_r2_calibration.floor_calib import FRONT_AXLE_X, marker_corners_base, solve_mount, xyz_rpy


def rpy_matrix(r, p, y):
    return cv2.Rodrigues(np.array([0.0, 0.0, y]))[0] @ cv2.Rodrigues(np.array([0.0, p, 0.0]))[0] @ cv2.Rodrigues(
        np.array([r, 0.0, 0.0]))[0]


def test_solve_mount_recovers_known_pose():
    truth = (0.095, 0.05, 0.18, -0.015, 0.09, -0.02)
    T_base_mount = np.eye(4)
    T_base_mount[:3, :3] = rpy_matrix(*truth[3:])
    T_base_mount[:3, 3] = truth[:3]
    # mount (x forward) -> optical (z forward), with a lateral lens offset like the D455 colour sensor
    T_mount_optical = np.eye(4)
    T_mount_optical[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    T_mount_optical[:3, 3] = [0.0, -0.059, 0.0]
    K = np.array([[379.0, 0, 315.0], [0, 378.0, 243.0], [0, 0, 1]])
    D = np.array([-0.057, 0.065, 0.0, -0.001, -0.02])
    obj = np.vstack([marker_corners_base(FRONT_AXLE_X + d, 0.0, 0.18) for d in (0.40, 0.80)])

    T_optical_base = np.linalg.inv(T_base_mount @ T_mount_optical)
    rv = cv2.Rodrigues(T_optical_base[:3, :3])[0]
    px = cv2.projectPoints(obj, rv, T_optical_base[:3, 3], K, D)[0].reshape(-1, 2)
    assert (px > 0).all() and (px[:, 0] < 640).all() and (px[:, 1] < 480).all()

    T, rms = solve_mount(px, K, D, obj, T_mount_optical)
    assert rms < 1e-3
    np.testing.assert_allclose(xyz_rpy(T), truth, atol=1e-5)


def test_depth_half_fov_ignores_border_without_depth():
    from yahboom_r2_calibration.floor_calib import depth_half_fov
    frame = np.full((480, 640), 1500, np.uint16)
    frame[:, 604:] = 0  # registered depth: right border the depth sensor does not cover
    frame[100:200, 300:310] = 0  # a hole inside the image must not matter
    left, right = depth_half_fov([frame] * 3, fx=545.0, cx=319.7)
    assert np.isclose(left, np.arctan((319.7 + 0.5) / 545.0))
    assert np.isclose(right, np.arctan((603.5 - 319.7) / 545.0))
