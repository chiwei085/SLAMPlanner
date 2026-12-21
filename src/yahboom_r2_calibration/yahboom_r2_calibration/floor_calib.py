"""Camera mount calibration from ArUco sheets laid flat on the floor.

Each camera sees two sheets (boards/floor_marker_<id>.png) placed on the car's
centre line at known distances ahead of the front axle. The camera's own
intrinsics (camera_info) are used as given. PnP gives the colour optical frame
in base_link; the camera-internal mount -> optical transform (driver/factory
TF) turns that into the mount pose the launch file takes. The current mount TF
is not read.
"""

import argparse
import os
import sys
import time

import cv2
import numpy as np
import yaml

# base_link geometry from yahboomcar_R2.urdf.xacro: front steer joints at
# x=0.11922; base_footprint (floor) -> base_link z=0.0215.
FRONT_AXLE_X = 0.11922
FLOOR_Z = -0.0215
DICT = cv2.aruco.DICT_4X4_50
POSE_AXES = ("x", "y", "z", "roll", "pitch", "yaw")
# Same place as planner-log: inside the repo, git-ignored.
CALIB_DIR = os.path.expanduser("~/SLAMPlanner/calibration")

CAMERAS = {
    "d455": {
        "image": "/realsense/d455/color/image_raw",
        "info": "/realsense/d455/color/camera_info",
        "mount": "d455_link",
        "ids": (0, 1),
    },
    "astra": {
        "image": "/camera/color/image_raw",
        "info": "/camera/color/camera_info",
        "mount": "camera_depth_frame",
        "ids": (2, 3),
        # The mapping launch publishes the Astra's internal TF itself (driver
        # publish_tf is off there), so record the device's depth -> colour transform.
        "depth_to_color": ("camera_color_frame", "camera_color_optical_frame"),
        # Registered depth: its valid columns give the field of view the explorer plans views with.
        "depth": ("/camera/depth/image_raw", "/camera/depth/camera_info"),
    },
}
# colour frame -> colour optical frame the mapping launch hardcodes (x fwd -> z fwd).
OPTICAL_QUAT = (-0.5, 0.5, -0.5, 0.5)


def marker_corners_base(near_x, lateral_y, size):
    """Corners in base_link, in ArUco order TL TR BR BL.

    The sheet's printed top (FAR) points forward and its left side is +y, so
    TL is far-left and BR near-right. near_x is the near edge in base_link.
    """
    far_x, h = near_x + size, size / 2
    return np.array(
        [
            [far_x, lateral_y + h, FLOOR_Z],
            [far_x, lateral_y - h, FLOOR_Z],
            [near_x, lateral_y - h, FLOOR_Z],
            [near_x, lateral_y + h, FLOOR_Z],
        ]
    )


def solve_mount(corners_px, K, D, obj_base, T_mount_optical):
    """Mount pose in base_link (4x4) and reprojection RMS (px).

    corners_px: Nx2 detected corners, obj_base: Nx3 matching base_link points.
    """
    img = corners_px.reshape(-1, 1, 2).astype(np.float64)
    obj = obj_base.reshape(-1, 1, 3).astype(np.float64)
    ok, rv, tv = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        raise RuntimeError("solvePnP failed")
    rv, tv = cv2.solvePnPRefineLM(obj, img, K, D, rv, tv)
    proj = cv2.projectPoints(obj, rv, tv, K, D)[0].reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((proj - corners_px.reshape(-1, 2)) ** 2, axis=1))))
    T_optical_base = np.eye(4)
    T_optical_base[:3, :3] = cv2.Rodrigues(rv)[0]
    T_optical_base[:3, 3] = tv.ravel()
    return np.linalg.inv(T_optical_base) @ np.linalg.inv(T_mount_optical), rms


def depth_half_fov(depth_frames, fx, cx, min_valid=0.05):
    """(left, right) half field of view (rad) actually covered by depth.

    A column counts if at least min_valid of its pixels have depth in the
    median frame. Registered depth leaves a border the depth sensor cannot see.
    """
    stack = np.asarray(depth_frames, dtype=np.float32)
    stack[stack == 0] = np.nan
    with np.errstate(all="ignore"):
        valid = ~np.isnan(np.nanmedian(stack, axis=0))
    cols = np.nonzero(valid.mean(axis=0) >= min_valid)[0]
    if len(cols) == 0:
        raise RuntimeError("no depth")
    # pixel edges, not centres: column c spans c-0.5 .. c+0.5
    return float(np.arctan((cx - (cols[0] - 0.5)) / fx)), float(np.arctan((cols[-1] + 0.5 - cx) / fx))


def xyz_rpy(T):
    """x, y, z, roll, pitch, yaw with R = Rz(yaw) Ry(pitch) Rx(roll), as tf2_ros
    static_transform_publisher takes them."""
    R = T[:3, :3]
    return (
        *T[:3, 3],
        float(np.arctan2(R[2, 1], R[2, 2])),
        float(-np.arcsin(np.clip(R[2, 0], -1, 1))),
        float(np.arctan2(R[1, 0], R[0, 0])),
    )


def transform_to_matrix(tf):
    q, t = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument(
        "--near",
        type=float,
        nargs=4,
        required=True,
        metavar=("ID0", "ID1", "ID2", "ID3"),
        help="near-edge line of each sheet, metres ahead of the front axle",
    )
    p.add_argument(
        "--lateral",
        type=float,
        nargs=4,
        default=[0.0] * 4,
        metavar=("ID0", "ID1", "ID2", "ID3"),
        help="sheet centre left of the car centre line, metres (default 0)",
    )
    p.add_argument("--marker", type=float, default=0.180, help="measured black square edge, metres")
    p.add_argument("--frames", type=int, default=15, help="frames to average per camera")
    p.add_argument("--timeout", type=float, default=60.0, help="seconds to wait for all sheets")
    p.add_argument("--calib-dir", default=CALIB_DIR, help="results go to <calib-dir>/runs/<time>/")
    p.add_argument("--no-window", action="store_true", help="do not open the live view")
    return p.parse_args(argv)


def main(argv=None):
    import rclpy
    import tf2_ros
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    from rclpy.utilities import remove_ros_args

    # launch_ros appends --ros-args ...
    args = parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    show = not args.no_window and bool(os.environ.get("DISPLAY"))
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICT))
    subpix = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 50, 0.01)

    rclpy.init()
    node = rclpy.create_node("floor_calib")
    bridge = CvBridge()
    tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buffer, node)
    latest, infos = {}, {}
    for name, cam in CAMERAS.items():
        node.create_subscription(
            Image, cam["image"], lambda m, n=name: latest.__setitem__(n, m), qos_profile_sensor_data
        )
        node.create_subscription(
            CameraInfo, cam["info"], lambda m, n=name: infos.setdefault(n, m), qos_profile_sensor_data
        )

    depth_frames, depth_infos = {}, {}
    for name, cam in CAMERAS.items():
        if "depth" in cam:
            depth_frames[name] = []
            node.create_subscription(
                Image, cam["depth"][0],
                lambda m, n=name: depth_frames[n].append(bridge.imgmsg_to_cv2(m, "passthrough"))
                if len(depth_frames[n]) < args.frames else None, qos_profile_sensor_data)
            node.create_subscription(
                CameraInfo, cam["depth"][1], lambda m, n=name: depth_infos.setdefault(n, m), qos_profile_sensor_data)

    samples = {name: {i: [] for i in cam["ids"]} for name, cam in CAMERAS.items()}
    last_gray = {}

    def complete(name):
        return all(len(v) >= args.frames for v in samples[name].values())

    print("Waiting for both cameras to see their sheets "
          + ", ".join(f"{n}: ids {c['ids']}" for n, c in CAMERAS.items()))
    deadline = time.time() + args.timeout
    try:
        while not all(complete(n) for n in CAMERAS) and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            views = []
            for name, cam in CAMERAS.items():
                msg = latest.pop(name, None)
                if msg is None:
                    continue
                gray = bridge.imgmsg_to_cv2(msg, "mono8")
                last_gray[name] = gray
                corners, ids, _ = detector.detectMarkers(gray)
                seen = {}
                for c, i in zip(corners, [] if ids is None else ids.ravel()):
                    if int(i) in samples[name]:
                        cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), subpix)
                        seen[int(i)] = c.reshape(4, 2)
                # Only frames that show every sheet of this camera count, so all ids average the same moments.
                if len(seen) == len(cam["ids"]) and not complete(name):
                    for i, c in seen.items():
                        samples[name][i].append(c)
                if show:
                    vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                    cv2.aruco.drawDetectedMarkers(vis, corners, ids)
                    n = len(samples[name][cam["ids"][0]])
                    ok = len(seen) == len(cam["ids"])
                    text = f"{name}: sees {sorted(seen)} of {list(cam['ids'])}  {n}/{args.frames}"
                    cv2.putText(vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                                (0, 200, 0) if ok else (0, 0, 255), 2)
                    views.append((name, vis))
            for name, vis in views:
                cv2.imshow(f"floor_calib {name}", vis)
            if show:
                cv2.waitKey(1)

        stamp = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        out = os.path.join(args.calib_dir, "runs", time.strftime("%Y%m%d_%H%M%S"))
        os.makedirs(out)
        report = [f"near {args.near} lateral {args.lateral} marker {args.marker}"]
        launch_args = []
        mounts = {"calibrated": stamp, "method": "floor_calib",
                  "sheets": {"near": args.near, "lateral": args.lateral, "marker": args.marker}, "cameras": {}}
        for name, cam in CAMERAS.items():
            counts = {i: len(v) for i, v in samples[name].items()}
            if name not in last_gray:
                report.append(f"{name}: FAILED, no images on {cam['image']}; is the driver running? "
                              "(the Astra driver sometimes crashes at start: run again)")
                continue
            if not complete(name):
                report.append(f"{name}: FAILED, frames with all sheets {counts}; move the sheets into view")
                continue
            info = infos[name]
            K = np.array(info.k).reshape(3, 3)
            D = np.array(info.d)
            T_mount_optical = transform_to_matrix(
                tf_buffer.lookup_transform(cam["mount"], info.header.frame_id, rclpy.time.Time(),
                                           rclpy.duration.Duration(seconds=2.0)))
            px = np.vstack([np.median(samples[name][i], axis=0) for i in cam["ids"]])
            jitter = max(float(np.std(samples[name][i], axis=0).max()) for i in cam["ids"])
            obj = np.vstack([
                marker_corners_base(FRONT_AXLE_X + args.near[i], args.lateral[i], args.marker)
                for i in cam["ids"]
            ])
            T, rms = solve_mount(px, K, D, obj, T_mount_optical)
            pose = xyz_rpy(T)
            launch_args += [f"{name}_{a}:={v:.4f}" for a, v in zip(POSE_AXES, pose)]
            mounts["cameras"][name] = {"frame": cam["mount"], **{a: round(float(v), 5) for a, v in zip(POSE_AXES, pose)},
                                       "reprojection_rms_px": round(rms, 3)}
            if "depth_to_color" in cam:
                color, optical = cam["depth_to_color"]
                q = tf_buffer.lookup_transform(color, optical, rclpy.time.Time()).transform.rotation
                if not np.allclose((q.x, q.y, q.z, q.w), OPTICAL_QUAT, atol=1e-6):
                    raise RuntimeError(f"{name}: driver {color}->{optical} is {q}, not the optical rotation "
                                       "the mapping launch assumes")
                t = tf_buffer.lookup_transform(cam["mount"], color, rclpy.time.Time()).transform
                mounts["cameras"][name]["depth_to_color"] = {
                    "child": color,
                    **dict(zip(("x", "y", "z"), (t.translation.x, t.translation.y, t.translation.z))),
                    **dict(zip(("qx", "qy", "qz", "qw"), (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))),
                }
            report.append(
                f"{name} ({cam['mount']}): x {pose[0]:.4f} y {pose[1]:+.4f} z {pose[2]:.4f} m | "
                f"roll {np.degrees(pose[3]):+.2f} pitch {np.degrees(pose[4]):+.2f} yaw {np.degrees(pose[5]):+.2f} deg | "
                f"reprojection rms {rms:.2f} px, corner jitter {jitter:.2f} px"
                + ("  WARNING: rms > 1 px, check sheet distances" if rms > 1.0 else "")
            )
            report.append(f"  intrinsics used ({info.header.frame_id}): fx {K[0, 0]:.2f} fy {K[1, 1]:.2f} "
                          f"cx {K[0, 2]:.2f} cy {K[1, 2]:.2f} D {np.round(D, 4).tolist()}")
            if "depth" in cam:
                dinfo = depth_infos.get(name)
                if dinfo is None or not depth_frames[name]:
                    raise RuntimeError(f"{name}: no depth on {cam['depth'][0]}")
                if dinfo.header.frame_id != info.header.frame_id:
                    raise RuntimeError(f"{name}: depth is in {dinfo.header.frame_id}, not registered to "
                                       f"{info.header.frame_id} (driver depth_registration must be true)")
                left, right = depth_half_fov(depth_frames[name], dinfo.k[0], dinfo.k[2])
                mounts["cameras"][name]["depth_half_fov_rad"] = round(min(left, right), 4)
                report.append(f"  depth field of view: half {np.degrees(left):.2f} deg left, {np.degrees(right):.2f} deg "
                              f"right -> depth_half_fov_rad {min(left, right):.4f} (the smaller)")
            if name in last_gray:
                cv2.imwrite(os.path.join(out, f"{name}.png"), last_gray[name])
        if launch_args:
            report.append("launch args: " + " ".join(launch_args))
        if mounts["cameras"]:
            with open(os.path.join(out, "camera_mounts.yaml"), "w") as f:
                yaml.safe_dump(mounts, f, sort_keys=False)
            report.append("to use it in mapping/teleop: ros2 run yahboom_r2_calibration apply")
        text = "\n".join(report)
        print(text)
        with open(os.path.join(out, "result.txt"), "w") as f:
            f.write(text + "\n")
        print(f"saved to {out}")
    finally:
        if show:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
