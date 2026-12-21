"""RTAB-Map and odometry setup shared by autonomous exploration and teleop
mapping, so both modes build maps from the same settings.

Imported by yahboom_alc_bringup/alc_yahboom_r2_exploration.launch.py and
yahboom_r2_teleop/r2_teleop_mapping.launch.py.
"""

import atexit
import hashlib
import math
import os
import sqlite3
import struct
import time
import zlib

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from . import camera_mounts

# Raises the EKF's scheduling priority so odom stays on time under load.
EKF_LAUNCH_PREFIX = "nice -n -10"

# rtabmap runs without a namespace, so its own topics are at the root.
INFO_TOPIC = "/info"  # per processed frame
MAP_DATA_TOPIC = "/mapData"

# Launch arguments rtabmap_session reads; consumers add these to their description.
LAUNCH_ARGUMENTS = [
    DeclareLaunchArgument(
        "localization",
        default_value="false",
        description="Launch RTAB-Map in localization mode.",
    ),
    DeclareLaunchArgument(
        "map",
        default_value="",
        description=(
            "Map directory under ~/maps. Mapping: new name (default: "
            "<timestamp>_<mode>). Localization: required."
        ),
    ),
]


def ekf_params_file():
    return os.path.join(
        get_package_share_directory("yahboom_r2_mapping"), "params", "ekf_r2.yaml"
    )


def ekf_node(prefix=EKF_LAUNCH_PREFIX):
    """Wheel odometry + IMU EKF, publishing /odom."""
    return Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        prefix=prefix,
        exec_name="ekf_node",  # launch log label; otherwise the prefix's "nice"
        parameters=[ekf_params_file()],
        remappings=[("/odometry/filtered", "/odom")],
    )


def rtabmap_parameters(camera_mode, qos, use_sim_time, publish_tf):
    """publish_tf: exploration passes False (rtabmap_map_tf_relay publishes
    map->odom for Nav2); teleop passes True. Map building is unaffected."""
    return {
        "frame_id": "base_footprint",
        "use_sim_time": use_sim_time,
        "subscribe_rgbd": True,
        # dual: 0 = one RGBDImages topic (/rgbd_images from rgbdx_sync).
        # astra: 1 = a single RGBDImage topic (/astra/rgbd_image).
        "rgbd_cameras": ParameterValue(
            PythonExpression(["1 if '", camera_mode, "' == 'astra' else 0"]),
            value_type=int,
        ),
        # Motion-compensate each camera's frame by odom between its stamp and
        # the node stamp: Astra (30 Hz) and D455 (15 Hz) are not hw-synced.
        "odom_sensor_sync": True,
        "subscribe_scan": False,
        "subscribe_imu": True,
        "use_action_for_goal": True,
        "qos_image": qos,
        "qos_imu": qos,
        "wait_for_transform": 1.0,
        "publish_tf": publish_tf,
        "Reg/Strategy": "0",
        # Multi-camera PnP (1, the default) needs RTAB-Map built with OpenGV;
        # this build is not, so in dual mode every visual registration failed
        # (113 errors in 194 s, 0 refined links, 0 loop closures: map == odom).
        # 3D-3D works for multi-camera; single-camera astra keeps PnP.
        # str: launch YAML-parses "0" to int, and rtabmap aborts on non-string params.
        "Vis/EstimationType": ParameterValue(
            PythonExpression(["'1' if '", camera_mode, "' == 'astra' else '0'"]),
            value_type=str,
        ),
        "Reg/Force3DoF": "true",
        "RGBD/CreateOccupancyGrid": "true",
        "RGBD/NeighborLinkRefining": "True",
        "Grid/3D": "false",
        "Grid/NormalsSegmentation": "false",
        "Grid/RayTracing": "true",
        "Grid/RangeMin": "0.25",
        "Grid/RangeMax": "5.0",
        "Grid/MaxGroundHeight": "0.08",
        "Grid/MaxObstacleHeight": "1.2",
        # Robot footprint radius used to force-clear cells the robot physically
        # occupies. Any pose-graph node whose footprint overlaps a cell marks
        # it as free unconditionally -- the strongest clearing evidence since
        # it requires no sensor. Diagonal half-size of R2 body (0.19 front +
        # 0.115 half-width = 0.22 m diagonal) plus a small margin.
        "Grid/FootprintRadius": "0.25",
        "Optimizer/GravitySigma": "0.3",
    }


RTABMAP_REMAPPINGS = [
    ("rgbd_images", "/rgbd_images"),  # camera_mode:=dual
    ("rgbd_image", "/astra/rgbd_image"),  # camera_mode:=astra
    ("odom", "/odom"),
    ("imu", "/imu/data"),
]


MAPS_ROOT = os.path.expanduser("~/maps")

# rclcpp::shutdown() restores the SIGINT disposition rtabmap started with, and
# the database is saved after that. Starting with SIGINT ignored keeps a second
# Ctrl-C (or launch's own forwarded SIGINT) from killing the save halfway; the
# first SIGINT still reaches rclcpp's handler.
_IGNORE_REPEATED_SIGINT = "bash -c 'trap \"\" INT; exec \"$@\"' --"


def rtabmap_session(parameters, mode):
    """Runs RTAB-Map against a map directory under ~/maps.

    Mapping (default) creates ~/maps/<map or timestamp_mode>/ and refuses to
    reuse an existing one. localization:=true needs map:=<name>. Reads the
    LAUNCH_ARGUMENTS and camera_mode."""
    return OpaqueFunction(function=_rtabmap_session, args=[parameters, mode])


def _rtabmap_session(context, parameters, mode):
    name = LaunchConfiguration("map").perform(context)
    common = dict(
        package="rtabmap_slam",
        executable="rtabmap",
        output="screen",
        remappings=RTABMAP_REMAPPINGS,
        prefix=_IGNORE_REPEATED_SIGINT,
        exec_name="rtabmap",  # launch log label; otherwise the prefix's "bash"
    )
    if IfCondition(LaunchConfiguration("localization")).evaluate(context):
        if not name:
            raise RuntimeError("localization:=true needs map:=<directory under ~/maps>")
        database = os.path.join(MAPS_ROOT, name, "rtabmap.db")
        if not os.path.isfile(database):
            raise RuntimeError(f"no map database at {database}")
        return [
            Node(
                parameters=[
                    parameters,
                    {
                        "database_path": database,
                        "Mem/IncrementalMemory": "False",
                        "Mem/InitWMWithAllNodes": "True",
                    },
                ],
                **common,
            )
        ]

    map_dir = os.path.join(MAPS_ROOT, name or f"{time.strftime('%Y%m%d_%H%M%S')}_{mode}")
    os.makedirs(map_dir)  # FileExistsError: never write into an existing map
    database = os.path.join(map_dir, "rtabmap.db")
    camera_mode = LaunchConfiguration("camera_mode").perform(context)
    session = {
        "mode": mode,
        "camera_mode": camera_mode,
        "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "camera_mounts": camera_mounts.session_record(context, camera_mode),
    }
    _write_session(map_dir, session)
    mapping = Node(
        parameters=[parameters, {"database_path": database}],
        # Closing a large database can exceed launch's 5 s SIGINT->SIGTERM
        # default; SIGTERM kills rtabmap mid-save (exit -15 in past logs).
        sigterm_timeout="60",
        **common,
    )

    def finish(event, _context):
        session["finished"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        session["returncode"] = event.returncode
        saved = os.path.isfile(database)
        session["complete"] = event.returncode == 0 and saved
        if saved:
            digest = hashlib.sha256()
            with open(database, "rb") as f:
                for chunk in iter(lambda: f.read(1 << 20), b""):
                    digest.update(chunk)
            session["database_sha256"] = digest.hexdigest()
        try:
            session["quality"] = _map_quality(database)
        except Exception as error:  # the report must never block saving the session
            session["quality"] = {"error": str(error)}
        _write_session(map_dir, session)
        # atexit: printed after every node's shutdown output, so it is the last thing on screen.
        atexit.register(print, _report(map_dir, session), flush=True)

    return [mapping, RegisterEventHandler(OnProcessExit(target_action=mapping, on_exit=finish))]


def _write_session(map_dir, session):
    with open(os.path.join(map_dir, "session.yaml"), "w") as f:
        yaml.safe_dump(session, f, sort_keys=False)


def _map_quality(database):
    """Summary of the saved map. Distances come from the keyframes' odometry
    poses: rtabmap's own Distance_travelled and Distance_since_last_loc read
    about 2x the keyframe path in our maps (165.5 m vs 83.0 m, 2026-11-25)."""
    db = sqlite3.connect(f"file:{database}?mode=ro", uri=True)
    try:
        nodes = db.execute("SELECT id, stamp, pose FROM Node ORDER BY id").fetchall()
        # Newer end of each global loop closure (1) or proximity link (2).
        loop_nodes = {
            row[0]
            for row in db.execute("SELECT MAX(from_id, to_id) FROM Link WHERE type IN (1, 2)")
        }
        accepted = (
            _parse_statistics(data).get("NeighborLinkRefining/Accepted/")
            for (data,) in db.execute("SELECT data FROM Statistics")
            if data
        )
        refined = [r for r in accepted if r is not None]
    finally:
        db.close()
    if not nodes:
        return {"nodes": 0}
    # pose blob: 3x4 row-major float32 transform; x and y are elements 3 and 7.
    xy = [struct.unpack_from("12f", pose)[3::4][:2] for _, _, pose in nodes]
    steps = [math.dist(a, b) for a, b in zip(xy, xy[1:])]
    since_loop = longest_without_loop = 0.0
    for (node_id, _, _), step in zip(nodes[1:], steps):
        since_loop = 0.0 if node_id in loop_nodes else since_loop + step
        longest_without_loop = max(longest_without_loop, since_loop)
    return {
        "nodes": len(nodes),
        "duration_s": round(nodes[-1][1] - nodes[0][1]),
        "distance_m": round(sum(steps), 1),
        "loop_closures": len(loop_nodes),
        "longest_without_loop_m": round(longest_without_loop, 1),
        "registration_ok": round(sum(1 for r in refined if r > 0) / len(refined), 2) if refined else None,
        # A long step means the car moved while no keyframe was added.
        "max_node_step_m": round(max(steps, default=0.0), 2),
    }


def _parse_statistics(data):
    """rtabmap stores 'key/unit:value;' pairs, usually zlib-compressed."""
    try:
        text = zlib.decompress(data).decode()
    except zlib.error:
        text = bytes(data).decode(errors="ignore")
    values = {}
    for pair in text.split(";"):
        key, _, value = pair.rpartition(":")
        try:
            values[key] = float(value)
        except ValueError:
            pass
    return values


def _report(map_dir, session):
    """Short ASCII banner, readable at a glance after a long shutdown log."""
    q = session["quality"]
    status = "COMPLETE" if session["complete"] else f"!! MAY BE INCOMPLETE (rtabmap exit {session['returncode']}) !!"
    lines = [f"MAP {status}", map_dir.replace(os.path.expanduser("~"), "~", 1)]
    if "error" in q:
        lines.append(f"quality report failed: {q['error']}")
    elif q.get("nodes"):
        minutes, seconds = divmod(q["duration_s"], 60)
        ok = "n/a" if q["registration_ok"] is None else f"{q['registration_ok']:.0%}"
        lines += [
            f"{minutes}m{seconds:02d}s   {q['distance_m']} m driven   {q['nodes']} nodes",
            f"loop closures {q['loop_closures']}   longest without loop {q['longest_without_loop_m']} m",
            f"registration ok {ok}   largest keyframe gap {q['max_node_step_m']} m",
        ]
    else:
        lines.append("map is empty (0 nodes)")
    width = max(len(line) for line in lines)
    border = "#" * (width + 8)
    body = [f"##  {line.ljust(width)}  ##" for line in lines]
    return "\n".join(["", border, *body, border, ""])
