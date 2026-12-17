"""RTAB-Map and odometry setup shared by autonomous exploration and teleop
mapping, so both modes build maps from the same settings.

Not a launch file: alc_yahboom_r2_exploration.launch.py and
yahboom_r2_teleop/r2_teleop_mapping.launch.py import it from this package's
installed launch directory.
"""

import hashlib
import os
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Raises the EKF's scheduling priority so odom stays on time under load.
EKF_LAUNCH_PREFIX = "nice -n -10"


def ekf_params_file():
    return os.path.join(
        get_package_share_directory("yahboom_alc_bringup"), "params", "ekf_r2.yaml"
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
    `localization` and `map` launch arguments."""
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
    session = {
        "mode": mode,
        "camera_mode": LaunchConfiguration("camera_mode").perform(context),
        "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    _write_session(map_dir, session)
    print(f"MAP_DIR {map_dir}", flush=True)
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
        session["complete"] = event.returncode == 0 and os.path.isfile(database)
        if os.path.isfile(database):
            digest = hashlib.sha256()
            with open(database, "rb") as f:
                for chunk in iter(lambda: f.read(1 << 20), b""):
                    digest.update(chunk)
            session["database_sha256"] = digest.hexdigest()
        _write_session(map_dir, session)
        if not session["complete"]:
            print(f"WARNING: map {map_dir} may be incomplete (rtabmap exit {event.returncode})", flush=True)

    return [mapping, RegisterEventHandler(OnProcessExit(target_action=mapping, on_exit=finish))]


def _write_session(map_dir, session):
    with open(os.path.join(map_dir, "session.yaml"), "w") as f:
        yaml.safe_dump(session, f, sort_keys=False)
