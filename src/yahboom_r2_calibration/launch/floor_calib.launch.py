"""Start both camera drivers and run floor_calib; everything stops when it finishes.

    ros2 launch yahboom_r2_calibration floor_calib.launch.py near:="0.40 0.80 1.60 2.00"

Only the drivers' own TF (mount frame -> optical frames, read from the
devices) is published; no base_link mount TF, so nothing here depends on the
mapping configuration being calibrated.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def calib_node(context):
    args = ["--near", *LaunchConfiguration("near").perform(context).split()]
    args += ["--lateral", *LaunchConfiguration("lateral").perform(context).split()]
    args += ["--marker", LaunchConfiguration("marker").perform(context)]
    args += ["--calib-dir", LaunchConfiguration("calib_dir").perform(context)]
    node = Node(package="yahboom_r2_calibration", executable="floor_calib", output="screen", arguments=args)
    return [node, RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[EmitEvent(event=Shutdown())]))]


def generate_launch_description():
    astra = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            os.path.join(get_package_share_directory("astra_camera"), "launch", "astro_pro_plus.launch.xml")
        ),
        # Registration as in the mapping launch: the depth field of view is measured on registered depth.
        launch_arguments={"enable_ir": "false", "enable_point_cloud": "false", "depth_registration": "true"}.items(),
    )
    d455 = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="realsense",
        name="d455",
        output="screen",
        # Closing its sensors takes 3-5 s over RSUSB; launch's default 5 s then SIGTERMs it.
        sigterm_timeout="15",
        # The D455 only enumerates with the RSUSB-backend librealsense on this Jetson.
        additional_env={
            "LD_LIBRARY_PATH": [
                LaunchConfiguration("realsense_lib_dir"),
                ":",
                EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
            ]
        },
        parameters=[{
            "camera_name": "d455",
            "rgb_camera.color_profile": "640,480,15",
            "depth_module.depth_profile": "640,480,15",
            "enable_color": True,
            "enable_depth": True,
            "enable_infra1": False,
            "enable_infra2": False,
            "enable_gyro": False,
            "enable_accel": False,
            "publish_tf": True,
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("near", description="NEAR line of sheets 0-3, metres ahead of the front axle"),
        DeclareLaunchArgument("lateral", default_value="0 0 0 0",
                              description="sheet centres left of the car centre line, metres"),
        DeclareLaunchArgument("marker", default_value="0.180", description="black square edge, metres"),
        DeclareLaunchArgument("calib_dir", default_value=os.path.expanduser("~/SLAMPlanner/calibration"),
                              description="results go to <calib_dir>/runs/<time>/"),
        DeclareLaunchArgument("realsense_lib_dir",
                              default_value=os.path.expanduser("~/realsense-check/rsusb-build/Release"),
                              description="directory with the RSUSB-backend librealsense2.so"),
        astra,
        # Opening both cameras at once makes the Astra fail to claim its USB interface.
        TimerAction(period=6.0, actions=[d455]),
        OpaqueFunction(function=calib_node),
    ])
