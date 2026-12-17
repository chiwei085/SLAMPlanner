import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.join(get_package_share_directory("yahboom_alc_bringup"), "launch"))
import rtabmap_common  # noqa: E402  (shared with autonomous exploration)


def generate_launch_description():
    bringup_share = get_package_share_directory("yahboomcar_bringup")
    description_share = get_package_share_directory("yahboomcar_description")
    alc_share = get_package_share_directory("yahboom_alc_bringup")

    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")
    qos = LaunchConfiguration("qos")
    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model")]), value_type=str
    )

    # Same RTAB-Map + EKF setup as autonomous exploration (rtabmap_common).
    rtabmap = rtabmap_common.rtabmap_session(
        rtabmap_common.rtabmap_parameters(
            LaunchConfiguration("camera_mode"), qos, use_sim_time, publish_tf=True
        ),
        "teleop",
    )

    # camera_mode:=dual (high Astra + low D455) or astra (original low Astra).
    cameras = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(alc_share, "launch", "dual_rgbd_cameras.launch.py")
        ),
        launch_arguments={
            "sync_start_delay_sec": LaunchConfiguration("tf_warmup_delay_sec"),
        }.items(),
    )

    return LaunchDescription([
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("localization", default_value="false"),
        DeclareLaunchArgument("map", default_value="", description="Map directory under ~/maps. Mapping: new name (default: <timestamp>_teleop). Localization: required."),
        DeclareLaunchArgument("enable_camera", default_value="true"),
        DeclareLaunchArgument("camera_mode", default_value="dual", description="dual = high Astra + low D455; astra = original single low Astra."),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("qos", default_value="2"),
        DeclareLaunchArgument("joy_device_id", default_value="0"),
        DeclareLaunchArgument("throttle_axis", default_value="1"),
        DeclareLaunchArgument("steering_axis", default_value="2"),
        DeclareLaunchArgument("enable_button", default_value="11"),
        DeclareLaunchArgument("tf_warmup_delay_sec", default_value="3.0"),
        DeclareLaunchArgument("model", default_value=os.path.join(description_share, "urdf", "yahboomcar_R2.urdf.xacro")),
        # Same RViz profile as autonomous exploration; Nav2/frontier displays stay empty here.
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(alc_share, "rviz", "alc_r2_exploration.rviz")),
        Node(package="joint_state_publisher", executable="joint_state_publisher"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": robot_description}]),
        Node(package="yahboomcar_bringup", executable="Ackman_driver_R2", output="screen"),
        Node(package="yahboomcar_base_node", executable="base_node_R2", output="screen", parameters=[{"pub_odom_tf": False, "linear_scale_x": 1.0, "linear_scale_y": 1.0}]),
        Node(package="imu_filter_madgwick", executable="imu_filter_madgwick_node", output="screen", parameters=[os.path.join(bringup_share, "param", "imu_filter_param.yaml")]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen", prefix=rtabmap_common.EKF_LAUNCH_PREFIX, exec_name="ekf_node", parameters=[rtabmap_common.ekf_params_file()], remappings=[("/odometry/filtered", "/odom")]),
        Node(package="joy", executable="joy_node", output="screen", parameters=[{"device_id": ParameterValue(LaunchConfiguration("joy_device_id"), value_type=int), "deadzone": 0.1, "autorepeat_rate": 30.0}]),
        Node(package="yahboom_r2_teleop", executable="r2_joy_teleop", output="screen", parameters=[{"throttle_axis": ParameterValue(LaunchConfiguration("throttle_axis"), value_type=int), "steering_axis": ParameterValue(LaunchConfiguration("steering_axis"), value_type=int), "enable_button": ParameterValue(LaunchConfiguration("enable_button"), value_type=int)}]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(rviz), arguments=["-d", LaunchConfiguration("rviz_config")], output="screen"),
        cameras,
        TimerAction(period=LaunchConfiguration("tf_warmup_delay_sec"), actions=[rtabmap]),
    ])
