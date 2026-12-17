import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from yahboom_r2_mapping import rtabmap_common


def generate_launch_description():
    bringup_share = get_package_share_directory("yahboomcar_bringup")
    description_share = get_package_share_directory("yahboomcar_description")
    mapping_share = get_package_share_directory("yahboom_r2_mapping")

    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")
    qos = LaunchConfiguration("qos")
    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model")]), value_type=str
    )

    # Same RTAB-Map + EKF setup as autonomous exploration (yahboom_r2_mapping).
    rtabmap = rtabmap_common.rtabmap_session(
        rtabmap_common.rtabmap_parameters(
            LaunchConfiguration("camera_mode"), qos, use_sim_time, publish_tf=True
        ),
        "teleop",
    )

    # camera_mode:=dual (high Astra + low D455) or astra (original low Astra).
    cameras = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mapping_share, "launch", "dual_rgbd_cameras.launch.py")
        ),
        launch_arguments={
            "sync_start_delay_sec": LaunchConfiguration("tf_warmup_delay_sec"),
        }.items(),
    )

    return LaunchDescription([
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        *rtabmap_common.LAUNCH_ARGUMENTS,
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
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(mapping_share, "rviz", "r2_mapping.rviz")),
        Node(package="joint_state_publisher", executable="joint_state_publisher"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": robot_description}]),
        Node(package="yahboomcar_bringup", executable="Ackman_driver_R2", output="screen"),
        Node(package="yahboomcar_base_node", executable="base_node_R2", output="screen", parameters=[{"pub_odom_tf": False, "linear_scale_x": 1.0, "linear_scale_y": 1.0}]),
        Node(package="imu_filter_madgwick", executable="imu_filter_madgwick_node", output="screen", parameters=[os.path.join(bringup_share, "param", "imu_filter_param.yaml")]),
        rtabmap_common.ekf_node(),
        Node(package="joy", executable="joy_node", output="screen", parameters=[{"device_id": ParameterValue(LaunchConfiguration("joy_device_id"), value_type=int), "deadzone": 0.1, "autorepeat_rate": 30.0}]),
        Node(package="yahboom_r2_teleop", executable="r2_joy_teleop", output="screen", parameters=[{"map_info_topic": rtabmap_common.INFO_TOPIC, "throttle_axis": ParameterValue(LaunchConfiguration("throttle_axis"), value_type=int), "steering_axis": ParameterValue(LaunchConfiguration("steering_axis"), value_type=int), "enable_button": ParameterValue(LaunchConfiguration("enable_button"), value_type=int)}]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(rviz), arguments=["-d", LaunchConfiguration("rviz_config")], output="screen"),
        cameras,
        TimerAction(period=LaunchConfiguration("tf_warmup_delay_sec"), actions=[rtabmap]),
    ])
