# yahboom_alc_bringup

Overlay bringup package for running the ALC planner on a Yahboom R2.

This package intentionally owns the Yahboom-specific integration code outside
`src/alc_planner`. The ALC planner remains a hardware-independent
planner package; this overlay provides the launch wiring and the velocity
bridge needed by the R2 driver.

`alc_yahboom_r2_exploration.launch.py` explicitly starts the Yahboom R2 base
bringup, including `Ackman_driver_R2`, and the RGB-D cameras before launching
RTAB-Map, Nav2, ALC-Planner, and the bridge.

Cameras, RTAB-Map, and the EKF settings come from
[`yahboom_r2_mapping`](../yahboom_r2_mapping/README.md), which teleop mapping
uses as well.

The launch disables RTAB-Map's `map -> odom` TF publisher and runs
`rtabmap_map_tf_relay` as the only `map -> odom` TF publisher. Nav2 is started
with this package's `r2_navigation_launch.py` only, so AMCL and Nav2 map_server
do not compete with RTAB-Map localization.

Parameters of this package's nodes and of `alc_planner` are in
[params/exploration.yaml](params/exploration.yaml). RTAB-Map uses visual-only registration
(`Reg/Strategy=0`, 3D-3D estimation for dual cameras, PnP for astra), and
Nav2's goal checker is configured with a wide yaw tolerance to avoid R2 arc-turn
loops around ALC revisit targets.

## Velocity Bridge

`yahboom_r2_cmd_vel_bridge` converts Nav2-style velocity commands from
`/alc/nav_cmd_vel` (path following) and `/alc/behavior_cmd_vel` (behaviors,
which win while they run) to the Yahboom R2 driver's `/cmd_vel` convention:

- `linear.x` remains the forward velocity.
- `angular.z` is converted to R2 steering in `linear.y`: the curvature
  `angular.z / linear.x` gives the front wheel angle `atan(wheelbase * curvature)`,
  sent as degrees / 1000, which is the unit the R2 firmware reads (±0.045 is its
  ±45° limit).
- output `angular.z` is set to zero by default.

`exploration.yaml` sets `min_linear_speed=0.08`,
`max_linear_speed=0.11`, `wheelbase_m=0.2353` (Yahboom R2 URDF axles), and
`max_steering_angle_rad=0.6` (URDF steer-joint limit).
After 0.5 s without input, the bridge streams centered zero commands for 1 s
because the R2 driver has no command timeout.

## Reeds-Shepp Reverse Safety

Nav2 uses `SmacPlannerHybrid` with `REEDS_SHEPP`, so global plans may include
forward and reverse segments. The local and global costmaps, frontier
pre-checks, and command bridge share a conservative R2 footprint of about
`0.38 x 0.23 m`, plus inflation in Nav2.

The bridge is the final gate for reverse motion. Every negative `linear.x`
command is checked against the local costmap: stale costmap, missing TF,
unknown cells, out-of-bounds swept footprint, or any footprint cell above the
configured cost threshold publishes zero `/cmd_vel` and emits
`reverse_blocked`. The check covers the full short swept footprint volume
behind the robot, not only the rear centerline.

There are two exceptions for unknown cells: cells seen free within the last
2 s are accepted, and observation turns toward unknown space permit blind
reverse for up to 30 s per turn. Known occupied cells still block motion.
There is no rear sensor, so the observation-turn exception carries a
blind-reverse risk.

Because this profile assumes front-facing RGB-D only (one or two cameras), Nav2 `BackUp` recovery is kept
short and slow. Repeated reverse safety failures mark the current frontier as
`REVERSE_UNSAFE` and force frontier reselection instead of retrying the same
viewpoint.

## Stall Detection

`r2_stall_detector` compares expected forward motion from executed `/cmd_vel`
with EKF `/odom` displacement. It also reads `/imu/data` yaw rate to avoid
declaring a stall while turning; it has no depth or SLAM-pose input. The launch
allows 1.5 s for the chassis to respond from rest, then accumulates at least
0.06 m of expected motion. Displacement below 30% of that distance, without
IMU yaw motion, triggers a 0.5 s zero-command burst and `stall_or_slip`.

The frontier explorer feeds this event into its recovery state machine and
hazard/goal-failure tracking. Nav2 `SimpleProgressChecker` also remains enabled.
Neither EKF odometry nor this detector independently measures body translation,
so wheel slip cannot be reliably distinguished from actual progress. There is
no IMU impact reflex.

## Spin Compatibility

The R2 cannot turn on the spot, so the bridge turns a stationary spin command
into low-speed arcs. ALC targets are not spun at (`spin_at_target: false`);
the car arrives facing the keyframe's view instead.

## Run

This package requires C++20 and a standard library with `std::format` support
(verified on this Jetson with GCC 16.2). The ALC planner keeps its own
language standard.

Build this overlay together with the ALC planner:

```bash
source /opt/ros/humble/setup.bash
source ~/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
source ~/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash
colcon build --packages-select alc_planner yahboom_r2_mapping yahboom_alc_bringup --cmake-args -GNinja
source install/setup.bash
```

Launch the pipeline (dual camera by default):

```bash
ros2 launch yahboom_alc_bringup alc_yahboom_r2_exploration.launch.py
# original single-camera setup
ros2 launch yahboom_alc_bringup alc_yahboom_r2_exploration.launch.py camera_mode:=astra
```

The launch attempts to run `ekf_filter_node` with
`ekf_launch_prefix="nice -n -10"` so odom TF publication has scheduling
priority during point-cloud spikes. On deployments without `CAP_SYS_NICE`, this
prints a permission warning and continues at normal priority; systems with that
capability can use `ekf_launch_prefix="chrt -f 80"` for stronger scheduling
isolation.

Depth cloud load is reduced by publishing shared downsampled clouds on
`/camera/depth/points_voxel_base` (Astra) and, in dual mode,
`/realsense/d455/depth/points_voxel_base` (D455, 640x480@15). Astra FPS defaults stay at 30 because this
R2 camera rejected 640x480@15 for both depth and UVC color during launch; only
override `camera_color_fps`, `camera_depth_fps`, or `camera_ir_fps` after
confirming the mode is supported by the hardware.

Keep `software/library_ws` before `yahboomcar_ws` in the shell environment.
Astra camera, optional LiDAR drivers, and the R2 bringup's EKF dependency
`robot_localization` are installed in `software/library_ws`.

Smoke-check the bridge:

```bash
ros2 topic pub --once /alc/nav_cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.02}, angular: {z: 0.4}}"
ros2 topic echo /cmd_vel
```
