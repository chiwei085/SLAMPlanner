# Yahboom R2 Teleop Mapping

Joystick-only chassis control with the RGB-D RTAB-Map mapping layer and RViz
profile of `yahboom_r2_mapping` (`r2_mapping.rviz`). This package does not start
Nav2, ALC-Planner, frontier exploration, costmaps, or autonomous safety/recovery
nodes.

```bash
source /opt/ros/humble/setup.bash
source ~/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
source ~/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash
source ~/SLAMPlanner/install/setup.bash
ros2 launch yahboom_r2_teleop r2_teleop_mapping.launch.py
# original single-camera setup
ros2 launch yahboom_r2_teleop r2_teleop_mapping.launch.py camera_mode:=astra
```

Like the exploration launch, this defaults to `camera_mode:=dual` (high Astra +
low RealSense D455); `camera_mode:=astra` is the original single low Astra.
Cameras, mount poses (`astra_*` / `d455_*`), and RGB-D sync come from
`yahboom_r2_mapping/launch/dual_rgbd_cameras.launch.py`. The RViz profile shows
both cameras' images; the D455 panels stay empty in astra mode.

Press START (Linux joystick button 11) once to enable driving and once again to
stop/disable. A one-second debounce prevents the controller's Turbo mode from
toggling drive repeatedly.

While mapping, the operator only has to tell two states apart; neither needs a
button press, because the operator can neither fix nor see why the map stopped.
RTAB-Map publishes `/info` on every processed frame, moving or not.

| Sound | Meaning | Car |
| --- | --- | --- |
| Two long beeps (0.8 s each) | **Wait**: no map update for `max_map_update_gap_sec` (10 s) | Paused; resumes by itself, ramping up from zero, with one long beep |
| One 3 s tone | **Over**: this session cannot continue | Stopped for good; START then drives without map protection, Ctrl-C ends the session and saves the map |

Over means RTAB-Map is no longer running (no `/info` publisher), no update for
`map_lost_after_sec` (90 s), or no first update within `map_start_timeout_sec`
(60 s). Pushing the stick while the car cannot move repeats the current sound.
Registration failures and image quality never pause the car: in recorded teleop
runs they recovered within 7 s by themselves, so they only appear in the map
report. The thresholds come from past runs: gaps without an input outage
exceeded 10 s 8 times in 47048, recovered outages lasted at most 75 s (835),
and the first update came within 38.8 s (185 starts).

Other buzzer cues: two short beeps when teleop starts, one long beep when drive
is enabled, three short beeps when drive is disabled. The board's own
low-battery alarm (below 9.6 V) is rapid short beeps that keep going, so the
map sounds use only long tones. Set the `buzzer_feedback` node
parameter to `false` to silence these cues.
The left stick vertical axis controls speed and the right stick horizontal axis
controls the R2 front steering command, matching Yahboom's supplied
`yahboom_joy_R2_v2.py`. The node continuously publishes zero velocity whenever
control is disabled or joystick messages have stopped for 0.5 seconds.

Drive limits match `yahboom_alc_bringup`: 0.08 m/s motor breakaway floor,
0.11 m/s maximum speed, 0.12 m/s² acceleration, 0.6 rad maximum front wheel
angle, and 1.0 rad/s steering slew rate. The R2 firmware reads `linear.y` as
the wheel angle in degrees / 1000 (±0.045 is its ±45° limit), so the node
converts the angle before publishing.

Before launching ROS, open `web/gamepad_mapping.html` in Chrome/Chromium and
press any controller button. It uses the browser Gamepad API directly and needs
no server. The live view identifies every raw axis/button and highlights the
configured throttle, steering, and enable inputs. Browser indices can differ
from Linux `joy_node`; the page therefore also shows the exact ROS command used
to confirm the final indices.

Useful overrides:

```bash
ros2 launch yahboom_r2_teleop r2_teleop_mapping.launch.py \
  joy_device_id:=1 throttle_axis:=1 steering_axis:=2 enable_button:=9 rviz:=false \
  camera_mode:=astra
```
