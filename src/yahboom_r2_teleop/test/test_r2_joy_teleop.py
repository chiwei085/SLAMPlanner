"""Safety behavior of the joystick node: it must publish zero when disabled
or when joystick input goes stale, because the R2 driver latches /cmd_vel."""

import time

import pytest
import rclpy
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import Joy

from yahboom_r2_teleop.r2_joy_teleop import DRIVE_READY, MAP_ALARM, MAP_OVER, R2JoyTeleop

ENABLE_BUTTON = 11
THROTTLE_AXIS = 1
STEERING_AXIS = 2


class Capture:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


@pytest.fixture
def node():
    rclpy.init()
    teleop = R2JoyTeleop()
    teleop._enabled = True
    teleop._enable_debounce = 0.0
    teleop._last_map_update = time.monotonic()
    # Stands in for rtabmap: "over" triggers when /info has no publisher.
    teleop.map_publisher = teleop.create_publisher(Info, teleop._map_info_topic, 1)
    teleop._publisher = Capture()
    yield teleop
    teleop.destroy_node()
    rclpy.shutdown()


def joy(throttle=0.0, enable=False, steering=0.0):
    message = Joy()
    message.axes = [0.0] * 4
    message.axes[THROTTLE_AXIS] = throttle
    message.axes[STEERING_AXIS] = steering
    message.buttons = [0] * 12
    message.buttons[ENABLE_BUTTON] = 1 if enable else 0
    return message


def last_speed(node):
    return node._publisher.messages[-1].linear.x


def stale(node, seconds):
    node._last_map_update = time.monotonic() - seconds


def test_drives_then_stops_when_joystick_input_goes_stale(node):
    node._on_joy(joy(throttle=1.0))
    node._publish_command()
    assert last_speed(node) > 0.0

    node._last_joy_time = time.monotonic() - 2.0 * node._timeout
    node._publish_command()
    assert last_speed(node) == 0.0


def test_enable_button_edge_disables_and_holds_zero(node):
    node._on_joy(joy(throttle=1.0))
    node._publish_command()
    assert last_speed(node) > 0.0

    node._on_joy(joy(throttle=1.0, enable=True))  # press: disable
    assert not node._enabled
    assert last_speed(node) == 0.0

    # Holding the button is not a new edge, and throttle is ignored.
    node._on_joy(joy(throttle=1.0, enable=True))
    node._on_joy(joy(throttle=1.0))
    node._publish_command()
    assert not node._enabled
    assert last_speed(node) == 0.0


def test_full_steering_stick_sends_firmware_degrees(node):
    # The R2 firmware reads linear.y as degrees / 1000 with +-0.045 = +-45 deg.
    # Full stick must reach the 0.6 rad (34 deg) joint limit, not saturate.
    node._on_joy(joy(throttle=1.0, steering=1.0))
    for _ in range(3):
        node._last_publish_time -= 1.0  # let the 1 rad/s slew limit settle
        node._publish_command()
    assert node._publisher.messages[-1].linear.y == pytest.approx(0.034)


def test_stale_map_pauses_then_resumes_without_operator_action(node):
    node._on_joy(joy(throttle=1.0))
    node._publish_command()
    assert last_speed(node) > 0.0

    stale(node, 2.0 * node._max_map_gap)
    node._publish_command()
    assert node._enabled  # paused, not disabled
    assert last_speed(node) == 0.0
    assert node._buzzer_steps == MAP_ALARM

    node._on_map_info(None)
    node._buzzer_steps = []
    node._publish_command()  # still holding the stick
    assert node._buzzer_steps == DRIVE_READY
    node._last_publish_time -= 1.0
    node._publish_command()
    assert 0.0 < last_speed(node) <= node._max_speed  # ramps up from zero


def test_pushing_the_stick_while_paused_replays_the_alarm(node):
    stale(node, 2.0 * node._max_map_gap)
    node._publish_command()
    node._buzzer_steps = []
    node._on_joy(joy(throttle=1.0))
    assert node._buzzer_steps == MAP_ALARM
    node._buzzer_steps = []
    node._on_joy(joy(throttle=1.0))  # still held: no repeat
    assert node._buzzer_steps == []


def test_enable_with_stale_map_pauses_instead_of_ready_tone(node):
    node._enabled = False
    node._last_map_update = -float("inf")
    node._on_joy(joy(enable=True))
    assert node._enabled
    assert node._buzzer_steps != DRIVE_READY
    node._publish_command()
    assert node._buzzer_steps == MAP_ALARM
    assert last_speed(node) == 0.0


def test_rtabmap_gone_ends_mapping_without_waiting(node):
    node._on_joy(joy(throttle=1.0))
    node.destroy_publisher(node.map_publisher)
    node._publish_command()
    assert node._map_state == "over"
    assert not node._enabled
    assert last_speed(node) == 0.0
    assert node._buzzer_steps == MAP_OVER


def test_long_silence_ends_mapping_and_it_stays_over(node):
    stale(node, node._map_lost_after + 1.0)
    node._publish_command()
    assert node._map_state == "over"
    assert node._buzzer_steps == MAP_OVER

    node._on_map_info(None)  # a late update does not resume by itself
    node._publish_command()
    assert node._map_state == "over" and not node._enabled


def test_no_first_update_after_start_timeout_is_over_even_when_idle(node):
    node._enabled = False
    node._last_map_update = -float("inf")
    node._start_time = time.monotonic() - node._map_start_timeout - 1.0
    node._publish_command()
    assert node._map_state == "over"
    assert node._buzzer_steps == MAP_OVER


def test_after_over_start_drives_without_map_protection(node):
    stale(node, node._map_lost_after + 1.0)
    node._publish_command()
    node._on_joy(joy(throttle=1.0))  # disabled: replays the over tone
    assert node._buzzer_steps == MAP_OVER

    node._on_joy(joy())
    node._on_joy(joy(enable=True))
    assert node._enabled
    assert node._buzzer_steps == DRIVE_READY
    node._on_joy(joy(throttle=1.0))
    node._last_publish_time -= 1.0
    node._publish_command()
    assert last_speed(node) > 0.0


def test_map_sounds_are_long_and_distinct():
    # The board's low-battery alarm is rapid short beeps; start/stop are short too.
    wait_tones = [duration for on, duration in MAP_ALARM if on]
    over_tones = [duration for on, duration in MAP_OVER if on]
    assert len(wait_tones) == 2 and min(wait_tones) >= 0.5
    assert len(over_tones) == 1 and over_tones[0] > 2 * max(wait_tones)
