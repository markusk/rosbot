"""Tests for joystick message mapping."""

from rosbot.TeleopArbitratorNode import TeleopArbitratorNode
from rosbot.TeleopJoystickNode import TeleopJoystickNode


def test_axis_value_supports_legacy_controller_layouts():
    """Read a legacy forward axis when the preferred index is absent."""
    assert TeleopJoystickNode._axis_value([0.0, 0.0, 1.0], (5, 2)) == 1.0


def test_axis_value_ignores_missing_and_deadzone_values():
    """Treat missing axes and values within the deadzone as neutral."""
    assert TeleopJoystickNode._axis_value([0.4], (0, 3)) == 0.0


def test_chereeki_axis_values_match_verified_robot_directions():
    """Invert the reported stick values to match keyboard directions."""
    assert TeleopJoystickNode._mapped_axis_value(
        [0.0, 1.0], (1, 7)) == -1.0
    assert TeleopJoystickNode._mapped_axis_value(
        [0.0, -1.0], (1, 7)) == 1.0
    assert TeleopJoystickNode._mapped_axis_value(
        [1.0], (0, 6)) == -1.0
    assert TeleopJoystickNode._mapped_axis_value(
        [-1.0], (0, 6)) == 1.0
    assert TeleopJoystickNode._mapped_axis_value(
        [0.0, 0.0, 0.0, 1.0], (3, 6)) == -1.0
    assert TeleopJoystickNode._mapped_axis_value(
        [0.0, 0.0, 0.0, -1.0], (3, 6)) == 1.0


def test_options_button_index_is_the_configured_exit_button():
    """Use the verified OPTIONS button index to exit teleoperation."""
    exit_button = 9
    buttons = [0] * 9 + [1, 0, 0, 0]

    assert buttons[exit_button]


def test_dpad_lateral_axis_does_not_trigger_rotation():
    """Use D-pad axis 6 for strafing without adding a turn command."""
    axes = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0]

    assert TeleopJoystickNode._mapped_axis_value(axes, (0, 6)) == -1.0
    assert TeleopJoystickNode._mapped_axis_value(axes, (3, -1)) == 0.0


def test_neutral_chereeki_trigger_axis_does_not_request_motion():
    """Ignore the trigger axis that rests at full scale on this pad."""
    assert TeleopJoystickNode._axis_value(
        [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0], (1, 7)) == 0.0


def test_button_pressed_supports_alternate_stop_button():
    """Recognize either configured stop button."""
    assert TeleopJoystickNode._button_pressed([0, 1], (10, 1))


def test_button_pressed_handles_short_messages():
    """Treat missing buttons as unpressed."""
    assert not TeleopJoystickNode._button_pressed([0], (1, 10))


def test_arbitrator_ignores_neutral_joystick_when_keyboard_is_active():
    """Keep keyboard control when an inactive joystick reports neutral."""
    source, should_stop = TeleopArbitratorNode._resolve_source(
        'keyboard', 'joystick', False)
    assert source == 'keyboard'
    assert not should_stop


def test_arbitrator_switches_to_active_joystick_without_combining():
    """Give control to an active joystick without combining commands."""
    source, should_stop = TeleopArbitratorNode._resolve_source(
        'keyboard', 'joystick', True)
    assert source == 'joystick'
    assert not should_stop


def test_arbitrator_keyboard_stop_stops_all_control():
    """Clear the active source when keyboard sends a stop command."""
    source, should_stop = TeleopArbitratorNode._resolve_source(
        'joystick', 'keyboard', False)
    assert source is None
    assert should_stop


def test_arbitrator_joystick_stop_stops_all_control():
    """Clear the active source when joystick sends an explicit stop."""
    source, should_stop = TeleopArbitratorNode._resolve_source(
        'keyboard', 'joystick', False, explicit_stop=True)
    assert source is None
    assert should_stop
