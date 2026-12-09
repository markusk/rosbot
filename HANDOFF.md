# Handoff

## Current State

The active ROS 2 Jazzy package is `ROS/colcon_workspace/src/rosbot`. It provides motor control using gpiozero, keyboard and joystick teleoperation, command arbitration, and a command-velocity watchdog. Optional launch support is available for a Raspberry Pi camera through `camera_ros` and a Hokuyo scanner through `urg_node`.

The repository's main README includes the Raspberry Pi GPIO pinout and L298N wiring diagrams. The package README is in English and documents package behavior and usage.

Before the recent speed-ramp and dual-input changes, keyboard teleoperation was confirmed on the Raspberry Pi in all tested directions. The bindings are W/A/S/D for cardinal movement, Q/E/Y/C for diagonals on a German QWERTZ keyboard, and J/L for rotation. Direction command signs were adapted to the actual wiring and observed physical directions. Both L298N modules' input and enable GPIO connections were checked against the diagrams; their enable jumpers are removed for PWM control. The latest untested changes add configurable speed ramps, local `evdev` key-release handling, and an SSH-compatible terminal fallback that stops after a configurable key-repeat timeout (0.3 seconds, accepted by the project owner). The confirmed Cherry keyboard's stable `/dev/input/by-id/usb-Cherry_GmbH_CHERRY_Wired_Keyboard-event-kbd` path is configured in the package template. A new untested launch change reads `~/.config/rosbot/teleop.yaml` when present, otherwise the package template; this launch change requires one rebuild on the Pi, after which external YAML edits only require restarting the launch.

The ROS 2 package has been built successfully on the actual Raspberry Pi 5 robot. The project owner confirmed on hardware that the motor watchdog stops the robot when velocity commands stop arriving. The Logitech C920 USB camera has been manually verified at 640x480; its automated `v4l2_camera` launch configuration is new and needs testing. Camera calibration and Hokuyo hardware operation remain unverified. Automated package test execution on the device has not been confirmed. The ordered Bluetooth controller has not yet been paired or tested. Latest untested code changes guard node shutdown publishing and `rclpy.shutdown()` calls against ROS launch shutting down the context first, make automatic keyboard selection fall back from a missing configured device path to other keyboards or the controlling terminal, and add `keyboard_enabled:=false` for gamepad-only launch. The repository also includes a proposed Ubuntu desktop launcher in `desktop/rosbot-gamepad.desktop` and `scripts/rosbot-gamepad`; install and verify it on the Pi, including clean motor stop when the launcher closes.

## Relevant Files

- `README.md`: repository setup, build, launch instructions, and GPIO/L298N wiring diagrams.
- `NOTES.md`: project architecture, decisions, and verified robot status.
- `ROS/colcon_workspace/src/rosbot/README.md`: package behavior, migration status, usage, and hardware limitations.
- `ROS/colcon_workspace/src/rosbot/rosbot/`: active ROS 2 nodes.
- `ROS/colcon_workspace/src/rosbot/launch/rosbot_launch.py`: package launch entry point.
- `ROS/colcon_workspace/src/rosbot/test/`: package tests, including speed-ramp helper tests.
- `ROS/colcon_workspace/src/rosbot/config/teleop.yaml`: package template for keyboard ROS parameters. The launch prefers `~/.config/rosbot/teleop.yaml` when present and accepts `teleop_config:=/path/to/file`; changing an external config does not require rebuilding.
- `circuit/GPIO-Pinout-Diagram.png`: Raspberry Pi GPIO wiring diagram.
- `circuit/L298N Motor Controller.png`: L298N module and motor wiring diagram.

## Remaining Work

- A CHEREEKI Bluetooth PS4-style controller (Amazon ASIN `B0CBR9BMHY`) has been ordered for joystick testing. Pair it directly with the Raspberry Pi 5 using `bluetoothctl` (no router is required), then launch with `joystick_enabled:=true joy_device_id:=0`. Verify device discovery, `/joy` axes/buttons, direction mapping, and stop behavior; the configured axis/button indices may need adjustment. Perform initial tests with the wheels raised.
- Verify the installed camera module and libcamera compatibility, Hokuyo serial path and baud rate, and measure the base-to-laser transform before using those optional devices.
- Encoder feedback, odometry, and PID speed control are not implemented in the active ROS 2 package. Revisit these after confirming the required hardware, units, and coordinate frames.

## Git / Working Tree

The `.af` source files previously reported as untracked have been removed from the project; no `.af` files remain. The repository is at `4e2fbc6` (`Removed ros1 arhived stuff completely`). `HANDOFF.md` and `NOTES.md` currently contain uncommitted documentation updates.
