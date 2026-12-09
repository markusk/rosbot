# ROS 2 Rosbot - Omniwheel Robot

## Overview

This package contains ROS 2 nodes for a four-motor omniwheel robot running on a Raspberry Pi.

## Package scope

The active ROS 2 package provides keyboard and optional joystick teleoperation, command arbitration, and direct L298N motor control through PWM. It also includes optional launch support for a Raspberry Pi camera and Hokuyo laser scanner. Odometry and encoder feedback are not implemented; adding them requires confirmed hardware, units, and coordinate frames. `LEDPWMNode` is a standalone GPIO smoke test, not part of normal robot control.

Motor GPIO access remains restricted to the host whose hostname is exactly `rosbot`; other hosts use simulation/no hardware access. The joystick device node is for Linux with a connected gamepad. On a Mac, publish test velocity commands to `/keyboard_cmd_vel` or `/joystick_cmd_vel`; do not enable the Linux joystick device node without a supported Linux device.

## USB camera: Logitech HD Pro Webcam C920

The standard launch automatically checks for the configured Logitech C920 V4L2 device on hostname `rosbot`. If the device exists, it starts the external `v4l2_camera` driver; if not, launch continues without the camera. USB camera startup is enabled by default and can be disabled with `usb_camera_enabled:=false`.

The package template `config/logitech_c920.yaml` requests `/dev/video0`, `640x480` at `30 FPS` (`time_per_frame: [1, 30]`), native `YUYV` capture, and `yuv422_yuy2` ROS image encoding. The native encoding avoids the YUYV-to-RGB conversion warning and extra conversion work. The camera previously reported `/dev/video0` as the C920 device; verify this after reconnecting or changing USB ports:

```bash
v4l2-ctl --list-devices
v4l2-ctl --list-formats-ext -d /dev/video0
```

If the camera appears at a different device path, edit `video_device` in `config/logitech_c920.yaml` or provide another file with `usb_camera_config:=/path/to/camera.yaml`. This file is read when launch starts.

The calibration URL is explicitly empty for now, which prevents the driver from searching for a nonexistent default calibration file. `/camera_info` is therefore uncalibrated; calibrate the C920 before using its images for measurements, geometry, or navigation. The driver may still warn about V4L2 controls that it cannot read or does not support (for example, the grouped `Camera Controls` field). Those warnings are separate from image capture if the stream starts successfully. Verify operation with `ros2 topic hz /image_raw` and view the image with `ros2 run rqt_image_view rqt_image_view`.

The older Raspberry Pi camera option through `camera_ros` remains available separately with `camera_enabled:=true`; it is not required for the USB C920.

## Hokuyo URG-LX04-UG01

The Hokuyo connects to the Raspberry Pi over USB serial. ROS 2 support uses `urg_node`, which publishes `sensor_msgs/msg/LaserScan`. The launch includes this node only on hostname `rosbot` and keeps it disabled by default. The initial defaults are `/dev/ttyACM0`, `115200` baud, and frame `laser`; confirm the actual port and baud on the robot. Prefer the stable device path under `/dev/serial/by-id/` when available.

Enable the scanner after connecting it:

```bash
ros2 launch rosbot rosbot_launch.py laser_enabled:=true
```

Override the serial device, baud rate, or scan frame if required:

```bash
ros2 launch rosbot rosbot_launch.py laser_enabled:=true laser_device:=/dev/serial/by-id/your-hokuyo laser_baud:=115200 laser_frame_id:=laser
```

The correct fixed transform from the robot base frame to `laser` is still required for RViz/navigation and must be measured from the final mounting position. The exact URG-LX04-UG01 serial baud and device enumeration remain to be confirmed on the Pi.

## L298N motor hardware

`MotorControllerNode` uses gpiozero PWM outputs on the L298N enable pins and digital outputs for direction. The central pin assignment table, including BCM GPIO and physical header pin numbers for the Raspberry Pi 5, is in the [global README](../../../../README.md).

Remove the corresponding jumpers on the L298N modules when using PWM on ENA/ENB. GPIO 18 is assigned to the rear-left wheel's enable input. `LEDPWMNode` is a separate hardware test and must not run at the same time as motor control because it uses the same GPIO. The standard launch does not start the LED node.

The current wheel mixing assumes the existing four-wheel omniwheel/Mecanum-X arrangement. Confirm the actual wheel type, motor order, polarity, and wiring before driving. Test first with the wheels raised and low velocity commands. The ROS 2 package has been built and keyboard movement has been verified on the Raspberry Pi 5 robot. Camera, laser, joystick, and watchdog hardware behavior may still need separate validation.

## Nodes

### 1. MotorControllerNode

Controls four motors using PWM for omniwheel kinematics.

**BCM GPIO pins:** See the central Raspberry Pi 5 pin assignment table in the [global README](../../../../README.md).

**Subscribed topics:**
- `/cmd_vel` (`geometry_msgs/Twist`): velocity commands

The node stops the motors if active velocity commands stop arriving. The `cmd_vel_timeout` parameter defaults to `0.5` seconds and must be greater than zero. Override it at launch, for example:

```bash
ros2 launch rosbot rosbot_launch.py cmd_vel_timeout:=0.75
```

This watchdog is a software fallback, not a replacement for a physical emergency stop.

The controller nodes are protected by the configured watchdog. If keyboard or gamepad messages stop, the motor node stops the motors after `cmd_vel_timeout` (0.5 seconds by default).

### 2. TeleopKeyboardNode

Keyboard control supports local keyboards through Linux `evdev` key-down/up events and remote SSH terminals through terminal input. The default `input_mode: auto` selects terminal input in SSH sessions, otherwise tries `evdev` and falls back to an interactive terminal if no local input device is accessible. Terminal input opens the controlling `/dev/tty`, which allows it to work when the ROS launch process redirects standard input. Hold a movement key to publish commands continuously while they ramp from `start_speed_scale` to `end_speed_scale`; release the key to stop immediately in `evdev` mode. Terminal mode has no key-release event, so it stops after `key_repeat_timeout` seconds without a repeated character (0.3 seconds by default). On a German QWERTZ keyboard, the physical Y key maps to Linux key code `KEY_Z`. SPACE stops immediately; ESC or Ctrl+C exits.

The two speed ramps control different kinds of movement:

| Keys and movement | Maximum-speed setting | Start setting | End setting | Default actual speed |
| --- | --- | --- | --- | --- |
| W/A/S/D: forward, backward, left, right | `linear_speed` (m/s) | `start_speed_scale` | `end_speed_scale` | Starts at 0.10 m/s and reaches 0.50 m/s after 2 seconds. |
| Q/E/Y/C: diagonal movement | `linear_speed` (m/s) | `start_speed_scale` | `end_speed_scale` | Uses the same translation ramp; both movement components are scaled. |
| J/L: rotate left/right | `angular_speed` (rad/s) | `angular_start_speed_scale` | `angular_end_speed_scale` | Starts at 0.26 rad/s and reaches 1.30 rad/s after 2 seconds. |

In simple terms: `linear_speed` and the non-angular `start_speed_scale`/`end_speed_scale` values are for driving across the floor. The `angular_speed` and `angular_start_speed_scale`/`angular_end_speed_scale` values are only for turning in place with J/L. The angular value is a turn rate in rad/s, **not** a travel speed in m/s. The scale values are multipliers: `0.2` means 20% of that movement's maximum, and `1.0` means 100%.

All values are ROS parameters loaded from a YAML file when the standard launch starts. The launch uses `~/.config/rosbot/teleop.yaml` if it exists; otherwise it falls back to the package template at `config/teleop.yaml`. Create a personal copy once with:

```bash
mkdir -p ~/.config/rosbot
cp "$(ros2 pkg prefix rosbot)/share/rosbot/config/teleop.yaml" ~/.config/rosbot/teleop.yaml
```

After that, edit the personal file and restart the launch to apply changes; no package rebuild is needed. At startup the launch prints `Keyboard teleoperation config: ...` with the resolved path it passes to the keyboard node. You can choose a different file with `teleop_config:=/path/to/teleop.yaml`.

**Keys:**
- W/A/S/D: forward/left/backward/right
- Q/E/Y/C: diagonal movement (German QWERTZ layout; hold to move, release to stop)
- J/L: rotate left/right
- +/-: increase/decrease speed
- SPACE: stop
- ESC: exit

**Published topics:**
- `/cmd_vel` (`geometry_msgs/Twist`): velocity commands

### 3. LEDPWMNode

Standalone ROS 2 GPIO smoke test for the LED PWM hardware. It is deliberately excluded from normal robot control. Run only when the motor controller is stopped because its test GPIO 18 is assigned to the rear-left L298N enable input.

### 4. TeleopJoystickNode

Consumes `sensor_msgs/Joy` on `/joy` and publishes `geometry_msgs/Twist` on `/cmd_vel`. The default mapping is configured for the tested CHEREEKI PS4-style controller: left-stick axis 1 controls forward/backward, left-stick axis 0 strafes left/right like keyboard A/D, and right-stick axis 3 turns left/right like J/L. The D-pad also strafes using axis 6; its input is not reused for turning. Buttons 10/1 stop; OPTIONS (button index 9) stops the robot and exits the launch. The neutral trigger axis 5 is deliberately not used for driving. Raw stick signs are inverted to match the verified keyboard directions. The joystick node loads the same teleoperation YAML as the keyboard node, so `linear_speed` and `angular_speed` are shared. Keyboard ramp scales do not affect joystick commands. Axis/button indices and speeds are ROS parameters, and short or differently sized joystick messages are handled without indexing errors.

## Installation

### Prerequisites

```bash
sudo apt-get update
sudo apt-get install python3-gpiozero python3-evdev
```

gpiozero does not require a separate GPIO daemon. The keyboard node uses `evdev` to detect key release. Grant the robot user access to input devices, for example by adding it to the `input` group and then logging out and back in:

```bash
sudo usermod -aG input "$USER"
```

Input device permissions vary by Linux installation. List stable keyboard device paths with `ls -l /dev/input/by-id/`. The supplied configuration uses the Cherry keyboard's stable `event-kbd` path. Update `input_device` in `config/teleop.yaml` if your keyboard has a different path. In `auto` mode, an unavailable configured device path triggers a warning and the node searches for another keyboard before falling back to the controlling terminal. Set `input_device` to an empty string to search automatically from the start.

### Build

```bash
cd ~/ROS/colcon_workspace
colcon build --packages-select rosbot
source install/setup.bash
```

## Usage

### Launch the nodes

```bash
ros2 launch rosbot rosbot_launch.py
```

The joystick is disabled by default. On the Raspberry Pi with a joystick connected, enable it and optionally select another device index:

```bash
ros2 launch rosbot rosbot_launch.py joystick_enabled:=true joy_device_id:=0
```

On a Mac, the launch file does not start the camera node or access GPIO hardware. The Linux `joy_node` requires a supported Linux joystick device; velocity-command simulation can be tested using `/keyboard_cmd_vel` or `/joystick_cmd_vel`.

Pressing `ESC` on the configured keyboard stops the robot and shuts down the entire launch, including the motor, joystick, and arbitration nodes. `Ctrl+C` in the launch terminal also shuts down all launched nodes.

### Launch individual nodes

**Motor controller:**

```bash
ros2 run rosbot MotorControllerNode
```

**Keyboard control:**

```bash
ros2 run rosbot TeleopKeyboardNode
```

**LED PWM hardware smoke test (run with the motor controller stopped):**

```bash
ros2 run rosbot LEDPWMNode
```

### Publish velocity commands manually

```bash
# Move forward
ros2 topic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Move sideways (omniwheel)
ros2 topic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.0, y: 0.5, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Rotate
ros2 topic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.0}}"
```

## Configuration

### Change GPIO pin assignments

The L298N BCM GPIO assignments can be changed in the `self.motors` list in `MotorControllerNode.py`. ENA/ENB are enable/PWM inputs; remove the jumpers when using them for PWM. The separate LED hardware test is not part of this pin assignment and must not run at the same time as the motor controller.

### Configure keyboard teleoperation

Edit `config/teleop.yaml` in the package to configure the input mode (`auto`, `evdev`, or `terminal`), keyboard device, terminal repeat timeout, maximum linear and angular speeds, start/end speed scales, acceleration duration, and speed-key increment. The standard launch loads this YAML file automatically.

```yaml
/**:
  ros__parameters:
    # Select input automatically: local Linux keyboard, or terminal/SSH.
    input_mode: auto
    # Stable device path for the Cherry keyboard connected to the robot.
    # Leave empty to search automatically for a local keyboard.
    input_device: /dev/input/by-id/usb-Cherry_GmbH_CHERRY_Wired_Keyboard-event-kbd
    # In terminal/SSH mode, stop when no repeated key arrives for this long.
    key_repeat_timeout: 0.3

    # Translation: forward/backward, left/right, and diagonals (m/s).
    linear_speed: 0.5
    start_speed_scale: 0.2
    end_speed_scale: 1.0

    # Rotation with J/L only (rad/s), independently adjustable from driving.
    angular_speed: 1.3
    angular_start_speed_scale: 0.2
    angular_end_speed_scale: 1.0

    # Time for either ramp to progress from its start to end scale.
    acceleration_duration: 2.0
    # +/- changes both linear_speed (m/s) and angular_speed (rad/s).
    speed_increment: 0.1
```

The translation settings (`linear_speed`, `start_speed_scale`, `end_speed_scale`) control W/A/S/D and diagonal Q/E/Y/C. With the defaults above, translation starts at `0.5 * 0.2 = 0.10 m/s` and reaches `0.5 * 1.0 = 0.50 m/s` after 2 seconds.

The separate rotation settings (`angular_speed`, `angular_start_speed_scale`, `angular_end_speed_scale`) control only J/L. With the defaults above, turning starts at `1.3 * 0.2 = 0.26 rad/s` and reaches `1.3 * 1.0 = 1.30 rad/s` after 2 seconds. **This is angular speed in rad/s, not linear travel speed in m/s.**

Scale values are multipliers: `0.2` means 20% of the corresponding maximum, and `1.0` means 100%. Both scale pairs must satisfy `0 <= start <= end <= 1`. To apply a different persistent configuration, edit this YAML file and rebuild the package. For a one-time override without rebuilding, pass launch arguments, for example `ros2 launch rosbot rosbot_launch.py start_speed_scale:=0.1 end_speed_scale:=0.7 angular_start_speed_scale:=0.3 angular_end_speed_scale:=1.0 acceleration_duration:=3.0`. Parameters are read when the keyboard node starts.

### Change robot kinematic parameters

In `MotorControllerNode.py`:

```python
self.wheel_base = 0.2      # Distance between front and rear axles (m)
self.track_width = 0.2     # Distance between left and right wheels (m)
self.max_speed = 1.0       # Maximum speed (m/s)
```

## Planned extensions

These features are possible future extensions and require suitable hardware as well as confirmed units and coordinate frames:

- Wheel-speed feedback using encoders
- Odometry for position and orientation
- PID control for wheel speed

## Troubleshooting

### gpiozero errors

Check that the gpiozero package is installed and that the selected GPIO pin factory is available for the Raspberry Pi. The user running the node must have permission to access GPIO.

## License

MIT
