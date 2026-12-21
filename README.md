# robotone_teleop

Turns the gamepad messages on `/robotone_joystick` into velocity commands for the robot. The left
stick drives and turns, but only while the enable button is held.

It runs on the PC, next to `robotone_joystick`, which reads the gamepad. ROS 2 Jazzy, C++.

## Driving

| Control | What |
|---|---|
| Hold **X** (button 2) | The robot follows the stick |
| Left stick up, down (axis 1) | Forward, back |
| Left stick left, right (axis 0) | Turn left, right |
| **X** and **A** (button 0) together | High speed |
| Let go of X | Stop |

The command is the stick value (-1 to 1) times the speed of the settings file. Only forward/back
and turning are ever sent; the robot cannot drive sideways.

## Use

For the real robot you do not start it alone. On the PC, this starts the gamepad, the teleop and
RViz together, with the real-robot speeds:

```bash
ros2 launch robotone_hardware robotone_remote_launch.py rviz:=true
```

Alone:

```bash
ros2 launch robotone_teleop robotone_teleop_launch.py
ros2 launch robotone_teleop robotone_teleop_launch.py config_path:=/path/to/settings.yaml
```

| Launch argument | Default | Meaning |
|---|---|---|
| `config_path` | `config/teleop_config.yaml` | Another settings file |
| `log_level` | `info` | `debug` for more messages |

## Two settings files

| File | Used by | Topic | Speeds at full stick |
|---|---|---|---|
| `robotone_hardware/config/robotone_teleop.yaml` | The launch files of `robotone_hardware` (PC and robot) | `/cmd_vel_joy` | 0.18 m/s, high 0.35 m/s |
| `config/teleop_config.yaml` in this package | This launch file alone, and the old gazebo launch | `/cmd_vel` | 0.7 m/s, high 1.5 m/s |

On the real robot the commands go to `/cmd_vel_joy`. The `cmd_vel_arbiter` on the robot reads them
and decides between the gamepad and the navigation.

With the package's own file the topic is `/cmd_vel`, and the launch file sends that straight to the
wheel controller (`/diff_drive_controller/cmd_vel`). Do not use it together with the arbiter: the
controller must have one sender only.

## Settings

| Setting | Real robot | Meaning |
|---|---|---|
| `topic_name` | `/cmd_vel_joy` | Topic of the commands |
| `subscription_name` | `/robotone_joystick` | Topic of the gamepad messages |
| `enable_button` | `2` (X) | Button that must be held to drive |
| `enable_high_speed_button` | `0` (A) | Button for the high speed. `-1`: no high speed |
| `linear_axis.x` | `1` | Gamepad axis for forward and back |
| `angular_axis.yaw` | `0` | Gamepad axis for turning |
| `linear_scale.x` | `0.18` | m/s at full stick |
| `linear_high_speed_scale.x` | `0.35` | m/s at full stick with the high speed button |
| `angular_scale.yaw` | `0.35` | rad/s at full stick |
| `angular_high_speed_scale.yaw` | `0.8` | rad/s at full stick with the high speed button |
| `publish_stamped_twist` | `true` | `TwistStamped` (true) or `Twist` (false). The wheel controller needs `true` |
| `debug` | `false` | Print the settings at start and who publishes the gamepad topic |

The stamped command always carries the frame `base_link`: the velocities are those of the robot's
body. A negative scale turns the direction around. The wheel controller limits the robot to 0.35 m/s, so
a larger scale only makes the stick reach full speed early.

The node refuses to start, and says which setting is wrong, when the enable button is missing or
negative, when both buttons are the same, when an axis number is negative, or when a value is of
the wrong kind (`2.0` where `2` is expected). Without a settings file it uses the gamepad layout
and the slow speeds of the real robot.

## What stops the robot

- **X let go:** every gamepad message without X gives a stop command.
- **No gamepad messages for half a second:** the node sends stop commands, 5 times a second, until
  messages come back. This covers a joystick node that is not running and a gamepad that was
  unplugged with the stick pushed. It prints `No gamepad messages on ...: sending stop` every
  5 seconds.
- **This node itself gone** (PC off, Wi-Fi lost): nothing can be sent. Then the arbiter and the
  wheel controller on the robot stop him after their own half second.

If the settings name an axis or the enable button that the gamepad does not have, the node says so
every 5 seconds and that part stays at zero.

## Files

```plaintext
robotone_teleop/
├── config/teleop_config.yaml                          # Settings for this package alone
├── include/robotone_teleop/robotone_teleop_twist.hpp  # The node's class
├── launch/robotone_teleop_launch.py                   # Starts the node with a settings file
├── src/robotone_teleop_twist.cpp                      # Gamepad message to command, stop timer
├── src/robotone_teleop_node.cpp                       # main()
├── test/test_compute_twist.cpp                        # Test of the arithmetic
├── CMakeLists.txt
└── package.xml
```

## Build and check

In the workspace folder:

```bash
colcon build --packages-select robotone_teleop
colcon test --packages-select robotone_teleop && colcon test-result --verbose
```

The tests check the arithmetic from gamepad message to velocities and the code style. They need
neither a gamepad nor a robot.

## License

GPL-3.0-or-later, see [LICENSE](LICENSE).
