# ODrive CAN Hardware Interface

ROS 2 hardware interface for controlling ODrive devices over SocketCAN. The package provides a `ros2_control` system plugin that exposes steering and wheel joints to a swerve-drive controller.

## Features

- SocketCAN transport for ODrive CAN communication
- `ros2_control` lifecycle hardware interface
- Position command/state interfaces for steering joints
- Velocity command/state interfaces for wheel joints
- CAN receive, transmit, and watchdog threads
- Shared-memory integration support
- Utility nodes for homing, calibration, idle, and closed-loop testing

## ROS 2 Package

The ROS 2 package is located at:

```text
odrive_can_interface/
```

Plugin:

```text
odrive_can_interface/OdriveCANSystem
```

The plugin description is exported through `odrive_can_interface.xml`.

## Requirements

- ROS 2 with `ament_cmake`
- `rclcpp`
- `rclcpp_lifecycle`
- `hardware_interface`
- `pluginlib`
- `diagnostic_msgs`
- Linux SocketCAN
- The companion packages referenced by the launch files:
  - `swerve_base_description`
  - `swerve_controller`
  - `hardware_system_handler`

## CAN Setup

The example URDF uses `can0` at `500000` baud.

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
ip -details link show can0
```

The CAN interface and bitrate can be changed in the `<hardware>` section of `urdf/swerve_base_description.urdf.xacro`.

The example motor/joint IDs are:

| Joint | CAN node ID | Interface |
|---|---:|---|
| `FrontDriver_Joint` | 1 | Position |
| `RearLeftDriver_Joint` | 3 | Position |
| `RearRightDriver_Joint` | 5 | Position |
| `FrontWheel_Joint` | 0 | Velocity |
| `RearLeftWheel_Joint` | 2 | Velocity |
| `RearRightWheel_Joint` | 4 | Velocity |

## Build

From a ROS 2 workspace containing this repository:

```bash
colcon build --symlink-install --packages-select odrive_can_interface
source install/setup.bash
```

If companion packages are in the workspace, build the complete workspace or add them to the build command:

```bash
colcon build --symlink-install
source install/setup.bash
```

## Run

Start the hardware interface and controllers:

```bash
ros2 launch odrive_can_interface swerve.launch.py
```

Start the hardware interface and shared-memory teleoperation:

```bash
ros2 launch odrive_can_interface shm_teleop.launch.py
```

Launch arguments:

```bash
ros2 launch odrive_can_interface swerve.launch.py use_teleop:=true
ros2 launch odrive_can_interface shm_teleop.launch.py teleop_rate:=200 teleop_terminal:=xterm
```

## Utility Nodes

The package installs these utility executables:

| Executable | Purpose |
|---|---|
| `odrive_homing` | Run an initial homing sequence on configured motors |
| `odrive_close_loop` | Enter closed-loop control for testing |
| `odrive_idle` | Set motors to idle |
| `odrive_calib` | Run motor calibration |

Run a utility from a sourced ROS 2 workspace:

```bash
ros2 run odrive_can_interface odrive_homing
```

Replace `odrive_homing` with `odrive_close_loop`, `odrive_idle`, or `odrive_calib` as needed.

> Use CAN utilities and motor control only with the motors mechanically secured and with emergency-stop procedures available.

## Project Layout

```text
odrive_can_interface/
├── include/odrive_can_interface/  Hardware interface and CAN headers
├── src/                           Plugin implementation and utility nodes
├── launch/                        ROS 2 launch files
├── urdf/                          Swerve robot and ros2_control description
├── CMakeLists.txt                 Build and install rules
├── package.xml                    ROS 2 package metadata
└── odrive_can_interface.xml       Pluginlib export
```

## License

The package license is not yet declared in `package.xml`; individual source files may contain separate license headers. Confirm licensing before redistribution.
