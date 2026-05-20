# wit_ros2_imu_cpp

C++ ROS 2 driver for [WIT Motion](https://witmotion.com) IMU sensors connected over serial (TTL, CAN bridge, or RS-485).

Publishes `sensor_msgs/Imu` and a custom `imu_msg/ImuData` message that adds roll/pitch/yaw Euler angles. Supports all six WIT protocol variants across standard and high-precision firmware.

## Dependencies

| Package | Notes |
|---|---|
| `rclcpp` | ROS 2 C++ client library |
| `rclcpp_components` | Composable node support |
| `sensor_msgs` | `sensor_msgs/Imu` message |
| [`imu_msg`](https://github.com/ziruifan/imu_msg) | Custom message (`imu_msg/ImuData`), must to be cloned and built alongside this package |

No external (non-ROS) libraries are required; serial I/O uses POSIX `termios` directly.

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select imu_msg wit_ros2_imu_cpp
source install/setup.bash
```

## Usage

### Launch file (recommended)

```bash
ros2 launch wit_ros2_imu_cpp imu_driver.launch.py
```

Common overrides:

```bash
# Different port
ros2 launch wit_ros2_imu_cpp imu_driver.launch.py port:=/dev/ttyUSB0

# RS-485 high-precision firmware
ros2 launch wit_ros2_imu_cpp imu_driver.launch.py protocol:=RS485_HIGH port:=/dev/ttyUSB0

# Enable terminal output
ros2 launch wit_ros2_imu_cpp imu_driver.launch.py print_data:=true

# Two IMUs on one machine using namespaces
ros2 launch wit_ros2_imu_cpp imu_driver.launch.py namespace:=imu_front port:=/dev/ttyUSB0
ros2 launch wit_ros2_imu_cpp imu_driver.launch.py namespace:=imu_rear  port:=/dev/ttyUSB1

# Load a custom parameters file
ros2 launch wit_ros2_imu_cpp imu_driver.launch.py params_file:=/path/to/my_imu.yaml
```

### Direct run

```bash
ros2 run wit_ros2_imu_cpp imu_driver_node \
  --ros-args \
  -p port:=/dev/ttyUSB0 \
  -p baudrate:=115200 \
  -p protocol:=TTL_STD
```

## Parameters

All parameters can be set in the YAML config file (`config/imu_params.yaml`) or overridden at launch.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `port` | string | `/dev/imu_usb` | Serial port device path |
| `baudrate` | int | `9600` | Baud rate. Supported: 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 |
| `protocol` | string | `TTL_STD` | Protocol variant (see table below) |
| `modbusID` | int | `80` (0x50) | RS-485 Modbus device address. Only used with `RS485_*` protocols |
| `frame_id` | string | `imu_link` | TF frame ID stamped on all published messages |
| `print_data` | bool | `false` | Print sensor readings to the terminal at 10 Hz |

### Protocol variants

| Value | Interface | Precision | Angle bits |
|---|---|---|---|
| `TTL_STD` | TTL / USB-UART | Standard | 16-bit |
| `TTL_HIGH` | TTL / USB-UART | High | 32-bit |
| `CAN_STD` | CAN bus bridge | Standard | 16-bit |
| `CAN_HIGH` | CAN bus bridge | High | 32-bit |
| `RS485_STD` | RS-485 Modbus RTU | Standard | 16-bit |
| `RS485_HIGH` | RS-485 Modbus RTU | High | 32-bit |

## Published topics

| Topic | Type | Description |
|---|---|---|
| `imu/data` | `sensor_msgs/Imu` | Linear acceleration (m/s²), angular velocity (rad/s), orientation quaternion |
| `imu/ImuDataWithRPY` | `imu_msg/ImuData` | Same as above plus roll/pitch/yaw in degrees |

Topics are published under the node namespace when one is set (e.g. `/imu_front/imu/data`).

## Serial port permissions

On most Linux systems the serial port is owned by the `dialout` group:

```bash
sudo usermod -aG dialout $USER
# Log out and back in for the change to take effect
```

Alternatively, create a udev rule to assign a fixed symlink to your IMU:

```
# /etc/udev/rules.d/99-wit-imu.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="imu_usb"
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Replace `idVendor` / `idProduct` with the values from `lsusb` for your specific USB-serial adapter.
