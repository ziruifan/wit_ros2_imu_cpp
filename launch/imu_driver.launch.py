from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("wit_ros2_imu_cpp")
    default_params = PathJoinSubstitution([pkg_share, "config", "imu_params.yaml"])

    return LaunchDescription([
        # ── Overridable arguments ───────────────────────────────────────────
        DeclareLaunchArgument(
            "port",
            default_value="/dev/imu_usb",
            description="Serial port device (e.g. /dev/ttyUSB0)",
        ),
        DeclareLaunchArgument(
            "protocol",
            default_value="TTL_STD",
            description=(
                "Protocol type: TTL_STD | TTL_HIGH | "
                "CAN_STD | CAN_HIGH | RS485_STD | RS485_HIGH"
            ),
        ),
        DeclareLaunchArgument(
            "frame_id",
            default_value="imu_link",
            description="TF frame ID stamped on published messages",
        ),
        DeclareLaunchArgument(
            "namespace",
            default_value="",
            description="Node namespace (useful for multi-IMU setups)",
        ),
        DeclareLaunchArgument(
            "print_data",
            default_value="false",
            description="Print IMU data to the terminal at 10 Hz",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Absolute path to a YAML parameters file",
        ),

        # ── Node ────────────────────────────────────────────────────────────
        Node(
            package="wit_ros2_imu_cpp",
            executable="imu_driver_node",
            name="imu_driver",
            namespace=LaunchConfiguration("namespace"),
            output="screen",
            emulate_tty=True,
            parameters=[
                # Base config from file; CLI args override individual keys.
                LaunchConfiguration("params_file"),
                {
                    "port":      LaunchConfiguration("port"),
                    "protocol":  LaunchConfiguration("protocol"),
                    "frame_id":  LaunchConfiguration("frame_id"),
                    "print_data": ParameterValue(LaunchConfiguration("print_data"), value_type=bool),
                },
            ],
        ),
    ])
