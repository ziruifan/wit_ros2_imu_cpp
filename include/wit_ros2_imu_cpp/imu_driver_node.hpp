#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/vector3.hpp"

namespace wit_ros2_imu_cpp {

class ImuDriverNode : public rclcpp::Node
{
public:
  explicit ImuDriverNode(const rclcpp::NodeOptions & options);
  ~ImuDriverNode();

private:
  enum class Protocol { TTL_STD, TTL_HIGH, CAN_STD, CAN_HIGH, RS485_STD, RS485_HIGH };

  // parameters
  std::string port_;
  std::string frame_id_;
  int         baudrate_;
  int         fd_;
  Protocol    protocol_;
  uint8_t     modbus_id_;
  bool        print_data_;

  // receive buffer
  std::vector<uint8_t> rx_buffer_;

  // raw sensor data (device units)
  std::array<int32_t, 3> acc_data_{};
  std::array<int32_t, 3> gyro_data_{};
  std::array<int32_t, 3> angle_data_{};
  std::array<int32_t, 3> mag_data_{};

  // processed data (SI / radians)
  std::array<double, 3> acc_{};
  std::array<double, 3> gyro_{};
  std::array<double, 3> angle_{};
  std::array<double, 3> mag_{};

  // RS-485 Modbus polling state
  static constexpr std::array<uint8_t, 4> kModbusAddrList{0x34, 0x37, 0x3A, 0x3D};
  int     modbus_index_{0};
  bool    waiting_response_{false};
  int64_t last_send_time_{0};
  uint8_t current_request_addr_{0};

  // ROS interfaces
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr          imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr    imu_rpy_pub_;
  rclcpp::TimerBase::SharedPtr                             timer_;
  rclcpp::TimerBase::SharedPtr                             print_timer_;

  // serial
  void openSerial();
  void closeSerial();
  void readSerial();

  // callbacks
  void timerCallback();
  void printMsg();

  // parsing
  void parseBuffer();
  void handleTTLFrame(const std::vector<uint8_t> & frame);
  void handleCanFrame(const std::vector<uint8_t> & frame);
  void handleModbusFrame(const std::vector<uint8_t> & frame);

  // publishing
  void publishImu();

  // utilities
  std::vector<uint8_t> buildModbusReadCmd(uint8_t addr, uint16_t length);

  static bool                  ttlChecksum(const std::vector<uint8_t> & frame);
  static uint16_t              modbusCRC(const uint8_t * data, size_t len);
  static std::array<double, 4> eulerToQuaternion(double roll, double pitch, double yaw);
  static Protocol              parseProtocol(const std::string & s);
};

}  // namespace wit_ros2_imu_cpp
