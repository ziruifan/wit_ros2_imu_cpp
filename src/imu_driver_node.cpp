#include "wit_ros2_imu_cpp/imu_driver_node.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "rclcpp_components/register_node_macro.hpp"

namespace {

speed_t baudToTermios(int baud)
{
  switch (baud) {
    case 4800:   return B4800;
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default:
      throw std::invalid_argument("Unsupported baudrate: " + std::to_string(baud));
  }
}

int16_t readLE16(const uint8_t * buf, size_t offset)
{
  return static_cast<int16_t>(
    static_cast<uint16_t>(buf[offset]) |
    (static_cast<uint16_t>(buf[offset + 1]) << 8));
}

int16_t readBE16(const uint8_t * buf, size_t offset)
{
  return static_cast<int16_t>(
    (static_cast<uint16_t>(buf[offset]) << 8) |
    static_cast<uint16_t>(buf[offset + 1]));
}

}  // namespace

namespace wit_ros2_imu_cpp {

// ============================================================
// Construction
// ============================================================

ImuDriverNode::ImuDriverNode(const rclcpp::NodeOptions & options)
: Node("imu_driver", options), fd_(-1)
{
  declare_parameter("port",      "/dev/imu_usb");
  declare_parameter("baudrate",  9600);
  declare_parameter("protocol",  "TTL_STD");
  declare_parameter("modbusID",  0x50);
  declare_parameter("frame_id",  "imu_link");
  declare_parameter("print_data", false);

  port_      = get_parameter("port").as_string();
  baudrate_  = static_cast<int>(get_parameter("baudrate").as_int());
  modbus_id_ = static_cast<uint8_t>(get_parameter("modbusID").as_int());
  frame_id_  = get_parameter("frame_id").as_string();
  print_data_ = get_parameter("print_data").as_bool();
  protocol_  = parseProtocol(get_parameter("protocol").as_string());

  openSerial();

  imu_pub_     = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
  imu_rpy_pub_ = create_publisher<imu_msg::msg::ImuData>("imu/ImuDataWithRPY", 10);

  timer_ = create_wall_timer(
    std::chrono::milliseconds(1),
    std::bind(&ImuDriverNode::timerCallback, this));

  if (print_data_) {
    print_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&ImuDriverNode::printMsg, this));
  }
}

ImuDriverNode::~ImuDriverNode()
{
  closeSerial();
}

// ============================================================
// Serial port
// ============================================================

void ImuDriverNode::openSerial()
{
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    throw std::runtime_error("Failed to open serial port: " + port_);
  }

  termios tty{};
  tcgetattr(fd_, &tty);
  speed_t speed = baudToTermios(baudrate_);
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  cfmakeraw(&tty);
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 0;
  tcsetattr(fd_, TCSANOW, &tty);

  RCLCPP_INFO(get_logger(), "Serial opened: %s @ %d baud", port_.c_str(), baudrate_);
}

void ImuDriverNode::closeSerial()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
    RCLCPP_INFO(get_logger(), "Serial port closed");
  }
}

void ImuDriverNode::readSerial()
{
  uint8_t tmp[256];
  ssize_t n = ::read(fd_, tmp, sizeof(tmp));
  if (n > 0) {
    rx_buffer_.insert(rx_buffer_.end(), tmp, tmp + n);
  }
}

// ============================================================
// Timer callback
// ============================================================

void ImuDriverNode::timerCallback()
{
  if (protocol_ == Protocol::RS485_STD || protocol_ == Protocol::RS485_HIGH) {
    const int64_t now = get_clock()->now().nanoseconds();

    if (!waiting_response_) {
      current_request_addr_ = kModbusAddrList[modbus_index_];
      const uint16_t reg_count =
        (protocol_ == Protocol::RS485_HIGH && current_request_addr_ == 0x3D) ? 6 : 3;
      const auto cmd = buildModbusReadCmd(current_request_addr_, reg_count);
      if (::write(fd_, cmd.data(), cmd.size()) < 0) {
        RCLCPP_WARN(get_logger(), "Serial write failed");
      }
      waiting_response_ = true;
      last_send_time_   = now;
    } else if (now - last_send_time_ > 50'000'000LL) {  // 50 ms timeout
      RCLCPP_DEBUG(get_logger(), "Modbus timeout on addr 0x%02X", current_request_addr_);
      waiting_response_     = false;
      current_request_addr_ = 0;
      modbus_index_ = (modbus_index_ + 1) % static_cast<int>(kModbusAddrList.size());
    }
  }

  readSerial();
  parseBuffer();
}

// ============================================================
// Buffer parsing
// ============================================================

void ImuDriverNode::parseBuffer()
{
  while (true) {
    if (protocol_ == Protocol::TTL_STD || protocol_ == Protocol::TTL_HIGH) {
      if (rx_buffer_.size() < 11) return;

      if (rx_buffer_[0] != 0x55) { rx_buffer_.erase(rx_buffer_.begin()); continue; }

      std::vector<uint8_t> frame(rx_buffer_.begin(), rx_buffer_.begin() + 11);
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + 11);

      if (!ttlChecksum(frame)) continue;
      handleTTLFrame(frame);

    } else if (protocol_ == Protocol::CAN_STD || protocol_ == Protocol::CAN_HIGH) {
      if (rx_buffer_.size() < 8) return;

      if (rx_buffer_[0] != 0x55) { rx_buffer_.erase(rx_buffer_.begin()); continue; }

      std::vector<uint8_t> frame(rx_buffer_.begin(), rx_buffer_.begin() + 8);
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + 8);

      handleCanFrame(frame);

    } else {  // RS485_STD / RS485_HIGH
      if (rx_buffer_.size() < 5) return;

      if (rx_buffer_[0] != modbus_id_) { rx_buffer_.erase(rx_buffer_.begin()); continue; }
      if (rx_buffer_[1] != 0x03)       { rx_buffer_.erase(rx_buffer_.begin()); continue; }

      const size_t byte_count = rx_buffer_[2];
      const size_t frame_len  = 3 + byte_count + 2;

      if (rx_buffer_.size() < frame_len) return;

      std::vector<uint8_t> frame(rx_buffer_.begin(), rx_buffer_.begin() + frame_len);

      // Modbus CRC is appended [CRC_L, CRC_H]
      const uint16_t recv_crc = static_cast<uint16_t>(frame[frame_len - 2]) |
                                (static_cast<uint16_t>(frame[frame_len - 1]) << 8);
      const uint16_t calc_crc = modbusCRC(frame.data(), frame_len - 2);

      if (recv_crc != calc_crc) { rx_buffer_.erase(rx_buffer_.begin()); continue; }

      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + frame_len);
      handleModbusFrame(frame);
    }
  }
}

// ============================================================
// Frame handlers
// ============================================================

void ImuDriverNode::handleTTLFrame(const std::vector<uint8_t> & frame)
{
  const uint8_t data_type = frame[1];

  if (protocol_ == Protocol::TTL_STD) {
    const int16_t v0 = readLE16(frame.data(), 2);
    const int16_t v1 = readLE16(frame.data(), 4);
    const int16_t v2 = readLE16(frame.data(), 6);
    switch (data_type) {
      case 0x51: acc_data_   = {v0, v1, v2}; break;
      case 0x52: gyro_data_  = {v0, v1, v2}; break;
      case 0x53: angle_data_ = {v0, v1, v2}; break;
      case 0x54: mag_data_   = {v0, v1, v2}; break;
      default: return;
    }
  } else {  // TTL_HIGH
    if (data_type == 0x51 || data_type == 0x52 || data_type == 0x54) {
      const int16_t v0 = readLE16(frame.data(), 2);
      const int16_t v1 = readLE16(frame.data(), 4);
      const int16_t v2 = readLE16(frame.data(), 6);
      switch (data_type) {
        case 0x51: acc_data_  = {v0, v1, v2}; break;
        case 0x52: gyro_data_ = {v0, v1, v2}; break;
        case 0x54: mag_data_  = {v0, v1, v2}; break;
        default: break;
      }
    } else if (data_type == 0x53) {
      // 32-bit angle: low16 @ frame[4:6], high16 (signed) @ frame[6:8], axis @ frame[2]
      const uint16_t low16  = static_cast<uint16_t>(frame[4]) | (static_cast<uint16_t>(frame[5]) << 8);
      const int16_t  high16 = static_cast<int16_t>(
        static_cast<uint16_t>(frame[6]) | (static_cast<uint16_t>(frame[7]) << 8));
      const int32_t  val    = (static_cast<int32_t>(high16) << 16) | low16;
      switch (frame[2]) {
        case 0x01: angle_data_[0] = val; break;
        case 0x02: angle_data_[1] = val; break;
        case 0x03: angle_data_[2] = val; break;
        default: return;
      }
    } else {
      return;
    }
  }

  publishImu();
}

void ImuDriverNode::handleCanFrame(const std::vector<uint8_t> & frame)
{
  const uint8_t data_type = frame[1];

  if (protocol_ == Protocol::CAN_STD) {
    const int16_t v0 = readLE16(frame.data(), 2);
    const int16_t v1 = readLE16(frame.data(), 4);
    const int16_t v2 = readLE16(frame.data(), 6);
    switch (data_type) {
      case 0x51: acc_data_   = {v0, v1, v2}; break;
      case 0x52: gyro_data_  = {v0, v1, v2}; break;
      case 0x53: angle_data_ = {v0, v1, v2}; break;
      case 0x54: mag_data_   = {v0, v1, v2}; break;
      default: return;
    }
  } else {  // CAN_HIGH
    if (data_type == 0x51 || data_type == 0x52 || data_type == 0x54) {
      const int16_t v0 = readLE16(frame.data(), 2);
      const int16_t v1 = readLE16(frame.data(), 4);
      const int16_t v2 = readLE16(frame.data(), 6);
      switch (data_type) {
        case 0x51: acc_data_  = {v0, v1, v2}; break;
        case 0x52: gyro_data_ = {v0, v1, v2}; break;
        case 0x54: mag_data_  = {v0, v1, v2}; break;
        default: break;
      }
    } else if (data_type == 0x53) {
      const uint16_t low16  = static_cast<uint16_t>(frame[4]) | (static_cast<uint16_t>(frame[5]) << 8);
      const int16_t  high16 = static_cast<int16_t>(
        static_cast<uint16_t>(frame[6]) | (static_cast<uint16_t>(frame[7]) << 8));
      const int32_t  val    = (static_cast<int32_t>(high16) << 16) | low16;
      switch (frame[2]) {
        case 0x01: angle_data_[0] = val; break;
        case 0x02: angle_data_[1] = val; break;
        case 0x03: angle_data_[2] = val; break;
        default: return;
      }
    } else {
      return;
    }
  }

  publishImu();
}

void ImuDriverNode::handleModbusFrame(const std::vector<uint8_t> & frame)
{
  const size_t    byte_count = frame[2];
  const uint8_t * data       = frame.data() + 3;
  const uint8_t   addr       = current_request_addr_;
  bool            valid      = false;

  if (protocol_ == Protocol::RS485_STD) {
    if (byte_count == 6) {
      switch (addr) {
        case 0x34: acc_data_   = {readBE16(data,0), readBE16(data,2), readBE16(data,4)}; valid = true; break;
        case 0x37: gyro_data_  = {readBE16(data,0), readBE16(data,2), readBE16(data,4)}; valid = true; break;
        case 0x3A: mag_data_   = {readBE16(data,0), readBE16(data,2), readBE16(data,4)}; valid = true; break;
        case 0x3D: angle_data_ = {readBE16(data,0), readBE16(data,2), readBE16(data,4)}; valid = true; break;
        default: break;
      }
    }
  } else {  // RS485_HIGH
    if (addr == 0x3D) {
      if (byte_count == 12) {
        // Each axis occupies two big-endian registers, transmitted low-word first.
        // Combined as: (high_reg << 16) | low_reg, where each register is big-endian.
        auto parse32 = [&](size_t o) -> int32_t {
          const uint32_t raw =
            (static_cast<uint32_t>(data[o + 2]) << 24) |
            (static_cast<uint32_t>(data[o + 3]) << 16) |
            (static_cast<uint32_t>(data[o + 0]) <<  8) |
             static_cast<uint32_t>(data[o + 1]);
          return static_cast<int32_t>(raw);
        };
        angle_data_ = {parse32(0), parse32(4), parse32(8)};
        valid = true;
      }
    } else if (byte_count == 6) {
      switch (addr) {
        case 0x34: acc_data_  = {readBE16(data,0), readBE16(data,2), readBE16(data,4)}; valid = true; break;
        case 0x37: gyro_data_ = {readBE16(data,0), readBE16(data,2), readBE16(data,4)}; valid = true; break;
        case 0x3A: mag_data_  = {readBE16(data,0), readBE16(data,2), readBE16(data,4)}; valid = true; break;
        default: break;
      }
    }
  }

  if (valid) publishImu();

  waiting_response_ = false;
  modbus_index_ = (modbus_index_ + 1) % static_cast<int>(kModbusAddrList.size());
}

// ============================================================
// Publish
// ============================================================

void ImuDriverNode::publishImu()
{
  constexpr double kAccScale   = 16.0 / 32768.0;
  constexpr double kGyroScale  = 2000.0 / 32768.0;
  constexpr double kDegToRad   = M_PI / 180.0;

  const double ax = acc_data_[0] * kAccScale;
  const double ay = acc_data_[1] * kAccScale;
  const double az = acc_data_[2] * kAccScale;

  const double gx = gyro_data_[0] * kGyroScale * kDegToRad;
  const double gy = gyro_data_[1] * kGyroScale * kDegToRad;
  const double gz = gyro_data_[2] * kGyroScale * kDegToRad;

  double roll, pitch, yaw;
  if (protocol_ == Protocol::TTL_HIGH ||
      protocol_ == Protocol::CAN_HIGH ||
      protocol_ == Protocol::RS485_HIGH)
  {
    roll  = angle_data_[0] / 1000.0 * kDegToRad;
    pitch = angle_data_[1] / 1000.0 * kDegToRad;
    yaw   = angle_data_[2] / 1000.0 * kDegToRad;
  } else {
    constexpr double kAngleScale = 180.0 / 32768.0;
    roll  = angle_data_[0] * kAngleScale * kDegToRad;
    pitch = angle_data_[1] * kAngleScale * kDegToRad;
    yaw   = angle_data_[2] * kAngleScale * kDegToRad;
  }

  acc_   = {ax, ay, az};
  gyro_  = {gx, gy, gz};
  angle_ = {roll, pitch, yaw};
  mag_   = {
    static_cast<double>(mag_data_[0]),
    static_cast<double>(mag_data_[1]),
    static_cast<double>(mag_data_[2])};

  const auto q = eulerToQuaternion(roll, pitch, yaw);

  auto imu_msg           = sensor_msgs::msg::Imu{};
  imu_msg.header.stamp    = get_clock()->now();
  imu_msg.header.frame_id = frame_id_;

  imu_msg.linear_acceleration.x = ax;
  imu_msg.linear_acceleration.y = ay;
  imu_msg.linear_acceleration.z = az;

  imu_msg.angular_velocity.x = gx;
  imu_msg.angular_velocity.y = gy;
  imu_msg.angular_velocity.z = gz;

  imu_msg.orientation.x = q[0];
  imu_msg.orientation.y = q[1];
  imu_msg.orientation.z = q[2];
  imu_msg.orientation.w = q[3];

  imu_pub_->publish(imu_msg);

  auto rpy_msg    = imu_msg::msg::ImuData{};
  rpy_msg.header  = imu_msg.header;
  rpy_msg.imu     = imu_msg;
  rpy_msg.roll    = roll  / kDegToRad;
  rpy_msg.pitch   = pitch / kDegToRad;
  rpy_msg.yaw     = yaw   / kDegToRad;

  imu_rpy_pub_->publish(rpy_msg);
}

// ============================================================
// Console print
// ============================================================

void ImuDriverNode::printMsg()
{
  constexpr double kRadToDeg = 180.0 / M_PI;
  std::printf("Accel: x=%+12.3f | y=%+12.3f | z=%+12.3f m/s²\n",
    acc_[0], acc_[1], acc_[2]);
  std::printf("Gyro:  x=%+12.3f | y=%+12.3f | z=%+12.3f °/s\n",
    gyro_[0] * kRadToDeg, gyro_[1] * kRadToDeg, gyro_[2] * kRadToDeg);
  std::printf("Angle: x=%+12.3f | y=%+12.3f | z=%+12.3f °\n",
    angle_[0] * kRadToDeg, angle_[1] * kRadToDeg, angle_[2] * kRadToDeg);
  std::printf("Mag:   x=%+12.3f | y=%+12.3f | z=%+12.3f\n",
    mag_[0], mag_[1], mag_[2]);
  std::printf("\033[H\033[J");  // clear screen
}

// ============================================================
// Utilities
// ============================================================

std::vector<uint8_t> ImuDriverNode::buildModbusReadCmd(uint8_t addr, uint16_t length)
{
  std::vector<uint8_t> frame = {
    modbus_id_,
    0x03,
    static_cast<uint8_t>((addr   >> 8) & 0xFF),
    static_cast<uint8_t>( addr         & 0xFF),
    static_cast<uint8_t>((length >> 8) & 0xFF),
    static_cast<uint8_t>( length       & 0xFF),
  };
  const uint16_t crc = modbusCRC(frame.data(), frame.size());
  frame.push_back( crc        & 0xFF);   // CRC_L
  frame.push_back((crc >> 8)  & 0xFF);   // CRC_H
  return frame;
}

bool ImuDriverNode::ttlChecksum(const std::vector<uint8_t> & frame)
{
  uint8_t sum = 0;
  for (int i = 0; i < 10; ++i) sum += frame[i];
  return sum == frame[10];
}

uint16_t ImuDriverNode::modbusCRC(const uint8_t * data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x0001) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

std::array<double, 4> ImuDriverNode::eulerToQuaternion(double roll, double pitch, double yaw)
{
  const double cy = std::cos(yaw   * 0.5);
  const double sy = std::sin(yaw   * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cr = std::cos(roll  * 0.5);
  const double sr = std::sin(roll  * 0.5);

  return {
    sr * cp * cy - cr * sp * sy,   // x
    cr * sp * cy + sr * cp * sy,   // y
    cr * cp * sy - sr * sp * cy,   // z
    cr * cp * cy + sr * sp * sy,   // w
  };
}

ImuDriverNode::Protocol ImuDriverNode::parseProtocol(const std::string & s)
{
  if (s == "TTL_STD")    return Protocol::TTL_STD;
  if (s == "TTL_HIGH")   return Protocol::TTL_HIGH;
  if (s == "CAN_STD")    return Protocol::CAN_STD;
  if (s == "CAN_HIGH")   return Protocol::CAN_HIGH;
  if (s == "RS485_STD")  return Protocol::RS485_STD;
  if (s == "RS485_HIGH") return Protocol::RS485_HIGH;
  throw std::invalid_argument("Unknown protocol: " + s);
}

}  // namespace wit_ros2_imu_cpp

RCLCPP_COMPONENTS_REGISTER_NODE(wit_ros2_imu_cpp::ImuDriverNode)
