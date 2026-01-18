#ifndef BALANCER_HARDWARE__SERIAL_COMM_HPP_
#define BALANCER_HARDWARE__SERIAL_COMM_HPP_

#include <string>
#include <cstdint>

namespace balancer_hardware
{

struct MotorState
{
  float left_position = 0.0f;   // rad
  float right_position = 0.0f;  // rad
  float left_velocity = 0.0f;   // rad/s
  float right_velocity = 0.0f;  // rad/s
};

struct ImuRawData
{
  float accel[3] = {0, 0, 0};     // m/s²
  float gyro[3] = {0, 0, 0};      // rad/s
};

struct ImuData
{
  float orientation[4] = {0, 0, 0, 1};  // quaternion (x, y, z, w)
  float angular_velocity[3] = {0, 0, 0};
  float linear_acceleration[3] = {0, 0, 0};
};

class SerialComm
{
public:
  SerialComm() = default;
  ~SerialComm();

  bool connect(const std::string& port, int baud_rate);
  void disconnect();
  bool is_connected() const { return fd_ >= 0; }

  bool send_effort_commands(float left_effort, float right_effort);
  bool read_state(MotorState& motor, ImuRawData& imu);
  bool calibrate_imu();

private:
  int fd_ = -1;
  static constexpr size_t BUFFER_SIZE = 256;
  uint8_t read_buffer_[BUFFER_SIZE];

  static constexpr uint8_t HEADER = 0xAA;
  static constexpr uint8_t CMD_SET_EFFORT = 0x01;
  static constexpr uint8_t CMD_GET_STATE = 0x02;
  static constexpr uint8_t CMD_CALIBRATE_IMU = 0x03;

  bool write_bytes(const uint8_t* data, size_t len);
  int read_bytes(uint8_t* data, size_t max_len, int timeout_ms);
};

}  // namespace balancer_hardware

#endif  // BALANCER_HARDWARE__SERIAL_COMM_HPP_
