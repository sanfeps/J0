#include "balancer_hardware/serial_comm.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>

namespace balancer_hardware
{

SerialComm::~SerialComm()
{
  disconnect();
}

bool SerialComm::connect(const std::string& port, int baud_rate)
{
  fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    return false;
  }

  struct termios tty;
  memset(&tty, 0, sizeof(tty));

  if (tcgetattr(fd_, &tty) != 0) {
    close(fd_);
    fd_ = -1;
    return false;
  }

  speed_t speed;
  switch (baud_rate) {
    case 9600: speed = B9600; break;
    case 19200: speed = B19200; break;
    case 38400: speed = B38400; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    case 230400: speed = B230400; break;
    default: speed = B115200;
  }

  cfsetospeed(&tty, speed);
  cfsetispeed(&tty, speed);

  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
  tty.c_oflag &= ~OPOST;

  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 1;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    close(fd_);
    fd_ = -1;
    return false;
  }

  tcflush(fd_, TCIOFLUSH);
  return true;
}

void SerialComm::disconnect()
{
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
}

bool SerialComm::send_effort_commands(float left_effort, float right_effort)
{
  uint8_t packet[11];
  packet[0] = HEADER;
  packet[1] = CMD_SET_EFFORT;
  packet[2] = 8;  // payload length

  memcpy(&packet[3], &left_effort, 4);
  memcpy(&packet[7], &right_effort, 4);

  return write_bytes(packet, 11);
}

bool SerialComm::read_state(MotorState& motor, ImuRawData& imu)
{
  // Request state from ESP32
  uint8_t request[3] = {HEADER, CMD_GET_STATE, 0};
  if (!write_bytes(request, 3)) {
    return false;
  }

  // Response format: [HEADER][CMD][LEN=40][DATA: 40 bytes]
  // DATA: left_pos(4) + right_pos(4) + left_vel(4) + right_vel(4) +
  //       ax(4) + ay(4) + az(4) + gx(4) + gy(4) + gz(4) = 40 bytes
  constexpr int RESPONSE_LEN = 43;  // header + cmd + len + 40 bytes data

  int total_read = 0;
  int attempts = 0;
  while (total_read < RESPONSE_LEN && attempts < 10) {
    int bytes = read_bytes(read_buffer_ + total_read, RESPONSE_LEN - total_read, 5);
    if (bytes > 0) {
      total_read += bytes;
    }
    attempts++;
  }

  if (total_read < RESPONSE_LEN) {
    return false;
  }

  if (read_buffer_[0] != HEADER || read_buffer_[1] != CMD_GET_STATE) {
    return false;
  }

  size_t offset = 3;  // skip header, cmd, len

  memcpy(&motor.left_position, &read_buffer_[offset], 4);
  offset += 4;
  memcpy(&motor.right_position, &read_buffer_[offset], 4);
  offset += 4;
  memcpy(&motor.left_velocity, &read_buffer_[offset], 4);
  offset += 4;
  memcpy(&motor.right_velocity, &read_buffer_[offset], 4);
  offset += 4;

  memcpy(&imu.accel[0], &read_buffer_[offset], 4);
  offset += 4;
  memcpy(&imu.accel[1], &read_buffer_[offset], 4);
  offset += 4;
  memcpy(&imu.accel[2], &read_buffer_[offset], 4);
  offset += 4;

  memcpy(&imu.gyro[0], &read_buffer_[offset], 4);
  offset += 4;
  memcpy(&imu.gyro[1], &read_buffer_[offset], 4);
  offset += 4;
  memcpy(&imu.gyro[2], &read_buffer_[offset], 4);

  return true;
}

bool SerialComm::calibrate_imu()
{
  uint8_t request[3] = {HEADER, CMD_CALIBRATE_IMU, 0};
  if (!write_bytes(request, 3)) {
    return false;
  }

  // Wait for response
  int bytes = read_bytes(read_buffer_, 4, 2000);  // 2s timeout for calibration
  if (bytes < 4) {
    return false;
  }

  return read_buffer_[0] == HEADER &&
         read_buffer_[1] == CMD_CALIBRATE_IMU &&
         read_buffer_[3] == 0x01;
}

bool SerialComm::write_bytes(const uint8_t* data, size_t len)
{
  if (fd_ < 0) return false;
  return write(fd_, data, len) == static_cast<ssize_t>(len);
}

int SerialComm::read_bytes(uint8_t* data, size_t max_len, int timeout_ms)
{
  if (fd_ < 0) return -1;

  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(fd_, &fds);

  struct timeval tv;
  tv.tv_sec = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;

  int ready = select(fd_ + 1, &fds, nullptr, nullptr, &tv);
  if (ready <= 0) return ready;

  return read(fd_, data, max_len);
}

}  // namespace balancer_hardware
