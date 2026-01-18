#include "balancer_hardware/balancer_hardware_interface.hpp"

#include <cmath>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace balancer_hardware
{

hardware_interface::CallbackReturn BalancerHardwareInterface::on_init(
  const hardware_interface::HardwareInfo& info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  serial_port_ = info_.hardware_parameters.at("serial_port");
  baud_rate_ = std::stoi(info_.hardware_parameters.at("baud_rate"));
  encoder_ppr_ = std::stoi(info_.hardware_parameters.at("encoder_ppr"));
  gear_ratio_ = std::stod(info_.hardware_parameters.at("gear_ratio"));
  wheel_radius_ = std::stod(info_.hardware_parameters.at("wheel_radius"));

  serial_ = std::make_unique<SerialComm>();

  RCLCPP_INFO(rclcpp::get_logger("BalancerHardware"),
    "Configured: port=%s, baud=%d, ppr=%d, gear=%.2f",
    serial_port_.c_str(), baud_rate_, encoder_ppr_, gear_ratio_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn BalancerHardwareInterface::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  for (int i = 0; i < 2; ++i) {
    hw_positions_[i] = 0.0;
    hw_velocities_[i] = 0.0;
    hw_commands_[i] = 0.0;
  }

  roll_ = 0.0;
  pitch_ = 0.0;
  first_imu_reading_ = true;

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn BalancerHardwareInterface::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  if (!serial_->connect(serial_port_, baud_rate_)) {
    RCLCPP_ERROR(rclcpp::get_logger("BalancerHardware"),
      "Failed to connect to %s", serial_port_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("BalancerHardware"), "Hardware activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn BalancerHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  serial_->send_effort_commands(0.0f, 0.0f);
  serial_->disconnect();

  RCLCPP_INFO(rclcpp::get_logger("BalancerHardware"), "Hardware deactivated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
BalancerHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;

  interfaces.emplace_back("left_wheel_joint", hardware_interface::HW_IF_POSITION, &hw_positions_[0]);
  interfaces.emplace_back("left_wheel_joint", hardware_interface::HW_IF_VELOCITY, &hw_velocities_[0]);
  interfaces.emplace_back("right_wheel_joint", hardware_interface::HW_IF_POSITION, &hw_positions_[1]);
  interfaces.emplace_back("right_wheel_joint", hardware_interface::HW_IF_VELOCITY, &hw_velocities_[1]);

  interfaces.emplace_back("imu_sensor", "orientation.x", &imu_orientation_[0]);
  interfaces.emplace_back("imu_sensor", "orientation.y", &imu_orientation_[1]);
  interfaces.emplace_back("imu_sensor", "orientation.z", &imu_orientation_[2]);
  interfaces.emplace_back("imu_sensor", "orientation.w", &imu_orientation_[3]);

  interfaces.emplace_back("imu_sensor", "angular_velocity.x", &imu_angular_velocity_[0]);
  interfaces.emplace_back("imu_sensor", "angular_velocity.y", &imu_angular_velocity_[1]);
  interfaces.emplace_back("imu_sensor", "angular_velocity.z", &imu_angular_velocity_[2]);

  interfaces.emplace_back("imu_sensor", "linear_acceleration.x", &imu_linear_acceleration_[0]);
  interfaces.emplace_back("imu_sensor", "linear_acceleration.y", &imu_linear_acceleration_[1]);
  interfaces.emplace_back("imu_sensor", "linear_acceleration.z", &imu_linear_acceleration_[2]);

  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
BalancerHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;

  interfaces.emplace_back("left_wheel_joint", hardware_interface::HW_IF_EFFORT, &hw_commands_[0]);
  interfaces.emplace_back("right_wheel_joint", hardware_interface::HW_IF_EFFORT, &hw_commands_[1]);

  return interfaces;
}

hardware_interface::return_type BalancerHardwareInterface::read(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
{
  MotorState motor;
  ImuRawData imu_raw;

  if (!serial_->read_state(motor, imu_raw)) {
    return hardware_interface::return_type::ERROR;
  }

  hw_positions_[0] = motor.left_position;
  hw_positions_[1] = motor.right_position;
  hw_velocities_[0] = motor.left_velocity;
  hw_velocities_[1] = motor.right_velocity;

  imu_angular_velocity_[0] = imu_raw.gyro[0];
  imu_angular_velocity_[1] = imu_raw.gyro[1];
  imu_angular_velocity_[2] = imu_raw.gyro[2];

  imu_linear_acceleration_[0] = imu_raw.accel[0];
  imu_linear_acceleration_[1] = imu_raw.accel[1];
  imu_linear_acceleration_[2] = imu_raw.accel[2];

  double dt = period.seconds();
  update_orientation_from_imu(imu_raw, dt);

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type BalancerHardwareInterface::write(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
{
  if (!serial_->send_effort_commands(
        static_cast<float>(hw_commands_[0]),
        static_cast<float>(hw_commands_[1])))
  {
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

void BalancerHardwareInterface::update_orientation_from_imu(const ImuRawData& raw, double dt)
{
  double ax = raw.accel[0];
  double ay = raw.accel[1];
  double az = raw.accel[2];
  double gx = raw.gyro[0];
  double gy = raw.gyro[1];

  double accel_roll = std::atan2(ay, az);
  double accel_pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));

  if (first_imu_reading_) {
    roll_ = accel_roll;
    pitch_ = accel_pitch;
    first_imu_reading_ = false;
  } else {
    roll_ = complementary_alpha_ * (roll_ + gx * dt) + (1.0 - complementary_alpha_) * accel_roll;
    pitch_ = complementary_alpha_ * (pitch_ + gy * dt) + (1.0 - complementary_alpha_) * accel_pitch;
  }

  double cr = std::cos(roll_ * 0.5);
  double sr = std::sin(roll_ * 0.5);
  double cp = std::cos(pitch_ * 0.5);
  double sp = std::sin(pitch_ * 0.5);

  imu_orientation_[0] = sr * cp;           // x
  imu_orientation_[1] = cr * sp;           // y
  imu_orientation_[2] = -sr * sp;          // z
  imu_orientation_[3] = cr * cp;           // w

  normalize_quaternion();
}

void BalancerHardwareInterface::normalize_quaternion()
{
  double norm = std::sqrt(
    imu_orientation_[0] * imu_orientation_[0] +
    imu_orientation_[1] * imu_orientation_[1] +
    imu_orientation_[2] * imu_orientation_[2] +
    imu_orientation_[3] * imu_orientation_[3]);

  if (norm > 1e-9) {
    for (int i = 0; i < 4; ++i) {
      imu_orientation_[i] /= norm;
    }
  }
}

}  // namespace balancer_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  balancer_hardware::BalancerHardwareInterface, hardware_interface::SystemInterface)
