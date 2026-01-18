#ifndef BALANCER_HARDWARE__BALANCER_HARDWARE_INTERFACE_HPP_
#define BALANCER_HARDWARE__BALANCER_HARDWARE_INTERFACE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "balancer_hardware/serial_comm.hpp"

namespace balancer_hardware
{

class BalancerHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(BalancerHardwareInterface)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo& info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  hardware_interface::return_type write(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  void update_orientation_from_imu(const ImuRawData& raw, double dt);
  void normalize_quaternion();

  std::unique_ptr<SerialComm> serial_;

  // Config
  std::string serial_port_;
  int baud_rate_;
  int encoder_ppr_;
  double gear_ratio_;
  double wheel_radius_;
  double complementary_alpha_ = 0.98;

  // Joint state
  double hw_positions_[2] = {0, 0};
  double hw_velocities_[2] = {0, 0};
  double hw_commands_[2] = {0, 0};

  // IMU state
  double imu_orientation_[4] = {0, 0, 0, 1};  // x, y, z, w
  double imu_angular_velocity_[3] = {0, 0, 0};
  double imu_linear_acceleration_[3] = {0, 0, 0};

  // Orientation estimation
  double roll_ = 0.0;
  double pitch_ = 0.0;
  bool first_imu_reading_ = true;
};

}  // namespace balancer_hardware

#endif  // BALANCER_HARDWARE__BALANCER_HARDWARE_INTERFACE_HPP_
