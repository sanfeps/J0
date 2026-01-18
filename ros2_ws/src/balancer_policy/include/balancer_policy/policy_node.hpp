#ifndef BALANCER_POLICY__POLICY_NODE_HPP_
#define BALANCER_POLICY__POLICY_NODE_HPP_

#include <memory>
#include <vector>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <onnxruntime_cxx_api.h>

namespace balancer_policy
{

class PolicyNode : public rclcpp::Node
{
public:
  explicit PolicyNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  void init_onnx_session();
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void inference_loop();
  std::vector<float> build_observation();

  // ONNX
  std::unique_ptr<Ort::Env> ort_env_;
  std::unique_ptr<Ort::Session> session_;
  Ort::MemoryInfo memory_info_{nullptr};
  std::string input_name_;
  std::string output_name_;
  size_t obs_dim_ = 0;
  size_t action_dim_ = 0;

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // State
  std::mutex state_mutex_;

  // IMU state
  double imu_quat_[4] = {0, 0, 0, 1};  // x, y, z, w
  double ang_vel_x_ = 0.0;
  double ang_vel_y_ = 0.0;
  double ang_vel_z_ = 0.0;

  // Joint state
  double left_wheel_vel_ = 0.0;
  double right_wheel_vel_ = 0.0;

  std::vector<float> prev_actions_;
  bool imu_received_ = false;
  bool joints_received_ = false;

  // Config
  double action_scale_ = 10.0;
  std::vector<double> obs_mean_;
  std::vector<double> obs_std_;
};

}  // namespace balancer_policy

#endif  // BALANCER_POLICY__POLICY_NODE_HPP_
