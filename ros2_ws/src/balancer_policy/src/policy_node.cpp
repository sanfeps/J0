#include "balancer_policy/policy_node.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace balancer_policy
{

PolicyNode::PolicyNode(const rclcpp::NodeOptions& options)
  : Node("policy_node", options),
    memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
{
  declare_parameter("model_path", "");
  declare_parameter("inference_rate", 60.0);  // Matches Isaac Lab: dt=1/120, decimation=2
  declare_parameter("action_scale", 10.0);    // Matches Isaac Lab JointEffortActionCfg scale
  declare_parameter("obs_mean", std::vector<double>{});
  declare_parameter("obs_std", std::vector<double>{});

  action_scale_ = get_parameter("action_scale").as_double();
  obs_mean_ = get_parameter("obs_mean").as_double_array();
  obs_std_ = get_parameter("obs_std").as_double_array();

  init_onnx_session();

  prev_actions_.resize(action_dim_, 0.0f);

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "imu/data", rclcpp::SensorDataQoS(),
    std::bind(&PolicyNode::imu_callback, this, std::placeholders::_1));

  joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::SensorDataQoS(),
    std::bind(&PolicyNode::joint_state_callback, this, std::placeholders::_1));

  // Publish effort commands (torques)
  cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "forward_effort_controller/commands", 10);

  double rate = get_parameter("inference_rate").as_double();
  auto period = std::chrono::duration<double>(1.0 / rate);
  timer_ = create_wall_timer(period, std::bind(&PolicyNode::inference_loop, this));

  RCLCPP_INFO(get_logger(), "Policy node ready: obs_dim=%zu, action_dim=%zu, rate=%.1fHz, action_scale=%.1f",
    obs_dim_, action_dim_, rate, action_scale_);
}

void PolicyNode::init_onnx_session()
{
  std::string model_path = get_parameter("model_path").as_string();
  if (model_path.empty()) {
    throw std::runtime_error("model_path parameter is required");
  }

  ort_env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "balancer_policy");

  Ort::SessionOptions session_options;
  session_options.SetIntraOpNumThreads(1);
  session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

  session_ = std::make_unique<Ort::Session>(*ort_env_, model_path.c_str(), session_options);

  Ort::AllocatorWithDefaultOptions allocator;

  auto input_name_ptr = session_->GetInputNameAllocated(0, allocator);
  input_name_ = input_name_ptr.get();

  auto output_name_ptr = session_->GetOutputNameAllocated(0, allocator);
  output_name_ = output_name_ptr.get();

  auto input_shape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  auto output_shape = session_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();

  obs_dim_ = input_shape[1];
  action_dim_ = output_shape[1];

  RCLCPP_INFO(get_logger(), "Loaded model: %s (obs_dim=%zu, action_dim=%zu)",
    model_path.c_str(), obs_dim_, action_dim_);
}

void PolicyNode::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  // Store quaternion for projected gravity calculation
  imu_quat_[0] = msg->orientation.x;
  imu_quat_[1] = msg->orientation.y;
  imu_quat_[2] = msg->orientation.z;
  imu_quat_[3] = msg->orientation.w;

  // Angular velocity in body frame
  ang_vel_x_ = msg->angular_velocity.x;
  ang_vel_y_ = msg->angular_velocity.y;
  ang_vel_z_ = msg->angular_velocity.z;

  imu_received_ = true;
}

void PolicyNode::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  for (size_t i = 0; i < msg->name.size(); ++i) {
    if (msg->name[i] == "left_wheel_joint") {
      if (i < msg->velocity.size()) left_wheel_vel_ = msg->velocity[i];
    } else if (msg->name[i] == "right_wheel_joint") {
      if (i < msg->velocity.size()) right_wheel_vel_ = msg->velocity[i];
    }
  }
  joints_received_ = true;
}

std::vector<float> PolicyNode::build_observation()
{
  /**
   * Observation order from Isaac Lab TwoWheelEnvCfg:
   *   [0-1] wheel_vel:  left_wheel_vel, right_wheel_vel (2D)
   *   [2-4] proj_grav:  gravity projected in body frame (3D)
   *   [5-7] ang_vel:    angular velocity in body frame (3D)
   * Total: 8 observations
   */
  std::vector<float> obs;
  obs.reserve(8);

  // [0-1] Wheel velocities
  obs.push_back(static_cast<float>(left_wheel_vel_));
  obs.push_back(static_cast<float>(right_wheel_vel_));

  // [2-4] Projected gravity in body frame
  // World gravity is [0, 0, -1] (normalized), rotate by inverse of body orientation
  tf2::Quaternion q(imu_quat_[0], imu_quat_[1], imu_quat_[2], imu_quat_[3]);
  tf2::Quaternion q_inv = q.inverse();
  tf2::Vector3 gravity_world(0.0, 0.0, -1.0);
  tf2::Vector3 gravity_body = tf2::quatRotate(q_inv, gravity_world);

  obs.push_back(static_cast<float>(gravity_body.x()));
  obs.push_back(static_cast<float>(gravity_body.y()));
  obs.push_back(static_cast<float>(gravity_body.z()));

  // [5-7] Angular velocity in body frame
  obs.push_back(static_cast<float>(ang_vel_x_));
  obs.push_back(static_cast<float>(ang_vel_y_));
  obs.push_back(static_cast<float>(ang_vel_z_));

  // Normalize if stats provided
  if (!obs_mean_.empty() && !obs_std_.empty()) {
    for (size_t i = 0; i < obs.size() && i < obs_mean_.size(); ++i) {
      obs[i] = static_cast<float>((obs[i] - obs_mean_[i]) / (obs_std_[i] + 1e-8));
    }
  }

  return obs;
}

void PolicyNode::inference_loop()
{
  if (!imu_received_ || !joints_received_) {
    return;
  }

  std::vector<float> obs;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    obs = build_observation();
  }

  std::vector<int64_t> input_shape = {1, static_cast<int64_t>(obs_dim_)};

  Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
    memory_info_, obs.data(), obs.size(),
    input_shape.data(), input_shape.size());

  const char* input_names[] = {input_name_.c_str()};
  const char* output_names[] = {output_name_.c_str()};

  auto output_tensors = session_->Run(
    Ort::RunOptions{nullptr},
    input_names, &input_tensor, 1,
    output_names, 1);

  float* actions = output_tensors[0].GetTensorMutableData<float>();

  for (size_t i = 0; i < action_dim_; ++i) {
    prev_actions_[i] = actions[i];
  }

  // Publish torque commands
  auto cmd_msg = std_msgs::msg::Float64MultiArray();
  cmd_msg.data.resize(action_dim_);

  for (size_t i = 0; i < action_dim_; ++i) {
    cmd_msg.data[i] = actions[i] * action_scale_;
  }

  cmd_pub_->publish(cmd_msg);
}

}  // namespace balancer_policy

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<balancer_policy::PolicyNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
