// Copyright (c) 2023, Stogl Robotics Consulting UG (haftungsbeschränkt)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "steering_controllers_library/steering_controllers_library.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "controller_interface/tf_prefix.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace
{  // utility

using ControllerTwistReferenceMsg =
  steering_controllers_library::SteeringControllersLibrary::ControllerTwistReferenceMsg;

using LimitedVelocityPublisher = realtime_tools::RealtimePublisher<ControllerTwistReferenceMsg>;

// Keep the timeout state with the existing publisher's shared ownership so the public controller
// layout stays compatible with already built controller plugins.
struct TimeoutState
{
  std::shared_ptr<LimitedVelocityPublisher> publisher;
  std::vector<double> traction;
  // The subscriber and update loop access received_sequence under the reference box lock.
  uint64_t received_sequence = 0;
  uint64_t last_sequence = 0;
  bool expired = false;
  bool command_written = false;
  bool turn_in_place = false;

  void operator()(LimitedVelocityPublisher *) { publisher.reset(); }
};

template <typename Limits>
double stopping_scale(
  control_toolbox::RateLimiter<double> & limiter, const Limits & limits, double last, double prior,
  double dt)
{
  double deceleration = last > 0.0 ? limits.max_deceleration : limits.max_deceleration_reverse;
  if (std::isnan(deceleration) && std::isfinite(limits.max_acceleration))
  {
    deceleration = last > 0.0 ? limits.max_acceleration_reverse : limits.max_acceleration;
    if (last > 0.0 && std::isnan(deceleration))
    {
      deceleration = -limits.max_acceleration;
    }
  }
  if (deceleration == 0.0 || dt <= 0.0)
  {
    return 0.0;
  }

  double target = 0.0;
  limiter.limit(target, last, prior, dt);
  double scale = target / last;
  // An explicitly configured deceleration still applies when the limiter's acceleration group
  // is disabled by an unset max_acceleration.
  if (std::isfinite(deceleration))
  {
    const double min_scale = 1.0 - std::abs(deceleration * dt / last);
    scale = std::max(scale, min_scale);
    if (scale >= 1.0 && last == prior)
    {
      // A zero jerk limit can otherwise hold the wheels at a steady speed indefinitely.
      scale = min_scale < 1.0 ? min_scale : 0.0;
    }
  }
  else if (scale >= 1.0 && last == prior)
  {
    return 0.0;
  }
  return std::isfinite(scale) ? std::clamp(scale, 0.0, 1.0) : 0.0;
}

// called from RT control loop
void reset_controller_reference_msg(
  ControllerTwistReferenceMsg & msg, const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  msg.header.stamp = node->now();
  msg.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.linear.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = std::numeric_limits<double>::quiet_NaN();
}
constexpr auto DEFAULT_SET_ODOM_SERVICE = "~/set_odometry";
constexpr auto DEFAULT_COMMAND_OUT_TOPIC = "~/cmd_vel_out";
}  // namespace

namespace steering_controllers_library
{
SteeringControllersLibrary::SteeringControllersLibrary()
: controller_interface::ChainableControllerInterface()
{
}

controller_interface::CallbackReturn SteeringControllersLibrary::on_init()
{
  try
  {
    param_listener_ = std::make_shared<steering_controllers_library::ParamListener>(get_node());
    initialize_implementation_parameter_listener();
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during controller's init with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SteeringControllersLibrary::set_interface_numbers(
  size_t nr_state_itfs = 2, size_t nr_cmd_itfs = 2, size_t nr_ref_itfs = 2)
{
  nr_state_itfs_ = nr_state_itfs;
  nr_cmd_itfs_ = nr_cmd_itfs;
  nr_ref_itfs_ = nr_ref_itfs;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SteeringControllersLibrary::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = param_listener_->get_params();

  try
  {
    limiter_linear_ = std::make_unique<control_toolbox::RateLimiter<double>>(
      params_.linear.x.min_velocity, params_.linear.x.max_velocity,
      params_.linear.x.max_acceleration_reverse, params_.linear.x.max_acceleration,
      params_.linear.x.max_deceleration, params_.linear.x.max_deceleration_reverse,
      params_.linear.x.min_jerk, params_.linear.x.max_jerk);
    limiter_angular_ = std::make_unique<control_toolbox::RateLimiter<double>>(
      params_.angular.z.min_velocity, params_.angular.z.max_velocity,
      params_.angular.z.max_acceleration_reverse, params_.angular.z.max_acceleration,
      params_.angular.z.max_deceleration, params_.angular.z.max_deceleration_reverse,
      params_.angular.z.min_jerk, params_.angular.z.max_jerk);
  }
  catch (const std::invalid_argument & e)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Failed to configure speed limiter parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  // call method from implementations, sets odometry type
  configure_odometry();

  // Check if the number of traction joints is correct
  if (odometry_.get_odometry_type() == steering_kinematics::BICYCLE_CONFIG)
  {
    if (params_.traction_joints_names.size() != 1)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Bicycle configuration requires exactly one traction joint, but %zu were provided",
        params_.traction_joints_names.size());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  else if (odometry_.get_odometry_type() == steering_kinematics::TRICYCLE_CONFIG)
  {
    switch (params_.traction_joints_names.size())
    {
      case 1:
        odometry_.set_tricycle_nr_traction_wheels(1);
        set_interface_numbers(2, 2);
        break;
      case 2:
        odometry_.set_tricycle_nr_traction_wheels(2);
        set_interface_numbers(3, 3);
        break;
      default:
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "Tricycle configuration requires one (for single-drive) or two (for dual-drive) traction "
          "joints, but %zu were provided",
          params_.traction_joints_names.size());
        return controller_interface::CallbackReturn::ERROR;
    }
  }
  else if (odometry_.get_odometry_type() == steering_kinematics::ACKERMANN_CONFIG)
  {
    if (params_.traction_joints_names.size() != 2)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Ackermann configuration requires exactly two traction joints, but %zu were provided",
        params_.traction_joints_names.size());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  // Check if the number of steering joints is correct
  if (odometry_.get_odometry_type() == steering_kinematics::BICYCLE_CONFIG)
  {
    if (params_.steering_joints_names.size() != 1)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Bicycle configuration requires exactly one steering joint, but %zu were provided",
        params_.steering_joints_names.size());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  else if (odometry_.get_odometry_type() == steering_kinematics::TRICYCLE_CONFIG)
  {
    if (params_.steering_joints_names.size() != 1)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Tricycle configuration requires exactly one steering joint, but %zu were provided",
        params_.steering_joints_names.size());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  else if (odometry_.get_odometry_type() == steering_kinematics::ACKERMANN_CONFIG)
  {
    if (params_.steering_joints_names.size() != 2)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Ackermann configuration requires exactly two steering joints, but %zu were provided",
        params_.steering_joints_names.size());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  odometry_.set_velocity_rolling_window_size(
    static_cast<size_t>(params_.velocity_rolling_window_size));

  if (!params_.traction_joints_state_names.empty())
  {
    if (odometry_.get_odometry_type() == steering_kinematics::BICYCLE_CONFIG)
    {
      if (params_.traction_joints_state_names.size() != 1)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "Bicycle configuration requires exactly one traction joint, but %zu state interface "
          "names were provided",
          params_.traction_joints_state_names.size());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    else if (odometry_.get_odometry_type() == steering_kinematics::TRICYCLE_CONFIG)
    {
      if (params_.traction_joints_state_names.size() != odometry_.get_tricycle_nr_traction_wheels())
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "Current tricycle configuration requires exactly %zu traction joints, but %zu state "
          "interface "
          "names were provided",
          odometry_.get_tricycle_nr_traction_wheels(), params_.traction_joints_state_names.size());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    else if (odometry_.get_odometry_type() == steering_kinematics::ACKERMANN_CONFIG)
    {
      if (params_.traction_joints_state_names.size() != 2)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "Ackermann configuration requires exactly two traction joints, but %zu state interface "
          "names were provided",
          params_.traction_joints_state_names.size());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    traction_joints_state_names_ = params_.traction_joints_state_names;
  }
  else
  {
    traction_joints_state_names_ = params_.traction_joints_names;
  }

  if (!params_.steering_joints_state_names.empty())
  {
    if (odometry_.get_odometry_type() == steering_kinematics::BICYCLE_CONFIG)
    {
      if (params_.steering_joints_state_names.size() != 1)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "Bicycle configuration requires exactly one steering joint, but %zu state interface "
          "names were provided",
          params_.steering_joints_state_names.size());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    else if (odometry_.get_odometry_type() == steering_kinematics::TRICYCLE_CONFIG)
    {
      if (params_.steering_joints_state_names.size() != 1)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "Tricycle configuration requires exactly one steering joint, but %zu state interface "
          "names were provided",
          params_.steering_joints_state_names.size());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    else if (odometry_.get_odometry_type() == steering_kinematics::ACKERMANN_CONFIG)
    {
      if (params_.steering_joints_state_names.size() != 2)
      {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "Ackermann configuration requires exactly two steering joints, but %zu state interface "
          "names were provided",
          params_.steering_joints_state_names.size());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    steering_joints_state_names_ = params_.steering_joints_state_names;
  }
  else
  {
    steering_joints_state_names_ = params_.steering_joints_names;
  }

  // topics QoS
  auto subscribers_qos = rclcpp::SystemDefaultsQoS();
  subscribers_qos.keep_last(1);
  subscribers_qos.best_effort();

  if (!reset())
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  try
  {
    limited_velocity_publisher_ = get_node()->create_publisher<ControllerTwistReferenceMsg>(
      DEFAULT_COMMAND_OUT_TOPIC, rclcpp::SystemDefaultsQoS());
    auto publisher = std::make_shared<LimitedVelocityPublisher>(limited_velocity_publisher_);
    auto * publisher_ptr = publisher.get();
    TimeoutState timeout;
    timeout.traction.resize(params_.traction_joints_names.size());
    timeout.publisher = std::move(publisher);
    auto publisher_with_state =
      std::shared_ptr<LimitedVelocityPublisher>(publisher_ptr, std::move(timeout));
    // Synchronize publisher replacement with reference callbacks using the box's existing lock.
    input_ref_.set([&](ControllerTwistReferenceMsg &)
                   { rt_limited_velocity_publisher_ = std::move(publisher_with_state); });
  }
  catch (const std::exception & e)
  {
    fprintf(
      stderr, "Exception thrown during publisher creation at configure stage with message : %s \n",
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  // Reference Subscriber
  ref_timeout_ = rclcpp::Duration::from_seconds(params_.reference_timeout);
  ref_timeout_ns_.store(ref_timeout_.nanoseconds());
  ref_subscriber_twist_ = get_node()->create_subscription<ControllerTwistReferenceMsg>(
    "~/reference", subscribers_qos,
    std::bind(&SteeringControllersLibrary::reference_callback, this, std::placeholders::_1));

  reset_buffers();

  try
  {
    // Odom state publisher
    odom_s_publisher_ = get_node()->create_publisher<ControllerStateMsgOdom>(
      "~/odometry", rclcpp::SystemDefaultsQoS());
    rt_odom_state_publisher_ = std::make_unique<ControllerStatePublisherOdom>(odom_s_publisher_);
  }
  catch (const std::exception & e)
  {
    fprintf(
      stderr, "Exception thrown during publisher creation at configure stage with message : %s \n",
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  // resolve prefix: substitute tilde (~) with the namespace if contains and normalize slashes (/)
  // Note: resolve_tf_prefix handles empty tf_frame_prefix by returning an empty string
  const std::string tf_prefix =
    controller_interface::resolve_tf_prefix(params_.tf_frame_prefix, get_node()->get_namespace());

  // prepend resolved TF prefix to frame ids
  const std::string odom_frame_id = tf_prefix + params_.odom_frame_id;
  const std::string base_frame_id = tf_prefix + params_.base_frame_id;

  odom_state_msg_.header.stamp = get_node()->now();
  odom_state_msg_.header.frame_id = odom_frame_id;
  odom_state_msg_.child_frame_id = base_frame_id;
  odom_state_msg_.pose.pose.position.z = 0;

  const size_t NUM_DIMENSIONS = 6;
  auto & pose_cov = odom_state_msg_.pose.covariance;
  auto & twist_cov = odom_state_msg_.twist.covariance;
  for (size_t i = 0; i < NUM_DIMENSIONS; ++i)
  {
    // indices of the diagonal: 0, 7, 14, 21, 28, 35
    const size_t index = (NUM_DIMENSIONS + 1) * i;
    pose_cov[index] = params_.pose_covariance_diagonal[i];
    twist_cov[index] = params_.twist_covariance_diagonal[i];
  }

  try
  {
    // Tf State publisher
    tf_odom_s_publisher_ = get_node()->create_publisher<ControllerStateMsgTf>(
      "~/tf_odometry", rclcpp::SystemDefaultsQoS());
    rt_tf_odom_state_publisher_ =
      std::make_unique<ControllerStatePublisherTf>(tf_odom_s_publisher_);
  }
  catch (const std::exception & e)
  {
    fprintf(
      stderr, "Exception thrown during publisher creation at configure stage with message : %s \n",
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  tf_odom_state_msg_.transforms.resize(1);
  tf_odom_state_msg_.transforms[0].header.stamp = get_node()->now();
  tf_odom_state_msg_.transforms[0].header.frame_id = params_.odom_frame_id;
  tf_odom_state_msg_.transforms[0].child_frame_id = params_.base_frame_id;
  tf_odom_state_msg_.transforms[0].transform.translation.z = 0.0;

  try
  {
    // State publisher
    controller_s_publisher_ = get_node()->create_publisher<SteeringControllerStateMsg>(
      "~/controller_state", rclcpp::SystemDefaultsQoS());
    controller_state_publisher_ =
      std::make_unique<ControllerStatePublisher>(controller_s_publisher_);
  }
  catch (const std::exception & e)
  {
    fprintf(
      stderr, "Exception thrown during publisher creation at configure stage with message : %s \n",
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  try
  {
    set_odom_service_ = get_node()->create_service<control_msgs::srv::SetOdometry>(
      DEFAULT_SET_ODOM_SERVICE,
      std::bind(
        &SteeringControllersLibrary::set_odometry, this, std::placeholders::_1,
        std::placeholders::_2, std::placeholders::_3));
  }
  catch (const std::exception & e)
  {
    fprintf(
      stderr,
      "Exception thrown during service creation at configure stage "
      "with message : %s \n",
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  controller_state_msg_.header.stamp = get_node()->now();
  controller_state_msg_.header.frame_id = params_.odom_frame_id;
  RCLCPP_INFO(get_node()->get_logger(), "configure successful");
  return controller_interface::CallbackReturn::SUCCESS;
}

void SteeringControllersLibrary::reference_callback(
  const std::shared_ptr<ControllerTwistReferenceMsg> msg)
{
  // if no timestamp provided use current time for command timestamp
  if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0u)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Timestamp in header is missing, using current time as command timestamp.");
    msg->header.stamp = get_node()->now();
  }
  const auto age_of_last_command = get_node()->now() - msg->header.stamp;
  const auto ref_timeout = rclcpp::Duration::from_nanoseconds(ref_timeout_ns_.load());

  if (ref_timeout == rclcpp::Duration::from_seconds(0) || age_of_last_command <= ref_timeout)
  {
    bool recorded = false;
    input_ref_.set(
      [&](ControllerTwistReferenceMsg & reference)
      {
        if (auto * timeout = std::get_deleter<TimeoutState>(rt_limited_velocity_publisher_))
        {
          reference = *msg;
          ++timeout->received_sequence;
          recorded = true;
        }
      });
    if (!recorded)
    {
      input_ref_.set(*msg);
    }
  }
  else
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Received message has timestamp %.10f older for %.10f which is more then allowed timeout "
      "(%.4f).",
      rclcpp::Time(msg->header.stamp).seconds(), age_of_last_command.seconds(),
      ref_timeout.seconds());
  }
}

controller_interface::InterfaceConfiguration
SteeringControllersLibrary::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration command_interfaces_config;
  command_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  command_interfaces_config.names.reserve(nr_cmd_itfs_);
  for (size_t i = 0; i < params_.traction_joints_names.size(); i++)
  {
    command_interfaces_config.names.push_back(
      params_.traction_joints_names[i] + "/" + hardware_interface::HW_IF_VELOCITY);
  }

  for (size_t i = 0; i < params_.steering_joints_names.size(); i++)
  {
    command_interfaces_config.names.push_back(
      params_.steering_joints_names[i] + "/" + hardware_interface::HW_IF_POSITION);
  }
  return command_interfaces_config;
}

controller_interface::InterfaceConfiguration
SteeringControllersLibrary::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration state_interfaces_config;
  state_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  state_interfaces_config.names.reserve(nr_state_itfs_);
  const auto traction_wheels_feedback = params_.position_feedback
                                          ? hardware_interface::HW_IF_POSITION
                                          : hardware_interface::HW_IF_VELOCITY;

  for (size_t i = 0; i < traction_joints_state_names_.size(); i++)
  {
    state_interfaces_config.names.push_back(
      traction_joints_state_names_[i] + "/" + traction_wheels_feedback);
  }

  for (size_t i = 0; i < steering_joints_state_names_.size(); i++)
  {
    state_interfaces_config.names.push_back(
      steering_joints_state_names_[i] + "/" + hardware_interface::HW_IF_POSITION);
  }

  return state_interfaces_config;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
SteeringControllersLibrary::on_export_reference_interfaces_list()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> reference_interfaces;
  reference_interfaces.reserve(nr_ref_itfs_);

  auto linear_interface = std::make_shared<hardware_interface::CommandInterface>(
    get_node()->get_name() + std::string("/linear"), hardware_interface::HW_IF_VELOCITY);
  std::ignore = linear_interface->set_value(std::numeric_limits<double>::quiet_NaN());
  reference_interfaces.push_back(linear_interface);

  auto angular_interface = std::make_shared<hardware_interface::CommandInterface>(
    get_node()->get_name() + std::string("/angular"), hardware_interface::HW_IF_VELOCITY);
  std::ignore = angular_interface->set_value(std::numeric_limits<double>::quiet_NaN());
  reference_interfaces.push_back(angular_interface);

  return reference_interfaces;
}

bool SteeringControllersLibrary::on_set_chained_mode(bool /*chained_mode*/) { return true; }

controller_interface::CallbackReturn SteeringControllersLibrary::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Reset history and references to avoid stale values after a deactivate->activate cycle.
  reset_buffers();

  return controller_interface::CallbackReturn::SUCCESS;
}

void SteeringControllersLibrary::reset_buffers()
{
  for (auto & ref_itf : ordered_exported_reference_interfaces_)
  {
    if (!ref_itf->set_value(std::numeric_limits<double>::quiet_NaN()))
    {
      RCLCPP_WARN(get_node()->get_logger(), "Failed to reset reference interface to NaN");
    }
  }

  previous_two_commands_ = {};
  if (auto * timeout = std::get_deleter<TimeoutState>(rt_limited_velocity_publisher_))
  {
    timeout->expired = false;
    timeout->command_written = false;
  }

  reset_controller_reference_msg(current_ref_, get_node());
  // Lifecycle transitions run in the realtime loop, so don't wait for the lock. Only
  // reference_callback() holds it outside of this thread, and then it stores a fresh reference.
  std::ignore = input_ref_.try_set(current_ref_);
}

controller_interface::CallbackReturn SteeringControllersLibrary::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  reset_buffers();

  // Halt the traction joints. NaN is not used, as some hardware runs motors at full speed on it.
  // Steering joints keep their last position command: 0.0 would turn the wheels.
  for (size_t i = 0; i < params_.traction_joints_names.size(); ++i)
  {
    if (!command_interfaces_[i].set_value(0.0, std::numeric_limits<unsigned int>::max()))
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Failed to halt traction command interface '%s' (index %zu) during deactivation.",
        command_interfaces_[i].get_name().c_str(), i);
    }
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SteeringControllersLibrary::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!reset())
  {
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SteeringControllersLibrary::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!reset())
  {
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type SteeringControllersLibrary::update_reference_from_subscribers(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  update_parameters();

  auto * timeout = std::get_deleter<TimeoutState>(rt_limited_velocity_publisher_);
  if (timeout)
  {
    input_ref_.try_get(
      [this, timeout](const ControllerTwistReferenceMsg & received)
      {
        if (
          timeout->last_sequence != timeout->received_sequence ||
          received.header.stamp != current_ref_.header.stamp ||
          received.twist.linear.x != current_ref_.twist.linear.x ||
          received.twist.angular.z != current_ref_.twist.angular.z)
        {
          timeout->last_sequence = timeout->received_sequence;
          timeout->expired = false;
        }
        current_ref_ = received;
      });
  }
  else if (auto received = input_ref_.try_get())
  {
    current_ref_ = *received;
  }

  const auto age_of_last_command = time - current_ref_.header.stamp;
  const bool single_cycle = ref_timeout_.nanoseconds() == 0;
  const bool valid_reference =
    std::isfinite(current_ref_.twist.linear.x) && std::isfinite(current_ref_.twist.angular.z);
  const bool expired = valid_reference && ((timeout && timeout->expired) ||
                                           (!single_cycle && age_of_last_command > ref_timeout_));
  if (timeout)
  {
    timeout->expired = expired;
  }

  if (valid_reference && !expired)
  {
    std::ignore = ordered_exported_reference_interfaces_[0]->set_value(current_ref_.twist.linear.x);
    std::ignore =
      ordered_exported_reference_interfaces_[1]->set_value(current_ref_.twist.angular.z);

    if (single_cycle)
    {
      // Invalidate only the consumed receipt. A callback may already have supplied another one.
      input_ref_.try_set(
        [this, timeout](ControllerTwistReferenceMsg & buffered)
        {
          if (!timeout || timeout->last_sequence == timeout->received_sequence)
          {
            buffered.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
            buffered.twist.angular.z = std::numeric_limits<double>::quiet_NaN();
          }
        });
      current_ref_.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
      current_ref_.twist.angular.z = std::numeric_limits<double>::quiet_NaN();
    }
  }

  return controller_interface::return_type::OK;
}

void SteeringControllersLibrary::update_parameters()
{
  if (param_listener_->try_update_params(params_))
  {
    ref_timeout_ = rclcpp::Duration::from_seconds(params_.reference_timeout);
    ref_timeout_ns_.store(ref_timeout_.nanoseconds());
    try
    {
      // Assign fresh limiters instead of set_params(), which never re-enables a limit that was
      // disabled (NaN) before. RateLimiter holds plain values, so this does not allocate.
      *limiter_linear_ = control_toolbox::RateLimiter<double>(
        params_.linear.x.min_velocity, params_.linear.x.max_velocity,
        params_.linear.x.max_acceleration_reverse, params_.linear.x.max_acceleration,
        params_.linear.x.max_deceleration, params_.linear.x.max_deceleration_reverse,
        params_.linear.x.min_jerk, params_.linear.x.max_jerk);
      *limiter_angular_ = control_toolbox::RateLimiter<double>(
        params_.angular.z.min_velocity, params_.angular.z.max_velocity,
        params_.angular.z.max_acceleration_reverse, params_.angular.z.max_acceleration,
        params_.angular.z.max_deceleration, params_.angular.z.max_deceleration_reverse,
        params_.angular.z.min_jerk, params_.angular.z.max_jerk);
    }
    catch (const std::invalid_argument & e)
    {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "Failed to update speed limiter parameters: %s", e.what());
    }
  }
}

controller_interface::return_type SteeringControllersLibrary::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  auto logger = get_node()->get_logger();

  update_parameters();

  // store current ref (for open loop odometry) and update odometry
  const auto ref_0 = ordered_exported_reference_interfaces_[0]->get_optional<double>();
  const auto ref_1 = ordered_exported_reference_interfaces_[1]->get_optional<double>();
  const double ref_linear = ref_0.value_or(std::numeric_limits<double>::quiet_NaN());
  const double ref_angular = ref_1.value_or(std::numeric_limits<double>::quiet_NaN());

  auto * timeout = std::get_deleter<TimeoutState>(rt_limited_velocity_publisher_);
  const bool timed_out = timeout && timeout->expired && !is_in_chained_mode();
  // Chained references bypass the topic callback's finite check.
  const bool has_reference = !timed_out && std::isfinite(ref_linear) && std::isfinite(ref_angular);
  double linear_command = 0.0;
  double angular_command = 0.0;
  double traction_scale = 0.0;
  const auto & last_command = previous_two_commands_.back();
  const auto & prior_command = previous_two_commands_.front();

  if (has_reference)
  {
    linear_command = ref_linear;
    angular_command = ref_angular;

    limiter_linear_->limit(linear_command, last_command[0], prior_command[0], period.seconds());
    limiter_angular_->limit(angular_command, last_command[1], prior_command[1], period.seconds());
  }
  else if (timed_out && timeout->command_written)
  {
    if (timeout->turn_in_place && last_command[1] != 0.0)
    {
      traction_scale = stopping_scale(
        *limiter_angular_, params_.angular.z, last_command[1], prior_command[1], period.seconds());
    }
    else if (last_command[0] != 0.0)
    {
      traction_scale = stopping_scale(
        *limiter_linear_, params_.linear.x, last_command[0], prior_command[0], period.seconds());
    }
    linear_command = last_command[0] * traction_scale;
    angular_command = last_command[1] * traction_scale;
  }

  if (has_reference || traction_scale > 0.0)
  {
    previous_two_commands_ = {{last_command, {{linear_command, angular_command}}}};
  }
  else
  {
    // An immediate stop or a completed ramp leaves the jerk limiter at rest.
    previous_two_commands_ = {};
  }

  // Store the limited command for open-loop odometry, including the timeout ramp.
  last_linear_velocity_ = linear_command;
  last_angular_velocity_ = angular_command;

  // Odometry must be updated before get_commands(), which uses the steering feedback it stores.
  // check if odometry set was requested by non-RT thread
  if (set_odom_requested_.load())
  {
    auto param_op = requested_odom_params_.try_get();
    if (param_op.has_value())
    {
      auto params = param_op.value();
      odometry_.set_odometry(params.x, params.y, params.yaw);
      set_odom_requested_.store(false);
    }
  }
  else
  {
    update_odometry(period);
  }

  // MOVE ROBOT

  if (has_reference)
  {
    auto [traction_commands, steering_commands] = odometry_.get_commands(
      linear_command, angular_command, params_.open_loop,
      params_.reduce_wheel_speed_until_steering_reached);

    if (timeout)
    {
      timeout->command_written = true;
      timeout->turn_in_place =
        odometry_.get_odometry_type() == steering_kinematics::TRICYCLE_CONFIG &&
        odometry_.get_tricycle_nr_traction_wheels() == 1 &&
        steering_kinematics::is_close_to_zero(linear_command) &&
        !steering_kinematics::is_close_to_zero(angular_command);
    }

    for (size_t i = 0; i < params_.traction_joints_names.size(); i++)
    {
      const auto & value = traction_commands[i];

      const bool written = command_interfaces_[i].set_value(value);
      if (timeout)
      {
        timeout->command_written &= written && std::isfinite(value);
        timeout->traction[i] = value;
      }
      if (!written)
      {
        RCLCPP_WARN(logger, "Unable to set traction command at index %zu: value = %f", i, value);
      }
    }
    for (size_t i = 0; i < params_.steering_joints_names.size(); i++)
    {
      const auto & value = steering_commands[i];

      const bool written =
        command_interfaces_[i + params_.traction_joints_names.size()].set_value(value);
      if (timeout)
      {
        timeout->command_written &= written && std::isfinite(value);
      }
      if (!written)
      {
        RCLCPP_WARN(logger, "Unable to set steering command at index %zu: value = %f", i, value);
      }
    }
  }
  else
  {
    // Scale both wheel commands together and use the interface's default nonblocking write.
    for (size_t i = 0; i < params_.traction_joints_names.size(); i++)
    {
      const double value = traction_scale == 0.0 ? 0.0 : timeout->traction[i] * traction_scale;
      const bool written = command_interfaces_[i].set_value(value);
      if (timeout)
      {
        timeout->command_written &= written;
        timeout->traction[i] = value;
      }
      if (!written)
      {
        RCLCPP_WARN(logger, "Unable to set traction command at index %zu: value = %f", i, value);
      }
    }
  }

  // Publish odometry message
  // Compute and store orientation info
  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, odometry_.get_heading());

  // Populate odom message and publish
  if (rt_odom_state_publisher_)
  {
    odom_state_msg_.header.stamp = time;
    odom_state_msg_.pose.pose.position.x = odometry_.get_x();
    odom_state_msg_.pose.pose.position.y = odometry_.get_y();
    odom_state_msg_.pose.pose.orientation = tf2::toMsg(orientation);
    odom_state_msg_.twist.twist.linear.x = odometry_.get_linear();
    odom_state_msg_.twist.twist.angular.z = odometry_.get_angular();
    rt_odom_state_publisher_->try_publish(odom_state_msg_);
  }

  // Publish tf /odom frame
  if (params_.enable_odom_tf && rt_tf_odom_state_publisher_)
  {
    tf_odom_state_msg_.transforms.front().header.stamp = time;
    tf_odom_state_msg_.transforms.front().transform.translation.x = odometry_.get_x();
    tf_odom_state_msg_.transforms.front().transform.translation.y = odometry_.get_y();
    tf_odom_state_msg_.transforms.front().transform.rotation = tf2::toMsg(orientation);
    rt_tf_odom_state_publisher_->try_publish(tf_odom_state_msg_);
  }

  if (controller_state_publisher_)
  {
    controller_state_msg_.header.stamp = time;
    controller_state_msg_.traction_wheels_position.clear();
    controller_state_msg_.traction_wheels_velocity.clear();
    controller_state_msg_.traction_command.clear();
    controller_state_msg_.steer_positions.clear();
    controller_state_msg_.steering_angle_command.clear();

    auto number_of_traction_wheels = params_.traction_joints_names.size();
    auto number_of_steering_wheels = params_.steering_joints_names.size();

    for (size_t i = 0; i < number_of_traction_wheels; ++i)
    {
      if (params_.position_feedback)
      {
        auto position_state_interface_op = state_interfaces_[i].get_optional();
        if (!position_state_interface_op.has_value())
        {
          RCLCPP_DEBUG(
            logger, "Unable to retrieve position feedback data for traction wheel %zu", i);
        }
        else
        {
          controller_state_msg_.traction_wheels_position.push_back(
            position_state_interface_op.value());
        }
      }
      else
      {
        auto velocity_state_interface_op = state_interfaces_[i].get_optional();
        if (!velocity_state_interface_op.has_value())
        {
          RCLCPP_DEBUG(
            logger, "Unable to retrieve velocity feedback data for traction wheel %zu", i);
        }
        else
        {
          controller_state_msg_.traction_wheels_velocity.push_back(
            velocity_state_interface_op.value());
        }
      }

      auto velocity_command_interface_op = command_interfaces_[i].get_optional();
      if (!velocity_command_interface_op.has_value())
      {
        RCLCPP_DEBUG(logger, "Unable to retrieve velocity command for traction wheel %zu", i);
      }
      else
      {
        controller_state_msg_.traction_command.push_back(velocity_command_interface_op.value());
      }
    }

    for (size_t i = 0; i < number_of_steering_wheels; ++i)
    {
      const auto state_interface_value_op =
        state_interfaces_[number_of_traction_wheels + i].get_optional();
      const auto command_interface_value_op =
        command_interfaces_[number_of_traction_wheels + i].get_optional();
      if (!state_interface_value_op.has_value() || !command_interface_value_op.has_value())
      {
        RCLCPP_DEBUG(
          logger, "Unable to retrieve %s for steering wheel %zu",
          !state_interface_value_op.has_value() ? "state interface value"
                                                : "command interface value",
          i);
      }
      else
      {
        controller_state_msg_.steer_positions.push_back(state_interface_value_op.value());
        controller_state_msg_.steering_angle_command.push_back(command_interface_value_op.value());
      }
    }
    controller_state_publisher_->try_publish(controller_state_msg_);
  }

  // Publish limited velocity
  // Always publish: get_subscription_count() takes middleware locks (and is racy on rmw_zenoh),
  // while try_publish() only try_locks and hands the message to the non-realtime thread.
  if (rt_limited_velocity_publisher_)
  {
    limited_velocity_message_.header.stamp = time;
    limited_velocity_message_.twist.linear.x = last_linear_velocity_;
    limited_velocity_message_.twist.linear.y = 0.0;
    limited_velocity_message_.twist.linear.z = 0.0;
    limited_velocity_message_.twist.angular.x = 0.0;
    limited_velocity_message_.twist.angular.y = 0.0;
    limited_velocity_message_.twist.angular.z = last_angular_velocity_;
    rt_limited_velocity_publisher_->try_publish(limited_velocity_message_);
  }

  std::ignore =
    ordered_exported_reference_interfaces_[0]->set_value(std::numeric_limits<double>::quiet_NaN());
  std::ignore =
    ordered_exported_reference_interfaces_[1]->set_value(std::numeric_limits<double>::quiet_NaN());

  return controller_interface::return_type::OK;
}

void SteeringControllersLibrary::set_odometry(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<control_msgs::srv::SetOdometry::Request> req,
  std::shared_ptr<control_msgs::srv::SetOdometry::Response> res)
{
  if (get_node()->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    res->success = false;
    res->message = "Controller is not active";
    return;
  }

  // put requested odom params into RealtimeThreadSafeBox
  requested_odom_params_.set(*req);

  // flip the flag for thread-safe odom set in the control loop
  set_odom_requested_.store(true);

  res->success = true;
  res->message = "Odometry set request accepted";
}

bool SteeringControllersLibrary::reset()
{
  odometry_.set_odometry(0.0, 0.0, 0.0);

  reset_buffers();

  last_linear_velocity_ = std::numeric_limits<double>::quiet_NaN();
  last_angular_velocity_ = std::numeric_limits<double>::quiet_NaN();

  ref_subscriber_twist_.reset();
  set_odom_service_.reset();

  return true;
}

}  // namespace steering_controllers_library
