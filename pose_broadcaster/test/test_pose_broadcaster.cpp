// Copyright 2024 FZI Forschungszentrum Informatik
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
#include "test_pose_broadcaster.hpp"

#include <cmath>
#include <limits>
#include <tuple>
#include <utility>
#include <vector>

#include "rclcpp/version.h"

using hardware_interface::LoanedStateInterface;

void PoseBroadcasterTest::SetUp()
{
  pose_broadcaster_ = std::make_unique<PoseBroadcaster>();

  pose_position_x_ = std::make_shared<hardware_interface::StateInterface>(pose_name_, "position.x");
  pose_position_y_ = std::make_shared<hardware_interface::StateInterface>(pose_name_, "position.y");
  pose_position_z_ = std::make_shared<hardware_interface::StateInterface>(pose_name_, "position.z");
  pose_orientation_x_ =
    std::make_shared<hardware_interface::StateInterface>(pose_name_, "orientation.x");
  pose_orientation_y_ =
    std::make_shared<hardware_interface::StateInterface>(pose_name_, "orientation.y");
  pose_orientation_z_ =
    std::make_shared<hardware_interface::StateInterface>(pose_name_, "orientation.z");
  pose_orientation_w_ =
    std::make_shared<hardware_interface::StateInterface>(pose_name_, "orientation.w");

  std::ignore = pose_position_x_->set_value(pose_values_[0]);
  std::ignore = pose_position_y_->set_value(pose_values_[1]);
  std::ignore = pose_position_z_->set_value(pose_values_[2]);
  std::ignore = pose_orientation_x_->set_value(pose_values_[3]);
  std::ignore = pose_orientation_y_->set_value(pose_values_[4]);
  std::ignore = pose_orientation_z_->set_value(pose_values_[5]);
  std::ignore = pose_orientation_w_->set_value(pose_values_[6]);
}

void PoseBroadcasterTest::TearDown() { pose_broadcaster_.reset(nullptr); }

void PoseBroadcasterTest::SetUpPoseBroadcaster()
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_pose_broadcaster";
  params.robot_description = "";
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = pose_broadcaster_->define_custom_node_options();
  params.node_options.append_parameter_override("frame_id", frame_id_);

  ASSERT_EQ(pose_broadcaster_->init(params), controller_interface::return_type::OK);

  std::vector<LoanedStateInterface> state_interfaces;
  state_interfaces.emplace_back(pose_position_x_, nullptr);
  state_interfaces.emplace_back(pose_position_y_, nullptr);
  state_interfaces.emplace_back(pose_position_z_, nullptr);
  state_interfaces.emplace_back(pose_orientation_x_, nullptr);
  state_interfaces.emplace_back(pose_orientation_y_, nullptr);
  state_interfaces.emplace_back(pose_orientation_z_, nullptr);
  state_interfaces.emplace_back(pose_orientation_w_, nullptr);

  pose_broadcaster_->assign_interfaces({}, std::move(state_interfaces));
}

TEST_F(PoseBroadcasterTest, Configure_Success)
{
  SetUpPoseBroadcaster();

  pose_broadcaster_->get_node()->set_parameter({"pose_name", pose_name_});

  // Configure controller
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));

  // Verify command interface configuration
  const auto command_interface_conf = pose_broadcaster_->command_interface_configuration();
  EXPECT_EQ(command_interface_conf.type, controller_interface::interface_configuration_type::NONE);
  EXPECT_TRUE(command_interface_conf.names.empty());

  // Verify state interface configuration
  const auto state_interface_conf = pose_broadcaster_->state_interface_configuration();
  EXPECT_EQ(
    state_interface_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  ASSERT_EQ(state_interface_conf.names.size(), 7lu);
}

TEST_F(PoseBroadcasterTest, ConfigureCleanupConfigureSameInterfaces)
{
  SetUpPoseBroadcaster();
  pose_broadcaster_->get_node()->set_parameter({"pose_name", pose_name_});
  pose_broadcaster_->get_node()->set_parameter({"tf.enable", true});
  pose_broadcaster_->get_node()->set_parameter({"tf.child_frame_id", tf_child_frame_id_});

  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  const auto cmd_if_names = pose_broadcaster_->command_interface_configuration().names;
  const auto state_if_names = pose_broadcaster_->state_interface_configuration().names;
  ASSERT_EQ(state_if_names.size(), 7lu);

  ASSERT_TRUE(cleanup_succeeds(pose_broadcaster_));
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  EXPECT_EQ(pose_broadcaster_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(pose_broadcaster_->state_interface_configuration().names, state_if_names);

  // the tf message holds one transform
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));
  tf2_msgs::msg::TFMessage tf_msg;
  subscribe_and_get_message("/tf", tf_msg);
  EXPECT_EQ(tf_msg.transforms.size(), 1lu);
}

TEST_F(PoseBroadcasterTest, Activate_Success)
{
  SetUpPoseBroadcaster();

  pose_broadcaster_->get_node()->set_parameter({"pose_name", pose_name_});

  // Configure and activate controller
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));

  // Verify command and state interface configuration
  {
    const auto command_interface_conf = pose_broadcaster_->command_interface_configuration();
    EXPECT_EQ(
      command_interface_conf.type, controller_interface::interface_configuration_type::NONE);
    EXPECT_TRUE(command_interface_conf.names.empty());

    const auto state_interface_conf = pose_broadcaster_->state_interface_configuration();
    EXPECT_EQ(
      state_interface_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
    ASSERT_EQ(state_interface_conf.names.size(), 7lu);
  }

  // Deactivate controller
  ASSERT_TRUE(deactivate_succeeds(pose_broadcaster_));

  // Verify command and state interface configuration
  {
    const auto command_interface_conf = pose_broadcaster_->command_interface_configuration();
    EXPECT_EQ(
      command_interface_conf.type, controller_interface::interface_configuration_type::NONE);
    EXPECT_TRUE(command_interface_conf.names.empty());

    const auto state_interface_conf = pose_broadcaster_->state_interface_configuration();
    EXPECT_EQ(
      state_interface_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
    ASSERT_EQ(state_interface_conf.names.size(), 7lu);  // Should not change when deactivating
  }
}

TEST_F(PoseBroadcasterTest, Update_Success)
{
  SetUpPoseBroadcaster();

  pose_broadcaster_->get_node()->set_parameter({"pose_name", pose_name_});

  // Configure and activate controller
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));

  ASSERT_EQ(
    pose_broadcaster_->update(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(PoseBroadcasterTest, PublishSuccess)
{
  SetUpPoseBroadcaster();

  pose_broadcaster_->get_node()->set_parameter({"pose_name", pose_name_});

  // Set 'tf.enable' and 'tf.child_frame_id' parameters
  pose_broadcaster_->get_node()->set_parameter({"tf.enable", true});
  pose_broadcaster_->get_node()->set_parameter({"tf.child_frame_id", tf_child_frame_id_});

  // Configure and activate controller
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));

  // Subscribe to pose topic
  geometry_msgs::msg::PoseStamped pose_msg;
  subscribe_and_get_message("/test_pose_broadcaster/pose", pose_msg);

  // Verify content of pose message
  EXPECT_EQ(pose_msg.header.frame_id, frame_id_);
  EXPECT_EQ(pose_msg.pose.position.x, pose_values_[0]);
  EXPECT_EQ(pose_msg.pose.position.y, pose_values_[1]);
  EXPECT_EQ(pose_msg.pose.position.z, pose_values_[2]);
  EXPECT_EQ(pose_msg.pose.orientation.x, pose_values_[3]);
  EXPECT_EQ(pose_msg.pose.orientation.y, pose_values_[4]);
  EXPECT_EQ(pose_msg.pose.orientation.z, pose_values_[5]);
  EXPECT_EQ(pose_msg.pose.orientation.w, pose_values_[6]);

  // Subscribe to tf topic
  tf2_msgs::msg::TFMessage tf_msg;
  subscribe_and_get_message("/tf", tf_msg);

  // Verify content of tf message
  ASSERT_EQ(tf_msg.transforms.size(), 1lu);
  EXPECT_EQ(tf_msg.transforms[0].header.frame_id, frame_id_);
  EXPECT_EQ(tf_msg.transforms[0].child_frame_id, tf_child_frame_id_);
  EXPECT_EQ(tf_msg.transforms[0].transform.translation.x, pose_values_[0]);
  EXPECT_EQ(tf_msg.transforms[0].transform.translation.y, pose_values_[1]);
  EXPECT_EQ(tf_msg.transforms[0].transform.translation.z, pose_values_[2]);
  EXPECT_EQ(tf_msg.transforms[0].transform.rotation.x, pose_values_[3]);
  EXPECT_EQ(tf_msg.transforms[0].transform.rotation.y, pose_values_[4]);
  EXPECT_EQ(tf_msg.transforms[0].transform.rotation.z, pose_values_[5]);
  EXPECT_EQ(tf_msg.transforms[0].transform.rotation.w, pose_values_[6]);
}

TEST_F(PoseBroadcasterTest, invalid_pose_no_tf_published)
{
  SetUpPoseBroadcaster();

  pose_broadcaster_->get_node()->set_parameter({"pose_name", pose_name_});

  // Set 'tf.enable' and 'tf.child_frame_id' parameters
  pose_broadcaster_->get_node()->set_parameter({"tf.enable", true});
  pose_broadcaster_->get_node()->set_parameter({"tf.child_frame_id", tf_child_frame_id_});

  // Configure and activate controller
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));

  ASSERT_TRUE(pose_position_x_->set_value(std::numeric_limits<double>::quiet_NaN()));

  // Subscribe to pose topic
  geometry_msgs::msg::PoseStamped pose_msg;
  subscribe_and_get_message("/test_pose_broadcaster/pose", pose_msg);

  // Verify content of pose message
  EXPECT_EQ(pose_msg.header.frame_id, frame_id_);
  EXPECT_TRUE(std::isnan(pose_msg.pose.position.x));  // We set that to NaN above
  EXPECT_EQ(pose_msg.pose.position.y, pose_values_[1]);
  EXPECT_EQ(pose_msg.pose.position.z, pose_values_[2]);
  EXPECT_EQ(pose_msg.pose.orientation.x, pose_values_[3]);
  EXPECT_EQ(pose_msg.pose.orientation.y, pose_values_[4]);
  EXPECT_EQ(pose_msg.pose.orientation.z, pose_values_[5]);
  EXPECT_EQ(pose_msg.pose.orientation.w, pose_values_[6]);

  // Subscribe to tf topic
  tf2_msgs::msg::TFMessage tf_msg;
  EXPECT_THROW(subscribe_and_get_message("/tf", tf_msg), std::runtime_error);
  // Verify that no tf message was sent
  ASSERT_EQ(tf_msg.transforms.size(), 0lu);

  // Set valid position but invalid quaternion
  ASSERT_TRUE(pose_position_x_->set_value(0.0));
  ASSERT_TRUE(pose_orientation_x_->set_value(0.0));
  ASSERT_TRUE(pose_orientation_y_->set_value(0.0));
  ASSERT_TRUE(pose_orientation_z_->set_value(0.0));
  ASSERT_TRUE(pose_orientation_w_->set_value(0.0));

  EXPECT_THROW(subscribe_and_get_message("/tf", tf_msg), std::runtime_error);
  // Verify that no tf message was sent
  ASSERT_EQ(tf_msg.transforms.size(), 0lu);
}

TEST_F(PoseBroadcasterTest, frame_id_parameter_is_read_only)
{
#if RCLCPP_VERSION_MAJOR < 18
  GTEST_SKIP() << "This test targets rclcpp 18 or newer.";
#endif

  SetUpPoseBroadcaster();
  const auto node = pose_broadcaster_->get_node();
  ASSERT_TRUE(node->set_parameter({"pose_name", pose_name_}).successful);
  EXPECT_TRUE(node->describe_parameter("frame_id").read_only);

  const auto expect_read_only = [&](const char * stage)
  {
    SCOPED_TRACE(stage);
    const auto result = node->set_parameter({"frame_id", stage});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(node->get_parameter("frame_id").as_string(), frame_id_);
  };
  const auto expect_published_frame = [&](const char * stage)
  {
    SCOPED_TRACE(stage);
    geometry_msgs::msg::PoseStamped pose_msg;
    subscribe_and_get_message("/test_pose_broadcaster/pose", pose_msg);
    EXPECT_EQ(pose_msg.header.frame_id, frame_id_);
    tf2_msgs::msg::TFMessage tf_msg;
    subscribe_and_get_message("/tf", tf_msg);
    ASSERT_EQ(tf_msg.transforms.size(), 1u);
    EXPECT_EQ(tf_msg.transforms.front().header.frame_id, frame_id_);
  };

  expect_read_only("before_configure");
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  expect_read_only("after_configure");
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));
  expect_published_frame("before_active_write");
  expect_read_only("while_active");
  expect_published_frame("after_active_write");

  ASSERT_TRUE(deactivate_succeeds(pose_broadcaster_));
  expect_read_only("after_deactivate");
  ASSERT_TRUE(cleanup_succeeds(pose_broadcaster_));
  expect_read_only("after_cleanup");
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));
  expect_read_only("after_reactivation");
  expect_published_frame("after_reactivation");
}

TEST_F(PoseBroadcasterTest, disabling_tf_after_cleanup_stops_tf_publication)
{
  SetUpPoseBroadcaster();
  pose_broadcaster_->get_node()->set_parameter({"pose_name", pose_name_});
  pose_broadcaster_->get_node()->set_parameter({"tf.enable", true});
  pose_broadcaster_->get_node()->set_parameter({"tf.child_frame_id", tf_child_frame_id_});

  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));
  tf2_msgs::msg::TFMessage enabled_message;
  ASSERT_NO_THROW(subscribe_and_get_message("/tf", enabled_message));

  ASSERT_TRUE(deactivate_succeeds(pose_broadcaster_));
  ASSERT_TRUE(cleanup_succeeds(pose_broadcaster_));
  ASSERT_TRUE(pose_broadcaster_->get_node()->set_parameter({"tf.enable", false}).successful);
  ASSERT_TRUE(configure_succeeds(pose_broadcaster_));
  ASSERT_TRUE(activate_succeeds(pose_broadcaster_));

  tf2_msgs::msg::TFMessage disabled_message;
  EXPECT_THROW(subscribe_and_get_message("/tf", disabled_message), std::runtime_error);
}

int main(int argc, char * argv[])
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);

  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();

  return result;
}
