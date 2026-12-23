# Copyright (c) 2026 ros-controls Maintainers
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import time
import signal
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.node import Node

node_name = "rqt_joint_trajectory_controller_node"


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription(
        [
            launch_ros.actions.Node(
                executable="rqt_joint_trajectory_controller",
                package="rqt_joint_trajectory_controller",
                name=node_name,
                # prints qt_gui's debug messages, test_node_start waits for the plugin load one
                arguments=["--verbose"],
                additional_env={"QT_QPA_PLATFORM": "offscreen"},
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestFixture(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = Node("test_node")

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def test_node_start(self, proc_output):
        # poll instead of a fixed sleep: startup and discovery can take several seconds on slow CI runners
        timeout = 10.0
        start = time.time()
        while node_name not in self.node.get_node_names() and time.time() - start < timeout:
            time.sleep(0.1)
        assert node_name in self.node.get_node_names()

        # rqt_gui_py creates the node before loading the plugin, and SIGINT during plugin load
        # breaks qt_gui's shutdown. qt_gui logs this (with --verbose) right before it connects
        # the plugin's close_signal, i.e., once loading has finished.
        proc_output.assertWaitFor(
            "_load_plugin(rqt_joint_trajectory_controller/JointTrajectoryController#0) successful",
            timeout=timeout,
        )


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check if the process exited normally."""
        # rqt_gui_py can intermittently abort during SIGINT teardown when rclpy reports an
        # invalid context from the spinner thread (seen on Python 3.12, 3.13 and 3.14).
        # TODO(anyone): remove SIGABRT when https://github.com/ros-visualization/rqt/issues/357 is resolved
        allowable_exit_codes = [0, -signal.SIGABRT]

        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=allowable_exit_codes
        )

    def test_no_duplicate_node_name_registration(self, proc_output):
        """
        Internal ROS nodes must not inherit the executable-wide '__node' remap.

        If they did, they would register under the same name as the framework's
        shared node, and rcl's rosout logging would report a duplicate publisher
        registration for that name.
        """
        combined_output = "".join(output.text.decode() for output in proc_output)
        self.assertNotIn("Publisher already registered for node name", combined_output)

    def test_plugin_loaded_before_shutdown(self, proc_output):
        """
        The plugin must be fully loaded before the test sends SIGINT.

        SIGINT during plugin load makes qt_gui's shutdown fail, which on humble leaves the
        process hanging until launch escalates to SIGKILL.
        """
        combined_output = "".join(output.text.decode() for output in proc_output)
        self.assertNotIn("failed between 'close_signal' and 'unload_plugin'", combined_output)
