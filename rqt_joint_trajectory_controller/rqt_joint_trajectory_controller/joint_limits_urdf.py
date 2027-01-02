#!/usr/bin/env python

# Copyright 2022 PAL Robotics S.L.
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

# Code inspired on the joint_state_publisher package by David Lu!!!
# https://github.com/ros/robot_model/blob/indigo-devel/
# joint_state_publisher/joint_state_publisher/joint_state_publisher

import xml.etree.ElementTree as ET
from math import pi

import rclpy
from std_msgs.msg import String
from urdf_parser_py.urdf import Robot

description = ""


# Tags defined as direct children of <robot> in the URDF specification.
# Any other tag is a vendor extension (ros2_control, gazebo, xacro
# remnants, etc.) that urdf_parser_py warns about on stderr during
# parsing. We strip non-standard tags to keep logs clean.
_URDF_STANDARD_TAGS = frozenset({"link", "joint", "transmission", "material"})


def callback(msg):
    global description
    description = msg.data


def subscribe_to_robot_description(node, key="robot_description"):
    """Create and return the robot_description subscription; caller owns its lifetime."""
    qos_profile = rclpy.qos.QoSProfile(depth=1)
    qos_profile.durability = rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
    qos_profile.reliability = rclpy.qos.ReliabilityPolicy.RELIABLE

    return node.create_subscription(String, key, callback, qos_profile)


def _strip_non_urdf_tags(urdf_string):
    """
    Remove non-URDF extension tags from a robot description string.

    Robot descriptions published to /robot_description commonly carry
    vendor-specific extensions like <ros2_control> and <gazebo> alongside
    the standard URDF elements. urdf_parser_py prints warnings to stderr
    for unrecognised tags (e.g. <ros2_control>). We strip them to keep
    production logs clean.
    """
    root = ET.fromstring(urdf_string)
    # Iterate over a list copy because we are mutating root during the loop
    for child in list(root):
        if child.tag not in _URDF_STANDARD_TAGS:
            root.remove(child)
    return ET.tostring(root, encoding="unicode")


def parse_joint_limits(
    urdf_string,
    joints_names,
    use_smallest_joint_limits=True,
    allow_incomplete_joints=False,
    logger=None,
):
    """
    Parse joint position and velocity limits from a URDF XML string.

    This function contains all the real parsing logic and has no dependency
    on ROS, global variables, or any running infrastructure. It accepts the
    URDF as a plain Python string, which makes it directly unit-testable
    without needing a ROS node or a robot_description topic.

    Parameters
    ----------
    urdf_string : str
        A complete URDF XML document as a string.
    joints_names : list[str]
        The joints that the active controller manages.
    use_smallest_joint_limits : bool
        When True, safety_controller soft limits narrow the reported range.
    allow_incomplete_joints : bool
        When True, managed joints with incomplete limits are added with
        conservative defaults and marked as not position-limited.
    logger : rclpy.impl.rcutils_logger.RcutilsLogger | None
        Optional logger used to emit warnings when incomplete joints are
        tolerated.

    Returns
    -------
    dict
        Maps joint name to a dict with keys:
        min_position, max_position, has_position_limits, controllable, max_velocity.
        min_position and max_position are None for unbounded continuous joints.

    """
    use_small = use_smallest_joint_limits
    use_mimic = True

    free_joints = {}
    dependent_joints = {}

    # Strip vendor extensions to suppress urdf_parser_py stderr warnings
    # for unrecognised tags like <ros2_control>
    cleaned = _strip_non_urdf_tags(urdf_string)
    robot = Robot.from_xml_string(cleaned)

    for joint in robot.joints:
        if joint.type == "fixed":
            # Fixed joints have no DOF, so no slider is needed in the GUI
            continue

        name = joint.name

        # No <limit> element at all means urdf_parser_py sets joint.limit to None
        if joint.limit is None:
            if name in joints_names and allow_incomplete_joints:
                if logger is not None:
                    logger.warning(
                        f"Joint '{name}' has no <limit> tag in the robot_description. "
                        "Slider will be displayed but disabled."
                    )
                # slider will be disabled but shows current position:
                # * position limits are only used for rendering the slider
                # * max_velocity has no effect in this case
                free_joints[name] = {
                    "min_position": -2 * pi,
                    "max_position": 2 * pi,
                    "has_position_limits": False,
                    "controllable": False,
                    "max_velocity": 1.0,
                }
                continue
            if name in joints_names:
                raise Exception(
                    f"Missing limits tag for the joint : {name} in the robot_description!"
                )
            # Joint is not managed by this controller, so we skip silently
            continue

        # urdf_parser_py defaults lower/upper to 0.0 when the attributes are
        # absent in the URDF. We treat min >= max as "limits missing" and
        # either leave them unbounded (None) for continuous joints or raise for
        # revolute joints where valid bounds are required.
        minval = joint.limit.lower
        maxval = joint.limit.upper

        if minval >= maxval:
            if joint.type == "continuous":
                minval = None
                maxval = None
            elif name in joints_names and allow_incomplete_joints:
                if logger is not None:
                    logger.warning(
                        f"Joint '{name}' of type '{joint.type}' has missing/empty "
                        "lower/upper position limits in the robot_description. "
                        "Slider will be displayed but disabled."
                    )
                # slider will be disabled but shows current position:
                # * position limits are only used for rendering the slider
                # * max_velocity has no effect in this case
                free_joints[name] = {
                    "min_position": -2 * pi,
                    "max_position": 2 * pi,
                    "has_position_limits": False,
                    "controllable": False,
                    "max_velocity": 1.0,
                }
                continue
            else:
                raise Exception(
                    f"Missing lower/upper position limits for the joint"
                    f" : {name} of type : {joint.type} in the robot_description!"
                )

        if joint.limit.velocity is None:
            # urdf_parser_py already rejects a <limit> without velocity while
            # constructing the Robot model, so this path is defensive only.
            raise Exception(
                f"Missing velocity limits for the joint"
                f" : {name} of type : {joint.type} in the robot_description!"
            )
        maxvel = joint.limit.velocity

        # Optionally narrow the range with safety_controller soft limits
        if use_small and joint.safety_controller is not None:
            if joint.safety_controller.soft_lower_limit is not None:
                soft_low = joint.safety_controller.soft_lower_limit
                minval = soft_low if minval is None else max(minval, soft_low)
            if joint.safety_controller.soft_upper_limit is not None:
                soft_high = joint.safety_controller.soft_upper_limit
                maxval = soft_high if maxval is None else min(maxval, soft_high)

        # Mimic joints follow another joint and go into dependent_joints
        if use_mimic and joint.mimic is not None:
            entry = {"parent": joint.mimic.joint}
            if joint.mimic.multiplier is not None:
                entry["factor"] = joint.mimic.multiplier
            if joint.mimic.offset is not None:
                entry["offset"] = joint.mimic.offset
            dependent_joints[name] = entry
            continue

        free_joints[name] = {
            "min_position": minval,
            "max_position": maxval,
            "has_position_limits": minval is not None and maxval is not None,
            "controllable": True,
            "max_velocity": maxvel,
        }

    return free_joints


def get_joint_limits(node, use_smallest_joint_limits=True):
    """
    ROS-aware wrapper around parse_joint_limits for all joints of the robot.

    Parses the last robot_description received by the subscription from
    subscribe_to_robot_description(); all real parsing work is delegated to
    parse_joint_limits(), so it can be tested without any ROS infrastructure.

    Does not wait for the robot_description, because it is called from the GUI
    thread: node may be context.node, which rqt_gui_py spins on another thread
    and delivers the message to the subscription callback.

    Covers all joints so the result stays valid for controllers activated later.

    @return: Joint limits as returned by parse_joint_limits(), or {} if no
    robot_description was received yet. Callers retry later in that case.
    """
    if description == "":
        node.get_logger().warning(
            "Waiting for the robot_description topic, controllers are listed once it is received",
            once=True,
        )
        return {}

    all_joint_names = [joint.get("name") for joint in ET.fromstring(description).findall("joint")]
    return parse_joint_limits(
        description,
        all_joint_names,
        use_smallest_joint_limits,
        allow_incomplete_joints=True,
        logger=node.get_logger(),
    )
