:github_url: https://github.com/ros-controls/ros2_controllers/blob/{REPOS_FILE_BRANCH}/doc/migration.rst

Migration Guides: Kilted Kaiju to Lyrical Luth
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
This list summarizes important changes between Kilted Kaiju (previous) and Lyrical Luth (current) releases, where changes to user code might be necessary.

General
*****************************
* The controllers no longer export ``generate_parameter_library`` to downstream packages: they depend on it only at build time and on ``generate_parameter_library_runtime_cpp`` at runtime, so that the code generator is not installed on the target system. Packages that call ``generate_parameter_library()`` have to add ``find_package(generate_parameter_library REQUIRED)`` and the dependency in their ``package.xml`` themselves, see the `generate_parameter_library README <https://github.com/ros-tooling/generate_parameter_library#readme>`__. (`#2846 <https://github.com/ros-controls/ros2_controllers/pull/2846>`__)

  .. code-block:: cmake

     # Old: generate_parameter_library was found through e.g. steering_controllers_library
     find_package(steering_controllers_library REQUIRED)
     generate_parameter_library(my_controller_parameters src/my_controller_parameters.yaml)

     # New
     find_package(steering_controllers_library REQUIRED)
     find_package(generate_parameter_library REQUIRED)
     generate_parameter_library(my_controller_parameters src/my_controller_parameters.yaml)

  .. code-block:: xml

     <!-- New: add to package.xml -->
     <build_depend>generate_parameter_library</build_depend>
     <depend>generate_parameter_library_runtime_cpp</depend>

joint_state_broadcaster
*****************************
* Removed interfaces with other data types than double for publishing to ``dynamic_joint_states``. (`#2115 <https://github.com/ros-controls/ros2_controllers/pull/2115>`_).
  Use a custom controller for publishing non-double interfaces.
* Parameter ``publish_dynamic_joint_states`` is removed. (`#2107 <https://github.com/ros-controls/ros2_controllers/pull/2107>`_, `#2187 <https://github.com/ros-controls/ros2_controllers/pull/2187>`_)
  For publishing non-standard interfaces, consider using alternatives:

  * :ref:`state_interfaces_broadcaster <state_interfaces_broadcaster_userdoc>` for broadcasting arbitrary state interfaces
  * :ref:`gpio_controllers <gpio_controllers_userdoc>` for GPIO and custom hardware interfaces
  * `pal_statistics <https://github.com/pal-robotics/pal_statistics>`_ for flexible runtime statistics publishing

range_sensor_broadcaster
*****************************
* Invalid sensor metadata is now rejected: ``radiation_type`` must be ``0`` or ``1``, ``field_of_view`` and ``variance`` must not be negative, and ``min_range`` must not exceed ``max_range``. (`#2777 <https://github.com/ros-controls/ros2_controllers/pull/2777>`_)
  Set both limits if ``max_range`` is below the default ``min_range`` of ``0.52``:

  .. code-block:: yaml

     # Old: accepted, but min_range (default 0.52) is greater than max_range
     max_range: 0.3

     # New
     min_range: 0.02
     max_range: 0.3

effort_controllers
*****************************
* ``effort_controllers/JointGroupEffortController`` is deprecated. Use :ref:`forward_command_controller <forward_command_controller_userdoc>` instead by adding the ``interface_name`` parameter and set it to ``effort``. (`#1913 <https://github.com/ros-controls/ros2_controllers/pull/1913>`_).

joint_trajectory_controller
*****************************
* The controller derives from ``ChainableControllerInterface`` (`#2756 <https://github.com/ros-controls/ros2_controllers/pull/2756>`_).
  Its ``update()`` is ``final``: a class that derives from the controller and overrides ``update()`` must override ``update_and_write_commands()`` instead.
  The plugin base class is ``controller_interface::ChainableControllerInterface``; this also applies to the cartesian_trajectory_controller.
* The default value of the ``constraints.goal_time`` parameter changed from ``0.0`` to ``10.0`` seconds and its semantics changed.
  Previously ``goal_time`` of ``0.0`` meant that the controller would wait a potentially infinite amount of time for the goal to be reached.
  Now, any **negative** ``goal_time`` (e.g. ``-1.0``) means the controller will wait indefinitely, while ``0.0`` disables the grace period so the goal must be reached on time, and positive values set a finite grace period in seconds.
  Configurations that relied on the old default or on ``goal_time: 0.0`` for an infinite timeout must set ``constraints.goal_time`` to a negative value (e.g. ``-1.0``) explicitly.
  Note that ``cmd_timeout`` only activates when ``cmd_timeout > constraints.goal_time``; with the new default timeout feature setups relying on ``cmd_timeout`` (e.g. to hold position at the end of the trajectory) must set ``constraints.goal_time`` accordingly.
  The ``action_execution_timeout`` parameter is removed.
* With a position command interface, cancelling a goal now holds, or decelerates to, the last commanded position instead of the last measured one.
  Anchoring to the measured position stepped the command backward by the following error in a single control period, which reads downstream as a large, unintended deceleration.
* The deceleration ramp on cancel now ignores speed scaling: it starts from the joints' actual velocity and decelerates at ``max_deceleration_on_cancel`` in wall-clock time.

position_controllers
*****************************
* ``position_controllers/JointGroupPositionController`` is deprecated. Use :ref:`forward_command_controller <forward_command_controller_userdoc>` instead by adding the ``interface_name`` parameter and set it to ``position``. (`#1913 <https://github.com/ros-controls/ros2_controllers/pull/1913>`_).

velocity_controllers
*****************************
*  ``velocity_controllers/JointGroupVelocityController`` is deprecated. Use :ref:`forward_command_controller <forward_command_controller_userdoc>` instead by adding the ``interface_name`` parameter and set it to ``velocity``. (`#1913 <https://github.com/ros-controls/ros2_controllers/pull/1913>`_).

diff_drive_controller
*****************************
* Instead of using ``tf_frame_prefix_enable:=false``, set an empty ``tf_frame_prefix:=""`` parameter instead. (`#1997 <https://github.com/ros-controls/ros2_controllers/pull/1997>`_).
* For using node namespace as tf prefix: Set ``tf_frame_prefix:="~"``, where the ("~") character is substituted with node namespace. (`#1997 <https://github.com/ros-controls/ros2_controllers/pull/1997>`_).

mecanum_drive_controller
*****************************
* Instead of using ``tf_frame_prefix_enable:=false``, set an empty ``tf_frame_prefix:=""`` parameter instead. (`#1997 <https://github.com/ros-controls/ros2_controllers/pull/1997>`_).
* For using node namespace as tf prefix: Set ``tf_frame_prefix:="~"``, where the ("~") character is substituted with node namespace. (`#1997 <https://github.com/ros-controls/ros2_controllers/pull/1997>`_).

omni_wheel_drive_controller
*****************************
* Instead of using ``tf_frame_prefix_enable:=false``, set an empty ``tf_frame_prefix:=""`` parameter instead. (`#2073 <https://github.com/ros-controls/ros2_controllers/pull/2073>`_).
* For using node namespace as tf prefix: Set ``tf_frame_prefix:="~"``, where the ("~") character is substituted with node namespace. (`#2073 <https://github.com/ros-controls/ros2_controllers/pull/2073>`_).

tricycle_steering_controller
*****************************
* Use tricycle_steering_controller instead of tricycle_controller for single-drive tricycle steering (`#1695 <https://github.com/ros-controls/ros2_controllers/pull/1695>`_).
  Necessary changes can be found `here <https://github.com/ros-controls/gz_ros2_control/pull/865/changes>`_ and are summarized in the following:

  * ROS parameters

  .. code:: yaml

    # parameters to be changed from tricycle_controller
    traction_joint_name: traction_joint
    steering_joint_name: steering_joint
    wheel_radius: 0.3
    cmd_vel_timeout: 500

    # to tricycle_steering_controller
    traction_joints_names: ["traction_joint"]
    steering_joints_names: ["steering_joint"]
    traction_wheels_radius: 0.3
    reference_timeout: 0.5 # In seconds.
    reduce_wheel_speed_until_steering_reached: true # is default false

    # remove parameters
    odom_only_twist: false
    publish_ackermann_command: true

  * ROS command topic changed from ``/tricycle_controller/cmd_vel`` to ``/tricycle_controller/reference``.
  * Limiters: While tricycle_controller had limiters of the command interfaces does tricycle_steering_controller instead have limiters for the reference velocity. Update the URDF to enforce command limits from the ressource_manager, and add ``limits.angular.z`` and ``limits.linear.x`` if necessary.

tricycle_controller
*****************************
See tricycle_steering_controller above.
