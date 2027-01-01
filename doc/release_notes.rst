:github_url: https://github.com/ros-controls/ros2_controllers/blob/{REPOS_FILE_BRANCH}/doc/release_notes.rst

Release Notes: Kilted Kaiju to Lyrical Luth
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This list summarizes important changes between Kilted Kaiju (previous) and Lyrical Luth (current) releases.

battery_state_broadcaster
*************************
* 🚀 The battery_state_broadcaster was added 🎉 (`#1888 <https://github.com/ros-controls/ros2_controllers/pull/1888>`_).
* Fixed ``capacity`` and ``design_capacity`` in ``~/battery_state`` resetting to ``0.0`` after deactivating and reactivating the broadcaster.

state_interfaces_broadcaster
*********************************
* 🚀 The state_interfaces_broadcaster was added 🎉 (`#2006 <https://github.com/ros-controls/ros2_controllers/pull/2006>`_).

cartesian_trajectory_controller
*******************************
* 🚀 The cartesian_trajectory_controller was added 🎉. It extends the joint_trajectory_controller to follow end-effector pose trajectories, using Cartesian interpolation and differential inverse kinematics (`#2664 <https://github.com/ros-controls/ros2_controllers/pull/2664>`_).

force_torque_sensor_broadcaster
*******************************
* Added support for transforming Wrench messages to a given list of target frames. This is useful when applications need force/torque data in their preferred coordinate frames. (`#2021 <https://github.com/ros-controls/ros2_controllers/pull/2021/files>`__).

gps_sensor_broadcaster
**********************
* Made parameter ``frame_id`` read-only so it cannot be changed after initialization. Set it when loading the controller. (`#2858 <https://github.com/ros-controls/ros2_controllers/pull/2858>`_).

pose_broadcaster
****************
* Made parameter ``frame_id`` read-only so it cannot be changed after initialization. Set it when loading the controller. (`#2858 <https://github.com/ros-controls/ros2_controllers/pull/2858>`_).

diff_drive_controller
*****************************
* Parameter ``tf_frame_prefix_enable`` got deprecated and will be removed in a future release (`#1997 <https://github.com/ros-controls/ros2_controllers/pull/1997>`_).
* Now any tilde ("~") character in ``tf_frame_prefix`` is substituted with node namespace. (`#1997 <https://github.com/ros-controls/ros2_controllers/pull/1997>`_).
* Set odometry service added to be used at runtime. (`#2096 <https://github.com/ros-controls/ros2_controllers/pull/2096>`_).
* Removed deprecated parameter ``publish_rate`` and associated rate-limiting logic. (`#2259 <https://github.com/ros-controls/ros2_controllers/pull/2259>`_).
* On deactivation, setting the wheel commands to ``0.0`` is retried until the command interfaces are free. (`#2468 <https://github.com/ros-controls/ros2_controllers/pull/2468>`_).

mecanum_drive_controller
*****************************
* Parameter ``tf_frame_prefix_enable`` got deprecated and will be removed in a future release (`#2063 <https://github.com/ros-controls/ros2_controllers/pull/2063>`_).
* Now any tilde ("~") character in ``tf_frame_prefix`` is substituted with node namespace. (`#2063 <https://github.com/ros-controls/ros2_controllers/pull/2063>`_).
* Set odometry service added to be used at runtime. (`#2110 <https://github.com/ros-controls/ros2_controllers/pull/2110>`_).
* On deactivation, setting the wheel commands to ``0.0`` is retried until the command interfaces are free. A failed write to one wheel no longer skips the remaining wheels. (`#2468 <https://github.com/ros-controls/ros2_controllers/pull/2468>`_).

joint_state_broadcaster
************************
* Make all parameters read-only (the never got re-evaluated after initialization anyways). (`#2064 <https://github.com/ros-controls/ros2_controllers/pull/2064>`_)
* Added parameter ``publish_dynamic_joint_states`` to enable/disable publishing of dynamic joint states. (`#2064 <https://github.com/ros-controls/ros2_controllers/pull/2064>`_)
* Removed interfaces with other data types than double for publishing to ``dynamic_joint_states``. (`#2115 <https://github.com/ros-controls/ros2_controllers/pull/2115>`_)
* ``dynamic_joint_states`` is not published anymore, and the parameter ``publish_dynamic_joint_states`` was removed.(`#2187 <https://github.com/ros-controls/ros2_controllers/pull/2187>`_)

range_sensor_broadcaster
*************************
* Configuration rejects an unknown radiation type, a negative field of view, negative variance, or a minimum range greater than the maximum range. (`#2777 <https://github.com/ros-controls/ros2_controllers/pull/2777>`_)

omni_wheel_drive_controller
*****************************
* Parameter ``tf_frame_prefix_enable`` got deprecated and will be removed in a future release (`#2073 <https://github.com/ros-controls/ros2_controllers/pull/2073>`_).
* Now any tilde ("~") character in ``tf_frame_prefix`` is substituted with node namespace. (`#2073 <https://github.com/ros-controls/ros2_controllers/pull/2073>`_).
* Set odometry service added to be used at runtime. (`#2148 <https://github.com/ros-controls/ros2_controllers/pull/2148>`_).
* A failed write to one wheel command interface is logged correctly now. (`#2468 <https://github.com/ros-controls/ros2_controllers/pull/2468>`_).

joint_trajectory_controller
***************************
* The default of ``constraints.goal_time`` changed from ``0.0`` to ``10.0`` seconds, and its semantics changed: negative values wait indefinitely, ``0.0`` disables the grace period. The ``action_execution_timeout`` parameter was removed. See the migration guide. (`#2592 <https://github.com/ros-controls/ros2_controllers/pull/2592>`_)
* When using ``set_last_command_interface_value_as_state_on_activation``, it is no longer required to have state and command for the same interface type (e.g. velocity). With this param set, the JTC state and command will be initialized using a command interface value, if available, and will otherwise fallback to the value read from the state interface. This allows you to have position command and position+velocity state, for example, which previously would have been disallowed (with this param set).  (`#2294
  <https://github.com/ros-controls/ros2_controllers/pull/2294>`_)
* Fill in 0 velocities and accelerations into point before trajectories if the state interfaces
  don't contain velocity / acceleration information, but the trajectory does. This way, the segment
  up to the first waypoint will use the same interpolation as the rest of the trajectory. (`#2043
  <https://github.com/ros-controls/ros2_controllers/pull/2043>`_)
* Added decelerate-to-stop functionality when a trajectory is canceled or preempted. Instead of immediately holding position, the controller can now smoothly decelerate each joint to a stop using the per-joint ``max_deceleration_on_cancel`` parameter. (`#2163 <https://github.com/ros-controls/ros2_controllers/pull/2163>`_)
* Fixed the final segment of every trajectory being cut short: the next-cycle lookahead sample advanced the shared segment search cursor to the end, so the following cycle jumped the reference to the last waypoint and succeeded the goal early. Independent of ``allow_trajectory_replacement``. (`#2419 <https://github.com/ros-controls/ros2_controllers/pull/2419>`_)
* Ported the ROS 1 trajectory-replacement behavior via the ``allow_trajectory_replacement``  parameter. A trajectory arriving while another is executing is spliced into the active one instead of discarding it: the old path is followed up to the new start time, a velocity-continuous bridge is sampled at the handoff, and joints omitted from a partial goal continue and finish their original motion. (`#2419 <https://github.com/ros-controls/ros2_controllers/pull/2419>`_)
* Added optional upsampling of positions-only action chunks, behind the new ``positions_upsampling.enable`` parameter (off by default). When enabled, positions-only messages on ``~/joint_trajectory`` are upsampled into a smooth global C2 cubic spline by solving the knot velocities, with timing synthesized from ``positions_upsampling.policy_frequency`` when absent. (`#2491 <https://github.com/ros-controls/ros2_controllers/pull/2491>`_)
* On cancel, controllers with a position command interface now start the hold and the deceleration ramp from the last commanded state instead of the measured one, so the command no longer steps back by the following error, and the deceleration ramp now uses the right joint's state when ``command_joints`` is a subset of ``joints``. A non-finite measured position or velocity no longer produces a NaN first segment or hold command. The deceleration ramp ignores speed scaling. (`#2587 <https://github.com/ros-controls/ros2_controllers/pull/2587>`_)
* Velocity tracking error is now computed in ``compute_error_for_joint()`` whenever a ``velocity`` state interface is present, regardless of the configured command interfaces. As a result, velocity path tolerances, goal tolerances (including ``constraints.stopped_velocity_tolerance``), action feedback, and ``~/controller_state`` error velocities are now enforced and published for setups without velocity or effort command interfaces (such as position-only command interfaces with velocity state feedback). Existing setups with noisy or lagging velocity feedback may need to adjust ``constraints.stopped_velocity_tolerance`` or set it to ``0.0`` to disable it. (`#2849 <https://github.com/ros-controls/ros2_controllers/pull/2849>`_)
* The look-ahead sample at ``traj_time_ + update_period_`` now uses separate segment iterators instead of overwriting ``start_segment_itr`` and ``end_segment_itr`` from the ``traj_time_`` sample. As a result, ``before_last_point`` is now evaluated at ``traj_time_`` rather than one cycle early: path tolerances remain active on the final cycle before the last waypoint, and goal tolerance checks (and goal success) begin once ``traj_time_`` reaches the final point instead of one control cycle early across all interface configurations. (`#2849 <https://github.com/ros-controls/ros2_controllers/pull/2849>`_)

pid_controller
**************
* Added parameter ``set_current_state_as_first_setpoint`` (default: true) to set the current state as the first setpoint when the controller is activated, helping to avoid large initial errors and sudden jumps in control output. (`#2205 <https://github.com/ros-controls/ros2_controllers/pull/2205>`_).
* Added parameter ``reset_commands_at_deactivation`` (default: false) to reset the commands to 0.0 when the controller is deactivated. (`#2602 <https://github.com/ros-controls/ros2_controllers/pull/2602>`_).
* Made parameter ``use_external_measured_states`` read-only so it cannot be changed after initialization (`#2890 <https://github.com/ros-controls/ros2_controllers/issues/2890>`_).

steering_controllers_library
*****************************
* Parameter ``tf_frame_prefix`` added with the similar functionality to other controllers. (`#2080 <https://github.com/ros-controls/ros2_controllers/pull/2080>`_).
* Set odometry service added to be used at runtime. (`#2244 <https://github.com/ros-controls/ros2_controllers/pull/2244>`_).
* Add reference limiter to the steering controllers library. Its parameters and ``reference_timeout`` can be changed at runtime; ``position_feedback``, ``open_loop``, ``velocity_rolling_window_size``, ``base_frame_id``, ``odom_frame_id`` and the covariance diagonals are now read-only. The limited reference is published on ``~/cmd_vel_out``. (`#2413 <https://github.com/ros-controls/ros2_controllers/pull/2413>`_).
* On deactivation, traction commands are set to ``0.0`` instead of ``NaN``, and steering commands keep their last value instead of being set to ``NaN``. (`#2468 <https://github.com/ros-controls/ros2_controllers/pull/2468>`_).
* Without a valid reference, ``update()`` no longer blocks until the traction command interfaces are free, but retries in the next cycle. A failed write to one joint no longer skips the remaining joints. (`#2468 <https://github.com/ros-controls/ros2_controllers/pull/2468>`_).
* Kinematics for single-drive tricycle added. (`#1695 <https://github.com/ros-controls/ros2_controllers/pull/1695>`_).

magnetometer_broadcaster
************************
New package to broadcast ``sensor_msgs/msg/MagneticField`` from state interfaces defined by the ``semantic_components::MagneticFieldSensor``. (`#2214 <https://github.com/ros-controls/ros2_controllers/pull/2214>`_)

tricycle_controller
*****************************
* Deprecated in favor of the new tricycle_steering_controller. (`#1695 <https://github.com/ros-controls/ros2_controllers/pull/1695>`_).
* On deactivation, the steering command keeps its last value instead of being set to ``0.0``. (`#2468 <https://github.com/ros-controls/ros2_controllers/pull/2468>`_).

tricycle_steering_controller
*****************************
* Added drop-in replacement for tricycle_controller (single-drive tricycle). (`#1695 <https://github.com/ros-controls/ros2_controllers/pull/1695>`_).

position_controllers, velocity_controllers, effort_controllers
**************************************************************
* ``JointGroupPositionController``, ``JointGroupVelocityController``, and ``JointGroupEffortController`` are removed. (`#1913 <https://github.com/ros-controls/ros2_controllers/pull/1913>`_, `#2016 <https://github.com/ros-controls/ros2_controllers/pull/2016>`_)

parallel_gripper_controller
***************************
* Fixed ``on_deactivate()`` leaving active action goals running after deactivation, moved ``action_server_`` and ``pre_alloc_result_`` setup/teardown to non-RT ``on_configure()``/``on_cleanup()``, and rejected new goals while inactive so action clients receive terminal results without non-RT calls in the RT layer (`#2931 <https://github.com/ros-controls/ros2_controllers/pull/2931>`_).
* Fixed ``set_hold_position()`` throwing ``std::bad_optional_access`` or dereferencing ``std::nullopt`` when the joint position state interface is unavailable or non-finite (`#2931 <https://github.com/ros-controls/ros2_controllers/pull/2931>`_).
* Removed redundant ``pre_alloc_result_`` reallocation on invalid goal rejection in ``goal_callback()`` to eliminate a data race with the real-time ``update()`` loop (`#2931 <https://github.com/ros-controls/ros2_controllers/pull/2931>`_).
* Initialized ``computed_command_`` and ``Commands`` fields to ``0.0`` so action results report finite, deterministic ``state.effort`` values on goal success and stall (`#2931 <https://github.com/ros-controls/ros2_controllers/pull/2931>`_).
