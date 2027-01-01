:github_url: https://github.com/ros-controls/ros2_controllers/blob/{REPOS_FILE_BRANCH}/swerve_drive_controller/doc/userdoc.rst

.. _swerve_drive_controller_userdoc:

swerve_drive_controller
=======================

Controller for mobile robots with four independently steered and driven wheel modules.

The controller receives planar robot-body velocity commands and translates them into
steering position and drive velocity commands for the front-left, front-right, rear-left,
and rear-right swerve modules. It supports longitudinal, lateral, diagonal, rotational,
and combined planar motion.

Odometry is calculated from the measured drive velocity and steering position of all four
modules. The resulting planar pose and velocity estimate is published as odometry and can
optionally be published as an odometry-to-base transform.

Features
--------

* Realtime-safe velocity command handling.
* Independent steering position and drive velocity commands for four modules.
* Full planar body motion using linear ``x``, linear ``y``, and angular ``z`` velocity.
* Steering optimization that reverses wheel direction when this reduces steering travel.
* Automatic drive stopping when the latest velocity command becomes stale.
* Measured-state planar odometry.
* Configurable odometry and optional TF publication.
* Safe activation and deactivation behavior.

Module order and geometry
-------------------------

The drive and steering joint arrays use the following fixed order:

1. front-left
2. front-right
3. rear-left
4. rear-right

The module positions relative to the robot center are:

* front-left: ``(+wheelbase / 2, +wheel_track / 2)``
* front-right: ``(+wheelbase / 2, -wheel_track / 2)``
* rear-left: ``(-wheelbase / 2, +wheel_track / 2)``
* rear-right: ``(-wheelbase / 2, -wheel_track / 2)``

``wheelbase`` is the longitudinal distance between the front and rear module centers.
``wheel_track`` is the lateral distance between the left and right module centers.

Description of controller interfaces
------------------------------------

References
,,,,,,,,,,

The controller is not implemented as a chainable controller.

The following state interfaces are required for each module:

* Drive joint velocity: ``hardware_interface::HW_IF_VELOCITY``
* Steering joint position: ``hardware_interface::HW_IF_POSITION``

Drive velocity feedback is expressed in radians per second. Steering position feedback is
expressed in radians.

Output
,,,,,,

The following command interfaces are required for each module:

* Drive joint velocity: ``hardware_interface::HW_IF_VELOCITY``
* Steering joint position: ``hardware_interface::HW_IF_POSITION``

The controller writes drive angular velocity in radians per second and steering position
in radians.

ROS 2 interfaces
----------------

Subscribers
,,,,,,,,,,,

~/cmd_vel [geometry_msgs/msg/TwistStamped]
  Planar robot-body velocity command. The controller uses
  ``twist.linear.x``, ``twist.linear.y``, and ``twist.angular.z``.
  Other components are ignored.

  If the message timestamp is zero, the controller assigns the current node time.
  Commands received while the controller is inactive are ignored.

  When ``cmd_vel_timeout`` is greater than zero, a command older than the configured
  timeout stops all drive modules. A value of ``0.0`` disables command expiration.

Publishers
,,,,,,,,,,

~/odom [nav_msgs/msg/Odometry]
  Measured-state planar odometry. The message contains the estimated ``x`` and ``y``
  position, yaw orientation, body-frame ``linear.x`` and ``linear.y`` velocity, and
  ``angular.z`` velocity.

  The header frame is configured by ``odom_frame_id`` and the child frame by
  ``base_frame_id``. Pose and twist covariance diagonals are configurable.

  Odometry is published at ``publish_rate`` when the realtime publisher is available.

/tf [tf2_msgs/msg/TFMessage]
  Transform from ``odom_frame_id`` to ``base_frame_id``. Published at
  ``publish_rate`` only when ``enable_odom_tf`` is ``true``.

Kinematics
----------

For a module at position ``(x_i, y_i)``, the commanded wheel-plane velocity is:

.. math::

   v_{ix} = v_x - \omega_z y_i

.. math::

   v_{iy} = v_y + \omega_z x_i

The steering command and drive angular velocity are:

.. math::

   \theta_i = \operatorname{atan2}(v_{iy}, v_{ix})

.. math::

   \dot{q}_i = \frac{\sqrt{v_{ix}^2 + v_{iy}^2}}{r}

where ``r`` is ``wheel_radius``.

The target steering angle is compared with the measured steering position. If rotating
the steering joint by :math:`\pi` and reversing the drive direction requires less steering
travel, the controller uses the reversed solution.

For a zero body-velocity command, drive velocity is set to zero and each steering module
holds its measured position.

Odometry
--------

Each measured drive angular velocity and steering position is converted to a wheel-plane
velocity:

.. math::

   u_{ix} = r \dot{q}_i \cos(\theta_i)

.. math::

   u_{iy} = r \dot{q}_i \sin(\theta_i)

The controller estimates the planar body velocity ``(v_x, v_y, omega_z)`` from all four
module velocity vectors and integrates it into ``x``, ``y``, and yaw.

Odometry is always based on measured module states. Invalid module state values stop drive
commands and cause the controller update to return an error.

Lifecycle and safety behavior
-----------------------------

During activation, the controller verifies that every required command and state interface
is available. Activation fails if any interface is missing.

Successful activation:

* clears the stored velocity command;
* resets odometry;
* sets every drive command to zero;
* initializes every steering command from its measured steering position.

During deactivation, the controller:

* rejects new velocity commands;
* clears the stored velocity command;
* sets every drive command to zero;
* holds every steering module at its measured position;
* releases stored module interface references.

Parameters
----------

Parameter overview
,,,,,,,,,,,,,,,,,,

``drive_joint_names``
  Four drive joint names in front-left, front-right, rear-left, and rear-right order.

``steering_joint_names``
  Four steering joint names in front-left, front-right, rear-left, and rear-right order.

``wheelbase``
  Longitudinal distance between the front and rear module centers, in meters.

``wheel_track``
  Lateral distance between the left and right module centers, in meters.

``wheel_radius``
  Drive-wheel radius, in meters.

``cmd_vel_timeout``
  Maximum command age in seconds. The default is ``0.5``. A value of ``0.0``
  disables command expiration.

``odom_frame_id``
  Odometry frame name. The default is ``odom``.

``base_frame_id``
  Robot base frame name. The default is ``base_link``.

``pose_covariance_diagonal``
  Six diagonal values for the published odometry pose covariance.

``twist_covariance_diagonal``
  Six diagonal values for the published odometry twist covariance.

``enable_odom_tf``
  Enables the odometry-to-base transform. The default is ``true``.

``publish_rate``
  Odometry and optional TF publication rate in hertz. The default is ``50.0``.

Generated parameter details
,,,,,,,,,,,,,,,,,,,,,,,,,,,

This controller uses the
`generate_parameter_library <https://github.com/PickNikRobotics/generate_parameter_library>`_
to handle its parameters. The parameter definition file contains the descriptions,
defaults, and validation rules for every controller parameter.

.. generate_parameter_library_details:: ../src/swerve_drive_controller_parameter.yaml

An example parameter file is available in the test configuration:

.. literalinclude:: ../test/config/test_swerve_drive_controller.yaml
   :language: yaml
