:github_url: https://github.com/ros-controls/ros2_controllers/blob/{REPOS_FILE_BRANCH}/joint_trajectory_controller/doc/userdoc.rst

.. _joint_trajectory_controller_userdoc:

joint_trajectory_controller
===========================

Controller for executing joint-space trajectories on a group of joints.
The controller interpolates in time between the points so that their distance can be arbitrary.
Even trajectories with only one point are accepted.
Trajectories are specified as a set of waypoints to be reached at specific time instants,
which the controller attempts to execute as well as the mechanism allows.
Waypoints consist of positions, and optionally velocities and accelerations.

*Parts of this documentation were originally published in the ROS 1 wiki under the* `CC BY 3.0 license <https://creativecommons.org/licenses/by/3.0/>`_. *Citations are given in the respective section, but were adapted for the ROS 2 implementation.* [#f1]_

Hardware interface types
-------------------------------

Currently, joints with hardware interface types ``position``, ``velocity``, ``acceleration``, and ``effort`` (defined `here <https://github.com/ros-controls/ros2_control/blob/{REPOS_FILE_BRANCH}/hardware_interface/include/hardware_interface/types/hardware_interface_type_values.hpp>`_) are supported in the following combinations as command interfaces:

* ``position``
* ``position``, ``velocity``
* ``position``, ``velocity``, ``acceleration``
* ``velocity``
* ``effort``
* ``position``, ``effort``

This means that the joints can have one or more command interfaces, where the following control laws are applied at the same time:

* For command interfaces ``position``, the desired positions are simply forwarded to the joints,
* For command interfaces ``acceleration``, desired accelerations are simply forwarded to the joints.
* For ``velocity`` command interfaces, the position+velocity trajectory following error is mapped to ``velocity`` commands through a PID loop if it is configured (:ref:`parameters`).
* For ``effort`` command interface (without ``position`` command interface), the position+velocity trajectory following error is mapped to ``effort`` commands through a PID loop if it is configured (:ref:`parameters`). In addition, it adds trajectory's effort as feedforward effort to the PID output.
* For ``position, effort`` command interface, PID loop is not used. If the trajectory contains effort, its value will be passed directly to the ``effort`` interface while the desired positions will be forwarded to the ``position`` interface. This could be useful for manipulation tasks where you need to add that extra force to maintain contact.

This leads to the following allowed combinations of command and state interfaces:

* With command interface ``position``, there are no restrictions for state interfaces.
* With command interface ``velocity``:

  * if command interface ``velocity`` is the only one, state interfaces must include  ``position, velocity`` .

* With command interface ``effort`` or ``position, effort``, state interfaces must include  ``position, velocity``.

* With command interface ``acceleration``, state interfaces must include  ``position, velocity``.

Further restrictions of state interfaces exist:

* ``velocity`` state interface cannot be used if ``position`` interface  is missing.
* ``acceleration`` state interface cannot be used if ``position`` and ``velocity`` interfaces are not present.

Example controller configurations can be found :ref:`below <ROS 2 interface>`.

Other features
--------------

* Realtime-safe implementation.

* Proper handling of wrapping (continuous) joints.

* Robust to system clock changes: Discontinuous system clock changes do not cause discontinuities in the execution of already queued trajectory segments.

* Chainable: a preceding controller can write the desired state of each cycle to the reference interfaces, see `References`_.

* Optional smooth deceleration on cancel: Instead of abruptly holding position, the controller can decelerate joints to a stop using configurable per-joint deceleration limits. See :ref:`joint_trajectory_controller_decelerate_on_cancel`.


Using Joint Trajectory Controller(s)
------------------------------------

The controller expects at least position feedback from the hardware.
Joint velocities and accelerations are optional.
Currently the controller does not internally integrate velocity from acceleration and position from velocity.
Therefore if the hardware provides only acceleration or velocity states they have to be integrated in the hardware-interface implementation of velocity and position to use these controllers.

The generic version of Joint Trajectory controller is implemented in this package.
A yaml file for using it could be:

   .. code-block:: yaml

      controller_manager:
        ros__parameters:
          joint_trajectory_controller:
            type: "joint_trajectory_controller/JointTrajectoryController"

      joint_trajectory_controller:
        ros__parameters:
          joints:
            - joint1
            - joint2
            - joint3
            - joint4
            - joint5
            - joint6

          command_interfaces:
            - position

          state_interfaces:
            - position
            - velocity

          action_monitor_rate: 20.0

          allow_partial_joints_goal: false
          interpolate_from_desired_state: true
          constraints:
            stopped_velocity_tolerance: 0.01
            goal_time: 10.0
            joint1:
              trajectory: 0.05
              goal: 0.03


Ingesting positions-only action chunks
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Action policies (e.g. diffusion policy, ACT) emit *action chunks*: short trajectories of
positions-only waypoints with no velocities and often no timing. Fed positions-only, the controller
interpolates linearly (C0), yielding discontinuous velocities at every waypoint (see :ref:`trajectory
representation <joint_trajectory_controller_trajectory_representation>` for the plotted comparison).

``positions_upsampling.enable`` solves the knot velocities of a global cubic spline for incoming
positions-only messages on ``~/joint_trajectory``, upgrading them from C0 to C2. The state the
controller last commanded is prepended as an extra waypoint at ``time_from_start = 0``, so the
segment into the first waypoint is part of the solve and a chunk arriving mid-motion continues it
rather than braking to a stop. The spline always ends at rest. Messages that already carry
velocities pass through unchanged; the feature is off by default and has no effect when
``interpolation_method`` is ``none``.

The extra waypoint is only prepended when the message has a zero ``header.stamp`` and its first
waypoint sits at ``time_from_start > 0``. Both hold for chunks timed by ``policy_frequency``.
Otherwise the solve falls back to a rest start (``v0 = 0``), and the chunk accelerates from a
standstill into its first waypoint. The same fallback applies to the very first chunk after
activation, before the controller has commanded anything.

``positions_upsampling.policy_frequency`` (double, Hz) synthesizes
``time_from_start = (i + 1) / policy_frequency`` for chunks that arrive without timing, placing the
first waypoint one policy step ahead. ``0`` means the chunks must carry their own
strictly-increasing ``time_from_start``.

   .. code-block:: yaml

      arm_controller:
        ros__parameters:
          joints:
            - joint1
            - joint2
          command_interfaces:
            - position
          state_interfaces:
            - position
          positions_upsampling:
            enable: true
            policy_frequency: 30.0

   .. note::
      Only the topic interface (``~/joint_trajectory``) is upsampled. ``FollowJointTrajectory``
      action goals bypass this path and are not upsampled.


Preemption policy [#f1]_
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Only one action goal can be active at any moment, or none if the topic interface is used. Path and goal tolerances are checked only for the trajectory segments of the active goal.

When an active action goal is preempted by another command coming from the action interface, the goal is aborted and the client is notified. The trajectory is replaced in a defined way, see :ref:`trajectory replacement <joint_trajectory_controller_trajectory_replacement>`.

Sending an empty trajectory message from the topic interface (not the action interface) will override the current action goal and not abort the action.

.. _ROS 2 interface:

Description of controller's interfaces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

References
,,,,,,,,,,,,,,,,,,

The controller is chainable. It exports the reference interfaces
``<controller_name>/<joint>/position``, ``<controller_name>/<joint>/velocity`` and
``<controller_name>/<joint>/acceleration`` for all ``joints``, and
``<controller_name>/<joint>/effort`` only if it has an ``effort`` command interface.
The controller uses from the references what its command interfaces need, like from a trajectory
point.

A preceding controller claims these interfaces and puts the controller into chained mode.
For example, a joint trajectory controller for several robots sets its ``command_joints`` to
``<controller_name>/<joint>`` of the controllers of each robot.
It samples one trajectory for all robots and writes the desired state of each cycle to the
references. The controllers of the robots can run at the rate of their hardware (asynchronous).

In chained mode, the controller:

* uses the references as the desired state of the cycle and writes the commands from them,
  with the PID adapter if it is configured. It does not interpolate.
* keeps the last command if a position reference is not set (NaN). Velocity, acceleration and
  effort references that are not set are zero.
* uses the effort reference like the effort of a trajectory point: as feed-forward of the PID
  adapter with effort command interfaces, otherwise as effort command.
* keeps the value of the last cycle for a reference that the preceding controller is writing
  at the same time (locked).
* rejects action goals and ignores the trajectory topic. The preceding controller checks the
  tolerances and reports the result of the action.
* publishes ``~/controller_state`` with the references as ``reference``.

When the preceding controller is deactivated, the controller manager restarts the controller
without chained mode. Then it accepts trajectories from the action and the topic again.

.. note::
  The controller derives from ``ChainableControllerInterface``. Its ``update()`` is ``final``.
  A class that derives from the joint trajectory controller and overrides ``update()`` must
  override ``update_and_write_commands()`` instead. The controller reads the action goal and the
  topic in ``update_reference_from_subscribers()``.

States
,,,,,,,,,,,,,,,,,,

The state interfaces are defined with ``joints`` and ``state_interfaces`` parameters as follows: ``<joint>/<state_interface>``.

Legal combinations of state interfaces are given in section `Hardware Interface Types`_.

Commands
,,,,,,,,,

There are two mechanisms for sending trajectories to the controller:

* via action, see :ref:`actions <Actions>`
* via topic, see :ref:`subscriber <Subscriber>`

Both use the ``trajectory_msgs/msg/JointTrajectory`` message to specify trajectories, and require specifying values for all the controller joints (as opposed to only a subset) if ``allow_partial_joints_goal`` is not set to ``True``. For further information on the message format, see :ref:`trajectory representation <joint_trajectory_controller_trajectory_representation>`.

.. _Actions:

Actions  [#f1]_
,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,

<controller_name>/follow_joint_trajectory [control_msgs::action::FollowJointTrajectory]
  Action server for commanding the controller

The primary way to send trajectories is through the action interface, and should be favored when execution monitoring is desired.

Action goals allow to specify not only the trajectory to execute, but also (optionally) path and goal tolerances. For details, see the `JointTolerance message <https://github.com/ros-controls/control_msgs/blob/master/control_msgs/msg/JointTolerance.msg>`_:

.. code-block:: markdown

  The tolerances specify the amount the position, velocity, and
  accelerations can vary from the setpoints.  For example, in the case
  of trajectory control, when the actual position varies beyond
  (desired position + position tolerance), the trajectory goal may
  abort.

  There are two special values for tolerances:
    * 0 - The tolerance is unspecified and will remain at whatever the default is
    * -1 - The tolerance is "erased".  If there was a default, the joint will be
          allowed to move without restriction.

When no tolerances are specified, the defaults given in the parameter interface are used (see :ref:`parameters`).
Velocity path and goal tolerances (including ``constraints.stopped_velocity_tolerance``) are enforced whenever a ``velocity`` state interface is present, regardless of the configured command interfaces.
If tolerances are violated during trajectory execution, the action goal is aborted, the client is notified, and the current position is held.

The action server returns success to the client and continues with the last commanded point after the target is reached within the specified tolerances.

.. _Subscriber:

Subscriber [#f1]_
,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,

<controller_name>/joint_trajectory [trajectory_msgs::msg::JointTrajectory]
  Topic for commanding the controller

The topic interface is a fire-and-forget alternative. Use this interface if you don't care about execution monitoring.
The goal tolerance specification is not used in this case, as there is no mechanism to notify the sender about tolerance violations. If state tolerances are violated, the trajectory is aborted and the current position is held.
Note that although some degree of monitoring is available through the ``~/query_state`` service and ``~/controller_state`` topic it is much more cumbersome to realize than with the action interface.


Publishers
,,,,,,,,,,,

<controller_name>/controller_state [control_msgs::msg::JointTrajectoryControllerState]
  Topic publishing internal states with the update-rate of the controller manager


Services
,,,,,,,,,,,

<controller_name>/query_state [control_msgs::srv::QueryTrajectoryState]
  Query controller state at any future time


Further information
--------------------------------------------------------------

.. toctree::
   :titlesonly:

   Trajectory Representation <trajectory.rst>
   Decelerate on cancel <decelerate_on_cancel.rst>
   Speed scaling <speed_scaling.rst>
   joint_trajectory_controller Parameters <parameters.rst>
   rqt_joint_trajectory_controller <../../rqt_joint_trajectory_controller/doc/userdoc.rst>


.. rubric:: Footnote

.. [#f1] Adolfo Rodriguez: `joint_trajectory_controller <http://wiki.ros.org/joint_trajectory_controller>`_
