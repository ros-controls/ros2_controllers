^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rqt_joint_trajectory_controller
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

6.11.1 (2026-12-05)
-------------------
* Poll for the rqt_jtc node in test_node_start instead of a fixed sleep (`#2823 <https://github.com/ros-controls/ros2_controllers/issues/2823>`_)
* rqt-jtc: allow SIGABRT on shutdown for all Python versions (`#2815 <https://github.com/ros-controls/ros2_controllers/issues/2815>`_)
* Contributors: Christoph Fröhlich

6.11.0 (2026-11-30)
-------------------
* rqt-jtc: reuse is_shutdown_context_error when publishing commands (`#2740 <https://github.com/ros-controls/ros2_controllers/issues/2740>`_)
* rqt-jtc: remove unused utils (`#2739 <https://github.com/ros-controls/ros2_controllers/issues/2739>`_)
* rqt-jtc: read the joint limits of all joints, including incomplete ones (`#2738 <https://github.com/ros-controls/ros2_controllers/issues/2738>`_)
* rqt-jtc: log which joint widget could not be created and why (`#2737 <https://github.com/ros-controls/ros2_controllers/issues/2737>`_)
* rqt-jtc: do not send commands before the first controller state (`#2736 <https://github.com/ros-controls/ros2_controllers/issues/2736>`_)
* rqt-jtc: make the controller list requests non-blocking (`#2731 <https://github.com/ros-controls/ros2_controllers/issues/2731>`_)
* Contributors: Christoph Fröhlich

6.10.1 (2026-11-04)
-------------------
* rqt-jtc: reuse shared rqt node (`#2558 <https://github.com/ros-controls/ros2_controllers/issues/2558>`_)
* Contributors: Dennis Lanov

6.10.0 (2026-10-05)
-------------------

6.9.0 (2026-08-12)
------------------
* Fix another shutdown race with rqt_jtc (`#2467 <https://github.com/ros-controls/ros2_controllers/issues/2467>`_)
* [RQT-JTC] Allow incomplete joint limits (`#2404 <https://github.com/ros-controls/ros2_controllers/issues/2404>`_)
* Contributors: Christoph Fröhlich

6.8.0 (2026-07-01)
------------------
* rqt-jtc: Fix more shutdown races (`#2431 <https://github.com/ros-controls/ros2_controllers/issues/2431>`_)
* rqt-jtc: Add launch test, fix Qt6 API changes and more(`#2405 <https://github.com/ros-controls/ros2_controllers/issues/2405>`_)
* Contributors: Christoph Fröhlich

6.7.0 (2026-05-12)
------------------
* Add lyrical workflows, update README, and fix gcc-15 issues (`#2344 <https://github.com/ros-controls/ros2_controllers/issues/2344>`_)
* [rqt_jtc] Use urdf_parser_py (`#2254 <https://github.com/ros-controls/ros2_controllers/issues/2254>`_)
* Contributors: Christoph Fröhlich, Sahil Lakhmani

6.6.0 (2026-04-22)
------------------
* [RQT_JTC] add unit tests for parse_joint_limits (`#2281 <https://github.com/ros-controls/ros2_controllers/issues/2281>`_)
* Contributors: Sahil Lakhmani

6.5.0 (2026-04-02)
------------------
* rqt_jtc: Check for interface type when adding joint names (`#2231 <https://github.com/ros-controls/ros2_controllers/issues/2231>`_)
* Contributors: Felix Exner

6.4.0 (2026-03-12)
------------------

6.3.0 (2026-02-03)
------------------

6.2.0 (2025-12-31)
------------------

6.1.0 (2025-12-01)
------------------

6.0.0 (2025-11-10)
------------------
* fix issue of not listing new JTCs (`#1891 <https://github.com/ros-controls/ros2_controllers/issues/1891>`_)
* Contributors: Peter Mitrano (AR)

5.8.0 (2025-10-02)
------------------

5.7.0 (2025-09-12)
------------------

5.6.1 (2025-08-30)
------------------

5.6.0 (2025-08-29)
------------------

5.5.0 (2025-07-31)
------------------

5.4.0 (2025-07-23)
------------------

5.3.0 (2025-07-14)
------------------
* fix rqt_joint_trajectory_controller for robots with namespace (`#1792 <https://github.com/ros-controls/ros2_controllers/issues/1792>`_)
* Contributors: Oscar Lima

5.2.0 (2025-06-23)
------------------

5.1.0 (2025-06-11)
------------------

5.0.2 (2025-05-26)
------------------

5.0.1 (2025-05-24)
------------------

5.0.0 (2025-05-17)
------------------

4.24.0 (2025-04-27)
-------------------

4.23.0 (2025-04-10)
-------------------
* Bump version of pre-commit hooks (`#1618 <https://github.com/ros-controls/ros2_controllers/issues/1618>`_)
* Contributors: github-actions[bot]

4.22.0 (2025-03-17)
-------------------
* [JTC] Accept larger number of `joints` than `command_joints` (`#809 <https://github.com/ros-controls/ros2_controllers/issues/809>`_)
* Update documentation of rqt_joint_trajectory_controller (`#1578 <https://github.com/ros-controls/ros2_controllers/issues/1578>`_)
* Contributors: Aditya Pawar, Christoph Fröhlich

4.21.0 (2025-03-01)
-------------------

4.20.0 (2025-01-29)
-------------------

4.19.0 (2025-01-13)
-------------------

4.18.0 (2024-12-19)
-------------------

4.17.0 (2024-12-07)
-------------------
* Update maintainers and add url tags (`#1363 <https://github.com/ros-controls/ros2_controllers/issues/1363>`_)
* Contributors: Christoph Fröhlich

4.16.0 (2024-11-08)
-------------------

4.15.0 (2024-10-07)
-------------------

4.14.0 (2024-09-11)
-------------------
* Fix bug for displaying all controllers (`#1259 <https://github.com/ros-controls/ros2_controllers/issues/1259>`_)
* Contributors: Francisco Martín Rico

4.13.0 (2024-08-22)
-------------------

4.12.1 (2024-08-14)
-------------------

4.12.0 (2024-07-23)
-------------------

4.11.0 (2024-07-09)
-------------------

4.10.0 (2024-07-01)
-------------------

4.9.0 (2024-06-05)
------------------
* [RQT-JTC] limits from jtc controlled joints (`#1146 <https://github.com/ros-controls/ros2_controllers/issues/1146>`_)
* Contributors: Jakub Delicat

4.8.0 (2024-05-14)
------------------

4.7.0 (2024-03-22)
------------------
* [CI] Code coverage + pre-commit (`#1057 <https://github.com/ros-controls/ros2_controllers/issues/1057>`_)
* Contributors: Christoph Fröhlich

4.6.0 (2024-02-12)
------------------

4.5.0 (2024-01-31)
------------------

4.4.0 (2024-01-11)
------------------

4.3.0 (2024-01-08)
------------------
* Add rqt_JTC to docs (`#950 <https://github.com/ros-controls/ros2_controllers/issues/950>`_)
* Contributors: Christoph Fröhlich

4.2.0 (2023-12-12)
------------------
* Fix rqt jtc bugs for continuous joints and other minor bugs (`#890 <https://github.com/ros-controls/ros2_controllers/issues/890>`_)
* Contributors: Sai Kishor Kothakota

4.1.0 (2023-12-01)
------------------

4.0.0 (2023-11-21)
------------------

3.17.0 (2023-10-31)
-------------------

3.16.0 (2023-09-20)
-------------------

3.15.0 (2023-09-11)
-------------------

3.14.0 (2023-08-16)
-------------------

3.13.0 (2023-08-04)
-------------------

3.12.0 (2023-07-18)
-------------------

3.11.0 (2023-06-24)
-------------------

3.10.1 (2023-06-06)
-------------------

3.10.0 (2023-06-04)
-------------------
* Adapted rqt_jtc to newest control_msgs for jtc (`#643 <https://github.com/ros-controls/ros2_controllers/issues/643>`_)
* Contributors: gwalck

3.9.0 (2023-05-28)
------------------

3.8.0 (2023-05-14)
------------------
* switch from dash to underscore in setup.cfg (`#595 <https://github.com/ros-controls/ros2_controllers/issues/595>`_)
* Contributors: Alex Moriarty

3.7.0 (2023-05-02)
------------------

3.6.0 (2023-04-29)
------------------

3.5.0 (2023-04-14)
------------------

3.4.0 (2023-04-02)
------------------

3.3.0 (2023-03-07)
------------------

3.2.0 (2023-02-10)
------------------

3.1.0 (2023-01-26)
------------------

3.0.0 (2023-01-19)
------------------
* 🔧 Fixes and updated on pre-commit hooks and their action (`#492 <https://github.com/ros-controls/ros2_controllers/issues/492>`_)
* Contributors: Denis Štogl

2.15.0 (2022-12-06)
-------------------

2.14.0 (2022-11-18)
-------------------

2.13.0 (2022-10-05)
-------------------

2.12.0 (2022-09-01)
-------------------
* fix: :bug: make bare exceptions more narrow (`#422 <https://github.com/ros-controls/ros2_controllers/issues/422>`_)
* Fix formatting because pre-commit was not running on CI for some time. (`#409 <https://github.com/ros-controls/ros2_controllers/issues/409>`_)
* Contributors: Denis Štogl, Jaron Lundwall

2.11.0 (2022-08-04)
-------------------

2.10.0 (2022-08-01)
-------------------
* Formatting changes from pre-commit (`#400 <https://github.com/ros-controls/ros2_controllers/issues/400>`_)
* port rqt_joint_trajectory_controller to ros2 (`#356 <https://github.com/ros-controls/ros2_controllers/issues/356>`_)
* Contributors: Bence Magyar, Noel Jiménez García, Tyler Weaver

2.9.0 (2022-07-14)
------------------

2.8.0 (2022-07-09)
------------------

2.7.0 (2022-07-03)
------------------

2.6.0 (2022-06-18)
------------------

2.5.0 (2022-05-13)
------------------

2.4.0 (2022-04-29)
------------------

2.3.0 (2022-04-21)
------------------

2.2.0 (2022-03-25)
------------------

2.1.0 (2022-02-23)
------------------

2.0.1 (2022-02-01)
------------------

2.0.0 (2022-01-28)
------------------

1.3.0 (2022-01-11)
------------------

1.2.0 (2021-12-29)
------------------

1.1.0 (2021-10-25)
------------------

1.0.0 (2021-09-29)
------------------

0.5.0 (2021-08-30)
------------------

0.4.1 (2021-07-08)
------------------

0.4.0 (2021-06-28)
------------------

0.3.1 (2021-05-23)
------------------

0.3.0 (2021-05-21)
------------------

0.2.1 (2021-05-03)
------------------

0.2.0 (2021-02-06)
------------------

0.1.2 (2021-01-07)
------------------

0.1.1 (2021-01-06)
------------------

0.1.0 (2020-12-23)
------------------
