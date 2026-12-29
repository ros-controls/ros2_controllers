# Copyright 2026 ros2_control Development Team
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

"""Unit tests for how the plugin handles unknown or outdated controller lists."""

import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from python_qt_binding.QtCore import QEvent, QObject
from python_qt_binding.QtWidgets import QApplication, QFormLayout, QWidget

from rqt_joint_trajectory_controller import double_editor as double_editor_module
from rqt_joint_trajectory_controller import joint_trajectory_controller as jtc_module

JointTrajectoryController = jtc_module.JointTrajectoryController


def test_update_jtc_list_keeps_selection_if_controller_list_is_unknown(monkeypatch):
    update_combo = Mock()
    monkeypatch.setattr(jtc_module, "update_combo", update_combo)
    plugin = SimpleNamespace(
        _list_controllers=Mock(return_value=None),
        _widget=SimpleNamespace(jtc_combo=Mock()),
        _robot_joint_limits={},
        _running_jtc=[],
    )
    plugin._running_jtc_info = lambda: JointTrajectoryController._running_jtc_info(plugin)

    JointTrajectoryController._update_jtc_list(plugin)

    update_combo.assert_not_called()
    plugin._widget.jtc_combo.clear.assert_not_called()


def test_load_jtc_ignores_controller_that_is_not_running_anymore():
    plugin = SimpleNamespace(_running_jtc=[], _jtc_name="gone_controller", _joint_names=[])

    JointTrajectoryController._load_jtc(plugin)

    assert plugin._joint_names == []


class _FakeCombo:
    """Minimal QComboBox stand-in: a list of items and a selected index."""

    def __init__(self, items=()):
        self.items = list(items)
        self.index = 0 if self.items else -1

    def count(self):
        return len(self.items)

    def itemText(self, i):
        return self.items[i]

    def findText(self, text):
        return self.items.index(text) if text in self.items else -1

    def setCurrentIndex(self, i):
        self.index = i

    def currentText(self):
        return self.items[self.index] if self.index >= 0 else ""


def test_restore_settings_selects_saved_jtc_once_controller_list_arrives(monkeypatch):
    def fake_update_combo(combo, names):
        combo.items = list(names)

    monkeypatch.setattr(jtc_module, "update_combo", fake_update_combo)
    jtc = SimpleNamespace(
        name="arm_controller",
        type="joint_trajectory_controller/JointTrajectoryController",
        state="active",
        required_state_interfaces=["joint1/position"],
    )
    responses = iter([None, [jtc]])  # first call: no response received yet
    plugin = SimpleNamespace(
        _list_controllers=lambda: next(responses),
        _widget=SimpleNamespace(
            cm_combo=_FakeCombo(["/controller_manager"]), jtc_combo=_FakeCombo()
        ),
        _robot_joint_limits={"joint1": {}},
        _running_jtc=[],
        _pending_jtc_name=None,
        _update_cm_list=lambda: None,
    )
    plugin._running_jtc_info = lambda: JointTrajectoryController._running_jtc_info(plugin)
    plugin._update_jtc_list = lambda: JointTrajectoryController._update_jtc_list(plugin)
    settings = SimpleNamespace(
        value={"cm_ns": "/controller_manager", "jtc_name": "arm_controller"}.get
    )

    JointTrajectoryController.restore_settings(plugin, None, settings)
    assert plugin._widget.jtc_combo.currentText() == ""

    plugin._update_jtc_list()  # next timer tick, response has arrived

    assert plugin._widget.jtc_combo.currentText() == "arm_controller"


def test_restore_settings_selects_saved_jtc_once_robot_description_arrives(monkeypatch):
    def fake_update_combo(combo, names):
        combo.items = list(names)

    joint_limits = iter([{}, {"joint1": {}}])  # first call: no robot_description received yet
    monkeypatch.setattr(jtc_module, "update_combo", fake_update_combo)
    monkeypatch.setattr(jtc_module, "get_joint_limits", lambda *args: next(joint_limits))
    jtc = SimpleNamespace(
        name="arm_controller",
        type="joint_trajectory_controller/JointTrajectoryController",
        state="active",
        required_state_interfaces=["joint1/position"],
    )
    plugin = SimpleNamespace(
        _list_controllers=lambda: [jtc],
        _widget=SimpleNamespace(
            cm_combo=_FakeCombo(["/controller_manager"]), jtc_combo=_FakeCombo()
        ),
        _node=None,
        _robot_joint_limits={},
        _running_jtc=[],
        _pending_jtc_name=None,
        _update_cm_list=lambda: None,
    )
    plugin._running_jtc_info = lambda: JointTrajectoryController._running_jtc_info(plugin)
    plugin._update_jtc_list = lambda: JointTrajectoryController._update_jtc_list(plugin)
    settings = SimpleNamespace(
        value={"cm_ns": "/controller_manager", "jtc_name": "arm_controller"}.get
    )

    JointTrajectoryController.restore_settings(plugin, None, settings)
    assert plugin._widget.jtc_combo.currentText() == ""

    plugin._update_jtc_list()  # next timer tick, robot_description has arrived

    assert plugin._widget.jtc_combo.currentText() == "arm_controller"


def test_update_cmd_cb_sends_nothing_before_first_controller_state(monkeypatch):
    monkeypatch.setattr(jtc_module.rclpy, "ok", lambda: True)
    plugin = SimpleNamespace(
        _cmd_pub=Mock(),
        _joint_names=["joint1"],
        _joint_pos={"joint1": {"command": 0.3}},  # slider moved, no state received yet
        _robot_joint_limits={"joint1": {"max_velocity": 1.0}},
        _min_traj_dur=0.5,
        _speed_scale=0.5,
    )

    JointTrajectoryController._update_cmd_cb(plugin)

    plugin._cmd_pub.publish.assert_not_called()


def test_load_jtc_logs_joint_name_if_widget_creation_fails(monkeypatch):
    def failing_editor(min_val, max_val):
        raise AssertionError("min_val < max_val")

    monkeypatch.setattr(jtc_module, "DoubleEditor", failing_editor)
    jtc = SimpleNamespace(name="arm_controller", required_state_interfaces=["joint1/position"])
    plugin = SimpleNamespace(
        _running_jtc=[jtc],
        _jtc_name="arm_controller",
        _cm_ns="/controller_manager",
        _joint_pos={},
        _robot_joint_limits={"joint1": {"min_position": 1.0, "max_position": 1.0}},
        _widget=SimpleNamespace(joint_group=Mock()),
        _node=Mock(),
        _on_jtc_enabled=Mock(),
        _state_cb=Mock(),
        _update_single_cmd_cb=Mock(),
        _on_joint_state_change=Mock(),
        jointStateChanged=Mock(),
    )

    JointTrajectoryController._load_jtc(plugin)

    plugin._node.get_logger().error.assert_called_once()
    message = plugin._node.get_logger().error.call_args.args[0]
    assert "joint1" in message
    assert "min_val < max_val" in message


def test_update_cmd_cb_stops_on_any_shutdown_context_error(monkeypatch):
    monkeypatch.setattr(jtc_module.rclpy, "ok", lambda: True)
    plugin = SimpleNamespace(
        _cmd_pub=Mock(publish=Mock(side_effect=RuntimeError("context is invalid"))),
        _update_cmd_timer=Mock(),
        _joint_names=["joint1"],
        _joint_pos={"joint1": {"position": 0.0}},
        _robot_joint_limits={"joint1": {"max_velocity": 1.0}},
        _min_traj_dur=0.5,
        _speed_scale=0.5,
    )

    JointTrajectoryController._update_cmd_cb(plugin)

    plugin._update_cmd_timer.stop.assert_called_once()


class _FakeContext(QObject):
    def __init__(self):
        super().__init__()
        self.node = Mock()
        self.node.get_namespace.return_value = "/"
        self.widgets = []

    def serial_number(self):
        return 1

    def add_widget(self, widget):
        self.widgets.append(widget)


@pytest.fixture
def qt_app():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    yield app
    app.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    app.processEvents()


@pytest.fixture
def init_context(qt_app, monkeypatch):
    pkg_dir = str(Path(__file__).resolve().parents[1])
    monkeypatch.setattr(jtc_module, "get_package_share_directory", lambda _: pkg_dir)
    monkeypatch.setattr(double_editor_module, "get_package_share_directory", lambda _: pkg_dir)
    monkeypatch.setattr(jtc_module, "ControllerManagerLister", lambda _: Mock(return_value=[]))
    monkeypatch.setattr(jtc_module, "subscribe_to_robot_description", lambda _: Mock())

    ctx = _FakeContext()
    yield ctx
    for widget in ctx.widgets:
        widget.deleteLater()
    ctx.deleteLater()


def test_init_does_not_start_timers_before_initialization_finishes(init_context, monkeypatch):
    monkeypatch.setattr(
        jtc_module,
        "subscribe_to_robot_description",
        Mock(side_effect=RuntimeError("interrupted")),
    )

    plugin = JointTrajectoryController.__new__(JointTrajectoryController)
    with pytest.raises(RuntimeError):
        plugin.__init__(init_context)

    assert not plugin._update_cm_list_timer.isActive()
    assert not plugin._update_jtc_list_timer.isActive()
    assert plugin._list_controllers is None
    assert plugin._cmd_pub is None
    assert plugin._state_sub is None
    plugin._update_jtc_list()


def test_init_starts_polling_timers_after_setup_completes(init_context):
    plugin = JointTrajectoryController(init_context)

    assert plugin._update_cm_list_timer.isActive()
    assert plugin._update_jtc_list_timer.isActive()
    assert plugin._list_controllers is None
    assert plugin._cmd_pub is None
    assert plugin._state_sub is None

    plugin.shutdown_plugin()
    assert not plugin._update_cm_list_timer.isActive()
    assert not plugin._update_jtc_list_timer.isActive()


def test_double_editor_caches_ui_file_lookup(qt_app, monkeypatch):
    pkg_dir = Path(__file__).resolve().parents[1]
    get_share = Mock(return_value=str(pkg_dir))
    monkeypatch.setattr(double_editor_module.DoubleEditor, "_ui_file", None)
    monkeypatch.setattr(double_editor_module, "get_package_share_directory", get_share)

    first = double_editor_module.DoubleEditor(-1.0, 1.0)
    second = double_editor_module.DoubleEditor(-2.0, 2.0)

    assert get_share.call_count == 1
    first.deleteLater()
    second.deleteLater()


def test_joint_widgets_are_cached_on_load_and_cleared_on_unload(qt_app, monkeypatch):
    created = []

    def fake_editor(min_val, max_val):
        editor = QWidget()
        editor.valueChanged = Mock()
        created.append(editor)
        return editor

    monkeypatch.setattr(jtc_module, "DoubleEditor", fake_editor)
    jtc = SimpleNamespace(
        name="arm_controller",
        required_state_interfaces=["joint1/position", "joint2/position"],
    )
    joint_group = QWidget()
    joint_group.setLayout(QFormLayout())
    plugin = SimpleNamespace(
        _running_jtc=[jtc],
        _jtc_name="arm_controller",
        _cm_ns="/controller_manager",
        _joint_pos={},
        _joint_editors=[],
        _robot_joint_limits={
            "joint1": {"min_position": -1.0, "max_position": 1.0},
            "joint2": {"min_position": -1.0, "max_position": 1.0},
        },
        _widget=SimpleNamespace(joint_group=joint_group, enable_button=Mock()),
        _node=Mock(),
        _on_jtc_enabled=Mock(),
        _state_cb=Mock(),
        _update_single_cmd_cb=Mock(),
        _on_joint_state_change=Mock(),
        _unregister_state_sub=Mock(),
        _unregister_cmd_pub=Mock(),
        jointStateChanged=Mock(),
    )

    JointTrajectoryController._load_jtc(plugin)
    assert JointTrajectoryController._joint_widgets(plugin) == created
    assert len(created) == 2

    JointTrajectoryController._unload_jtc(plugin)
    assert JointTrajectoryController._joint_widgets(plugin) == []

    joint_group.deleteLater()
