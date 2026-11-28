"""Controller selection, live inputs and persistent per-controller ROS mappings."""

import json
from pathlib import Path

import numpy as np
from controller_input import ControllerMonitor
from controller_input.policy_control import velocity_command
from PySide6.QtCore import QSettings, QTimer
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
from simulation.policy import POLICY_COMMANDS
from widgets.controller_selector import ControllerSelector

from .leg_lift import LEG_DIRECTIONS, AllLegModel, MappedLegJoystick
from .playback import ControllerPlayback
from .policy_panel import PolicyControlPanel

TAB_TITLE = "Controller"
TAB_ORDER = 40


class ControllerTab(QWidget):
    """Map controller inputs to torque, snapshots and one-shot or held sequences."""

    TARGET_ACTIONS = frozenset(
        ("snapshot", "sequence", "sequence_once", *POLICY_COMMANDS)
    )
    ACTIONS = (
        ("Unmapped", ""), ("Torque on", "torque_on"), ("Torque off", "torque_off"),
        ("Snapshot", "snapshot"), ("Sequence (hold to repeat)", "sequence"),
        ("Sequence (one shot)", "sequence_once"),
        ("Policy forward (hold)", "policy_forward"),
        ("Policy backward (hold)", "policy_backward"),
        ("Policy left (hold)", "policy_left"), ("Policy right (hold)", "policy_right"),
        ("Policy turn left (hold)", "policy_turn_left"),
        ("Policy turn right (hold)", "policy_turn_right"),
        ("Legs up", "legs_up"), ("Legs down", "legs_down"),
        ("Legs left", "legs_left"), ("Legs right", "legs_right"),
        ("Legs forward", "legs_forward"), ("Legs backward", "legs_backward"),
    )

    def __init__(self, parent=None, *, ros_manager=None, monitor=None, settings=None,
                 snapshot_directory=None, sequence_directory=None):
        super().__init__(parent)
        router = getattr(ros_manager, "controller_router", None)
        if router is not None:
            ros_manager = router
        workspace = Path(__file__).resolve().parents[3]
        self.settings = settings if settings is not None else QSettings("Saprog", "Controller")
        try:
            self.profiles = json.loads(self.settings.value("mappings", "{}"))
            if not isinstance(self.profiles, dict):
                self.profiles = {}
        except (TypeError, ValueError):
            self.profiles = {}
        self.profile = None
        self.rows = {}
        self._target_cache = {}
        self.pressed = set()
        self._baseline = True
        self._closed = False
        self.paths = {}
        self._source_folders = None
        self.monitor = monitor if monitor is not None else ControllerMonitor(self)
        self.playback = ControllerPlayback(
            ros_manager, snapshot_directory or workspace / "snapshots", self,
        )
        if router is not None:
            self.playback.clock = router.clock
        from simulation.policy_runner import PolicyRunner
        self.policy_runner = PolicyRunner(ros_manager, self)
        self._axes = ()
        self._policy_armed = False
        self.policy_timer = QTimer(self)
        self.policy_timer.setInterval(50)
        self.policy_timer.timeout.connect(self._policy_tick)
        self._leg_armed = False
        self.leg_motion = MappedLegJoystick(ros_manager, self, read_input=self._read_leg_input)
        if router is not None:
            self.leg_motion.clock = router.clock
        self.leg_timer = QTimer(self)
        self.leg_timer.setInterval(50)
        self.leg_timer.timeout.connect(self._leg_tick)
        outer = QVBoxLayout(self)
        title = QLabel("Controller")
        title.setObjectName("title")
        outer.addWidget(title)
        hint = QLabel(
            "Choose a controller and map its inputs. Snapshots and torque run on press; "
            "sequences run once per press or repeat while held. "
            "Leg actions move all feet while an input is active; axis deflection sets speed. "
            "The latest mapped press takes control."
        )
        hint.setWordWrap(True)
        outer.addWidget(hint)
        if router is not None:
            self.destination = QComboBox()
            self.destination.addItem("MuJoCo simulation", "simulation")
            self.destination.addItem("Physical robot (ROS / live EEPROM limits)", "hardware")
            self.destination.setAccessibleName("Controller output destination")
            outer.addWidget(self.destination)
            self.destination.currentIndexChanged.connect(
                lambda: self._select_target(router, self.destination.currentData()))
            router.target_changed.connect(lambda _target: self._stop("Output destination changed"))
        self.controller_selector = ControllerSelector(self.monitor, self.settings, self)
        self.device_combo = self.controller_selector.combo
        self.controller_selector.selection_requested.connect(self._select_device)
        outer.addWidget(self.controller_selector)
        sources = QGridLayout()
        self.folders = {}
        for row, (kind, folder) in enumerate((
            ("snapshot", snapshot_directory or workspace / "snapshots"),
            ("sequence", sequence_directory or workspace / "sequences"),
            ("policy", workspace / "policies"),
        )):
            sources.addWidget(QLabel(f"{kind.capitalize()} folder"), row, 0)
            saved = self.settings.value(f"{kind}_directory", str(folder))
            field = QLineEdit(str(folder) if (
                snapshot_directory if kind == "snapshot" else sequence_directory
            ) is not None else saved)
            field.setAccessibleName(f"{kind.capitalize()} folder")
            field.editingFinished.connect(self.refresh_files)
            sources.addWidget(field, row, 1)
            browse = QPushButton("Browse…")
            browse.clicked.connect(lambda _checked=False, key=kind: self._browse(key))
            sources.addWidget(browse, row, 2)
            self.folders[kind] = field
        reload_files = QPushButton("Refresh files")
        reload_files.clicked.connect(self.refresh_files)
        sources.addWidget(reload_files, 0, 3, 2, 1)
        outer.addLayout(sources)
        motion = QHBoxLayout()
        self.speed = QSpinBox()
        self.speed.setRange(1, 1023)
        self.speed.setValue(512)
        self.torque = QSpinBox()
        self.torque.setRange(0, 1023)
        self.torque.setValue(1023)
        for label, field in (("Servo speed", self.speed), ("Torque", self.torque)):
            field.setAccessibleName(label)
            motion.addWidget(QLabel(label))
            motion.addWidget(field)
        motion.addStretch(1)
        stop = QPushButton("Stop motion")
        stop.clicked.connect(lambda: self._stop("Controller motion stopped"))
        motion.addWidget(stop)
        outer.addLayout(motion)
        self.policy_panel = PolicyControlPanel(self)
        self.policy_panel.changed.connect(self._save_policy_control)
        self.policy_panel.set_device(None, {}, [])
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        control_tabs = QTabWidget()
        control_tabs.addTab(self.scroll, "Directional / action bindings")
        policy_scroll = QScrollArea()
        policy_scroll.setWidgetResizable(True)
        policy_scroll.setWidget(self.policy_panel)
        control_tabs.addTab(policy_scroll, "Continuous policy control")
        outer.addWidget(control_tabs, 1)
        self.device_status = QLabel("Detecting controllers…")
        self.device_status.setWordWrap(True)
        outer.addWidget(self.device_status)
        self.status_label = QLabel("Mappings are saved automatically for each controller type.")
        self.status_label.setWordWrap(True)
        outer.addWidget(self.status_label)
        note = QLabel(
            "Release or center to stop leg motion and held sequences; one-shot sequences continue. "
            "A movement already sent may finish."
        )
        note.setWordWrap(True)
        note.setObjectName("compactStatus")
        outer.addWidget(note)
        self.monitor.selected_changed.connect(self._selected_changed)
        self.monitor.inputs_changed.connect(self._inputs_changed)
        self.monitor.axes_changed.connect(self._axes_changed)
        self.monitor.status_changed.connect(self.device_status.setText)
        self.playback.status_changed.connect(self.status_label.setText)
        self.policy_runner.status_changed.connect(self.status_label.setText)
        self.leg_motion.status_changed.connect(self.status_label.setText)
        if ros_manager is not None:
            ros_manager.torque_release_requested.connect(
                lambda: self._stop("Controller motion stopped: torque released"))
        self.speed.valueChanged.connect(lambda: self._stop("Servo speed changed"))
        self.torque.valueChanged.connect(lambda: self._stop("Torque changed"))
        self.refresh_files()
        self._build_rows([])
        app = QApplication.instance()
        if app is not None:
            app.aboutToQuit.connect(self.shutdown)
        QTimer.singleShot(0, lambda: self.controller_selector.detect() if not self._closed else None)

    def _browse(self, kind):
        folder = QFileDialog.getExistingDirectory(
            self, f"Choose {kind} folder", self.folders[kind].text(),
        )
        if folder:
            self.folders[kind].setText(folder)
            self.refresh_files()

    def _select_target(self, router, target):
        self._stop("Output destination changed; release controls before starting")
        self._baseline = True
        router.select(target)
        self.playback.limits.refresh()

    def refresh_files(self):
        folders = {kind: field.text() for kind, field in self.folders.items()}
        if self._source_folders is not None and folders != self._source_folders:
            self._stop("Source folder changed")
        self._source_folders = folders
        for kind, field in self.folders.items():
            directory = Path(field.text()).expanduser()
            self.paths[kind] = sorted(
                (path for path in directory.rglob("*.json") if path.is_file()),
                key=lambda path: str(path).casefold(),
            ) if directory.is_dir() else []
            self.settings.setValue(f"{kind}_directory", str(directory))
        self.playback.snapshot_directory = Path(self.folders["snapshot"].text()).expanduser()
        for key, (_label, action, target) in self.rows.items():
            self._fill_targets(key, action.currentData(), target)
        self.policy_panel.set_paths(self.paths.get("policy", []))

    def showEvent(self, event):
        super().showEvent(event)
        self.playback.limits.refresh()
        self.refresh_files()
        self.leg_timer.start()
        self.policy_timer.start()

    def _select_device(self, _index=None):
        self._stop("Controller selection changed")
        self.monitor.select(self.device_combo.currentData())

    def _selected_changed(self, device):
        self._stop()
        self.pressed = set()
        self._axes = ()
        self._baseline = True
        self.profile = device["guid"] if device else None
        self._target_cache.clear()
        if device:
            if not isinstance(self.profiles.get(self.profile), dict):
                self.profiles[self.profile] = {}
        self._build_rows(device["controls"] if device else [])
        self.policy_panel.set_device(device, self._mapping("policy_control"),
                                     self.paths.get("policy", []))

    def _build_rows(self, controls):
        body = QWidget()
        grid = QGridLayout(body)
        self.row_grid = grid
        grid.setColumnStretch(2, 1)
        for column, text in enumerate(("Input / live state", "Action")):
            grid.addWidget(QLabel(text), 0, column)
        self.target_header = QLabel("Snapshot / sequence / policy")
        grid.addWidget(self.target_header, 0, 2)
        self.rows = {}
        for row, (key, name) in enumerate(controls, 1):
            label = QLabel(name)
            label.setProperty("inputName", name)
            grid.addWidget(label, row, 0)
            action = QComboBox()
            action.setAccessibleName(f"{name} action")
            for text, kind in self.ACTIONS:
                action.addItem(text, kind)
            saved = self._mapping(key)
            action.setCurrentIndex(max(0, action.findData(saved.get("kind", ""))))
            grid.addWidget(action, row, 1)
            target = QComboBox()
            target.setMinimumContentsLength(16)
            target.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
            target.setAccessibleName(f"{name} target")
            grid.addWidget(target, row, 2)
            self.rows[key] = (label, action, target)
            self._fill_targets(key, action.currentData(), target)
            action.currentIndexChanged.connect(
                lambda _index, control=key: self._action_changed(control)
            )
            target.currentIndexChanged.connect(
                lambda _index, control=key: self._save_mapping(control)
            )
        if not controls:
            grid.addWidget(QLabel("Select a connected controller to see its available inputs."), 1, 0, 1, 3)
        self._update_target_visibility()
        grid.setRowStretch(len(controls) + 2, 1)
        old = self.scroll.takeWidget()
        self.scroll.setWidget(body)
        if old is not None:
            old.deleteLater()

    def _mapping(self, key):
        profile = self.profiles.get(self.profile, {})
        mapping = profile.get(key, {})
        return mapping if isinstance(mapping, dict) else {}

    def _fill_targets(self, key, kind, target):
        if kind not in self.TARGET_ACTIONS:
            target.setEnabled(False)
            target.setVisible(False)
            return
        target.blockSignals(True)
        target.clear()
        target.addItem("Choose a file…", None)
        source = "policy" if kind in POLICY_COMMANDS else ("sequence" if kind == "sequence_once" else kind)
        for path in self.paths.get(source, []):
            target.addItem(str(path.relative_to(Path(self.folders[source].text()).expanduser())), str(path.resolve()))
        saved = self._mapping(key)
        path = (saved.get("path") if saved.get("kind") == kind
                else self._target_cache.get((key, kind)))
        index = target.findData(path)
        if path and index < 0:
            target.addItem(f"Missing: {Path(path).name}", path)
            index = target.count() - 1
        target.setCurrentIndex(max(0, index))
        target.setEnabled(True)
        target.setVisible(True)
        target.blockSignals(False)

    def _action_changed(self, key):
        _label, action, target = self.rows[key]
        previous = self._mapping(key)
        if previous.get("kind") in self.TARGET_ACTIONS and target.currentData() is not None:
            self._target_cache[(key, previous["kind"])] = target.currentData()
        self._fill_targets(key, action.currentData(), target)
        self._update_target_visibility()
        self._save_mapping(key)

    def _update_target_visibility(self):
        uses_target = any(
            action.currentData() in self.TARGET_ACTIONS
            for _label, action, _target in self.rows.values()
        )
        self.target_header.setVisible(uses_target)
        self.row_grid.setColumnStretch(2, 1 if uses_target else 0)

    def _save_mapping(self, key):
        if self.profile is None:
            return
        self._stop("Mapping updated")
        _label, action, target = self.rows[key]
        kind = action.currentData()
        path = target.currentData() if kind in self.TARGET_ACTIONS else None
        if path is not None:
            self._target_cache[(key, kind)] = path
        self.profiles[self.profile][key] = {"kind": kind, "path": path}
        self.settings.setValue("mappings", json.dumps(self.profiles))
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.status_label.setText("Mapping changed, but could not be saved")

    def _inputs_changed(self, pressed):
        pressed = set(pressed)
        previous, self.pressed = self.pressed, pressed
        for key, (label, _action, _target) in self.rows.items():
            active = key in pressed
            label.setStyleSheet("color: #34d399; font-weight: bold;" if active else "")
        for key in previous - pressed:
            self.playback.release(key)
            self.policy_runner.release(key)
        if self._baseline:
            self._baseline = False
            return
        edges = sorted(pressed - previous)
        # Torque off wins simultaneous presses; no later motion can re-enable it.
        off = next((key for key in edges if self._mapping(key).get("kind") == "torque_off"), None)
        if off is None and any(self._mapping(key).get("kind") == "torque_off" for key in pressed):
            return
        for key in ([off] if off is not None else edges):
            mapping = self._mapping(key)
            kind = mapping.get("kind")
            try:
                if kind == "torque_on":
                    self._stop()
                    self.playback.torque(True)
                elif kind == "torque_off":
                    self._stop("Leg motion stopped: torque off")
                    self.playback.torque(False)
                elif kind in ("snapshot", "sequence", "sequence_once") or kind in POLICY_COMMANDS:
                    self._stop()
                    path = mapping.get("path")
                    if not path:
                        raise ValueError("Choose a file for this input first")
                    if kind in POLICY_COMMANDS:
                        self.policy_runner.start(key, path, command_key=kind,
                                                 torque=self.torque.value())
                    elif kind == "snapshot":
                        self.playback.snapshot(path, self.speed.value(), self.torque.value())
                    else:
                        self.playback.start(
                            key, path, repeat=kind == "sequence",
                        )
            except (OSError, RuntimeError, ValueError, TypeError, KeyError) as error:
                self._stop(f"Controller action failed: {error}")

    def _stop(self, message=None):
        self._policy_armed = False
        self.policy_runner.stop(message or "Policy stopped")
        self._leg_armed = False
        self.leg_motion.stop(message or "Leg motion stopped")
        self.playback.stop(message)

    def _axes_changed(self, axes):
        self._axes = tuple(axes)

    def _save_policy_control(self):
        self._stop("Policy controls updated; center controls to arm")
        if self.profile is not None:
            self.profiles[self.profile]["policy_control"] = self.policy_panel.config()
            self.settings.setValue("mappings", json.dumps(self.profiles))
            self.settings.sync()
            if self.settings.status() != QSettings.Status.NoError:
                self.status_label.setText("Policy controls changed, but could not be saved")

    def _policy_tick(self):
        if self._closed or self.profile is None:
            return
        config = self.policy_panel.config()
        if not config["enabled"]:
            return
        try:
            reader = getattr(self.monitor, "read_state", None)
            axes, pressed = reader() if reader is not None else (self._axes, self.pressed)
            # read_state can synchronously report a disconnect and clear the profile.
            if self.profile is None:
                return
            if any(self._mapping(key).get("kind") == "torque_off" for key in pressed):
                self._stop("Policy stopped: torque off")
                return
            command = velocity_command(axes, pressed, config)
            if self.policy_runner.owner == "policy_control":
                self.policy_runner.update_command("policy_control", command)
                actual = self.policy_runner.command
                self.policy_panel.live.setText(
                    f"Command: X {actual[0]:.3f}, Y {actual[1]:.3f} m/s; turn {actual[2]:.3f} rad/s")
                return
            if not any(command):
                self._policy_armed = True
                return
            if not self._policy_armed:
                return
            self._stop()
            if not config["path"]:
                raise ValueError("Choose a policy for continuous control")
            self.policy_runner.start("policy_control", config["path"], command=command,
                                     torque=self.torque.value())
        except (OSError, RuntimeError, ValueError, TypeError, KeyError) as error:
            self._stop(f"Policy control stopped: {error}")

    def _read_leg_input(self):
        if self.profile is None:
            return (), set()
        reader = getattr(self.monitor, "read_state", None)
        axes, pressed = reader() if reader is not None else (self._axes, self.pressed)
        if self.profile is None or any(not np.isfinite(v) or abs(v) > 1.001 for v in axes):
            return (), set()
        direction = np.zeros(3)
        for key in self.rows:
            kind = self._mapping(key).get("kind")
            if kind not in LEG_DIRECTIONS:
                continue
            if key.startswith("axis:"):
                _, index, sign = key.split(":")
                if int(index) >= len(axes):
                    return (), set()
                value = axes[int(index)] * (1 if sign == "+" else -1)
                amount = max(0., (value-.15)/.85)
            else:
                amount = float(key in pressed)
            direction += np.asarray(LEG_DIRECTIONS[kind])*amount
        # Torque-off mappings take priority even if the stick stays deflected.
        if any(self._mapping(key).get("kind") == "torque_off" for key in pressed):
            self._leg_armed = False
            return (), set()
        direction /= max(1., np.linalg.norm(direction))
        return tuple(direction), set()

    def _leg_tick(self):
        if self._closed or self.profile is None or self.leg_motion.active:
            return
        if not any(self._mapping(key).get("kind") in LEG_DIRECTIONS for key in self.rows):
            return
        direction, _ = self._read_leg_input()
        if not direction:
            self._leg_armed = False
            return
        if not any(direction):
            # Do not arm while a torque-off control remains held.
            self._leg_armed = not any(
                self._mapping(key).get("kind") == "torque_off" for key in self.pressed
            )
            return
        if not self._leg_armed:
            return
        self._stop()
        try:
            model = AllLegModel(self.playback.limits.bounds)
            seed = {m.servo: 0. for m in model.mappings}
            self.leg_motion.start(model, seed, hardware=True, require_button=False,
                                  servo_speed=self.speed.value(), torque=self.torque.value())
            # The regular mapping loop already observed the centered input.
            self.leg_motion.neutral = True
        except (OSError, RuntimeError, ValueError) as error:
            self.status_label.setText(f"Could not start leg motion: {error}")

    def hideEvent(self, event):
        self._policy_armed = False
        self.policy_timer.stop()
        self.policy_runner.stop("Policy stopped: Controller tab hidden")
        self.leg_timer.stop()
        self._leg_armed = False
        self.leg_motion.stop("Leg motion stopped: Controller tab hidden")
        super().hideEvent(event)

    def shutdown(self):
        if not self._closed:
            self._closed = True
            self.policy_timer.stop()
            self.leg_timer.stop()
            self.leg_motion.stop()
            self.policy_runner.stop()
            self.monitor.close()
            self.playback.close()

    def closeEvent(self, event):
        self.shutdown()
        super().closeEvent(event)


def create_tab(ros_manager=None):
    """Build the native Controller tab with the shared ROS manager."""
    return ControllerTab(ros_manager=ros_manager)
