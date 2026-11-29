"""Native interactive physics, shared animation playback and walking experiments."""

import json
import sys
import uuid
from pathlib import Path

from documents.timeline_storage import load_timeline
from PySide6.QtCore import QProcess, QProcessEnvironment, Qt, QTimer, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
from simulation.live_policy import LivePolicyEvaluation
from simulation.model import BOUNDS, ROOT, bounds_profile
from simulation.policy_runner import PolicyRunner
from simulation.policy_sweep import PolicySweep
from simulation.resources import available_cpus, worker_count
from simulation.runtime import SimulationManager, attach_simulation
from simulation.train import PROGRESS_PREFIX
from simulation.training import (
    MOTION_GROUPS,
    SPEED_LEVELS,
    training_checkpoint_path,
    training_commands,
)

from tabs.controller.playback import ControllerPlayback


class SimulationPreview(QLabel):
    """Mouse camera gestures for the embedded render, independent of physics."""

    orbit_requested = Signal(float, float)
    zoom_requested = Signal(float)

    def __init__(self, text, parent=None):
        super().__init__(text, parent)
        self.drag = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setToolTip("Drag with the left mouse button to orbit; scroll to zoom.")
        self.setAccessibleName("Simulation preview: drag to orbit, scroll to zoom")

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.drag = event.position()
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
            event.accept()
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.drag is not None and event.buttons() & Qt.MouseButton.LeftButton:
            delta = event.position() - self.drag
            self.drag = event.position()
            self.orbit_requested.emit(-delta.x() / 2, -delta.y() / 2)
            event.accept()
        else:
            super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.drag = None
            self.setCursor(Qt.CursorShape.OpenHandCursor)
            event.accept()
        else:
            super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        delta = event.pixelDelta().y() or event.angleDelta().y()
        if delta:
            self.zoom_requested.emit(0.9 ** (delta / 120))
        event.accept()


class MuJoCoTab(QWidget):
    def __init__(self, ros_manager=None, parent=None):
        super().__init__(parent)
        self.manager = attach_simulation(ros_manager) if ros_manager is not None else SimulationManager(self)
        self.playback = ControllerPlayback(self.manager, ROOT / "snapshots", self, clock=self.manager.clock)
        self.policy = PolicyRunner(self.manager, self)
        self.sweep = PolicySweep(self.manager, self)
        self.sweep.progress.connect(self.show_direction_rows)
        self.sweep.status.connect(lambda text: self.status.setText(text))
        self.training = None
        self.training_buffer = b""
        self.training_completed = 0
        self.training_total = 0
        self.live_policy_evaluation = None
        self.live_policy_path = None
        self.live_policy_stamp = None
        self.live_policy_steps = 0
        self.live_last_score = None
        self.live_best_score = None
        self.live_reported_episodes = -1
        self.stop_file = None
        self.renderer = None
        self.render_model = None
        self.release_on_end = False
        self.elevation = -25.
        self.camera_timer = QTimer(self)
        self.camera_timer.setSingleShot(True)
        self.camera_timer.setInterval(33)
        self.camera_timer.timeout.connect(self.render_view)
        outer = QVBoxLayout(self)
        title = QLabel("Simulation · MuJoCo")
        title.setObjectName("title")
        title.setToolTip("Native physics with gravity, contacts and calibrated AX-style motors. "
                         "Controller → MuJoCo simulation reuses gamepad mappings. The viewer is "
                         "optional; training always runs headless.")
        self.title = title
        outer.addWidget(title)
        controls = QHBoxLayout()
        for text, action in (("Start", self.start), ("Pause / resume", self.pause),
                             ("Reset / drop", self.reset), ("Stop", self.manager.stop)):
            self.button(controls, text, action)
        controls.addWidget(QLabel("Drop height"))
        self.height = QDoubleSpinBox()
        self.height.setRange(.2, 2)
        self.height.setValue(.3)
        self.height.setSuffix(" m")
        controls.addWidget(self.height)
        outer.addLayout(controls)
        self.training_progress = QProgressBar()
        self.training_progress.setAccessibleName("Training progress")
        self.training_progress.setMinimumHeight(24)
        self.training_progress.setTextVisible(True)
        self.training_progress.setToolTip("Completed training steps; this does not measure walking quality.")
        self.training_progress.hide()
        outer.addWidget(self.training_progress)
        self.live_policy_preview = QCheckBox("Preview each saved policy in the simulator")
        self.live_policy_preview.setToolTip(
            "Runs a separate MuJoCo evaluation of each exported checkpoint. "
            "It only reads policy files and never pauses or changes training.")
        outer.addWidget(self.live_policy_preview)
        self.live_policy_score = QProgressBar()
        self.live_policy_score.setAccessibleName("Policy fall-free evaluation percentage")
        self.live_policy_score.setRange(0, 100)
        self.live_policy_score.setValue(0)
        self.live_policy_score.setFormat("Fall-free episodes: --")
        self.live_policy_score.setToolTip(
            "Percentage of evaluation episodes completed without a fall. "
            "This is a simulation metric, not a hardware safety guarantee.")
        outer.addWidget(self.live_policy_score)
        self.live_progress_score = QProgressBar()
        self.live_progress_score.setAccessibleName("Policy directional progress percentage")
        self.live_progress_score.setRange(0, 100)
        self.live_progress_score.setValue(0)
        self.live_progress_score.setFormat("Directional progress: --")
        self.live_progress_score.setToolTip(
            "Net displacement along each commanded direction divided by the distance a "
            "perfect policy would cover. 100% means it kept traveling where requested, "
            "not merely matching speed in place.")
        outer.addWidget(self.live_progress_score)
        self.live_policy_status = QLabel("Live policy preview is off.")
        self.live_policy_status.setWordWrap(True)
        self.live_policy_status.setToolTip(
            "Tracking is instantaneous body velocity; progress is net travel in the "
            "commanded direction. Both are measured in simulation only.")
        outer.addWidget(self.live_policy_status)
        self.live_policy_preview.toggled.connect(self.set_live_policy_preview)
        self.live_policy_poll_timer = QTimer(self)
        self.live_policy_poll_timer.setInterval(1000)
        self.live_policy_poll_timer.timeout.connect(self.poll_live_policy)
        self.live_policy_step_timer = QTimer(self)
        self.live_policy_step_timer.setInterval(50)
        self.live_policy_step_timer.timeout.connect(self.step_live_policy)
        tabs = self.tabs = QTabWidget()
        content = QHBoxLayout()
        content.addWidget(tabs, 1)
        preview = QVBoxLayout()
        self.render_enabled = QCheckBox("Render preview (up to 30 fps)")
        self.render_enabled.setChecked(True)
        preview.addWidget(self.render_enabled)
        self.preview = SimulationPreview("Start MuJoCo to render the robot")
        self.preview.setMinimumSize(320, 240)
        self.preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        preview.addWidget(self.preview, 1)
        self.camera_form = QFormLayout()
        self.azimuth = QDoubleSpinBox()
        self.azimuth.setRange(0, 360)
        self.azimuth.setValue(135)
        self.camera_form.addRow("Orbit (degrees)", self.azimuth)
        self.zoom = QDoubleSpinBox()
        self.zoom.setRange(.2, 2)
        self.zoom.setValue(.6)
        self.zoom.setDecimals(3)
        self.zoom.setSingleStep(.05)
        self.camera_form.addRow("Camera distance (m)", self.zoom)
        self.preview.orbit_requested.connect(self.orbit_view)
        self.preview.zoom_requested.connect(
            lambda factor: self.zoom.setValue(self.zoom.value() * factor))
        self.azimuth.valueChanged.connect(self.request_render)
        self.zoom.valueChanged.connect(self.request_render)
        self.render_enabled.toggled.connect(self._render_toggled)
        preview.addLayout(self.camera_form)
        content.addLayout(preview, 1)
        self._render_toggled(self.render_enabled.isChecked())
        outer.addLayout(content, 1)
        motion = QWidget()
        motion_layout = QVBoxLayout(motion)
        self.animation_filter = QLineEdit()
        self.animation_filter.setPlaceholderText("Filter snapshots and sequences…")
        self.animation_filter.setToolTip("Filter saved snapshot and sequence filenames.")
        self.animation_filter.textChanged.connect(self.filter_animations)
        motion_layout.addWidget(self.animation_filter)
        self.animation_lists = {}
        lists = QHBoxLayout()
        for kind, title in (("snapshots", "Snapshots"), ("sequences", "Sequences")):
            group = QGroupBox(title)
            group_layout = QVBoxLayout(group)
            widget = QListWidget()
            widget.setAccessibleName(title)
            widget.setToolTip("Click an animation to play it from the robot's current pose. "
                              "Gravity and contacts are always active; sequences use their saved "
                              "transitions, waits, loop and end-torque settings.")
            widget.setMinimumHeight(200)
            widget.itemClicked.connect(lambda item, k=kind: self.perform(
                lambda: self.play_animation(k, item.data(Qt.ItemDataRole.UserRole))))
            group_layout.addWidget(widget)
            self.animation_lists[kind] = widget
            lists.addWidget(group)
        motion_layout.addLayout(lists, 1)
        self.active_animation = QLabel("")
        self.active_animation.setToolTip("Currently playing snapshot or sequence.")
        self.active_animation.setWordWrap(True)
        motion_layout.addWidget(self.active_animation)
        settings = self.animation_settings = QFormLayout()
        self.snapshot_speed = QSpinBox()
        self.snapshot_speed.setRange(1, 1023)
        self.snapshot_speed.setValue(512)
        self.snapshot_torque = QSpinBox()
        self.snapshot_torque.setRange(0, 1023)
        self.snapshot_torque.setValue(1023)
        self.snapshot_torque.setToolTip(
            "AX-18A torque limit at 12 V: 0 = no motor effort; "
            "512 ≈ 0.90 N·m; 1023 = 1.80 N·m stall ceiling. "
            "Available motoring torque falls with speed.")
        for title, widget in (("Snapshot speed", self.snapshot_speed), ("Torque", self.snapshot_torque)):
            widget.setAccessibleName(title)
            settings.addRow(title, widget)
        motion_layout.addLayout(settings)
        for kind, widget in self.animation_lists.items():
            widget.currentItemChanged.connect(
                lambda item, _previous, selected_kind=kind:
                self._animation_selection_changed(selected_kind, item)
            )
        motion_row = QHBoxLayout()
        self.button(motion_row, "Refresh files", self.refresh_animations)
        self.button(motion_row, "Stop motion", self.stop_motion)
        self.button(motion_row, "Release torque", self.manager.release_all_torque)
        motion_layout.addLayout(motion_row)
        self.repeat = QCheckBox("Repeat sequences")
        self.repeat.setToolTip("Also loop sequences whose saved loop setting is off.")
        motion_layout.addWidget(self.repeat)
        self._update_animation_settings()
        tabs.addTab(motion, "Animations")
        self.refresh_animations()

        learning = QWidget()
        learning_form = self.learning_form = QFormLayout(learning)
        self.bounds = self.path_field(learning_form, "Training bounds profile", BOUNDS, "JSON (*.json)")
        self.policy_path = self.path_field(learning_form, "Policy export / playback", ROOT / "policies/walk-v3.json", "JSON (*.json)")
        self.policy_path.setToolTip(
            "One shared, command-conditioned exported policy is trained across the selected "
            "motions, speed bands, standstill and command transitions. Training uses the selected "
            "bounds, bundled URDF and nominal pose in a separate free-body environment. Exports "
            "can be assigned to continuous or directional Controller bindings; completing "
            "training does not certify a stable gait.")
        motion_options = QGroupBox("Motion families")
        motion_layout = QHBoxLayout(motion_options)
        motion_labels = {
            "forward_backward": "Forward / backward",
            "side_to_side": "Side to side",
            "turning": "Turn left / right",
        }
        self.training_motions = {}
        for motion in MOTION_GROUPS:
            checkbox = QCheckBox(motion_labels[motion])
            checkbox.setChecked(True)
            self.training_motions[motion] = checkbox
            motion_layout.addWidget(checkbox)
        learning_form.addRow(motion_options)
        speed_options = QGroupBox("Training speed bands")
        speed_options.setToolTip(
            "One exported policy is trained across the selected motions. Each speed field's "
            "absolute value is that axis's maximum; both directions and all selected bands are "
            "sampled, including diagonals and simultaneous turning. Run policy in simulation "
            "uses the three fields as one signed command; zero the unused axes for a one-axis test.")
        speed_layout = QHBoxLayout(speed_options)
        speed_labels = {"slow": "Slow (0–1/3)", "medium": "Medium (1/3–2/3)", "fast": "Fast (2/3–full)"}
        self.training_speed_levels = {}
        for speed in SPEED_LEVELS:
            checkbox = QCheckBox(speed_labels[speed])
            checkbox.setChecked(True)
            self.training_speed_levels[speed] = checkbox
            speed_layout.addWidget(checkbox)
        learning_form.addRow(speed_options)
        self.training_speed_group = speed_options
        self.continuous_training = QCheckBox("Continuous training (until stopped)")
        self.continuous_training.setChecked(True)
        learning_form.addRow(self.continuous_training)
        self.training_workers = QSpinBox()
        self.training_workers.setRange(0, max(1, available_cpus() - 1))
        self.training_workers.setSpecialValueText(f"Automatic ({worker_count()})")
        learning_form.addRow("CPU rollout workers", self.training_workers)
        self.training_device = QComboBox()
        self.training_device.addItems(["auto", "cpu", "cuda"])
        self.training_device.setToolTip(
            "Auto probes CUDA and reports CPU fallback. CPU can be faster for this small network.")
        learning_form.addRow("Policy device", self.training_device)
        self.training_steps = QSpinBox()
        self.training_steps.setRange(512, 100_000_000)
        self.training_steps.setValue(1_000_000)
        self.training_steps.setToolTip(
            "When continuing a run, this is the number of additional steps to train.")
        learning_form.addRow("PPO steps this run", self.training_steps)
        self.training_details = QLabel("")
        self.training_details.setToolTip(
            "Live device, workers, throughput, best selection score and evaluation return.")
        self.training_details.setWordWrap(True)
        learning_form.addRow(self.training_details)
        self.command = []
        self.command_by_motion = {}
        for label, low, high, value in (("Forward / backward speed (m/s)", -.1, .2, .1),
                                        ("Side-to-side speed (m/s)", -.05, .05, .05),
                                        ("Turn speed (rad/s)", -.4, .4, .4)):
            field = QDoubleSpinBox()
            field.setRange(low, high)
            field.setValue(value)
            field.setSingleStep(.01)
            field.setToolTip(
                "Training uses the absolute value as the maximum speed and samples both "
                "directions throughout the selected speed bands. Policy simulation uses the signed value.")
            self.command.append(field)
            learning_form.addRow(label, field)
        self.command_by_motion = dict(zip(MOTION_GROUPS, self.command))
        for checkbox in self.training_motions.values():
            checkbox.toggled.connect(self._update_training_visibility)
        self.continuous_training.toggled.connect(self._update_training_visibility)
        self._update_training_visibility()
        self.resume_training = QCheckBox("Continue previous training")
        self.resume_training.setChecked(True)
        self.resume_training.setToolTip(
            "Use the saved PPO checkpoint beside the policy export, if available. "
            "For older JSON-only policies, start from the actor weights with a fresh optimizer.")
        learning_form.addRow(self.resume_training)
        training_row = QHBoxLayout()
        self.button(training_row, "Train PPO", self.train)
        self.button(training_row, "Stop training + export", self.stop_training)
        learning_form.addRow(training_row)
        self.direction_table = QTableWidget(0, 11)
        self.direction_table.setHorizontalHeaderLabels([
            "Command (vx, vy, yaw)", "Track %", "Progress %", "Net / drift m",
            "Speed m/s", "Target m/s", "Gait %", "Slip m/s", "Cadence Hz",
            "Body osc", "Fall-free %"])
        self.direction_table.setAccessibleName("Per-direction policy results")
        self.direction_table.setToolTip(
            "Progress % is net travel along the commanded direction versus expected "
            "distance; Net / drift m is signed progress for moving commands and total "
            "drift for standstill. Gait % is diagonal support coherence, Slip m/s is "
            "grounded-foot sliding, Cadence Hz is the commanded gait frequency and "
            "Body osc combines vertical and roll/pitch oscillation. Enabled while "
            "training runs.")
        self.direction_table.horizontalHeader().setStretchLastSection(True)
        self.direction_table.setMaximumHeight(150)
        self.direction_table.setEnabled(False)
        learning_form.addRow(self.direction_table)
        training_row = QHBoxLayout()
        self.button(training_row, "Run policy in simulation", self.run_policy)
        self.button(training_row, "Test all directions", self.run_all_directions)
        self.button(training_row, "Stop policy", self.stop_policy)
        learning_form.addRow(training_row)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(150)
        learning_form.addRow(self.log)
        tabs.addTab(learning, "Walking / RL")
        for index in range(tabs.count()):
            page, label = tabs.widget(index), tabs.tabText(index)
            tabs.removeTab(index)
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setWidget(page)
            tabs.insertTab(index, scroll, label)
        tabs.setCurrentIndex(0)
        self.metrics = QLabel("Simulation stopped")
        self.metrics.setWordWrap(True)
        outer.addWidget(self.metrics)
        self.status = QLabel("Ready. MuJoCo starts without ROS or connected USB devices.")
        self.status.setWordWrap(True)
        outer.addWidget(self.status)
        self.manager.updated.connect(self.update_metrics)
        self.manager.status_changed.connect(lambda _topic, text: self.status.setText(text))
        self.manager.lifecycle_changed.connect(self.state_changed)
        self.playback.status_changed.connect(self.playback_status)
        self.policy.status_changed.connect(self.status.setText)
        QApplication.instance().aboutToQuit.connect(self.shutdown)

    def path_field(self, form, label, value, pattern):
        row = QHBoxLayout()
        field = QLineEdit(str(value))
        field.setAccessibleName(label)
        row.addWidget(field)

        def browse():
            path, _ = QFileDialog.getOpenFileName(self, label, field.text() or str(ROOT), pattern)
            if path:
                field.setText(path)

        self.button(row, "Browse…", browse)
        form.addRow(label, row)
        return field

    def button(self, row, label, action):
        button = QPushButton(label)
        button.clicked.connect(lambda _checked=False: self.perform(action))
        row.addWidget(button)
        return button

    def perform(self, action):
        try:
            action()
        except (OSError, ImportError, RuntimeError, ValueError, KeyError, TypeError) as error:
            self.status.setText(str(error))

    def start(self):
        if self.manager.engine is None:
            self.manager.start(height=self.height.value())
        self.status.setText("Physics running; motors start torque-free. Click an animation to move.")

    def pause(self):
        self.manager.require_engine()
        self.manager.paused = not self.manager.paused
        self.status.setText("Paused" if self.manager.paused else "Running")

    def reset(self):
        self.release_on_end = False
        if self.manager.engine is None:
            self.start()
        else:
            self.manager.reset(drop_height=self.height.value())
        self.status.setText("Robot dropped from reset height with all motor torques disabled.")

    def stop_motion(self):
        self.release_on_end = False
        self.playback.stop("Motion stopped; existing servo targets remain active")
        self.policy.stop()
        self.sweep.stop()

    def refresh_animations(self):
        for kind, widget in self.animation_lists.items():
            widget.clear()
            directory = ROOT / kind
            for path in sorted(directory.rglob("*.json"), key=lambda p: p.as_posix().casefold()):
                item = QListWidgetItem(path.relative_to(directory).as_posix())
                item.setData(Qt.ItemDataRole.UserRole, str(path.resolve()))
                item.setToolTip(str(path.resolve()))
                widget.addItem(item)
        self.filter_animations(self.animation_filter.text())

    def _animation_selection_changed(self, kind, item):
        if item is not None:
            other_kind = "sequences" if kind == "snapshots" else "snapshots"
            other = self.animation_lists[other_kind]
            other.blockSignals(True)
            other.setCurrentItem(None)
            other.blockSignals(False)
        self._update_animation_settings()

    def _update_animation_settings(self):
        selected_kind = next(
            (kind for kind, widget in self.animation_lists.items()
             if widget.currentItem() is not None),
            None,
        )
        snapshot_selected = selected_kind == "snapshots"
        self.animation_settings.setRowVisible(self.snapshot_speed, snapshot_selected)
        self.animation_settings.setRowVisible(self.snapshot_torque, snapshot_selected)
        self.repeat.setVisible(selected_kind == "sequences")

    def _render_toggled(self, enabled):
        self.preview.setVisible(enabled)
        self.camera_form.setRowVisible(self.azimuth, enabled)
        self.camera_form.setRowVisible(self.zoom, enabled)
        self.request_render()

    def _update_training_visibility(self, *_args):
        continuous = self.continuous_training.isChecked()
        self.learning_form.setRowVisible(self.training_steps, not continuous)
        self.training_steps.setEnabled(not continuous)
        for motion, checkbox in self.training_motions.items():
            self.learning_form.setRowVisible(
                self.command_by_motion[motion], checkbox.isChecked(),
            )
        self.learning_form.setRowVisible(
            self.training_speed_group,
            any(checkbox.isChecked() for checkbox in self.training_motions.values()),
        )

    def filter_animations(self, text):
        for widget in self.animation_lists.values():
            for index in range(widget.count()):
                item = widget.item(index)
                item.setHidden(text.casefold() not in item.text().casefold())

    def play_animation(self, kind, path):
        self.stop_motion()
        self.start()
        if kind == "snapshots":
            self.playback.snapshot(path, self.snapshot_speed.value(), self.snapshot_torque.value())
        else:
            document = load_timeline(path, ROOT / "snapshots", bounds=self.playback.bounds)
            self.playback.start("simulation", path,
                                repeat=self.repeat.isChecked() or document.get("loop", False))
            self.release_on_end = document.get("on_end", "on") == "off"
        self.active_animation.setText(f"Playing {kind[:-1]}: {Path(path).name}")

    def playback_status(self, message):
        if message == "Sequence finished" and self.release_on_end:
            self.release_on_end = False
            self.manager.release_all_torque()
        self.status.setText(message)

    def run_policy(self):
        self.stop_motion()
        self.sweep.stop()
        self.policy.start("simulation", self.policy_path.text(),
                          command=[field.value() for field in self.command], torque=1023)

    def run_all_directions(self):
        self.stop_motion()
        self.policy.stop()
        self.live_policy_preview.setChecked(False)
        try:
            self.sweep.start("simulation-sweep", self.policy_path.text())
        except (OSError, ValueError) as error:
            self.status.setText(f"Direction sweep could not start: {error}")

    def stop_policy(self):
        self.policy.stop()
        self.sweep.stop()

    def update_direction_table_state(self):
        self.direction_table.setEnabled(self.training is not None)

    def show_direction_rows(self, rows):
        table = self.direction_table
        table.setRowCount(len(rows))
        for index, row in enumerate(rows):
            command = row["command"]
            progress = row.get("progress_percent")
            if progress is None:
                progress = row.get("yaw_progress_percent")
            moving = progress is not None
            distance = row["net_progress"] if moving else row["standstill_drift"]
            distance_text = f"{distance:+.3f}" if moving else f"{distance:.3f}"
            gait = row.get("gait_percent")
            slip = row.get("foot_slip")
            cadence = row.get("cadence_hz")
            oscillation = row.get("body_oscillation")
            values = (f"{command[0]:+.3f}, {command[1]:+.3f}, {command[2]:+.3f}",
                      f"{row['tracking_percent']}%",
                      "—" if progress is None else f"{progress}%", distance_text,
                      f"{row['mean_speed']:.3f}", f"{row['target_speed']:.3f}",
                      "—" if gait is None else f"{gait}%",
                      "—" if slip is None else f"{slip:.3f}",
                      "—" if cadence is None else f"{cadence:.2f}",
                      "—" if oscillation is None else f"{oscillation:.2f}",
                      f"{row['fall_free_percent']}%")
            for column, text in enumerate(values):
                table.setItem(index, column, QTableWidgetItem(text))

    def state_changed(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
            self.render_model = None
        if self.manager.engine is None:
            self.sweep.stop()
            self.metrics.setText("Simulation stopped")
            if self.live_policy_evaluation is None:
                self.preview.setText("Simulation stopped")

    def update_metrics(self, data):
        self.metrics.setText(f"Time {data['time']:.2f} s · Height {data['height']:.3f} m · "
                             f"Tilt {data['tilt']*57.2958:.1f}° · "
                             f"Max target error {data['tracking_error']:.3f} rad · "
                             f"Saturated motors {data['saturated']} · Contacts {data['contacts']}")
        self.render_view()

    def orbit_view(self, horizontal, vertical):
        self.elevation = max(-85., min(85., self.elevation + vertical))
        self.azimuth.setValue((self.azimuth.value() + horizontal) % 360)
        self.request_render()

    def request_render(self, *_args):
        # Coalesce gestures and repaint paused experiments without advancing physics.
        if not self.camera_timer.isActive():
            self.camera_timer.start()

    def render_view(self):
        evaluation = self.live_policy_evaluation
        engine = (evaluation.env.sim if evaluation is not None
                  and self.live_policy_preview.isChecked() else self.manager.engine)
        if self.render_enabled.isChecked() and self.isVisible() and engine is not None:
            try:
                import mujoco
                if self.render_model is not engine.model:
                    if self.renderer is not None:
                        self.renderer.close()
                    self.renderer = None
                    self.render_model = engine.model
                if self.renderer is None:
                    self.renderer = mujoco.Renderer(engine.model, height=420, width=560)
                camera = mujoco.MjvCamera()
                camera.lookat[:] = engine.data.body("base").xpos
                camera.distance = self.zoom.value()
                camera.azimuth = self.azimuth.value()
                camera.elevation = self.elevation
                options = mujoco.MjvOption()
                options.geomgroup[1] = 0
                self.renderer.update_scene(engine.data, camera=camera, scene_option=options)
                frame = self.renderer.render()
                image = QImage(frame.data, 560, 420, 560*3, QImage.Format.Format_RGB888).copy()
                self.preview.setPixmap(QPixmap.fromImage(image).scaled(
                    self.preview.size(), Qt.AspectRatioMode.KeepAspectRatio,
                    Qt.TransformationMode.SmoothTransformation))
            except (RuntimeError, ValueError, ImportError) as error:
                self.render_enabled.setChecked(False)
                self.status.setText(f"Rendering disabled: {error}. Headless physics remains available.")

    def set_live_policy_preview(self, enabled):
        if enabled:
            self.sweep.stop()
            self.live_policy_stamp = None
            self.live_policy_path = None
            self.live_policy_poll_timer.start()
            self.poll_live_policy()
            return
        self.live_policy_poll_timer.stop()
        self.live_policy_step_timer.stop()
        if self.live_policy_evaluation is not None:
            self.live_policy_evaluation.close()
            self.live_policy_evaluation = None
        self.live_policy_stamp = None
        self.live_policy_path = None
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
            self.render_model = None
        self.live_policy_score.setValue(0)
        self.live_policy_score.setFormat("Fall-free episodes: --")
        self.live_progress_score.setValue(0)
        self.live_progress_score.setFormat("Directional progress: --")
        self.live_policy_status.setText("Live policy preview is off.")
        self.render_view()

    def poll_live_policy(self):
        if not self.live_policy_preview.isChecked():
            return
        path = Path(self.policy_path.text()).resolve()
        stamp = None
        if not path.is_file():
            self.live_policy_status.setText(f"Waiting for exported policy: {path.name}")
            return
        try:
            stat = path.stat()
            stamp = (stat.st_mtime_ns, stat.st_size)
            if path == self.live_policy_path and stamp == self.live_policy_stamp:
                return
            if self.live_policy_path is not None and path != self.live_policy_path:
                self.live_last_score = self.live_best_score = None
            evaluation = LivePolicyEvaluation.from_policy(path, bounds_profile(self.bounds.text()))
        except (OSError, ValueError, RuntimeError, ImportError, KeyError, TypeError) as error:
            self.live_policy_status.setText(f"Policy preview could not load: {error}")
            if stamp is not None and path == self.live_policy_path:
                self.live_policy_stamp = stamp
            return
        if self.live_policy_evaluation is not None:
            self.live_policy_evaluation.close()
        self.live_policy_path, self.live_policy_stamp = path, stamp
        self.live_policy_evaluation = evaluation
        self.live_policy_steps = evaluation.policy.document.get("training_steps", 0)
        self.live_reported_episodes = -1
        self.live_policy_score.setValue(0)
        self.live_policy_score.setFormat("Fall-free episodes: --")
        self.live_progress_score.setValue(0)
        self.live_progress_score.setFormat("Directional progress: --")
        self.live_policy_status.setText(
            f"Checkpoint {self.live_policy_steps:,} steps · evaluating "
            f"0 / {evaluation.total_episodes} episodes")
        self.live_policy_step_timer.start()
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
            self.render_model = None
        self.render_view()

    def step_live_policy(self):
        evaluation = self.live_policy_evaluation
        if evaluation is None or not self.live_policy_preview.isChecked():
            return
        try:
            result = evaluation.advance()
        except (ValueError, RuntimeError, KeyError, TypeError) as error:
            self.live_policy_step_timer.stop()
            self.live_policy_status.setText(f"Policy preview failed: {error}")
            return
        if result is not None:
            score = result["mean_return"]
            previous = self.live_last_score
            self.live_last_score = score
            self.live_best_score = score if self.live_best_score is None else max(
                self.live_best_score, score)
            trend = "baseline" if previous is None else f"{score - previous:+.1f} vs previous"
            self.live_policy_score.setValue(result["fall_free_percent"])
            self.live_policy_score.setFormat(
                f"Fall-free episodes: {result['fall_free_percent']}%")
            tracking = result["tracking_percent"]
            progress = result.get("progress_percent")
            if progress is None:
                self.live_progress_score.setValue(0)
                self.live_progress_score.setFormat("Directional progress: —")
                progress_text = "no moving command"
            else:
                self.live_progress_score.setValue(progress)
                self.live_progress_score.setFormat(f"Directional progress: {progress}%")
                progress_text = (f"{progress}% directional progress "
                                 f"({result.get('net_progress', 0.):+.2f} m of "
                                 f"{result.get('expected_progress', 0.):.2f} m expected)")
            gait = result.get("gait_percent")
            gait_text = ("" if gait is None else
                         f" · gait {gait}% · foot slip {result.get('foot_slip') or 0.:.3f} m/s"
                         f" · cadence {result.get('cadence_hz') or 0.:.2f} Hz"
                         f" · body oscillation {result.get('body_oscillation') or 0.:.2f}")
            self.live_policy_status.setText(
                f"Checkpoint {self.live_policy_steps:,} steps · mean return {score:.1f} "
                f"({trend}; best {self.live_best_score:.1f}) · "
                f"{result['fall_free_percent']}% fall-free · tracking {tracking}% · "
                f"{progress_text}{gait_text} · "
                f"{result['mean_speed']:.2f} m/s vs {result['target_speed']:.2f} m/s commanded "
                f"across {result['episodes']} episodes")
            self.show_direction_rows(result.get("per_command", []))
        elif evaluation.completed_episodes != self.live_reported_episodes:
            self.live_reported_episodes = evaluation.completed_episodes
            partial_tracking = round(evaluation.partial_tracking)
            partial_progress = evaluation.partial_progress
            if partial_progress is None:
                self.live_progress_score.setValue(0)
                self.live_progress_score.setFormat("Directional progress: — (partial)")
                progress_text = "no moving command"
            else:
                self.live_progress_score.setValue(partial_progress)
                self.live_progress_score.setFormat(
                    f"Directional progress: {partial_progress}% (partial)")
                progress_text = f"directional progress {partial_progress}%"
            suffix = (f" · last score {self.live_last_score:.1f}"
                      if self.live_last_score is not None else "")
            self.live_policy_status.setText(
                f"Checkpoint {self.live_policy_steps:,} steps · evaluating "
                f"{evaluation.completed_episodes} / {evaluation.total_episodes} episodes"
                f" · partial mean return {evaluation.partial_return:.1f}"
                f" · tracking {partial_tracking}% · {progress_text}"
                f" · {evaluation.partial_speed:.2f} m/s{suffix}")
            self.show_direction_rows(evaluation.per_command_rows())
        self.render_view()

    def train(self):
        if self.training is not None:
            raise ValueError("Training is already running")
        motions = [name for name, checkbox in self.training_motions.items() if checkbox.isChecked()]
        speed_levels = [name for name, checkbox in self.training_speed_levels.items()
                        if checkbox.isChecked()]
        if not motions:
            raise ValueError("Select at least one motion family")
        if not speed_levels:
            raise ValueError("Select at least one training speed")
        training_speeds = [abs(field.value()) for field in self.command]
        training_commands(motions, speed_levels,
                          forward_speed=training_speeds[0], side_speed=training_speeds[1],
                          turn_speed=training_speeds[2])
        # Resolve/validate before starting; never send training commands to a robot.
        bounds_profile(self.bounds.text())
        output = Path(self.policy_path.text()).resolve()
        checkpoint = training_checkpoint_path(output)
        if self.resume_training.isChecked() and not checkpoint.is_file() and not output.is_file():
            raise ValueError("No previous PPO checkpoint or policy JSON exists at the selected output path")
        output.parent.mkdir(parents=True, exist_ok=True)
        self.stop_file = output.parent / f".stop-{uuid.uuid4().hex}"
        self.training_buffer = b""
        self.training_completed = 0
        rollout_size = 512 * worker_count(self.training_workers.value())
        self.training_total = (None if self.continuous_training.isChecked() else
                               ((self.training_steps.value()+rollout_size-1)//rollout_size)*rollout_size)
        self.training_progress.setRange(0, self.training_total or 1)
        self.training_progress.setValue(0)
        self.training_progress.setFormat("Starting training…")
        self.training_progress.show()
        process = self.training = QProcess(self)
        self.show_direction_rows([])
        self.update_direction_table_state()
        environment = QProcessEnvironment.systemEnvironment()
        environment.insert("PYTHONPATH", str(ROOT / "desktop"))
        environment.insert("PYTHONUNBUFFERED", "1")
        process.setProcessEnvironment(environment)
        process.setWorkingDirectory(str(ROOT))
        process.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: self.training_output(bytes(process.readAllStandardOutput())))
        process.finished.connect(self.training_finished)
        process.errorOccurred.connect(self.training_error)
        arguments = [
            "-m", "simulation.train", "--workers", str(self.training_workers.value()),
            "--device", self.training_device.currentText(),
            "--bounds", str(Path(self.bounds.text()).resolve()),
            "--output", str(output), "--stop-file", str(self.stop_file),
            "--motions", *motions, "--speed-levels", *speed_levels,
            "--forward-speed", str(training_speeds[0]),
            "--side-speed", str(training_speeds[1]),
            "--turn-speed", str(training_speeds[2]),
        ]
        if not self.continuous_training.isChecked():
            arguments.extend(["--steps", str(self.training_steps.value())])
        if self.resume_training.isChecked():
            arguments.append("--resume")
        process.start(sys.executable, arguments)
        self.status.setText(
            "Resuming simulation training; selecting resources…" if self.resume_training.isChecked()
            else "Starting simulation training; selecting resources…"
        )

    def stop_training(self):
        if self.training is not None:
            self.stop_file.touch()
            self.show_training_progress("Stopping / exporting")
            self.status.setText("Finishing training step and exporting policy…")

    def show_training_progress(self, phase):
        if self.training_total is None:
            self.training_progress.setFormat(f"{phase} — {self.training_completed:,} steps · continuous")
        else:
            self.training_progress.setFormat(
                f"{phase} — %p% · {self.training_completed:,} / {self.training_total:,} steps")

    def training_output(self, data, *, final=False):
        # QProcess can split a progress record (or UTF-8 character) across reads.
        self.training_buffer += data
        lines = self.training_buffer.split(b"\n")
        self.training_buffer = lines.pop()
        if final and self.training_buffer:
            lines.append(self.training_buffer)
            self.training_buffer = b""
        for raw in lines:
            line = raw.decode("utf-8", errors="replace").rstrip("\r")
            if not line.startswith(PROGRESS_PREFIX):
                self.log.appendPlainText(line)
                continue
            try:
                record = json.loads(line[len(PROGRESS_PREFIX):])
                completed, total = record["completed"], record["total"]
                if (type(completed) is not int or completed < 0
                        or completed < self.training_completed
                        or (total is not None and
                            (type(total) is not int or total < 1 or completed > total))):
                    raise ValueError("Invalid training step count")
                self.training_completed, self.training_total = completed, total
                # Continuous progress has text/counts, never a fictitious percentage or Qt int overflow.
                self.training_progress.setRange(0, min(total, 2_000_000_000) if total else 1)
                self.training_progress.setValue(
                    round(completed/total*self.training_progress.maximum()) if total else 0)
                phase = {"exporting": "Exporting policy", "evaluating": "Evaluating"}.get(
                    record.get("phase"), "Training")
                if "device" in record:
                    self.training_details.setText(
                        f"{record['device']} · {record['workers']} CPU workers · "
                        f"{record.get('steps_per_second', 0):,.1f} steps/s · "
                        f"{record.get('elapsed_seconds', 0):,.0f}s elapsed · "
                        f"{record.get('lifetime_steps', completed):,} lifetime steps · "
                        f"Best selection: {record.get('best_selection')} · "
                        f"Best return: {record.get('best_return')} · "
                        f"Curriculum: {', '.join(record.get('curriculum', [])) or 'initializing'}")
                if self.stop_file is not None and self.stop_file.exists():
                    phase = "Stopping / exporting"
                self.show_training_progress(phase)
            except (KeyError, TypeError, ValueError):
                self.log.appendPlainText(line)

    def training_error(self, error):
        if self.training is None:
            return
        self.status.setText(self.training.errorString())
        self.show_training_progress("Training failed")
        if error == QProcess.ProcessError.FailedToStart:
            self.training.deleteLater()
            self.training = None
            self.stop_file.unlink(missing_ok=True)
            self.update_direction_table_state()

    def training_finished(self, code, _status):
        self.training_output(bytes(self.training.readAllStandardOutput()), final=True)
        completed = (code == 0 and self.training_total is not None
                     and self.training_completed >= self.training_total)
        self.show_training_progress("Training complete" if completed else
                                    ("Stopped; policy exported" if code == 0 else "Training failed"))
        self.training.deleteLater()
        self.training = None
        self.stop_file.unlink(missing_ok=True)
        self.update_direction_table_state()
        self.status.setText("Training exported; test the policy in simulation" if code == 0
                            else f"Training exited with code {code}; see log")

    def shutdown(self):
        self.stop_motion()
        self.playback.close()
        self.sweep.stop()
        self.live_policy_poll_timer.stop()
        self.live_policy_step_timer.stop()
        if self.live_policy_evaluation is not None:
            self.live_policy_evaluation.close()
            self.live_policy_evaluation = None
        if self.training is not None:
            process = self.training
            self.stop_training()
            # Keep Qt responsive while the trainer reaches its save boundary. Killing after
            # five seconds could destroy an in-flight optimizer update or export.
            while self.training is process and process.state() != QProcess.ProcessState.NotRunning:
                process.waitForFinished(100)
                QApplication.processEvents()
        self.manager.stop()
