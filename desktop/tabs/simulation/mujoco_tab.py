"""Native interactive physics, shared animation playback and walking experiments."""

import json
from contextlib import contextmanager
import sys
import time
import uuid
from pathlib import Path

import numpy as np
from desktop_style import ACCENT, WHITE
from documents.timeline_storage import load_timeline
from PySide6.QtCore import QProcess, QProcessEnvironment, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
from simulation.live_policy import LivePolicyEvaluation
from simulation.model import BOUNDS, ROOT, bounds_profile
from simulation.policy import gait_prior_contract
from simulation.policy_runner import PolicyRunner
from simulation.policy_sweep import PolicySweep
from simulation.resources import available_cpus, worker_count
from simulation.runtime import SimulationManager, attach_simulation
from simulation.train import PROGRESS_PREFIX
from simulation.training import (
    MOTION_GROUPS,
    SPEED_LEVELS,
    curriculum_stage_label,
    curriculum_text,
    training_checkpoint_path,
    training_commands,
)

from tabs.controller.playback import ControllerPlayback

# Motions, speed bands and forward maximum (m/s) for each one-click task.
TRAINING_PRESETS = {
    "Forward walking (start here)": (("forward_backward",), ("fast",), .1),
    "All directions": (MOTION_GROUPS, SPEED_LEVELS, .1),
}
CUSTOM_PRESET = "Custom"


def describe_command(command):
    """Plain-language name for a (vx, vy, yaw) command, e.g. 'forward 0.100 m/s'."""
    vx, vy, yaw = (float(value) for value in command)
    parts = []
    if abs(vx) > 1e-6:
        parts.append(f"{'forward' if vx > 0 else 'backward'} {abs(vx):.3f} m/s")
    if abs(vy) > 1e-6:
        parts.append(f"{'left' if vy > 0 else 'right'} {abs(vy):.3f} m/s")
    if abs(yaw) > 1e-6:
        parts.append(f"turn {'left' if yaw > 0 else 'right'} {abs(yaw):.2f} rad/s")
    return " + ".join(parts) or "stand still"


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
        self.sweep.progress.connect(self._sweep_progress)
        self.sweep.status.connect(lambda text: self.status.setText(text))
        self.training = None
        self.active_command = None
        self.active_source = ""
        self.training_buffer = b""
        self.training_completed = 0
        self.training_stage = ""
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
        # Pinned above the sub-tabs so a running job stays visible from any page.
        outer.addWidget(self.training_progress)
        self.live_policy_preview = QCheckBox("Preview each saved checkpoint in the simulator")
        self.live_policy_preview.setToolTip(
            "Runs a separate MuJoCo evaluation of each exported checkpoint. "
            "It only reads policy files and never pauses or changes training.")
        self.live_policy_score = QProgressBar()
        self.live_policy_score.setAccessibleName("Policy fall-free evaluation percentage")
        self.live_policy_score.setRange(0, 100)
        self.live_policy_score.setValue(0)
        self.live_policy_score.setFormat("Fall-free episodes: --")
        self.live_policy_score.setToolTip(
            "Percentage of evaluation episodes completed without a fall. "
            "This is a simulation metric, not a hardware safety guarantee.")
        self.live_progress_score = QProgressBar()
        self.live_progress_score.setAccessibleName("Policy directional progress percentage")
        self.live_progress_score.setRange(0, 100)
        self.live_progress_score.setValue(0)
        self.live_progress_score.setFormat("Directional progress: --")
        self.live_progress_score.setToolTip(
            "Net displacement along each commanded direction divided by the distance a "
            "perfect policy would cover. 100% means it kept traveling where requested, "
            "not merely matching speed in place.")
        for bar in (self.live_policy_score, self.live_progress_score):
            bar.setMinimumHeight(22)
        self.live_policy_status = QLabel("Live policy preview is off.")
        self.live_policy_status.setObjectName("compactStatus")
        self.live_policy_status.setWordWrap(True)
        self.live_policy_status.setToolTip(
            "Tracking is instantaneous body velocity; progress is net travel in the "
            "commanded direction. Both are measured in simulation only.")
        self.live_policy_preview.toggled.connect(self.set_live_policy_preview)
        self.live_policy_poll_timer = QTimer(self)
        self.live_policy_poll_timer.setInterval(1000)
        self.live_policy_poll_timer.timeout.connect(self.poll_live_policy)
        self.live_policy_step_timer = QTimer(self)
        self.live_policy_step_timer.setInterval(50)
        self.live_policy_step_timer.timeout.connect(self.step_live_policy)
        tabs = self.tabs = QTabWidget()
        # Users can trade preview size for settings space; neither side collapses.
        content = self.content_splitter = QSplitter(Qt.Orientation.Horizontal)
        content.setChildrenCollapsible(False)
        content.addWidget(tabs)
        preview_panel = QWidget()
        preview = QVBoxLayout(preview_panel)
        preview.setContentsMargins(0, 0, 0, 0)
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
        content.addWidget(preview_panel)
        content.setStretchFactor(0, 3)
        content.setStretchFactor(1, 2)
        self._render_toggled(self.render_enabled.isChecked())
        outer.addWidget(content, 1)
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
        page = QVBoxLayout(learning)
        page.setSpacing(10)

        # 1 · Files: what is trained, and whether this is a new or continued run.
        files_group = QGroupBox("1 · Policy files")
        files_form = self.files_form = QFormLayout(files_group)
        self.policy_path = self.path_field(files_form, "Policy file", ROOT / "policies/walk-v3.json",
                                           "JSON (*.json)", new_run=True)
        self.policy_path.setToolTip(
            "Exported policy used for training output, preview and playback. One shared, "
            "command-conditioned policy is trained across the selected motions, speed bands, "
            "standstill and command transitions; completing training does not certify a "
            "stable gait.")
        self.bounds = self.path_field(files_form, "Bounds profile", BOUNDS, "JSON (*.json)")
        self.run_state = QLabel("")
        self.run_state.setObjectName("compactStatus")
        self.run_state.setWordWrap(True)
        self.run_state.setAccessibleName("Training run state")
        files_form.addRow(self.run_state)
        page.addWidget(files_group)

        # 2 · Task: what the policy is asked to learn.
        task_group = QGroupBox("2 · Training task")
        task_layout = QVBoxLayout(task_group)
        preset_row = QHBoxLayout()
        preset_row.addWidget(QLabel("Preset"))
        self.training_preset = QComboBox()
        self.training_preset.addItems(list(TRAINING_PRESETS) + [CUSTOM_PRESET])
        self.training_preset.setToolTip(
            "Learn forward walking first, then continue the same run with all directions.")
        self.training_preset.setAccessibleName("Training preset")
        preset_row.addWidget(self.training_preset, 1)
        task_layout.addLayout(preset_row)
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
        task_layout.addWidget(motion_options)
        speed_options = QGroupBox("Speed bands")
        speed_options.setToolTip(
            "Each maximum-speed field's absolute value is that axis's limit; both directions "
            "and all selected bands are sampled, including diagonals and simultaneous turning.")
        speed_layout = QHBoxLayout(speed_options)
        speed_labels = {"slow": "Slow (0–⅓)", "medium": "Medium (⅓–⅔)", "fast": "Fast (⅔–max)"}
        self.training_speed_levels = {}
        for speed in SPEED_LEVELS:
            checkbox = QCheckBox(speed_labels[speed])
            checkbox.setChecked(True)
            self.training_speed_levels[speed] = checkbox
            speed_layout.addWidget(checkbox)
        task_layout.addWidget(speed_options)
        self.training_speed_group = speed_options
        learning_form = self.learning_form = QFormLayout()
        learning_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.FieldsStayAtSizeHint)
        self.command = []
        for label, low, high, value, suffix in (("Max forward / back", -.1, .2, .1, " m/s"),
                                                ("Max side to side", -.05, .05, .05, " m/s"),
                                                ("Max turn", -.4, .4, .4, " rad/s")):
            field = QDoubleSpinBox()
            field.setRange(low, high)
            field.setValue(value)
            field.setSingleStep(.01)
            field.setSuffix(suffix)
            field.setMinimumWidth(130)
            field.setAccessibleName(label)
            field.setToolTip(
                "Training uses the absolute value as the maximum speed. "
                "Run policy in simulation uses the signed value as its command.")
            self.command.append(field)
            learning_form.addRow(label, field)
        self.command_by_motion = dict(zip(MOTION_GROUPS, self.command))
        task_layout.addLayout(learning_form)
        self.gait_prior = QCheckBox("Trot gait prior (recommended)")
        self.gait_prior.setChecked(True)
        self.gait_prior.setToolTip(
            "Adds an open-loop diagonal trot to the joint targets so the policy learns "
            "corrections instead of discovering foot lift from scratch. Policies keep "
            "whatever setting they were trained with.")
        task_layout.addWidget(self.gait_prior)
        page.addWidget(task_group)

        # 3 · Run: how long, where, and start/stop.
        run_group = QGroupBox("3 · Run training")
        run_layout = QVBoxLayout(run_group)
        self.resume_training = QCheckBox("Continue previous training")
        self.resume_training.setChecked(True)
        self.resume_training.setToolTip(
            "Use the saved PPO checkpoint beside the policy file when one exists; "
            "otherwise a new run starts. For older JSON-only policies, start from the "
            "actor weights with a fresh optimizer.")
        run_layout.addWidget(self.resume_training)
        self.warm_start = QCheckBox("New run starts from the previous run's policy")
        self.warm_start.setChecked(True)
        self.warm_start.setToolTip(
            "When New run replaces an existing policy file, copy that policy's network into "
            "the new run instead of starting from random weights. Works across trot-prior "
            "versions; the previous run's PPO checkpoint (critic, noise, optimizer, "
            "curriculum stage) comes along, and evaluations start fresh.")
        self.warm_start_source = None
        run_layout.addWidget(self.warm_start)
        self.continuous_training = QCheckBox("Continuous (train until stopped)")
        self.continuous_training.setChecked(True)
        run_layout.addWidget(self.continuous_training)
        run_form = self.run_form = QFormLayout()
        run_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.FieldsStayAtSizeHint)
        self.training_steps = QSpinBox()
        self.training_steps.setRange(512, 100_000_000)
        self.training_steps.setValue(3_000_000)
        self.training_steps.setSingleStep(100_000)
        self.training_steps.setGroupSeparatorShown(True)
        self.training_steps.setMinimumWidth(130)
        self.training_steps.setToolTip(
            "When continuing a run, this is the number of additional steps to train.")
        run_form.addRow("Steps this run", self.training_steps)
        resources = QHBoxLayout()
        self.training_workers = QSpinBox()
        self.training_workers.setRange(0, max(1, available_cpus() - 1))
        self.training_workers.setSpecialValueText(f"Automatic ({worker_count()})")
        self.training_workers.setMinimumWidth(130)
        self.training_workers.setAccessibleName("CPU rollout workers")
        resources.addWidget(self.training_workers)
        resources.addStretch(1)
        run_form.addRow("CPU workers", resources)
        run_layout.addLayout(run_form)
        training_row = QHBoxLayout()
        self.train_button = self.button(training_row, "Train PPO", self.train)
        self.train_button.setObjectName("primaryAction")
        self.stop_training_button = self.button(training_row, "Stop + export", self.stop_training)
        run_layout.addLayout(training_row)
        self.training_details = QLabel("Not training.")
        self.training_details.setObjectName("compactStatus")
        self.training_details.setToolTip(
            "Live device, workers, throughput, best selection score and evaluation return.")
        self.training_details.setWordWrap(True)
        run_layout.addWidget(self.training_details)
        page.addWidget(run_group)

        # 4 · Evaluate: watch checkpoints, compare directions, drive the policy.
        evaluate_group = QGroupBox("4 · Evaluate policy")
        evaluate_layout = QVBoxLayout(evaluate_group)
        evaluate_layout.addWidget(self.live_policy_preview)
        scores = QHBoxLayout()
        scores.addWidget(self.live_policy_score)
        scores.addWidget(self.live_progress_score)
        evaluate_layout.addLayout(scores)
        evaluate_layout.addWidget(self.live_policy_status)
        self.active_command_label = QLabel("")
        self.active_command_label.setObjectName("activeCommand")
        self.active_command_label.setAccessibleName("Command being shown")
        self.active_command_label.setWordWrap(True)
        self.active_command_label.hide()
        evaluate_layout.addWidget(self.active_command_label)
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
            "grounded-foot sliding, Cadence Hz is the measured gait frequency and "
            "Body osc combines vertical and roll/pitch oscillation.")
        header = self.direction_table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        header.setStretchLastSection(True)
        self.direction_table.verticalHeader().hide()
        self.direction_table.setAlternatingRowColors(True)
        self.direction_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.direction_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.direction_table.setMinimumHeight(180)
        self.direction_table.setMaximumHeight(320)
        self.direction_table.setEnabled(False)
        evaluate_layout.addWidget(self.direction_table)
        policy_row = QHBoxLayout()
        self.button(policy_row, "Run policy in simulation", self.run_policy)
        self.button(policy_row, "Test all directions", self.run_all_directions)
        self.button(policy_row, "Stop policy", self.stop_policy)
        evaluate_layout.addLayout(policy_row)
        hint = QLabel("Run policy uses the signed maximum speeds from section 2 as its command; "
                      "zero the unused axes for a one-axis test.")
        hint.setObjectName("compactStatus")
        hint.setWordWrap(True)
        evaluate_layout.addWidget(hint)
        page.addWidget(evaluate_group)

        self.log_group = QGroupBox("Training log")
        self.log_group.setCheckable(True)
        self.log_group.setChecked(True)
        self.log_group.setToolTip("Untick to collapse the log.")
        log_layout = QVBoxLayout(self.log_group)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(150)
        self.log.setMinimumHeight(120)
        log_layout.addWidget(self.log)
        self.log_group.toggled.connect(self.log.setVisible)
        page.addWidget(self.log_group)
        page.addStretch(1)

        for checkbox in (*self.training_motions.values(), *self.training_speed_levels.values()):
            checkbox.toggled.connect(self._update_training_visibility)
            checkbox.toggled.connect(self._mark_custom_preset)
        self.command[0].valueChanged.connect(self._mark_custom_preset)
        self.continuous_training.toggled.connect(self._update_training_visibility)
        self.training_preset.currentTextChanged.connect(self.apply_training_preset)
        self.policy_path.textChanged.connect(self.update_run_state)
        self.resume_training.toggled.connect(self.update_run_state)
        self.warm_start.toggled.connect(self.update_run_state)
        self.gait_prior.toggled.connect(self.update_run_state)
        self._applying_preset = False
        self._mark_custom_preset()
        self._update_training_visibility()
        self.update_run_state()
        self.update_direction_table_state()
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
        self.policy.status_changed.connect(self._policy_status)
        QApplication.instance().aboutToQuit.connect(self.shutdown)

    def path_field(self, form, label, value, pattern, *, new_run=False):
        row = QHBoxLayout()
        field = QLineEdit(str(value))
        field.setAccessibleName(label)
        row.addWidget(field, 1)

        def browse():
            path, _ = QFileDialog.getOpenFileName(self, label, field.text() or str(ROOT), pattern)
            if path:
                field.setText(path)

        self.button(row, "Browse…", browse)
        if new_run:
            button = self.button(row, "New run", self.new_training_run)
            button.setToolTip("Point the policy file at a fresh, timestamped folder and "
                              "start a new run instead of continuing the current one.")
        form.addRow(label, row)
        return field

    def new_training_run(self):
        if self.training is not None:
            raise ValueError("Stop the current training before starting a new run")
        previous = Path(self.policy_path.text()).resolve()
        self.warm_start_source = previous if previous.is_file() else None
        folder = ROOT / "policies" / time.strftime("run-%Y%m%d-%H%M%S")
        self.policy_path.setText(str(folder / "walk.json"))
        self.resume_training.setChecked(False)
        source = self.warm_start_path()
        self.status.setText(f"New run: training will export to {folder.name}/walk.json"
                            + (f", starting from {source.parent.name}/{source.name}"
                               if source else ""))

    def warm_start_path(self):
        """The previous run's policy a new run copies its network from, if any."""
        source = self.warm_start_source
        if (not self.warm_start.isChecked() or source is None or not source.is_file()
                or source == Path(self.policy_path.text()).resolve()):
            return None
        return source

    def apply_training_preset(self, name):
        preset = TRAINING_PRESETS.get(name)
        if preset is None:
            return
        motions, speeds, forward = preset
        self._applying_preset = True
        try:
            for motion, checkbox in self.training_motions.items():
                checkbox.setChecked(motion in motions)
            for speed, checkbox in self.training_speed_levels.items():
                checkbox.setChecked(speed in speeds)
            self.command[0].setValue(forward)
        finally:
            self._applying_preset = False
        self._update_training_visibility()

    def _mark_custom_preset(self, *_args):
        if self._applying_preset:
            return
        motions = tuple(m for m, box in self.training_motions.items() if box.isChecked())
        speeds = tuple(s for s, box in self.training_speed_levels.items() if box.isChecked())
        match = next((name for name, (m, s, forward) in TRAINING_PRESETS.items()
                      if tuple(m) == motions and tuple(s) == speeds
                      and abs(self.command[0].value() - forward) < 1e-9), CUSTOM_PRESET)
        self.training_preset.blockSignals(True)
        self.training_preset.setCurrentText(match)
        self.training_preset.blockSignals(False)

    def existing_run(self):
        """Return (checkpoint exists, policy document or None) for the policy file."""
        path = Path(self.policy_path.text()).expanduser()
        checkpoint = training_checkpoint_path(path).is_file()
        document = None
        try:
            if path.is_file() and path.stat().st_size <= 2_000_000:
                document = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            document = None
        return checkpoint, document if isinstance(document, dict) else None

    def update_run_state(self, *_args):
        checkpoint, document = self.existing_run()
        if not checkpoint and document is None:
            source = self.warm_start_path()
            self.run_state.setText(
                "● New run: nothing saved at this path yet"
                + (f"; starts from the policy in {source.parent.name}/{source.name}."
                   if source else "."))
            return
        steps = document.get("training_steps") if document else None
        steps_text = f"{steps:,} steps" if isinstance(steps, int) else "unknown steps"
        prior = bool(document and document.get("gait_prior"))
        saved = "PPO checkpoint" if checkpoint else "policy JSON only"
        text = (f"● Existing run: {saved}, {steps_text}, "
                f"{'trot prior' if prior else 'no trot prior'}.")
        if not self.resume_training.isChecked():
            text += " Training will refuse to overwrite it; press New run or choose another file."
        elif prior and document.get("gait_prior") != gait_prior_contract():
            text += (" ⚠ It was trained with an older trot prior and cannot continue; "
                     "press New run to start from its policy with the current prior.")
        elif document is not None and prior != self.gait_prior.isChecked():
            text += (" ⚠ The gait prior setting differs from this run; "
                     "press New run to train with the current setting.")
        else:
            text += " Training continues it."
        self.run_state.setText(text)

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
        if not self.active_source.startswith("Checkpoint"):
            self.set_active_command(None)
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
        self.run_form.setRowVisible(self.training_steps, not continuous)
        self.training_steps.setEnabled(not continuous)
        for motion, checkbox in self.training_motions.items():
            self.learning_form.setRowVisible(
                self.command_by_motion[motion], checkbox.isChecked(),
            )
        self.training_speed_group.setVisible(
            any(checkbox.isChecked() for checkbox in self.training_motions.values()))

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
        self.set_active_command(self.policy.command, "Running policy in simulation")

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
        self.set_active_command(None)

    def _policy_status(self, _message):
        # The runner stops itself on stale feedback or errors; drop its highlight.
        if self.active_source.startswith("Running") and self.policy.owner is None:
            self.set_active_command(None)

    def _sweep_progress(self, rows):
        running = next((row["command"] for row in rows if row.get("state") == "running"), None)
        if running is None:
            if self.active_source.startswith("Testing"):
                self.set_active_command(None)
        else:
            index = next(i for i, row in enumerate(rows) if row.get("state") == "running")
            self.set_active_command(running, f"Testing all directions · {index+1}/{len(rows)}")
        self.show_direction_rows(rows)

    def set_active_command(self, command, source=""):
        """Name the command currently shown in the preview and highlight its row."""
        command = None if command is None else tuple(float(value) for value in command)
        if command == self.active_command and source == self.active_source:
            return
        self.active_command, self.active_source = command, source if command is not None else ""
        if command is None:
            self.active_command_label.hide()
        else:
            in_table = self._active_row() is not None
            self.active_command_label.setText(
                f"▶ {source}: {describe_command(command)}"
                f"  ({command[0]:+.3f}, {command[1]:+.3f}, {command[2]:+.3f})"
                + ("" if in_table or not self.direction_table.rowCount()
                   else " · not one of the table's probe commands"))
            self.active_command_label.show()
        self._highlight_active_row()

    def _active_row(self):
        if self.active_command is None:
            return None
        table = self.direction_table
        for index in range(table.rowCount()):
            item = table.item(index, 0)
            command = None if item is None else item.data(Qt.ItemDataRole.UserRole)
            if command is not None and np.allclose(command, self.active_command, atol=1e-6):
                return index
        return None

    def _style_row(self, index, highlighted):
        table = self.direction_table
        for column in range(table.columnCount()):
            item = table.item(index, column)
            if item is None:
                continue
            if item.font().bold() != highlighted:
                font = QFont(item.font())
                font.setBold(highlighted)
                item.setFont(font)
            item.setBackground(QColor(ACCENT) if highlighted else QColor(0, 0, 0, 0))
            if highlighted:
                item.setForeground(QColor(WHITE))
            else:
                item.setData(Qt.ItemDataRole.ForegroundRole, None)
        first = table.item(index, 0)
        if first is not None:
            text = first.text().removeprefix("▶ ")
            wanted = f"▶ {text}" if highlighted else text
            if first.text() != wanted:
                first.setText(wanted)

    def _highlight_active_row(self):
        # Restyle only the rows whose highlight changes. Restyling every cell on
        # each sweep update made the ResizeToContents header re-measure whole
        # columns hundreds of times a second and starved the simulation.
        table = self.direction_table
        active = self._active_row()
        previous = getattr(self, "_highlighted_row", None)
        with self._batched_direction_table():
            for index in {previous, active} - {None}:
                if index < table.rowCount():
                    self._style_row(index, index == active)
        self._highlighted_row = active
        if active is not None and active != previous:
            table.scrollToItem(table.item(active, 0))

    @contextmanager
    def _batched_direction_table(self):
        """Apply many cell changes with one repaint and one column-size pass."""
        table = self.direction_table
        header = table.horizontalHeader()
        if getattr(self, "_direction_table_batch", False):
            yield
            return
        self._direction_table_batch = True
        table.setUpdatesEnabled(False)
        header.setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        try:
            yield
        finally:
            table.resizeColumnsToContents()
            header.setStretchLastSection(True)
            table.setUpdatesEnabled(True)
            self._direction_table_batch = False

    def update_direction_table_state(self):
        running = self.training is not None
        # Readable (not greyed) whenever it has results to show.
        self.direction_table.setEnabled(running or self.direction_table.rowCount() > 0)
        self.train_button.setEnabled(not running)
        self.stop_training_button.setEnabled(running)

    def show_direction_rows(self, rows):
        table = self.direction_table
        with self._batched_direction_table():
            if table.rowCount() != len(rows):
                table.setRowCount(len(rows))
                self._highlighted_row = None
            self._fill_direction_rows(rows)
        self.update_direction_table_state()
        self._highlight_active_row()
        if self.active_command is not None:
            # Rows may have arrived after the command; refresh the banner's note.
            command, source = self.active_command, self.active_source
            self.active_command = None
            self.set_active_command(command, source)

    def _fill_direction_rows(self, rows):
        table = self.direction_table
        highlighted = getattr(self, "_highlighted_row", None)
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
                if column == 0 and index == highlighted:
                    text = f"▶ {text}"  # keep the active row's marker in place
                item = table.item(index, column)
                if item is None:
                    item = QTableWidgetItem(text)
                    table.setItem(index, column, item)
                elif item.text() != text:
                    item.setText(text)
                if column == 0:
                    key = [float(value) for value in command]
                    if item.data(Qt.ItemDataRole.UserRole) != key:
                        item.setData(Qt.ItemDataRole.UserRole, key)
                        item.setToolTip(describe_command(command))

    def state_changed(self):
        # Resets keep the model, and render_view rebuilds the renderer itself
        # when the model changes. Rebuilding on every reset blocked the GUI
        # thread ~0.2-0.4 s per direction during "Test all directions", long
        # enough for the policy runner's 0.25 s feedback watchdog to stop it.
        if self.renderer is not None and self.manager.engine is None:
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
        if self.active_source.startswith("Checkpoint"):
            self.set_active_command(None)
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
        self._show_preview_command()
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
        self._show_preview_command()
        self.render_view()

    def _show_preview_command(self):
        evaluation = self.live_policy_evaluation
        if evaluation is None or not self.live_policy_preview.isChecked():
            return
        try:
            command = evaluation.commands[evaluation.command_index]
            source = (f"Checkpoint preview · command {evaluation.command_index+1}/"
                      f"{len(evaluation.commands)}, episode {evaluation.episode_index+1}/"
                      f"{evaluation.episodes}")
        except (AttributeError, IndexError, TypeError):
            return  # Labelling is cosmetic; never interrupt the evaluation timer.
        self.set_active_command(command, source)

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
        # Continuing is only possible when something was saved; otherwise start fresh.
        resume = self.resume_training.isChecked() and (checkpoint.is_file() or output.is_file())
        if not resume and (checkpoint.is_file() or output.is_file()):
            raise ValueError("A run already exists at this policy file; tick Continue previous "
                             "training or press New run")
        output.parent.mkdir(parents=True, exist_ok=True)
        self.stop_file = output.parent / f".stop-{uuid.uuid4().hex}"
        self.training_buffer = b""
        self.training_completed = 0
        self.training_stage = ""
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
            "--bounds", str(Path(self.bounds.text()).resolve()),
            "--output", str(output), "--stop-file", str(self.stop_file),
            "--motions", *motions, "--speed-levels", *speed_levels,
            "--forward-speed", str(training_speeds[0]),
            "--side-speed", str(training_speeds[1]),
            "--turn-speed", str(training_speeds[2]),
        ]
        if not self.continuous_training.isChecked():
            arguments.extend(["--steps", str(self.training_steps.value())])
        if resume:
            arguments.append("--resume")
        elif (source := self.warm_start_path()) is not None:
            arguments.extend(["--init-from", str(source)])
        if not self.gait_prior.isChecked():
            arguments.append("--no-gait-prior")
        process.start(sys.executable, arguments)
        self.status.setText(
            "Resuming simulation training; selecting resources…" if resume
            else "Starting simulation training; selecting resources…"
        )

    def stop_training(self):
        if self.training is not None:
            self.stop_file.touch()
            self.show_training_progress("Stopping / exporting")
            self.status.setText("Finishing training step and exporting policy…")

    def show_training_progress(self, phase):
        stage = getattr(self, "training_stage", "")
        stage = f" · {stage}" if stage else ""
        if self.training_total is None:
            self.training_progress.setFormat(
                f"{phase}{stage} — {self.training_completed:,} steps · continuous")
        else:
            self.training_progress.setFormat(
                f"{phase}{stage} — %p% · {self.training_completed:,} / {self.training_total:,} steps")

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
                if "workers" in record:
                    elapsed = int(record.get("elapsed_seconds", 0))
                    best_return = record.get("best_return")
                    best_text = "—" if best_return is None else f"{best_return:.1f}"
                    self.training_details.setText(
                        f"{record['workers']} CPU workers · "
                        f"{record.get('steps_per_second', 0):,.0f} steps/s · "
                        f"{elapsed // 3600}:{elapsed // 60 % 60:02d}:{elapsed % 60:02d} elapsed · "
                        f"{record.get('lifetime_steps', completed):,} lifetime steps\n"
                        f"Best selection: {record.get('best_selection')} · "
                        f"Best return: {best_text}\n"
                        f"{curriculum_text(record)}")
                    self.training_stage = curriculum_stage_label(record)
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
        self.update_run_state()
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
