"""Persistent per-device analog policy settings."""

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QLabel,
)
from simulation.training import DEFAULT_TRAINING_SPEEDS, MAX_TRAINING_SPEEDS


class PolicyControlPanel(QGroupBox):
    changed = Signal()

    def __init__(self, parent=None):
        super().__init__("Continuous policy control", parent)
        self.loading = False
        grid = QGridLayout(self)
        self.enabled = QCheckBox("Enable analog policy control (center controls to arm)")
        grid.addWidget(self.enabled, 0, 0, 1, 4)
        self._conditional_widgets = []
        self.path = QComboBox()
        policy_label = QLabel("Policy")
        grid.addWidget(policy_label, 1, 0)
        grid.addWidget(self.path, 1, 1, 1, 3)
        self._conditional_widgets.extend((policy_label, self.path))
        self.axes = {}
        for row, (key, label) in enumerate((
            ("x", "Translation X (forward +)"), ("y", "Translation Y (left +)"),
            ("turn", "Turn axis (left +)"), ("left", "Left turn / L2"),
            ("right", "Right turn / R2"),
        ), 2):
            axis, mode = QComboBox(), QComboBox()
            mode.addItem("Centered -1..1", "signed")
            mode.addItem("Centered, inverted", "inverted")
            if key in ("left", "right"):
                mode.addItem("Trigger: rest -1, full +1", "trigger_centered")
                mode.addItem("Trigger: rest 0, full +1", "trigger_unipolar")
                mode.addItem("Trigger: rest +1, full -1", "trigger_reversed")
            axis.setAccessibleName(label)
            mode.setAccessibleName(label + " range")
            axis_label = QLabel(label)
            grid.addWidget(axis_label, row, 0)
            grid.addWidget(axis, row, 1)
            grid.addWidget(mode, row, 2, 1, 2)
            self._conditional_widgets.extend((axis_label, axis, mode))
            self.axes[key] = (axis, mode)
        self.buttons = {}
        for row, (key, label) in enumerate((
            ("left_button", "Fixed-rate left turn"), ("right_button", "Fixed-rate right turn"),
        ), 7):
            combo = QComboBox()
            combo.setAccessibleName(label)
            button_label = QLabel(label)
            grid.addWidget(button_label, row, 0)
            grid.addWidget(combo, row, 1, 1, 3)
            self._conditional_widgets.extend((button_label, combo))
            self.buttons[key] = combo
        self.deadzone = QDoubleSpinBox()
        self.deadzone.setRange(0., .95)
        self.deadzone.setSingleStep(.05)
        self.deadzone.setValue(.15)
        self.deadzone.setAccessibleName("Policy deadzone")
        deadzone_label = QLabel("Deadzone")
        grid.addWidget(deadzone_label, 9, 0)
        grid.addWidget(self.deadzone, 9, 1)
        self._conditional_widgets.extend((deadzone_label, self.deadzone))
        self.limits = []
        for row, (name, maximum, default) in enumerate(zip(
            ("Forward maximum (m/s)", "Side maximum (m/s)", "Turn maximum (rad/s)"),
            MAX_TRAINING_SPEEDS, DEFAULT_TRAINING_SPEEDS,
        ), 10):
            value = QDoubleSpinBox()
            value.setDecimals(3)
            value.setRange(0., maximum)
            value.setSingleStep(.01)
            value.setValue(default)
            value.setAccessibleName(name)
            limit_label = QLabel(name)
            grid.addWidget(limit_label, row, 0)
            grid.addWidget(value, row, 1)
            self._conditional_widgets.extend((limit_label, value))
            self.limits.append(value)
        self.live = QLabel("Neutral commands zero velocity; Stop motion disables output until centered.")
        self.live.setWordWrap(True)
        grid.addWidget(self.live, 13, 0, 1, 4)
        self._conditional_widgets.append(self.live)
        for combo in [self.path, *self.buttons.values(),
                      *(widget for pair in self.axes.values() for widget in pair)]:
            combo.currentIndexChanged.connect(self._changed)
        for spin in [self.deadzone, *self.limits]:
            spin.valueChanged.connect(self._changed)
        self.enabled.toggled.connect(self._update_visibility)
        self.enabled.toggled.connect(self._changed)
        self._update_visibility()

    def _changed(self, *_):
        if not self.loading:
            self.changed.emit()

    def _update_visibility(self, *_):
        visible = self.enabled.isChecked()
        for widget in self._conditional_widgets:
            widget.setVisible(visible)

    def config(self):
        return {"enabled": self.enabled.isChecked(), "path": self.path.currentData(),
                "deadzone": self.deadzone.value(), "limits": [v.value() for v in self.limits],
                **{key: [axis.currentData(), mode.currentData()]
                   if axis.currentData() is not None else None
                   for key, (axis, mode) in self.axes.items()},
                **{key: combo.currentData() for key, combo in self.buttons.items()}}

    def set_device(self, device, config, paths):
        self.loading = True
        try:
            self.setEnabled(device is not None)
            self.enabled.setChecked(bool(config.get("enabled", False)))
            count = device.get("axis_count", 0) if device else 0
            for key, (axis, mode) in self.axes.items():
                axis.clear()
                axis.addItem("Unassigned", None)
                for index in range(count):
                    axis.addItem(f"Axis {index + 1}", index)
                binding = config.get(key)
                if isinstance(binding, (list, tuple)) and len(binding) == 2:
                    index = axis.findData(binding[0])
                    if index < 0:
                        axis.addItem(f"Missing axis {binding[0]}", binding[0])
                        index = axis.count() - 1
                    axis.setCurrentIndex(index)
                    mode.setCurrentIndex(max(0, mode.findData(binding[1])))
                else:
                    mode.setCurrentIndex(0)
            for key, combo in self.buttons.items():
                combo.clear()
                combo.addItem("Unassigned", None)
                for control, label in device.get("controls", []) if device else []:
                    if control.startswith("button:"):
                        combo.addItem(label, control)
                combo.setCurrentIndex(max(0, combo.findData(config.get(key))))
            self.deadzone.setValue(config.get("deadzone", .15))
            for widget, value in zip(self.limits, config.get("limits", DEFAULT_TRAINING_SPEEDS)):
                widget.setValue(value)
            self.set_paths(paths, config.get("path"))
        finally:
            self.loading = False
            self._update_visibility()

    def set_paths(self, paths, selected=...):
        selected = self.path.currentData() if selected is ... else selected
        self.path.blockSignals(True)
        self.path.clear()
        self.path.addItem("Choose a policy", None)
        for path in paths:
            self.path.addItem(path.name, str(path.resolve()))
        index = self.path.findData(selected)
        if selected and index < 0:
            self.path.addItem(f"Missing: {selected}", selected)
            index = self.path.count() - 1
        self.path.setCurrentIndex(max(0, index))
        self.path.blockSignals(False)
