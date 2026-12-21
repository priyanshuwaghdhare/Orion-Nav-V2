"""Mission configuration for the currently open map session."""

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import (
    QAbstractSpinBox, QCheckBox, QComboBox, QDialog, QDialogButtonBox,
    QDoubleSpinBox, QHBoxLayout, QLabel, QMessageBox, QSpinBox, QTableWidget,
    QTableWidgetItem, QToolButton, QVBoxLayout, QWidget, QHeaderView,
    QFrame, QStyle, QStyleOptionButton,
)


MESSAGE_STYLE = """
    QMessageBox { background-color: #122232; color: #e8eaed; }
    QMessageBox QLabel { color: #e8eaed; background: transparent;
        font: 12px 'Segoe UI'; min-width: 280px; }
    QMessageBox QPushButton { background: #23435c; color: #ffffff;
        border: 1px solid #3f6b86; border-radius: 5px;
        min-width: 78px; min-height: 26px; padding: 3px 12px; }
    QMessageBox QPushButton:hover { background: #176eae;
        border-color: #59bfff; }
"""


class NumericStepper(QWidget):
    """Editable spin box with buttons that have their own click targets."""

    def __init__(self, editor, parent=None):
        super().__init__(parent)
        self.editor = editor
        editor.setParent(self)
        editor.setButtonSymbols(QAbstractSpinBox.NoButtons)
        editor.setKeyboardTracking(False)
        editor.setAlignment(Qt.AlignVCenter | Qt.AlignLeft)
        editor.setMinimumWidth(90)
        editor.setMinimumHeight(32)

        up = QToolButton(self)
        down = QToolButton(self)
        up.setArrowType(Qt.UpArrow)
        down.setArrowType(Qt.DownArrow)
        up.setToolTip('Increase value')
        down.setToolTip('Decrease value')
        for button in (up, down):
            button.setObjectName('SpinStepButton')
            button.setFixedSize(25, 16)
            button.setAutoRepeat(True)
            button.setAutoRepeatDelay(400)
            button.setAutoRepeatInterval(85)
        up.clicked.connect(editor.stepUp)
        down.clicked.connect(editor.stepDown)

        arrows = QVBoxLayout()
        arrows.setContentsMargins(0, 0, 0, 0)
        arrows.setSpacing(2)
        arrows.addWidget(up)
        arrows.addWidget(down)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        layout.setSpacing(3)
        layout.addWidget(editor, 1)
        layout.addLayout(arrows)
        self.setMinimumHeight(40)


class VisibleCheckBox(QCheckBox):
    """Keep the checkbox indicator visible on Windows dark-mode styles."""

    def paintEvent(self, event):
        super().paintEvent(event)

        option = QStyleOptionButton()
        self.initStyleOption(option)
        rect = self.style().subElementRect(
            QStyle.SubElement.SE_CheckBoxIndicator, option, self
        )
        if not rect.isValid():
            return

        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(QPen(QColor('#67a4c6'), 1.3))
        painter.setBrush(QColor('#277ec4') if self.isChecked() else QColor('#1b3043'))
        painter.drawRoundedRect(rect.adjusted(1, 1, -1, -1), 3, 3)
        if self.isChecked():
            painter.setPen(QPen(QColor('#ffffff'), 2.2,
                                Qt.PenStyle.SolidLine,
                                Qt.PenCapStyle.RoundCap,
                                Qt.PenJoinStyle.RoundJoin))
            path = QPainterPath()
            path.moveTo(rect.left() + rect.width() * 0.24,
                        rect.top() + rect.height() * 0.51)
            path.lineTo(rect.left() + rect.width() * 0.43,
                        rect.top() + rect.height() * 0.70)
            path.lineTo(rect.left() + rect.width() * 0.79,
                        rect.top() + rect.height() * 0.30)
            painter.drawPath(path)
        painter.end()


class MissionProgrammingDialog(QDialog):
    def __init__(self, waypoints, home, saved=None, parent=None, *, shared_voltage=None):
        super().__init__(parent)
        self.setWindowTitle('Orion-Nav | Mission Programming')
        self.setMinimumSize(850, 480)
        self.result_data = None
        saved = saved or {}
        priorities = saved.get('priorities', {})
        durations = saved.get('durations', {})
        n = len(waypoints)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 20)
        layout.setSpacing(12)
        title = QLabel('MISSION PROGRAMMING')
        title.setObjectName('MissionTitle')
        layout.addWidget(title)
        subtitle = QLabel('Assign each waypoint a unique priority and stop duration. Home is reserved for return requests.')
        subtitle.setWordWrap(True)
        layout.addWidget(subtitle)
        layout.addWidget(QLabel(f"Home: X {home['x']:+.3f} m  |  Y {home['y']:+.3f} m  |  Heading {home['heading_deg']:+.1f}°"))

        self.table = QTableWidget(n, 5, self)
        self.table.setHorizontalHeaderLabels(['Waypoint', 'Position (m)', 'Heading', 'Priority', 'Stop time'])
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.setAlternatingRowColors(True)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.priority_controls = []
        self.dwell_controls = []
        self.waypoint_ids = []
        for row, point in enumerate(waypoints):
            self.table.setRowHeight(row, 42)
            self.waypoint_ids.append(point['id'])
            for col, text in enumerate((point['name'], f"{point['x']:+.3f}, {point['y']:+.3f}",
                                        f"{point['heading_deg']:+.1f}°")):
                item = QTableWidgetItem(text)
                item.setFlags(Qt.ItemIsEnabled)
                self.table.setItem(row, col, item)
            priority = QComboBox(self.table)
            for value in range(1, n + 1):
                priority.addItem(str(value), value)
            preferred = priorities.get(point['id'], row + 1)
            priority.setCurrentIndex(max(0, min(n - 1, preferred - 1)))
            self.table.setCellWidget(row, 3, priority)
            self.priority_controls.append(priority)

            stop = QSpinBox()
            stop.setRange(0, 24 * 60 * 60)
            stop.setSingleStep(5)
            stop.setSuffix(' sec')
            stop.setToolTip('Stop duration in seconds (60 = 1 minute, 300 = 5 minutes)')
            stop.setValue(durations.get(point['id'], 0))
            self.table.setCellWidget(row, 4, NumericStepper(stop, self.table))
            self.dwell_controls.append(stop)
        layout.addWidget(self.table)

        options_panel = QFrame(self)
        options_panel.setObjectName('MissionOptions')
        options_row = QHBoxLayout(options_panel)
        options_row.setContentsMargins(14, 10, 14, 10)
        options_row.setSpacing(12)

        self.battery_enabled = VisibleCheckBox('Return Home on low battery')
        self.battery_enabled.setChecked(bool(saved.get('battery_enabled', False)))
        self.battery_enabled.setToolTip(
            'Stop the current mission and return Home when sustained low voltage is detected.'
        )
        options_row.addWidget(self.battery_enabled)
        options_row.addSpacing(12)

        self.loop_enabled = VisibleCheckBox('Loop mission')
        self.loop_enabled.setChecked(bool(saved.get('loop_enabled', False)))
        self.loop_enabled.setToolTip(
            'Repeat all normal waypoints in priority order until manually stopped '
            'or a low-battery return is triggered.'
        )
        options_row.addWidget(self.loop_enabled)
        options_row.addStretch(1)

        voltage_label = QLabel('Low-battery threshold')
        voltage_label.setObjectName('VoltageLabel')
        options_row.addWidget(voltage_label)
        self.voltage = QDoubleSpinBox()
        self.voltage.setDecimals(2)
        self.voltage.setRange(0.0, 60.0)
        self.voltage.setSingleStep(0.1)
        self.voltage.setSuffix(' V')
        self.voltage.setToolTip('Change the shared threshold in the main Power panel.')
        self.voltage.setReadOnly(True)
        self.voltage.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        previous_voltage = shared_voltage if shared_voltage is not None else saved.get('battery_threshold')
        self.voltage.setValue(float(previous_voltage or 0.0))
        options_row.addWidget(self.voltage)
        layout.addWidget(options_panel)

        note = QLabel(
            'Loop repeats normal waypoints in priority order, including their stop times. '
            'Home is not included. Manual mode, Emergency Stop and Move Home cancel the mission. '
            'Low battery ends the mission and attempts to return Home. '
            'Settings last only until the application closes.'
        )
        note.setWordWrap(True)
        note.setObjectName('MissionNote')
        layout.addWidget(note)

        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.save)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.setStyleSheet('''
            QDialog { background: #142434; color: #e1effb; }
            QLabel { color: #e1effb; font-size: 12px; }
            QLabel#MissionTitle { font-size: 17px; font-weight: 700; color: #6bc5f2; }
            QLabel#MissionNote { color: #a4bfd2; }
            QTableWidget { background: #172a3d; alternate-background-color: #1b3043;
                color: #e1effb; gridline-color: #36576d; border: 1px solid #3a5b73; }
            QHeaderView::section { background: #25425b; color: #ffffff;
                padding: 8px; border: 0; border-right: 1px solid #375771; }
            QComboBox, QSpinBox, QDoubleSpinBox { background: #1b3043; color: #ffffff;
                border: 1px solid #476f8b; border-radius: 5px; padding: 5px 8px; }
            QComboBox:hover, QSpinBox:focus, QDoubleSpinBox:focus {
                border-color: #59bfff; }
            QComboBox QAbstractItemView { background: #183145; color: white;
                selection-background-color: #176eae; }
            QToolButton#SpinStepButton { background: #2b4b64; color: #e1effb;
                border: 1px solid #476f8b; border-radius: 3px; }
            QToolButton#SpinStepButton:hover { background: #176eae;
                border-color: #59bfff; }
            QToolButton#SpinStepButton:pressed { background: #145178; }
            QFrame#MissionOptions { background: #172c40; border: 1px solid #385a74;
                border-radius: 7px; }
            QFrame#MissionOptions QLabel { background: transparent; border: none; }
            QCheckBox { color: #e1effb; spacing: 8px; font-size: 12px;
                background: transparent; }
            QCheckBox::indicator { width: 18px; height: 18px;
                background: #1b3043; border: 1px solid #67a4c6;
                border-radius: 4px; }
            QCheckBox::indicator:checked { background: #277ec4;
                border-color: #84d1ff; }
            QCheckBox:focus { color: #ffffff; }
            QPushButton { background: #23435c; color: white; border: 1px solid #3f6b86;
                border-radius: 5px; min-width: 85px; padding: 8px 14px; }
            QPushButton:hover { background: #176eae; border-color: #59bfff; }
        ''' + MESSAGE_STYLE)

    def _warn(self, title, message):
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Warning)
        box.setWindowTitle(title)
        box.setText(message)
        box.setStandardButtons(QMessageBox.Ok)
        box.setStyleSheet(MESSAGE_STYLE)
        box.exec()

    def save(self):
        # Apply any text that was typed but has not yet lost focus.
        for editor in (*self.dwell_controls, self.voltage):
            editor.interpretText()
        selected = [combo.currentData() for combo in self.priority_controls]
        if len(set(selected)) != len(selected):
            self._warn('Duplicate Priority', 'Each waypoint must have a different priority number.')
            return
        if self.battery_enabled.isChecked() and self.voltage.value() <= 0.0:
            self._warn('Battery Threshold Required',
                       'Set a voltage greater than zero in the main Power panel.')
            return
        self.result_data = {
            'priorities': dict(zip(self.waypoint_ids, selected)),
            'durations': dict(zip(self.waypoint_ids, [v.value() for v in self.dwell_controls])),
            'battery_enabled': self.battery_enabled.isChecked(),
            'battery_threshold': self.voltage.value() if self.battery_enabled.isChecked() else None,
            'loop_enabled': self.loop_enabled.isChecked(),
        }
        self.accept()
