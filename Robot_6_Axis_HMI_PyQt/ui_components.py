"""Native Qt layouts translated from Figma frames 6:98, 4:410 and 4:440."""
import threading
import time
from PyQt5 import QtCore, QtWidgets
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QWidget, QFrame, QLabel, QPushButton, QVBoxLayout, QHBoxLayout, QGridLayout,
    QDoubleSpinBox, QAbstractSpinBox, QSlider, QStackedWidget, QScrollArea,
    QComboBox, QCheckBox, QDialog, QLineEdit, QListWidget, QListWidgetItem,
    QTableWidget, QTableWidgetItem, QHeaderView, QTextEdit, QMessageBox,
)
from kinematics import (
    JOINT_LIMITS, GEAR_RATIOS, JOINT_NAMES, WELD_TORCH_TIP_OFFSET_MM,
    apply_kinematic_calibration, fit_calibration_from_xyz_deviations,
    forward_kinematics, get_kinematic_calibration, inverse_kinematics,
    plan_linear_cartesian_path, reset_kinematic_calibration,
)
from robot_3d_widget import Robot3DWidget
from pose_store import load_saved_poses, save_poses, validate_pose

# Figma semantic tokens. Only the scene is dark; the application shell is light.
TOKENS = dict(canvas='#eef2f4', panel='#ffffff', sidebar='#f7f9fa', border='#d4dee3',
              text='#17252d', muted='#4b5e68', active='#1476a5', tint='#e4f2f8',
              ready='#14765a', amber='#a76205', danger='#b91c1c', scene='#1a282f')
STYLE = """
QWidget {font-family:'Inter','Noto Sans',sans-serif;font-size:12px;color:#17252d;}
QMainWindow, QDialog, QWidget#canvas {background:#eef2f4;}
QLabel {background:transparent;border:0;}
QFrame#panel, QFrame#inspector, QFrame#header, QFrame#footer {background:white;border:1px solid #d4dee3;}
QFrame#panel {border-radius:12px;}
QFrame#sidebar {background:#f7f9fa;border-right:1px solid #d4dee3;}
QFrame#jointRow {background:white;border:1px solid #d4dee3;border-radius:8px;}
QFrame#divider {background:#d4dee3;border:0;}
QPushButton {background:#f7f9fa;border:1px solid #d4dee3;border-radius:8px;padding:9px 12px;min-height:18px;}
QPushButton:hover {background:#e4f2f8;border-color:#1476a5;}
QPushButton:pressed {background:#d2e7f0;}
QPushButton:checked {background:#e4f2f8;color:#1476a5;border-color:#1476a5;}
QPushButton:disabled {background:#edf1f3;border-color:#d4dee3;color:#89969c;}
QPushButton[kind='primary'] {background:#2c2c2c;border-color:#2c2c2c;color:#f5f5f5;}
QPushButton[kind='primary']:hover {background:#414141;}
QPushButton[kind='primary']:disabled {background:#d9d9d9;border-color:#b3b3b3;color:#929292;}
QPushButton[kind='neutral'] {background:#e3e3e3;border-color:#767676;}
QPushButton[kind='danger'] {background:#b91c1c;border-color:#991b1b;color:white;}
QPushButton[kind='danger']:hover {background:#dc2626;}
QLineEdit,QDoubleSpinBox,QComboBox {background:#f7f9fa;border:1px solid #d4dee3;border-radius:8px;padding:8px;color:#17252d;min-height:20px;selection-background-color:#1476a5;}
QLineEdit:focus,QDoubleSpinBox:focus,QComboBox:focus {border-color:#1476a5;}
QDoubleSpinBox {font-family:'IBM Plex Mono','DejaVu Sans Mono',monospace;font-size:12px;}
QFrame#jointRow QDoubleSpinBox {padding:4px;min-height:20px;}
QSlider::groove:horizontal {height:6px;background:#eef2f4;border-radius:3px;}
QSlider::sub-page:horizontal {background:#1476a5;border-radius:3px;}
QSlider::handle:horizontal {background:#1476a5;width:12px;margin:-3px 0;border-radius:6px;}
QScrollArea {background:transparent;border:0;}
QWidget#scrollContent {background:white;}
QScrollBar:vertical {background:#eef2f4;width:6px;}
QScrollBar::handle:vertical {background:#bdcbd2;border-radius:3px;min-height:28px;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
QListWidget {background:transparent;border:0;outline:0;}
QListWidget::item {padding:12px 16px;border-radius:8px;}
QListWidget::item:selected {background:#e4f2f8;color:#1476a5;border-left:3px solid #1476a5;}
QListWidget::item:hover {background:#eaf0f3;}
QTableWidget {background:white;alternate-background-color:#f7f9fa;gridline-color:#d4dee3;border:1px solid #d4dee3;selection-background-color:#e4f2f8;selection-color:#17252d;}
QHeaderView::section {background:#f7f9fa;color:#4b5e68;border:0;border-bottom:1px solid #d4dee3;padding:12px 6px;font-size:10px;}
QTextEdit {background:#1a282f;color:#dbe7ec;border:1px solid #31444d;border-radius:8px;font-family:'IBM Plex Mono','DejaVu Sans Mono',monospace;font-size:11px;padding:10px;}
QToolTip {background:white;color:#17252d;border:1px solid #d4dee3;padding:6px;}
"""


def label(text, size=12, color=None, bold=False, mono=False):
    widget = QLabel(text)
    widget.setStyleSheet(f'font-size:{size}px;color:{color or TOKENS["text"]};'
                        + ('font-weight:600;' if bold else '')
                        + ('font-family:"IBM Plex Mono","DejaVu Sans Mono";' if mono else ''))
    return widget


def title(text):
    return label(text, 24, bold=True)


def button(text, callback=None, kind=None):
    widget = QPushButton(text)
    if kind:
        widget.setProperty('kind', kind)
    if callback:
        widget.clicked.connect(callback)
    return widget


def divider():
    line = QFrame()
    line.setObjectName('divider')
    line.setFixedHeight(1)
    return line


def frame(name='panel'):
    widget = QFrame()
    widget.setObjectName(name)
    return widget


def scroll_content(widget):
    widget.setObjectName('scrollContent')
    scroll = QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setFrameShape(QFrame.NoFrame)
    scroll.setWidget(widget)
    return scroll


def make_table(headers):
    table = QTableWidget(0, len(headers))
    table.setHorizontalHeaderLabels(headers)
    table.verticalHeader().hide()
    table.setAlternatingRowColors(True)
    table.setEditTriggers(QTableWidget.NoEditTriggers)
    table.setSelectionBehavior(QTableWidget.SelectRows)
    table.setSelectionMode(QTableWidget.SingleSelection)
    table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
    table.horizontalHeader().setStretchLastSection(True)
    return table


class ControlPage(QWidget):
    poses_changed = QtCore.pyqtSignal()
    message = QtCore.pyqtSignal(str)

    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.robot_mode = False
        self.sim_angles = [0.0] * 6
        self.target_name = 'Joint target'
        self._target_values = [0.0] * 6
        self._preview_start = None
        self._preview_last_tick = None
        self._preview_sim_elapsed = 0.0
        self._preview_current = [0.0] * 6
        self._jogging_axis = None
        self._live_target_initialized = False
        self.weld_points = [None, None, None, None]
        self._weld_seq_active = False
        self._weld_seq_step = 0
        self._weld_seq_request_id = 0
        self._weld_seq_dwell_until = 0.0
        self._weld_seq_waiting_start = False
        self._weld_preview_active = False
        self._weld_preview_stage = 0
        self._weld_preview_dwell_elapsed = 0.0
        self._weld_preview_paths = []
        self._weld_preview_wp_idx = 0
        self._weld_hw_waypoints = []
        self._weld_hw_wp_idx = 0
        self._weld_seq_using_csp = False
        self._sim_weld_active = False
        self._cartesian_waypoints = None
        self._cartesian_plan_start = None
        self._cartesian_plan_target = None
        self._was_robot_busy = False
        self._target_linear_preferred = False
        self._preview_waypoints = []
        self._preview_wp_idx = 0
        self._linear_seq_active = False
        self._linear_seq_waypoints = []
        self._linear_seq_index = 0
        self._linear_seq_request_id = 0
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        workspace = QWidget()
        workspace.setObjectName('canvas')
        workspace_layout = QVBoxLayout(workspace)
        workspace_layout.setContentsMargins(24, 18, 24, 24)
        workspace_layout.setSpacing(16)
        heading = QHBoxLayout()
        heading.setContentsMargins(0, 0, 0, 6)
        texts = QVBoxLayout()
        texts.setSpacing(4)
        texts.addWidget(title('Robot Control'))
        subtitle = label('3D Digital Twin, Joint & Cartesian Positioning, and 4-Point Welding Automation', 12, TOKENS['muted'])
        subtitle.setWordWrap(True)
        texts.addWidget(subtitle)
        heading.addLayout(texts, 1)
        self.btn_go_zero = button('Titik Nol', self.go_to_zero, 'primary')
        self.btn_go_zero.setMinimumWidth(92)
        self.btn_go_zero.setToolTip('Gerakkan semua sumbu terhubung otomatis ke Titik Nol (0° semua sumbu).')
        self.btn_save_pose = button('Save', self._open_save_pose_dialog, 'neutral')
        self.btn_recall_pose = button('Recall', self.open_recall, 'primary')
        self.btn_save_pose.setMinimumWidth(80)
        self.btn_recall_pose.setMinimumWidth(90)
        heading.addWidget(self.btn_go_zero)
        heading.addWidget(self.btn_save_pose)
        heading.addWidget(self.btn_recall_pose)
        workspace_layout.addLayout(heading)
        self.robot_3d = Robot3DWidget()
        workspace_layout.addWidget(self.robot_3d, 1)
        workspace_layout.addWidget(self._build_motion_panel())
        layout.addWidget(workspace, 1)
        self.inspector = frame('inspector')
        self.inspector.setMinimumWidth(340)
        self.inspector.setMaximumWidth(390)
        inspector_layout = QVBoxLayout(self.inspector)
        self.inspector_layout = inspector_layout
        inspector_layout.setContentsMargins(20, 18, 20, 18)
        inspector_layout.setSpacing(10)
        inspector_layout.addWidget(label('Axis & Weld Control', 20, bold=True))
        self.jog_helper = label('', 11, TOKENS['muted'])
        self.jog_helper.hide()
        inspector_layout.addWidget(self.jog_helper)
        tabs = QHBoxLayout()
        tabs.setContentsMargins(0, 8, 0, 0)
        tabs.setSpacing(4)
        self.btn_joint_tab = button('JOINT')
        self.btn_cartesian_tab = button('CARTESIAN / IK')
        self.btn_weld_tab = button('4-PT WELD')
        self._inspector_tabs = (self.btn_joint_tab, self.btn_cartesian_tab, self.btn_weld_tab)
        for index, tab in enumerate(self._inspector_tabs):
            tab.setCheckable(True)
            tab.clicked.connect(lambda checked, idx=index: self._set_tab(idx))
            tab.setStyleSheet('font-size:10px;font-weight:600;padding:7px 6px;')
            tabs.addWidget(tab)
        inspector_layout.addLayout(tabs)
        self.controls = QStackedWidget()
        self.controls.addWidget(self._build_joint_controls())
        self.controls.addWidget(self._build_cartesian_controls())
        self.controls.addWidget(self._build_weld_controls())
        inspector_layout.addWidget(self.controls, 1)
        inspector_layout.addWidget(divider())
        speed_row = QHBoxLayout()
        speed_row.addWidget(label('MOTOR SPEED', 10, TOKENS['muted'], True))
        speed_row.addStretch()
        self.lbl_rpm_val = label('25 RPM', 15, mono=True)
        speed_row.addWidget(self.lbl_rpm_val)
        inspector_layout.addLayout(speed_row)
        self.slider_rpm = QSlider(Qt.Horizontal)
        self.slider_rpm.setRange(1, 500)
        self.slider_rpm.setValue(backend.current_rpm)
        self.slider_rpm.valueChanged.connect(self._on_speed_slider_changed)
        inspector_layout.addWidget(self.slider_rpm)
        presets = QHBoxLayout()
        for rpm in (25, 100, 250, 500):
            preset = button(str(rpm), lambda checked=False, r=rpm: self.slider_rpm.setValue(r))
            preset.setStyleSheet('font-size:10px;padding:3px 6px;min-height:16px;')
            presets.addWidget(preset)
        inspector_layout.addLayout(presets)
        self.speed_note = label('', 10, TOKENS['muted'])
        self.speed_note.hide()
        inspector_layout.addWidget(self.speed_note)
        layout.addWidget(self.inspector)
        self._set_tab(0)
        self.preview_timer = QtCore.QTimer(self)
        self.preview_timer.setTimerType(Qt.PreciseTimer)
        self.preview_timer.timeout.connect(self._animate_preview)
        self.preview_timer.setInterval(16)
        self._sync_target_from_current()

    def _build_motion_panel(self):
        panel = frame()
        panel.setMinimumHeight(181)
        box = QVBoxLayout(panel)
        box.setContentsMargins(20, 14, 20, 14)
        box.setSpacing(8)
        box.addWidget(label('Motion Execution', 17, bold=True))
        self.motion_type = label('6-Axis Synchronous Motion Profile', 12, TOKENS['active'])
        box.addWidget(self.motion_type)
        box.addWidget(divider())
        row = QHBoxLayout()
        start = QVBoxLayout()
        start.addWidget(label('START', 10, TOKENS['muted'], True))
        start.addWidget(label('Current pose', 15))
        row.addLayout(start, 1)
        row.addWidget(label('→', 22, TOKENS['muted']))
        row.addSpacing(12)
        target = QVBoxLayout()
        target.addWidget(label('TARGET', 10, TOKENS['muted'], True))
        self.lbl_target_name = label(self.target_name, 15)
        target.addWidget(self.lbl_target_name)
        row.addLayout(target, 1)
        self.btn_free_drive = button('Free-Drive (Tarik)', self.toggle_free_drive)
        self.btn_free_drive.setCheckable(True)
        self.btn_free_drive.setEnabled(False)
        self.btn_free_drive.setToolTip('Lepas rem DO2 tanpa torsi pengunci (PT mode 0%) agar arm bisa ditarik tangan untuk ambil titik.')
        self.btn_preview = button('Preview', self.start_preview, 'primary')
        self.btn_start = button('Start', self.execute_target, 'primary')
        self.btn_execute = self.btn_start  # Existing motion gate and integrations.
        self.btn_execute.setEnabled(False)
        self.btn_execute.setToolTip('Move to the selected target. Requires Robot mode, verified DO2 automatic brakes, URDF zero and six-axis feedback.')
        self.btn_run_weld = button('Run 4-Pt Weld', self.start_weld_sequence, 'primary')
        self.btn_run_weld.setEnabled(False)
        self.btn_run_weld.setToolTip('Jalankan siklus 4 titik: P1 (Awal) → P2 (Las ON) → P3 (Las OFF) → P4 (Kembali).')
        row.addWidget(self.btn_free_drive)
        row.addWidget(self.btn_preview)
        row.addWidget(self.btn_execute)
        row.addWidget(self.btn_run_weld)
        box.addLayout(row)
        self.lbl_ik_feedback = label('System Ready', 11, TOKENS['muted'])
        self.lbl_ik_feedback.setWordWrap(True)
        box.addWidget(self.lbl_ik_feedback)
        self.lbl_start_status = label('', 10, TOKENS['muted'])
        self.lbl_start_status.setWordWrap(True)
        box.addWidget(self.lbl_start_status)
        return panel

    def _build_joint_controls(self):
        content = QWidget()
        box = QVBoxLayout(content)
        box.setContentsMargins(0, 8, 0, 0)
        box.setSpacing(6)
        columns = QHBoxLayout()
        for text, stretch in [('JOINT', 9), ('ACTUAL', 7), ('TARGET', 8), ('JOG', 8)]:
            columns.addWidget(label(text, 10, TOKENS['muted'], True), stretch)
        box.addLayout(columns)
        self.joint_spinboxes, self.joint_angle_labels, self.jog_buttons = [], [], []
        self.joint_rows = []
        self.joint_bars = []
        for index, limits in enumerate(JOINT_LIMITS):
            joint_row = frame('jointRow')
            joint_row.setMinimumHeight(68)
            self.joint_rows.append(joint_row)
            row_box = QVBoxLayout(joint_row)
            row_box.setContentsMargins(9, 6, 9, 5)
            row_box.setSpacing(4)
            row = QHBoxLayout()
            row.setSpacing(4)
            names = QVBoxLayout()
            names.setSpacing(3)
            name = label(f'J{index + 1}', 14, bold=True)
            name.setToolTip(f'{JOINT_NAMES[index]} · gear ratio 1:{GEAR_RATIOS[index]:.0f}')
            names.addWidget(name)
            limit_text = 'continuous' if limits[4] else f'{limits[2]:.0f}°…{limits[3]:.0f}°'
            names.addWidget(label(limit_text, 9, TOKENS['muted']))
            row.addLayout(names, 9)
            actual = label('0.0°', 12, mono=True)
            self.joint_angle_labels.append(actual)
            row.addWidget(actual, 7)
            target = QDoubleSpinBox()
            target.setRange(limits[2], limits[3])
            target.setDecimals(1)
            target.setSingleStep(1)
            target.setSuffix('°')
            target.setButtonSymbols(QAbstractSpinBox.NoButtons)
            target.setKeyboardTracking(False)
            target.setMinimumWidth(63)
            target.setMaximumWidth(82)
            target.setToolTip(f'J{index + 1} target · edits do not command motion')
            target.valueChanged.connect(lambda value, idx=index: self._target_edited(idx, value))
            self.joint_spinboxes.append(target)
            row.addWidget(target, 8)
            for direction in (-1, 1):
                jog = button('−' if direction < 0 else '+')
                jog.setFixedSize(31, 38)
                jog.setStyleSheet('font-size:17px;padding:0;')
                jog.setAutoRepeat(True)
                jog.setAutoRepeatDelay(400)
                jog.setAutoRepeatInterval(180)
                jog.pressed.connect(lambda idx=index, sign=direction: self._micro_step_joint(idx, sign))
                jog.released.connect(self._release_jog)
                self.jog_buttons.append(jog)
                row.addWidget(jog)
            row_box.addLayout(row)
            bar = QtWidgets.QProgressBar()
            bar.setRange(0, 1000)
            bar.setTextVisible(False)
            bar.setFixedHeight(3)
            bar.setStyleSheet('QProgressBar {border:0;background:#eef2f4;border-radius:1px;} QProgressBar::chunk {background:#1476a5;border-radius:1px;}')
            bar.setToolTip(f'J{index + 1} operating limits: {limits[2]:.0f}° … {limits[3]:.0f}°')
            self.joint_bars.append(bar)
            row_box.addWidget(bar)
            box.addWidget(joint_row)
        box.addStretch()
        return scroll_content(content)

    def _build_cartesian_controls(self):
        content = QWidget()
        box = QVBoxLayout(content)
        box.setContentsMargins(0, 4, 0, 0)
        box.setSpacing(12)
        box.addWidget(label('TARGET TCP COORDINATES', 10, TOKENS['muted'], True))
        grid = QGridLayout()
        grid.setColumnStretch(1, 1)
        self.cartesian_inputs = []
        for i, axis in enumerate(('X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw')):
            spin = QDoubleSpinBox()
            spin.setRange(-2500 if i < 3 else -180, 2500 if i < 3 else 180)
            spin.setDecimals(2)
            spin.setSuffix(' mm' if i < 3 else '°')
            spin.setKeyboardTracking(False)
            spin.setButtonSymbols(QAbstractSpinBox.NoButtons)
            grid.addWidget(label(axis, 12), i, 0)
            grid.addWidget(spin, i, 1)
            spin.valueChanged.connect(self._on_cartesian_input_changed)
            self.cartesian_inputs.append(spin)
        self.sp_x, self.sp_y, self.sp_z = self.cartesian_inputs[:3]
        box.addLayout(grid)
        self.chk_orientation = QCheckBox('Constrain Roll / Pitch / Yaw')
        self.chk_orientation.setChecked(True)
        self.chk_orientation.toggled.connect(self._on_cartesian_input_changed)
        box.addWidget(self.chk_orientation)
        box.addWidget(button('Sync current TCP', self._sync_target_from_current))
        step_row = QHBoxLayout()
        step_row.addWidget(label('Cartesian step', 11, TOKENS['muted']))
        self.cmb_jog_step = QComboBox()
        self.cmb_jog_step.addItems(['1 mm', '5 mm', '10 mm', '50 mm'])
        step_row.addWidget(self.cmb_jog_step)
        box.addLayout(step_row)
        jog_grid = QGridLayout()
        for i, axis in enumerate(('X', 'Y', 'Z')):
            for col, sign in enumerate((-1, 1)):
                jog_grid.addWidget(button(('−' if sign < 0 else '+') + axis,
                    lambda checked=False, a=axis, d=sign: self._jog_cartesian(a, d)), i, col)
        box.addLayout(jog_grid)
        self.lbl_ik_status = label('IK Solver Ready', 11, TOKENS['muted'])
        self.lbl_ik_status.setWordWrap(True)
        box.addWidget(self.lbl_ik_status)
        self.btn_solve_ik = button('Solve IK → load target', self._execute_ik_move, 'primary')
        box.addWidget(self.btn_solve_ik)
        box.addStretch()
        return scroll_content(content)

    def _on_cartesian_input_changed(self):
        current = self.current_angles()
        if current is None:
            current = self.sim_angles
        target_pos = [self.cartesian_inputs[i].value() for i in range(3)]
        target_rpy = [self.cartesian_inputs[i].value() for i in range(3, 6)] if self.chk_orientation.isChecked() else None
        try:
            result = inverse_kinematics(target_pos, target_rpy, current)
            if result['success']:
                self.lbl_ik_status.setText(f"✓ Solvable · Error {result['pos_error_mm']:.3f} mm"
                                           + (f" · Rot {result['rot_error_deg']:.2f}°" if target_rpy else ''))
                self.lbl_ik_status.setStyleSheet(f'font-size:11px;color:{TOKENS["ready"]};')
            else:
                self.lbl_ik_status.setText(f"⚠ Out of reach · Min error {result['pos_error_mm']:.1f} mm")
                self.lbl_ik_status.setStyleSheet(f'font-size:11px;color:{TOKENS["danger"]};')
        except Exception:
            pass

    def _set_tab(self, index):
        self.controls.setCurrentIndex(index)
        for i, tab in enumerate(self._inspector_tabs):
            tab.setChecked(i == index)
        if index == 1 and self._cartesian_waypoints is None:
            angles = self.current_angles()
            if angles is not None:
                position, rpy = forward_kinematics(angles)
                for spin, value in zip(self.cartesian_inputs, position + rpy):
                    blocked = QtCore.QSignalBlocker(spin)
                    spin.setValue(value)
                    del blocked
                self._on_cartesian_input_changed()

    def _build_weld_controls(self):
        content = QWidget()
        box = QVBoxLayout(content)
        box.setContentsMargins(0, 6, 0, 0)
        box.setSpacing(8)
        box.addWidget(label('1. HAND-GUIDING (FREE-DRIVE)', 10, TOKENS['muted'], True))
        fd_row = QHBoxLayout()
        self.btn_fd_inspector = button('Lepas Rem (Free-Drive)', self.toggle_free_drive)
        self.btn_fd_inspector.setCheckable(True)
        self.btn_fd_inspector.setEnabled(False)
        fd_row.addWidget(self.btn_fd_inspector)
        box.addLayout(fd_row)
        weld_card = frame('jointRow')
        wbox = QVBoxLayout(weld_card)
        wbox.setContentsMargins(8, 7, 8, 7)
        wbox.setSpacing(6)
        wbox.addWidget(label('WELDING RELAY CONTROL (J6 · DO1)', 10, TOKENS['muted'], True))
        self.chk_weld_enable = QCheckBox('Aktifkan Las (P2→P3 & Manual)')
        self.chk_weld_enable.setChecked(False)
        self.chk_weld_enable.setStyleSheet('QCheckBox {font-size:11px;font-weight:600;color:#17252d;spacing:6px;}')
        self.chk_weld_enable.setToolTip(
            'Centang untuk mengaktifkan output relay las di J6 CN2 Pin 13/14\n'
            '(DO1A=+24V, DO1B→Relay Pin 7, NO).\n'
            'Tidak dicentang = mode Dry-Run aman (relay las selalu OFF).'
        )
        self.chk_weld_enable.toggled.connect(self._on_weld_arm_toggled)
        wbox.addWidget(self.chk_weld_enable)
        self.btn_manual_weld = button('Las Manual: OFF', self.toggle_manual_weld)
        self.btn_manual_weld.setCheckable(True)
        self.btn_manual_weld.setEnabled(False)
        self.btn_manual_weld.setToolTip('Uji / kontrol ON-OFF relay las J6 (DO1) secara manual saat "Aktifkan Las" dicentang.')
        wbox.addWidget(self.btn_manual_weld)
        self.lbl_weld_io = label('DO2 Brake: LOCKED  ·  J6 DO1 Weld: DRY-RUN (OFF)', 11, TOKENS['muted'], mono=True)
        self.lbl_weld_io.setWordWrap(True)
        wbox.addWidget(self.lbl_weld_io)
        box.addWidget(weld_card)
        box.addWidget(divider())
        box.addWidget(label('2. 4-POINT WELDING PATH', 10, TOKENS['muted'], True))
        titles = (
            'P1 · Titik Awal (Las OFF)',
            'P2 · Mulai Las (Las ON)',
            'P3 · Akhir Las (Las OFF)',
            'P4 · Titik Kembali (Las OFF)',
        )
        self.weld_point_labels = []
        self.weld_capture_buttons = []
        self.weld_load_buttons = []
        for idx, heading in enumerate(titles):
            card = frame('jointRow')
            cbox = QVBoxLayout(card)
            cbox.setContentsMargins(8, 6, 8, 6)
            cbox.setSpacing(4)
            top = QHBoxLayout()
            top.addWidget(label(heading, 11, bold=True), 1)
            btn_cap = button(f'Ambil P{idx + 1}', lambda checked=False, i=idx: self.capture_weld_point(i))
            btn_cap.setStyleSheet('font-size:10px;padding:4px 8px;min-height:14px;')
            btn_load = button('Load', lambda checked=False, i=idx: self.load_weld_point(i))
            btn_load.setStyleSheet('font-size:10px;padding:4px 6px;min-height:14px;')
            btn_load.setEnabled(False)
            top.addWidget(btn_cap)
            top.addWidget(btn_load)
            cbox.addLayout(top)
            coords_lbl = label('Belum direkam', 10, TOKENS['muted'], mono=True)
            coords_lbl.setWordWrap(True)
            cbox.addWidget(coords_lbl)
            self.weld_point_labels.append(coords_lbl)
            self.weld_capture_buttons.append(btn_cap)
            self.weld_load_buttons.append(btn_load)
            box.addWidget(card)
        param_grid = QGridLayout()
        param_grid.addWidget(label('RPM Las (P2→P3)', 11), 0, 0)
        self.sp_weld_rpm = QDoubleSpinBox()
        self.sp_weld_rpm.setRange(1, 500)
        self.sp_weld_rpm.setDecimals(0)
        self.sp_weld_rpm.setValue(15)
        self.sp_weld_rpm.setSuffix(' RPM')
        self.sp_weld_rpm.setButtonSymbols(QAbstractSpinBox.NoButtons)
        param_grid.addWidget(self.sp_weld_rpm, 0, 1)
        param_grid.addWidget(label('Jeda Las ON (P2)', 11), 1, 0)
        self.sp_weld_dwell = QDoubleSpinBox()
        self.sp_weld_dwell.setRange(0.0, 30.0)
        self.sp_weld_dwell.setDecimals(1)
        self.sp_weld_dwell.setSingleStep(0.1)
        self.sp_weld_dwell.setValue(0.5)
        self.sp_weld_dwell.setSuffix(' s')
        self.sp_weld_dwell.setButtonSymbols(QAbstractSpinBox.NoButtons)
        param_grid.addWidget(self.sp_weld_dwell, 1, 1)
        param_grid.addWidget(label('Jeda Las OFF (P3)', 11), 2, 0)
        self.sp_weld_off_dwell = QDoubleSpinBox()
        self.sp_weld_off_dwell.setRange(0.0, 30.0)
        self.sp_weld_off_dwell.setDecimals(1)
        self.sp_weld_off_dwell.setSingleStep(0.1)
        self.sp_weld_off_dwell.setValue(0.2)
        self.sp_weld_off_dwell.setSuffix(' s')
        self.sp_weld_off_dwell.setButtonSymbols(QAbstractSpinBox.NoButtons)
        param_grid.addWidget(self.sp_weld_off_dwell, 2, 1)
        box.addLayout(param_grid)
        actions = QHBoxLayout()
        self.btn_clear_weld_pts = button('Reset 4 Titik', self.clear_weld_points)
        self.btn_clear_weld_pts.setStyleSheet('font-size:11px;padding:6px 8px;')
        self.btn_preview_weld = button('Preview 4-Pt', self.preview_weld_sequence)
        self.btn_preview_weld.setStyleSheet('font-size:11px;padding:6px 8px;')
        self.btn_preview_weld.setEnabled(False)
        actions.addWidget(self.btn_clear_weld_pts)
        actions.addWidget(self.btn_preview_weld)
        box.addLayout(actions)
        self.btn_run_weld_inspector = button('Jalankan Siklus 4 Titik', self.start_weld_sequence, 'primary')
        self.btn_run_weld_inspector.setEnabled(False)
        box.addWidget(self.btn_run_weld_inspector)
        box.addStretch()
        return scroll_content(content)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if not hasattr(self, 'joint_rows'):
            return
        compact = self.height() < 700
        self.inspector_layout.setSpacing(8 if compact else 10)
        for joint_row in self.joint_rows:
            joint_row.setFixedHeight(46 if compact else 68)
            joint_row.layout().setContentsMargins(9, 2 if compact else 6, 9, 2 if compact else 5)
        for jog in self.jog_buttons:
            jog.setFixedHeight(28 if compact else 38)
        if hasattr(self, 'joint_bars'):
            for bar in self.joint_bars:
                bar.setVisible(not compact)

    def set_robot_mode(self, enabled):
        self.stop_motion('mode_change')
        self.robot_mode = enabled
        self._live_target_initialized = False
        self.motion_type.setText('EtherCAT Servo Profile Position (PP)' if enabled else '6-Axis Synchronous Motion Profile')
        self._feedback('Robot Mode · Connect controller to read live encoders.' if enabled else 'Simulation Mode · Ready')
        self.update_data()

    def current_angles(self):
        if self.robot_mode:
            if not self.backend.is_online or self.backend.slave_count == 0:
                return None
            axes = self.backend.get_axes()
            active_axes = axes[:self.backend.slave_count]
            if not all(a.referenced for a in active_axes):
                return None
            angles = []
            for i in range(6):
                if i < self.backend.slave_count:
                    angles.append(axes[i].out_deg)
                else:
                    angles.append(self.sim_angles[i])
            return angles
        return list(self.sim_angles)

    def target_angles(self):
        return list(self._target_values)

    def _target_edited(self, index, value):
        self._cartesian_waypoints = None
        self._cartesian_plan_start = None
        self._cartesian_plan_target = None
        self._target_linear_preferred = False
        self._target_values[index] = value
        if self.preview_timer.isActive():
            self.stop_preview()
        self.target_name = 'Joint target'
        self.lbl_target_name.setText(self.target_name)

    def load_target(self, pose, preview=False, preserve_cartesian_path=False):
        pose = validate_pose(pose)
        self.stop_preview()
        if not preserve_cartesian_path:
            self._cartesian_waypoints = None
            self._cartesian_plan_start = None
            self._cartesian_plan_target = None
        self._target_linear_preferred = pose['name'] not in ('Joint target', 'Titik Nol (Home)')
        self._target_values = list(pose['angles'])
        for spin, angle in zip(self.joint_spinboxes, pose['angles']):
            blocked = QtCore.QSignalBlocker(spin)
            spin.setValue(angle)
            del blocked
        self.target_name = pose['name']
        self.lbl_target_name.setText(self.target_name)
        self._feedback(f"Target '{self.target_name}' loaded. Review before execution.")
        if preview:
            self.start_preview()

    def _sync_target_from_current(self):
        angles = self.current_angles()
        if angles is None:
            return self._feedback('Current TCP needs six referenced encoder positions.')
        position, rpy = forward_kinematics(angles)
        for spin, value in zip(self.cartesian_inputs, position + rpy):
            spin.setValue(value)

    def _jog_cartesian(self, axis, direction):
        if self._cartesian_waypoints is None:
            angles = self.current_angles()
            if angles is not None:
                position, rpy = forward_kinematics(angles)
                for sp, value in zip(self.cartesian_inputs, position + rpy):
                    blocked = QtCore.QSignalBlocker(sp)
                    sp.setValue(value)
                    del blocked
        index = 'XYZ'.index(axis)
        spin = self.cartesian_inputs[index]
        spin.setValue(spin.value() + direction * float(self.cmb_jog_step.currentText().split()[0]))
        self._execute_ik_move()

    def _execute_ik_move(self):
        current = self.current_angles()
        if current is None:
            return self._feedback('IK requires referenced feedback in Robot mode.')
        target_xyz = [spin.value() for spin in self.cartesian_inputs[:3]]
        target_rpy = [spin.value() for spin in self.cartesian_inputs[3:]] if self.chk_orientation.isChecked() else None
        result = plan_linear_cartesian_path(
            current, target_xyz, target_rpy, step_mm=2.5, max_steps=400, pos_tol_mm=0.01, rot_tol_deg=0.02,
            tool_offset_mm=WELD_TORCH_TIP_OFFSET_MM if target_rpy is not None else None,
        )
        if not result['success']:
            self._cartesian_waypoints = None
            self._cartesian_plan_start = None
            self._cartesian_plan_target = None
            hint = ' (lepas centang Constrain Roll/Pitch/Yaw bila di batas jangkauan)' if target_rpy is not None else ''
            return self._feedback(
                f"Linear IK did not converge (step {result.get('failed_step', 1)}/{result.get('steps', 1)}) · "
                f"position {result['pos_error_mm']:.3f} mm · rotation {result['rot_error_deg']:.3f}°{hint}",
                True,
            )
        self._cartesian_waypoints = result['waypoints']
        self._cartesian_plan_start = list(current)
        self._cartesian_plan_target = (list(target_xyz), None if target_rpy is None else list(target_rpy))
        self.load_target({'name': 'Cartesian target', 'angles': result['q_deg']}, preserve_cartesian_path=True)
        self._feedback(
            f"Linear IK solved ({result['steps']} pts) · error {result['pos_error_mm']:.4f} mm · target ready for review."
        )

    def _micro_step_joint(self, index, direction):
        self.stop_preview()
        if self.robot_mode:
            if self.backend.step_deg(index + 1, direction, self.slider_rpm.value()):
                self._jogging_axis = index + 1
            else:
                self._feedback(self.backend.last_error, True)
        else:
            limits = JOINT_LIMITS[index]
            self.sim_angles[index] = max(limits[2], min(limits[3], self.sim_angles[index] + direction))
            self.joint_spinboxes[index].setValue(self.sim_angles[index])
            self.update_data()

    def _release_jog(self):
        if self._jogging_axis is not None:
            self.backend.halt(self._jogging_axis, source='jog_release')
            self._jogging_axis = None

    def _on_speed_slider_changed(self, value):
        self.lbl_rpm_val.setText(f'{value} RPM')
        self.backend.set_rpm(value)

    SIM_SPEED_SCALE = 120.0

    def _step_physical_angles(self, current, target, rpm, dt):
        """Step each axis proportionally to rpm / gear_ratio so RPM changes are responsive and accurate."""
        rpm_val = max(1.0, float(rpm))
        next_angles = []
        max_rem_s = 0.0
        max_used_s = 0.0
        all_reached = True
        for i in range(6):
            deg_per_sec = (self.SIM_SPEED_SCALE * rpm_val) / GEAR_RATIOS[i]
            diff = target[i] - current[i]
            dist = abs(diff)
            if dist <= 1e-5:
                next_angles.append(float(target[i]))
            else:
                need_s = dist / deg_per_sec
                step = deg_per_sec * dt
                if dist <= step:
                    next_angles.append(float(target[i]))
                    if need_s > max_used_s:
                        max_used_s = need_s
                else:
                    all_reached = False
                    next_angles.append(current[i] + (step if diff > 0 else -step))
                    max_used_s = dt
                    rem = (dist - step) / deg_per_sec
                    if rem > max_rem_s:
                        max_rem_s = rem
        return next_angles, all_reached, max_rem_s, max_used_s

    def _estimate_move_seconds(self, start_angles, target_angles, rpm):
        rpm_val = max(1.0, float(rpm))
        max_s = 0.0
        for i in range(6):
            deg_per_sec = (self.SIM_SPEED_SCALE * rpm_val) / GEAR_RATIOS[i]
            rem = abs(target_angles[i] - start_angles[i]) / deg_per_sec
            if rem > max_s:
                max_s = rem
        return max_s

    def _step_synchronized_angles(self, current, target, rpm, dt):
        """Step all 6 joints synchronously so they finish a linear Cartesian segment together."""
        seg_s = self._estimate_move_seconds(current, target, rpm)
        if seg_s <= 1e-6:
            return list(target), True, 0.0, 0.0
        if dt >= seg_s:
            return list(target), True, 0.0, seg_s
        frac = dt / seg_s
        next_angles = [current[i] + frac * (target[i] - current[i]) for i in range(6)]
        return next_angles, False, seg_s - dt, dt

    def _estimate_path_seconds(self, start_angles, waypoints, rpm):
        total = 0.0
        prev = start_angles
        for wp in waypoints:
            total += self._estimate_move_seconds(prev, wp, rpm)
            prev = wp
        return total

    def start_preview(self):
        current = self.current_angles()
        if current is None:
            return self._feedback('Set the URDF reference before previewing measured motion.')
        self.robot_3d.clear_trail()
        self._weld_preview_active = False
        self._sim_weld_active = False
        self._preview_from = list(current)
        self._preview_current = list(current)
        self._preview_to = self.target_angles()
        if self._cartesian_waypoints:
            self._preview_waypoints = list(self._cartesian_waypoints)
        elif self._target_linear_preferred:
            planned = self._plan_weld_segment(self._preview_from, self._preview_to, force_linear=False, step_mm=2.5)
            self._preview_waypoints = planned if len(planned) > 1 else []
        else:
            self._preview_waypoints = []
        self._preview_wp_idx = 0
        now = time.monotonic()
        self._preview_start = now
        self._preview_last_tick = now
        self._preview_sim_elapsed = 0.0
        self.preview_timer.start()
        self.btn_execute.setEnabled(False)
        if self._preview_waypoints:
            est_s = self._estimate_path_seconds(self._preview_from, self._preview_waypoints, self.slider_rpm.value())
            self._feedback(f'Linear Cartesian preview @ {self.slider_rpm.value()} RPM · {len(self._preview_waypoints)} pts · est. {est_s:.1f}s (model only).')
        else:
            est_s = self._estimate_move_seconds(self._preview_from, self._preview_to, self.slider_rpm.value())
            self._feedback(f'Preview running @ {self.slider_rpm.value()} RPM · est. {est_s:.1f}s (model only).')

    def _plan_weld_segment(self, start_q, end_q, force_linear=False, step_mm=2.5):
        """Return dense linear Cartesian waypoints keeping the physical welding torch tip razor-straight."""
        moving_joints = sum(abs(end_q[i] - start_q[i]) > 1e-3 for i in range(6))
        if not force_linear and moving_joints <= 1:
            return [list(end_q)]
        p1, r1 = forward_kinematics(end_q)
        for rpy_arg, tool_arg in ((r1, WELD_TORCH_TIP_OFFSET_MM), (r1, None), (None, None)):
            plan = plan_linear_cartesian_path(
                start_q, p1, rpy_arg, step_mm=step_mm, max_steps=400,
                pos_tol_mm=0.01, rot_tol_deg=0.02, tool_offset_mm=tool_arg,
            )
            if plan['success'] and plan['waypoints']:
                wps = [list(wp) for wp in plan['waypoints']]
                if all(abs(wps[-1][i] - end_q[i]) <= 1.0 for i in range(6)):
                    wps[-1] = list(end_q)
                return wps
        return [list(end_q)]

    def _step_segment_path(self, current, path, wp_idx, rpm, dt):
        """Advance along a single-point (MoveJ) or multi-point (MoveL) segment."""
        if len(path) <= 1:
            nxt, done, rem_s, used_s = self._step_physical_angles(current, path[0], rpm, dt)
            return nxt, (1 if done else 0), done, rem_s, used_s
        rem_dt = dt
        cur = list(current)
        idx = wp_idx
        used_total = 0.0
        done = False
        while idx < len(path):
            cur, wp_done, _, used_s = self._step_synchronized_angles(cur, path[idx], rpm, rem_dt)
            used_total += used_s
            if wp_done:
                idx += 1
                rem_dt = max(0.0, rem_dt - used_s)
                if idx >= len(path):
                    done = True
                    break
                if rem_dt <= 1e-6:
                    break
            else:
                break
        rem_s = self._estimate_path_seconds(cur, path[idx:], rpm) if not done else 0.0
        return cur, idx, done, rem_s, used_total

    def _animate_preview(self):
        if self._preview_start is None:
            return
        now = time.monotonic()
        if self._preview_last_tick is None:
            self._preview_last_tick = self._preview_start
        wall_elapsed = max(0.0, now - self._preview_start)
        dt = max(0.0, now - self._preview_last_tick, wall_elapsed - self._preview_sim_elapsed)
        self._preview_last_tick = now
        self._preview_sim_elapsed += dt

        if self._weld_preview_active:
            p1, p2, p3, p4 = self.weld_points
            paths = self._weld_preview_paths if len(self._weld_preview_paths) == 4 else [[p1], [p2], [p3], [p4]]
            travel_rpm = self.slider_rpm.value()
            weld_rpm = int(self.sp_weld_rpm.value())
            dwell_on_s = float(self.sp_weld_dwell.value())
            dwell_off_s = float(self.sp_weld_off_dwell.value())
            weld_armed = self.chk_weld_enable.isChecked()
            rem_dt = dt
            source_txt = 'SIMULASI 4 TITIK'
            for _ in range(12):
                if self._weld_preview_stage == 0:
                    self._sim_weld_active = False
                    self._preview_current, self._weld_preview_wp_idx, done, rem_s, used_s = self._step_segment_path(
                        self._preview_current, paths[0], self._weld_preview_wp_idx, travel_rpm, rem_dt)
                    source_txt = f'SIMULASI [1/4] MENUJU P1 · {travel_rpm} RPM · LAS OFF ({rem_s:.1f}s)'
                    self._feedback(f'Simulasi Las [1/4]: Bergerak ke P1 @ {travel_rpm} RPM · Las OFF (sisa {rem_s:.1f}s)…')
                    if done:
                        self._weld_preview_stage = 1
                        self._weld_preview_wp_idx = 0
                        rem_dt = max(0.0, rem_dt - used_s)
                    else:
                        break
                elif self._weld_preview_stage == 1:
                    self._sim_weld_active = False
                    self._preview_current, self._weld_preview_wp_idx, done, rem_s, used_s = self._step_segment_path(
                        self._preview_current, paths[1], self._weld_preview_wp_idx, travel_rpm, rem_dt)
                    source_txt = f'SIMULASI [2/4] P1→P2 · {travel_rpm} RPM · LAS OFF ({rem_s:.1f}s)'
                    self._feedback(f'Simulasi Las [2/4]: Bergerak P1→P2 @ {travel_rpm} RPM · Las OFF (sisa {rem_s:.1f}s)…')
                    if done:
                        self._weld_preview_stage = 2
                        self._weld_preview_wp_idx = 0
                        self._weld_preview_dwell_elapsed = 0.0
                        self._sim_weld_active = weld_armed
                        rem_dt = max(0.0, rem_dt - used_s)
                    else:
                        break
                elif self._weld_preview_stage == 2:
                    self._sim_weld_active = weld_armed
                    need_s = max(0.0, dwell_on_s - self._weld_preview_dwell_elapsed)
                    if rem_dt >= need_s:
                        self._weld_preview_dwell_elapsed = dwell_on_s
                        rem_dt -= need_s
                        self._weld_preview_stage = 3
                        self._weld_preview_wp_idx = 0
                    else:
                        self._weld_preview_dwell_elapsed += rem_dt
                        rem_dt = 0.0
                        left_s = max(0.0, dwell_on_s - self._weld_preview_dwell_elapsed)
                        if weld_armed:
                            source_txt = f'SIMULASI [2/4] DI P2 · RELAY LAS ON · JEDA {left_s:.1f}s / {dwell_on_s:.1f}s'
                            self._feedback(f'Simulasi Las [2/4]: Sampai di P2 → RELAY LAS HIDUP (J6 DO1 ON), tunggu jeda {left_s:.1f}s…')
                        else:
                            source_txt = f'SIMULASI [2/4] DI P2 · DRY-RUN (LAS OFF) · JEDA {left_s:.1f}s / {dwell_on_s:.1f}s'
                            self._feedback(f'Simulasi Dry-Run [2/4]: Sampai di P2 → LAS OFF (Dry-Run), tunggu jeda {left_s:.1f}s…')
                        break
                elif self._weld_preview_stage == 3:
                    self._sim_weld_active = weld_armed
                    self._preview_current, self._weld_preview_wp_idx, done, rem_s, used_s = self._step_segment_path(
                        self._preview_current, paths[2], self._weld_preview_wp_idx, weld_rpm, rem_dt)
                    weld_tag = 'LAS ON' if weld_armed else 'DRY-RUN (LAS OFF)'
                    source_txt = f'SIMULASI [3/4] P2→P3 · {weld_rpm} RPM · {weld_tag} ({rem_s:.1f}s)'
                    self._feedback(f'Simulasi [3/4]: Bergerak lurus P2→P3 @ {weld_rpm} RPM · {weld_tag} (sisa {rem_s:.1f}s)…')
                    if done:
                        self._weld_preview_stage = 4
                        self._weld_preview_wp_idx = 0
                        self._weld_preview_dwell_elapsed = 0.0
                        self._sim_weld_active = False
                        rem_dt = max(0.0, rem_dt - used_s)
                    else:
                        break
                elif self._weld_preview_stage == 4:
                    self._sim_weld_active = False
                    need_s = max(0.0, dwell_off_s - self._weld_preview_dwell_elapsed)
                    if rem_dt >= need_s:
                        self._weld_preview_dwell_elapsed = dwell_off_s
                        rem_dt -= need_s
                        self._weld_preview_stage = 5
                        self._weld_preview_wp_idx = 0
                    else:
                        self._weld_preview_dwell_elapsed += rem_dt
                        rem_dt = 0.0
                        left_s = max(0.0, dwell_off_s - self._weld_preview_dwell_elapsed)
                        tag = 'RELAY LAS OFF' if weld_armed else 'DRY-RUN (LAS OFF)'
                        source_txt = f'SIMULASI [3/4] DI P3 · {tag} · JEDA {left_s:.1f}s / {dwell_off_s:.1f}s'
                        self._feedback(f'Simulasi [3/4]: Sampai di P3 → {tag}, tunggu jeda {left_s:.1f}s…')
                        break
                elif self._weld_preview_stage == 5:
                    self._sim_weld_active = False
                    self._preview_current, self._weld_preview_wp_idx, done, rem_s, used_s = self._step_segment_path(
                        self._preview_current, paths[3], self._weld_preview_wp_idx, travel_rpm, rem_dt)
                    source_txt = f'SIMULASI [4/4] KEMBALI P3→P4 · {travel_rpm} RPM · LAS OFF ({rem_s:.1f}s)'
                    self._feedback(f'Simulasi Las [4/4]: Kembali P3→P4 @ {travel_rpm} RPM · Las OFF (sisa {rem_s:.1f}s)…')
                    if done:
                        self.robot_3d.set_source('SIMULASI 4 TITIK SELESAI · LAS OFF')
                        self.robot_3d.update_joints(self._preview_current, record_trail=True)
                        if not self.robot_mode:
                            self.sim_angles = list(self._preview_current)
                        self.stop_preview()
                        self.update_data()
                        mode_note = 'P1 → P2 Las ON → P3 Las OFF → P4' if weld_armed else 'Dry-Run (Las OFF): P1 → P2 → P3 → P4'
                        self._feedback(f'Preview 4 titik selesai di P4 ({mode_note}).')
                        return
                    break
            self.robot_3d.set_source(source_txt)
            self.robot_3d.update_joints(self._preview_current, record_trail=True)
            if not self.robot_mode:
                self.sim_angles = list(self._preview_current)
            self.update_data()
            return

        rpm = self.slider_rpm.value()
        if self._preview_waypoints:
            rem_dt = dt
            done = False
            while self._preview_wp_idx < len(self._preview_waypoints):
                wp = self._preview_waypoints[self._preview_wp_idx]
                self._preview_current, wp_done, _, used_s = self._step_synchronized_angles(
                    self._preview_current, wp, rpm, rem_dt)
                if wp_done:
                    self._preview_wp_idx += 1
                    rem_dt = max(0.0, rem_dt - used_s)
                    if self._preview_wp_idx >= len(self._preview_waypoints):
                        done = True
                        break
                    if rem_dt <= 1e-6:
                        break
                else:
                    break
            rem_s = self._estimate_path_seconds(
                self._preview_current, self._preview_waypoints[self._preview_wp_idx:], rpm) if not done else 0.0
            self.robot_3d.set_source(f'LINEAR CARTESIAN PREVIEW · {rpm} RPM ({rem_s:.1f}s)')
        else:
            self._preview_current, done, rem_s, _ = self._step_physical_angles(
                self._preview_current, self._preview_to, rpm, dt)
            self.robot_3d.set_source(f'MOTION PREVIEW · {rpm} RPM ({rem_s:.1f}s)')
        self.robot_3d.update_joints(self._preview_current, record_trail=True)
        if not self.robot_mode:
            self.sim_angles = list(self._preview_current)
        self.update_data()
        if done:
            self.stop_preview()
            self.update_data()
            self._feedback('Preview complete · physical robot has not moved.')

    def stop_preview(self):
        self.preview_timer.stop()
        self._preview_start = None
        self._preview_last_tick = None
        self._preview_sim_elapsed = 0.0
        self._preview_waypoints = []
        self._preview_wp_idx = 0
        self._weld_preview_active = False
        self._sim_weld_active = False

    def toggle_free_drive(self):
        if not self.robot_mode:
            self.btn_free_drive.setChecked(False)
            self.btn_fd_inspector.setChecked(False)
            return self._feedback('Free-Drive hanya untuk Robot mode (tarik fisik arm saat rem DO2 lepas).', True)
        if self._weld_seq_active:
            return self._feedback('Hentikan siklus 4 titik terlebih dahulu sebelum Free-Drive.', True)
        want_enable = not self.backend.free_drive_active
        if self.backend.set_free_drive(want_enable):
            msg = ('Free-Drive AKTIF: rem DO2 terlepas & torsi 0%. Silakan tarik arm ke P1–P4 lalu klik Ambil.'
                   if want_enable else 'Free-Drive NONAKTIF: posisi arm dikunci kembali.')
            self._feedback(msg)
            self.update_data()
        else:
            self._feedback(self.backend.last_error, True)
            self.update_data()

    def capture_weld_point(self, index):
        if not 0 <= index < 4:
            return False
        angles = self.current_angles()
        if angles is None:
            self._feedback('Connect dan Set URDF zero terlebih dahulu untuk mengambil titik dari encoder.', True)
            return False
        self.weld_points[index] = list(angles)
        active_cnt = self.backend.slave_count if (self.robot_mode and self.backend.slave_count > 0) else 6
        summary = '  '.join(f'J{i + 1}:{angles[i]:.1f}°' for i in range(active_cnt))
        self.weld_point_labels[index].setText(summary)
        self.weld_load_buttons[index].setEnabled(True)
        role = ('Titik Awal (Las OFF)', 'Mulai Las (Las ON)', 'Akhir Las (Las OFF)', 'Titik Kembali (Las OFF)')[index]
        self._feedback(f'P{index + 1} ({role}) terekam: {summary}')
        self.update_data()
        return True

    def load_weld_point(self, index):
        if not 0 <= index < 4 or self.weld_points[index] is None:
            return False
        self.load_target({'name': f'Weld P{index + 1}', 'angles': self.weld_points[index]})
        return True

    def clear_weld_points(self):
        self.weld_points = [None, None, None, None]
        for lbl, btn in zip(self.weld_point_labels, self.weld_load_buttons):
            lbl.setText('Belum direkam')
            btn.setEnabled(False)
        self._feedback('Keempat titik las (P1–P4) direset.')
        self.update_data()

    def all_weld_points_ready(self):
        return all(pt is not None for pt in self.weld_points)

    def preview_weld_sequence(self):
        if not self.all_weld_points_ready():
            return self._feedback('Ambil lengkap 4 titik (P1, P2, P3, P4) terlebih dahulu.', True)
        current = self.current_angles()
        if current is None:
            return self._feedback('Set URDF zero terlebih dahulu sebelum preview.', True)
        self.robot_3d.clear_trail()
        self._preview_current = list(current)
        p1, p2, p3, p4 = self.weld_points
        self._weld_preview_paths = [
            self._plan_weld_segment(current, p1, force_linear=False, step_mm=2.5),
            self._plan_weld_segment(p1, p2, force_linear=False, step_mm=2.5),
            self._plan_weld_segment(p2, p3, force_linear=True, step_mm=2.5),
            self._plan_weld_segment(p3, p4, force_linear=False, step_mm=2.5),
        ]
        self._weld_preview_wp_idx = 0
        self._weld_preview_active = True
        self._weld_preview_stage = 0
        self._weld_preview_dwell_elapsed = 0.0
        self._sim_weld_active = False
        now = time.monotonic()
        self._preview_start = now
        self._preview_last_tick = now
        self._preview_sim_elapsed = 0.0
        self.preview_timer.start()
        self._feedback(
            f'Simulasi 4 titik berjalan (Travel {self.slider_rpm.value()} RPM · Las {int(self.sp_weld_rpm.value())} RPM · Jeda {self.sp_weld_dwell.value():.1f}s).'
        )

    def _on_weld_arm_toggled(self, checked):
        if not checked:
            self._sim_weld_active = False
            if self.robot_mode and self.backend.weld_active:
                self.backend.set_weld(False)
            self._feedback('Mode Dry-Run: Las NONAKTIF (J6 DO1 dikunci OFF).')
        else:
            self._feedback('Mode Las ARMED: J6 DO1 siap menyala saat P2→P3 atau tombol Las Manual.')
        self.update_data()

    def toggle_manual_weld(self):
        if not self.chk_weld_enable.isChecked():
            self.update_data()
            return self._feedback('Centang "Aktifkan Las" terlebih dahulu sebelum menguji Las Manual.', True)
        if self._weld_seq_active or self._linear_seq_active or self.preview_timer.isActive():
            self.update_data()
            return self._feedback('Hentikan siklus gerak terlebih dahulu sebelum kontrol Las Manual.', True)
        if not self.robot_mode:
            self._sim_weld_active = not self._sim_weld_active
            self._feedback(
                'Simulasi Las Manual: ON (J6 DO1 24V aktif).' if self._sim_weld_active
                else 'Simulasi Las Manual: OFF.'
            )
            self.update_data()
            return True
        if self.backend.free_drive_active:
            self.update_data()
            return self._feedback('Matikan Free-Drive terlebih dahulu sebelum menyalakan Las Manual.', True)
        want_on = not self.backend.weld_active
        if self.backend.set_weld(want_on):
            self._feedback(
                'Las Manual ON dikirim ke J6 DO1 (DO1A +24V → DO1B Relay Pin 7).'
                if want_on else 'Las Manual OFF dikirim ke J6 DO1.'
            )
            self.update_data()
            return True
        self._feedback(self.backend.last_error or 'Gagal mengubah status relay las J6 DO1.', True)
        self.update_data()
        return False

    def start_weld_sequence(self):
        if not self.all_weld_points_ready():
            return self._feedback('Ambil lengkap 4 titik (P1, P2, P3, P4) terlebih dahulu.', True)
        if not self.robot_mode:
            return self.preview_weld_sequence()
        if self.preview_timer.isActive():
            self.stop_preview()
        if not self.backend.can_start:
            return self._feedback(self.backend.start_block_reason, True)
        if self.chk_weld_enable.isChecked() and self.backend.slave_count < self.backend.WELD_SLAVE_ID:
            return self._feedback(
                f'Aktifkan Las membutuhkan J6 (Slave {self.backend.WELD_SLAVE_ID}) terhubung, '
                'atau lepas centang Aktifkan Las untuk Dry-Run.',
                True,
            )
        if self.backend.weld_active:
            self.backend.set_weld(False)
        self._weld_seq_active = True
        self._weld_seq_step = 0
        self._weld_seq_request_id = 0
        self._weld_seq_dwell_until = 0.0
        self._weld_seq_waiting_start = False
        self._advance_weld_sequence()
        self.update_data()
        return True

    def _command_weld_angles(self, angles, rpm):
        active_targets = {
            i + 1: val for i, val in enumerate(angles)
            if i < self.backend.slave_count
        }
        if not active_targets:
            return False
        expected_req = self.backend._next_request + 1
        if self.backend.start_target(active_targets, int(rpm)):
            self._weld_seq_request_id = expected_req
            self._weld_seq_using_csp = False
            return True
        return False

    def _command_weld_path(self, waypoints, rpm):
        if not waypoints or self.backend.slave_count == 0:
            return False
        expected_req = self.backend._next_request + 1
        if self.backend.start_path(waypoints, int(rpm)):
            self._weld_seq_request_id = expected_req
            self._weld_seq_using_csp = True
            return True
        return False

    def _command_weld_point(self, point_index, rpm):
        return self._command_weld_angles(self.weld_points[point_index], rpm)

    def _weld_angles_reached(self, target, require_target_reached=True):
        if (not self.backend.is_online or self.backend.pending_start is not None
                or self.backend.motion_busy or self.backend.motion_state != 'ACTIVE'):
            return False
        if self.backend.ack_request_id and self._weld_seq_request_id and self.backend.ack_request_id < self._weld_seq_request_id:
            return False
        axes = self.backend.get_axes()
        for i in range(self.backend.slave_count):
            if abs(axes[i].out_deg - target[i]) > 1.0:
                return False
            if require_target_reached and not axes[i].target_reached:
                return False
        return True

    def _weld_angles_near(self, target, tol_deg=3.0):
        """Look-ahead check for intermediate MoveL waypoints so motion blends continuously without stopping."""
        if (not self.backend.is_online or self.backend.pending_start is not None
                or self.backend.motion_state != 'ACTIVE'):
            return False
        axes = self.backend.get_axes()
        for i in range(self.backend.slave_count):
            if abs(axes[i].out_deg - target[i]) > tol_deg:
                return False
        return True

    def _blend_weld_angles(self, angles, rpm):
        active_targets = {
            i + 1: val for i, val in enumerate(angles)
            if i < self.backend.slave_count
        }
        if not active_targets:
            return False
        return self.backend.blend_target(active_targets, int(rpm))

    def _weld_point_reached(self, point_index):
        target = self._weld_hw_waypoints[-1] if self._weld_hw_waypoints else self.weld_points[point_index]
        return self._weld_angles_reached(target, require_target_reached=not self._weld_seq_using_csp)

    def _launch_weld_segment(self, start_q, target_q, rpm, force_linear=False):
        if self.backend.slave_count == 6 and start_q is not None:
            wps = self._plan_weld_segment(start_q, target_q, force_linear=force_linear, step_mm=2.5)
            if len(wps) > 1 or force_linear:
                self._weld_hw_waypoints = wps
                self._weld_hw_wp_idx = len(wps) - 1
                return self._command_weld_path(wps, rpm)
        self._weld_hw_waypoints = [list(target_q)]
        self._weld_hw_wp_idx = 0
        return self._command_weld_angles(target_q, rpm)

    def _advance_weld_sequence(self):
        if not self._weld_seq_active:
            return
        if not self.backend.is_online or self.backend.motion_state == 'FAULT':
            self.backend.set_weld(False)
            self._weld_seq_active = False
            self._feedback(self.backend.last_error or 'Siklus 4 titik dihentikan karena status controller.', True)
            return
        now = time.monotonic()
        travel_rpm = self.slider_rpm.value()
        weld_rpm = int(self.sp_weld_rpm.value())
        dwell_s = float(self.sp_weld_dwell.value())
        dwell_off_s = float(self.sp_weld_off_dwell.value())
        # Step 0 -> launch P1 (Approach, Weld OFF, straight MoveL)
        if self._weld_seq_step == 0:
            self.load_weld_point(0)
            start_q = self.current_angles()
            if not self._launch_weld_segment(start_q, self.weld_points[0], travel_rpm, force_linear=False):
                self._weld_seq_active = False
                self._feedback(self.backend.last_error, True)
                return
            self._weld_seq_step = 1
            self._feedback(f'Siklus Las [1/4]: Bergerak lurus ke Titik 1 (@ {travel_rpm} RPM · Las OFF)…')
        elif self._weld_seq_step == 1:
            if self._weld_point_reached(0):
                self.load_weld_point(1)
                start_q = self.current_angles() or self.weld_points[0]
                if not self._launch_weld_segment(start_q, self.weld_points[1], travel_rpm, force_linear=False):
                    self._weld_seq_active = False
                    self._feedback(self.backend.last_error, True)
                    return
                self._weld_seq_step = 2
                self._feedback(f'Siklus Las [2/4]: Bergerak lurus ke Titik 2 (@ {travel_rpm} RPM · Titik Mulai Las)…')
        elif self._weld_seq_step == 2:
            if self._weld_point_reached(1):
                weld_armed = self.chk_weld_enable.isChecked()
                if weld_armed:
                    if not self.backend.set_weld(True):
                        self._weld_seq_active = False
                        self._feedback(self.backend.last_error, True)
                        return
                    self._feedback(f'Siklus Las [2/4]: Sampai di Titik 2 → RELAY LAS HIDUP (J6 DO1 ON), tunggu {dwell_s:.1f}s…')
                else:
                    if self.backend.weld_active:
                        self.backend.set_weld(False)
                    self._feedback(f'Siklus Dry-Run [2/4]: Sampai di Titik 2 → LAS OFF (Dry-Run), tunggu {dwell_s:.1f}s…')
                self._weld_seq_dwell_until = now + dwell_s
                self._weld_seq_step = 3
        elif self._weld_seq_step == 3:
            if now >= self._weld_seq_dwell_until:
                weld_armed = self.chk_weld_enable.isChecked()
                if not weld_armed and self.backend.weld_active:
                    self.backend.set_weld(False)
                self.load_weld_point(2)
                start_q = self.current_angles() or self.weld_points[1]
                if not self._launch_weld_segment(start_q, self.weld_points[2], weld_rpm, force_linear=True):
                    if self.backend.weld_active:
                        self.backend.set_weld(False)
                    self._weld_seq_active = False
                    self._feedback(self.backend.last_error, True)
                    return
                self._weld_seq_step = 4
                weld_tag = 'LAS ON' if weld_armed else 'DRY-RUN (LAS OFF)'
                self._feedback(
                    f'Siklus [3/4]: Bergerak lurus CSP P2→P3 ({len(self._weld_hw_waypoints)} pts @ {weld_rpm} RPM · {weld_tag})…'
                )
        elif self._weld_seq_step == 4:
            weld_armed = self.chk_weld_enable.isChecked()
            if not weld_armed and self.backend.weld_active:
                self.backend.set_weld(False)
            if self._weld_point_reached(2):
                if self.backend.weld_active:
                    self.backend.set_weld(False)
                self._weld_seq_dwell_until = now + dwell_off_s
                self._weld_seq_step = 5
                end_tag = 'RELAY LAS MATI (J6 DO1 OFF)' if weld_armed else 'DRY-RUN (LAS OFF)'
                self._feedback(f'Siklus [3/4]: Sampai di Titik 3 → {end_tag}, tunggu {dwell_off_s:.1f}s…')
        elif self._weld_seq_step == 5:
            if now >= self._weld_seq_dwell_until:
                self.load_weld_point(3)
                start_q = self.current_angles() or self.weld_points[2]
                if not self._launch_weld_segment(start_q, self.weld_points[3], travel_rpm, force_linear=False):
                    self._weld_seq_active = False
                    self._feedback(self.backend.last_error, True)
                    return
                self._weld_seq_step = 6
                self._feedback(f'Siklus Las [4/4]: Bergerak lurus kembali ke Titik 4 (@ {travel_rpm} RPM · Las OFF)…')
        elif self._weld_seq_step == 6:
            if self._weld_point_reached(3):
                self._weld_seq_active = False
                self._weld_seq_step = 0
                self._feedback('Siklus Las 4 Titik SELESAI di Titik 4 (Las OFF).')

    def go_to_zero(self):
        if self._weld_seq_active:
            return self._feedback('Hentikan siklus 4 titik terlebih dahulu sebelum kembali ke Titik Nol.', True)
        if not self.robot_mode:
            self.load_target({'name': 'Titik Nol (Home)', 'angles': [0.0] * 6})
            self.start_preview()
            return True
        if self.preview_timer.isActive():
            self.stop_preview()
        if not self.backend.can_start:
            return self._feedback(self.backend.start_block_reason, True)
        self.load_target({'name': 'Titik Nol (Home)', 'angles': [0.0] * 6})
        zero_targets = {i + 1: 0.0 for i in range(self.backend.slave_count)}
        if not zero_targets:
            return self._feedback('No connected drives to command.', True)
        if self.backend.start_target(zero_targets, self.slider_rpm.value()):
            self._feedback(f'Bergerak ke Titik Nol ({len(zero_targets)} sumbu @ {self.slider_rpm.value()} RPM)…')
            self.update_data()
            return True
        self._feedback(self.backend.last_error, True)
        return False

    def _command_linear_waypoint(self, index):
        angles = self._linear_seq_waypoints[index]
        active_targets = {
            i + 1: val for i, val in enumerate(angles)
            if i < self.backend.slave_count
        }
        if not active_targets:
            return False
        expected_req = self.backend._next_request + 1
        if self.backend.start_target(active_targets, self.slider_rpm.value()):
            self._linear_seq_request_id = expected_req
            return True
        return False

    def _linear_waypoint_reached(self, index):
        if (not self.backend.is_online or self.backend.pending_start is not None
                or self.backend.motion_busy or self.backend.motion_state != 'ACTIVE'):
            return False
        if self.backend.ack_request_id and self._linear_seq_request_id and self.backend.ack_request_id < self._linear_seq_request_id:
            return False
        target = self._linear_seq_waypoints[index]
        axes = self.backend.get_axes()
        for i in range(self.backend.slave_count):
            if abs(axes[i].out_deg - target[i]) > 1.0 or not axes[i].target_reached:
                return False
        return True

    def _advance_linear_sequence(self):
        if not self._linear_seq_active:
            return
        if not self.backend.is_online or self.backend.motion_state in ('FAULT', 'OFFLINE'):
            self._linear_seq_active = False
            self._feedback('Linear Cartesian move berhenti karena koneksi/fault.', True)
            return
        is_last = (self._linear_seq_index >= len(self._linear_seq_waypoints) - 1)
        ready_next = (
            self._linear_waypoint_reached(self._linear_seq_index)
            if is_last else self._weld_angles_near(self._linear_seq_waypoints[self._linear_seq_index], 4.5)
        )
        if ready_next:
            self._linear_seq_index += 1
            total = len(self._linear_seq_waypoints)
            if self._linear_seq_index >= total:
                self._linear_seq_active = False
                self._feedback(f'Linear Cartesian target tercapai ({total} segmen lurus).')
                return
            if not self._blend_weld_angles(self._linear_seq_waypoints[self._linear_seq_index], self.slider_rpm.value()):
                self._linear_seq_active = False
                self._feedback(self.backend.last_error, True)
                return
            self._feedback(f'Linear Cartesian [{self._linear_seq_index + 1}/{total}] @ {self.slider_rpm.value()} RPM…')

    def execute_target(self):
        if not self.robot_mode:
            return self._feedback('Switch to Robot mode to execute on hardware.', True)
        if self.preview_timer.isActive():
            return self._feedback('Stop the model preview before Start.', True)
        if not self.backend.can_start:
            return self._feedback(self.backend.start_block_reason, True)
        if self.backend.slave_count == 6:
            current = self.current_angles()
            path_wps = self._cartesian_waypoints
            if (path_wps and current is not None and self._cartesian_plan_start is not None
                    and self._cartesian_plan_target is not None
                    and any(abs(current[i] - self._cartesian_plan_start[i]) > 0.5 for i in range(6))):
                target_xyz, target_rpy = self._cartesian_plan_target
                replanned = plan_linear_cartesian_path(
                    current, target_xyz, target_rpy, step_mm=2.5, max_steps=400,
                    pos_tol_mm=0.01, rot_tol_deg=0.02,
                    tool_offset_mm=WELD_TORCH_TIP_OFFSET_MM if target_rpy is not None else None,
                )
                if replanned['success'] and replanned['waypoints']:
                    path_wps = replanned['waypoints']
            if not path_wps and self._target_linear_preferred:
                if current is not None:
                    planned = self._plan_weld_segment(current, self.target_angles(), force_linear=False, step_mm=2.5)
                    if len(planned) > 1:
                        path_wps = planned
            if path_wps and len(path_wps) >= 1:
                if self.backend.start_path(path_wps, self.slider_rpm.value()):
                    self._cartesian_waypoints = None
                    self._cartesian_plan_start = None
                    self._cartesian_plan_target = None
                    self._feedback(
                        f'Linear Cartesian CSP Start ({len(path_wps)} pts @ {self.slider_rpm.value()} RPM)…'
                    )
                    self.update_data()
                else:
                    self._feedback(self.backend.last_error, True)
                return
        active_targets = {
            i + 1: val for i, val in enumerate(self.target_angles())
            if i < self.backend.slave_count
        }
        if not active_targets:
            return self._feedback('No connected drives to command.', True)
        if self.backend.start_target(active_targets, self.slider_rpm.value()):
            count = len(active_targets)
            self._feedback(f'Start requested for {count} drive{"s" if count > 1 else ""}: enable → brake release delay → target.')
            self.update_data()
        else:
            self._feedback(self.backend.last_error, True)

    def stop_motion(self, source='operator'):
        self._weld_seq_active = False
        self._weld_seq_step = 0
        self._weld_seq_using_csp = False
        self._linear_seq_active = False
        self._linear_seq_waypoints = []
        self._linear_seq_index = 0
        self.stop_preview()
        self._release_jog()
        if self.backend.weld_active:
            self.backend.set_weld(False)
        if self.backend.running:
            self.backend.halt(source=source)
        self._feedback('Motion stopped.')

    def _on_tare_all(self):
        if not self.backend.is_online:
            return self._feedback('Connect the controller before setting URDF zero.', True)
        result = QMessageBox.question(self, 'Set URDF zero reference',
            'The robot must be stopped at the mechanical zero pose defined in ASSEMBLY_URDF.\n'
            'Use the current encoder positions as that reference?', QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if result == QMessageBox.Yes:
            if self.backend.tare_all():
                self._live_target_initialized = False
                self._feedback('URDF zero set from measured encoders.')
            else:
                self._feedback(self.backend.last_error, True)

    def _on_fault_reset(self):
        if not self.backend.fault_reset():
            self._feedback(self.backend.last_error, True)

    def _feedback(self, text, error=False):
        self.lbl_ik_feedback.setText(text)
        self.lbl_ik_feedback.setStyleSheet(f'font-size:11px;color:{TOKENS["danger"] if error else TOKENS["muted"]};')
        self.message.emit(text)

    def _open_save_pose_dialog(self):
        angles = self.current_angles()
        if angles is None:
            return self._feedback('A measured pose needs six referenced encoder positions.', True)
        position, rpy = forward_kinematics(angles)
        source = 'Robot · measured encoder state' if self.robot_mode else 'Simulation · current joint state'
        dialog = SavePoseDialog(angles, position, rpy, self, source)
        if dialog.exec_() == QDialog.Accepted:
            self.poses_changed.emit()
            self._feedback(f"Pose '{dialog.pose_name}' saved.")

    def open_recall(self):
        dialog = RecallPoseDialog(self)
        dialog.pose_selected.connect(self.load_target)
        dialog.exec_()

    def update_data(self):
        if self._weld_seq_active:
            self._advance_weld_sequence()
        if self._linear_seq_active:
            self._advance_linear_sequence()
        angles = self.current_angles()
        if self.robot_mode and angles is not None and not self._live_target_initialized:
            self._live_target_initialized = True
            try:
                self.load_target({'name': 'Current measured pose', 'angles': angles})
            except ValueError as exc:
                self._feedback(str(exc), True)
        robot_busy = bool(self.robot_mode and (self.backend.motion_busy or self.backend.pending_start is not None))
        if self._was_robot_busy and not robot_busy and angles is not None:
            if (self._cartesian_waypoints is None
                    and not any(sp.hasFocus() for sp in self.cartesian_inputs)):
                pos, rpy = forward_kinematics(angles)
                for sp, value in zip(self.cartesian_inputs, pos + rpy):
                    blocked = QtCore.QSignalBlocker(sp)
                    sp.setValue(value)
                    del blocked
        self._was_robot_busy = robot_busy
        if self.robot_mode and angles is None and self.preview_timer.isActive():
            self.stop_preview()
            self._feedback('Preview stopped · referenced encoder feedback is unavailable.', True)
        reason = ('Select Robot mode and Connect to start hardware.' if not self.robot_mode
                  else 'Stop the model preview before Start.' if self.preview_timer.isActive()
                  else self.backend.start_block_reason)
        seq_busy = self._weld_seq_active or self._linear_seq_active
        self.btn_execute.setEnabled(not reason and not seq_busy)
        self.btn_execute.setToolTip(reason or 'Start: enable servo, release brake, wait, then move to target.')
        self.btn_go_zero.setEnabled(not seq_busy and ((not self.robot_mode) or (not reason)))
        self.btn_go_zero.setToolTip(
            (reason or 'Gerakkan robot otomatis ke Titik Nol (0° semua sumbu).')
            if self.robot_mode else 'Simulasi gerak kembali ke Titik Nol (0° semua sumbu).'
        )
        self.btn_start.setText('Starting…' if self.backend.pending_start is not None else 'Start')
        can_fd = self.robot_mode and not self.preview_timer.isActive() and not self._weld_seq_active and (
            self.backend.free_drive_active or not self.backend.start_block_reason
        )
        self.btn_free_drive.setEnabled(can_fd)
        self.btn_fd_inspector.setEnabled(can_fd)
        for btn_fd, txt_on, txt_off in (
            (self.btn_free_drive, 'Lock Arm', 'Free-Drive (Tarik)'),
            (self.btn_fd_inspector, 'Kunci Posisi Arm', 'Lepas Rem (Free-Drive)'),
        ):
            blocked = QtCore.QSignalBlocker(btn_fd)
            btn_fd.setChecked(self.backend.free_drive_active)
            btn_fd.setText(txt_on if self.backend.free_drive_active else txt_off)
            del blocked
        pts_ready = self.all_weld_points_ready()
        self.btn_preview_weld.setEnabled(pts_ready and angles is not None and not self._weld_seq_active)
        can_run_weld = pts_ready and not self._weld_seq_active and (
            (not self.robot_mode) or (not reason)
        )
        self.btn_run_weld.setEnabled(can_run_weld)
        self.btn_run_weld_inspector.setEnabled(can_run_weld)
        for btn_cap in self.weld_capture_buttons:
            btn_cap.setEnabled(angles is not None and not self._weld_seq_active)
        brake_txt = ('RELEASED (FREE-DRIVE 0% TORQUE)' if self.backend.free_drive_active
                     else 'RELEASED (SERVO ACTIVE)' if (self.backend.motion_state == 'ACTIVE' or self.preview_timer.isActive())
                     else 'LOCKED (STANDBY)')
        weld_armed = self.chk_weld_enable.isChecked()
        weld_is_on = self.backend.weld_active if self.robot_mode else self._sim_weld_active
        can_manual_weld = (
            weld_armed
            and not seq_busy
            and not self.preview_timer.isActive()
            and not self.backend.free_drive_active
            and (
                (not self.robot_mode)
                or (
                    self.backend.is_online
                    and self.backend.slave_count >= self.backend.WELD_SLAVE_ID
                    and bool(self.backend.wkc_expected)
                    and self.backend.wkc_actual == self.backend.wkc_expected
                    and self.backend.pending_start is None
                    and not self.backend._stop_pending
                    and self.backend.motion_state in ('STANDBY', 'ACTIVE')
                    and not any(a.fault for a in self.backend.get_axes()[:self.backend.slave_count])
                )
            )
        )
        self.btn_manual_weld.setEnabled(can_manual_weld or (self.robot_mode and self.backend.weld_active))
        blocked_mw = QtCore.QSignalBlocker(self.btn_manual_weld)
        self.btn_manual_weld.setChecked(weld_is_on)
        self.btn_manual_weld.setText('LAS MANUAL: ON (J6 DO1 24V)' if weld_is_on else 'Las Manual: OFF')
        mw_style = (
            'QPushButton {background:#b91c1c;border-color:#991b1b;color:white;font-weight:700;} '
            'QPushButton:hover {background:#dc2626;}'
            if weld_is_on else ''
        )
        if self.btn_manual_weld.styleSheet() != mw_style:
            self.btn_manual_weld.setStyleSheet(mw_style)
        del blocked_mw
        weld_txt = (
            'ON (24V ACTIVE)' if weld_is_on
            else 'ARMED · OFF' if weld_armed
            else 'DRY-RUN (OFF)'
        )
        self.lbl_weld_io.setText(f'DO2 Brake: {brake_txt}  ·  J6 DO1 Weld: {weld_txt}')
        io_style = (
            f'font-size:11px;font-family:"IBM Plex Mono","DejaVu Sans Mono";color:'
            + (TOKENS['danger'] if weld_is_on else TOKENS['amber'] if (self.backend.free_drive_active or weld_armed) else TOKENS['muted']) + ';'
        )
        if self.lbl_weld_io.styleSheet() != io_style:
            self.lbl_weld_io.setStyleSheet(io_style)
        if self.robot_mode and self.backend.pending_start is not None:
            status = f'Start in progress · {self.backend.motion_state} · target waits for brake delay'
        elif self.robot_mode and self.backend.free_drive_active:
            status = 'Free-Drive active · DO2 brake released (0% torque) · tarik arm dengan tangan ke P1–P4'
        elif not self.robot_mode:
            status = 'Simulation Mode · Switch to ROBOT to execute on hardware.'
        else:
            status = reason or 'Ready · Start enables servo and releases brake before moving.'
        self.lbl_start_status.setText(status)
        self.btn_save_pose.setEnabled(angles is not None)
        measured = self.backend.get_axes() if self.robot_mode else None
        for index, joint_label in enumerate(self.joint_angle_labels):
            if self.robot_mode:
                axis = measured[index]
                present = self.backend.is_online and index < self.backend.slave_count and axis.referenced
                joint_label.setText(f'{axis.out_deg:.1f}°' if present else '—')
            else:
                joint_label.setText(f'{angles[index]:.1f}°')
        if hasattr(self, 'joint_bars') and len(self.joint_bars) == 6:
            for index, (bar, limits) in enumerate(zip(self.joint_bars, JOINT_LIMITS)):
                if angles is not None and index < len(angles):
                    val = max(limits[2], min(limits[3], angles[index]))
                    span = limits[3] - limits[2]
                    fraction = (val - limits[2]) / span if span > 0 else 0.5
                    bar_val = int(fraction * 1000)
                    if bar.value() != bar_val:
                        bar.setValue(bar_val)
                    if fraction < 0.05 or fraction > 0.95:
                        bar_style = 'QProgressBar {border:0;background:#fde8e8;border-radius:1px;} QProgressBar::chunk {background:#b91c1c;border-radius:1px;}'
                    elif fraction < 0.12 or fraction > 0.88:
                        bar_style = 'QProgressBar {border:0;background:#fef3c7;border-radius:1px;} QProgressBar::chunk {background:#a76205;border-radius:1px;}'
                    else:
                        bar_style = 'QProgressBar {border:0;background:#eef2f4;border-radius:1px;} QProgressBar::chunk {background:#1476a5;border-radius:1px;}'
                    if bar.styleSheet() != bar_style:
                        bar.setStyleSheet(bar_style)
        for index, jog in enumerate(self.jog_buttons):
            jog.setEnabled(not self.robot_mode or self.backend.can_jog(index // 2 + 1))
        if not self.preview_timer.isActive():
            if angles is not None:
                self.robot_3d.update_joints(angles)
            if self.robot_mode and angles is not None:
                count = self.backend.slave_count
                source = 'ENCODER FEEDBACK' if count == 6 else f'ENCODER FEEDBACK ({count} AXIS)'
            elif self.robot_mode:
                source = 'NO REFERENCED FEEDBACK'
            else:
                source = 'SIMULATION READY'
            self.robot_3d.set_source(source)


class SavePoseDialog(QDialog):
    def __init__(self, angles, pos_mm, rpy_deg, parent=None, source='Simulation · current joint state'):
        super().__init__(parent)
        self.setWindowTitle('Save current pose')
        self.resize(540, 622)
        self.angles, self.source, self.pose_name = angles, source, ''
        root = QVBoxLayout(self)
        root.setContentsMargins(20, 20, 20, 20)
        surface = frame()
        box = QVBoxLayout(surface)
        box.setContentsMargins(26, 24, 26, 26)
        box.setSpacing(18)
        box.addWidget(label('Save current pose', 22, bold=True))
        note = label('Capture the current six-joint position as a reusable target.', 12, TOKENS['muted'])
        note.setWordWrap(True)
        box.addWidget(note)
        box.addSpacing(6)
        box.addWidget(label('Pose name', 14))
        self.txt_name = QLineEdit()
        self.txt_name.setPlaceholderText('e.g. Inspection high')
        self.txt_name.setMaxLength(120)
        self.txt_name.setMinimumHeight(24)
        box.addWidget(self.txt_name)
        box.addWidget(label('CAPTURE SOURCE', 10, TOKENS['muted'], True))
        box.addWidget(label(source, 13))
        box.addWidget(divider())
        box.addWidget(label('SAVED JOINT VALUES', 10, TOKENS['muted'], True))
        values = QGridLayout()
        values.setVerticalSpacing(20)
        for index, angle in enumerate(angles):
            values.addWidget(label(f'J{index + 1}   {angle:.1f}°', 14, mono=True), index // 2, index % 2)
        box.addLayout(values)
        box.addStretch()
        box.addWidget(divider())
        actions = QHBoxLayout()
        actions.addStretch()
        cancel = button('Cancel', self.reject, 'neutral')
        cancel.setFixedWidth(100)
        cancel.setStyleSheet('font-size:16px;')
        actions.addWidget(cancel)
        self.btn_save = button('Save pose', self._do_save, 'primary')
        self.btn_save.setFixedWidth(110)
        self.btn_save.setStyleSheet('font-size:16px;')
        self.btn_save.setEnabled(False)
        self.txt_name.textChanged.connect(lambda text: self.btn_save.setEnabled(bool(text.strip())))
        actions.addWidget(self.btn_save)
        box.addLayout(actions)
        root.addWidget(surface)

    def _do_save(self):
        name = self.txt_name.text().strip()
        if not name:
            return
        try:
            poses = load_saved_poses()
            if any(pose['name'].casefold() == name.casefold() for pose in poses):
                raise ValueError('A pose with this name already exists. Choose a different name.')
            poses.append({'name': name, 'angles': self.angles, 'source': self.source})
            save_poses(poses)
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, 'Pose was not saved', str(exc))
            return
        self.pose_name = name
        self.accept()


class RecallPoseDialog(QDialog):
    pose_selected = QtCore.pyqtSignal(dict, bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Recall pose')
        self.resize(440, 760)
        self.setStyleSheet('QDialog {background:white;}')
        box = QVBoxLayout(self)
        box.setContentsMargins(24, 24, 24, 24)
        box.setSpacing(18)
        box.addWidget(label('Recall pose', 22, bold=True))
        note = label('Choose a saved position, review it, then preview motion.', 12, TOKENS['muted'])
        note.setWordWrap(True)
        box.addWidget(note)
        self.search = QLineEdit()
        self.search.setPlaceholderText('Search saved poses…')
        self.search.setFixedHeight(43)
        box.addWidget(self.search)
        self.count_label = label('', 10, TOKENS['muted'], True)
        box.addWidget(self.count_label)
        self.list = QListWidget()
        self.list.setStyleSheet('QListWidget::item {border:1px solid #d4dee3;padding:0;margin-bottom:7px;border-radius:8px;}')
        box.addWidget(self.list, 1)
        box.addWidget(divider())
        box.addWidget(label('SELECTED TARGET', 10, TOKENS['muted'], True))
        self.selected_name = label('Select a pose', 17, bold=True)
        self.selected_values = label('—', 12, mono=True)
        self.selected_values.setWordWrap(True)
        box.addWidget(self.selected_name)
        box.addWidget(self.selected_values)
        self.validation = label('Select a target to inspect joint limits.', 11, TOKENS['active'])
        self.validation.setWordWrap(True)
        self.validation.setStyleSheet('background:#e4f2f8;color:#1476a5;padding:14px;border-radius:8px;')
        box.addWidget(self.validation)
        actions = QHBoxLayout()
        self.load_button = button('Load target', lambda: self._choose(False), 'neutral')
        self.preview_button = button('Preview move', lambda: self._choose(True), 'primary')
        actions.addWidget(self.load_button)
        actions.addStretch()
        actions.addWidget(self.preview_button)
        box.addLayout(actions)
        try:
            self.poses = load_saved_poses()
        except ValueError as exc:
            self.poses = []
            self.validation.setText(str(exc))
        self.search.textChanged.connect(self._populate)
        self.list.currentRowChanged.connect(self._selected)
        self._populate()

    def _populate(self):
        self.list.clear()
        self.filtered = [pose for pose in self.poses if self.search.text().casefold() in pose['name'].casefold()]
        for index, pose in enumerate(self.filtered):
            item = QListWidgetItem()
            item.setSizeHint(QtCore.QSize(380, 72))
            self.list.addItem(item)
            row = QWidget()
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(14, 10, 14, 10)
            texts = QVBoxLayout()
            texts.setSpacing(8)
            texts.addWidget(label(pose['name'], 15, bold=True))
            texts.addWidget(label('URDF zero reference' if pose.get('source') == 'URDF reference' else 'Joint pose · 6 axes', 11, TOKENS['muted']))
            row_layout.addLayout(texts, 1)
            row_layout.addWidget(label(f'{index + 1:02d}', 12, TOKENS['muted'], mono=True))
            self.list.setItemWidget(item, row)
        self.count_label.setText(f'{len(self.filtered)} SAVED POSES')
        self.load_button.setEnabled(bool(self.filtered))
        self.preview_button.setEnabled(bool(self.filtered))
        if self.filtered:
            self.list.setCurrentRow(0)
        else:
            self.selected_name.setText('No matching poses')
            self.selected_values.setText('—')

    def _selected(self, row):
        if not 0 <= row < len(getattr(self, 'filtered', [])):
            return
        pose = self.filtered[row]
        self.selected_name.setText(pose['name'])
        self.selected_values.setText('\n'.join('   '.join(f'J{i + 1} {pose["angles"][i]:.1f}°' for i in range(start, start + 3)) for start in (0, 3)))
        self.validation.setText('✓ Target verified within operating joint limits.')

    def _choose(self, preview):
        row = self.list.currentRow()
        if 0 <= row < len(self.filtered):
            self.pose_selected.emit(self.filtered[row], preview)
            self.accept()


class TeachingPage(QWidget):
    pose_selected = QtCore.pyqtSignal(dict, bool)
    poses_changed = QtCore.pyqtSignal()

    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        box = QVBoxLayout(self)
        box.setContentsMargins(24, 22, 24, 24)
        box.setSpacing(16)
        box.addWidget(title('Pose library'))
        box.addWidget(label('Saved joint positions · load a target, then preview or execute from Control.', 12, TOKENS['muted']))
        self.search = QLineEdit()
        self.search.setPlaceholderText('Search saved poses…')
        self.search.textChanged.connect(self.reload)
        box.addWidget(self.search)
        self.table = make_table(['NAME', 'J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'TCP · mm', 'SOURCE'])
        self.table.doubleClicked.connect(lambda _: self._load(False))
        box.addWidget(self.table, 1)
        self.feedback = label('', 11, TOKENS['muted'])
        box.addWidget(self.feedback)
        actions = QHBoxLayout()
        actions.addWidget(button('Load target', lambda: self._load(False), 'neutral'))
        actions.addWidget(button('Preview move', lambda: self._load(True), 'primary'))
        actions.addStretch()
        actions.addWidget(button('Delete pose', self._delete_pose))
        box.addLayout(actions)
        self.reload()

    def reload(self, text=None):
        try:
            self.poses = load_saved_poses()
        except ValueError as exc:
            self.feedback.setText(str(exc))
            self.poses = []
        self.filtered = [p for p in self.poses if self.search.text().casefold() in p['name'].casefold()]
        self.table.setRowCount(len(self.filtered))
        for row, pose in enumerate(self.filtered):
            cells = [pose['name']] + [f'{a:.1f}°' for a in pose['angles']] + [', '.join(f'{v:.1f}' for v in pose['tcp'][:3]), pose.get('source', 'Saved joint pose')]
            for col, value in enumerate(cells):
                self.table.setItem(row, col, QTableWidgetItem(value))
        if self.filtered:
            self.table.selectRow(0)

    def _load(self, preview):
        row = self.table.currentRow()
        if 0 <= row < len(self.filtered):
            self.pose_selected.emit(self.filtered[row], preview)

    def _delete_pose(self):
        row = self.table.currentRow()
        if not 0 <= row < len(self.filtered):
            return
        selected = self.filtered[row]
        if QMessageBox.question(self, 'Delete pose', f"Delete '{selected['name']}'?", QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        try:
            save_poses([pose for pose in self.poses if pose is not selected])
        except (ValueError, OSError) as exc:
            self.feedback.setText(str(exc))
            return
        self.reload()
        self.poses_changed.emit()

    def update_data(self):
        pass


class TelemetryPage(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self._last_log = None
        box = QVBoxLayout(self)
        box.setContentsMargins(24, 22, 24, 24)
        box.setSpacing(16)
        box.addWidget(title('Diagnostics'))
        box.addWidget(label('Real-Time EtherCAT Drive Telemetry & Bus Status', 12, TOKENS['muted']))
        self.bus_label = label('Bus offline', 13, TOKENS['muted'])
        box.addWidget(self.bus_label)
        self.table = make_table(['AXIS', 'MOTOR PULSES', 'OUTPUT TURNS', 'OUTPUT °', 'MOTOR RPM', 'OUTPUT RPM', 'TORQUE %', '0x6041', '0x603F', 'CiA402 STATE'])
        self.table.setRowCount(6)
        for row in range(6):
            for col in range(self.table.columnCount()):
                self.table.setItem(row, col, QTableWidgetItem(f'J{row + 1}' if col == 0 else '—'))
        box.addWidget(self.table, 2)
        box.addWidget(label('HOMOGENEOUS TCP TRANSFORM MATRIX (4×4)', 10, TOKENS['muted'], True))
        self.matrix_label = label('No referenced encoder feedback', 12, mono=True)
        self.matrix_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        box.addWidget(self.matrix_label)
        box.addWidget(label('CONTROLLER EVENT LOG', 10, TOKENS['muted'], True))
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.document().setMaximumBlockCount(500)
        box.addWidget(self.log, 2)
        self.update_data()

    def update_data(self):
        from kinematics import forward_kinematics_transforms
        backend = self.backend
        online = backend.is_online
        cycle = f'{backend.cycle_ms:g} ms' if backend.cycle_ms is not None else '—'
        self.bus_label.setText(f'Bus: {backend.bus_state}  ·  Active Drives: {backend.slave_count}/6  ·  WKC: {backend.wkc_actual}/{backend.wkc_expected or "—"}  ·  Cycle: {cycle}')
        axes = backend.get_axes()
        for row, axis in enumerate(axes):
            present = online and row < backend.slave_count and axis.received_at > 0
            reference = present and axis.referenced
            values = [f'J{row + 1}', str(axis.raw_pos) if present else '—',
                      f'{axis.out_turns:.6f}' if reference else '—', f'{axis.out_deg:.3f}' if reference else '—',
                      f'{axis.motor_rpm:.2f}' if present else '—', f'{axis.out_rpm:.4f}' if present else '—',
                      f'{axis.torque_pct:.1f}' if present and axis.torque_valid else '—', f'0x{axis.statusword:04X}' if present else '—',
                      f'0x{axis.error_code:04X}' if present and axis.error_code is not None else '—',
                      axis.state_name + (' · WARNING' if axis.warning else '') if present else 'OFFLINE']
            for col, value in enumerate(values):
                self.table.item(row, col).setText(value)
        if backend.referenced:
            transforms, _, _ = forward_kinematics_transforms([a.out_deg for a in axes])
            self.matrix_label.setText('\n'.join('  '.join(f'{value: .6f}' for value in row) for row in transforms[-1]))
        else:
            self.matrix_label.setText('No referenced encoder feedback')
        latest = backend.event_log[-1] if backend.event_log else None
        if latest != self._last_log:
            bar = self.log.verticalScrollBar()
            at_bottom = bar.value() >= bar.maximum() - 4
            old_value = bar.value()
            self.log.setPlainText('\n'.join(backend.event_log))
            bar.setValue(bar.maximum() if at_bottom else old_value)
            self._last_log = latest


class SettingsPage(QWidget):
    _eeprom_done = QtCore.pyqtSignal(bool, str)
    calibration_changed = QtCore.pyqtSignal()

    def __init__(self, backend=None):
        super().__init__()
        self.backend = backend
        self._provisioning = False
        self._eeprom_done.connect(self._finish_provision_eeprom)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        content = QWidget()
        box = QVBoxLayout(content)
        box.setContentsMargins(24, 22, 24, 24)
        box.setSpacing(14)
        box.addWidget(title('System specs'))
        box.addWidget(label('NEXWELD 6X · Industrial 6-Axis Robotic Welding System Specifications', 12, TOKENS['muted']))
        table = make_table(['AXIS', 'JOINT', 'GEAR RATIO', 'PULSES / DEGREE', 'OPERATING LIMITS', 'DIRECTION'])
        table.setRowCount(6)
        table.setMinimumHeight(210)
        from kinematics import PULSES_PER_DEG, JOINT_SIGNS
        for i, limits in enumerate(JOINT_LIMITS):
            dir_text = '+1 (Normal)' if JOINT_SIGNS[i] > 0 else '-1 (Reversed)'
            values = [f'J{i + 1}', JOINT_NAMES[i], f'1:{GEAR_RATIOS[i]:.0f}', f'{PULSES_PER_DEG[i]:,.5f}', f'{limits[2]:.0f}° … {limits[3]:.0f}°', dir_text]
            for col, value in enumerate(values):
                table.setItem(i, col, QTableWidgetItem(value))
        box.addWidget(table)

        # Mechanical Kinematic Calibration Card (corrects real physical robot vs CAD URDF on X, Y, Z)
        cal_card = frame('panel')
        cal_layout = QVBoxLayout(cal_card)
        cal_layout.setContentsMargins(16, 14, 16, 14)
        cal_layout.setSpacing(10)
        cal_layout.addWidget(label('KALIBRASI KINEMATIKA MEKANIS (KOREKSI KELURUSAN X, Y, Z)', 12, TOKENS['text'], True))
        cal_info = label(
            'Menyesuaikan model FK/IK dengan dimensi mekanis fisik robot (tersimpan permanen di kinematic_calibration.json). '
            'Isi hasil ukur penggaris saat uji +X, +Y, +Z untuk auto-hitung koreksi sudut nol J2/J3 & offset samping Y, '
            'atau masukkan koreksi panjang lengan fisik secara langsung.',
            12, TOKENS['muted'],
        )
        cal_info.setWordWrap(True)
        cal_layout.addWidget(cal_info)

        def make_cal_spin(lo, hi, dec, suffix, val=0.0):
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setDecimals(dec)
            sp.setSuffix(suffix)
            sp.setValue(val)
            sp.setButtonSymbols(QAbstractSpinBox.NoButtons)
            return sp

        fit_grid = QGridLayout()
        fit_grid.setSpacing(8)
        fit_grid.addWidget(label('AUTO-KALIBRASI DARI UJI PENGGARIS', 10, TOKENS['muted'], True), 0, 0, 1, 4)
        self.sp_fit_x_dist = make_cal_spin(20, 500, 0, ' mm', 150)
        self.sp_fit_x_dz = make_cal_spin(-150, 150, 1, ' mm', 0)
        self.sp_fit_y_dist = make_cal_spin(20, 600, 0, ' mm', 300)
        self.sp_fit_y_dx = make_cal_spin(-150, 150, 1, ' mm', 0)
        self.sp_fit_z_dist = make_cal_spin(20, 500, 0, ' mm', 300)
        self.sp_fit_z_dx = make_cal_spin(-150, 150, 1, ' mm', 0)
        fit_grid.addWidget(label('Uji +X:', 11), 1, 0)
        fit_grid.addWidget(self.sp_fit_x_dist, 1, 1)
        fit_grid.addWidget(label('Deviasi Z terukur (− = turun):', 11), 1, 2)
        fit_grid.addWidget(self.sp_fit_x_dz, 1, 3)
        fit_grid.addWidget(label('Uji +Y:', 11), 2, 0)
        fit_grid.addWidget(self.sp_fit_y_dist, 2, 1)
        fit_grid.addWidget(label('Deviasi X terukur (+ = maju):', 11), 2, 2)
        fit_grid.addWidget(self.sp_fit_y_dx, 2, 3)
        fit_grid.addWidget(label('Uji +Z:', 11), 3, 0)
        fit_grid.addWidget(self.sp_fit_z_dist, 3, 1)
        fit_grid.addWidget(label('Deviasi X terukur (+ = maju):', 11), 3, 2)
        fit_grid.addWidget(self.sp_fit_z_dx, 3, 3)
        cal_layout.addLayout(fit_grid)

        fit_btn_row = QHBoxLayout()
        self.btn_auto_cal = button('Hitung & Terapkan Auto-Kalibrasi', self._on_auto_calibrate, 'primary')
        fit_btn_row.addWidget(self.btn_auto_cal)
        fit_btn_row.addStretch()
        cal_layout.addLayout(fit_btn_row)
        cal_layout.addWidget(divider())

        param_grid = QGridLayout()
        param_grid.setSpacing(8)
        param_grid.addWidget(label('PARAMETER KOREKSI FISIK AKTIF (MANUAL / HASIL FIT)', 10, TOKENS['muted'], True), 0, 0, 1, 6)
        self.sp_cal_j2 = make_cal_spin(-45, 45, 2, '°')
        self.sp_cal_j3 = make_cal_spin(-45, 45, 2, '°')
        self.sp_cal_j5 = make_cal_spin(-45, 45, 2, '°')
        self.sp_cal_l2 = make_cal_spin(-250, 250, 1, ' mm')
        self.sp_cal_l3 = make_cal_spin(-250, 250, 1, ' mm')
        self.sp_cal_yoff = make_cal_spin(-300, 300, 1, ' mm')
        param_grid.addWidget(label('J2 Zero:', 11), 1, 0)
        param_grid.addWidget(self.sp_cal_j2, 1, 1)
        param_grid.addWidget(label('J3 Zero:', 11), 1, 2)
        param_grid.addWidget(self.sp_cal_j3, 1, 3)
        param_grid.addWidget(label('J5 Zero:', 11), 1, 4)
        param_grid.addWidget(self.sp_cal_j5, 1, 5)
        param_grid.addWidget(label('ΔL2 (J2→J3):', 11), 2, 0)
        param_grid.addWidget(self.sp_cal_l2, 2, 1)
        param_grid.addWidget(label('ΔL3 (J3→J5):', 11), 2, 2)
        param_grid.addWidget(self.sp_cal_l3, 2, 3)
        param_grid.addWidget(label('ΔY Offset:', 11), 2, 4)
        param_grid.addWidget(self.sp_cal_yoff, 2, 5)
        cal_layout.addLayout(param_grid)

        cal_actions = QHBoxLayout()
        self.btn_save_cal = button('Simpan Parameter Kalibrasi', self._on_save_calibration, 'neutral')
        self.btn_reset_cal = button('Reset ke Default URDF', self._on_reset_calibration)
        cal_actions.addWidget(self.btn_save_cal)
        cal_actions.addWidget(self.btn_reset_cal)
        cal_actions.addStretch()
        cal_layout.addLayout(cal_actions)
        self.lbl_cal_status = label('', 11, TOKENS['muted'], mono=True)
        self.lbl_cal_status.setWordWrap(True)
        cal_layout.addWidget(self.lbl_cal_status)
        box.addWidget(cal_card)
        self._load_calibration_fields()

        eeprom_card = frame('panel')
        eeprom_layout = QVBoxLayout(eeprom_card)
        eeprom_layout.setContentsMargins(16, 14, 16, 14)
        eeprom_layout.setSpacing(8)
        eeprom_layout.addWidget(label('SIMPAN CONFIG REM KE EEPROM (1×)', 12, TOKENS['text'], True))
        info = label('Menyimpan P04.04=9 (BK) dan P04.05=1 secara permanen ke EEPROM semua drive saat Disconnect '
                     '(tanpa menyentuh P02.01). Lakukan sekali lalu matikan AC 220V ±10 detik dan nyalakan ulang agar rem langsung terkunci saat booting dan otomatis lepas saat Start.',
                     12, TOKENS['muted'])
        info.setWordWrap(True)
        eeprom_layout.addWidget(info)
        row = QHBoxLayout()
        self.btn_provision_eeprom = button('Simpan P04.04=9 & P04.05=1 ke EEPROM', self._on_provision_eeprom, 'primary')
        row.addWidget(self.btn_provision_eeprom)
        row.addStretch()
        eeprom_layout.addLayout(row)
        self.lbl_eeprom_status = label('Status: Siap (pastikan controller sedang Disconnect)', 11, TOKENS['muted'])
        self.lbl_eeprom_status.setWordWrap(True)
        eeprom_layout.addWidget(self.lbl_eeprom_status)
        box.addWidget(eeprom_card)
        for text in ('Servo Drives: 6× Lichuan LC10E EtherCAT AC Servo · 17-bit Absolute Encoder (131,072 pulses/rev)',
                     'Communication & I/O: EtherCAT CoE (4 ms Distributed Clock) · DO2 Brake Relay (BK P04.04=9, P04.05=1 EEPROM) · J6 DO1 Welding Relay (24 V, NO)',
                     'Kinematics & Control: 6-DOF Geometric Jacobian DLS Inverse Kinematics · 250 Hz CSP MoveL, PP & Free-Drive (PT) Modes'):
            item = label(text, 12, TOKENS['muted'])
            item.setWordWrap(True)
            box.addWidget(item)
        box.addStretch()
        outer.addWidget(scroll_content(content))
        self.update_data()

    def _load_calibration_fields(self):
        cal = get_kinematic_calibration()
        for sp, key in (
            (self.sp_cal_j2, 'j2_zero_deg'), (self.sp_cal_j3, 'j3_zero_deg'), (self.sp_cal_j5, 'j5_zero_deg'),
            (self.sp_cal_l2, 'delta_l2_mm'), (self.sp_cal_l3, 'delta_l3_mm'), (self.sp_cal_yoff, 'delta_y_offset_mm'),
        ):
            blocked = QtCore.QSignalBlocker(sp)
            sp.setValue(cal[key])
            del blocked
        eff_y = 153.36 + cal['delta_y_offset_mm']
        self.lbl_cal_status.setText(
            f"Aktif: J2={cal['j2_zero_deg']:+.2f}° · J3={cal['j3_zero_deg']:+.2f}° · J5={cal['j5_zero_deg']:+.2f}°  |  "
            f"ΔL2={cal['delta_l2_mm']:+.1f} mm · ΔL3={cal['delta_l3_mm']:+.1f} mm · Y efektif={eff_y:.1f} mm"
        )
        self.lbl_cal_status.setStyleSheet(f"font-size:11px;color:{TOKENS['muted']};")

    def _on_auto_calibrate(self):
        try:
            ref_q = None
            if self.backend is not None and self.backend.is_online and self.backend.slave_count == 6:
                axes = self.backend.get_axes()
                if all(a.referenced for a in axes[:6]):
                    ref_q = [a.out_deg for a in axes[:6]]
            res = fit_calibration_from_xyz_deviations(
                self.sp_fit_x_dist.value(), self.sp_fit_x_dz.value(),
                self.sp_fit_y_dist.value(), self.sp_fit_y_dx.value(),
                self.sp_fit_z_dist.value(), self.sp_fit_z_dx.value(),
                ref_angles_deg=ref_q,
            )
            if not res.get('success'):
                self.lbl_cal_status.setText(f"Auto-kalibrasi gagal: {res.get('error', 'deviasi di luar rentang wajar')}.")
                self.lbl_cal_status.setStyleSheet(f"font-size:11px;color:{TOKENS['danger']};")
                return
            apply_kinematic_calibration(res['calibration'], save=True)
            self._load_calibration_fields()
            self.lbl_cal_status.setText(
                self.lbl_cal_status.text() + f"  ✓ Tersimpan (residual {res['residual_mm']:.3f} mm)"
            )
            self.lbl_cal_status.setStyleSheet(f"font-size:11px;color:{TOKENS['ready']};")
            self.calibration_changed.emit()
        except Exception as exc:
            self.lbl_cal_status.setText(f'Auto-kalibrasi error: {exc}')
            self.lbl_cal_status.setStyleSheet(f"font-size:11px;color:{TOKENS['danger']};")

    def _on_save_calibration(self):
        try:
            apply_kinematic_calibration({
                'j2_zero_deg': self.sp_cal_j2.value(),
                'j3_zero_deg': self.sp_cal_j3.value(),
                'j5_zero_deg': self.sp_cal_j5.value(),
                'delta_l2_mm': self.sp_cal_l2.value(),
                'delta_l3_mm': self.sp_cal_l3.value(),
                'delta_y_offset_mm': self.sp_cal_yoff.value(),
            }, save=True)
            self._load_calibration_fields()
            self.lbl_cal_status.setText(self.lbl_cal_status.text() + '  ✓ Disimpan ke kinematic_calibration.json')
            self.lbl_cal_status.setStyleSheet(f"font-size:11px;color:{TOKENS['ready']};")
            self.calibration_changed.emit()
        except Exception as exc:
            self.lbl_cal_status.setText(f'Gagal simpan kalibrasi: {exc}')
            self.lbl_cal_status.setStyleSheet(f"font-size:11px;color:{TOKENS['danger']};")

    def _on_reset_calibration(self):
        reset_kinematic_calibration(save=True)
        self._load_calibration_fields()
        self.lbl_cal_status.setText(self.lbl_cal_status.text() + '  (Reset ke default URDF)')
        self.calibration_changed.emit()

    def _on_provision_eeprom(self):
        if self.backend is None:
            return
        if self.backend.running or self.backend.is_online:
            self.lbl_eeprom_status.setText('Status: Gagal — putuskan koneksi EtherCAT (Disconnect) terlebih dahulu.')
            self.lbl_eeprom_status.setStyleSheet(f"font-size:11px;color:{TOKENS['danger']};")
            return
        if self._provisioning:
            return
        self._provisioning = True
        self.btn_provision_eeprom.setEnabled(False)
        self.lbl_eeprom_status.setText('Status: Menulis P04.04=9 & P04.05=1 ke EEPROM semua drive (PRE-OP)...')
        self.lbl_eeprom_status.setStyleSheet(f"font-size:11px;color:{TOKENS['amber']};")

        def worker():
            ok, msg = self.backend.provision_brake_eeprom()
            self._eeprom_done.emit(ok, msg)

        threading.Thread(target=worker, daemon=True).start()

    def _finish_provision_eeprom(self, ok, message):
        self._provisioning = False
        color = TOKENS['ready'] if ok else TOKENS['danger']
        self.lbl_eeprom_status.setText(f'Status: {message}')
        self.lbl_eeprom_status.setStyleSheet(f'font-size:11px;color:{color};')
        self.update_data()

    def update_data(self):
        if self.backend is None:
            self.btn_provision_eeprom.setEnabled(False)
            return
        self.btn_provision_eeprom.setEnabled(not self.backend.running and not self.backend.is_online and not self._provisioning)
