"""ARM-6X native HMI. Opening the app never opens the EtherCAT interface."""
import os
from pathlib import Path
import pwd
import site
import sys


def add_invoking_user_packages():
    """Find the invoking user's Python site when launched by sudo."""
    username = os.environ.get('SUDO_USER')
    if username and username != 'root':
        try:
            home = Path(pwd.getpwnam(username).pw_dir)
        except KeyError:
            return
        candidate = home / '.local' / 'lib' / f'python{sys.version_info.major}.{sys.version_info.minor}' / 'site-packages'
        if candidate.is_dir() and str(candidate) not in sys.path:
            # Keep system-installed packages ahead of user-installed packages.
            site.addsitedir(str(candidate))


add_invoking_user_packages()

from PyQt5 import QtCore, QtGui, QtWidgets
from ethercat_backend import EtherCATBackend, ZERO_OFFSETS_FILE
from pose_store import load_saved_poses
from ui_components import (STYLE, TOKENS, ControlPage, TeachingPage, TelemetryPage,
                           SettingsPage, label, button, divider, frame)

BINARY = str(Path(__file__).resolve().parent.parent / 'build' / 'ethercat_servo')


class ConnectDialog(QtWidgets.QDialog):
    def __init__(self, iface, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Connect robot controller')
        self.setMinimumWidth(440)
        box = QtWidgets.QVBoxLayout(self)
        box.setContentsMargins(26, 24, 26, 24)
        box.setSpacing(16)
        box.addWidget(label('Connect robot controller', 22, bold=True))
        description = label('Initialize EtherCAT bus and encoder feedback. Drives remain in standby until Start.', 12, TOKENS['muted'])
        description.setWordWrap(True)
        box.addWidget(description)
        box.addWidget(label('EtherCAT network interface', 12))
        self.txt_iface = QtWidgets.QLineEdit(iface)
        self.txt_iface.setMaxLength(15)
        box.addWidget(self.txt_iface)
        self.confirm_brake = QtWidgets.QCheckBox('DO2 brake relays wired to external 24 V; load is secured.')
        box.addWidget(self.confirm_brake)
        brake_note = label('CN2 Pin 15/16 (DO2): Automatic holding brake · CN2 Pin 13/14 (DO1): Welding trigger output.', 11, TOKENS['muted'])
        brake_note.setWordWrap(True)
        box.addWidget(brake_note)
        actions = QtWidgets.QHBoxLayout()
        actions.addStretch()
        actions.addWidget(button('Cancel', self.reject))
        self.btn_connect = button('Connect', self.accept, 'primary')
        self.btn_connect.setEnabled(False)
        self.confirm_brake.toggled.connect(self.btn_connect.setEnabled)
        actions.addWidget(self.btn_connect)
        box.addLayout(actions)


class MainWindow(QtWidgets.QMainWindow):
    telemetry_signal = QtCore.pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setWindowTitle('NEXWELD 6X — Robotic Welding Studio')
        self.setMinimumSize(1100, 700)
        geometry = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1440, geometry.width()), min(900, geometry.height()))
        self.backend = EtherCATBackend(
            BINARY, iface='eno1', initial_rpm=25,
            event_log_path=Path(__file__).resolve().parent.parent / '.runtime' / 'hmi_events.log',
            zero_offsets_path=ZERO_OFFSETS_FILE)
        self._last_connection_state = None
        self._last_model_errors = None
        self._build_shell()
        self.telemetry_signal.connect(self.refresh, QtCore.Qt.QueuedConnection)
        self.backend.on_telemetry(lambda _axes: self.telemetry_signal.emit())
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(30)
        self.refresh()

    def _build_shell(self):
        root = QtWidgets.QWidget()
        root.setObjectName('canvas')
        layout = QtWidgets.QVBoxLayout(root)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        header = frame('header')
        header.setFixedHeight(72)
        header_layout = QtWidgets.QHBoxLayout(header)
        header_layout.setContentsMargins(24, 0, 24, 0)
        header_layout.setSpacing(12)
        brand = label('NEXWELD 6X', 21, bold=True)
        brand.setToolTip('NEXWELD 6X | 6-AXIS ROBOTIC WELDING SYSTEM')
        header_layout.addWidget(brand)
        header_layout.addSpacing(14)
        header_layout.addWidget(label('6-AXIS ROBOTIC WELDING SYSTEM', 11, TOKENS['muted'], True))
        header_layout.addStretch()
        self.btn_simulation = button('SIMULATION')
        self.btn_robot = button('ROBOT')
        for mode in (self.btn_simulation, self.btn_robot):
            mode.setCheckable(True)
            mode.setFixedHeight(40)
            mode.setStyleSheet('font-size:11px;')
        self.btn_simulation.setMinimumWidth(115)
        self.btn_robot.setMinimumWidth(90)
        self.btn_simulation.setChecked(True)
        self.btn_simulation.clicked.connect(lambda: self._set_mode(False))
        self.btn_robot.clicked.connect(lambda: self._set_mode(True))
        header_layout.addWidget(self.btn_simulation)
        header_layout.addWidget(self.btn_robot)
        header_layout.addStretch()
        self.lbl_status = label('Controller: offline', 12, TOKENS['muted'])
        self.btn_connect = button('Connect', self._connect)
        self.btn_connect.setStyleSheet('font-size:11px;padding:7px 10px;')
        self.btn_disc = button('Disconnect', self._disconnect)
        self.btn_disc.setStyleSheet('font-size:11px;padding:7px 10px;')
        self.btn_disc.hide()
        header_layout.addWidget(self.lbl_status)
        header_layout.addWidget(self.btn_connect)
        header_layout.addWidget(self.btn_disc)
        self.estop_label = label('', 10, TOKENS['muted'])
        self.estop_label.hide()
        header_layout.addWidget(self.estop_label)
        layout.addWidget(header)
        content = QtWidgets.QWidget()
        content_layout = QtWidgets.QHBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(0)
        self.sidebar = frame('sidebar')
        self.sidebar.setFixedWidth(220)
        side_layout = QtWidgets.QVBoxLayout(self.sidebar)
        side_layout.setContentsMargins(16, 26, 16, 18)
        side_layout.setSpacing(18)
        section = label('WORKSPACE', 10, TOKENS['muted'], True)
        side_layout.addWidget(section)
        self.nav = QtWidgets.QListWidget()
        for name in ('Control', 'Pose library', 'Diagnostics', 'System specs'):
            self.nav.addItem(name)
        self.nav.setFixedHeight(205)
        self.nav.setSpacing(4)
        side_layout.addWidget(self.nav)
        side_layout.addWidget(divider())
        side_layout.addWidget(label('RECENT POSES', 10, TOKENS['muted'], True))
        self.recent_poses = QtWidgets.QWidget()
        self.recent_layout = QtWidgets.QVBoxLayout(self.recent_poses)
        self.recent_layout.setContentsMargins(0, 0, 0, 0)
        self.recent_layout.setSpacing(10)
        side_layout.addWidget(self.recent_poses)
        side_layout.addStretch()
        self.lbl_brake = label('DO2 Brake · J6 DO1 Weld\nStandby', 10, TOKENS['muted'])
        self.lbl_brake.setWordWrap(True)
        self.lbl_brake.setToolTip(
            'CN2 pins 15/16 (DO2) = brake relay on J1–J6 (EEPROM P04.04=9 BK, P04.05=1: Boot/Standby locked, '
            'released automatically by drive BK on Servo Enable). '
            'J6 (Slave 6) CN2 pins 13/14 (DO1A=+24V, DO1B→Relay Pin 7, NO) = welding relay.'
        )
        side_layout.addWidget(self.lbl_brake)
        self.btn_tare = button('Set URDF zero', self._tare)
        self.btn_tare.setToolTip('Simpan posisi encoder saat ini sebagai Titik Nol (0°) permanen.')
        self.btn_fault_reset = button('Reset faults', self._reset_fault)
        for utility in (self.btn_tare, self.btn_fault_reset):
            utility.setStyleSheet('font-size:11px;padding:6px 8px;')
            side_layout.addWidget(utility)
        side_layout.addWidget(divider())
        side_layout.addWidget(label('SYSTEM', 10, TOKENS['muted'], True))
        model_name = label('NEXWELD-6X · 6-DOF Arm', 10, TOKENS['muted'], mono=True)
        side_layout.addWidget(model_name)
        content_layout.addWidget(self.sidebar)
        self.stack = QtWidgets.QStackedWidget()
        self.control = ControlPage(self.backend)
        self.teaching = TeachingPage(self.backend)
        self.telemetry = TelemetryPage(self.backend)
        self.settings = SettingsPage(self.backend)
        self._pages = [self.control, self.teaching, self.telemetry, self.settings]
        for page in self._pages:
            self.stack.addWidget(page)
        content_layout.addWidget(self.stack, 1)
        layout.addWidget(content, 1)
        footer = frame('footer')
        footer.setFixedHeight(58)
        footer_layout = QtWidgets.QHBoxLayout(footer)
        footer_layout.setContentsMargins(24, 8, 24, 8)
        self.feedback_status = label('●  Simulation active', 12, TOKENS['ready'])
        self.feedback_status.setMinimumWidth(210)
        self.footer_detail = label('3D Digital Twin · Offline Simulation Mode', 11, TOKENS['muted'])
        self.footer_detail.setMinimumWidth(0)
        self.footer_detail.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        footer_layout.addWidget(self.feedback_status)
        footer_layout.addWidget(self.footer_detail, 1)
        self.btn_stop = button('Stop motion', self._stop, 'neutral')
        self.btn_stop.setFixedWidth(205)
        self.btn_stop.setToolTip('Stops preview and sends software HALT to the controller. This is not a physical E-stop.')
        footer_layout.addWidget(self.btn_stop)
        layout.addWidget(footer)
        self.setCentralWidget(root)
        self.nav.currentRowChanged.connect(self._navigate)
        self.nav.setCurrentRow(0)
        self.teaching.pose_selected.connect(self._load_pose)
        self.teaching.poses_changed.connect(self._poses_changed)
        self.control.poses_changed.connect(self._poses_changed)
        self.control.message.connect(self._show_message)
        self.settings.calibration_changed.connect(self._on_calibration_changed)
        self._poses_changed()

    def _on_calibration_changed(self):
        self.control._cartesian_waypoints = None
        angles = self.control.current_angles()
        if angles is not None:
            self.control.robot_3d.update_joints(angles, force=True)
            self.control._sync_target_from_current()
        self.refresh()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'sidebar'):
            self.sidebar.setFixedWidth(220 if self.width() >= 1400 else 190)
            self.control.inspector.setFixedWidth(370 if self.width() >= 1400 else 340)

    def _navigate(self, row):
        if row < 0:
            return
        if self.stack.currentWidget() is self.control and row != 0:
            self.control.stop_motion('left_control_page')
        self.stack.setCurrentIndex(row)
        if row == 1:
            self.teaching.reload()

    def _set_mode(self, robot):
        if not robot and self.backend.running:
            self.backend.stop()
        self.btn_simulation.setChecked(not robot)
        self.btn_robot.setChecked(robot)
        self.control.set_robot_mode(robot)
        self.refresh()

    def _connect(self):
        dialog = ConnectDialog(self.backend.iface, self)
        if dialog.exec_() != QtWidgets.QDialog.Accepted:
            return
        self._set_mode(True)
        self.backend.iface = dialog.txt_iface.text().strip()
        if not self.backend.start(brake_confirmed=dialog.confirm_brake.isChecked()):
            QtWidgets.QMessageBox.warning(self, 'Controller connection failed', self.backend.last_error)
        self.refresh()

    def _disconnect(self):
        self.control.stop_motion('disconnect')
        self.backend.stop()
        self.refresh()

    def _stop(self):
        self.control.stop_motion()
        self.refresh()

    def _tare(self):
        self.control._on_tare_all()
        self.refresh()

    def _reset_fault(self):
        self.control._on_fault_reset()

    def _load_pose(self, pose, preview=False):
        self.nav.setCurrentRow(0)
        self.control.load_target(pose, preview)

    def _show_message(self, message):
        self.footer_detail.setToolTip(message)

    def _poses_changed(self):
        self.teaching.reload()
        while self.recent_layout.count():
            child = self.recent_layout.takeAt(0)
            if child.widget():
                child.widget().deleteLater()
        try:
            poses = load_saved_poses()
        except ValueError as exc:
            self.recent_layout.addWidget(label('Pose file needs attention', 11, TOKENS['danger']))
            self.recent_poses.setToolTip(str(exc))
            return
        for pose in poses[-2:]:
            note = 'URDF zero reference' if pose.get('source') == 'URDF reference' else 'Saved joint pose'
            recent = button(pose['name'] + '\n' + note, lambda checked=False, p=pose: self._load_pose(p))
            recent.setStyleSheet('QPushButton {background:transparent;border:0;text-align:left;padding:4px 6px;font-size:12px;} QPushButton:hover {background:#e4f2f8;}')
            recent.setToolTip(pose.get('source', 'Saved joint pose'))
            self.recent_layout.addWidget(recent)

    def refresh(self):
        backend = self.backend
        online = backend.is_online
        state = ('online' if online else 'connecting' if backend.running else 'offline')
        if state != self._last_connection_state:
            self._last_connection_state = state
            text, color = {'online': (f'Controller: connected ({backend.slave_count})', TOKENS['ready']),
                           'connecting': ('Controller: connecting…', TOKENS['amber']),
                           'offline': ('Controller: offline', TOKENS['muted'])}[state]
            self.lbl_status.setText(text)
            self.lbl_status.setStyleSheet(f'font-size:12px;color:{color};')
            self.btn_connect.setVisible(not backend.running)
            self.btn_disc.setVisible(backend.running)
        self.btn_tare.setEnabled(online and self.control.robot_mode)
        self.btn_fault_reset.setEnabled(online and self.control.robot_mode)
        if not self.control.robot_mode:
            brake_state = 'Standby (Simulation)'
        elif backend.brake_auto_ready:
            weld_str = 'WELD ON' if backend.weld_active else 'WELD OFF'
            brake_state = f'{backend.motion_state} · {weld_str}'
        elif backend.running:
            brake_state = 'Awaiting BK configuration'
        else:
            brake_state = 'Controller Offline'
        self.lbl_brake.setText('DO2 Brake · J6 DO1 Weld\n' + brake_state)
        if self.control.robot_mode:
            has_ref = (backend.referenced if backend.slave_count == 6
                       else (online and backend.slave_count > 0 and
                             all(a.referenced for a in backend.axes[:backend.slave_count])))
            if has_ref:
                count_str = f'{backend.slave_count} {"axis" if backend.slave_count == 1 else "axes"}'
                self.feedback_status.setText(f'●  Robot feedback active ({count_str})' if backend.slave_count < 6 else '●  Robot feedback active')
                self.footer_detail.setText(f'{count_str} online · WKC {backend.wkc_actual}/{backend.wkc_expected} · Live 3D Twin')
            elif online:
                self.feedback_status.setText('●  Encoder feedback active')
                self.footer_detail.setText(f'Set URDF zero ({backend.slave_count} connected) before motion')
            else:
                self.feedback_status.setText('●  Robot offline')
                self.footer_detail.setText(backend.last_error or 'Connect controller to read live encoder positions')
        else:
            self.feedback_status.setText('●  Simulation active')
            self.footer_detail.setText('3D Digital Twin · Offline Simulation Mode')
        self.feedback_status.setStyleSheet('font-size:12px;color:' + (TOKENS['ready'] if not self.control.robot_mode or online else TOKENS['muted']) + ';')
        # Always ingest live encoder state, even while Diagnostics is selected.
        self.control.update_data()
        current = self.stack.currentWidget()
        if current is not self.control and hasattr(current, 'update_data'):
            current.update_data()
        if current is not self.settings:
            self.settings.update_data()
        errors = tuple(self.control.robot_3d.mesh_errors)
        if errors and errors != self._last_model_errors:
            self._last_model_errors = errors
            backend._log('[MODEL ERROR] ' + '; '.join(errors))

    def changeEvent(self, event):
        if event.type() == QtCore.QEvent.ActivationChange and hasattr(self, 'control') and not self.isActiveWindow():
            # Losing focus must release an in-progress hardware jog.
            self.control._release_jog()
        super().changeEvent(event)

    def closeEvent(self, event):
        self.timer.stop()
        self.control.stop_motion()
        self.backend.stop(wait=True)
        super().closeEvent(event)


def create_application(argv=None):
    app = QtWidgets.QApplication(sys.argv if argv is None else argv)
    app.setStyle('Fusion')
    font_dir = Path(__file__).resolve().parent / 'assets' / 'fonts'
    if font_dir.exists():
        for path in font_dir.glob('*.ttf'):
            QtGui.QFontDatabase.addApplicationFont(str(path))
    app.setStyleSheet(STYLE)
    app.setApplicationName('NEXWELD 6X')
    return app


if __name__ == '__main__':
    app = create_application()
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
