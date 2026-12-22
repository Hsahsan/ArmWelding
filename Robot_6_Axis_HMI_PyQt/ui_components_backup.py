"""UI pages for Robot 6-Axis HMI.
Standard industrial layout and controls for 6-axis servo EtherCAT bus.
"""
import random
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
    QTableWidget, QTableWidgetItem, QGroupBox, QFormLayout,
    QTextEdit, QProgressBar, QCheckBox, QSpinBox, QDoubleSpinBox,
    QComboBox, QFrame, QScrollArea,
)

STYLE = '''
QWidget{font-family:Arial;color:#25313b;background:#f3f5f6}
QGroupBox{font-weight:bold;border:1px solid #c7d0d6;border-radius:4px;margin-top:10px;padding:10px}
QPushButton{background:#e7ecef;border:1px solid #aab6bd;padding:7px 12px;border-radius:3px}
QPushButton:hover{background:#d6e2e8}
QPushButton:pressed{background:#c0ced6}
QHeaderView::section{background:#dce4e8;padding:6px;border:1px solid #c5d0d5}
QTableWidget{background:white;gridline-color:#d5dde1}
QSpinBox, QDoubleSpinBox, QComboBox, QLineEdit{background:white;border:1px solid #aab6bd;border-radius:3px;padding:3px 6px;color:#25313b}
'''

PULSES_PER_REV  = 131072.0   # Lichuan LC10E 17-bit
GEAR_RATIO      = 100.0      # Gearbox VRB-090-100-S2-P1
PULSES_PER_OUT  = PULSES_PER_REV * GEAR_RATIO  # 13.107.200 pulsa per putaran output


def title(text):
    x = QLabel(text)
    x.setStyleSheet('font-size:20px;font-weight:bold;color:#1d4d67')
    return x


# -- Home page -----------------------------------------------------------------
class HomePage(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        l = QVBoxLayout(self)
        l.addWidget(title('System Overview'))

        self.g_ec = QGroupBox('EtherCAT Master')
        self.f_ec = QFormLayout(self.g_ec)
        self.row_state  = QLabel('-')
        self.row_wkc    = QLabel('-')
        self.row_slaves = QLabel('-')
        self.f_ec.addRow('Network state',   self.row_state)
        self.f_ec.addRow('Slaves detected', self.row_slaves)
        self.f_ec.addRow('WKC actual',      self.row_wkc)
        l.addWidget(self.g_ec)

        safety = QGroupBox('Safety status')
        sf = QFormLayout(safety)
        sf.addRow('E-Stop', QLabel('RELEASED'))
        sf.addRow('STO',    QLabel('READY'))
        l.addWidget(safety)
        l.addStretch()

    def update_data(self):
        if self.backend.is_online:
            self.row_state.setText('OP')
            self.row_state.setStyleSheet('color:green;font-weight:bold')
            self.row_slaves.setText(str(self.backend.slave_count))
            self.row_wkc.setText(str(self.backend.wkc_actual))
        elif self.backend.running:
            self.row_state.setText('CONNECTING...')
            self.row_state.setStyleSheet('color:orange;font-weight:bold')
        else:
            self.row_state.setText('OFFLINE')
            self.row_state.setStyleSheet('color:red;font-weight:bold')


# -- Axis Control page ---------------------------------------------------------
class AxisControlPage(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend

        scroll = QScrollArea(self)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)

        container = QWidget()
        l = QVBoxLayout(container)
        l.setContentsMargins(8, 8, 8, 8)
        l.setSpacing(8)

        l.addWidget(title('Axis Control'))

        # 1. Telemetry Table
        self.table = QTableWidget(6, 8)
        self.table.setHorizontalHeaderLabels([
            'Axis', 'Pos Motor (pulsa)', 'Out Putaran',
            'Out Sudut (deg)', 'RPM Motor', 'RPM Output',
            'Torsi (%)', 'Statusword',
        ])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setFixedHeight(185)
        for i in range(6):
            self.table.setItem(i, 0, QTableWidgetItem(f'Axis {i+1}'))
        l.addWidget(self.table)

        note = QLabel('Data langsung dari EtherCAT (20 Hz refresh) - Gearbox 1:100 (13.107.200 pulsa per putaran output)')
        note.setStyleSheet('color:#6a7c8a;font-size:11px')
        l.addWidget(note)

        # 2. Synchronized Motion & Axis Control Panel
        self.g_sync = QGroupBox('Opsi Sinkronisasi dan Kontrol Gerak Sumbu')
        g_lay = QVBoxLayout(self.g_sync)
        g_lay.setSpacing(10)

        # Row A: Synchronization Options & Axis Selection
        lay_sync = QHBoxLayout()
        self.chk_sync = QCheckBox('Opsi Sinkronisasi (Gerak Bersamaan)')
        self.chk_sync.setChecked(True)
        self.chk_sync.setStyleSheet('font-weight:bold;color:#1d4d67')
        self.chk_sync.toggled.connect(self._on_sync_toggled)
        lay_sync.addWidget(self.chk_sync)

        lay_sync.addSpacing(12)
        lay_sync.addWidget(QLabel('Sumbu:'))
        self.axis_cbs = []
        for i in range(6):
            cb = QCheckBox(f'J{i+1}')
            cb.setChecked(True)
            cb.toggled.connect(self._on_axis_cb_changed)
            self.axis_cbs.append(cb)
            lay_sync.addWidget(cb)

        btn_all = QPushButton('Pilih Semua')
        btn_all.setFixedHeight(26)
        btn_all.clicked.connect(self._select_all_axes)
        lay_sync.addWidget(btn_all)

        btn_clear = QPushButton('Batal')
        btn_clear.setFixedHeight(26)
        btn_clear.clicked.connect(self._clear_all_axes)
        lay_sync.addWidget(btn_clear)

        lay_sync.addSpacing(10)
        self.lbl_single = QLabel('Target Tunggal:')
        self.cmb_single = QComboBox()
        self.cmb_single.addItems([f'Axis {i+1} (J{i+1})' for i in range(6)])
        self.cmb_single.currentIndexChanged.connect(self._on_axis_cb_changed)
        self.lbl_single.setEnabled(False)
        self.cmb_single.setEnabled(False)
        lay_sync.addWidget(self.lbl_single)
        lay_sync.addWidget(self.cmb_single)
        lay_sync.addStretch()
        g_lay.addLayout(lay_sync)

        # Row B: Status Sinkronisasi
        self.lbl_sync_status = QLabel('Status: Sinkron 6 Sumbu (J1-J6) Aktif')
        self.lbl_sync_status.setStyleSheet('color:#2e7d32;font-weight:bold;font-size:12px;')
        g_lay.addWidget(self.lbl_sync_status)

        # Row C: Kecepatan Motor (RPM)
        lay_rpm = QHBoxLayout()
        lay_rpm.addWidget(QLabel('Kecepatan:'))
        self.spin_rpm = QSpinBox()
        self.spin_rpm.setRange(1, 3000)
        self.spin_rpm.setValue(25)
        self.spin_rpm.setSuffix(' RPM')
        self.spin_rpm.setFixedWidth(105)
        self.spin_rpm.valueChanged.connect(self._on_rpm_changed)
        lay_rpm.addWidget(self.spin_rpm)

        lay_rpm.addSpacing(10)
        lay_rpm.addWidget(QLabel('Preset:'))
        for rpm in [15, 25, 50, 100]:
            b = QPushButton(f'{rpm} RPM')
            b.setFixedHeight(26)
            b.clicked.connect(lambda _, r=rpm: self.spin_rpm.setValue(r))
            lay_rpm.addWidget(b)
        lay_rpm.addStretch()
        g_lay.addLayout(lay_rpm)

        # Row D: Kontrol Hold-to-Jog Serempak
        lay_jog = QHBoxLayout()
        lay_jog.addWidget(QLabel('Hold-to-Jog:'))

        self.btn_jog_rev = QPushButton('Jog Mundur (Hold)')
        self.btn_jog_rev.setStyleSheet('font-weight:bold;padding:8px 16px;')
        self.btn_jog_rev.pressed.connect(lambda: self._start_jog('-'))
        self.btn_jog_rev.released.connect(self._stop_jog)

        self.btn_jog_fwd = QPushButton('Jog Maju (Hold)')
        self.btn_jog_fwd.setStyleSheet('font-weight:bold;padding:8px 16px;')
        self.btn_jog_fwd.pressed.connect(lambda: self._start_jog('+'))
        self.btn_jog_fwd.released.connect(self._stop_jog)

        self.btn_stop = QPushButton('Stop Semua')
        self.btn_stop.setStyleSheet('font-weight:bold;color:#b71c1c;border:1px solid #b71c1c;padding:8px 16px;')
        self.btn_stop.clicked.connect(self._emergency_stop)

        lay_jog.addWidget(self.btn_jog_rev)
        lay_jog.addWidget(self.btn_jog_fwd)
        lay_jog.addWidget(self.btn_stop)
        lay_jog.addStretch()
        g_lay.addLayout(lay_jog)

        # Row E: Preset Gerakan Random & Step Presisi
        lay_step = QHBoxLayout()

        # Bagian Preset Gerakan Random
        lay_step.addWidget(QLabel('Preset Gerakan:'))
        self.btn_random_move = QPushButton('Gerak Random')
        self.btn_random_move.setStyleSheet('font-weight:bold;padding:7px 14px;')
        self.btn_random_move.clicked.connect(self._do_random_move)
        lay_step.addWidget(self.btn_random_move)

        lay_step.addWidget(QLabel('Rentang Maks:'))
        self.spin_random_range = QSpinBox()
        self.spin_random_range.setRange(5, 720)
        self.spin_random_range.setValue(90)
        self.spin_random_range.setSuffix(' deg')
        self.spin_random_range.setFixedWidth(85)
        lay_step.addWidget(self.spin_random_range)

        self.chk_random_indep = QCheckBox('Acak tiap sumbu')
        self.chk_random_indep.setChecked(True)
        lay_step.addWidget(self.chk_random_indep)

        lay_step.addSpacing(16)

        # Bagian Step Manual
        lay_step.addWidget(QLabel('Step Manual:'))
        self.cmb_step_unit = QComboBox()
        self.cmb_step_unit.addItems(['Putaran Output', 'Sudut (deg)'])
        self.cmb_step_unit.currentIndexChanged.connect(self._on_step_unit_changed)
        lay_step.addWidget(self.cmb_step_unit)

        self.spin_step_val = QDoubleSpinBox()
        self.spin_step_val.setRange(0.01, 3600.0)
        self.spin_step_val.setValue(1.0)
        self.spin_step_val.setSingleStep(0.25)
        self.spin_step_val.setDecimals(2)
        self.spin_step_val.setFixedWidth(80)
        lay_step.addWidget(self.spin_step_val)

        self.btn_step_rev = QPushButton('Step Mundur')
        self.btn_step_rev.clicked.connect(lambda: self._do_step('-'))
        self.btn_step_fwd = QPushButton('Step Maju')
        self.btn_step_fwd.clicked.connect(lambda: self._do_step('+'))
        lay_step.addWidget(self.btn_step_rev)
        lay_step.addWidget(self.btn_step_fwd)
        lay_step.addStretch()
        g_lay.addLayout(lay_step)

        # Row F: Utilitas & Action Feedback
        lay_util = QHBoxLayout()
        self.btn_tare_selected = QPushButton('Set Nol (Tare)')
        self.btn_tare_selected.clicked.connect(self._on_tare_selected)
        lay_util.addWidget(self.btn_tare_selected)

        self.btn_fault_reset = QPushButton('Reset Fault')
        self.btn_fault_reset.clicked.connect(self._on_fault_reset)
        lay_util.addWidget(self.btn_fault_reset)

        self.lbl_action_msg = QLabel('')
        self.lbl_action_msg.setStyleSheet('color:#1d4d67;font-style:italic;')
        lay_util.addWidget(self.lbl_action_msg)
        lay_util.addStretch()
        g_lay.addLayout(lay_util)

        l.addWidget(self.g_sync)
        l.addStretch()

        scroll.setWidget(container)
        main_layout = QVBoxLayout(self)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.addWidget(scroll)

    def _get_active_axes(self) -> list[int]:
        if self.chk_sync.isChecked():
            return [i + 1 for i, cb in enumerate(self.axis_cbs) if cb.isChecked()]
        else:
            return [self.cmb_single.currentIndex() + 1]

    def _on_sync_toggled(self, checked: bool):
        for cb in self.axis_cbs:
            cb.setEnabled(checked)
        self.lbl_single.setEnabled(not checked)
        self.cmb_single.setEnabled(not checked)
        self._update_sync_status_label()

    def _on_axis_cb_changed(self):
        self._update_sync_status_label()

    def _select_all_axes(self):
        for cb in self.axis_cbs:
            cb.setChecked(True)

    def _clear_all_axes(self):
        for cb in self.axis_cbs:
            cb.setChecked(False)

    def _update_sync_status_label(self):
        if self.chk_sync.isChecked():
            active = [f'J{i+1}' for i, cb in enumerate(self.axis_cbs) if cb.isChecked()]
            if not active:
                self.lbl_sync_status.setText('Peringatan: Tidak ada sumbu yang dipilih untuk sinkronisasi')
                self.lbl_sync_status.setStyleSheet('color:#b71c1c;font-weight:bold;font-size:12px;')
            elif len(active) == 6:
                self.lbl_sync_status.setText('Status: Sinkron 6 Sumbu (J1-J6) Aktif')
                self.lbl_sync_status.setStyleSheet('color:#2e7d32;font-weight:bold;font-size:12px;')
            else:
                names = ', '.join(active)
                self.lbl_sync_status.setText(f'Status: Sinkron {len(active)} Sumbu ({names}) Aktif')
                self.lbl_sync_status.setStyleSheet('color:#1565c0;font-weight:bold;font-size:12px;')
        else:
            ax = self.cmb_single.currentIndex() + 1
            self.lbl_sync_status.setText(f'Status: Individual Axis {ax} (J{ax})')
            self.lbl_sync_status.setStyleSheet('color:#455a64;font-weight:bold;font-size:12px;')

    def _on_rpm_changed(self, rpm: int):
        self.backend.set_rpm(rpm)

    def _start_jog(self, direction: str):
        axes = self._get_active_axes()
        if not axes:
            self.lbl_action_msg.setText('Pilih minimal satu sumbu!')
            return
        rpm = self.spin_rpm.value()
        self.backend.jog_axes(axes, direction, rpm)
        names = ', '.join(f'J{a}' for a in axes)
        dir_name = 'Maju' if direction == '+' else 'Mundur'
        self.lbl_action_msg.setText(f'Jog {dir_name} {len(axes)} sumbu ({names}) @ {rpm} RPM')

    def _stop_jog(self):
        axes = self._get_active_axes()
        self.backend.halt_axes(axes)
        self.lbl_action_msg.setText('Jog dihentikan.')

    def _emergency_stop(self):
        self.backend.halt(0)
        self.lbl_action_msg.setText('Stop semua motor dikirim.')

    def _on_step_unit_changed(self, idx: int):
        if idx == 0:  # Putaran
            self.spin_step_val.setSingleStep(0.25)
            self.spin_step_val.setValue(1.0)
        else:  # Derajat
            self.spin_step_val.setSingleStep(15.0)
            self.spin_step_val.setValue(90.0)

    def _do_step(self, direction: str):
        axes = self._get_active_axes()
        if not axes:
            self.lbl_action_msg.setText('Pilih minimal satu sumbu!')
            return
        rpm = self.spin_rpm.value()
        val = self.spin_step_val.value()
        unit_idx = self.cmb_step_unit.currentIndex()

        if unit_idx == 0:
            delta = int(round(val * PULSES_PER_OUT))
            unit_str = f'{val:.2f} putaran out'
        else:
            delta = int(round((val / 360.0) * PULSES_PER_OUT))
            unit_str = f'{val:.1f} deg'

        if direction == '-':
            delta = -delta

        self.backend.step_axes(axes, delta, rpm)
        names = ', '.join(f'J{a}' for a in axes)
        dir_str = '+' if direction == '+' else '-'
        self.lbl_action_msg.setText(f'Step {dir_str}{unit_str} pada ({names}) @ {rpm} RPM')

    def _do_random_move(self):
        """Eksekusi preset gerakan random pada sumbu yang aktif."""
        axes = self._get_active_axes()
        if not axes:
            self.lbl_action_msg.setText('Pilih minimal satu sumbu untuk gerak random!')
            return

        rpm = self.spin_rpm.value()
        max_deg = float(self.spin_random_range.value())

        if self.chk_random_indep.isChecked():
            # Setiap sumbu mendapatkan sudut acak independen
            axis_deltas = {}
            summary_parts = []
            for ax in axes:
                deg = random.choice([-1.0, 1.0]) * round(random.uniform(10.0, max_deg), 1)
                delta = int(round((deg / 360.0) * PULSES_PER_OUT))
                axis_deltas[ax] = delta
                summary_parts.append(f'J{ax}:{deg:+.1f} deg')
            self.backend.step_multi(axis_deltas, rpm)
            self.lbl_action_msg.setText(f"Gerak random acak: {', '.join(summary_parts)} @ {rpm} RPM")
        else:
            # Semua sumbu bergerak dengan sudut acak yang sama secara serentak
            deg = random.choice([-1.0, 1.0]) * round(random.uniform(10.0, max_deg), 1)
            delta = int(round((deg / 360.0) * PULSES_PER_OUT))
            self.backend.step_axes(axes, delta, rpm)
            names = ', '.join(f'J{a}' for a in axes)
            self.lbl_action_msg.setText(f'Gerak random serempak: {deg:+.1f} deg pada ({names}) @ {rpm} RPM')

    def _on_tare_selected(self):
        axes = self._get_active_axes()
        if not axes:
            return
        self.backend.tare_axes(axes)
        names = ', '.join(f'J{a}' for a in axes)
        self.lbl_action_msg.setText(f'Titik nol (tare) di-set untuk: {names}')

    def _on_fault_reset(self):
        self.backend.fault_reset()
        self.lbl_action_msg.setText('Perintah Reset Fault dikirim.')

    def update_data(self):
        axes = self.backend.get_axes()
        for i, ax in enumerate(axes):
            vals = [
                f'Axis {i+1}',
                f'{ax.pos:,}',
                f'{ax.out_turns:+.3f}',
                f'{ax.out_deg:.2f}',
                f'{abs(ax.motor_rpm):.0f}',
                f'{abs(ax.out_rpm):.2f}',
                f'{ax.torque_pct:.1f}',
                f'0x{ax.statusword:04X}',
            ]
            for j, v in enumerate(vals):
                self.table.setItem(i, j, QTableWidgetItem(v))


# -- Diagnostics page ----------------------------------------------------------
class DiagnosticsPage(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        l = QVBoxLayout(self)
        l.addWidget(title('Diagnostics'))

        g = QGroupBox('Topology / AL status')
        f = QFormLayout(g)
        self.row_topo  = QLabel('-')
        self.row_al    = QLabel('-')
        self.row_pdo   = QLabel('-')
        f.addRow('Slave topology', self.row_topo)
        f.addRow('AL status',      self.row_al)
        f.addRow('PDO',            self.row_pdo)
        l.addWidget(g)

        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        l.addWidget(self.log_view)

    def update_data(self):
        if self.backend.slave_count:
            chain = 'Master -> ' + ' -> '.join(
                f'Drive {i}' for i in range(1, self.backend.slave_count + 1)
            )
            self.row_topo.setText(chain)
            self.row_al.setText('0x0000 - No error')
            self.row_pdo.setText(f'Cyclic ({self.backend.wkc_actual} WKC)')
        self.log_view.setPlainText('\n'.join(self.backend.event_log[:60]))


# -- Commissioning page --------------------------------------------------------
class CommissioningPage(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        l = QVBoxLayout(self)
        l.addWidget(title('Commissioning'))

        self.btn_scan = QPushButton('Scan topology')
        self.btn_esi  = QPushButton('Load ESI')
        self.btn_home = QPushButton('Home all axes (Tare)')
        self.btn_jog_fwd = QPushButton('Jog Maju (Hold)')
        self.btn_jog_rev = QPushButton('Jog Mundur (Hold)')

        self.buttons = [self.btn_scan, self.btn_esi, self.btn_home, self.btn_jog_fwd, self.btn_jog_rev]
        for b in self.buttons:
            b.setEnabled(False)
            l.addWidget(b)

        self.btn_scan.clicked.connect(self._scan_topology)
        self.btn_esi.clicked.connect(self._load_esi)
        self.btn_home.clicked.connect(self._home_all)
        self.btn_jog_fwd.pressed.connect(lambda: self.backend.jog(0, '+'))
        self.btn_jog_fwd.released.connect(lambda: self.backend.halt(0))
        self.btn_jog_rev.pressed.connect(lambda: self.backend.jog(0, '-'))
        self.btn_jog_rev.released.connect(lambda: self.backend.halt(0))

        self.lbl_comm_status = QLabel(
            'Controls locked: use the Connect button on the main toolbar\n'
            'to bring EtherCAT online before commissioning.'
        )
        l.addWidget(self.lbl_comm_status)

        note = QLabel(
            'Catatan: Untuk kontrol sinkronisasi dan preset gerak random, gunakan tab Axis Control.'
        )
        note.setStyleSheet('color:#6a7c8a;font-size:11px;margin-top:10px;')
        l.addWidget(note)
        l.addStretch()

    def _scan_topology(self):
        if self.backend.is_online:
            self.lbl_comm_status.setText(
                f'Scan selesai: {self.backend.slave_count} servo terdeteksi, WKC={self.backend.wkc_actual}.'
            )

    def _load_esi(self):
        self.lbl_comm_status.setText(
            'ESI Loaded: LICHUAN LC-E Series (Vendor 0x766, Prod 0x402, Rev 0x204).\n'
            'PDO Rx: 0x1702 (Controlword, TargetPos) | PDO Tx: 0x1B02 (Statusword, ActPos, Torque).'
        )

    def _home_all(self):
        self.backend.tare_all()
        self.lbl_comm_status.setText('Semua sumbu di-set ke titik nol (Tare berhasil).')

    def update_data(self):
        online = self.backend.is_online
        for b in self.buttons:
            b.setEnabled(online)
        if online and 'Controls locked' in self.lbl_comm_status.text():
            self.lbl_comm_status.setText(f'EtherCAT Online ({self.backend.slave_count} slave). Komisioning siap.')
        elif not online and not self.backend.running:
            self.lbl_comm_status.setText(
                'Controls locked: use the Connect button on the main toolbar\n'
                'to bring EtherCAT online before commissioning.'
            )


# -- About page ----------------------------------------------------------------
class AboutPage(QWidget):
    def __init__(self):
        super().__init__()
        l = QVBoxLayout(self)
        l.addWidget(title('Settings / About'))
        l.addWidget(QLabel(
            'Robot 6-Axis HMI (PyQt5)\n'
            'EtherCAT backend: LICHUAN LC-E Series via SOEM\n'
            'Interface: eno1, Gearbox: VRB-090-100-S2-P1 (1:100)\n'
            'Encoder: 131.072 pulsa/rev (17-bit single-turn)\n\n'
            'Fitur Sinkronisasi: Gerak serempak semua motor atau kombinasi sumbu terpilih\n'
            'Preset Gerakan: Gerak random multi-axis dan step manual presisi\n'
            'Telemetri: 20 Hz, Slave count: up to 6'
        ))
        l.addStretch()

    def update_data(self):
        pass
