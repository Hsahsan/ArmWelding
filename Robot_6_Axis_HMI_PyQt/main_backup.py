"""Robot 6-axis HMI - original navigation structure, real EtherCAT backend."""
import os
import sys

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QListWidget, QStackedWidget,
    QWidget, QHBoxLayout, QVBoxLayout, QLabel, QPushButton, QLineEdit,
)

from ethercat_backend import EtherCATBackend
from ui_components import (
    STYLE, HomePage, AxisControlPage, DiagnosticsPage,
    CommissioningPage, AboutPage,
)

BINARY = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'build', 'ethercat_servo')
)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Robot 6-Axis HMI | EtherCAT')
        self.resize(1180, 720)

        self.backend = EtherCATBackend(BINARY, iface='eno1', initial_rpm=25)

        # Navigation sidebar (same as original)
        self.nav = QListWidget()
        self.nav.addItems([
            'Home', 'Axis Control', 'Diagnostics', 'Commissioning', 'Settings / About'
        ])
        self.nav.setFixedWidth(190)

        # Pages
        self.stack = QStackedWidget()
        self._pages = [
            HomePage(self.backend),
            AxisControlPage(self.backend),
            DiagnosticsPage(self.backend),
            CommissioningPage(self.backend),
            AboutPage(),
        ]
        for page in self._pages:
            self.stack.addWidget(page)

        # Toolbar: iface input + connect/disconnect
        toolbar = QWidget()
        tb_lay = QHBoxLayout(toolbar)
        tb_lay.setContentsMargins(6, 4, 6, 4)
        tb_lay.addWidget(QLabel('Interface:'))
        self.txt_iface = QLineEdit('eno1')
        self.txt_iface.setFixedWidth(80)
        tb_lay.addWidget(self.txt_iface)
        self.btn_connect = QPushButton('Connect')
        self.btn_connect.clicked.connect(self._connect)
        self.btn_disc = QPushButton('Disconnect')
        self.btn_disc.clicked.connect(self._disconnect)
        tb_lay.addWidget(self.btn_connect)
        tb_lay.addWidget(self.btn_disc)
        tb_lay.addStretch()
        self.lbl_status = QLabel('OFFLINE')
        self.lbl_status.setStyleSheet('color:red;font-weight:bold')
        tb_lay.addWidget(self.lbl_status)

        # Main layout (same structure as original)
        content = QWidget()
        c_lay = QHBoxLayout(content)
        c_lay.addWidget(self.nav)
        c_lay.addWidget(self.stack, 1)

        root = QWidget()
        r_lay = QVBoxLayout(root)
        r_lay.setContentsMargins(0, 0, 0, 0)
        r_lay.setSpacing(0)
        r_lay.addWidget(toolbar)
        r_lay.addWidget(content, 1)
        self.setCentralWidget(root)

        self.nav.currentRowChanged.connect(self.stack.setCurrentIndex)
        self.nav.setCurrentRow(0)

        # Refresh timer: 50 ms (20 Hz) untuk responsivitas telemetri posisi real-time
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def refresh(self):
        # Update status label
        if self.backend.is_online:
            self.lbl_status.setText(
                f'OP - {self.backend.slave_count} slaves - WKC {self.backend.wkc_actual}'
            )
            self.lbl_status.setStyleSheet('color:green;font-weight:bold')
        elif self.backend.running:
            self.lbl_status.setText('CONNECTING...')
            self.lbl_status.setStyleSheet('color:orange;font-weight:bold')
        else:
            self.lbl_status.setText('OFFLINE')
            self.lbl_status.setStyleSheet('color:red;font-weight:bold')

        # Update current page
        current = self.stack.currentWidget()
        if current and hasattr(current, 'update_data'):
            current.update_data()

    def _connect(self):
        self.backend.iface = self.txt_iface.text().strip() or 'eno1'
        self.backend.start()

    def _disconnect(self):
        self.backend.stop()

    def closeEvent(self, e):
        self.backend.stop()
        super().closeEvent(e)


if __name__ == '__main__':
    app = QApplication(sys.argv)
    app.setStyleSheet(STYLE)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
