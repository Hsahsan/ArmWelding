"""
EtherCAT Real Backend - 6-Axis Robot HMI
Menggantikan simulator dengan koneksi nyata ke ethercat_servo binary.
Membaca TELEMETRY dari stdout dan mengirim JOG/STEP/HALT/SET_RPM via stdin.
"""
import re
import subprocess
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

PULSES_PER_REV  = 131072.0   # Lichuan LC10E 17-bit
GEAR_RATIO      = 100.0      # Gearbox VRB-090-100-S2-P1
PULSES_PER_OUT  = PULSES_PER_REV * GEAR_RATIO  # 13_107_200

# Regex parser untuk TELEMETRY 6-slave
_TEL_RE = re.compile(
    r"TELEMETRY:\s+"
    r"pos1=(-?\d+)\s+sw1=([0-9A-Fa-f]+)\s+torq1=(-?\d+)\s+"
    r"pos2=(-?\d+)\s+sw2=([0-9A-Fa-f]+)\s+torq2=(-?\d+)\s+"
    r"(?:pos3=(-?\d+)\s+sw3=([0-9A-Fa-f]+)\s+torq3=(-?\d+)\s+)?"
    r"(?:pos4=(-?\d+)\s+sw4=([0-9A-Fa-f]+)\s+torq4=(-?\d+)\s+)?"
    r"(?:pos5=(-?\d+)\s+sw5=([0-9A-Fa-f]+)\s+torq5=(-?\d+)\s+)?"
    r"(?:pos6=(-?\d+)\s+sw6=([0-9A-Fa-f]+)\s+torq6=(-?\d+)\s+)?"
    r"wkc=(\d+)"
)

@dataclass
class AxisData:
    """Data real-time satu sumbu servo."""
    slave_id:    int   = 0
    raw_pos:     int   = 0       # posisi encoder motor (pulsa)
    statusword:  int   = 0       # CiA402 statusword 0x6041
    torque_raw:  int   = 0       # torsi raw (*0.1 = %)
    offset:      int   = 0       # tare offset

    # Kalkulasi
    motor_rpm:   float = 0.0
    out_turns:   float = 0.0
    out_deg:     float = 0.0
    out_rpm:     float = 0.0

    # Tracking untuk RPM
    _prev_pos:   int   = field(default=0, repr=False)
    _prev_time:  float = field(default_factory=time.time, repr=False)

    @property
    def pos(self) -> int:
        return self.raw_pos - self.offset

    def update(self, raw_pos: int, sw: int, torq: int):
        self.raw_pos    = raw_pos
        self.statusword = sw
        self.torque_raw = torq

        now = time.time()
        dt  = now - self._prev_time
        if dt >= 0.08:
            d = self.pos - self._prev_pos
            self.motor_rpm  = (d / PULSES_PER_REV) * (60.0 / dt)
            self._prev_pos  = self.pos
            self._prev_time = now

        self.out_turns = self.pos / PULSES_PER_OUT
        frac = self.out_turns % 1.0
        self.out_deg   = (frac if frac >= 0 else frac + 1.0) * 360.0
        self.out_rpm   = self.motor_rpm / GEAR_RATIO

    @property
    def torque_pct(self) -> float:
        return self.torque_raw * 0.1

    # CiA402 status bits
    @property
    def ready(self) -> bool:
        return bool(self.statusword & 0x0001)

    @property
    def switched_on(self) -> bool:
        return bool(self.statusword & 0x0002)

    @property
    def enabled(self) -> bool:
        return bool(self.statusword & 0x0004)

    @property
    def fault(self) -> bool:
        return bool(self.statusword & 0x0008)

    @property
    def target_reached(self) -> bool:
        return bool(self.statusword & 0x0400)

    @property
    def state_name(self) -> str:
        sw = self.statusword & 0x006F
        if self.fault: return "FAULT"
        if sw == 0x0040: return "SWITCH ON DISABLED"
        if sw == 0x0021: return "READY TO SWITCH ON"
        if sw == 0x0023: return "SWITCHED ON"
        if sw == 0x0027: return "OPERATION ENABLED"
        if sw == 0x0007: return "QUICK STOP"
        return f"UNKNOWN({self.statusword:04X})"


class EtherCATBackend:
    """
    Mengelola proses ethercat_servo dan streaming telemetri 6-axis.
    Thread-safe untuk dibaca dari Qt timer.
    """

    def __init__(self,
                 binary: str,
                 iface:  str = "eno1",
                 initial_rpm: int = 25):
        self.binary      = binary
        self.iface       = iface
        self.initial_rpm = initial_rpm
        self.current_rpm = initial_rpm

        self.axes: list[AxisData] = [AxisData(slave_id=i+1) for i in range(6)]
        self.wkc_actual   = 0
        self.wkc_expected = 0
        self.is_online    = False
        self.slave_count  = 0
        self.event_log: list[str] = []

        self._proc:   Optional[subprocess.Popen] = None
        self._lock    = threading.Lock()
        self._reader  = None
        self._on_telemetry: Optional[Callable] = None
        self._on_log:       Optional[Callable] = None

    # -- Callbacks ----------------------------------------------------------
    def on_telemetry(self, cb: Callable): self._on_telemetry = cb
    def on_log(self,       cb: Callable): self._on_log       = cb

    # -- Lifecycle ----------------------------------------------------------
    def start(self):
        """Jalankan ethercat_servo sebagai subprocess."""
        if self._proc and self._proc.poll() is None:
            return  # sudah berjalan
        cmd = [
            "sudo", self.binary,
            self.iface,
            "--control",
            "--force-brake-confirmed",
            f"--rpm", str(self.initial_rpm),
        ]
        self._log(f"[EXEC] {' '.join(cmd)}")
        self._proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self._reader = threading.Thread(
            target=self._read_loop, daemon=True
        )
        self._reader.start()

    def stop(self):
        """Kirim QUIT dan terminate proses."""
        self._send_raw("QUIT\n")
        time.sleep(0.3)
        if self._proc:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=3)
            except Exception:
                pass
        self.is_online = False
        self._log("[INFO] Backend dihentikan.")

    @property
    def running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    # -- Telemetry reader thread --------------------------------------------
    def _read_loop(self):
        for line in self._proc.stdout:
            line = line.rstrip()
            self._parse(line)
            self._log(line)
        self._log(f"[INFO] Backend selesai (exit={self._proc.returncode})")
        self.is_online = False

    def _parse(self, line: str):
        if "READY_FOR_CONTROL" in line:
            self.is_online = True
            m = re.search(r"slaves=(\d+)", line)
            if m:
                self.slave_count = int(m.group(1))
            self._log(f"[ONLINE] {self.slave_count} slave aktif")

        m = _TEL_RE.search(line)
        if not m: return

        def gi(n): return int(m.group(n)) if m.group(n) is not None else 0
        def gh(n): return int(m.group(n), 16) if m.group(n) is not None else 0

        data = [
            (gi(1),  gh(2),  gi(3)),   # axis 1
            (gi(4),  gh(5),  gi(6)),   # axis 2
            (gi(7),  gh(8),  gi(9)),   # axis 3
            (gi(10), gh(11), gi(12)),  # axis 4
            (gi(13), gh(14), gi(15)),  # axis 5
            (gi(16), gh(17), gi(18)),  # axis 6
        ]
        self.wkc_actual   = gi(19)
        self.wkc_expected = self.wkc_actual  # dari backend, expected=actual saat normal

        with self._lock:
            for i, (pos, sw, torq) in enumerate(data):
                self.axes[i].update(pos, sw, torq)

        if self._on_telemetry:
            self._on_telemetry(self.axes)

    def get_axes(self) -> list[AxisData]:
        with self._lock:
            return list(self.axes)

    # -- Command senders ----------------------------------------------------
    def _send_raw(self, cmd: str):
        if self._proc and self._proc.poll() is None and self._proc.stdin:
            try:
                self._proc.stdin.write(cmd)
                self._proc.stdin.flush()
            except BrokenPipeError:
                pass

    def jog(self, slave_id: int, direction: str, rpm: Optional[int] = None):
        """JOG slave_id (+/-). slave_id=0 = semua."""
        r = rpm if rpm is not None else self.current_rpm
        self._send_raw(f"JOG {slave_id} {direction} {r}\n")

    def halt(self, slave_id: int = 0):
        """HALT slave_id. 0 = STOP semua."""
        if slave_id == 0:
            self._send_raw("STOP\n")
        else:
            self._send_raw(f"HALT {slave_id}\n")

    def step(self, slave_id: int, delta: int, rpm: Optional[int] = None):
        """STEP slave_id delta [rpm]."""
        r = rpm if rpm is not None else self.current_rpm
        self._send_raw(f"STEP {slave_id} {delta} {r}\n")

    def jog_axes(self, slave_ids: list[int], direction: str, rpm: Optional[int] = None):
        """JOG beberapa sumbu secara serempak/bersamaan."""
        r = rpm if rpm is not None else self.current_rpm
        if not slave_ids:
            return
        active_cnt = self.slave_count if self.slave_count > 0 else 6
        all_active = set(range(1, active_cnt + 1))
        # Jika semua slave dipilih, gunakan JOG 0 untuk eksekusi serentak dalam satu siklus C++
        if set(slave_ids).issuperset(all_active):
            self._send_raw(f"JOG 0 {direction} {r}\n")
        else:
            cmds = "".join(f"JOG {sid} {direction} {r}\n" for sid in sorted(slave_ids))
            self._send_raw(cmds)

    def halt_axes(self, slave_ids: Optional[list[int]] = None):
        """HALT beberapa sumbu secara serempak. Jika None atau semua, kirim STOP global."""
        active_cnt = self.slave_count if self.slave_count > 0 else 6
        all_active = set(range(1, active_cnt + 1))
        if not slave_ids or set(slave_ids).issuperset(all_active):
            self._send_raw("STOP\n")
        else:
            cmds = "".join(f"HALT {sid}\n" for sid in sorted(slave_ids))
            self._send_raw(cmds)

    def step_axes(self, slave_ids: list[int], delta: int, rpm: Optional[int] = None):
        """STEP beberapa sumbu secara serempak/bersamaan."""
        r = rpm if rpm is not None else self.current_rpm
        if not slave_ids:
            return
        active_cnt = self.slave_count if self.slave_count > 0 else 6
        all_active = set(range(1, active_cnt + 1))
        if set(slave_ids).issuperset(all_active):
            self._send_raw(f"STEP 0 {delta} {r}\n")
        else:
            cmds = "".join(f"STEP {sid} {delta} {r}\n" for sid in sorted(slave_ids))
            self._send_raw(cmds)

    def step_multi(self, axis_deltas: dict[int, int], rpm: Optional[int] = None):
        """Kirim STEP dengan nilai delta berbeda per sumbu secara serempak."""
        r = rpm if rpm is not None else self.current_rpm
        if not axis_deltas:
            return
        cmds = "".join(f"STEP {sid} {delta} {r}\n" for sid, delta in sorted(axis_deltas.items()))
        self._send_raw(cmds)

    def set_rpm(self, rpm: int):
        self.current_rpm = max(0, min(3000, rpm))
        self._send_raw(f"SET_RPM {self.current_rpm}\n")

    def fault_reset(self):
        self._send_raw("FAULT_RESET\n")

    def tare(self, slave_id: int):
        """Set titik nol encoder slave (via offset lokal)."""
        with self._lock:
            if 1 <= slave_id <= 6:
                ax = self.axes[slave_id - 1]
                ax.offset = ax.raw_pos
        self._log(f"[TARE] Slave {slave_id} titik nol di-set.")

    def tare_axes(self, slave_ids: list[int]):
        """Set titik nol offset untuk daftar sumbu yang dipilih."""
        with self._lock:
            for sid in slave_ids:
                if 1 <= sid <= 6:
                    self.axes[sid - 1].offset = self.axes[sid - 1].raw_pos
        self._log(f"[TARE] Sumbu {slave_ids} titik nol di-set.")

    def tare_all(self):
        with self._lock:
            for ax in self.axes:
                ax.offset = ax.raw_pos
        self._log("[TARE] Semua sumbu titik nol di-set.")

    # -- Log ----------------------------------------------------------------
    def _log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        entry = f"[{ts}] {msg}"
        self.event_log = ([entry] + self.event_log)[:200]
        if self._on_log:
            self._on_log(entry)
