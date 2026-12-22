"""Threaded bridge to the real SOEM process; no generated telemetry.

All motion entry points validate fresh measured state, a declared URDF zero,
CiA402 enable state, joint limits, pulse range and speed before writing stdin.
"""
import json
import math
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time
from dataclasses import dataclass, field, replace
from typing import Optional

from kinematics import PULSES_PER_REV, GEAR_RATIOS, JOINT_LIMITS, JOINT_SIGNS

ZERO_OFFSETS_FILE = Path(__file__).resolve().parent / 'zero_offsets.json'

_AXIS_RE = re.compile(r'pos(\d+)=(-?\d+)\s+sw\1=([\da-fA-F]+)\s+torq\1=(-?\d+)')


@dataclass
class AxisData:
    slave_id: int = 0
    gear_ratio: float = 100.0
    sign: int = 1
    raw_pos: int = 0
    statusword: int = 0
    torque_raw: int = 0
    torque_valid: bool = False
    error_code: Optional[int] = None
    offset: int = 0
    motor_rpm: float = 0.0
    out_turns: float = 0.0
    out_deg: float = 0.0
    out_rpm: float = 0.0
    received_at: float = 0.0
    referenced: bool = False
    _prev_pos: Optional[int] = field(default=None, repr=False)
    _prev_time: float = field(default=0.0, repr=False)

    @property
    def pulses_per_out(self):
        return PULSES_PER_REV * self.gear_ratio

    @property
    def pulses_per_deg(self):
        return self.pulses_per_out / 360.0

    @property
    def pos(self):
        return self.raw_pos - self.offset

    def raw_bounds(self, lower_deg, upper_deg):
        if self.sign > 0:
            return (self.offset + math.ceil(lower_deg * self.pulses_per_deg),
                    self.offset + math.floor(upper_deg * self.pulses_per_deg))
        return (self.offset + math.ceil(-upper_deg * self.pulses_per_deg),
                self.offset + math.floor(-lower_deg * self.pulses_per_deg))

    def update(self, raw_pos, sw, torq, now=None, torque_valid=False, error_code=None):
        now = time.monotonic() if now is None else now
        self.raw_pos, self.statusword, self.torque_raw = raw_pos, sw, torq
        self.torque_valid = torque_valid
        self.error_code = error_code
        if self._prev_pos is not None and now - self._prev_time > 0:
            self.motor_rpm = ((raw_pos - self._prev_pos) / PULSES_PER_REV) * 60 / (now - self._prev_time)
        self._prev_pos, self._prev_time, self.received_at = raw_pos, now, now
        self.out_turns = (self.sign * self.pos) / self.pulses_per_out
        self.out_deg = (self.sign * self.pos) / self.pulses_per_deg
        self.out_rpm = (self.sign * self.motor_rpm) / self.gear_ratio

    @property
    def torque_pct(self):
        return self.torque_raw * 0.1

    @property
    def enabled(self):
        return self.statusword & 0x006F == 0x0027

    @property
    def fault(self):
        return bool(self.statusword & 0x0008)

    @property
    def warning(self):
        return bool(self.statusword & 0x0080)

    @property
    def ready(self):
        return bool(self.statusword & 1)

    @property
    def switched_on(self):
        return bool(self.statusword & 2)

    @property
    def target_reached(self):
        return bool(self.statusword & 0x0400)

    @property
    def state_name(self):
        if self.fault:
            return 'FAULT'
        return {0x0040: 'SWITCH ON DISABLED', 0x0021: 'READY TO SWITCH ON',
                0x0023: 'SWITCHED ON', 0x0027: 'OPERATION ENABLED',
                0x0007: 'QUICK STOP'}.get(self.statusword & 0x006F, 'NOT READY')


class EtherCATBackend:
    TELEMETRY_TIMEOUT = 0.5
    MAX_MOTOR_RPM = 500
    MAX_PATH_WAYPOINTS = 400
    WELD_SLAVE_ID = 6

    def __init__(self, binary, iface='eno1', initial_rpm=25, event_log_path=None, zero_offsets_path=None):
        self.binary, self.iface = binary, iface
        self.initial_rpm = self.current_rpm = max(1, min(self.MAX_MOTOR_RPM, int(initial_rpm)))
        self.axes = [AxisData(slave_id=i + 1, gear_ratio=ratio, sign=JOINT_SIGNS[i])
                     for i, ratio in enumerate(GEAR_RATIOS)]
        self.wkc_actual = self.wkc_expected = 0
        self.slave_count = 0
        self.bus_state = 'OFFLINE'
        self.cycle_ms = None
        self.event_log = []
        self.last_error = ''
        self.brake_auto_axes = set()
        self.weld_active = False
        self.free_drive_active = False
        self.start_protocol = 0
        self.motion_state = 'OFFLINE'
        self.motion_busy = False
        self.pending_start = None
        self.ack_request_id = 0
        self._start_sent_at = 0.0
        self._next_request = 0
        self._stop_pending = False
        self._controller_ready = False
        self._ready_at = 0.0
        self._proc = self._reader = None
        self._lock = threading.RLock()
        self._write_lock = threading.Lock()
        self._on_telemetry = self._on_log = None
        self._closing = False
        self._provisioning_eeprom = False
        self._stopping = threading.Event()
        self._watchdog = None
        self._cleanup = None
        self._event_log_handler = None
        if event_log_path is not None:
            try:
                log_path = Path(event_log_path)
                log_path.parent.mkdir(parents=True, exist_ok=True)
                self._event_log_handler = RotatingFileHandler(
                    log_path, maxBytes=1024 * 1024, backupCount=2, encoding='utf-8')
            except OSError as exc:
                self._log(f'[LOG ERROR] Unable to save controller events: {exc}')
        self._zero_offsets_path = Path(zero_offsets_path) if zero_offsets_path is not None else None
        self._saved_zero_offsets = self._load_zero_offsets()
        self._auto_ref_checked = set()

    def _load_zero_offsets(self):
        if self._zero_offsets_path is None or not self._zero_offsets_path.exists():
            return {}
        try:
            data = json.loads(self._zero_offsets_path.read_text(encoding='utf-8'))
            raw_map = data.get('offsets') if isinstance(data, dict) else None
            if not isinstance(raw_map, dict):
                raise ValueError('offsets must be a JSON object')
            loaded = {}
            for key, val in raw_map.items():
                sid = int(key)
                if not 1 <= sid <= 6 or type(val) is not int:
                    raise ValueError(f'Invalid zero offset entry {key!r}: {val!r}')
                loaded[sid] = val
            return loaded
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self._log(f'[ZERO WARN] Unable to read saved zero offsets: {exc}')
            return {}

    def _save_zero_offsets(self):
        if self._zero_offsets_path is None:
            return
        path = self._zero_offsets_path
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {'offsets': {str(sid): self._saved_zero_offsets[sid]
                               for sid in sorted(self._saved_zero_offsets)}}
        fd, temporary = tempfile.mkstemp(prefix='.zero-', suffix='.json', dir=path.parent)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as handle:
                json.dump(payload, handle, indent=2)
                handle.write('\n')
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, path)
            if os.geteuid() == 0 and os.environ.get('SUDO_UID') and os.environ.get('SUDO_GID'):
                os.chown(path, int(os.environ['SUDO_UID']), int(os.environ['SUDO_GID']))
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)

    def on_telemetry(self, callback):
        self._on_telemetry = callback

    def on_log(self, callback):
        self._on_log = callback

    @property
    def running(self):
        return self._proc is not None and self._proc.poll() is None

    @property
    def is_online(self):
        with self._lock:
            return (self._controller_ready and 0 < self.slave_count <= 6
                    and all(time.monotonic() - a.received_at < self.TELEMETRY_TIMEOUT
                            for a in self.axes[:self.slave_count]))

    @property
    def full_feedback(self):
        return self.slave_count == 6 and self.is_online

    @property
    def referenced(self):
        return self.full_feedback and all(a.referenced for a in self.get_axes())

    @property
    def can_move(self):
        return self.referenced and self._motion_ready(range(1, 7), report=False)

    @property
    def can_move_active(self):
        with self._lock:
            if not self.is_online or self.slave_count == 0:
                return False
            active = range(1, self.slave_count + 1)
            return all(self.axes[sid - 1].referenced for sid in active) and self._motion_ready(active, report=False)

    def can_jog(self, slave_id):
        with self._lock:
            return self._motion_ready([slave_id], report=False)

    @property
    def brake_auto_ready(self):
        return (self.is_online and set(range(1, self.slave_count + 1)).issubset(self.brake_auto_axes))

    def start(self, brake_confirmed=False):
        if self.running:
            return True
        if self._provisioning_eeprom:
            return self._reject('Wait for EEPROM brake provisioning to finish before connecting.')
        if not brake_confirmed:
            return self._reject('Confirm the automatic brake relay wiring and secured load before connecting.')
        if not os.path.isfile(self.binary) or not os.access(self.binary, os.X_OK):
            return self._reject(f'SOEM executable not found: {self.binary}')
        if not re.fullmatch(r'[A-Za-z0-9_.:-]{1,15}', self.iface):
            return self._reject('Invalid network interface name.')
        saved_offsets = self._load_zero_offsets()
        with self._lock:
            self.axes = [AxisData(slave_id=i + 1, gear_ratio=r, sign=JOINT_SIGNS[i])
                         for i, r in enumerate(GEAR_RATIOS)]
            self._saved_zero_offsets = saved_offsets
            self._auto_ref_checked.clear()
            self.slave_count = self.wkc_actual = self.wkc_expected = 0
            self._controller_ready = False
            self.cycle_ms = None
            self.last_error = ''
            self.brake_auto_axes.clear()
            self.weld_active = False
            self.free_drive_active = False
            self.start_protocol = 0
            self.motion_state = 'CONNECTING'
            self.motion_busy = False
            self.pending_start = None
            self.ack_request_id = 0
            self._stop_pending = False
            self.bus_state = 'CONNECTING'
        # The GUI confirmation is explicit. Never invoke a password prompt on
        # the command pipe; sudo -n fails clearly when launched without rights.
        cmd = [self.binary, self.iface, '--control', '--force-brake-confirmed', '--rpm', str(self.current_rpm)]
        if os.geteuid() != 0:
            cmd = ['sudo', '-n'] + cmd
        try:
            self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                          stderr=subprocess.STDOUT, text=True, bufsize=1)
        except OSError as exc:
            self.bus_state = 'OFFLINE'
            return self._reject(str(exc))
        self._stopping.clear()
        self._closing = False
        self._provisioning_eeprom = False
        self._log(f"[EXEC] {' '.join(cmd)}")
        self._reader = threading.Thread(target=self._read_loop, args=(self._proc,), daemon=True)
        self._reader.start()
        self._watchdog = threading.Thread(target=self._watch_feedback, daemon=True)
        self._watchdog.start()
        return True

    def stop(self, wait=False):
        self._stopping.set()
        with self._lock:
            self.pending_start = None
            self.weld_active = False
            self.free_drive_active = False
            self.motion_state = 'OFFLINE'
        if self._closing:
            if wait and self._cleanup is not None and self._cleanup is not threading.current_thread():
                self._cleanup.join(timeout=5)
            return
        proc = self._proc
        self._controller_ready = False
        self.bus_state = 'OFFLINE'
        if not proc or proc.poll() is not None:
            return
        self._closing = True
        self._send_raw('STOP\nQUIT\n')

        def finish():
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            finally:
                self._closing = False
        self._provisioning_eeprom = False
        if wait:
            finish()
            if self._reader is not None and self._reader is not threading.current_thread():
                self._reader.join(timeout=1)
        else:
            self._cleanup = threading.Thread(target=finish, daemon=True)
            self._cleanup.start()

    def _watch_feedback(self):
        while not self._stopping.wait(0.1):
            if not self.running:
                break
            if self.pending_start is not None and time.monotonic() - self._start_sent_at > 12:
                self._reject('Start acknowledgement timeout; stopping controller.')
                self.stop()
                break
            if (self._controller_ready and time.monotonic() - self._ready_at > self.TELEMETRY_TIMEOUT
                    and not self.is_online):
                self._reject('Feedback timeout; stopping the SOEM process.')
                self.stop()
                break

    def _read_loop(self, proc):
        try:
            for line in proc.stdout:
                line = line.rstrip()
                self._parse(line)
                if not line.startswith('TELEMETRY:'):
                    self._log(line)
        finally:
            proc.wait()
            proc.stdout.close()
            with self._write_lock:
                if proc.stdin:
                    proc.stdin.close()
            if proc is self._proc:
                self._controller_ready = False
                self.pending_start = None
                self.weld_active = False
                self.free_drive_active = False
                self.motion_state = 'OFFLINE'
                self.bus_state = 'OFFLINE'
                self._stopping.set()
                self._log(f'[EXIT] SOEM process ended ({proc.returncode}).')

    def _parse(self, line):
        er731 = re.fullmatch(r'ER731_RESET_DONE: slave=([1-6])', line)
        if er731:
            sid = int(er731.group(1))
            with self._lock:
                self._auto_ref_checked.add(sid)
                self.axes[sid - 1].referenced = False
            self._log(f'[ZERO WARN] J{sid} multi-turn encoder direset (Er.731); klik Set URDF zero ulang sebelum gerak.')
            return
        zero_logs = []
        with self._lock:
            brake = re.fullmatch(r'BRAKE_AUTO_CONFIG: slave=([1-6]) do2_function=9 do2_logic=1 source=0 force=0', line)
            if brake:
                self.brake_auto_axes.add(int(brake.group(1)))
            if line.startswith('BRAKE_AUTO_ERROR:'):
                self.last_error = line
                self.brake_auto_axes.clear()
            if line.startswith('PROFILE_CONFIG_ERROR:'):
                self.last_error = line
                self._controller_ready = False
            weld = re.fullmatch(
                r'WELD_OUTPUT: state=([01]) slave=6 (?:mode=60FE force=[04] mask=0x[0-9A-Fa-f]{8} out=0x[0-9A-Fa-f]{8}|do1_function=[01] do1_logic=[01])(?: do_mon=\S+)?',
                line,
            )
            if weld:
                self.weld_active = weld.group(1) == '1'
            if line.startswith('WELD_ERROR:'):
                self.last_error = line
                self.weld_active = False
            # State/ack packets keep enable and brake waiting visible without
            # blocking the reader or requiring the servo to be enabled first.
            state = re.search(r'(?:motion_state|state)=([A-Z_]+)', line)
            busy = re.search(r'(?:motion_busy|busy)=([01])', line)
            request = re.search(r'(?:request_id|request)=(\d+)', line)
            if state and busy and request:
                self.motion_state = state.group(1)
                self.motion_busy = busy.group(1) == '1'
                self.free_drive_active = self.motion_state == 'FREE_DRIVE'
                if self.motion_state not in ('ACTIVE', 'STANDBY', 'BRAKE_WAIT'):
                    self.weld_active = False
                request_id = int(request.group(1))
                self.ack_request_id = request_id
                if line.startswith('STOP_ACK:'):
                    self._stop_pending = False
                if self.pending_start == request_id and self.motion_state in ('ACTIVE', 'FREE_DRIVE', 'FAULT', 'STANDBY'):
                    self.pending_start = None
                if self.motion_state == 'FAULT':
                    self.last_error = line
            if line.startswith('START_REJECTED:'):
                if request and self.pending_start == int(request.group(1)):
                    self.pending_start = None
                self.last_error = line
            expected = re.search(r'(?:expected WKC|expected_wkc)\s*[=:]\s*(\d+)', line)
            if expected:
                self.wkc_expected = int(expected.group(1))
            cycle = re.search(r'cycle_ns=(\d+)', line)
            if cycle:
                self.cycle_ms = int(cycle.group(1)) / 1e6
            if 'READY_FOR_CONTROL:' in line:
                count = re.search(r'slaves=(\d+)', line)
                if count:
                    self.slave_count = int(count.group(1))
                protocol = re.search(r'start_protocol=(\d+)', line)
                self.start_protocol = int(protocol.group(1)) if protocol else 0
                self._controller_ready = True
                self._ready_at = time.monotonic()
                self.bus_state = 'OP'
            if not line.startswith('TELEMETRY:'):
                return
            records = {int(sid): (int(pos), int(sw, 16), int(torque))
                       for sid, pos, sw, torque in _AXIS_RE.findall(line)}
            wkc = re.search(r'\bwkc=(-?\d+)', line)
            if not wkc or not 0 < self.slave_count <= 6 or any(sid not in records for sid in range(1, self.slave_count + 1)):
                return
            self.wkc_actual = int(wkc.group(1))
            torque_valid = {int(sid): value == '1' for sid, value in
                            re.findall(r'\btorque_valid([1-6])=([01])\b', line)}
            errors = {int(sid): int(value, 16) for sid, value in
                      re.findall(r'\berr([1-6])=([0-9a-fA-F]{4})\b', line)}
            now = time.monotonic()
            valid_wkc = self.wkc_actual == self.wkc_expected
            for sid in range(1, self.slave_count + 1):
                axis = self.axes[sid - 1]
                raw_pos = records[sid][0]
                if valid_wkc and not axis.referenced and sid not in self._auto_ref_checked and sid in self._saved_zero_offsets:
                    self._auto_ref_checked.add(sid)
                    saved_offset = self._saved_zero_offsets[sid]
                    cand_deg = (axis.sign * (raw_pos - saved_offset)) / axis.pulses_per_deg
                    low, high = JOINT_LIMITS[sid - 1][2:4]
                    if low - 1e-4 <= cand_deg <= high + 1e-4:
                        axis.offset = saved_offset
                        axis.referenced = True
                        zero_logs.append(f'[ZERO] Restored saved zero offset for J{sid} (offset={saved_offset}, angle={cand_deg:.2f} deg).')
                    else:
                        zero_logs.append(f'[ZERO WARN] Saved zero offset for J{sid} ({saved_offset}) yields {cand_deg:.1f} deg (outside URDF limits); set URDF zero again.')
                axis.update(*records[sid], now=now,
                            torque_valid=torque_valid.get(sid, False),
                            error_code=errors.get(sid) if valid_wkc else None)
        for msg in zero_logs:
            self._log(msg)
        if self._on_telemetry:
            self._on_telemetry(self.get_axes())

    def get_axes(self):
        with self._lock:
            return [replace(axis) for axis in self.axes]

    def _send_raw(self, command):
        error = None
        with self._write_lock:
            if not self.running or not self._proc.stdin:
                return False
            try:
                self._proc.stdin.write(command)
                self._proc.stdin.flush()
                return True
            except (BrokenPipeError, OSError, ValueError) as exc:
                error = str(exc)
        # Avoid taking the telemetry lock while holding the writer lock.
        return self._reject(f'SOEM command failed: {error}')

    def _reject(self, message):
        self.last_error = message
        self._log('[REJECTED] ' + message)
        return False

    def _motion_ready(self, slave_ids, report=True):
        reason = ''
        ids = list(slave_ids)
        if not ids or any(type(sid) is not int or not 1 <= sid <= min(self.slave_count, 6) for sid in ids):
            reason = 'Requested axis is not present on the bus.'
        elif not self.is_online or not self.wkc_expected or self.wkc_actual != self.wkc_expected:
            reason = 'Fresh feedback and a valid working counter are required.'
        elif not set(ids).issubset(self.brake_auto_axes):
            reason = 'Automatic DO2 brake relay configuration has not been verified.'
        elif any(not self.axes[sid - 1].referenced for sid in ids):
            reason = 'Set the URDF zero reference before commanding a joint.'
        elif self.pending_start is not None or self._stop_pending or self.motion_state != 'ACTIVE':
            reason = 'Press Start to enable the servo and release the automatic brake first.'
        elif any(not self.axes[sid - 1].enabled for sid in ids):
            reason = 'A requested drive is not operation enabled.'
        elif any(not JOINT_LIMITS[sid - 1][2] - 1e-7 <= self.axes[sid - 1].out_deg <= JOINT_LIMITS[sid - 1][3] + 1e-7 for sid in ids):
            reason = 'A measured joint position is outside its URDF limits.'
        if reason:
            return self._reject(reason) if report else False
        return True

    @property
    def start_block_reason(self):
        with self._lock:
            if not self.is_online:
                return 'Controller offline: Connect first.'
            if self.start_protocol != 2:
                return 'Controller protocol is outdated: disconnect and restart the updated controller.'
            if self.pending_start is not None:
                return 'Starting: enabling servo and waiting for brake release.'
            if self._stop_pending or self.motion_busy:
                return 'Controller is busy or stopping; wait for completion.'
            if self.motion_state not in ('STANDBY', 'ACTIVE', 'FREE_DRIVE'):
                return f'Controller state {self.motion_state}; resolve the fault or reconnect.'
            if not self.wkc_expected or self.wkc_actual != self.wkc_expected:
                return 'Working counter mismatch; check EtherCAT.'
            if not self.brake_auto_ready:
                return 'DO2 BK (P04.04=9, P04.05=1) brake configuration has not been verified.'
            for axis in self.axes[:self.slave_count]:
                if not axis.referenced:
                    return f'J{axis.slave_id}: set the mechanical URDF zero reference first.'
                if axis.fault:
                    return f'J{axis.slave_id}: drive fault must be resolved before Start.'
                if axis.statusword & 0x006f not in (0x0040, 0x0021, 0x0023, 0x0027):
                    return f'J{axis.slave_id}: drive is not ready to enable.'
                low, high = JOINT_LIMITS[axis.slave_id - 1][2:4]
                if not low - 1e-7 <= axis.out_deg <= high + 1e-7:
                    return f'J{axis.slave_id}: measured joint exceeds URDF limits.'
            return ''

    @property
    def can_start(self):
        return not self.start_block_reason

    def start_target(self, target_deg_dict, rpm=None):
        """Atomic absolute targets; the controller owns enable → brake delay → PP."""
        with self._lock:
            reason = self.start_block_reason
            if reason:
                return self._reject(reason)
            if (any(type(sid) is not int for sid in target_deg_dict)
                    or set(target_deg_dict) != set(range(1, self.slave_count + 1))):
                return self._reject('Start requires one target for every connected drive.')
            try:
                speed = self.current_rpm if rpm is None else float(rpm)
                if not math.isfinite(speed) or speed != int(speed) or not 1 <= speed <= self.MAX_MOTOR_RPM:
                    raise ValueError(f'Motor speed must be 1–{self.MAX_MOTOR_RPM} RPM.')
                targets = []
                for sid in range(1, self.slave_count + 1):
                    target = float(target_deg_dict[sid])
                    if not math.isfinite(target):
                        raise ValueError('Joint targets must be finite.')
                    axis = self.axes[sid - 1]
                    lower, upper = JOINT_LIMITS[sid - 1][2:4]
                    low_raw, high_raw = axis.raw_bounds(lower, upper)
                    raw = axis.offset + round(axis.sign * target * axis.pulses_per_deg)
                    raw = max(low_raw, min(high_raw, raw))
                    if not -(2 ** 31) <= raw < 2 ** 31:
                        raise ValueError('Absolute target exceeds the signed 32-bit drive range.')
                    targets.append(raw)
            except (ValueError, TypeError, OverflowError) as exc:
                return self._reject(str(exc))
            if self.motion_state == 'STANDBY' and self.weld_active:
                self._send_raw('WELD 0\n')
                self.weld_active = False
            self._next_request += 1
            self.pending_start = self._next_request
            self._start_sent_at = time.monotonic()
            command = f'START_TARGETS {self.pending_start} {int(speed)} {len(targets)} ' + ' '.join(map(str, targets)) + '\n'
            if not self._send_raw(command):
                self.pending_start = None
                return self._reject('Unable to send Start to the controller.')
            self._log('[START SENT] ' + command.strip())
            return True

    def start_path(self, waypoints_deg, rpm=None):
        """Atomic multi-waypoint synchronized 250 Hz CSP path (MoveL) with S-curve profile."""
        with self._lock:
            reason = self.start_block_reason
            if reason:
                return self._reject(reason)
            if not waypoints_deg or len(waypoints_deg) > self.MAX_PATH_WAYPOINTS:
                return self._reject(f'Linear path requires 1–{self.MAX_PATH_WAYPOINTS} waypoints.')
            try:
                speed = self.current_rpm if rpm is None else float(rpm)
                if not math.isfinite(speed) or speed != int(speed) or not 1 <= speed <= self.MAX_MOTOR_RPM:
                    raise ValueError(f'Motor speed must be 1–{self.MAX_MOTOR_RPM} RPM.')
                flat_targets = []
                for wp in waypoints_deg:
                    if isinstance(wp, dict):
                        if (any(type(sid) is not int for sid in wp)
                                or set(wp) != set(range(1, self.slave_count + 1))):
                            raise ValueError('Each path waypoint requires one target for every connected drive.')
                        vals = [wp[sid] for sid in range(1, self.slave_count + 1)]
                    else:
                        if len(wp) < self.slave_count:
                            raise ValueError('Each path waypoint requires angles for every connected drive.')
                        vals = [wp[sid - 1] for sid in range(1, self.slave_count + 1)]
                    for sid, val in enumerate(vals, 1):
                        deg = float(val)
                        if not math.isfinite(deg):
                            raise ValueError('Path waypoint angles must be finite.')
                        axis = self.axes[sid - 1]
                        lower, upper = JOINT_LIMITS[sid - 1][2:4]
                        if not lower - 1e-4 <= deg <= upper + 1e-4:
                            raise ValueError(f'J{sid}: waypoint {deg:.2f}° exceeds URDF limits.')
                        low_raw, high_raw = axis.raw_bounds(lower, upper)
                        raw = axis.offset + round(axis.sign * deg * axis.pulses_per_deg)
                        raw = max(low_raw, min(high_raw, raw))
                        if not -(2 ** 31) <= raw < 2 ** 31:
                            raise ValueError('Absolute path target exceeds the signed 32-bit drive range.')
                        flat_targets.append(raw)
            except (ValueError, TypeError, OverflowError) as exc:
                return self._reject(str(exc))
            if self.motion_state == 'STANDBY' and self.weld_active:
                self._send_raw('WELD 0\n')
                self.weld_active = False
            self._next_request += 1
            self.pending_start = self._next_request
            self._start_sent_at = time.monotonic()
            wp_count = len(waypoints_deg)
            command = (
                f'START_PATH {self.pending_start} {int(speed)} {self.slave_count} {wp_count} '
                + ' '.join(map(str, flat_targets)) + '\n'
            )
            if not self._send_raw(command):
                self.pending_start = None
                return self._reject('Unable to send linear path to the controller.')
            last_wp = flat_targets[-self.slave_count:]
            self._log(
                f'[PATH SENT] START_PATH {self.pending_start} {int(speed)} {self.slave_count} '
                f'{wp_count} end={" ".join(map(str, last_wp))}'
            )
            return True

    def blend_target(self, targets_deg, rpm=None):
        """Send an on-the-fly blended waypoint while servo is ACTIVE (no Halt, no BrakeWait)."""
        with self._lock:
            if (not self.is_online or self.slave_count == 0
                    or self.motion_state != 'ACTIVE' or self.pending_start is not None
                    or self._stop_pending):
                return self._reject('Blending requires an active EtherCAT servo.')
            if not self.wkc_expected or self.wkc_actual != self.wkc_expected:
                return self._reject('Working counter mismatch; check EtherCAT.')
            if set(targets_deg) != set(range(1, self.slave_count + 1)):
                return self._reject('All connected axes must be provided in a blended target.')
            try:
                speed = self.current_rpm if rpm is None else float(rpm)
                if not math.isfinite(speed) or speed != int(speed) or not 1 <= speed <= self.MAX_MOTOR_RPM:
                    raise ValueError(f'Motor speed must be 1–{self.MAX_MOTOR_RPM} RPM.')
                targets = []
                for sid in range(1, self.slave_count + 1):
                    axis = self.axes[sid - 1]
                    if not axis.referenced or axis.fault or not axis.enabled:
                        raise ValueError(f'J{sid}: axis is not ready for blended motion.')
                    deg = float(targets_deg[sid])
                    if not math.isfinite(deg):
                        raise ValueError('Target angles must be finite numbers.')
                    lower, upper = JOINT_LIMITS[sid - 1][2:4]
                    if not lower - 1e-7 <= deg <= upper + 1e-7:
                        raise ValueError(f'J{sid}: target {deg:.2f}° exceeds URDF limits.')
                    low_pulse, high_pulse = axis.raw_bounds(lower, upper)
                    raw = axis.offset + int(round(axis.sign * deg * axis.pulses_per_deg))
                    raw = max(low_pulse, min(high_pulse, raw))
                    if not -(2 ** 31) <= raw < 2 ** 31:
                        raise ValueError('Absolute target exceeds the signed 32-bit drive range.')
                    targets.append(raw)
            except (ValueError, TypeError, OverflowError) as exc:
                return self._reject(str(exc))
            command = f'BLEND_TARGETS {int(speed)} {len(targets)} ' + ' '.join(map(str, targets)) + '\n'
            if not self._send_raw(command):
                return self._reject('Unable to send blended waypoint to the controller.')
            return True

    def step_multi(self, axis_deltas, rpm=None):
        """Bound each measured-position-relative target, then send one batch.

        The C++ PP profiles are independent; this is not a synchronized MoveJ
        planner and must not be represented as one in the interface.
        """
        with self._lock:
            if not self._motion_ready(axis_deltas):
                return False
            try:
                speed = self.current_rpm if rpm is None else float(rpm)
                if not math.isfinite(speed) or speed != int(speed) or not 1 <= speed <= self.MAX_MOTOR_RPM:
                    raise ValueError(f'Motor speed must be 1–{self.MAX_MOTOR_RPM} RPM.')
                commands = []
                for sid, delta in sorted(axis_deltas.items()):
                    if not math.isfinite(delta) or delta != int(delta):
                        raise ValueError('Pulse deltas must be finite integers.')
                    axis = self.axes[sid - 1]
                    lower, upper = JOINT_LIMITS[sid - 1][2:4]
                    low_pulse, high_pulse = axis.raw_bounds(lower, upper)
                    if not low_pulse <= axis.raw_pos <= high_pulse:
                        raise ValueError(f'J{sid} measured position is outside its limits.')
                    target = max(low_pulse, min(high_pulse, axis.raw_pos + int(delta)))
                    delta = target - axis.raw_pos
                    if not -(2 ** 31) <= target < 2 ** 31 or not -(2 ** 31) <= delta < 2 ** 31:
                        raise ValueError('Encoder target exceeds the signed 32-bit drive range.')
                    if delta:
                        commands.append(f'STEP {sid} {delta} {int(speed)}\n')
            except (TypeError, ValueError, OverflowError) as exc:
                return self._reject(str(exc))
            return self._send_raw(''.join(commands)) if commands else True

    def step(self, slave_id, delta, rpm=None):
        ids = range(1, self.slave_count + 1) if slave_id == 0 else [slave_id]
        return self.step_multi({sid: delta for sid in ids}, rpm)

    def step_axes(self, slave_ids, delta, rpm=None):
        return self.step_multi({sid: delta for sid in slave_ids}, rpm)

    def step_deg(self, slave_id, delta_deg, rpm=None):
        if type(slave_id) is not int or not 1 <= slave_id <= 6 or not math.isfinite(delta_deg):
            return self._reject('Invalid joint step.')
        axis = self.axes[slave_id - 1]
        return self.step(slave_id, round(axis.sign * delta_deg * axis.pulses_per_deg), rpm)

    def move_to_degrees(self, target_deg_dict, rpm=None):
        with self._lock:
            if not self._motion_ready(target_deg_dict):
                return False
            deltas = {}
            for sid, target in target_deg_dict.items():
                if not math.isfinite(target):
                    return self._reject('Joint targets must be finite.')
                axis = self.axes[sid - 1]
                deltas[sid] = round(axis.sign * target * axis.pulses_per_deg) - axis.pos
            return self.step_multi(deltas, rpm)

    def jog(self, slave_id, direction, rpm=None):
        # Bounded one-degree increments, never the driver's unlimited JOG.
        if direction not in ('+', '-'):
            return self._reject('Jog direction must be + or -.')
        ids = range(1, self.slave_count + 1) if slave_id == 0 else [slave_id]
        return self.jog_axes(ids, direction, rpm)

    def jog_axes(self, slave_ids, direction, rpm=None):
        if direction not in ('+', '-') or any(type(sid) is not int or not 1 <= sid <= 6 for sid in slave_ids):
            return self._reject('Invalid jog request.')
        sign = 1 if direction == '+' else -1
        return self.step_multi({sid: round(sign * self.axes[sid - 1].sign * self.axes[sid - 1].pulses_per_deg)
                                for sid in slave_ids}, rpm)

    def halt(self, slave_id=0, source='operator'):
        with self._lock:
            self.pending_start = None
            self.weld_active = False
            self.free_drive_active = False
            self._stop_pending = True
        sent = self._send_raw('STOP\n' if slave_id == 0 else f'HALT {slave_id}\n')
        if sent:
            self._log(f'[STOP SENT] source={source} axis={slave_id}')
        return sent

    def set_free_drive(self, enable=True):
        """Release DO2 brake with zero motor torque (PT mode, target torque=0) for hand-guiding."""
        with self._lock:
            if enable:
                reason = self.start_block_reason
                if reason:
                    return self._reject(reason)
                if self.weld_active:
                    self._send_raw('WELD 0\n')
                    self.weld_active = False
                if not self._send_raw('FREE_DRIVE 1\n'):
                    return self._reject('Unable to start Free-Drive mode.')
                self._log('[FREE_DRIVE] Enabled (DO2 brake released, zero torque — pull arm by hand).')
                return True
            if not self.is_online:
                return self._reject('Controller offline: Connect first.')
            if not self._send_raw('FREE_DRIVE 0\n'):
                return self._reject('Unable to exit Free-Drive mode.')
            self._log('[FREE_DRIVE] Disabled (position locked).')
            return True

    def set_weld(self, enable):
        """Control J6 (Slave 6) CN2 DO1 (Pin 13 DO1A=+24V / Pin 14 DO1B->Relay Pin 7, NO) welding relay."""
        with self._lock:
            if enable:
                if not self.is_online or not self.wkc_expected or self.wkc_actual != self.wkc_expected:
                    return self._reject('Fresh feedback and valid WKC are required to activate welding relay.')
                if self.slave_count < self.WELD_SLAVE_ID:
                    return self._reject('Relay las terpasang di driver J6 (Slave 6); hubungkan 6 drive untuk mengaktifkan las.')
                if self.pending_start is not None or self._stop_pending:
                    return self._reject('Wait for motion transition to finish before activating welding relay.')
                if any(a.fault for a in self.axes[:self.slave_count]):
                    return self._reject('Resolve drive faults before activating welding relay.')
                if self.motion_state not in ('ACTIVE', 'STANDBY'):
                    return self._reject('Servo must be STANDBY or ACTIVE to activate welding relay.')
            elif not self.is_online and not self.running:
                self.weld_active = False
                return True
            cmd = f'WELD {1 if enable else 0}\n'
            if not self._send_raw(cmd):
                return self._reject('Unable to send welding relay command.')
            self.weld_active = bool(enable)
            self._log(f'[WELD SENT] J6 DO1 {"ON (24V active)" if enable else "OFF (inactive)"}')
            return True

    def halt_axes(self, slave_ids=None):
        return self.halt()

    def set_rpm(self, rpm):
        if not math.isfinite(rpm) or rpm != int(rpm) or not 1 <= rpm <= self.MAX_MOTOR_RPM:
            return self._reject(f'Motor speed must be 1–{self.MAX_MOTOR_RPM} RPM.')
        self.current_rpm = int(rpm)
        if self.running:
            return self._send_raw(f'SET_RPM {self.current_rpm}\n')
        return True

    def fault_reset(self):
        if not self.is_online:
            return self._reject('Connect the controller before resetting faults.')
        return self._send_raw('FAULT_RESET\n')

    def provision_brake_eeprom(self):
        if self.running or self.is_online:
            msg = 'Disconnect the controller before saving brake config to EEPROM.'
            self._reject(msg)
            return False, msg
        if self._provisioning_eeprom:
            return False, 'EEPROM brake provisioning is already in progress.'
        if not os.path.isfile(self.binary) or not os.access(self.binary, os.X_OK):
            msg = f'SOEM executable not found: {self.binary}'
            self._reject(msg)
            return False, msg
        if not re.fullmatch(r'[A-Za-z0-9_.:-]{1,15}', self.iface):
            msg = 'Invalid network interface name.'
            self._reject(msg)
            return False, msg
        cmd = [self.binary, self.iface, '--provision-brake-eeprom']
        if os.geteuid() != 0:
            cmd = ['sudo', '-n'] + cmd
        self._provisioning_eeprom = True
        self._log(f"[EXEC] {' '.join(cmd)}")
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        except (OSError, subprocess.SubprocessError) as exc:
            self._reject(str(exc))
            return False, str(exc)
        finally:
            self._provisioning_eeprom = False
        combined = '\n'.join(part for part in (proc.stdout, proc.stderr) if part)
        for line in combined.splitlines():
            self._log(line)
        done_match = re.search(r'EEPROM_BRAKE_DONE:\s*ok=(\d+)\s+slaves=(\d+)\s+saved=(\d+)', combined)
        if proc.returncode == 0 and done_match and int(done_match.group(1)) == 1:
            saved = int(done_match.group(3))
            slaves = int(done_match.group(2))
            return True, f'EEPROM tersimpan untuk {saved}/{slaves} drive (P04.04=9, P04.05=1; P02.01 aman). Matikan AC 220V ±10 detik lalu nyalakan lagi.'
        detail = next((ln for ln in reversed(combined.splitlines()) if ln.strip()), f'Exit code {proc.returncode}')
        self._reject(detail)
        return False, detail

    def tare_axes(self, slave_ids):
        with self._lock:
            if self.pending_start is not None or self._stop_pending or self.motion_busy:
                return self._reject('Stop and wait for motion to settle before changing the zero reference.')
            if (not self.is_online or not slave_ids
                    or any(type(sid) is not int or not 1 <= sid <= min(6, self.slave_count) for sid in slave_ids)):
                return self._reject('Fresh encoder feedback is required to set zero.')
            if any(abs(self.axes[sid - 1].motor_rpm) > 0.5 for sid in slave_ids):
                return self._reject('Stop every selected axis before setting zero.')
            for sid in slave_ids:
                axis = self.axes[sid - 1]
                axis.offset = axis.raw_pos
                axis.out_deg = axis.out_turns = 0.0
                axis.referenced = True
                self._saved_zero_offsets[sid] = axis.offset
            self._save_zero_offsets()
        self._log(f'[ZERO] URDF zero reference set for axes {list(slave_ids)}.')
        return True

    def tare(self, slave_id):
        return self.tare_axes([slave_id])

    def tare_all(self):
        return self.tare_axes(list(range(1, self.slave_count + 1)))

    def _log(self, message):
        with self._lock:
            entry = f'[{time.strftime("%H:%M:%S")}] {message}'
            self.event_log = (self.event_log + [entry])[-500:]
        if self._event_log_handler is not None:
            self._event_log_handler.handle(logging.LogRecord(
                __name__, logging.INFO, __file__, 0, entry, (), None))
        if self._on_log:
            self._on_log(entry)
