"""URDF-based FK / geometric-Jacobian DLS IK with optional mechanical calibration. Public units: mm and degrees."""
import json
import math
from pathlib import Path
import warnings
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from robot_model import load_model

PULSES_PER_REV = 131072.0
GEAR_RATIOS = [105.0, 171.0, 100.0, 50.0, 50.0, 50.0]
JOINT_SIGNS = [1, -1, -1, -1, -1, 1]  # J2-J5 physical direction reversed vs URDF positive.
PULSES_PER_OUT = [PULSES_PER_REV * ratio for ratio in GEAR_RATIOS]
PULSES_PER_DEG = [pulses / 360.0 for pulses in PULSES_PER_OUT]
PULSES_PER_RAD = [pulses / (2 * math.pi) for pulses in PULSES_PER_OUT]
JOINT_NAMES = ('Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Flange')
JOINTS, _ = load_model()
JOINT_LIMITS = [(j.lower, j.upper, math.degrees(j.lower), math.degrees(j.upper),
                 j.continuous, f'J{i + 1} ({JOINT_NAMES[i]})') for i, j in enumerate(JOINTS)]
T_FIXED = [j.origin.tolist() for j in JOINTS]
# Physical welding torch wire tip offset in link_6 local frame (mm), derived from link_6.dae CAD geometry.
WELD_TORCH_TIP_OFFSET_MM = (8.38, -101.88, 174.0)
_IS_Z_AXIS = [bool(np.allclose(j.axis, (0.0, 0.0, 1.0), atol=1e-9)) for j in JOINTS]

CALIBRATION_FILE = Path(__file__).resolve().parent / 'kinematic_calibration.json'
DEFAULT_KINEMATIC_CALIBRATION = {
    'j2_zero_deg': 0.0,
    'j3_zero_deg': 0.0,
    'j5_zero_deg': 0.0,
    'delta_l2_mm': 0.0,
    'delta_l3_mm': 0.0,
    'delta_y_offset_mm': 0.0,
}
_CALIBRATION_BOUNDS = {
    'j2_zero_deg': (-45.0, 45.0),
    'j3_zero_deg': (-45.0, 45.0),
    'j5_zero_deg': (-45.0, 45.0),
    'delta_l2_mm': (-250.0, 250.0),
    'delta_l3_mm': (-250.0, 250.0),
    'delta_y_offset_mm': (-300.0, 300.0),
}
_CALIBRATION = dict(DEFAULT_KINEMATIC_CALIBRATION)
_ACTIVE_ORIGINS = [j.origin.copy() for j in JOINTS]
_ZERO_OFFSET_RAD = [0.0] * 6


def _build_calibrated_origins(cal):
    origins = [j.origin.copy() for j in JOINTS]
    # J2 origin Y aligns with base Y (lateral offset); J3 origin Y aligns with upper arm L2;
    # J5 origin -Z aligns with forearm L3 forward reach.
    origins[1][1, 3] += float(cal['delta_y_offset_mm']) / 1000.0
    origins[2][1, 3] += float(cal['delta_l2_mm']) / 1000.0
    origins[4][2, 3] -= float(cal['delta_l3_mm']) / 1000.0
    return origins


def validate_kinematic_calibration(raw):
    clean = dict(DEFAULT_KINEMATIC_CALIBRATION)
    if not isinstance(raw, dict):
        raise ValueError('Calibration payload must be a dict.')
    for key, (lo, hi) in _CALIBRATION_BOUNDS.items():
        if key in raw:
            val = float(raw[key])
            if not math.isfinite(val) or not lo <= val <= hi:
                raise ValueError(f'{key} must be within [{lo}, {hi}].')
            clean[key] = val
    return clean


def get_kinematic_calibration():
    return dict(_CALIBRATION)


def apply_kinematic_calibration(cal, save=False):
    global _CALIBRATION, _ACTIVE_ORIGINS, _ZERO_OFFSET_RAD
    clean = validate_kinematic_calibration(cal)
    _CALIBRATION = clean
    _ACTIVE_ORIGINS = _build_calibrated_origins(clean)
    _ZERO_OFFSET_RAD = [
        0.0,
        math.radians(clean['j2_zero_deg']),
        math.radians(clean['j3_zero_deg']),
        0.0,
        math.radians(clean['j5_zero_deg']),
        0.0,
    ]
    if save:
        tmp = CALIBRATION_FILE.with_suffix('.json.tmp')
        tmp.write_text(json.dumps(clean, indent=2) + '\n', encoding='utf-8')
        tmp.replace(CALIBRATION_FILE)
    return dict(_CALIBRATION)


def load_kinematic_calibration():
    if not CALIBRATION_FILE.exists():
        return apply_kinematic_calibration(DEFAULT_KINEMATIC_CALIBRATION, save=False)
    try:
        data = json.loads(CALIBRATION_FILE.read_text(encoding='utf-8'))
        return apply_kinematic_calibration(data, save=False)
    except Exception:
        return apply_kinematic_calibration(DEFAULT_KINEMATIC_CALIBRATION, save=False)


def reset_kinematic_calibration(save=False):
    cal = apply_kinematic_calibration(DEFAULT_KINEMATIC_CALIBRATION, save=False)
    if save and CALIBRATION_FILE.exists():
        try:
            CALIBRATION_FILE.unlink()
        except OSError:
            pass
    return cal


def finite_vector(values, length, name):
    vector = np.asarray(values, dtype=float)
    if vector.shape != (length,) or not np.all(np.isfinite(vector)):
        raise ValueError(f'{name} must contain {length} finite numbers')
    return vector


def mat_mult(a, b):
    return (np.asarray(a) @ np.asarray(b)).tolist()


def rot_z(q):
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_rotvec([0, 0, q]).as_matrix()
    return transform.tolist()


def cross_product(u, v):
    return np.cross(u, v).tolist()


def rpy_to_matrix(roll_deg, pitch_deg, yaw_deg):
    return Rotation.from_euler('xyz', finite_vector([roll_deg, pitch_deg, yaw_deg], 3, 'RPY'), degrees=True).as_matrix().tolist()


def matrix_to_rpy(matrix):
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', UserWarning)  # Euler ambiguity at gimbal lock.
        return Rotation.from_matrix(np.asarray(matrix)[:3, :3]).as_euler('xyz', degrees=True).tolist()


def _chain_with(q_rad, origins, zero_offsets_rad):
    transform = np.eye(4)
    transforms, frame_origins, axes = [transform.copy()], [], []
    for joint, orig, is_z, angle, off in zip(JOINTS, origins, _IS_Z_AXIS, q_rad, zero_offsets_rad):
        frame = transform @ orig
        frame_origins.append(frame[:3, 3])
        axes.append(frame[:3, :3] @ joint.axis)
        rotation = np.eye(4)
        a = float(angle) + float(off)
        if is_z:
            c, s = math.cos(a), math.sin(a)
            rotation[0, 0] = c
            rotation[0, 1] = -s
            rotation[1, 0] = s
            rotation[1, 1] = c
        else:
            rotation[:3, :3] = Rotation.from_rotvec(joint.axis * a).as_matrix()
        transform = frame @ rotation
        transforms.append(transform.copy())
    return transforms, frame_origins, axes


def _chain(q_rad):
    return _chain_with(q_rad, _ACTIVE_ORIGINS, _ZERO_OFFSET_RAD)


def cad_visual_transforms(q_deg):
    """Transforms for CAD .dae visual links (keeps mesh joints connected while reflecting zero-angle calibration)."""
    transforms, _, _ = _chain_with(
        np.radians(finite_vector(q_deg, 6, 'Joint angles')),
        [j.origin for j in JOINTS],
        _ZERO_OFFSET_RAD,
    )
    return [t.tolist() for t in transforms]


def forward_kinematics_transforms(q_deg):
    transforms, _, _ = _chain(np.radians(finite_vector(q_deg, 6, 'Joint angles')))
    tcp = transforms[-1]
    return [t.tolist() for t in transforms], (tcp[:3, 3] * 1000).tolist(), matrix_to_rpy(tcp)


def forward_kinematics(q_deg):
    _, position, rpy = forward_kinematics_transforms(q_deg)
    return position, rpy


def compute_jacobian(q_rad):
    transforms, origins, axes = _chain(finite_vector(q_rad, 6, 'Joint angles'))
    tcp = transforms[-1]
    jacobian = np.zeros((6, 6))
    for i, (origin, axis) in enumerate(zip(origins, axes)):
        jacobian[:3, i] = np.cross(axis, tcp[:3, 3] - origin)
        jacobian[3:, i] = axis
    return jacobian.tolist(), tcp[:3, 3].tolist(), tcp.tolist()


def solve_dls(jacobian, error, damping=0.02):
    j = np.asarray(jacobian, dtype=float)
    return (j.T @ np.linalg.solve(j @ j.T + damping ** 2 * np.eye(j.shape[0]), error)).tolist()


def clamp_angles_rad(q_rad):
    # Clamp continuous joints to the specified HMI operating range, never wrap
    # +181 degrees to -179 degrees and inadvertently request a full reverse turn.
    q = finite_vector(q_rad, 6, 'Joint angles')
    return np.clip(q, [j.lower for j in JOINTS], [j.upper for j in JOINTS]).tolist()


def inverse_kinematics(target_pos_mm, target_rpy_deg=None, initial_guess_deg=None,
                       max_iterations=200, pos_tol_mm=0.1, rot_tol_deg=0.5, damping=0.02):
    target = finite_vector(target_pos_mm, 3, 'TCP position') / 1000
    if max_iterations < 1 or pos_tol_mm <= 0 or rot_tol_deg <= 0 or damping <= 0:
        raise ValueError('IK iterations, tolerances and damping must be positive')
    q = np.asarray(clamp_angles_rad(np.radians(
        finite_vector(initial_guess_deg if initial_guess_deg is not None else [0] * 6, 6, 'Initial guess'))))
    target_rotation = None if target_rpy_deg is None else np.asarray(rpy_to_matrix(*target_rpy_deg))

    def error_at(angles):
        jacobian, position, transform = compute_jacobian(angles)
        position_error = target - position
        # SO(3) log stays nonzero at 180 degrees, unlike the old cross product.
        rotation_error = np.zeros(3) if target_rotation is None else Rotation.from_matrix(
            target_rotation @ np.asarray(transform)[:3, :3].T).as_rotvec()
        error = position_error if target_rotation is None else np.r_[position_error, rotation_error]
        return np.asarray(jacobian)[:len(error)], error, np.linalg.norm(position_error) * 1000, math.degrees(np.linalg.norm(rotation_error))

    lam = float(damping)
    lam_min = min(lam, 1e-4)
    lam_max = max(lam, 1.0)
    iteration = 0
    for iteration in range(max_iterations):
        jacobian, error, pos_error, rot_error = error_at(q)
        if pos_error < pos_tol_mm and rot_error < rot_tol_deg:
            break
        err_norm = float(np.linalg.norm(error))
        improved = False
        for _ in range(4):
            dq = np.asarray(solve_dls(jacobian, error, lam))
            dq *= min(1.0, 0.25 / max(np.max(np.abs(dq)), 1e-12))
            for scale in (1.0, 0.5, 0.25, 0.125, 0.0625):
                candidate = np.asarray(clamp_angles_rad(q + scale * dq))
                if float(np.linalg.norm(error_at(candidate)[1])) < err_norm:
                    q, improved = candidate, True
                    break
            if improved:
                lam = max(lam_min, lam * 0.5)
                break
            if lam >= lam_max:
                break
            lam = min(lam_max, lam * 4.0)
        if not improved:
            break
    _, _, pos_error, rot_error = error_at(q)
    q_deg = np.degrees(q).tolist()  # Preserve the precision used for convergence.
    return {'success': bool(pos_error < pos_tol_mm and rot_error < rot_tol_deg),
            'q_deg': q_deg, 'q_pulses': deg_to_pulses(q_deg),
            'pos_error_mm': float(pos_error), 'rot_error_deg': float(rot_error),
            'iterations': iteration + 1}


def plan_linear_cartesian_path(start_angles_deg, target_pos_mm, target_rpy_deg=None,
                               step_mm=2.5, max_steps=400, pos_tol_mm=0.01, rot_tol_deg=0.02,
                               tool_offset_mm=None):
    """Plan a razor-straight Cartesian (MoveL) joint waypoint sequence from start_angles_deg.

    Unchanged Cartesian axes stay constant along the entire path instead of curving in joint space.
    When tool_offset_mm (local link_6 mm) and target_rpy_deg are both given, the physical tool tip
    itself is interpolated along an exact straight line while orientation SLERPs smoothly.
    """
    q_prev = list(finite_vector(start_angles_deg, 6, 'Start joint angles').tolist())
    q_prev2 = None
    start_xyz, start_rpy = forward_kinematics(q_prev)
    p0 = np.asarray(start_xyz, dtype=float)
    p1 = finite_vector(target_pos_mm, 3, 'TCP position')
    r0_mat = np.asarray(rpy_to_matrix(*start_rpy), dtype=float)
    tool_vec = None if tool_offset_mm is None else finite_vector(tool_offset_mm, 3, 'Tool offset')

    if target_rpy_deg is not None:
        r0 = r0_mat
        r1 = np.asarray(rpy_to_matrix(*finite_vector(target_rpy_deg, 3, 'TCP orientation')), dtype=float)
        rotvec_delta = Rotation.from_matrix(r1 @ r0.T).as_rotvec()
        rot_deg = math.degrees(float(np.linalg.norm(rotvec_delta)))
    else:
        r0 = None
        r1 = None
        rotvec_delta = None
        rot_deg = 0.0

    if tool_vec is not None and r0 is not None:
        tip0 = p0 + r0 @ tool_vec
        tip1 = p1 + r1 @ tool_vec
        delta_tip = tip1 - tip0
        dist_mm = float(np.linalg.norm(delta_tip))
    else:
        tip0 = None
        delta_tip = None
        delta_p = p1 - p0
        dist_mm = float(np.linalg.norm(delta_p))

    steps = max(1, min(int(max_steps), int(math.ceil(max(dist_mm / max(float(step_mm), 0.5), rot_deg / 1.0)))))
    low_deg = [math.degrees(j.lower) for j in JOINTS]
    high_deg = [math.degrees(j.upper) for j in JOINTS]
    waypoints = []
    last = None
    for k in range(1, steps + 1):
        s = k / float(steps)
        if r0 is not None:
            rk = Rotation.from_rotvec(s * rotvec_delta).as_matrix() @ r0
            rpy_k = matrix_to_rpy(rk)
        else:
            rk = None
            rpy_k = None
        if tip0 is not None and rk is not None:
            pk = (tip0 + s * delta_tip - rk @ tool_vec).tolist()
        else:
            pk = (p0 + s * (p1 - p0)).tolist()

        if q_prev2 is not None:
            guess = [max(low_deg[i], min(high_deg[i], 2.0 * q_prev[i] - q_prev2[i])) for i in range(6)]
        else:
            guess = q_prev

        res = inverse_kinematics(pk, rpy_k, guess, pos_tol_mm=pos_tol_mm, rot_tol_deg=rot_tol_deg, damping=0.005)
        if not res['success']:
            res = inverse_kinematics(pk, rpy_k, q_prev, max_iterations=200,
                                     pos_tol_mm=max(pos_tol_mm, 0.05), rot_tol_deg=max(rot_tol_deg, 0.1), damping=0.02)
        if not res['success']:
            return {
                'success': False,
                'failed_step': k,
                'steps': steps,
                'pos_error_mm': res['pos_error_mm'],
                'rot_error_deg': res['rot_error_deg'],
                'waypoints': [],
            }
        q_prev2 = q_prev
        q_prev = res['q_deg']
        waypoints.append(q_prev)
        last = res

    return {
        'success': True,
        'waypoints': waypoints,
        'q_deg': waypoints[-1],
        'q_pulses': deg_to_pulses(waypoints[-1]),
        'pos_error_mm': last['pos_error_mm'],
        'rot_error_deg': last['rot_error_deg'],
        'distance_mm': dist_mm,
        'steps': steps,
    }


def deg_to_pulses(q_deg):
    signs = np.asarray(JOINT_SIGNS, dtype=float)
    return np.rint(finite_vector(q_deg, 6, 'Joint angles') * PULSES_PER_DEG * signs).astype(np.int64).tolist()


def pulses_to_deg(pulses):
    signs = np.asarray(JOINT_SIGNS, dtype=float)
    return (finite_vector(pulses, 6, 'Encoder positions') * signs / PULSES_PER_DEG).tolist()


def fit_calibration_from_xyz_deviations(
    x_move_mm, meas_dz_on_x_mm,
    y_move_mm, meas_dx_on_y_mm,
    z_move_mm, meas_dx_on_z_mm,
    ref_angles_deg=None,
):
    """Fit physical (j2_zero_deg, j3_zero_deg, delta_y_offset_mm) from 3 ruler measurements on X, Y, Z moves.

    meas_dz_on_x_mm: measured Z change (mm, negative = dropped) when commanding x_move_mm in +X.
    meas_dx_on_y_mm: measured X change (mm, positive = moved forward/+X) when commanding y_move_mm in +Y.
    meas_dx_on_z_mm: measured X change (mm, positive = moved forward/+X) when commanding z_move_mm in +Z.
    """
    for name, val in (
        ('x_move_mm', x_move_mm), ('y_move_mm', y_move_mm), ('z_move_mm', z_move_mm),
        ('meas_dz_on_x_mm', meas_dz_on_x_mm), ('meas_dx_on_y_mm', meas_dx_on_y_mm),
        ('meas_dx_on_z_mm', meas_dx_on_z_mm),
    ):
        if not math.isfinite(float(val)):
            raise ValueError(f'{name} must be finite.')
    if abs(float(x_move_mm)) < 20.0 or abs(float(y_move_mm)) < 20.0 or abs(float(z_move_mm)) < 20.0:
        raise ValueError('Test move distances on X, Y, Z must be at least 20 mm.')

    # Choose a valid reference working pose where all 3 moves converge under the current model.
    candidates = []
    if ref_angles_deg is not None:
        candidates.append(list(finite_vector(ref_angles_deg, 6, 'Reference pose').tolist()))
    candidates.append([0.0, -20.0, 5.0, 0.0, -15.0, 0.0])

    q0 = qx1 = qy1 = qz1 = None
    dz_x_sign = dx_y_sign = dx_z_sign = 1.0
    for cand in candidates:
        p0, r0 = forward_kinematics(cand)
        rx = inverse_kinematics([p0[0] + float(x_move_mm), p0[1], p0[2]], r0, cand, pos_tol_mm=0.05, rot_tol_deg=0.1)
        ry = inverse_kinematics([p0[0], p0[1] + float(y_move_mm), p0[2]], r0, cand, pos_tol_mm=0.05, rot_tol_deg=0.1)
        rz = inverse_kinematics([p0[0], p0[1], p0[2] + float(z_move_mm)], r0, cand, pos_tol_mm=0.05, rot_tol_deg=0.1)
        if not rz['success']:
            rz = inverse_kinematics([p0[0], p0[1], p0[2] - float(z_move_mm)], r0, cand, pos_tol_mm=0.05, rot_tol_deg=0.1)
            dx_z_sign = -1.0
        else:
            dx_z_sign = 1.0
        if rx['success'] and ry['success'] and rz['success']:
            q0, qx1, qy1, qz1 = cand, rx['q_deg'], ry['q_deg'], rz['q_deg']
            break
    if q0 is None:
        return {'success': False, 'error': 'Tidak dapat merencanakan 3 titik uji kalibrasi dari pose ini.'}

    base_cal = get_kinematic_calibration()
    q0_r = np.radians(q0)
    qx1_r = np.radians(qx1)
    qy1_r = np.radians(qy1)
    qz1_r = np.radians(qz1)

    def fk_eval(q_r, j2_deg, j3_deg, dy_mm):
        cal = dict(base_cal)
        cal['j2_zero_deg'] = j2_deg
        cal['j3_zero_deg'] = j3_deg
        cal['delta_y_offset_mm'] = dy_mm
        origins = _build_calibrated_origins(cal)
        zoff = [0.0, math.radians(j2_deg), math.radians(j3_deg), 0.0, math.radians(cal['j5_zero_deg']), 0.0]
        ts, _, _ = _chain_with(q_r, origins, zoff)
        return ts[-1][:3, 3] * 1000.0

    target_dz_x = float(meas_dz_on_x_mm) * dz_x_sign
    target_dx_y = float(meas_dx_on_y_mm) * dx_y_sign
    target_dx_z = float(meas_dx_on_z_mm) * dx_z_sign

    x_only = abs(float(meas_dx_on_y_mm)) < 1e-9 and abs(float(meas_dx_on_z_mm)) < 1e-9 and abs(float(meas_dz_on_x_mm)) >= 1e-9
    if x_only:
        fixed_dy = base_cal['delta_y_offset_mm']

        def residuals_x(params):
            j2_deg, j3_deg = params
            f0 = fk_eval(q0_r, j2_deg, j3_deg, fixed_dy)
            fx = fk_eval(qx1_r, j2_deg, j3_deg, fixed_dy)
            fz = fk_eval(qz1_r, j2_deg, j3_deg, fixed_dy)
            return [
                (fx[2] - f0[2]) - target_dz_x,
                (fz[0] - f0[0]),
            ]

        x0 = [base_cal['j2_zero_deg'], base_cal['j3_zero_deg']]
        sol = least_squares(residuals_x, x0, bounds=([-35.0, -35.0], [35.0, 35.0]))
        new_cal = dict(base_cal)
        new_cal['j2_zero_deg'] = round(float(sol.x[0]), 3)
        new_cal['j3_zero_deg'] = round(float(sol.x[1]), 3)
        residual_mm = float(np.linalg.norm(sol.fun))
        return {'success': bool(sol.success and residual_mm < 5.0), 'calibration': new_cal, 'residual_mm': residual_mm}

    def residuals(params):
        j2_deg, j3_deg, dy_mm = params
        f0 = fk_eval(q0_r, j2_deg, j3_deg, dy_mm)
        fx = fk_eval(qx1_r, j2_deg, j3_deg, dy_mm)
        fy = fk_eval(qy1_r, j2_deg, j3_deg, dy_mm)
        fz = fk_eval(qz1_r, j2_deg, j3_deg, dy_mm)
        return [
            (fx[2] - f0[2]) - target_dz_x,
            (fy[0] - f0[0]) - target_dx_y,
            (fz[0] - f0[0]) - target_dx_z,
        ]

    x0 = [base_cal['j2_zero_deg'], base_cal['j3_zero_deg'], base_cal['delta_y_offset_mm']]
    sol = least_squares(residuals, x0, bounds=([-35.0, -35.0, -300.0], [35.0, 35.0, 300.0]))
    new_cal = dict(base_cal)
    new_cal['j2_zero_deg'] = round(float(sol.x[0]), 3)
    new_cal['j3_zero_deg'] = round(float(sol.x[1]), 3)
    new_cal['delta_y_offset_mm'] = round(float(sol.x[2]), 2)
    residual_mm = float(np.linalg.norm(sol.fun))
    return {'success': bool(sol.success and residual_mm < 5.0), 'calibration': new_cal, 'residual_mm': residual_mm}


def fit_calibration_from_xy_distances(
    x_cmd_mm, x_meas_mm,
    y_cmd_mm, y_meas_mm,
    ref_angles_deg,
    x_meas_dz_mm=0.0,
    tool_offset_mm=WELD_TORCH_TIP_OFFSET_MM,
):
    """Fit physical (j2_zero_deg, j3_zero_deg, j5_zero_deg) from measured X & Y travel distances at a working pose.

    Use this when commanding +X and +Y produces systematic distance scale errors (for example +100 mm X moving
    110 mm and +100 mm Y moving 60 mm due to J2/J3/J5 mechanical zero offset relative to URDF 0°).
    """
    for name, val in (
        ('x_cmd_mm', x_cmd_mm), ('x_meas_mm', x_meas_mm),
        ('y_cmd_mm', y_cmd_mm), ('y_meas_mm', y_meas_mm),
        ('x_meas_dz_mm', x_meas_dz_mm),
    ):
        if not math.isfinite(float(val)):
            raise ValueError(f'{name} must be finite.')
    if abs(float(x_cmd_mm)) < 20.0 or abs(float(y_cmd_mm)) < 20.0:
        raise ValueError('Test move distances on X and Y must be at least 20 mm.')

    q0 = list(finite_vector(ref_angles_deg, 6, 'Reference pose').tolist())
    p0, r0 = forward_kinematics(q0)
    rx = inverse_kinematics([p0[0] + float(x_cmd_mm), p0[1], p0[2]], r0, q0, pos_tol_mm=0.05, rot_tol_deg=0.1)
    ry = inverse_kinematics([p0[0], p0[1] + float(y_cmd_mm), p0[2]], r0, q0, pos_tol_mm=0.05, rot_tol_deg=0.1)
    if not (rx['success'] and ry['success']):
        return {'success': False, 'error': 'Tidak dapat merencanakan uji +X/+Y dari pose ini.'}

    base_cal = get_kinematic_calibration()
    origins = _build_calibrated_origins(base_cal)
    q0_r = np.radians(q0)
    qx1_r = np.radians(rx['q_deg'])
    qy1_r = np.radians(ry['q_deg'])
    tool_vec = None if tool_offset_mm is None else finite_vector(tool_offset_mm, 3, 'Tool offset')

    def tip_eval(q_r, j2_deg, j3_deg, j5_deg):
        zoff = [0.0, math.radians(j2_deg), math.radians(j3_deg), 0.0, math.radians(j5_deg), 0.0]
        ts, _, _ = _chain_with(q_r, origins, zoff)
        t_end = ts[-1]
        pos = t_end[:3, 3] * 1000.0
        if tool_vec is not None:
            pos = pos + t_end[:3, :3] @ tool_vec
        return pos

    def residuals(params):
        j2_deg, j3_deg, j5_deg = params
        f0 = tip_eval(q0_r, j2_deg, j3_deg, j5_deg)
        fx = tip_eval(qx1_r, j2_deg, j3_deg, j5_deg)
        fy = tip_eval(qy1_r, j2_deg, j3_deg, j5_deg)
        return [
            (fx[0] - f0[0]) - float(x_meas_mm),
            (fy[1] - f0[1]) - float(y_meas_mm),
            (fx[2] - f0[2]) - float(x_meas_dz_mm),
        ]

    x0 = [base_cal['j2_zero_deg'], base_cal['j3_zero_deg'], base_cal['j5_zero_deg']]
    sol = least_squares(residuals, x0, bounds=([-35.0, -35.0, -40.0], [35.0, 35.0, 40.0]))
    new_cal = dict(base_cal)
    new_cal['j2_zero_deg'] = round(float(sol.x[0]), 2)
    new_cal['j3_zero_deg'] = round(float(sol.x[1]), 2)
    new_cal['j5_zero_deg'] = round(float(sol.x[2]), 2)
    residual_mm = float(np.linalg.norm(sol.fun))
    return {'success': bool(sol.success and residual_mm < 5.0), 'calibration': new_cal, 'residual_mm': residual_mm}


load_kinematic_calibration()
