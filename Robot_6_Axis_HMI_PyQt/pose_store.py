"""Validated, atomic pose persistence. TCP is always derived from joint values."""
import json
import os
from pathlib import Path
import tempfile

from kinematics import JOINT_LIMITS, finite_vector, forward_kinematics

POSES_STORAGE_FILE = Path(__file__).resolve().parent / 'saved_poses.json'


def validate_pose(pose):
    if not isinstance(pose, dict) or not isinstance(pose.get('name'), str) or not pose['name'].strip():
        raise ValueError('Each pose requires a nonempty name.')
    angles = finite_vector(pose.get('angles'), 6, 'Saved joint angles')
    if any(not limits[2] - 1e-4 <= value <= limits[3] + 1e-4 for value, limits in zip(angles, JOINT_LIMITS)):
        raise ValueError(f"Pose '{pose['name']}' exceeds the URDF joint limits.")
    angles = [max(limits[2], min(limits[3], float(value))) for value, limits in zip(angles, JOINT_LIMITS)]
    position, rpy = forward_kinematics(angles)
    return {**pose, 'name': pose['name'].strip(), 'angles': angles, 'tcp': position + rpy}


def load_saved_poses():
    if not POSES_STORAGE_FILE.exists():
        return [validate_pose({'name': 'Home', 'angles': [0.0] * 6, 'source': 'URDF reference'})]
    try:
        poses = json.loads(POSES_STORAGE_FILE.read_text())
        if not isinstance(poses, list):
            raise ValueError('Saved poses must be a list.')
        return [validate_pose(pose) for pose in poses]
    except (OSError, ValueError, TypeError) as exc:
        raise ValueError(f'Cannot read saved poses: {exc}') from exc


def save_poses(poses):
    validated = [validate_pose(pose) for pose in poses]
    path = Path(POSES_STORAGE_FILE)
    fd, temporary = tempfile.mkstemp(prefix='.poses-', suffix='.json', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as handle:
            json.dump(validated, handle, indent=2, allow_nan=False)
            handle.write('\n')
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
        # Files created by the supported sudo launcher remain editable by its user.
        if os.geteuid() == 0 and os.environ.get('SUDO_UID') and os.environ.get('SUDO_GID'):
            os.chown(path, int(os.environ['SUDO_UID']), int(os.environ['SUDO_GID']))
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
