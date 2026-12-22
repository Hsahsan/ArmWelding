import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from kinematics import forward_kinematics
from pose_store import load_saved_poses, save_poses


class PoseStoreTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.path = Path(self.folder.name) / 'poses.json'
        self.patch = patch('pose_store.POSES_STORAGE_FILE', self.path)
        self.patch.start()

    def tearDown(self):
        self.patch.stop()
        self.folder.cleanup()

    def test_saved_tcp_is_computed_not_trusted_from_file(self):
        angles = [20, -35, -50, 40, -25, 60]
        save_poses([{'name': 'Inspection', 'angles': angles, 'tcp': [999] * 6}])
        pose = load_saved_poses()[0]
        position, rpy = forward_kinematics(angles)
        self.assertEqual(pose['tcp'], position + rpy)
        self.assertEqual(pose['name'], 'Inspection')

    def test_corruption_is_reported_and_file_is_preserved(self):
        self.path.write_text('{invalid json')
        with self.assertRaises(ValueError):
            load_saved_poses()
        self.assertEqual(self.path.read_text(), '{invalid json')

    def test_invalid_pose_cannot_replace_existing_file(self):
        save_poses([{'name': 'Valid', 'angles': [0] * 6}])
        before = self.path.read_bytes()
        for angles in ([0, 1000, 0, 0, 0, 0], [0] * 5, [float('nan')] * 6):
            with self.assertRaises(ValueError):
                save_poses([{'name': 'Invalid', 'angles': angles}])
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(list(self.path.parent.glob('.poses-*')), [])

    def test_no_invented_saved_waypoints_or_tcp_values(self):
        poses = load_saved_poses()
        self.assertEqual(len(poses), 1)
        self.assertEqual(poses[0]['source'], 'URDF reference')
        self.assertEqual(poses[0]['angles'], [0] * 6)


if __name__ == '__main__':
    unittest.main()
