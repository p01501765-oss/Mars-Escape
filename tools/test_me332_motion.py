"""Feedback-driven arm motion regressions. Run in a sourced Humble workspace."""
from pathlib import Path
import sys
from time import monotonic
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/mars_robot_description/scripts'))
from sample_grasp import SampleGrasp


class TestMotion(unittest.TestCase):
    def setUp(self):
        self.commands = []
        self.node = SimpleNamespace(
            last=np.zeros(4), check_command_path=Mock(), feedback_at=monotonic(),
            feedback_count=0, wait_loaded=Mock(), wait_target=Mock(),
            unloaded_tolerance=.01, feedback_errors=Mock(return_value=[]),
            command_data=lambda target: list(target.values()),
            publisher=SimpleNamespace(publish=lambda msg: self.commands.append(msg.data)))

    def update(self, node, timeout_sec):
        node.feedback_count += 1
        node.feedback_at = monotonic()

    def test_profile(self):
        goal = np.array([-.95, -1., 1.5, .2])
        with patch('sample_grasp.rclpy.spin_once', self.update):
            SampleGrasp.move_checked(self.node, goal, .005)
        q = np.vstack([np.zeros(4), np.array(self.commands)[:, :4]])
        np.testing.assert_allclose(q[-1], goal)
        self.assertLessEqual(abs(np.diff(q, axis=0)).max(), .014001)
        self.assertTrue((np.diff(q, axis=0)*goal >= 0).all())
        self.node.wait_target.assert_called_once()
        self.node.wait_loaded.assert_not_called()

    def test_loaded_close(self):
        SampleGrasp.move_checked(self.node, np.zeros(4), .15, True)
        self.assertEqual(len(self.commands), 1)
        self.node.wait_loaded.assert_called_once()

    def test_stale_feedback(self):
        self.node.feedback_at -= 10.
        self.node.wait = Mock()
        with self.assertRaises(RuntimeError):
            SampleGrasp.move_checked(self.node, np.ones(4), .005)
        self.assertFalse(self.commands)


if __name__ == '__main__':
    unittest.main()
