"""Kinematic regressions only. Gazebo is required to check stability."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from RobotController.StairGait import StairDescent, StairGait
from RoboticsUtilities.Transformations import roty


class TestDescent(unittest.TestCase):
    def setUp(self):
        kin = SimpleNamespace(bodyLength=.3868, bodyWidth=.093, l2=.0955, l3=.213, l4=.213)
        self.feet = np.array([[1.18, -.14, .3], [1.18, .14, .3],
                              [.78, -.14, .3], [.78, .14, .3]])
        self.gait = StairDescent((0., .32, .64, 1.46, 1.78, 2.10),
                                 self.feet, (.97, 0., .55), kin)

    def test_edge_contact(self):
        # Recorded FR contact at the rim, then the same x on the lower tread.
        probe = np.array([[1.4694, 0., .29765], [1.4694, 0., .2],
                          [1.781, 0., .2], [2.13, 0., 0.]])
        np.testing.assert_allclose(self.gait.support_height(probe), probe[:, 2], atol=.00004)

    def test_exit_keeps_last_knee_clear(self):
        stance = np.array([[2.49, -.136, 0.], [2.529, .123, 0.],
                           [2.336, -.115, 0.], [2.039, .15, .1]])
        self.gait.phase = 3
        self.gait.body = np.array([2.321, .036, .303])
        self.assertTrue(self.gait.plan(stance))
        self.assertEqual(self.gait.leg, 3)
        self.assertGreaterEqual(self.gait.body_goal[2], .305)
        self.assertEqual(self.gait.target[2], 0.)

    def test_rear_contact_does_not_lift_front(self):
        # Replay measured positions at the failed RR landing, in stair coordinates.
        feet = np.array([[2.2586, -.0945, .0099], [2.2408, .1454, .0078],
                         [2.0124, -.1130, .1000], [1.6630, .1236, .2000]])
        gait = self.gait
        gait.phase = 2
        gait.tick = gait.SHIFT_TICKS + gait.SWING_TICKS
        gait.start_foot = np.array([1.695, -.115, .20])
        gait.target = np.array([2.015, -.115, .10])
        gait.feet = feet.copy()
        for _ in range(10):
            gait.advance(feet, gait.body, roty(gait.pitch))
            self.assertAlmostEqual(gait.feet[2, 2], .10)
            self.assertEqual(gait.phase, 2)
        feet[:2, 2] = 0.
        for _ in range(gait.CONTACT_TICKS):
            gait.advance(feet, gait.body, roty(gait.pitch))
        self.assertEqual(gait.phase, 3)

    def test_platform_diagonal_contact(self):
        # Reproduce the lost front contact at the last left rear transfer.
        measured = np.array([[1.380, -.162, .3104], [1.393, .140, .300],
                             [1.221, -.158, .300], [1.116, .150, .300]])
        gait = self.gait
        gait.phase = 3
        gait.tick = gait.SHIFT_TICKS + gait.SWING_TICKS
        gait.start_foot = np.array([.992, .15, .30])
        gait.target = np.array([1.116, .15, .30])
        gait.feet = measured.copy()
        for _ in range(12):
            gait.advance(measured, gait.body, roty(gait.pitch))
            self.assertEqual(gait.phase, 3)
        self.assertLess(gait.feet[3, 2], .30)
        self.assertGreaterEqual(gait.feet[3, 2], .276)
        measured[0, 2] = .30
        for _ in range(gait.CONTACT_TICKS):
            gait.advance(measured, gait.body, roty(gait.pitch))
        self.assertEqual(gait.phase, 4)

    def test_split_level_residual_contact(self):
        gait = self.gait
        feet = np.array([[2.2388, -.128, .00019], [2.2398, .113, .00635],
                         [2.015, -.115, .1], [1.663, .124, .2]])
        gait.phase = 2
        gait.tick = gait.SHIFT_TICKS + gait.SWING_TICKS
        gait.start_foot = np.array([1.695, -.115, .20])
        gait.target = feet[2].copy()
        gait.feet = feet.copy()
        gait.feet[:2, 2] = 0.
        for _ in range(80):
            gait.step(True, feet, gait.body, roty(gait.pitch))
        self.assertEqual(gait.phase, 2)
        self.assertAlmostEqual(gait.contact_trim[1], .012)
        np.testing.assert_array_equal(gait.contact_trim[[0, 2, 3]], 0.)
        feet[1, 2] = .001
        for _ in range(gait.CONTACT_TICKS):
            gait.step(True, feet, gait.body, roty(gait.pitch))
        self.assertEqual(gait.phase, 3)
        np.testing.assert_array_equal(gait.contact_trim, 0.)

    def test_forward_transfer_continues_after_liftoff(self):
        start = np.array([.1, -.04, .30])
        goal = np.array([.18, .04, .33])
        for shift, swing in ((14, 26), (35, 42)):
            poses = np.array([StairGait.transfer(start, goal, t, shift, swing)
                              for t in range(shift + swing + 1)])
            np.testing.assert_allclose(poses[0], start)
            np.testing.assert_allclose(poses[-1], goal)
            np.testing.assert_allclose(poses[shift, 1:], goal[1:])
            self.assertTrue(np.all(np.diff(poses[:, 0]) >= -1e-10))
            self.assertLessEqual(goal[0] - poses[shift, 0], .012)
            self.assertGreater(poses[shift + swing//2, 0], poses[shift, 0])

    def test_pause_freezes_transfer(self):
        gait = self.gait
        for _ in range(12):
            gait.step(True, self.feet, gait.body, roty(gait.pitch))
        previous = (gait.tick, gait.phase, gait.feet.copy(), gait.body.copy())
        gait.step(False, self.feet, gait.body, roty(gait.pitch))
        self.assertEqual((gait.tick, gait.phase), previous[:2])
        np.testing.assert_array_equal(gait.feet, previous[2])
        np.testing.assert_array_equal(gait.body, previous[3])

    def test_ideal_transfers(self):
        gait, feet = self.gait, self.feet
        levels = [[.3] for _ in feet]
        for _ in range(10000):
            gait.step(True, feet, gait.body, roty(gait.pitch))
            self.assertIsNone(gait.fault)
            feet = gait.feet.copy()
            feet[:, 2] = np.maximum(feet[:, 2], gait.surface(feet[:, 0]))
            if gait.tick == 0:
                for visited, z in zip(levels, feet[:, 2]):
                    if z != visited[-1]:
                        visited.append(z)
            if gait.body[0] >= 2.42 and gait.body[2] < .30 and not feet[:, 2].any():
                break
        self.assertGreaterEqual(gait.body[0], 2.42)
        self.assertLess(gait.body[2], .30)
        self.assertEqual(levels, [[.3, .2, .1, 0.]] * 4)


if __name__ == '__main__':
    unittest.main()
