"""Regression tests for the frozen-map seed conversion."""

from contextlib import redirect_stdout
from io import StringIO
import json
from math import sqrt
import unittest

from my_cartographer_config.initial_pose import main, relative_initial_pose


class InitialPoseTest(unittest.TestCase):
    """Check the translation and orientation conventions independently of ROS."""

    def test_frozen_reference_translation(self):
        reference = (0.079296, 0.086504, 0.12, 0, 0, 0, 1)
        base = (1, 2, 0, 0, 0, 0, 1)
        imu = (-0.1, 0, 0.12, 0, 0, 0, 1)

        position, orientation = relative_initial_pose(reference, base, imu)

        self.assertAlmostEqual(position[0], 0.820704)
        self.assertAlmostEqual(position[1], 1.913496)
        self.assertAlmostEqual(position[2], 0)
        self.assertEqual(orientation, (0, 0, 0, 1))

    def test_base_yaw_and_rotated_reference(self):
        half = sqrt(0.5)
        reference = (1, 2, 0, 0, 0, half, half)  # Reference points along +map y.
        base = (3, 4, 0, 0, 0, -half, half)     # Base points along -map y.
        imu = (1, 0, 0, 0, 0, 0, 1)

        position, orientation = relative_initial_pose(reference, base, imu)

        for actual, expected in zip((*position, *orientation), (1, -2, 0, 0, 0, -1, 0)):
            self.assertAlmostEqual(actual, expected)

    def test_full_imu_rotation(self):
        half = sqrt(0.5)
        reference = (0, 0, 0, 0, 0, 0, 1)
        base = (0, 0, 0, 0, 0, half, half)
        imu = (0, 0, 0, half, 0, 0, half)

        _, orientation = relative_initial_pose(reference, base, imu)

        for actual in orientation:
            self.assertAlmostEqual(actual, 0.5)

    def test_invalid_imu_orientation(self):
        identity = (0, 0, 0, 0, 0, 0, 1)

        with self.assertRaisesRegex(ValueError, 'nonzero norm'):
            relative_initial_pose(identity, identity, (0, 0, 0, 0, 0, 0, 0))

    def test_cli_accepts_scientific_notation_and_emits_ros_pose(self):
        output = StringIO()
        with redirect_stdout(output):
            main([
                '--map-reference=0 0 0 0 0 0 1',
                '--map-base=1 2 0 0 0 -1e-6 1',
                '--base-imu=-0.1 0 0.12 0 0 0 1',
            ])

        pose = json.loads(output.getvalue())
        self.assertAlmostEqual(pose['position']['x'], 0.9)
        self.assertAlmostEqual(pose['orientation']['z'], -1e-6)
