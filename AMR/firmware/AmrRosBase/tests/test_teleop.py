import sys
from pathlib import Path
import unittest
import math
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from teleop_policy import convert_twist, compatible


class TeleopTest(unittest.TestCase):
    def test_forward_and_zero(self):
        cmd = convert_twist([.15, 0, 0, 0, 0, 0])
        self.assertEqual(cmd.mode, 0)
        self.assertAlmostEqual(cmd.left, 3)
        self.assertAlmostEqual(cmd.right, 3)
        self.assertTrue(convert_twist([0]*6).zero)

    def test_turn_signs(self):
        left = convert_twist([0, 0, 0, 0, 0, .45])
        right = convert_twist([0, 0, 0, 0, 0, -.45])
        self.assertEqual(left.mode, 1)
        self.assertLess(left.left, 0)
        self.assertGreater(left.right, 0)
        self.assertGreater(right.left, 0)
        self.assertLess(right.right, 0)
        self.assertFalse(compatible(left, right))

    def test_arc_common_scaling(self):
        cmd = convert_twist([.15, 0, 0, 0, 0, .45])
        self.assertLessEqual(max(abs(cmd.left), abs(cmd.right)), 3)
        self.assertGreaterEqual(cmd.left, 0)
        self.assertAlmostEqual(cmd.left/cmd.right, (.15-.45*.325/2)/(.15+.45*.325/2))
        self.assertFalse(compatible(cmd, convert_twist([0, 0, 0, 0, 0, .45])))

    def test_reject_uncommissioned_commands(self):
        for values in ([-.1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0],
                       [math.nan, 0, 0, 0, 0, 0], [.01, 0, 0, 0, 0, .45]):
            with self.assertRaises(ValueError): convert_twist(values)


if __name__ == '__main__': unittest.main()
