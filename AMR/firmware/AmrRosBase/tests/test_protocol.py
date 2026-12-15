import sys
from pathlib import Path
import unittest
import math
import xml.etree.ElementTree as ET
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from protocol import parse, FEEDBACK, IMU, STATUS


class ProtocolTest(unittest.TestCase):
    def test_exact_ticks_and_identity(self):
        data = dict.fromkeys(FEEDBACK, 0)
        data.update(token=4294967295, session=1234, sequence=99, state=4,
                    left_ticks=123456789, right_ticks=-123456789)
        kind, parsed = parse('B1,'+','.join(str(data[k]) for k in FEEDBACK))
        self.assertEqual(kind, 'B1')
        self.assertEqual(parsed['left_ticks'], 123456789)
        self.assertEqual(parsed['right_ticks'], -123456789)
        self.assertEqual(parsed['token'], 4294967295)

    def test_invalid_imu_explicit_nan(self):
        data = dict.fromkeys(IMU, 0)
        data['ax'] = float('nan')
        kind, parsed = parse('I1,'+','.join(str(data[k]) for k in IMU))
        self.assertEqual(kind, 'I1')
        self.assertEqual(parsed['valid'], 0)

    def test_nav2_fragment_keeps_tight_goals_and_our_speed_bounds(self):
        root = Path(__file__).resolve().parents[1]
        data = yaml.safe_load((root/'config/nav2_commissioning.yaml').read_text())
        controller = data['controller_server']['ros__parameters']
        self.assertEqual(controller['controller_frequency'], 20)
        self.assertEqual(controller['progress_checker']['required_movement_radius'], .5)
        self.assertEqual(controller['progress_checker']['movement_time_allowance'], 10)
        goal = controller['goal_checker']
        self.assertEqual(goal['xy_goal_tolerance'], .05)
        self.assertAlmostEqual(goal['yaw_goal_tolerance'], math.pi/180)
        self.assertEqual(goal['plugin'], 'nav2_controller::StoppedGoalChecker')
        self.assertFalse(goal['stateful'])
        smoother = data['velocity_smoother']['ros__parameters']
        self.assertEqual(smoother['velocity_timeout'], .5)
        self.assertEqual(smoother['max_velocity'], [.15, 0, .45])
        self.assertNotIn('diff_drive_controller', data)

    def test_spin_allowance_is_an_action_input(self):
        path = Path(__file__).resolve().parents[1]/'config/spin_example.xml'
        spin = ET.parse(path).getroot().find('./BehaviorTree/Spin')
        self.assertEqual(float(spin.attrib['time_allowance']), 10)
        self.assertEqual(spin.attrib['spin_dist'], '{spin_angle}')
        self.assertNotIn('disable_collision_checks', spin.attrib)

    def test_schema_and_rejection(self):
        self.assertEqual(len(STATUS), 35)
        self.assertEqual(parse('S1,'+','.join(['0']*35))[0], 'S1')
        for text in ('1,2,3', 'B1,0', 'S2,'+','.join(['0']*35)):
            with self.assertRaises(ValueError): parse(text)
        row = ['0']*len(FEEDBACK)
        row[FEEDBACK.index('left_ticks')] = '1.5'
        with self.assertRaises(ValueError): parse('B1,'+','.join(row))
        row[FEEDBACK.index('left_ticks')] = '1'
        row[FEEDBACK.index('left_pwm')] = '61'
        with self.assertRaises(ValueError): parse('B1,'+','.join(row))


if __name__ == '__main__': unittest.main()
