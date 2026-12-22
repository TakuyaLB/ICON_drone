import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'simulation'/'isaac'))
from cad_arm_pid import PositionServo, InternalServoPID

class PositionServoTest(unittest.TestCase):
    def test_rate_limiting_and_command_period(self):
        servo=PositionServo(max_speed=1.,update_period=.02)
        self.assertEqual(servo.update(1.,.01),0.)
        self.assertAlmostEqual(servo.update(1.,.01),.02)
    def test_quantization_and_joint_limit(self):
        import math
        servo=PositionServo(max_speed=1000.,update_period=.02)
        target=servo.update(10.,.02)
        self.assertLessEqual(abs(target),math.pi/3+math.radians(240)/2000)
        self.assertAlmostEqual(target/(math.radians(240)/1000),round(target/(math.radians(240)/1000)))
    def test_internal_loop_limits_torque_and_integral(self):
        controller=InternalServoPID()
        for _ in range(100):
            self.assertEqual(controller.update(1.,0.,0.,.01),1.)
        self.assertEqual(controller.integral,0.)
        self.assertLess(controller.update(0.,0.,.5,.01),0.)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError): PositionServo().update(float('nan'),.01)
        with self.assertRaises(ValueError): PositionServo().update(0,0)
