
import unittest
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "firmware"))

from pid_controller import PIDController


class TestPIDController(unittest.TestCase):

    def test_basic_pid_output(self):
        pid = PIDController(1.0, 0.1, 0.05)
        output = pid.calculate(100, 80, 0.1)
        self.assertAlmostEqual(output, 30.2)

    def test_output_upper_limit(self):
        pid = PIDController(10, 0, 0, output_max=100)
        output = pid.calculate(100, 0, 0.1)
        self.assertEqual(output, 100)

    def test_output_lower_limit(self):
        pid = PIDController(10, 0, 0, output_min=-100)
        output = pid.calculate(0, 100, 0.1)
        self.assertEqual(output, -100)

    def test_negative_dt(self):
        pid = PIDController(1, 0, 0)
        with self.assertRaises(ValueError):
            pid.calculate(100, 80, -0.1)

    def test_anti_windup_prevents_integral_growth(self):
        pid = PIDController(
            kp=10,
            ki=1,
            kd=0,
            output_min=-100,
            output_max=100
        )

        output = pid.calculate(100, 0, 1)

        self.assertEqual(output, 100)
        self.assertEqual(pid.integral, 0)


if __name__ == "__main__":
    unittest.main()
