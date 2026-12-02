
class PIDController:
    def __init__(self, kp, ki, kd, output_min=-100, output_max=100):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.output_min = output_min
        self.output_max = output_max

        self.integral = 0
        self.previous_error = 0

    def calculate(self, setpoint, actual, dt):
        if dt < 0:
            raise ValueError("dt cannot be negative")

        error = setpoint - actual

        if dt > 0:
            derivative = (error - self.previous_error) / dt
        else:
            derivative = 0

        # Calculate integral candidate
        candidate_integral = self.integral + error * dt

        candidate_output = (
            self.kp * error
            + self.ki * candidate_integral
            + self.kd * derivative
        )

        # Anti-windup: stop integration when saturation
        # would be made worse by the current error.
        if not (
            (candidate_output > self.output_max and error > 0)
            or
            (candidate_output < self.output_min and error < 0)
        ):
            self.integral = candidate_integral

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        output = max(self.output_min, min(output, self.output_max))

        self.previous_error = error
        return output


if __name__ == "__main__":
    pid = PIDController(
        kp=1.0,
        ki=0.1,
        kd=0.05,
        output_min=-100,
        output_max=100
    )

    output = pid.calculate(100, 80, 0.1)

    print("PID Output:", output)
