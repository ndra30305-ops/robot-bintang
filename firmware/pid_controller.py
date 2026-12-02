
class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0
        self.previous_error = 0

    def calculate(self, setpoint, actual, dt):
        if dt < 0:
            raise ValueError("dt cannot be negative")

        error = setpoint - actual

        self.integral += error * dt

        if dt > 0:
            derivative = (error - self.previous_error) / dt
        else:
            derivative = 0

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        self.previous_error = error
        return output


if __name__ == "__main__":
    pid = PIDController(kp=1.0, ki=0.1, kd=0.05)

    output = pid.calculate(
        setpoint=100,
        actual=80,
        dt=0.1
    )

    print("PID Output:", output)
