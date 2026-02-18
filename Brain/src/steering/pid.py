import time

class PIDController:
    def __init__(self, kp, ki, kd, setpoint=0.0, output_limits=(None, None)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self._min_output, self._max_output = output_limits

        self._prev_error = 0.0
        self._integral = 0.0
        self._last_time = time.time()

    def compute(self, measurement):
        """
        Calculates the PID output based on the current measurement.
        """
        now = time.time()
        dt = now - self._last_time
        if dt <= 0:
            dt = 1e-6  # Prevent division by zero

        error = self.setpoint - measurement
        
        # Proportional term
        p_term = self.kp * error
        
        # Integral term with basic anti-windup
        self._integral += error * dt
        i_term = self.ki * self._integral
        
        # Derivative term (on measurement to avoid derivative kick)
        d_term = self.kd * (error - self._prev_error) / dt

        output = p_term + i_term + d_term

        # Apply output limits
        if self._min_output is not None or self._max_output is not None:
            output = max(self._min_output, min(output, self._max_output))

        # Save state for next iteration
        self._prev_error = error
        self._last_time = now

        return output

    def reset(self):
        self._integral = 0.0
        self._prev_error = 0.0
        self._last_time = time.time()