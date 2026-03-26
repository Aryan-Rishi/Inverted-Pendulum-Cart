import numpy as np

class PIDController:
    def __init__(self):
        # PID Gains - Gemini will tune these
        self.kp = -103.0779
        self.ki = -484.4390
        self.kd = -5.4832
        
        self.integral_error = 0.0
        self.previous_error = 0.0

    def update(self, x, dt):
        # PID Controller for Angle Stabilization (Inverted Pendulum)
        # We control based on state[2] (Angle).
        
        # Mapping: x[0]=Position, x[2]=Angle
        # If generic, we try our best.
        
        val = 0.0
        if len(x) > 2:
            val = x[2] # Angle
        else:
            val = x[0]
            
        target = 0.0
        error = target - val
        
        self.integral_error += error * dt
        derivative = (error - self.previous_error) / dt if dt > 0 else 0.0
        
        u = (self.kp * error) + (self.ki * self.integral_error) + (self.kd * derivative)
        
        self.previous_error = error
        return np.array([float(u)]*2)