import numpy as np
from math import sin, pi


LEG_ORDER = ["RB", "RF", "LF", "LB"]


class TrotGait:
# In a trot, diagonal pairs of legs move together
    def __init__(
        self,
        step_length=0.05,
        step_height=0.025,
        rear_step_height=0.030,
        period=2.00,
    ):  
        self.step_length = step_length
        self.step_height = step_height
        self.rear_step_height = rear_step_height
        self.period = period

        self.pair_a = ["RB", "LF"]
        self.pair_b = ["RF", "LB"]

    def smoothstep(self, x):
        # Smooths the phase value between 0 and 1
        x = max(0.0, min(1.0, x))
        return x * x * (3.0 - 2.0 * x)

    def get_step_height(self, leg_name):
        if leg_name in ["RB", "LB"]:
            return self.rear_step_height
        return self.step_height

    def swing_trajectory(self, phase, leg_name):
        # Computes the trajectory when the leg is in swing phase
        # During swing, the leg lifts, moves forward and goes back down

        s = self.smoothstep(phase)

        # Horizontal foot displacement during the step
        x_offset = self.step_length / 2.0 - self.step_length * s

        # Vertical foot displacement used to lift the foot
        # In this model, negative Y lifts the foot
        y_offset = -self.get_step_height(leg_name) * sin(pi * phase)

        return x_offset, y_offset

    def stance_trajectory(self, phase):
        # Computes the trajectory when the leg is in stance phase
        # During stance, the foot stays on the ground and moves backward relative to the body

        s = self.smoothstep(phase)

        # Horizontal foot displacement while supporting the body
        x_offset = -self.step_length / 2.0 + self.step_length * s
        
        # In stance, the foot is not lifted
        y_offset = 0.0

        return x_offset, y_offset

    def foot_position(self, leg_name, base_feet, t):
        # Computes the position of one specific foot at time t
        cycle_t = (t % self.period) / self.period
        foot = base_feet[leg_name].copy()

        if cycle_t < 0.5:
            # First half of the gait cycle
            phase = cycle_t / 0.5

            if leg_name in self.pair_a:
                x_offset, y_offset = self.swing_trajectory(phase, leg_name)
            else:
                x_offset, y_offset = self.stance_trajectory(phase)

        else:   # Second half of the gait cycle
            phase = (cycle_t - 0.5) / 0.5

            if leg_name in self.pair_b:
                x_offset, y_offset = self.swing_trajectory(phase, leg_name)
            else:
                x_offset, y_offset = self.stance_trajectory(phase)

        foot[0] += x_offset
        foot[1] += y_offset

        return foot

    def all_feet_positions(self, base_feet, t):
        # Computes the positions of all feet at time t
        return np.array([
            self.foot_position(name, base_feet, t)
            for name in LEG_ORDER
        ])