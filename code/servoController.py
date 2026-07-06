# Controller for walking use

from time import sleep
from adafruit_servokit import ServoKit

KIN_REFERENCE = {
    "RB": [0, 0, 90],
    "RF": [0, 0, 90],
    "LF": [0, 0, -90],
    "LB": [0, 0, -90],
}

SERVO_REFERENCE = {
    "RB": [83.0, 97.0, 97.0],
    "RF": [63.0, 95.0, 88.0],
    "LF": [98.0, 95.0, 88.0],
    "LB": [85.0, 75.0, 95.0],
}

SERVO_CHANNELS = {
    "RF": [0, 1, 2],
    "LF": [4, 5, 6],
    "RB": [8, 9, 10],
    "LB": [12, 13, 14],
}

# Servo directions 1 or -1
DIRECTION = {
    "RF": [1, 1, 1],
    "LF": [1, 1, 1],
    "RB": [1, 1, 1],
    "LB": [1, 1, 1],
}


class ServoController:
    def __init__(self, use_pca=True, frequency=50):
        self.use_pca = use_pca

        self.current_servo_angles = {
            leg: SERVO_REFERENCE[leg].copy()
            for leg in SERVO_REFERENCE
        }

        if self.use_pca:
            if ServoKit is None:
                raise ImportError(
                    "not adafruit installed"
                )

            self.kit = ServoKit(channels=16)
            self.kit.frequency = frequency

            for channels in SERVO_CHANNELS.values():
                for ch in channels:
                    self.kit.servo[ch].set_pulse_width_range(700, 2300)
        else:
            self.kit = None

    def kin_to_servo(self, leg, kin_angles_deg):
        # Simulation angles to servo/real angles

        servo_angles = []

        for i in range(3):
            delta = kin_angles_deg[i] - KIN_REFERENCE[leg][i]
            servo = SERVO_REFERENCE[leg][i] + DIRECTION[leg][i] * delta

            # Range
            servo = max(0, min(180, servo))
            servo_angles.append(servo)

        return servo_angles

    def set_leg_servo_angles(self, leg, servo_angles):
        # Send PWM signal with angles
        self.current_servo_angles[leg] = servo_angles.copy()

        if self.use_pca:
            for channel, angle in zip(SERVO_CHANNELS[leg], servo_angles):
                self.kit.servo[channel].angle = angle
        else:
            print(f"{leg}: {[round(a, 1) for a in servo_angles]}")

    def set_leg_kin_angles(self, leg, kin_angles_deg):
        # Move one leg
        servo_angles = self.kin_to_servo(leg, kin_angles_deg)
        self.set_leg_servo_angles(leg, servo_angles)

    def set_robot_kin_angles(self, robot_kin_angles):
        # Move the 4 legs

        for leg, angles in robot_kin_angles.items():
            self.set_leg_kin_angles(leg, angles)

    def move_robot_smooth(self, target_kin_angles, steps=10, delay=0.02):
        # Interpolate movment to make it smoother

        start_servo = {
            leg: self.current_servo_angles[leg].copy()
            for leg in self.current_servo_angles
        }

        target_servo = {
            leg: self.kin_to_servo(leg, target_kin_angles[leg])
            for leg in target_kin_angles
        }

        for step in range(1, steps + 1):
            alpha = step / steps

            for leg in target_servo:
                interpolated = []

                for i in range(3):
                    angle = start_servo[leg][i] + alpha * (
                        target_servo[leg][i] - start_servo[leg][i]
                    )
                    interpolated.append(angle)

                self.set_leg_servo_angles(leg, interpolated)

            sleep(delay)

    def go_to_reference(self, steps=30, delay=0.02):
        # Return to reference pose
        self.move_robot_smooth(KIN_REFERENCE, steps=steps, delay=delay)