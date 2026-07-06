from math import pi, degrees
import numpy as np

d2r = pi / 180


LEG_ORDER = ["RB", "RF", "LF", "LB"]

# PCA9685 channel mapping for each leg's servos
CHANNELS = {
    "RF": [0, 1, 2],
    "LF": [4, 5, 6],
    "RB": [8, 9, 10],
    "LB": [12, 13, 14],
}

# degree references for each leg's servos in kinematics
KIN_REFERENCE = {
    "RB": [0, 0, 90],
    "RF": [0, 0, 90],
    "LF": [0, 0, -90],
    "LB": [0, 0, -90],
}

# Degree references for each leg's servos in servo angles
SERVO_REFERENCE = {
    "RB": [83, 97, 97],
    "RF": [63, 95, 88],
    "LF": [98, 95, 88],
    "LB": [85, 75, 95],
}

# Servo direction
DIRECTIONS = {
    "RF": [1, 1, 1],
    "LF": [1, 1, 1],
    "RB": [1, 1, 1],
    "LB": [1, 1, 1],
}


def clamp(angle):
   # Modify the angle to be within the range of 0 to 180 degrees
    return max(0, min(180, angle))


def kin_to_servo(leg_name, kin_angles_rad):
   # Convert kinematic angles to servo angles for a given leg.

    kin_angles_deg = [a/d2r for a in kin_angles_rad]
    servo_angles = []

    for i in range(3):
        delta = kin_angles_deg[i] - KIN_REFERENCE[leg_name][i]

        servo_angle = (
            SERVO_REFERENCE[leg_name][i]
            + DIRECTIONS[leg_name][i] * delta
        )

        servo_angles.append(clamp(servo_angle))

    return kin_angles_deg, servo_angles

def main():

    angles = np.array([ # if angles are in degrees, convert to radians with *d2r
        [-21.5,   -73.6,    136.6],    # RB
        [-21.5,  -103.5,    131.8],    # RF
        [ 18.8,    88.3,   -118.0],    # LF
        [ 18.8,    64.6,   -122.2]     # LB
    ])# *d2r

    print("=== Kinematic Angles -> Servo Angles ===")
    print()

    for leg_name, kin_angles_rad in zip(LEG_ORDER, angles):
        kin_deg, servo_deg = kin_to_servo(leg_name, kin_angles_rad)

        print(leg_name)
        print("  KIN:   ", [round(a, 2) for a in kin_deg])
        print("  SERVO: ", [round(a, 2) for a in servo_deg])
        print("  PCA ch:    ", CHANNELS[leg_name])
        print()

if __name__ == "__main__":
    main()