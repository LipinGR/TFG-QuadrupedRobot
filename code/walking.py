from math import degrees
from time import sleep
import numpy as np
import sys
import os
BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.append(BASE_DIR)

from kinematics_model.robot import Robot
from gait import TrotGait
from servoController import ServoController

ROBOT_LEG_ORDER = ["RB", "RF", "LF", "LB"]

# General walking configuration
FPS = 20
RAMP_TIME = 1.0
CYCLES = 20

# Create robot model, gait generator and servo controller
robot = Robot()

gait = TrotGait(
    step_length=0.05,
    step_height=0.025,
    rear_step_height=0.030,
    period=2.0,
)

controller = ServoController()


# Stable simulation pose
# These are kinematic angles, not servo angles
stable_angles_rad = {
    "RB": [0.0, -76.0 * np.pi / 180, 102.0 * np.pi / 180],
    "RF": [0.0, -84.0 * np.pi / 180, 116.0 * np.pi / 180],
    "LF": [0.0, 84.0 * np.pi / 180, -116.0 * np.pi / 180],
    "LB": [0.0, 76.0 * np.pi / 180, -102.0 * np.pi / 180],
}


# Convert stable pose from radians to degrees
stable_angles_deg = {
    leg: [degrees(a) for a in stable_angles_rad[leg]]
    for leg in ROBOT_LEG_ORDER
}


# Set the robot model in the stable pose
robot.setLegAngles(
    tuple(stable_angles_rad[leg] for leg in ROBOT_LEG_ORDER)
)


# Get the initial foot positions from the stable pose
leg_coordinates = dict(zip(ROBOT_LEG_ORDER, robot.getLegCoordinates()))

stable_feet = {
    leg: np.array(leg_coordinates[leg][-1], dtype=float)
    for leg in ROBOT_LEG_ORDER
}

base_feet = stable_feet


def smoothstep(x):
    # Smooths a value between 0 and 1
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def angles_rad_to_deg_dict(angles_rad):
    # Converts the angles returned by the model from radians to degrees
    result = {}

    for leg, angle_set in zip(ROBOT_LEG_ORDER, angles_rad):
        result[leg] = [degrees(a) for a in angle_set]

    return result


def compute_kin_angles_from_feet(foot_targets):
    robot.setAbsoluteFootCoordinates(foot_targets)
    angles_rad = robot.getLegAngles()
    return angles_rad_to_deg_dict(angles_rad)


def main():

    input("Press ENTER to start walking...")

    controller.move_robot_smooth(
        stable_angles_deg,
        steps=60,
        delay=0.03,
    )

    sleep(1)

    # Compute the total number of frames for the walking sequence
    total_time = CYCLES * gait.period
    total_frames = int(total_time * FPS)

    stable_targets = np.array([
        stable_feet[leg]
        for leg in ROBOT_LEG_ORDER
    ])

    for frame in range(total_frames):
        # Current time of the walking sequence
        t = frame / FPS

        if t < RAMP_TIME:
            # Smooth transition from stable pose to gait movement
            alpha = smoothstep(t / RAMP_TIME)

            gait_targets = gait.all_feet_positions(base_feet, t)
            foot_targets = stable_targets + alpha * (gait_targets - stable_targets)

        else:
            # Normal gait movement
            foot_targets = gait.all_feet_positions(base_feet, t)

        # Convert target foot positions into kinematic angles
        target_angles_deg = compute_kin_angles_from_feet(foot_targets)

        # Send the target angles to the servos smoothly
        controller.move_robot_smooth(
            target_angles_deg,
            steps=2,
            delay=0.015,
        )

    # Return to stable pose after walking
    controller.move_robot_smooth(
        stable_angles_deg,
        steps=60,
        delay=0.03,
    )

    print("Done.")


if __name__ == "__main__":
    main()