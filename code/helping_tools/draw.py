
import numpy as np
import matplotlib.pyplot as plt
from math import pi
import sys
import os
BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.append(BASE_DIR)

from kinematics_model.robot import Robot

d2r = pi / 180

# creates robot
robot = Robot(x=0, y=0.18, z=0)

# foot position
L_pose=np.array([
            [0.037 , 0.0725, 0.094 ],  # RB
            [0.223 , 0.0725, 0.094 ],  # RF
            [ 0.223 , 0.0725, -0.094 ],  # LF
            [0.037 , 0.0725, -0.094 ],  # LB 
            ])

foot_pose = L_pose
robot.setAbsoluteFootCoordinates(foot_pose)
robot.setBodyAngles(0 * d2r, 0 * d2r, 0 * d2r)
coords = robot.getLegCoordinates()
angles = robot.getLegAngles() 

# print legs radiants
for i, leg in enumerate(angles):
    print(f"  {['RB', 'RF', 'LF', 'LB'][i]}: {a for a in leg]} rad")


coords = [
    tuple(p.copy() for p in leg)
    for leg in coords
]

# align legs
knees_z = [leg[2][2] for leg in coords]
min_z = min(knees_z)

for leg_points in coords:
    for p in leg_points:
        p[2] -= min_z

coords_array = np.array(coords, dtype=float)

# Plot
fig = plt.figure(figsize=(8, 8))
ax = fig.add_subplot(111, projection="3d")

ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")

ax.view_init(elev=20, azim=45)

# limits
margin = 0.05

min_x = np.min(coords_array[:, :, 0]) - margin
max_x = np.max(coords_array[:, :, 0]) + margin

min_y = np.min(coords_array[:, :, 1]) - margin
max_y = np.max(coords_array[:, :, 1]) + margin

min_z = 0
max_z = np.max(coords_array[:, :, 2]) + margin

ax.set_xlim(min_x, max_x)
ax.set_ylim(min_y, max_y)
ax.set_zlim(min_z, max_z)

ax.set_box_aspect([1, 1, 1])

# Floor
xx, yy = np.meshgrid(
    np.linspace(min_x, max_x, 10),
    np.linspace(min_y, max_y, 10)
)
zz = np.zeros_like(xx)

# Body
RB = coords[0][0]
RF = coords[1][0]
LF = coords[2][0]
LB = coords[3][0]

body_points = [RB, RF, LF, LB, RB]

ax.plot(
    [p[0] for p in body_points],
    [p[1] for p in body_points],
    [p[2] for p in body_points],
    color="k",
    linewidth=3
)

# legs
colors = ["r", "c", "b"]
leg_names = ["RB", "RF", "LF", "LB"]

for leg_name, leg_points in zip(leg_names, coords):

    for i in range(3):
        ax.plot(
            [leg_points[i][0], leg_points[i + 1][0]],
            [leg_points[i][1], leg_points[i + 1][1]],
            [leg_points[i][2], leg_points[i + 1][2]],
            color=colors[i],
            linewidth=2
        )

    for p in leg_points:
        ax.scatter(p[0], p[1], p[2], s=25)

    foot = leg_points[-1]
    ax.text(foot[0], foot[1], foot[2], leg_name)

plt.tight_layout()
plt.show()