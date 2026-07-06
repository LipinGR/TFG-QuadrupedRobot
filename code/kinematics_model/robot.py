import numpy as np
from math import pi

from . import matrixTranformations as mt
from . import kinematics as kin
from .leg import Leg

d2r = pi / 180


class Robot:
    def __init__(self, x=0, y=0.18, z=0, phi=0, theta=0, psi=0):
        self.hip_len = 0.055
        self.leg_len = 0.1075
        self.feet_len = 0.130

        self.body_width = 0.078
        self.body_length = 0.186

        # Robot position in the global coordinate system
        self.x = x 
        self.y = y
        self.z = z

        # Robot orientation in the global coordinate system
        self.phi = phi
        self.theta = theta
        self.psi = psi

        # Homogeneous transformation matrix from the global coordinate system to the robot body, 4x4
        self.mBody = (
            mt.homogTransMatrix(self.x, self.y, self.z)
            @ mt.homogRotMatrix(self.phi, self.theta, self.psi)
        )

        # Initial angles of the legs, in radians
        self.rb_angles = (0, -30 * d2r, 60 * d2r)
        self.rf_angles = (0, -30 * d2r, 60 * d2r)
        self.lf_angles = (0, 30 * d2r, -60 * d2r)
        self.lb_angles = (0, 30 * d2r, -60 * d2r)

        self.legs = {}

        self.legs["RB"] = Leg(
            self.hip_len,
            self.leg_len,
            self.feet_len,
            self.rb_angles[0],
            self.rb_angles[1],
            self.rb_angles[2],
            kin.tRB(self.mBody, self.body_length, self.body_width),
            True
        )

        self.legs["RF"] = Leg(
            self.hip_len,
            self.leg_len,
            self.feet_len,
            self.rf_angles[0],
            self.rf_angles[1],
            self.rf_angles[2],
            kin.tRF(self.mBody, self.body_length, self.body_width),
            True
        )

        self.legs["LF"] = Leg(
            self.hip_len,
            self.leg_len,
            self.feet_len,
            self.lf_angles[0],
            self.lf_angles[1],
            self.lf_angles[2],
            kin.tLF(self.mBody, self.body_length, self.body_width),
            False
        )

        self.legs["LB"] = Leg(
            self.hip_len,
            self.leg_len,
            self.feet_len,
            self.lb_angles[0],
            self.lb_angles[1],
            self.lb_angles[2],
            kin.tLB(self.mBody, self.body_length, self.body_width),
            False
        )

    def getLegCoordinates(self):
        # Returns the global coordinates of the legs joints
        return (
            self.legs["RB"].getDrawableCoords(),
            self.legs["RF"].getDrawableCoords(),
            self.legs["LF"].getDrawableCoords(),
            self.legs["LB"].getDrawableCoords()
        )

    def setLegAngles(self, leg_angles):
        # Set the angles of the legs in local coordinates
        self.legs["RB"].setAngles(*leg_angles[0])
        self.legs["RF"].setAngles(*leg_angles[1])
        self.legs["LF"].setAngles(*leg_angles[2])
        self.legs["LB"].setAngles(*leg_angles[3])

    def getLegAngles(self):
        return (
            self.legs["RB"].getAngles(),
            self.legs["RF"].getAngles(),
            self.legs["LF"].getAngles(),
            self.legs["LB"].getAngles()
        )

    def setAbsoluteFootCoordinates(self, foot_coords):
        # Set the global coordinates of the feet in the global coordinate system
        self.legs["RB"].setGlobalCoords(*foot_coords[0])
        self.legs["RF"].setGlobalCoords(*foot_coords[1])
        self.legs["LF"].setGlobalCoords(*foot_coords[2])
        self.legs["LB"].setGlobalCoords(*foot_coords[3])

    def setAbsoluteBodyPose(self, mBody):
        # Updates the body pose

        foot_coords = {
            "RB": self.legs["RB"].getGlobalCoords(),
            "RF": self.legs["RF"].getGlobalCoords(),
            "LF": self.legs["LF"].getGlobalCoords(),
            "LB": self.legs["LB"].getGlobalCoords()
        }

        self.mBody = mBody

        self.legs["RB"].setHomogTransform(
            kin.tRB(self.mBody, self.body_length, self.body_width)
        )
        self.legs["RF"].setHomogTransform(
            kin.tRF(self.mBody, self.body_length, self.body_width)
        )
        self.legs["LF"].setHomogTransform(
            kin.tLF(self.mBody, self.body_length, self.body_width)
        )
        self.legs["LB"].setHomogTransform(
            kin.tLB(self.mBody, self.body_length, self.body_width)
        )

        self.setAbsoluteFootCoordinates(np.array([
            foot_coords["RB"],
            foot_coords["RF"],
            foot_coords["LF"],
            foot_coords["LB"]
        ]))

    def setBodyAngles(self, phi=0, theta=0, psi=0):
        # Updates the body orientation while keeping the feet fixed in their current global positions
        mBody = self.mBody.copy()
        mBody[0:3, 0:3] = mt.rotMatrix(phi, theta, psi)

        self.phi = phi
        self.theta = theta
        self.psi = psi

        self.setAbsoluteBodyPose(mBody)