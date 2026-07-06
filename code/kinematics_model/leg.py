import numpy as np
from . import matrixTranformations as mt
from . import kinematics as kin

class Leg:
    def __init__(self, hip_len: float, leg_len: float, feet_len: float, theta1: float, theta2: float, theta3: float, mStart: np.ndarray, R: bool):
        self.hip_len = hip_len # Length of the hip segment
        self.leg_len = leg_len # Length of the leg segment
        self.feet_len = feet_len # Length of the foot segment
        self.theta1 = theta1 # current angle of the first servo (hip)
        self.theta2 = theta2 # current angle of the second servo (leg)
        self.theta3 = theta3 # current angle of the third servo (foot)
        self.mStart = mStart # Homogeneous transformation matrix from the body center to the leg base, 4x4
        self.R = R # True if the leg is on the right side of the robot

    def setAngles(self, theta1: float, theta2: float, theta3: float):
        self.theta1 = theta1
        self.theta2 = theta2
        self.theta3 = theta3

    def getAngles(self) -> tuple:
        return self.theta1, self.theta2, self.theta3
    
    def setHomogTransform(self, mStart: np.ndarray):
        # Updates the homogeneous trasform that places the leg base in the robot body
        self.mStart = mStart

    def getHomogTransform(self) -> np.ndarray:
        return self.mStart
    
    def _t01(self) -> np.ndarray:
        # Returns t01 homogeneous transformation matrix of the current theta1 and hip_len
        return kin.t01(self.theta1, self.hip_len)
    
    def _t12(self) -> np.ndarray:
        # Returns t12 homogeneous transformation matri, just reorients the coordinate frame
        return kin.t12()
    
    def _t23(self) -> np.ndarray:
        # Returns t23 homogeneous transformation matrix of the current theta2 and leg_len
        return kin.t23(self.theta2, self.leg_len)
    
    def _t34(self) -> np.ndarray:
        # Returns t34 homogeneous transformation matrix of the current theta3 and feet_len
        return kin.t34(self.theta3, self.feet_len)
    
    def _footTransform(self) -> np.ndarray:
        # Calculates the complete transfromation fomr the robot body to the foot
        return self.mStart @ self._t01() @ self._t12() @ self._t23() @ self._t34()
    
    def setLocalCoords(self, x: float, y: float, z: float):
        # Set the local coordinates of the foot with inverse kinematics, 3x1
        ang = kin.inverseKinematics(x, y, z, self.hip_len, self.leg_len, self.feet_len, self.R)

        self.setAngles(ang[0], ang[1], ang[2])

    def setGlobalCoords(self, x: float, y: float, z: float):
        # Set the global coordinates of the foot with inverse kinematics, 3x1
        invM = mt.invTransformMatrix(self.mStart)
        localCoords = invM @ np.array([[x], [y], [z], [1]])

        self.setLocalCoords(localCoords[0, 0], localCoords[1, 0], localCoords[2, 0])

    def getGlobalCoords(self) -> np.ndarray:
        # Obtain the global coordinates of the foot
        return self._footTransform()[0:3, 3].copy()

    def getDrawableCoords(self) -> tuple:
        # Obtain the coordinates for drawing the leg, 3x1

        p1 = self.mStart[0:3, 3].copy()

        m2 = self.mStart @ self._t01() @ self._t12()
        p2 = m2[0:3, 3].copy()

        m3 = m2 @ self._t23()
        p3 = m3[0:3, 3].copy()

        m4 = m3 @ self._t34()
        p4 = m4[0:3, 3].copy()

        return p1, p2, p3, p4
                         
    