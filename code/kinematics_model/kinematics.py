from . import matrixTranformations as mt
from math import pi, cos, sin, atan2, sqrt
import numpy as np

def homogeneous_transform(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """
    Homogeneous transform matrix, 4x4.

    Builds a transform matrix from an already calculated
    rotation matrix R and translation vector t.

        [ R  t ]
        [ 0  1 ]
    """
    return np.block([
        [R, t],
        [np.array([[0, 0, 0, 1]])]
    ])

def tRB(mCenter: np.ndarray, length: float, width: float) -> np.ndarray:
    """
    Transform from the body center to the RB leg base, 4x4.

    Translation from the body center:
        x = -length/2   -> rear side of the body
        y = 0
        z =  width/2   -> right side of the body

    Rotation:
        R = rotY(pi/2), used to orient the local frame of the leg.

    Final transform:
        T_RB = mCenter @ [ R  t ]
                         [ 0  1 ]
    """
    R = mt.rotY(pi/2)
    t = np.array([[-length/2],
                  [    0    ],      
                  [ width/2 ]])

    return mCenter @ homogeneous_transform(R, t)

def tRF(mCenter: np.ndarray, length: float, width: float) -> np.ndarray:
    """
    Transform from the body center to the RF leg base, 4x4.

    Translation from the body center:
        x =  length/2   -> front side of the body
        y = 0
        z =  width/2   -> right side of the body

    Rotation:
        R = rotY(pi/2), same orientation as the other right leg.

    Final transform:
        T_RF = mCenter @ [ R  t ]
                         [ 0  1 ]
    """
    R = mt.rotY(pi/2)
    t = np.array([[length/2],
                  [    0   ],      
                  [width/2 ]])

    return mCenter @ homogeneous_transform(R, t)

def tLB(mCenter: np.ndarray, length: float, width: float) -> np.ndarray:
    """
    Transform from the body center to the LB leg base, 4x4.

    Translation from the body center:
        x = -length/2   -> rear side of the body
        y = 0
        z = -width/2   -> left side of the body

    Rotation:
        R = rotY(-pi/2), because left legs are mirrored
        with respect to the right legs.

    Final transform:
        T_LB = mCenter @ [ R  t ]
                         [ 0  1 ]
    """
    R = mt.rotY(-pi/2)
    t = np.array([[-length/2],
                  [    0    ],      
                  [-width/2 ]])

    return mCenter @ homogeneous_transform(R, t)

def tLF(mCenter: np.ndarray, length: float, width: float) -> np.ndarray:
    """
    Transform from the body center to the LF leg base, 4x4.

    LF is the front-left leg.

    Translation from the body center:
        x =  length/2   -> front side of the body
        y = 0
        z = -width/2   -> left side of the body

    Rotation:
        R = rotY(-pi/2), because left legs are mirrored
        with respect to the right legs.

    Final transform:
        T_LF = mCenter @ [ R  t ]
                         [ 0  1 ]
    """
    R = mt.rotY(-pi/2)
    t = np.array([[length/2],
                  [    0   ],      
                  [-width/2 ]])

    return mCenter @ homogeneous_transform(R, t)

def t01(theta: float, hip_len: float) -> np.ndarray:
    # Transform from joint 0 to joint 1, 4x4
    R = mt.rotZ(theta)
    t = np.array([[-hip_len * cos(theta)],
                  [-hip_len * sin(theta)],
                  [         0           ]])

    return homogeneous_transform(R, t)

def t12() -> np.ndarray:
    # Transform from joint 1 to joint 2, 4x4
    return np.array([
            [ 0,  0, -1, 0],
            [-1,  0,  0, 0],
            [ 0,  1,  0, 0],
            [ 0,  0,  0, 1]
            ])

def t23(theta: float, leg_len: float) -> np.ndarray:
    # Transform from joint 2 to joint 3, 4x4
    R = mt.rotZ(theta)
    t = np.array([[leg_len * cos(theta)],
                  [leg_len * sin(theta)],
                  [         0           ]])

    return homogeneous_transform(R, t)

def t34(theta: float, feet_len: float) -> np.ndarray:
    # Transform from joint 3 to joint 4, 4x4
    R = mt.rotZ(theta)
    t = np.array([[feet_len * cos(theta)],
                  [feet_len * sin(theta)],
                  [         0           ]])

    return homogeneous_transform(R, t)

def t04(theta1: float, theta2: float, theta3: float, hip_len: float, leg_len: float, feet_len: float) -> np.ndarray:
    # Transform from joint 0 to joint 4, 4x4
    return t01(theta1, hip_len) @ t12() @ t23(theta2, leg_len) @ t34(theta3, feet_len)

def inverseKinematics(x: float, y: float, z: float, hip_len: float, leg_len: float, feet_len: float, R: bool) -> np.array:
    # Calculate the joint angles from the foot position (x,y,z)

    D= (x**2 + y**2 + z**2 - hip_len**2 - leg_len**2 - feet_len**2) / (2 * leg_len * feet_len )

    theta1 = atan2(y, x) + atan2(sqrt(x**2 + y**2 - hip_len**2), -hip_len)

    if R:
        theta3 = atan2(sqrt(1 - D**2), D)
    else:
        theta3 = atan2(-sqrt(1 - D**2), D) 

    theta2 = atan2(z, sqrt(x**2 + y**2 - hip_len**2)) - atan2(feet_len * sin(theta3), leg_len + feet_len * cos(theta3))

    return [theta1, theta2, theta3]