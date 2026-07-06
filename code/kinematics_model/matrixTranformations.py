#!usr/bin/env python3

import numpy as np
from math import cos, sin


def rotX(ang: float) -> np.ndarray:
    # X rotation matrix, 3x3
    return np.array([[1,        0,         0],
                     [0, cos(ang), -sin(ang)],
                     [0, sin(ang), cos(ang)]])

def rotY(ang: float) -> np.ndarray:
    # Y rotation matrix, 3x3
    return np.array([[cos(ang), 0, sin(ang)],
                     [0,        1,        0],
                     [-sin(ang),0, cos(ang)]])

def rotZ(ang: float) -> np.ndarray:
    # Z rotation matrix, 3x3
    return np.array([[cos(ang), -sin(ang), 0],
                     [sin(ang), cos(ang),  0],
                     [0,        0,         1]])

def rotMatrix(angX: float, angY: float, angZ: float) -> np.ndarray:
    """
    Rotation matrix around all three axes, 3x3, local

        [ R00  R01  R02 ]
        [ R10  R11  R12 ]
        [ R20  R21  R22 ]
    """
    return rotZ(angZ) @ rotY(angY) @ rotX(angX)

def homogRotMatrix(angX: float, angY: float, angZ: float) -> np.ndarray:
    """
    Homogeneous rotation matrix around all three axes, 4x4

        [ R00  R01  R02   0 ]
        [ R10  R11  R12   0 ]
        [ R20  R21  R22   0 ]
        [  0    0    0    1 ]
"""
    m = np.eye(4)
    m[:3, :3] = rotMatrix(angX, angY, angZ)
    return m

def homogTransMatrix(x: float, y: float, z: float) -> np.ndarray:
    """
    Homogeneous translation matrix, 4x4

        [ 1  0  0   x ]
        [ 0  1  0   y ]
        [ 0  0  1   z ]
        [ 0  0  0   1 ]
    """
    m = np.eye(4)
    m[:3, 3] = [x, y, z]
    return m

def transformMatrix(angX: float, angY: float, angZ: float, x: float, y: float, z: float) -> np.ndarray:
    """
    Transform matrix, 4x4

        rotation+translation matrix
            [ R T ]
            [ 0 1 ]
                =
        [ R00  R01  R02   Px ]
        [ R10  R11  R12   Py ]
        [ R20  R21  R22   Pz ]
        [  0    0    0    1  ]
    """
    return homogRotMatrix(angX, angY, angZ) @ homogTransMatrix(x, y, z)

def invTransformMatrix(m: np.ndarray) -> np.ndarray:
    """
    Inverse transform matrix, 4x4

        inverse rotation + inverse translation matrix
            [ R^T  -R^T P ]
            [  0      1   ]
                =
        [ R_inv00  R_inv01  R_inv02   Px_inv ]
        [ R_inv10  R_inv11  R_inv12   Py_inv ]
        [ R_inv20  R_inv21  R_inv22   Pz_inv ]
        [    0        0        0        1    ]
    """
    invM = np.eye(4)
    invM[:3, :3] = m[:3, :3].T
    invM[:3, 3] = -invM[:3, :3] @ m[:3, 3]
    return invM