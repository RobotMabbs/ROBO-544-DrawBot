
import numpy as np

def deg(theta):
    return np.degrees(theta)

def cosd(theta):
    return np.cos(np.radians(theta))

def sind(theta):
    return np.sin(np.radians(theta))

def rotXd(theta):
    """
    rotXd: Return homogenous rotation matrix in X given theta (deg)
    """
    return np.array([[1, 0, 0, 0],
                    [0, cosd(theta), -sind(theta), 0],
                    [0, sind(theta), cosd(theta), 0],
                    [0, 0, 0, 1]])

def rotZd(theta):
    """
    rotZd: Return homogenous rotation matrix in Z given theta (deg)
    """
    return np.array([[cosd(theta), -sind(theta), 0, 0],
                    [sind(theta), cosd(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]])

def dhTransformd(a, d, alpha, theta):
    """
    dhTransform: Return homogenous transformation matrix given
    a = distance along Xi axis (cm)
    d = distance along Zi-1 axis (cm)
    alpha = angle about Xi axis (deg)
    theta = angle about Zi-1 axis (deg)
    """
    return transZ(d) @ rotZd(theta) @ transX(a) @ rotXd(alpha)

def rotX(theta):
    """
    rotX: Return homogenous rotation matrix in X given theta (rad)
    """
    return np.array([[1, 0, 0, 0],
                    [0, np.cos(theta), -np.sin(theta), 0],
                    [0, np.sin(theta), np.cos(theta), 0],
                    [0, 0, 0, 1]])

def rotZ(theta):
    """
    rotZ: Return homogenous rotation matrix in Z given theta (rad)
    """
    return np.array([[np.cos(theta), -np.sin(theta), 0, 0],
                    [np.sin(theta), np.cos(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]])

def transX(d):
    """
    transX: Return homogenous translation matrix in X given d (cm)
    """
    return np.array([[1, 0, 0, d],
                    [0, 1, 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]])

def transZ(d):
    """
    transZ: Return homogenous translation matrix in Z given d (cm)
    """
    return np.array([[1, 0, 0, 0],
                    [0, 1, 0, 0],
                    [0, 0, 1, d],
                    [0, 0, 0, 1]])

def dhTransform(a, d, alpha, theta):
    """
    dhTransform: Return homogenous transformation matrix given
    a = distance along Xi axis (cm)
    d = distance along Zi-1 axis (cm)
    alpha = angle about Xi axis (rad)
    theta = angle about Zi-1 axis (rad)
    """
    return transZ(d) @ rotZ(theta) @ transX(a) @ rotX(alpha)