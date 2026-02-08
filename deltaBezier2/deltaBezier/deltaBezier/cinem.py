
import math
import numpy as np
from numpy.linalg import inv
#import matplotlib.pyplot as plt 
import time 
import math 
from numpy import pi

'''
configs the robot
rod_B = length of the link connected to the base
rod_ee = length of the link connected to the end-effector
r_b   = radius of the base			(distance from center to pin joints)
r_ee  = radius of the end effector 	(distance from center to universal joints)
'''

def ik(_3d_pose):
    rod_b = 9.5#bicep
    rod_ee = 24.0#barra paralela
    r_b = 10.0#radio base fija
    r_ee = 7.0#radio base movil
    alpha = np.array([0.0, 120.0, 240.0])#angulos entre cada actuador
    # calculates IK, returns theta(deg)
    [x0, y0, z0] = _3d_pose

    F1_pos = ([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    J1_pos = ([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    theta = [0.0, 0.0, 0.0]

    for i in [0, 1, 2]:

        x = x0*cosd(alpha[i]) + y0*sind(alpha[i])
        y = -x0*sind(alpha[i]) + y0*cosd(alpha[i])
        z = z0

        ee_pos = np.array([x, y, z])

        E1_pos = ee_pos + np.array([0, -r_ee, 0])
        E1_prime_pos = np.array([0, E1_pos[1], E1_pos[2]])
        F1_pos[i] = np.array([0, -r_b, 0])

        _x0 = E1_pos[0]
        _y0 = E1_pos[1]
        _z0 = E1_pos[2]
        _yf = F1_pos[i][1]

        c1 = (_x0**2 + _y0**2 + _z0**2 + rod_b**2 - rod_ee**2 - _yf**2)/(2*_z0)
        c2 = (_yf - _y0)/_z0
        c3 = -(c1 + c2*_yf)**2 + (c2**2+ 1)*rod_b**2

        if c3 > 0:
                # print("non existing point")
            J1_y = (_yf - c1*c2 - c3**0.5)/(c2**2 + 1)
            J1_z = c1 + c2*J1_y
            F1_y = -r_b

            theta[i] = math.atan(-J1_z/(F1_y - J1_y))*180/pi

    return theta[0],theta[1],theta[2]#np.array(theta)

def tand(theta):
	return np.tan(theta*pi/180)

def sind(theta):
	return np.sin(theta*pi/180)

def cosd(theta):
	return np.cos(theta*pi/180)
