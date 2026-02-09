import numpy as np
import matplotlib.pyplot as plt
import math
import System as syst
import Accelerations as acc


def get_tension(theta, thetaddot, phi):
    # Calculate the tension in the sling
    T = ((syst.m_cw * syst.ab - syst.m_b * syst.bg)*syst.g * np.cos(theta) - syst.I_o * thetaddot)/(syst.bc * np.sin(theta - phi))
    return T 


def get_finger_forces(T, theta, phi, alpha):

    Tx = T * np.cos(alpha+theta-phi) # Horizontal component of the tension force
    Ty = T * np.sin(alpha+theta-phi) # Vertical component of the tension force

    Friction_force = syst.Finger_friction_constant * Ty # Frictional force between finger and projectile

    return Tx, Ty, Friction_force
