import numpy as np
import System as syst

def get_accelerations(theta, thetadot, phi, phidot, Fn, Ff):
    # --- Pre-calculate trigonometric values for readability ---
    sn = np.sin(theta - phi)
    cs = np.cos(theta - phi)
    
    # --- 1. Calculate Arm Acceleration (theta_ddot) ---
    theta_num1 = (syst.m_p * syst.bc * syst.g * np.sin(phi) * sn)
    theta_num2 = (syst.m_cw * syst.ab - syst.m_b * syst.bg) * syst.g * np.cos(theta)
    theta_num3_bracket = (- syst.bc * thetadot**2 * cs - syst.cd * phidot**2)
    theta_num3 = theta_num3_bracket * syst.m_p * syst.bc * sn
    theta_num4 = ( Fn * np.sin(phi) - Ff * np.cos(phi) )* syst.bc * sn
    theta_numerator = theta_num1 + theta_num2 + theta_num3 + theta_num4
    
    theta_den1 = syst.m_p * (syst.bc**2) * (sn**2)
    theta_den2 = syst.I_o
    theta_denominator = theta_den1 + theta_den2
    
    theta_ddot = theta_numerator / theta_denominator

    # --- 2. Calculate Sling Acceleration (phi_ddot) ---
    phi_num1 = syst.bc * thetadot**2 * sn
    phi_num2 = -syst.bc * theta_ddot * cs
    phi_num3 = -syst.g * np.cos(phi) + (syst.m_p ** -1) * (Fn * np.cos(phi) + Ff * np.sin(phi))
    phi_numerator = phi_num1 + phi_num2 + phi_num3
    
    phi_ddot = phi_numerator / syst.cd    
    # --- 3. Return both values ---
    return theta_ddot, phi_ddot

