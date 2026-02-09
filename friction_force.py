import numpy as np

def friction_force(v_ij, Fn, syst):
    
    if syst.v_t == 0:
        raise ValueError("Characteristic velocity (v_t) cannot be zero.") # Prevent division by zero

    # Calculate the relative velocity ratio
    vr = np.abs(v_ij) / syst.v_t

    # Calculate the frictional force
    Ff = Fn * (syst.mu_d * np.tanh(4 * vr) + (syst.mu_s - syst.mu_d) * (16 * vr) / (vr**2 + 3)**2)

    return Ff