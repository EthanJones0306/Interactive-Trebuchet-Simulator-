import numpy as np

def normal_force(delta, deltadot, first_contact_velocity, k, syst):
    if delta > 0 and first_contact_velocity != 0:  # Only calculate Fn if there is contact
        Fn = (k * (delta ** 1.5)) * (1 + (3 * (1 - syst.e ** 2)) / 4) * (deltadot / first_contact_velocity)
        Fn = max(0, Fn)  # Ensure Fn is non-negative
    else:
        Fn = 0  # No force if there is no contact or first_contact_velocity is zero

    return Fn
