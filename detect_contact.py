import numpy as np

def detect_contact(unconstrained_dy, syst, theta, thetadot, phi, phidot, first_contact, first_contact_velocity):
    """
    Detect contact and calculate delta and deltadot for the current step.

    Parameters:
    - unconstrained_dy: Current unconstrained projectile y-position
    - syst: System parameters (e.g., ground level, r_p, etc.)
    - theta: Current theta angle
    - thetadot: Current theta angular velocity
    - phi: Current phi angle
    - phidot: Current phi angular velocity
    - first_contact: Boolean flag for first contact
    - first_contact_velocity: Velocity at first contact

    Returns:
    - delta: Deformation (penetration depth) at the current step
    - deltadot: Rate of deformation (velocity) at the current step
    - first_contact: Updated first contact flag
    - first_contact_velocity: Updated first contact velocity
    """
    # Check if the projectile is in contact with the ground
    if (unconstrained_dy - syst.r_p) < syst.ground_level:
        delta = max(0, min(syst.ground_level - (unconstrained_dy - syst.r_p), 0.01))  # Clamp delta to 10 mm
        deltadot = - (syst.bc * np.cos(theta) * thetadot + syst.cd * np.cos(phi) * phidot)

        # Detect first contact
        if not first_contact and deltadot > 0:
            first_contact = True
            first_contact_velocity = deltadot
    else:
        delta = 0
        deltadot = 0

    # print(f"Delta: {delta}, DeltaDot: {deltadot}")

    return delta, deltadot, first_contact, first_contact_velocity
