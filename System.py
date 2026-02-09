import numpy as np
import math

# ========= Constants ========== #
g = 9.81 
alpha = 0.5  # Softening factor for ground reaction force
y0 = 0    # Ground level
Finger_friction_constant = 0.55 # Friction constant between finger and projectile

# ============== Contact constants ============= #
# FRICTION
mu_s = 3.55 # Coefficient of static friction for projectile-ground contact
mu_d = 0.55 # Coefficient of dynamic friction for projectile-ground contact

v_t = 0.001 # Transition velocity between static and dynamic friction (m/s)

Ff_0 = 0 # Initial frictional force

# NORMAL FORCE
e = 0.5 # Coefficient of restitution for projectile-ground impact
vp = 0.5 # Poisson's ratio for ball material
vf = 0.25 # Poisson's ratio for ground material

Ep = 50e6 # Young's modulus for ball material (Pa)
Ef = 80e6 # Young's modulus for ground material (Pa)


# ========== Trebuchet Geometry ========== #

bx = 0 # x-coordinate of beam pivot point
by = 1.5 # y-coordinate of beam pivot point

ab = 1 # Length from beam pivot to counterweight (m)
bc = 2.5 # Length from pivot to end of beam (m)
ac = ab+bc # Length from counterweight to end of beam (m)
cd = 2.5 # Length of sling (m)

bg = ac/2 - ab # Distance from beam pivot to beam center of mass (m)

# Trebuchet legs 

ground_level = 0

leg_length = 1.8 # Length of the legs (m)

leg1x = bx - leg_length * np.cos(math.radians(30))  # x-coordinate of leg 1
leg1y = 0 

leg2x = bx 
leg2y = 0

leg3x = bx + leg_length * np.cos(math.radians(30))  # x-coordinate of leg 3
leg3y = 0

# Counterweight
m_cw = 80.0  # Mass (kg)
r_cw = 0.5    # Radius (m)
I_cw = 2/5 * m_cw * r_cw ** 2 + m_cw * ab ** 2    # Moment of Inertia (Kgm^2)

# Beam
m_b = 30.925           # Mass (kg)
l_b = ac           # Length (m)
I_b = (1/12) * m_b * l_b ** 2 + m_b * bg ** 2          # Moment of Inertia (Kgm^2)

# Projectile
m_p = 0.460 # Mass (kg)
r_p = 0.0931 # Radius (m)
Fn_0 = g * m_p # Initial normal force (N)


I_o = I_cw + I_b # Total moment of inertia about beam pivot

theta_0_deg = -36.87 # degrees
theta_0 = math.radians(theta_0_deg) # Convert degrees to radians (cocking angle)
theta_dot_0 = 0.0 # rad/s

# --- Calculate the required phi_0 to place the projectile on the ground ---
# This solves the equation: ground_level = by + bc*sin(theta_0) + cd*sin(phi_0)
sin_phi_0_arg = (ground_level - by - bc * math.sin(theta_0)) / cd

# Add a check to ensure the value is valid for arcsin before calculating
if abs(sin_phi_0_arg) <= 1:
    # asin() gives the incorrect angle (pointing up/back)
    incorrect_phi_0 = math.asin(sin_phi_0_arg)
    
    # The correct angle is on the other side of 90 degrees (pi radians)
    phi_0 = math.pi - incorrect_phi_0
else:
    # This case happens if the arm is too short to reach the ground from this angle
    phi_0 = math.radians(180) # A default fallback value
    print("Warning: Impossible starting geometry. The arm cannot reach the ground at this angle.")

phi_dot_0 = 0.0 # rad/s