import numpy as np
import matplotlib.pyplot as plt
import math
from scipy.interpolate import interp1d
import System as syst
import constrained_accelerations as acc
import spring_constant as sc
import detect_contact as dc
import normal_force as nf
import friction_force as ff
import Finger as fng


# Change this import based on the filename you want to compare with
# results1 has data from 0.1s timestep
# results01 has data from 0.01s timestep 
# results005 has data from 0.005s timestep
import constrainedresults001 as res

plt.close("all") # close any matplotlib figures currently open

alpha_rel = 4 # Relative angle of finger to beam at launch (degrees)
alpha_rel = math.radians(alpha_rel) # Convert to radians

time_step = 0.001 # Time step for update equations
T = 1.5 # Total simulation time (s)

theta_0 = syst.theta_0  # Initial angle for theta
theta_dot_0 = syst.theta_dot_0  # Initial angular velocity for theta
phi_0 = syst.phi_0  # Initial angle for phi
phi_dot_0 = syst.phi_dot_0  # Initial angular velocity for phi

Fn_0 = syst.Fn_0 # Initial normal force
Ff_0 = syst.Ff_0 # Initial frictional force

# ========== 3 point Adams-Bashforth Method ========= #
# This function implements the 3 point Adams-Bashforth method for the trebuchet simulation
# It calculates the angular positions and velocities over time, updating the positions of points A, C, and D
# It returns the time array and the positions of the points A, C, and D
# as well as the angles theta and phi and their respective time derivatives
def Adams_Bashforth_3(h, T, theta0, thetadot0, phi0, phidot0):
    steps = int(T/h) # Number of time steps
    t = np.linspace(0, T, steps) # Time array
    k = sc.get_spring_constant() # Spring constant for normal force calculation
    release = False # Flag to indicate if launch has occurred

    first_contact = False # Flag to indicate first contact occurrence
    first_contact_velocity = 0 # Velocity at first contact

    # ========== Initialise arrays ========= #
    theta = np.zeros(steps)
    thetadot = np.zeros(steps)
    thetaddot = np.zeros(steps)
    phi = np.zeros(steps)
    phidot = np.zeros(steps)
    phiddot = np.zeros(steps)
    delta = np.zeros(steps)
    deltadot = np.zeros(steps)
    unconstrained_dy = np.zeros(steps)
    tension = np.zeros(steps)
    tx = np.zeros(steps)
    ty = np.zeros(steps)
    friction_force = np.zeros(steps)
    launch_check = np.zeros(steps)
    alpha = np.zeros(steps)
    Fn = np.zeros(steps)
    Ff = np.zeros(steps)
    ax = np.zeros(steps) 
    ay = np.zeros(steps) 
    cx = np.zeros(steps) 
    cy = np.zeros(steps) 
    dx = np.zeros(steps)  
    dy = np.zeros(steps) 

    # ========== Set initial conditions ========= #
    theta[0] = theta0
    thetadot[0] = thetadot0
    phi[0] = phi0
    phidot[0] = phidot0
  
    Fn[0] = syst.Fn_0
    Ff[0] = syst.Ff_0

    # Calculate initial accelerations
    thetaddot[0], phiddot[0] = acc.get_accelerations(theta[0], thetadot[0], phi[0], phidot[0], Fn[0], Ff[0]) 

    # Initialise a variable to store the time of launch
    time_of_launch = None

    # Simulation loop
    for i in range(steps - 1):

        # Update positions
        cx[i] = syst.bx + syst.bc * np.cos(theta[i])
        cy[i] = syst.by + syst.bc * np.sin(theta[i])

        tension[i] = fng.get_tension(theta[i], thetaddot[i], phi[i]) # Calculate sling tension
        alpha[i] =  theta[i] + alpha_rel # Absolute angle of finger

        tx[i], ty[i], friction_force[i] = fng.get_finger_forces(tension[i], theta[i], phi[i], alpha[i])
        dx[i] = cx[i] + syst.cd * np.cos(phi[i])
        unconstrained_dy[i] = cy[i] + syst.cd * np.sin(phi[i])

        ax[i] = syst.bx - syst.ab * np.cos(theta[i])
        ay[i] = syst.by - syst.ab * np.sin(theta[i])

        dy[i] = unconstrained_dy[i] + delta[i]

        # Detect contact and calculate delta and deltadot for the current step
        delta[i], deltadot[i], first_contact, first_contact_velocity = dc.detect_contact(
            unconstrained_dy[i], syst, theta[i], thetadot[i], phi[i], phidot[i], first_contact, first_contact_velocity)

        # Update normal force dynamically
        Fn[i] = nf.normal_force(delta[i], deltadot[i], first_contact_velocity, k, syst)

        # Update frictional force dynamically
        Ff[i] = ff.friction_force(deltadot[i], Fn[i], syst)

        # Update accelerations using the current forces
        theta_ddot_new, phi_ddot_new = acc.get_accelerations(
            theta[i], thetadot[i], phi[i], phidot[i], Fn[i], Ff[i]
        )
        thetaddot[i] = theta_ddot_new
        phiddot[i] = phi_ddot_new

        # Update positions and velocities for the next step
        if i == 0:  # Use Euler Forward for the first step
            thetadot[i + 1] = thetadot[i] + h * thetaddot[i]
            phidot[i + 1] = phidot[i] + h * phiddot[i]

            theta[i + 1] = theta[i] + 0.5 * h * (thetadot[i + 1] + thetadot[i])
            phi[i + 1] = phi[i] + 0.5 * h * (phidot[i + 1] + phidot[i])

        elif i == 1:  # Use Adams-Bashforth 2-point scheme for step 2
            thetadot[i + 1] = thetadot[i] + (h / 2) * (3 * thetaddot[i] - thetaddot[i - 1])
            phidot[i + 1] = phidot[i] + (h / 2) * (3 * phiddot[i] - phiddot[i - 1])

            theta[i + 1] = theta[i] + (1 / 12) * h * (5 * thetadot[i + 1] + 8 * thetadot[i] - thetadot[i - 1])
            phi[i + 1] = phi[i] + (1 / 12) * h * (5 * phidot[i + 1] + 8 * phidot[i] - phidot[i - 1])

        else:  # Use Adams-Bashforth 3-point scheme for further steps
            thetadot[i + 1] = thetadot[i] + (h / 12) * (23 * thetaddot[i] - 16 * thetaddot[i - 1] + 5 * thetaddot[i - 2])
            phidot[i + 1] = phidot[i] + (h / 12) * (23 * phiddot[i] - 16 * phiddot[i - 1] + 5 * phiddot[i - 2])

            theta[i + 1] = theta[i] + (h / 24) * (9 * thetadot[i + 1] + 19 * thetadot[i] - 5 * thetadot[i - 1] + thetadot[i - 2])
            phi[i + 1] = phi[i] + (h / 24) * (9 * phidot[i + 1] + 19 * phidot[i] - 5 * phidot[i - 1] + phidot[i - 2])

        if math.tan(alpha_rel + theta[i] - phi[i]) > (1 / syst.Finger_friction_constant) and release == False:
            time_of_launch = t[i]  # Capture the launch time
            angle_of_launch = math.degrees(phi[i]) % 360  # Convert to degrees and constrain to 0-360
            print(f"Launch detected - Angle: {angle_of_launch:.2f}° at Time: {time_of_launch:.4f}s")
            release = True

    # Detect initial contact and calculate delta and deltadot during inital constrainend motion of the trebuchet
    
    return t, theta,thetadot,phi, ax, ay, cx, cy, dx, dy, Fn, Ff, launch_check, time_of_launch, tx, friction_force, unconstrained_dy



# ========== Run the Adams-Bashforth method ========= #
t, theta,thetadot, phi, ax, ay, cx, cy, dx, dy, Fn, Ff, launch_check, time_of_launch, tx, friction_force, unconstrained_dy = Adams_Bashforth_3(time_step, T, theta_0, theta_dot_0, phi_0, phi_dot_0)

# Display final launch results
if time_of_launch is not None:
    print(f"\nFinal Results - Time of launch: {time_of_launch:.4f} seconds") 
else:
    print("\nNo launch detected during simulation")

# ========== Plotting the results ========= #

if __name__ == "__main__":

    fig, axes = plt.subplots(2, 1, figsize=(12, 10), sharex=True)

    # --- Python Model Angular Positions ---
    axes[0].plot(t, theta, label='Theta (rad)', color='hotpink')
    axes[0].plot(t, phi, label='Phi (rad)', color='mediumseagreen')
    axes[0].set_title('Python Model Angular Positions Over Time')
    axes[0].set_ylabel('Angle (rad)')
    axes[0].set_ylim(-1, 12)  # Set y-axis limits to match MATLAB plot
    axes[0].legend()
    axes[0].grid()

    # --- DAP_BC Model Angular Positions ---
    axes[1].plot(res.matlab_df['time'], res.matlab_df['theta_matlab'], label='Theta (DAP_BC)')
    axes[1].plot(res.matlab_df['time'], res.matlab_df['phi_matlab'], label='Phi (DAP_BC)')
    axes[1].set_title('DAP_BC Model Angular Positions Over Time')
    axes[1].set_xlabel('Time (s)')
    axes[1].set_ylabel('Angle (rad)')
    axes[1].set_ylim(-1, 12)  # Set y-axis limits to match Python plot
    axes[1].legend()
    axes[1].grid()

    plt.tight_layout()
    plt.show()

    # --- Corrected Comparison Plot: Overlaid Angular Positions ---
    fig_comp, ax_comp = plt.subplots(figsize=(12, 6))  # Single set of axes

    # Plot Python results
    ax_comp.plot(t, theta, label='Theta (Python)', color='hotpink')
    ax_comp.plot(t, phi, label='Phi (Python)', color='mediumseagreen')

    # Plot MATLAB results
    ax_comp.plot(res.matlab_df['time'], res.matlab_df['theta_matlab'], label='Theta (DAP_BC)', linestyle='--', color='purple')
    ax_comp.plot(res.matlab_df['time'], res.matlab_df['phi_matlab'], label='Phi (DAP_BC)', linestyle='--', color='orange')

    # Customize the plot
    ax_comp.set_title('Direct Comparison: Angular Positions')
    ax_comp.set_xlabel('Time (s)')
    ax_comp.set_ylabel('Angle (rad)')
    ax_comp.legend()
    ax_comp.grid(True)

    plt.tight_layout()
    plt.show()


    # --- Plot Tx and Friction Force Over Time ---
    # Truncate the data for launch_check where it first becomes 0
    stop_index = np.argmax(launch_check == 0)  # Find the first index where launch_check == 0
    t_truncated = t[:stop_index]
    launch_check_truncated = launch_check[:stop_index]

    plt.figure(figsize=(10, 6))
    plt.plot(t_truncated, launch_check_truncated, label='Force in Sling Hoop (Tx)', color='blue')

    # Highlight the point where Tx equals Friction Force
    equal_indices = np.isclose(launch_check_truncated, 0, atol=1)  # Adjust tolerance as needed
    plt.scatter(t_truncated[equal_indices], launch_check_truncated[equal_indices], color='green', label='Launch Point', zorder=5)

    plt.title('Comparison of Sling Hoop Force (Tx) and Friction Force (Ff)')
    plt.xlabel('Time (s)')
    plt.ylabel('Force (N)')
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.show()

    #  ========== Error Analysis: DAP_BC vs Python ========= #
    
    # # Interpolate Python results to match MATLAB time points for comparison
    
    # # Create interpolation functions for Python results
    # theta_python_interp = interp1d(t, theta, kind='linear', bounds_error=False, fill_value='extrapolate')
    # phi_python_interp = interp1d(t, phi, kind='linear', bounds_error=False, fill_value='extrapolate')
    
    # # Interpolate Python results at MATLAB time points
    # theta_python_at_matlab_times = theta_python_interp(res.matlab_df['time'])
    # phi_python_at_matlab_times = phi_python_interp(res.matlab_df['time'])
    
    # # Calculate errors
    # theta_error = res.matlab_df['theta_matlab'] - theta_python_at_matlab_times
    # phi_error = res.matlab_df['phi_matlab'] - phi_python_at_matlab_times
    
    # # Plot the errors
    # fig_error, axes_error = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    
    # # Theta error
    # axes_error[0].plot(res.matlab_df['time'], theta_error, label='Theta Error (DAP_BC - Python)', color='red', linewidth=2)
    # axes_error[0].set_title('Angular Position Errors: DAP_BC vs Python Model')
    # axes_error[0].set_ylabel('Theta Error (rad)')
    # axes_error[0].legend()
    # axes_error[0].grid(True)
    # axes_error[0].axhline(y=0, color='black', linestyle='--', alpha=0.5)
    
    # # Phi error
    # axes_error[1].plot(res.matlab_df['time'], phi_error, label='Phi Error (DAP_BC - Python)', color='blue', linewidth=2)
    # axes_error[1].set_xlabel('Time (s)')
    # axes_error[1].set_ylabel('Phi Error (rad)')
    # axes_error[1].legend()
    # axes_error[1].grid(True)
    # axes_error[1].axhline(y=0, color='black', linestyle='--', alpha=0.5)
    
    # plt.tight_layout()
    # plt.show()
    
    # # ========== Error Statistics ========= #
    # print("\n" + "="*50)
    # print("ERROR ANALYSIS: DAP_BC vs Python")
    # print("="*50)
    # print(f"Theta Error Statistics:")
    # print(f"  Mean Error: {np.mean(theta_error):.6f} rad ({np.degrees(np.mean(theta_error)):.4f}°)")
    # print(f"  RMS Error:  {np.sqrt(np.mean(theta_error**2)):.6f} rad ({np.degrees(np.sqrt(np.mean(theta_error**2))):.4f}°)")
    # print(f"  Max Error:  {np.max(np.abs(theta_error)):.6f} rad ({np.degrees(np.max(np.abs(theta_error))):.4f}°)")
    # print(f"  Std Dev:    {np.std(theta_error):.6f} rad ({np.degrees(np.std(theta_error)):.4f}°)")
    
    # print(f"\nPhi Error Statistics:")
    # print(f"  Mean Error: {np.mean(phi_error):.6f} rad ({np.degrees(np.mean(phi_error)):.4f}°)")
    # print(f"  RMS Error:  {np.sqrt(np.mean(phi_error**2)):.6f} rad ({np.degrees(np.sqrt(np.mean(phi_error**2))):.4f}°)")
    # print(f"  Max Error:  {np.max(np.abs(phi_error)):.6f} rad ({np.degrees(np.max(np.abs(phi_error))):.4f}°)")
    # print(f"  Std Dev:    {np.std(phi_error):.6f} rad ({np.degrees(np.std(phi_error)):.4f}°)")
    
    # # ========== Relative Error Plot ========= #
    # fig_rel_error, axes_rel_error = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    
    # # Calculate relative errors (as percentages)
    # theta_rel_error = (theta_error / res.matlab_df['theta_matlab']) * 100
    # phi_rel_error = (phi_error / res.matlab_df['phi_matlab']) * 100
    
    # # Remove infinite and NaN values for plotting
    # theta_rel_error = np.where(np.isfinite(theta_rel_error), theta_rel_error, 0)
    # phi_rel_error = np.where(np.isfinite(phi_rel_error), phi_rel_error, 0)
    
    # # Theta relative error
    # axes_rel_error[0].plot(res.matlab_df['time'], theta_rel_error, label='Theta Relative Error (%)', color='red', linewidth=2)
    # axes_rel_error[0].set_title('Relative Errors: DAP_BC vs Python Model')
    # axes_rel_error[0].set_ylabel('Theta Rel. Error (%)')
    # axes_rel_error[0].legend()
    # axes_rel_error[0].grid(True)
    # axes_rel_error[0].axhline(y=0, color='black', linestyle='--', alpha=0.5)
    
    # # Phi relative error
    # axes_rel_error[1].plot(res.matlab_df['time'], phi_rel_error, label='Phi Relative Error (%)', color='blue', linewidth=2)
    # axes_rel_error[1].set_xlabel('Time (s)')
    # axes_rel_error[1].set_ylabel('Phi Rel. Error (%)')
    # axes_rel_error[1].legend()
    # axes_rel_error[1].grid(True)
    # axes_rel_error[1].axhline(y=0, color='black', linestyle='--', alpha=0.5)
    
    # plt.tight_layout()
    # plt.show()
