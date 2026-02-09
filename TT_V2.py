import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.backends.backend_tkagg as tkagg
import tkinter as tk # Import tkinter for GUI
from tkinter import ttk # Import ttk for themed widgets
import math
import System as syst
import constrained_accelerations as acc
import spring_constant as sc
import detect_contact as dc
import normal_force as nf
import friction_force as ff
import Finger as fng

# Close any existing plots
plt.close("all")

"""TT_V2.py -- this stands for trebuchet tool version 2

GUI-driven trebuchet simulator (Tkinter + Matplotlib).

This file provides `TrebuchetSimulator`, an interface to run the
constrained trebuchet simulation, inspect results, and play an animated
visualisation. It used the structure from the previous scripts
(to_anim and third_order_constrained) but adds
controls (spinboxes) to change physical parameters at runtime.

Key design notes:
- The simulator updates a shared `System` module with masses/lengths so the
    underlying acceleration/dynamics code (in `constrained_accelerations`) reads
    the same values as the standalone scripts.
- The constrained integrator uses a multi-step Adams–Bashforth scheme. The
    arrays returned from `adams_bashforth_3_constrained` are stored in
    `self.results` and used to animate and display plots.
"""

# Trebuchet simulation class
class TrebuchetSimulator:
    def __init__(self): # Constructor
        # Default parameters (changeable via GUI)
        self.alpha_rel = math.radians(19)
        self.time_step = 0.01
        self.T = 1.5
        self.m_cw = 80.0
        self.m_p = 0.46
        self.m_b = 30.9
        self.ab = 1.0
        self.bc = 2.5
        self.cd = 2.5
        self.spring_k = 10000 
        
        # Initialise results
        self.results = None
        self.time_of_launch = None
        self.angle_of_launch = None
        self.phi_dot_at_launch = None
        
        # Animation variables
        self.animation = None
        self.is_animating = False
        
        # Setup tkinter window and matplotlib integration
        self.setup_window()
        self.setup_matplotlib()
        self.setup_spinboxes()
        
        # Run initial simulation
        self.update_simulation()
    # Note: update_simulation calls adams_bashforth_3_constrained which
    # populates `self.results`. We intentionally run one simulation on
    # startup so the GUI shows an initial frame.
        
    def setup_window(self):
        """Setup the main tkinter window""" 
        self.root = tk.Tk()
        self.root.title("Trebuchet Simulator V2 - Simplified Interface")
        self.root.geometry("1200x700")
        
        # Create main frame
        self.main_frame = ttk.Frame(self.root)
        self.main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # Create control frame (left side) 
        self.control_frame = ttk.LabelFrame(self.main_frame, text="Parameters", padding="10")
        self.control_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        
        # Create plot frame (right side) 
        self.plot_frame = ttk.Frame(self.main_frame)
        self.plot_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        
    def setup_matplotlib(self):
        """Setup matplotlib figure in tkinter"""
        self.fig = plt.figure(figsize=(10, 8))
        
        # Create just one subplot for animation
        self.ax_anim = self.fig.add_subplot(111)
        self.ax_anim.set_aspect('equal')
        self.ax_anim.set_title('Trebuchet Animation')
        self.ax_anim.grid(True)
        
        # Embed matplotlib in tkinter
        self.canvas = FigureCanvasTkAgg(self.fig, self.plot_frame)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        plt.tight_layout()
    # Canvas is redrawn whenever simulation or animation state changes.
        
    def setup_spinboxes(self):
        """Setup parameter spinboxes with labels"""
        # Parameter definitions: (name, variable_name, min_val, max_val, increment, current_value, unit)
        self.params = [
            ("Finger Angle", "alpha_rel", 0, 180, 1, math.degrees(self.alpha_rel), "°"),
            ("Counterweight", "m_cw", 10, 200, 1, self.m_cw, "kg"),
            ("Projectile Mass", "m_p", 0.1, 2.0, 0.01, self.m_p, "kg"),
            ("Beam Mass", "m_b", 10, 100, 1, self.m_b, "kg"),
            ("Short Arm", "ab", 0.5, 3.0, 0.1, self.ab, "m"),
            ("Long Arm", "bc", 1.0, 5.0, 0.1, self.bc, "m"),
            ("Sling Length", "cd", 1.0, 5.0, 0.1, self.cd, "m"),
            ("Spring K", "spring_k", 100, 10000, 100, self.spring_k, "N/m"),
            ("Time Step", "time_step", 0.001, 0.05, 0.001, self.time_step, "s"),
            ("Simulation Time", "T", 0.5, 3.0, 0.1, self.T, "s")
        ]
        
        self.spinboxes = {}
        # store trace ids so we can remove traces later if needed
        self._trace_ids = {}
        
        for i, (name, var_name, min_val, max_val, increment, current_val, unit) in enumerate(self.params):
            # Create frame for each parameter
            param_frame = ttk.Frame(self.control_frame)
            param_frame.pack(fill=tk.X, pady=2)
            
            # Label
            label = ttk.Label(param_frame, text=f"{name} ({unit}):", width=20, anchor='w')
            label.pack(side=tk.LEFT)
            
            # Create StringVar for the spinbox to track changes
            var = tk.StringVar(value=str(current_val))
            # Use trace_add('write', ...) (modern Tkinter API). Store the
            # callback id so the trace can be removed with trace_remove if needed.
            cbid = var.trace_add('write', lambda *args, v=var_name: self.on_parameter_change_trace(v))
            self._trace_ids[var_name] = cbid
            
            # Spinbox with command parameter for increment/decrement
            spinbox = ttk.Spinbox(
                param_frame,
                from_=min_val,
                to=max_val,
                increment=increment,
                textvariable=var,
                width=12,
                command=lambda v=var_name: self.on_parameter_change_direct(v)  # This handles increment/decrement buttons
            )
            spinbox.pack(side=tk.LEFT, padx=(5, 0))
            
            self.spinboxes[var_name] = spinbox
            # Also store the variable for easy access
            setattr(self, f"{var_name}_var", var)
        
        # Add control buttons
        button_frame = ttk.Frame(self.control_frame)
        button_frame.pack(fill=tk.X, pady=20)
        
        self.update_button = ttk.Button(button_frame, text="Update Simulation", command=self.update_simulation)
        self.update_button.pack(fill=tk.X, pady=2)
        
        self.animate_button = ttk.Button(button_frame, text="Start Animation", command=self.toggle_animation)
        self.animate_button.pack(fill=tk.X, pady=2)
        
        # Add auto-update checkbox
        self.auto_update_var = tk.BooleanVar(value=True)
        self.auto_update_cb = ttk.Checkbutton(
            button_frame, 
            text="Auto-update on change", 
            variable=self.auto_update_var
        )
        self.auto_update_cb.pack(pady=5)
        
        # Add status label for launch information
        status_frame = ttk.LabelFrame(self.control_frame, text="Launch Status", padding="5")
        status_frame.pack(fill=tk.X, pady=10)
        
        self.status_label = ttk.Label(status_frame, text="No simulation run yet", wraplength=250)
        self.status_label.pack()
        
    def on_parameter_change_trace(self, var_name):
        """Called when a StringVar changes (trace method)"""
        print(f"Trace detected change in {var_name}")
        self.on_parameter_change()
        
    def on_parameter_change_direct(self, var_name):
        """Called directly from spinbox command"""
        print(f"Direct change detected in {var_name}")
        self.on_parameter_change()
        
    def on_parameter_change(self):
        """Called when any parameter changes"""
        try:
            print("Parameter change detected!")  # Debug message
            # Update internal parameters from spinboxes
            self.alpha_rel = math.radians(float(self.spinboxes["alpha_rel"].get()))
            self.m_cw = float(self.spinboxes["m_cw"].get())
            self.m_p = float(self.spinboxes["m_p"].get())
            self.m_b = float(self.spinboxes["m_b"].get())
            self.ab = float(self.spinboxes["ab"].get())
            self.bc = float(self.spinboxes["bc"].get())
            self.cd = float(self.spinboxes["cd"].get())
            self.spring_k = float(self.spinboxes["spring_k"].get())
            self.time_step = float(self.spinboxes["time_step"].get())
            self.T = float(self.spinboxes["T"].get())
            
            print(f"Spring K updated to: {self.spring_k}")  # Debug message
            
            # Auto-update if enabled
            if self.auto_update_var.get():
                print("Auto-update enabled, running simulation...")  # Debug message
                self.update_simulation()
            else:
                print("Auto-update disabled")  # Debug message
                
        except ValueError as e:
            print(f"Invalid parameter value: {e}")
    
    def validate_parameters(self):
        """Validate parameter ranges"""
        params_valid = True
        
        # Check ranges
        for param_name, var_name, min_val, max_val, _, _, _ in self.params:
            try:
                value = float(self.spinboxes[var_name].get())
                if not (min_val <= value <= max_val):
                    print(f"Warning: {param_name} value {value} is outside range [{min_val}, {max_val}]")
                    params_valid = False
            except ValueError:
                print(f"Warning: Invalid value for {param_name}")
                params_valid = False
        
        return params_valid
        
        # Create main grid - now just 2 rows instead of 3
        gs = self.fig.add_gridspec(2, 3, height_ratios=[2, 1], width_ratios=[1, 1, 1])
        
        # Animation subplot (top left, spans 2 columns)
        self.ax_anim = self.fig.add_subplot(gs[0, :2])
        self.ax_anim.set_aspect('equal')
        self.ax_anim.set_title('Trebuchet Animation')
        self.ax_anim.grid(True)
        
        # Results text (top right)
        self.ax_results = self.fig.add_subplot(gs[0, 2])
        self.ax_results.axis('off')
        self.results_text = self.ax_results.text(0.1, 0.5, '', fontsize=12, verticalalignment='center')
        
        # Forces plot (bottom, spans all columns) - now gets more space
        self.ax_forces = self.fig.add_subplot(gs[1, :])
        self.ax_forces.set_title('Forces and Launch Condition')
        self.ax_forces.set_xlabel('Time (s)')
        self.ax_forces.set_ylabel('Force (N)')
        self.ax_forces.grid(True)
        
        plt.tight_layout()
        
    def update_system_parameters(self):
        # Update system parameters 
        syst.m_cw = self.m_cw
        syst.m_p = self.m_p
        syst.m_b = self.m_b
        syst.ab = self.ab
        syst.bc = self.bc
        syst.cd = self.cd
        
        # Recalculate derived parameters
        syst.ac = self.ab + self.bc
        syst.bg = syst.ac / 2 - self.ab
        syst.I_o = (2/5) * self.m_cw * 0.5**2 + self.m_cw * self.ab**2 + (1/12) * self.m_b * syst.ac**2 + self.m_b * syst.bg**2
    
    def adams_bashforth_3_constrained(self): # This is the same as in previous scripts 
        self.update_system_parameters()
        
        steps = int(self.T / self.time_step)
        t = np.linspace(0, self.T, steps)
        k = self.spring_k  # Use slider value instead of sc.get_spring_constant()

        first_contact = False
        first_contact_velocity = 0

        # Initialize arrays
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

        # Set initial conditions
        theta[0] = syst.theta_0
        thetadot[0] = syst.theta_dot_0
        phi[0] = syst.phi_0
        phidot[0] = syst.phi_dot_0
        Fn[0] = syst.Fn_0
        Ff[0] = syst.Ff_0

        thetaddot[0], phiddot[0] = acc.get_accelerations(theta[0], thetadot[0], phi[0], phidot[0], Fn[0], Ff[0])

        time_of_launch = None
        angle_of_launch = None
        release = False  # Add release flag for tan-based launch detection

        # Simulation loop
        for i in range(steps - 1):
            # Update positions
            cx[i] = syst.bx + syst.bc * np.cos(theta[i])
            cy[i] = syst.by + syst.bc * np.sin(theta[i])

            # Calculate finger forces
            tension[i] = fng.get_tension(theta[i], thetaddot[i], phi[i])
            alpha[i] = theta[i] + self.alpha_rel
            tx[i], ty[i], friction_force[i] = fng.get_finger_forces(tension[i], theta[i], phi[i], alpha[i])

            # New tan-based launch detection with safety checks
            tan_argument = self.alpha_rel + theta[i] - phi[i]
            # Check if the argument would cause domain errors for tan
            if abs(tan_argument % math.pi - math.pi/2) > 0.001 and release == False:  # Avoid tan domain errors
                try:
                    if math.tan(tan_argument) > (1 / syst.Finger_friction_constant):
                        time_of_launch = t[i]  # Capture the launch time
                        angle_of_launch = math.degrees(phi[i]) % 360  # Convert to degrees and constrain to 0-360
                        # Capture angular velocity of the sling (phi dot) at release
                        self.phi_dot_at_launch = phidot[i]
                        print(f"Phi dot at launch (rad/s): {self.phi_dot_at_launch:.6f}")
                        print(f"Launch detected - Angle: {angle_of_launch:.2f}° at Time: {time_of_launch:.4f}s")
                        release = True
                except (ValueError, ZeroDivisionError):
                    # Skip this check if there's a math domain error
                    pass

            launch_check[i] = tx[i] - friction_force[i]
            if launch_check[i] <= 0:
                launch_check[i] = 0

            # Position calculations
            dx[i] = cx[i] + syst.cd * np.cos(phi[i])
            unconstrained_dy[i] = cy[i] + syst.cd * np.sin(phi[i])
            ax[i] = syst.bx - syst.ab * np.cos(theta[i])
            ay[i] = syst.by - syst.ab * np.sin(theta[i])
            dy[i] = unconstrained_dy[i] + delta[i]

            # Contact detection and forces
            delta[i], deltadot[i], first_contact, first_contact_velocity = dc.detect_contact(
                unconstrained_dy[i], syst, theta[i], thetadot[i], phi[i], phidot[i], first_contact, first_contact_velocity)
            
            Fn[i] = nf.normal_force(delta[i], deltadot[i], first_contact_velocity, k, syst)
            Ff[i] = ff.friction_force(deltadot[i], Fn[i], syst)

            # Update accelerations
            theta_ddot_new, phi_ddot_new = acc.get_accelerations(
                theta[i], thetadot[i], phi[i], phidot[i], Fn[i], Ff[i])
            thetaddot[i] = theta_ddot_new
            phiddot[i] = phi_ddot_new

            # Adams-Bashforth integration
            if i == 0:
                thetadot[i + 1] = thetadot[i] + self.time_step * thetaddot[i]
                phidot[i + 1] = phidot[i] + self.time_step * phiddot[i]
                theta[i + 1] = theta[i] + 0.5 * self.time_step * (thetadot[i + 1] + thetadot[i])
                phi[i + 1] = phi[i] + 0.5 * self.time_step * (phidot[i + 1] + phidot[i])
            elif i == 1:
                thetadot[i + 1] = thetadot[i] + (self.time_step / 2) * (3 * thetaddot[i] - thetaddot[i - 1])
                phidot[i + 1] = phidot[i] + (self.time_step / 2) * (3 * phiddot[i] - phiddot[i - 1])
                theta[i + 1] = theta[i] + (self.time_step / 12) * (5 * thetadot[i + 1] + 8 * thetadot[i] - thetadot[i - 1])
                phi[i + 1] = phi[i] + (self.time_step / 12) * (5 * phidot[i + 1] + 8 * phidot[i] - phidot[i - 1])
            else:
                thetadot[i + 1] = thetadot[i] + (self.time_step / 12) * (23 * thetaddot[i] - 16 * thetaddot[i - 1] + 5 * thetaddot[i - 2])
                phidot[i + 1] = phidot[i] + (self.time_step / 12) * (23 * phiddot[i] - 16 * phiddot[i - 1] + 5 * phiddot[i - 2])
                theta[i + 1] = theta[i] + (self.time_step / 24) * (9 * thetadot[i + 1] + 19 * thetadot[i] - 5 * thetadot[i - 1] + thetadot[i - 2])
                phi[i + 1] = phi[i] + (self.time_step / 24) * (9 * phidot[i + 1] + 19 * phidot[i] - 5 * phidot[i - 1] + phidot[i - 2])

        self.time_of_launch = time_of_launch
        self.angle_of_launch = angle_of_launch
        # Ensure phi_dot_at_launch is available in results (may be None)
        phi_dot_at_launch = self.phi_dot_at_launch
        
        return {
            't': t, 'theta': theta, 'thetadot': thetadot, 'phi': phi,
            'ax': ax, 'ay': ay, 'cx': cx, 'cy': cy, 'dx': dx, 'dy': dy,
            'Fn': Fn, 'Ff': Ff, 'launch_check': launch_check,
            'tx': tx, 'friction_force': friction_force
            , 'phi_dot_at_launch': phi_dot_at_launch
        }

    def animate_frame(self, frame):
        """Animation function for FuncAnimation"""
        if frame >= len(self.results['t']):
            return
            
        self.ax_anim.clear()
        self.ax_anim.set_aspect('equal')
        self.ax_anim.set_title(f'Trebuchet Animation - Time: {self.results["t"][frame]:.3f}s')
        self.ax_anim.grid(True)
        
        # Get positions for current frame
        ax_pos = (self.results['ax'][frame], self.results['ay'][frame])
        bx_pos = (syst.bx, syst.by)
        cx_pos = (self.results['cx'][frame], self.results['cy'][frame])
        dx_pos = (self.results['dx'][frame], self.results['dy'][frame])
        
        # Draw ground
        ground_y = syst.ground_level
        self.ax_anim.axhline(y=ground_y, color='saddlebrown', linewidth=3, label='Ground')
        
        # Draw frame (legs)
        self.ax_anim.plot([bx_pos[0], -1.5], [bx_pos[1], ground_y], 's-', linewidth=2, color='gray')
        self.ax_anim.plot([bx_pos[0], 1.5], [bx_pos[1], ground_y], 's-', linewidth=2, color='gray')
        
        # Draw beam (AC) - using teal like to_anim
        self.ax_anim.plot([ax_pos[0], cx_pos[0]], [ax_pos[1], cx_pos[1]], 'o-', linewidth=3, color='teal', label='Beam AC')
        
        # Draw sling (CD) - using deeppink like to_anim  
        self.ax_anim.plot([cx_pos[0], dx_pos[0]], [cx_pos[1], dx_pos[1]], 'o-', linewidth=2, color='deeppink', label='Sling CD')
        
        # Draw points with to_anim colors
        self.ax_anim.plot(ax_pos[0], ax_pos[1], 'o', markersize=15, color='slateblue', label='Counterweight A')
        self.ax_anim.plot(bx_pos[0], bx_pos[1], 's', markersize=10, color='black', label='Pivot B')
        self.ax_anim.plot(dx_pos[0], dx_pos[1], 'o', markersize=8, color='crimson', label='Projectile D')
        
        # Draw trajectory trail (last 50 points) - using crimson to match projectile
        if frame > 50:
            trail_start = frame - 50
        else:
            trail_start = 0
        self.ax_anim.plot(self.results['dx'][trail_start:frame], 
                         self.results['dy'][trail_start:frame], 
                         '--', alpha=0.5, linewidth=1, color='crimson')
        
        # Check if launch occurs at this frame
        launch_detected = False
        if self.time_of_launch is not None:
            # Find the frame closest to launch time
            launch_frame = np.argmin(np.abs(self.results['t'] - self.time_of_launch))
            
            # Show launch effects for several frames around launch
            launch_window = 5  # Show effect for 5 frames before and after
            if abs(frame - launch_frame) <= launch_window:
                launch_detected = True
                
                # Calculate effect intensity (strongest at launch frame)
                intensity = 1.0 - abs(frame - launch_frame) / launch_window
                
                # Launch burst effect - radiating lines from projectile
                burst_length = 0.3 * intensity
                angles = np.linspace(0, 2*np.pi, 8)
                for angle in angles:
                    end_x = dx_pos[0] + burst_length * np.cos(angle)
                    end_y = dx_pos[1] + burst_length * np.sin(angle)
                    self.ax_anim.plot([dx_pos[0], end_x], [dx_pos[1], end_y], 
                                    'yellow', linewidth=2*intensity, alpha=0.8*intensity)
                
                # Launch ring effect
                circle = plt.Circle(dx_pos, burst_length, fill=False, 
                                  color='orange', linewidth=3*intensity, alpha=0.6*intensity)
                self.ax_anim.add_patch(circle)
                
                # Enlarged projectile at launch
                projectile_size = 8 + 6*intensity
                self.ax_anim.plot(dx_pos[0], dx_pos[1], 'o', markersize=projectile_size, 
                                color='yellow', alpha=0.8*intensity, zorder=10)
                
                # Launch text indicator
                if frame == launch_frame:
                    self.ax_anim.text(dx_pos[0], dx_pos[1] + 0.5, '🚀 LAUNCH! 🚀', 
                                    fontsize=14, fontweight='bold', color='red',
                                    ha='center', va='bottom')
                
        # Update title to show launch status
        if launch_detected:
            title_color = 'red'
            title = f'🔥 TREBUCHET LAUNCH - Time: {self.results["t"][frame]:.3f}s 🔥'
        else:
            title_color = 'black'
            title = f'Trebuchet Animation - Time: {self.results["t"][frame]:.3f}s'
        
        self.ax_anim.set_title(title, color=title_color, fontweight='bold' if launch_detected else 'normal')
        
        # Set limits
        max_reach = syst.ac + syst.cd + 1
        self.ax_anim.set_xlim(-max_reach, max_reach)
        self.ax_anim.set_ylim(-1, max_reach)
        self.ax_anim.legend()
        
    def toggle_animation(self, event=None):
        """Start/stop animation"""
        if not self.is_animating:
            if self.results is None:
                print("Run simulation first!")
                return
                
            # Start animation
            self.is_animating = True
            self.animate_button.config(text='Stop Animation')
            
            # Create animation but sample frames if the simulation produced many timesteps.
            # This decouples animation frame count from simulation timestep so small dt doesn't slow playback.
            t_arr = self.results.get('t')
            n_steps = len(t_arr)
            # cap the number of frames to render for responsiveness
            max_frames = 400
            if n_steps > max_frames:
                # pick approximately evenly spaced indices across the simulation
                import numpy as _np
                frames_idx = _np.linspace(0, n_steps - 1, num=max_frames, dtype=int).tolist()
            else:
                frames_idx = list(range(n_steps))

            # Create FuncAnimation using those sampled indices. animate_frame expects an index into results.
            self.animation = animation.FuncAnimation(
                self.fig, self.animate_frame,
                frames=frames_idx,
                interval=30,  # ms between frames (visual speed) - reduce for faster playback
                repeat=True,
                blit=False,
            )
            # Start the animation
            self.canvas.draw()
        else:
            # Stop animation
            self.is_animating = False
            self.animate_button.config(text='Start Animation')
            if self.animation:
                self.animation.event_source.stop()
                
        # Force canvas update
        self.canvas.draw()

    def update_simulation(self, event=None):
        """Run simulation and update animation"""
        print("Running simulation...")
        
        # Stop any running animation
        if self.is_animating:
            self.toggle_animation(None)
        
        # Run simulation
        self.results = self.adams_bashforth_3_constrained()
        
        # Update animation plot only
        self.update_animation_plot()
        
        # Update status label
        self.update_status_label()
        
        # Refresh the figure
        self.canvas.draw()
        print("Simulation complete!")
        
    def update_animation_plot(self):
        """Update the animation subplot with current frame"""
        self.ax_anim.clear()
        self.ax_anim.set_aspect('equal')
        self.ax_anim.set_title('Trebuchet Animation')
        self.ax_anim.grid(True)
        
        # Draw a representative frame (middle of simulation)
        frame_idx = len(self.results['t']) // 3
        
        # Get positions
        ax_pos = (self.results['ax'][frame_idx], self.results['ay'][frame_idx])
        bx_pos = (syst.bx, syst.by)
        cx_pos = (self.results['cx'][frame_idx], self.results['cy'][frame_idx])
        dx_pos = (self.results['dx'][frame_idx], self.results['dy'][frame_idx])
        
        # Draw ground
        ground_y = syst.ground_level
        self.ax_anim.axhline(y=ground_y, color='brown', linewidth=3, label='Ground')
        
        # Draw frame
        self.ax_anim.plot([bx_pos[0], -1.5], [bx_pos[1], ground_y], 'k-', linewidth=2)
        self.ax_anim.plot([bx_pos[0], 1.5], [bx_pos[1], ground_y], 'k-', linewidth=2)
        
        # Draw beam
        self.ax_anim.plot([ax_pos[0], cx_pos[0]], [ax_pos[1], cx_pos[1]], 'k-', linewidth=4, label='Beam')
        
        # Draw sling
        self.ax_anim.plot([cx_pos[0], dx_pos[0]], [cx_pos[1], dx_pos[1]], 'brown', linewidth=2, label='Sling')
        
        # Draw points
        self.ax_anim.plot(ax_pos[0], ax_pos[1], 'bo', markersize=10, label='Counterweight')
        self.ax_anim.plot(bx_pos[0], bx_pos[1], 'ko', markersize=8, label='Pivot')
        self.ax_anim.plot(dx_pos[0], dx_pos[1], 'ro', markersize=6, label='Projectile')
        
        # Set limits
        max_reach = syst.ac + syst.cd + 1
        self.ax_anim.set_xlim(-max_reach, max_reach)
        self.ax_anim.set_ylim(-1, max_reach)
        self.ax_anim.legend()
        
    def update_status_label(self):
        """Update the status label with launch information"""
        if self.time_of_launch is not None:
            status_text = f"Launch Detected!\n"
            status_text += f"Time: {self.time_of_launch:.4f} s\n"
            status_text += f"Angle: {self.angle_of_launch:.2f}°\n\n"
            # Include phi_dot at launch if available
            if getattr(self, 'phi_dot_at_launch', None) is not None:
                status_text += f"Sling angular velocity (phi_dot): {self.phi_dot_at_launch:.4f} rad/s\n\n"
            status_text += f"Parameters:\n"
            status_text += f"• Finger Angle: {math.degrees(self.alpha_rel):.1f}°\n"
            status_text += f"• Counterweight: {self.m_cw:.1f} kg\n"
            status_text += f"• Projectile: {self.m_p:.2f} kg"
        else:
            status_text = "No launch detected\n(Using tan-based method)"
        
        self.status_label.config(text=status_text)
        
    def run(self):
        """Start the tkinter main loop"""
        self.root.mainloop()

# Create and run the simulator
if __name__ == "__main__":
    simulator = TrebuchetSimulator()
    simulator.run()