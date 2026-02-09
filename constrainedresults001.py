import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# --- 1. Define the filename and the NEW column names ---
matlab_results_file = "/Users/ethanjones/Documents/4th Year/Sem 2/MEC4128S/Modelling/Python_model/0.001constrained.csv" # Update this path as needed

column_names = [
    'time', 
    'theta_matlab', 'phi_matlab',
    'ax', 'ay', 
    'cx', 'cy',
    'dx', 'dy'
]

# --- 2. Import the CSV data using Pandas ---
try:
    # Read the CSV file with the updated column names
    matlab_df = pd.read_csv(matlab_results_file, header=None, names=column_names)
    

except FileNotFoundError:
    # print(f"Error: The file '{matlab_results_file}' was not found.")
    matlab_df = None

# --- 3. Plotting the imported data ---
if matlab_df is not None:
    # --- First plot: Angular positions ---
    plt.figure(figsize=(12, 6)) # Create the first figure window
    plt.plot(matlab_df['time'], matlab_df['theta_matlab'], label='Theta (Arm Angle)')
    plt.plot(matlab_df['time'], matlab_df['phi_matlab'], label='Phi (Sling Angle)', linestyle='--')
    plt.title('Angular Positions Over Time (from DAP_BC)')
    plt.xlabel('Time (s)')
    plt.ylabel('Angle (degrees)')
    plt.legend()
    plt.grid(True)

    # --- Second plot: Cartesian Positions ---
    plt.figure(figsize=(12, 6)) # Create the second, separate figure window
    plt.plot(matlab_df['time'], matlab_df['cx'], label='Arm Tip X (cx)')
    plt.plot(matlab_df['time'], matlab_df['cy'], label='Arm Tip Y (cy)')
    plt.plot(matlab_df['time'], matlab_df['dx'], label='Projectile X (dx)', linestyle=':')
    plt.plot(matlab_df['time'], matlab_df['dy'], label='Projectile Y (dy)', linestyle=':')
    plt.title('Positions Over Time')
    plt.xlabel('Time (s)')
    plt.ylabel('Position (m)')
    plt.ylim(-5, 7)
    plt.legend()
    plt.grid(True)

    # plt.show() # This command will display all created figures

