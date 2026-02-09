JNSETH005 — Final Code Files
=================================

Purpose
-------
This folder contains the final Python code and result CSVs used for the trebuchet modelling, simulation and comparison work in the project. The main components are:

- a small dynamics / system model (`System.py`)
- the constrained integrator and helper modules (`third_order_constrained.py`, `constrained_accelerations.py`, `constrainedresults001.py`, ...)
- an interactive Tk GUI and animator (`TT_V2.py`, `to_anim.py`)
- helper modules (finger contact, forces, spring constant)
- CSV result files produced by previous runs

Note on the DAP_BC model
------------------------
This repository also contains the DAP_BC (MATLAB) representation of the trebuchet used as the benchmark. The benchmark model and exported CSVs are documented in the in-file comments (see the `constrainedresults*.py` helpers and any included MATLAB files). 
For deeper details on how the DAP_BC model is assembled and the meaning of model inputs/outputs, consult the DAP_BC user manual (the manual explains the modelling conventions and file formats used by the package).

Requirements
------------
- Python 3.8+ (tested with Python 3.11)
- Packages used by the code: numpy, matplotlib, scipy, pandas (pandas is only required for the DAP_BC comparison helpers), tkinter (standard with CPython on macOS)


Files and brief description
---------------------------

`System.py`
    Central constants and geometry for the trebuchet (lengths, masses,
    initial angles, contact constants, gravity, derived parameters). Other
    modules import this module and expect attributes such as `m_cw`, `cd`,
    `bx`, `by`, `theta_0`, `phi_0` etc.

`Finger.py`
    Helper functions to compute sling tension and the contact (finger) forces
    used in the constrained phase. Exposes `get_tension(...)` and
    `get_finger_forces(...)` which are called by the integrator.

`constrained_accelerations.py`
    Computes accelerations for the constrained system. Function:
    `get_accelerations(theta, thetadot, phi, phidot, Fn, Ff)` returns
    (theta_ddot, phi_ddot).

`third_order_constrained.py`
    Standalone script that runs the 3‑point Adams–Bashforth constrained
    integrator, plots results, and compares to MATLAB/DAP_BC results
    (the comparison data is imported from one of the `constrainedresults*.py`
    helper modules). Run directly to produce comparison plots.

`constrainedresults001.py`, `constrainedresults01.py`
    Small helper scripts/modules that load CSV/Mat files exported from the
    MATLAB/DAP_BC benchmark. The main simulation script imports one of
    these to overlay the benchmark curves.
    The file path at the beginning of the script needs to be adjusted

`to_anim.py`
    Simple matplotlib animation script that uses the results produced by
    `third_order_constrained.py` to animate the trebuchet trajectory. Run
    after running the integrator (it imports the arrays from the
    integrator script) and a matplotlib window will open. Keyboard controls
    (space to pause/play, left/right to step) are implemented.
    to stands for third order

`TT_V2.py`
    A Tkinter + Matplotlib GUI wrapper around the constrained integrator.
    It exposes spinboxes for the principal parameters (finger angle,
    counterweight, masses, arm lengths, spring constant, time step, total
    simulation time). Press "Update Simulation" to run the integrator with
    the current parameters, and "Start Animation" to animate results.
    TT stands for trebuchet tool

`spring_constant.py`
    Small helper that returns the (default) spring constant used for the
    soft contact model. `TT_V2.py` can override this by using the GUI
    Spring K spinbox.

CSV result files
----------------
The CSV files included in this folder are the constrained‑phase (pre‑release) exports from the DAP_BC (MATLAB) benchmark. These files contain the time‑series measured during the constrained portion of the launch (before projectile release). They follow the filename pattern `*constrained.csv` (for example, `0.001constrained.csv`, `0.01constrained.csv`).

If you need full-run (post‑release) CSVs or other benchmark exports, they are not included here — ask and I can add or point to them.
They contain time-series used to compare the Python model to the DAP_BC results. 

Quick usage
-----------

1) Run the standalone integrator (quick check / plots):

    python3 third_order_constrained.py

   - This will run the 3‑point Adams–Bashforth integrator using the
     constants in `System.py` and pop up matplotlib figures showing the
     Python results and (if available) the DAP_BC comparison curves.

2) Animate the last results with matplotlib (separate window):

    python3 to_anim.py

   - `to_anim.py` imports the arrays produced by the integrator. If you
     want to animate a different run, ensure the integrator has been run
     and that the module variables are present or adapt `to_anim.py` to
     load a CSV first.

3) Interactive GUI: change parameters and simulate

    python3 TT_V2.py

   - The GUI will start with defaults and run one simulation. Use the
     spinboxes to change values. If "Auto-update on change" is enabled
     the simulation will re-run whenever a parameter changes; otherwise
     press "Update Simulation".

Notes & tips
------------
- If you modify physical constants in `System.py`, re-run the scripts to
  pick up the changes.
- If a script imports MATLAB CSVs (`constrainedresults*.py`) and fails,
  check the path inside the helper module — it expects the CSVs to be
  in the same folder.

Troubleshooting
---------------
- Missing packages: ensure the required packages listed above are available in the environment.
- If `to_anim.py` or `third_order_constrained.py` raise errors about
  missing arrays (e.g. `to.t`), it means the integrator hasn't been run
  in the current interpreter session. Run the integrator first or
  modify `to_anim.py` to load a CSV instead.
Contact
-------
If you want me to extend this README with exact function signatures,
example plots, or a small runner script that produces a canonical
comparison figure and writes a PDF, say which output you prefer and I
can add it.

-- End of README
