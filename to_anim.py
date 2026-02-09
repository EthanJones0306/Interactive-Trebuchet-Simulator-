import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation 
import math
import System as syst
import third_order_constrained as to 

# Third order constrained animation script
# to - stands for third order

plt.close("all")  # close any matplotlib figures currently open

time_step = 0.001  # simulation time step (s) — also used to set animation interval

# ========== Create figure for animation ========== #
fig, ax_anim = plt.subplots(figsize=(8, 8))
max_reach = syst.ac + syst.cd + 1  # Maximum axis extent: arm length + sling + buffer (in metres)
ax_anim.set_xlim(-max_reach, max_reach) 
ax_anim.set_ylim(-max_reach, max_reach)
ax_anim.set_aspect('equal')
ax_anim.grid(True)
ax_anim.set_title('Trebuchet Animation')
ax_anim.set_xlabel('Distance (m)')
ax_anim.set_ylabel('Distance (m)')

# ========== Initialize lines for animation ========= #
beam_line, = ax_anim.plot([], [], 'o-', lw=3, color='teal', label='AC')
# sling is drawn thinner so it is visually distinct from the rigid beam
sling_line, = ax_anim.plot([], [], 'o-', lw=2, color='deeppink', label='CD')
# scatter points used for large, filled markers identifying bodies
counterweight_point = ax_anim.scatter([], [], s=250, color='slateblue', zorder=5, label='Counterweight A')
pivot_point = ax_anim.scatter([], [], s=120, color='black', label='Pivot B')
projectile_point = ax_anim.scatter([], [], s=120, color='crimson', label='Projectile D')
ax_anim.legend(loc='upper right')

time_text = ax_anim.text(0.05, 0.95, '', transform=ax_anim.transAxes) # Display elapsed time

# Trebuchet legs

leg1_line, = ax_anim.plot([syst.bx, syst.leg1x], [syst.by, syst.leg1y], 's-', lw=2, color='gray', label='Leg 1')
leg2_line, = ax_anim.plot([syst.bx, syst.leg2x], [syst.by, syst.leg2y], 's-', lw=2, color='gray', label='Leg 2')
leg3_line, = ax_anim.plot([syst.bx, syst.leg3x], [syst.by, syst.leg3y], 's-', lw=2, color='gray', label='Leg 3')

ax_anim.axhline(syst.ground_level, color='saddlebrown', lw=3, linestyle='--', label='Ground')

current_frame = [0]  #  container to allow modification inside event handlers
# ========== Animation function ========= #
def animate(i):
    current_frame[0] = i  # Keep track of the current frame
    
    # The beam is drawn as a polyline passing through A -> B -> C.
    # A (counterweight) and C (sling pivot) are time-varying; B is the fixed
    # mechanical pivot. Using the sequence [A, B, C] makes the beam visually
    # appear as a single rigid object with the pivot in the middle.
    beam_x = [to.ax[i], syst.bx, to.cx[i]]
    beam_y = [to.ay[i], syst.by, to.cy[i]]
    beam_line.set_data(beam_x, beam_y)
    
    # The sling is modelled as the straight line between C (sling pivot) and
    # D (projectile)
    sling_x = [to.cx[i], to.dx[i]]
    sling_y = [to.cy[i], to.dy[i]]
    sling_line.set_data(sling_x, sling_y)

    # Update scatter positions for the moving bodies
    counterweight_point.set_offsets([[to.ax[i], to.ay[i]]])
    # Use syst.bx and syst.by to draw the pivot point
    pivot_point.set_offsets([[syst.bx, syst.by]])
    projectile_point.set_offsets([[to.dx[i], to.dy[i]]])
    
    time_text.set_text(f'Time: {to.t[i]:.2f}s')
    
    return beam_line, sling_line, time_text, counterweight_point, pivot_point, projectile_point

# ========== Create the animation ========= #
ani = FuncAnimation(
    fig,
    animate,
    frames=len(to.t),
    interval=time_step * 1000,  # Convert seconds -> milliseconds for the animation interval
    blit=False)  # blitting gives a performance boost but can complicate redrawing - false is the simplest

paused = False

# This function allows keyboard interaction to pause/play and forward/rewind frames
def on_press(event):
    global paused
    # Spacebar toggles pause/play
    if event.key == ' ':
        if paused:
            ani.event_source.start()
            paused = False
        else:
            ani.event_source.stop()
            paused = True
    # right arrow is implemented here to step backward one frame and
    # left arrow to step forward
    elif event.key == 'right':
        ani.event_source.stop()
        paused = True
        # Step back one frame when possible
        if current_frame[0] > 0:
            current_frame[0] -= 1
            animate(current_frame[0])
            fig.canvas.draw_idle()
    elif event.key == 'left':
        ani.event_source.stop()
        paused = True
        # Step forward one frame when possible
        if current_frame[0] < len(to.t) - 1:
            current_frame[0] += 1
            animate(current_frame[0])
            fig.canvas.draw_idle()

fig.canvas.mpl_connect('key_press_event', on_press) # Connect the key press event to the on_press function

plt.show()