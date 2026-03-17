import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import sys

# Check for record flag in terminal: python anim_plot.py record=True
record = any(arg.lower() == "record=true" for arg in sys.argv)

# Load the data and strip whitespace
df = pd.read_csv('../logs/contact_estimation__2026-03-08__15-56-12.csv', skipinitialspace=True)

df = df[(df['time'] >= 20.0) & (df['time'] <= 40.0)].reset_index(drop=True)
df['time'] = df['time'] - df['time'].min()

# Setup the figure
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
plt.subplots_adjust(hspace=0.3)

ax1.tick_params(labelbottom=True) 
ax1.set_xlabel("Time [s]")
ax2.set_xlabel("Time [s]")

force_cols = ['sensed_force__0', 'sensed_force__1', 'sensed_force__2']
moment_cols = ['sensed_moment__0', 'sensed_moment__1', 'sensed_moment__2']

line_force_0, = ax1.plot([], [], label='Force X', color='r')
line_force_1, = ax1.plot([], [], label='Force Y', color='g')
line_force_2, = ax1.plot([], [], label='Force Z', color='b')
line_desired_fz, = ax1.plot([], [], label='Desired Fz (-10N)', color='b', linestyle='--', alpha=0.7)

line_moment_0, = ax2.plot([], [], label='Moment X', color='r', linestyle='--')
line_moment_1, = ax2.plot([], [], label='Moment Y', color='g', linestyle='--')
line_moment_2, = ax2.plot([], [], label='Moment Z', color='b', linestyle='--')

def init():
    ax1.set_xlim(df['time'].min(), df['time'].max())
    ax2.set_xlim(df['time'].min(), df['time'].max())
    
    f_min, f_max = df[force_cols].min().min(), df[force_cols].max().max()
    m_min, m_max = df[moment_cols].min().min(), df[moment_cols].max().max()
    
    ax1.set_ylim(min(f_min, -11), max(f_max, 1))
    ax2.set_ylim(m_min - 1, m_max + 1)
    
    ax1.set_title("Sensed Forces")
    ax2.set_title("Sensed Moments")
    ax1.legend(loc='upper right')
    ax2.legend(loc='upper right')
    
    line_desired_fz.set_data([df['time'].min(), df['time'].max()], [-10, -10])
    
    return line_force_0, line_force_1, line_force_2, line_desired_fz, line_moment_0, line_moment_1, line_moment_2

def update(frame):
    current_data = df.iloc[:frame]
    
    line_force_0.set_data(current_data['time'], current_data['sensed_force__0'])
    line_force_1.set_data(current_data['time'], current_data['sensed_force__1'])
    line_force_2.set_data(current_data['time'], current_data['sensed_force__2'])
    
    line_moment_0.set_data(current_data['time'], current_data['sensed_moment__0'])
    line_moment_1.set_data(current_data['time'], current_data['sensed_moment__1'])
    line_moment_2.set_data(current_data['time'], current_data['sensed_moment__2'])
    
    return line_force_0, line_force_1, line_force_2, line_desired_fz, line_moment_0, line_moment_1, line_moment_2

dt = df['time'].iloc[1] - df['time'].iloc[0]
real_time_interval = dt * 1000

ani = FuncAnimation(
    fig, 
    update, 
    frames=len(df), 
    init_func=init, 
    blit=True, 
    interval=real_time_interval,
    repeat=False
)

if record:
    dt = df['time'].iloc[1] - df['time'].iloc[0]
    data_fps = int(1.0 / dt)
    print(f"Recording at {data_fps} FPS to match real-time...")
    ani.save('contact_animation.mp4', writer='ffmpeg', fps=data_fps, dpi=150)
    print("Recording finished.")
else:
    plt.show()