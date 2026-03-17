import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import sys

record = any(arg.lower() == "record=true" for arg in sys.argv)

df = pd.read_csv('../logs/contact_estimation__2026-03-08__17-19-05.csv', skipinitialspace=True)

df = df[(df['time'] >= 20.0) & (df['time'] <= 85.0)].reset_index(drop=True)
df['time'] = df['time'] - df['time'].min()
    
fig, ax1 = plt.subplots(figsize=(12, 7))

ax1.set_xlabel("Time [s]")
ax1.set_ylabel("Contact position [m]")
ax1.set_title("Contact Position Comparison: Estimate vs Ground Truth")

est_cols = ['position_estimate__0', 'position_estimate__1', 'position_estimate__2']
gt_cols = ['position__0', 'position__1', 'position__2']

line_x_est, = ax1.plot([], [], label='X Estimate', color='r', linewidth=2)
line_y_est, = ax1.plot([], [], label='Y Estimate', color='g', linewidth=2)
line_z_est, = ax1.plot([], [], label='Z Estimate', color='b', linewidth=2)

line_x_gt,  = ax1.plot([], [], label='X Ground Truth', color='darkred', linestyle='--', alpha=0.6)
line_y_gt,  = ax1.plot([], [], label='Y Ground Truth', color='darkgreen', linestyle='--', alpha=0.6)
line_z_gt,  = ax1.plot([], [], label='Z Ground Truth', color='darkblue', linestyle='--', alpha=0.6)

def init():
    ax1.set_xlim(df['time'].min(), df['time'].max())
    
    all_pos_data = df[est_cols + gt_cols]
    y_min = all_pos_data.min().min()
    y_max = all_pos_data.max().max()
    ax1.set_ylim(y_min - 0.05, y_max + 0.05)

    ax1.legend(loc='upper right', ncol=2, fontsize='small')
    
    return line_x_est, line_x_gt, line_y_est, line_y_gt, line_z_est, line_z_gt

def update(frame):
    current_data = df.iloc[:frame]
    
    # Update X
    line_x_est.set_data(current_data['time'], current_data['position_estimate__0'])
    line_x_gt.set_data(current_data['time'], current_data['position__0'])
    
    # Update Y
    line_y_est.set_data(current_data['time'], current_data['position_estimate__1'])
    line_y_gt.set_data(current_data['time'], current_data['position__1'])
    
    # Update Z
    line_z_est.set_data(current_data['time'], current_data['position_estimate__2'])
    line_z_gt.set_data(current_data['time'], current_data['position__2'])
    
    return line_x_est, line_x_gt, line_y_est, line_y_gt, line_z_est, line_z_gt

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
    data_fps = int(1.0 / dt)
    print(f"Recording at {data_fps} FPS...")
    ani.save('position_tracking_comparison.mp4', writer='ffmpeg', fps=data_fps, dpi=150)
    print("Recording finished.")
else:
    plt.show()