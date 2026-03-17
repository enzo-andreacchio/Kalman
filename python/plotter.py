import pandas as pd
import matplotlib.pyplot as plt
import sys
import os

def main():
    log_name = sys.argv[1]
    if not log_name.endswith('.csv'):
        filename = f"{log_name}.csv"
    else:
        filename = log_name

    filepath = os.path.join("..", "logs", filename)

    if not os.path.exists(filepath):
        print(f"Error: File not found at {filepath}")
        sys.exit(1)

    tmin, tmax = 0.4, 0.7

    df = pd.read_csv(filepath, skipinitialspace=True)
    df.columns = [c.strip().strip(',') for c in df.columns]
    df['error_x'] = df['position_estimate__0'] - df['position__0']
    df['error_y'] = df['position_estimate__1'] - df['position__1']
    df['error_z'] = df['position_estimate__2'] - df['position__2']

    plt.style.use('seaborn-v0_8-whitegrid') # Nice clean style
    fig, ax = plt.subplots(figsize=(10, 6))

    ax.plot(df['time'], df['error_x'], label='Error X', color='#E63946', linewidth=1.5)
    ax.plot(df['time'], df['error_y'], label='Error Y', color='#457B9D', linewidth=1.5)
    ax.plot(df['time'], df['error_z'], label='Error Z', color='#1D3557', linewidth=1.5)

    ax.set_title(f"Contact Position Estimation Error\nSource: {filename}", fontsize=14, fontweight='bold')
    ax.set_xlabel("Time [s]", fontsize=12)
    ax.set_ylabel("Position Error [m]", fontsize=12)
    
    ax.axhline(0, color='black', linestyle='--', alpha=0.3)

    ax.legend(frameon=True, loc='upper right')
    ax.set_xlim(tmin, tmax)

    plt.tight_layout()
    
    plt.show()

if __name__ == "__main__":
    main()