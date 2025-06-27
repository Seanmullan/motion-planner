import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
import numpy as np

# === Load trajectory CSV ===
df = pd.read_csv("trajectories.csv")

# === Normalize a field for color mapping ===
def normalize_series(series):
    return (series - series.min()) / (series.max() - series.min())

# === Create plot ===
plt.figure(figsize=(10, 10))
ax = plt.gca()

# === Plot all trajectories in light grey ===
for _, group in df.groupby(['mode', 'trajectory_id']):
    ax.plot(group['x'], group['y'], color='lightgrey', alpha=0.03, linewidth=0.5)

# === Highlight a few selected trajectories ===
highlight_ids = {
    'accelerate': [10, 20, 50, 100, 500],
    'decelerate': [25],
    'constant': [50],
}

# === Plot highlighted trajectories with velocity colormap ===
for mode, ids in highlight_ids.items():
    for tid in ids:
        traj = df[(df['mode'] == mode) & (df['trajectory_id'] == tid)]
        if traj.empty:
            continue

        color_field = traj['velocity']  # Could also be 'acceleration' or 'jerk'
        norm = mcolors.Normalize(vmin=color_field.min(), vmax=color_field.max())
        cmap = plt.get_cmap('plasma')

        sc = ax.scatter(traj['x'], traj['y'], c=color_field, cmap=cmap, norm=norm, s=4, label=f"{mode}-{tid}")

# === Final plot formatting ===
plt.xlabel("X Position")
plt.ylabel("Y Position")
plt.title("Trajectory Visualization Highlighted by Velocity")
plt.colorbar(sc, label='Velocity')  # sc is the last scatter plot
plt.legend(title="Highlighted Trajectories")
plt.axis("equal")
plt.grid(True)
plt.tight_layout()
plt.show()
