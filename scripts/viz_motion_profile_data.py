# visualize_profiles_csv.py
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("motion_profile_data.csv")
dt = df['time'].iloc[1] - df['time'].iloc[0]

fig, axs = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
labels = ['Position (x)', 'Velocity (v)', 'Acceleration (a)', 'Jerk (j)']
modes = df['mode'].unique()

colors = {
    'accelerate': 'tab:blue',
    'decelerate': 'tab:red',
    'constant': 'tab:green'
}

for mode in modes:
    subset = df[df['mode'] == mode]
    for profile_id in subset['profile_id'].unique():
        profile_data = subset[subset['profile_id'] == profile_id]
        time = profile_data['time']
        axs[0].plot(time, profile_data['position'], label=mode if profile_id == 0 else "", color=colors.get(mode, 'black'), alpha=0.6)
        axs[1].plot(time, profile_data['velocity'], color=colors.get(mode, 'black'), alpha=0.6)
        axs[2].plot(time, profile_data['acceleration'], color=colors.get(mode, 'black'), alpha=0.6)
        axs[3].plot(time, profile_data['jerk'], color=colors.get(mode, 'black'), alpha=0.6)

for i, ax in enumerate(axs):
    ax.set_ylabel(labels[i])
    ax.grid(True)
    if i == 0:
        ax.legend()
axs[-1].set_xlabel("Time (s)")
plt.suptitle("Generated Motion Profiles")
plt.tight_layout()
plt.show()
