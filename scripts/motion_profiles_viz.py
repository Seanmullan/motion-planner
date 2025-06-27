import numpy as np
import matplotlib.pyplot as plt
from typing import List, Optional, Tuple


class MotionProfileConfig:
    def __init__(self, v_min, v_max, a_min, a_max, j_min, j_max):
        self.v_min = v_min
        self.v_max = v_max
        self.a_min = a_min
        self.a_max = a_max
        self.j_min = j_min
        self.j_max = j_max


def compute_jerk_profile(
    config: MotionProfileConfig,
    v0: float,
    a0: float,
    dt: float,
    jerk_profile: List[float],
) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    steps = len(jerk_profile)
    v = np.zeros(steps + 1)
    a = np.zeros(steps + 1)
    x = np.zeros(steps + 1)
    j = np.zeros(steps + 1)

    v[0] = v0
    a[0] = a0

    for i in range(steps):
        j[i] = jerk_profile[i]
        a[i + 1] = a[i] + j[i] * dt
        if not config.a_min <= a[i + 1] <= config.a_max:
            return None

        v[i + 1] = v[i] + a[i] * dt + 0.5 * j[i] * dt**2
        if not config.v_min <= v[i + 1] <= config.v_max:
            return None

        x[i + 1] = x[i] + v[i] * dt + 0.5 * a[i] * dt**2 + (1/6) * j[i] * dt**3

    j[-1] = j[-2]  # Hold last jerk value
    return x, v, a, j


def generate_profiles(config: MotionProfileConfig,
                      v0: float,
                      a0: float,
                      dt: float,
                      duration: float,
                      num_profiles: int = 5,
                      mode: str = 'accelerate') -> List[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    steps = int(duration / dt)
    phase = steps // 3
    results = []

    for i in range(num_profiles):
        factor = i / (num_profiles - 1) if num_profiles > 1 else 1.0
        j_mag = factor * config.j_max

        if mode == 'accelerate':
            jerk = [j_mag] * phase + [0.0] * phase + [-j_mag] * (steps - 2 * phase)
        elif mode == 'decelerate':
            jerk = [-j_mag] * phase + [0.0] * phase + [j_mag] * (steps - 2 * phase)
        elif mode == 'constant':
            jerk = [0.0] * steps
        else:
            raise ValueError("mode must be 'accelerate', 'decelerate', or 'constant'")

        result = compute_jerk_profile(config, v0, a0, dt, jerk)
        if result:
            results.append(result)

    return results


def plot_all_profiles(profiles_by_mode, dt, title='Motion Profiles'):
    time = np.arange(len(next(iter(profiles_by_mode.values()))[0][0])) * dt
    fig, axs = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    labels = ['Position (x)', 'Velocity (v)', 'Acceleration (a)', 'Jerk (j)']
    colors = {
        'accelerate': 'tab:blue',
        'decelerate': 'tab:red',
        'constant': 'tab:green'
    }

    for mode, profiles in profiles_by_mode.items():
        color = colors.get(mode, 'black')
        for idx, profile in enumerate(profiles):
            x, v, a, j = profile
            label = mode if idx == 0 else ""
            axs[0].plot(time, x, label=label, color=color, alpha=0.7)
            axs[1].plot(time, v, color=color, alpha=0.7)
            axs[2].plot(time, a, color=color, alpha=0.7)
            axs[3].plot(time, j, color=color, alpha=0.7)


    for i, ax in enumerate(axs):
        ax.set_ylabel(labels[i])
        ax.grid(True)
        if i == 0:
            ax.legend()

    axs[-1].set_xlabel("Time (s)")
    fig.suptitle(title)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    config = MotionProfileConfig(
        v_min=0, v_max=30,
        a_min=-3, a_max=3,
        j_min=-1, j_max=1
    )

    dt = 0.1
    duration = 8.0
    v0 = 15.0
    a0 = 0.0

    acc_profiles = generate_profiles(config, v0, a0, dt, duration, num_profiles=20, mode='accelerate')
    dec_profiles = generate_profiles(config, v0, a0, dt, duration, num_profiles=20, mode='decelerate')
    const_profiles = generate_profiles(config, v0, a0, dt, duration, num_profiles=1, mode='constant')

    plot_all_profiles({
        'accelerate': acc_profiles,
        'decelerate': dec_profiles,
        'constant': const_profiles
    }, dt, title='Smooth Motion Profiles: Accelerate, Decelerate, Constant')
