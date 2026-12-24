"""Matched-epoch comparison using simulated local measurements. No ROS hardware access."""
from io import StringIO
from pathlib import Path
import subprocess
import sys

import numpy as np

from niihan_slam.tuning import load_tuning, STATE


def run(binary, ek, speed, rate, slip, seed):
    rng = np.random.default_rng(seed)
    time = np.arange(601)/30.
    truth = np.column_stack([speed*time, np.zeros_like(time), rate*time])
    wheel = np.column_stack([speed*(1+slip)+rng.normal(0., .002, len(time)),
                             rate*(1+slip)+rng.normal(0., .001, len(time))])
    # Integrate exactly the same encoder readings used for the EKF twist.
    yaw = np.cumsum(wheel[:, 1])/30.
    inc = np.column_stack((wheel[:, 0]*np.cos(yaw), wheel[:, 0]*np.sin(yaw), wheel[:, 1]))/30.
    poses = np.cumsum(inc, axis=0)-inc[0]
    glim = truth[::3]+rng.normal(size=(201, 3))*[.035, .035, .018]
    lines = [' '.join(map(str, ek['process_noise_diagonal']))]

    def measurement(stamp, kind, values, keys, variances):
        fields = ek[kind+'_fields']
        rows = [f'{STATE.index(k)} {v} {var}' for k, v, var in zip(keys, values, variances) if k in fields]
        lines.append(f'{stamp} {len(rows)} ' + ' '.join(rows))

    for i, seconds in enumerate(time):
        ns = round(1e9*(seconds+1))
        if i % 3 == 0:
            measurement(ns, 'glim', glim[i//3], ['x', 'y', 'yaw'], ek['glim_pose_variance'])
        measurement(ns, 'wheel', wheel[i], ['vx', 'vyaw'], ek['wheel_twist_variance'][::2])
    result = subprocess.run([binary], input='\n'.join(lines)+'\n', text=True,
                            capture_output=True, check=True)
    data = np.loadtxt(StringIO(result.stdout))
    if data.shape != (802, 4) or not np.isfinite(data).all():
        raise ValueError('unexpected EKF output')
    fused = data[1::4, :3]  # after both updates at each common timestamp
    error = np.stack((glim, poses[::3], fused)) - truth[::3]
    error[:, :, 2] = np.arctan2(np.sin(error[:, :, 2]), np.cos(error[:, :, 2]))
    return error, data[:, 3]


def compare(binary):
    ek = load_tuning(Path(__file__).resolve().parents[2]/'src/niihan_slam/tuning',
                     True, '/cloud', '/scan')['ekf']
    timing = []
    for label, args in [('stationary', (0., 0., 0.)), ('straight', (.2, 0., 0.)),
                        ('slip', (.2, 0., .10)), ('turn', (0., .25, .08))]:
        runs = []
        for seed in range(10):
            error, micros = run(binary, ek, *args, seed)
            runs.append(error)
            timing.extend(micros)
        values = np.stack(runs)
        for k, mode in enumerate(('glim', 'wheel', 'ekf')):
            xy = np.linalg.norm(values[:, k, :, :2], axis=-1)
            yaw = np.degrees(values[:, k, :, 2])
            print(f'{label:11} {mode:6} xy_rms={np.sqrt(np.mean(xy**2)):.4f} m '
                  f'yaw_rms={np.sqrt(np.mean(yaw**2)):.3f} deg '
                  f'final_xy={xy[:, -1].mean():.4f} m')
    print('processMeasurement median/p95 (microseconds)', np.round(np.percentile(timing, [50, 95]), 2))


if __name__ == '__main__':
    compare(sys.argv[1])
