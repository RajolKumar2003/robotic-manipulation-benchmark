"""Create deterministic synthetic reference trajectories for pipeline development.
These are analytic/synthetic data, NOT MuJoCo or physical-hardware measurements.
"""
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
from kinematics import inverse_kinematics, forward_kinematics


def generate(output: Path, episodes: int = 5, samples: int = 500, seed: int = 17):
    rng = np.random.default_rng(seed)
    rows = []
    dt = 0.02
    for ep in range(episodes):
        phase = rng.uniform(-0.15, 0.15)
        for k in range(samples):
            t = k * dt
            # Smooth, reachable target trajectory in the arm's workspace.
            angle = -0.55 + 1.1 * k / max(samples - 1, 1) + phase
            radius = 0.56 + 0.025 * np.sin(2*np.pi*t/5.0 + phase)
            target = np.array([radius*np.cos(angle), radius*np.sin(angle)])
            q = inverse_kinematics(*target, elbow=1)
            ee = forward_kinematics(*q)
            rows.append({
                'episode': ep, 'step': k, 'timestamp_s': t,
                'target_x_m': target[0], 'target_y_m': target[1],
                'joint1_rad': q[0], 'joint2_rad': q[1],
                'joint1_velocity_rad_s': 0.0, 'joint2_velocity_rad_s': 0.0,
                'ee_x_m': ee[0], 'ee_y_m': ee[1],
                'position_error_m': float(np.linalg.norm(target-ee)),
                'data_origin': 'synthetic_analytic_reference'
            })
    df = pd.DataFrame(rows)
    for col in ['joint1_rad','joint2_rad']:
        df[col.replace('_rad','_velocity_rad_s')] = df.groupby('episode')[col].transform(
            lambda s: np.gradient(s.to_numpy(), dt))
    output.parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(output, index=False)
    print(f'Wrote {len(df)} synthetic reference rows to {output}')
    print('IMPORTANT: analytic synthetic reference data; not MuJoCo or hardware measurements.')

if __name__ == '__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',type=Path,default=Path('../project_2_robotics_dataset_quality_pipeline/data/reference_trajectories.csv'))
    ap.add_argument('--episodes',type=int,default=5)
    ap.add_argument('--samples',type=int,default=500)
    ap.add_argument('--seed',type=int,default=17)
    a=ap.parse_args(); generate(a.output,a.episodes,a.samples,a.seed)
