
# Project 1 — Robotic Arm Kinematics, Control & Simulation Benchmarking

## Scope

A two-link planar robotic arm implemented using the MuJoCo physics simulation engine. The project includes analytical forward and inverse kinematics, joint-space Proportional-Derivative (PD) control, repeatable target-position experiments, CSV trajectory logging and performance benchmarking.

The objective is to study fundamental robotic manipulation concepts through mathematical modelling and simulation-based experiments.

This is a simulation study and has not been validated on physical robot hardware.

## Technologies Used

- Python
- MuJoCo
- NumPy
- Pandas
- Matplotlib

## Environment

Python 3.10–3.12 is recommended.

Install dependencies:

```bash
pip install -r requirements.txt
```

## Run the MuJoCo Experiment

From the project root directory, execute:

```bash
python src/run_benchmark.py --episodes 20 --seed 7
```

Generated outputs are saved in the `outputs/` directory:

- `trajectories.csv` — Recorded joint states and end-effector trajectories.
- `episode_metrics.csv` — Episode-wise performance metrics.
- `benchmark_summary.json` — Overall experimental results.
- `trajectory_plot.png` — End-effector trajectory visualisation.

## Core Mathematics

### 1. Forward Kinematics

For a planar two-link robotic arm:

x = L1 cos(q1) + L2 cos(q1 + q2)

y = L1 sin(q1) + L2 sin(q1 + q2)

Where L1 and L2 are link lengths, and q1 and q2 are joint angles.

### 2. Inverse Kinematics

Inverse kinematics calculates the required joint angles for a desired end-effector position using the cosine rule:

cos(q2) = (x² + y² - L1² - L2²) / (2L1L2)

### 3. PD Controller

A joint-space PD controller is used for tracking desired joint positions:

tau = Kp(q_des - q) - Kd*qdot

The control torque is bounded according to the actuator limits.

## Experimental Setup

- Number of simulation episodes: 20
- Random seed: 7
- Simulation timestep: 0.002 seconds
- Target positions: Randomly generated reachable positions
- Success threshold: Final position error below 0.03 metres

## Experimental Results

The following results were obtained from the executed MuJoCo simulation:

| Metric | Result |
|---|---:|
| Simulation Episodes | 20 |
| Task Success Rate | 100% |
| Mean Final Position Error | 0.0000021 m |
| Median Final Position Error | 0.00000094 m |
| Simulation Timestep | 0.002 s |

Success is defined as achieving a final end-effector position error below 0.03 metres.

These results represent simulation performance and should not be interpreted as real-world robotic performance.

## Performance Metrics

The project evaluates:

- Task success rate.
- Mean and median final position error.
- Mean trajectory tracking error.
- End-effector movement trajectories.

## Limitations

- The model considers a two-link planar robotic arm.
- Controller performance is evaluated only in simulation.
- Physical robot calibration and hardware testing have not been performed.
- Physical grasping, gripper control, collision avoidance and bimanual manipulation are outside the current implementation.
- Sim-to-real validation has not been performed.

## Conclusion

This project demonstrates the implementation of fundamental robotic kinematics, inverse kinematics and joint-space control using Python and MuJoCo.

It provides a reproducible simulation framework for studying robotic arm positioning, trajectory tracking and performance evaluation.
