# Project 1 — Robotic Manipulation Simulation & Performance Benchmarking

## Scope
A two-link planar robot arm implemented in MuJoCo. The project includes analytical forward/inverse kinematics, joint-space PD tracking, repeatable target experiments, CSV trajectory logging and benchmark metrics. This is a simulation study, not a hardware-validated robot controller.

## Environment
Python 3.10–3.12 recommended. Install `pip install -r requirements.txt`. MuJoCo installation may require a working package index and compatible OS/Python wheel.

## Run the MuJoCo experiment
From this folder: `python src/run_benchmark.py --episodes 20 --seed 7`. Outputs are saved in `outputs/`.

## Generate deterministic reference data for Project 2
`python src/generate_reference_dataset.py --episodes 5 --samples 500`. This creates analytic synthetic reference trajectories, clearly labelled `synthetic_analytic_reference`. It is useful for exercising the data pipeline, but is not a MuJoCo result.

## Core mathematics
For a planar 2R arm, x=L1 cos(q1)+L2 cos(q1+q2), y=L1 sin(q1)+L2 sin(q1+q2). Inverse kinematics follows the cosine rule. A bounded PD law is tau=Kp(q_des-q)-Kd*qdot.

## Metrics
Success rate (final position error below 0.03 m), mean/median final position error, mean trajectory error, and end-effector path. Run experiments before quoting values.

## Limitations and extensions
This initial model is a planar arm and target-tracking benchmark; it does not yet implement physical grasping, a gripper, collision avoidance, bimanual manipulation, or sim-to-real validation. These should be added only after the baseline is verified.
