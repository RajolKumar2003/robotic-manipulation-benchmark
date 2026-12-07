import argparse, json
from pathlib import Path
import numpy as np
import pandas as pd
import mujoco
import matplotlib.pyplot as plt
from kinematics import inverse_kinematics

ROOT = Path(__file__).resolve().parents[1]

def run(episodes=20, seed=7):
    rng = np.random.default_rng(seed)
    out = ROOT/"outputs"
    out.mkdir(exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(ROOT/"models"/"two_link_arm.xml"))
    data = mujoco.MjData(model)
    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
                 for n in ("joint1", "joint2")]
    actuator_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
                    for n in ("motor1", "motor2")]
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    qadr = np.array([model.jnt_qposadr[i] for i in joint_ids])
    vadr = np.array([model.jnt_dofadr[i] for i in joint_ids])
    rows, metrics = [], []
    kp, kd, torque_limit = 28.0, 2.5, 8.0
    dt, steps = model.opt.timestep, 1200

    for ep in range(episodes):
        radius, angle = rng.uniform(0.30, 0.70), rng.uniform(-1.15, 1.15)
        target = np.array([radius*np.cos(angle), radius*np.sin(angle)])
        q_des = inverse_kinematics(*target)
        mujoco.mj_resetData(model, data)
        errors = []
        for step in range(steps):
            q, qd = data.qpos[qadr].copy(), data.qvel[vadr].copy()
            tau = np.clip(kp*(q_des-q)-kd*qd, -torque_limit, torque_limit)
            data.ctrl[actuator_ids] = tau
            mujoco.mj_step(model, data)
            ee = data.site_xpos[site_id][:2].copy()
            err = float(np.linalg.norm(target-ee))
            errors.append(err)
            rows.append({
                "episode": ep, "step": step, "timestamp_s": step*dt,
                "target_x_m": target[0], "target_y_m": target[1],
                "joint1_rad": data.qpos[qadr[0]], "joint2_rad": data.qpos[qadr[1]],
                "joint1_velocity_rad_s": data.qvel[vadr[0]],
                "joint2_velocity_rad_s": data.qvel[vadr[1]],
                "ee_x_m": ee[0], "ee_y_m": ee[1], "position_error_m": err
            })
        metrics.append({"episode": ep, "target_x_m": target[0], "target_y_m": target[1],
                        "final_error_m": errors[-1], "mean_error_m": float(np.mean(errors)),
                        "success": bool(errors[-1] < 0.03)})

    traj, met = pd.DataFrame(rows), pd.DataFrame(metrics)
    traj.to_csv(out/"trajectories.csv", index=False)
    met.to_csv(out/"episode_metrics.csv", index=False)
    summary = {"episodes": int(episodes), "seed": int(seed), "timestep_s": float(dt),
               "success_threshold_m": 0.03, "success_rate": float(met.success.mean()),
               "mean_final_error_m": float(met.final_error_m.mean()),
               "median_final_error_m": float(met.final_error_m.median()),
               "mean_episode_error_m": float(met.mean_error_m.mean())}
    (out/"benchmark_summary.json").write_text(json.dumps(summary, indent=2))
    plt.figure(figsize=(8,5))
    for ep in range(min(5, episodes)):
        part = traj[traj.episode == ep]
        plt.plot(part.ee_x_m, part.ee_y_m, label=f"Episode {ep}")
        plt.scatter(part.target_x_m.iloc[0], part.target_y_m.iloc[0], marker="x")
    plt.xlabel("End-effector x (m)"); plt.ylabel("End-effector y (m)")
    plt.title("End-effector trajectories"); plt.axis("equal"); plt.grid(True); plt.legend()
    plt.tight_layout(); plt.savefig(out/"trajectory_plot.png", dpi=160)
    print(json.dumps(summary, indent=2))
    print(f"Outputs saved to {out}")

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()
    run(args.episodes, args.seed)
