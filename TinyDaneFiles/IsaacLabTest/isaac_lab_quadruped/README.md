# Custom quadruped in Isaac Lab (6.1.11, tag perf-2026-06-24)

A flat-ground velocity-tracking task for the quadruped, adapted from the built-in Unitree Go2 task.
Task IDs: `Isaac-Velocity-Flat-Quadruped-v0` (training) and `Isaac-Velocity-Flat-Quadruped-Play-v0` (viewing).

## One-time setup (on the Linux workstation)

1. **Copy the robot folder to the workstation.** Copy the whole `Quadruped_Full_Test` folder from the Windows PC
   (RustDesk file transfer, USB stick, or OneDrive) to:

   ```
   ~/quadruped/Quadruped_Full_Test/
   ```

   It must contain `quadruped_walk.urdf` (created by `walk_pybullet.py` on its first run) and the `meshes/` folder.
   If you keep it somewhere else: `export QUADRUPED_DIR=/your/path` before running anything below.

2. **Install the task into Isaac Lab:**

   ```bash
   bash install.sh            # assumes ~/IsaacLab; or: bash install.sh /path/to/IsaacLab
   ```

   This copies the `quadruped/` folder to
   `IsaacLab/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/config/quadruped/`.
   Isaac Lab imports everything under `config/` automatically, so no other registration is needed.

## Step 1: check that it stands (do this before training)

```bash
cd ~/IsaacLab
./isaaclab.sh -p scripts/environments/zero_agent.py --task Isaac-Velocity-Flat-Quadruped-Play-v0 --num_envs 1
```

Zero actions mean "hold the default pose". The robot should drop about 1.5 cm and stand still. The first run
converts the URDF to USD (cached in `~/quadruped/Quadruped_Full_Test/usd/`), so it starts slowly.

## Step 2: train

```bash
cd ~/IsaacLab
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py \
    --task Isaac-Velocity-Flat-Quadruped-v0 --num_envs 4096 --headless
```

Logs and checkpoints go to `logs/rsl_rl/quadruped_flat/<timestamp>/`. Training runs 1000 iterations by default
(`max_iterations` in `agents/rsl_rl_ppo_cfg.py`). Add `--video` to record clips during training.

## Step 3: watch the result

```bash
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/play.py \
    --task Isaac-Velocity-Flat-Quadruped-Play-v0 --num_envs 16
```

## What to change first

All the guesses are at the top of `quadruped_cfg.py` and in `flat_env_cfg.py`.

| Symptom | Try |
| --- | --- |
| Robot sags or folds in Step 1 | Raise `STIFFNESS` (8 -> 15) and check `EFFORT_LIMIT` against your servo |
| Legs buzz or jitter | Raise `DAMPING` (0.15 -> 0.3) or `ARMATURE` (0.001 -> 0.005) |
| Falls immediately in training | Lower the command ranges and push size in `flat_env_cfg.py` |
| Stands but never steps | Raise `feet_air_time.weight` (0.25 -> 0.5) or lower its `threshold` |
| Steps but drifts or turns | Raise `track_lin_vel_xy_exp` / `track_ang_vel_z_exp` weights |

## Placeholders to replace with real data

- Servo torque, speed, stiffness and damping (`quadruped_cfg.py`). The values there are guesses.
- Joint limits (written into `quadruped_walk.urdf` by the PyBullet script: hip 34, thigh 69, knee 103 degrees).
- Masses (CAD-based, 2.03 kg including an assumed battery).

Trained policies are only valid for this simulated model. Real-hardware transfer needs the servo and belt mapping.

## Not verified

These files were written against the Isaac Lab 6.1.11 source and statically checked (syntax, names against the
URDF, default pose against the PyBullet inverse kinematics), but they have not been run inside Isaac Sim.
If an error appears on the first run, send the full traceback.
