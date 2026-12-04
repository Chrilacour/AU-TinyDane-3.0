# TinyDane Isaac Lab — isolated compatibility version

Target: university workstation with Isaac Sim 6.0.1.0, Isaac Lab 6.1.11,
checkout 28a37cecd (perf-2026-06-24). PhysX only.

## Setup

Extract this ZIP alongside the existing robot folder:

```
IsaacLabTest/
  Quadruped_Full_Test/
    quadruped_walk.urdf
    meshes/
    usd/                    # existing generated cache, may keep it
  isaac_lab_quadruped_isolated/
    run.py
    tinydane_task/
    README.md
```

Keep the original project and previous custom task as backups. Do NOT run the
old install.sh, copy files into ~/IsaacLab, apply a source patch, install
packages, or delete the old custom task as part of this test.

Open terminal:

```bash
source ~/isaac_sim_env/bin/activate
cd ~/Desktop/TinyDane/IsaacLabTest/isaac_lab_quadruped_isolated
PYTHONDONTWRITEBYTECODE=1 python run.py stand
```

If the robot or Lab checkout is elsewhere, set QUADRUPED_DIR or ISAACLAB_DIR.
The script uses the existing interpreter and upstream scripts without copying
anything into the repository. Normal simulator caches/config logs may be
written by Isaac Sim; generated USD is still cached in your robot's usd/.

## Success checks

Look for the [TinyDane] lines: 13 rigid bodies enabled, five sensors each
matched to one body, then original callable restored. Gym should then print
observation and action spaces. Check the robot stands for at least 10 seconds
without trunk contact, collapsing or large oscillations. Automatic episode
resets can hide falls; observe continuously and record any reset/fall.
The standing test sends zero actions (default joint targets); it is not walking.
Close the GUI or press Ctrl+C in the terminal if needed.

Afterwards, check `git -C ~/IsaacLab status --short` and
`git -C ~/IsaacLab diff -- source/isaaclab/isaaclab/sim/schemas/schemas.py`.
Expect the pre-existing untracked entries, and no new source diff.

## Training (only after standing works)

```bash
PYTHONDONTWRITEBYTECODE=1 python run.py train --num_envs 16 --max_iterations 5
```

Check finite rewards, successful resets, and no sensor errors before increasing
environment count. For a longer run, omit --max_iterations and choose a tested
number of environments. Logs are under this project's logs/rsl_rl/ directory.
The upstream trainer may require rsl-rl-lib 5.0.1 or later; if missing, ask the
workstation owner before installing anything.

```bash
PYTHONDONTWRITEBYTECODE=1 python run.py play --checkpoint /path/to/checkpoint.pt
```

The training and playback launchers are provided but not yet validated.

## Changes from original project

* New unique local Gym IDs; no install script, no modification of shared source.
* `compatibility.make_env` temporarily wraps the original activation function
  during environment construction, enabling all 13 known bodies individually.
  The callable is restored even on an exception. Only Robot paths are handled.
* Separate exact-path PhysX sensor views for trunk and each calf, addressing
  nested hierarchy issue without changing framework kernels or buffer ordering.
  Original feet-air-time function evaluated once for each calf and summed.
  Trunk contact termination retained. All five sensor names checked at runtime.
* Separate standing task turns off mass/COM/material randomisation, perturbations,
  observation corruption and velocity commands; uses nominal pose and zero
  velocities. Existing train/play settings otherwise preserved. Default training
  count reduced to 64 and explicit small test recommended.
* Original URDF, gains, joint targets, PPO configuration and joint limits retained.
  Calf contact is still a proxy for foot contact; torque/speed/mass are assumed.

References: Isaac Lab PRs #6259 and #6378, both newer than target commit.
This package is statically checked, not executed on the workstation. If a new
traceback appears, send the full traceback and [TinyDane] output. Do not patch
or update shared Isaac Lab to work around an error without permission.
