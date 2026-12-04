"""Run the workstation's existing Isaac Lab scripts with local task registration."""
import os
from pathlib import Path
import runpy
import sys

ROOT = Path(__file__).resolve().parent
LAB = Path(os.environ.get("ISAACLAB_DIR", "~/IsaacLab")).expanduser().resolve()
MODES = {
    "stand": ("scripts/environments/zero_agent.py", "TinyDane-Standing-v0", ["--num_envs", "1"]),
    "train": ("scripts/reinforcement_learning/rsl_rl/train.py", "TinyDane-Velocity-Flat-v0", ["--num_envs", "64", "--headless"]),
    "play": ("scripts/reinforcement_learning/rsl_rl/play.py", "TinyDane-Velocity-Flat-Play-v0", ["--num_envs", "1"]),
}


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in MODES:
        raise SystemExit("Usage: python run.py {stand|train|play} [Isaac Lab options]")
    mode, extra = sys.argv[1], sys.argv[2:]
    if any(a == "--task" or a.startswith("--task=") for a in extra):
        raise SystemExit("This launcher selects the local task automatically; omit --task.")
    relative, task, defaults = MODES[mode]
    script = LAB / relative
    if not script.is_file():
        raise SystemExit(f"Isaac Lab script not found: {script}; set ISAACLAB_DIR if needed.")
    robot = Path(os.environ.get("QUADRUPED_DIR", str(ROOT.parent / "Quadruped_Full_Test"))).expanduser().resolve()
    if not (robot / "quadruped_walk.urdf").is_file() or not (robot / "meshes").is_dir():
        raise SystemExit(f"Missing quadruped_walk.urdf or meshes/ in {robot}; set QUADRUPED_DIR.")
    os.environ["QUADRUPED_DIR"] = str(robot)
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(ROOT))
    import tinydane_task  # register unique Gym IDs; no core modifications
    sys.path.insert(0, str(script.parent))  # upstream cli_args import
    # Explicit CLI options override defaults (argparse uses the last occurrence).
    sys.argv = [str(script), "--task", task, *defaults, *extra]
    os.chdir(ROOT)  # training logs stay in the local project
    print(f"[TinyDane] Launching {task} from {ROOT}", flush=True)
    runpy.run_path(str(script), run_name="__main__")


if __name__ == "__main__":
    main()
