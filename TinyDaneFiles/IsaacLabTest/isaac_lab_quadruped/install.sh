#!/usr/bin/env bash
# Copies the quadruped task into an Isaac Lab checkout.  Usage: bash install.sh [/path/to/IsaacLab]
set -euo pipefail
LAB="${1:-$HOME/IsaacLab}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="$LAB/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/config/quadruped"

if [ ! -d "$LAB/source/isaaclab_tasks" ]; then
    echo "Cannot find Isaac Lab at: $LAB   (pass the path as the first argument)"; exit 1
fi
rm -rf "$DEST"
cp -r "$HERE/quadruped" "$DEST"
find "$DEST" -name "__pycache__" -type d -prune -exec rm -rf {} +
echo "Installed to: $DEST"
if [ ! -f "${QUADRUPED_DIR:-$HOME/quadruped/Quadruped_Full_Test}/quadruped_walk.urdf" ]; then
    echo "NOTE: quadruped_walk.urdf not found in ${QUADRUPED_DIR:-$HOME/quadruped/Quadruped_Full_Test}"
    echo "      Copy the Quadruped_Full_Test folder there (or set QUADRUPED_DIR) before running."
fi
