#!/usr/bin/env bash
# px4shell: a clean shell for PX4 work. It has no ROS (no /opt/ros/jazzy, no ~/ros2_ws), has ~/px4_venv active and
# runs Gazebo on the NVIDIA GPU. It is a child shell: `exit` (or Ctrl-D) returns to the normal terminal, and nothing
# carries over to other or new terminals. Usage: tools/px4shell.sh [-n]   (-n: print what would run, start nothing)
set -euo pipefail

venv="$HOME/px4_venv"
[[ -f "$venv/bin/activate" ]] || { echo "px4shell: $venv/bin/activate not found" >&2; exit 1; }

cmd=(env -i HOME="$HOME" USER="$USER" LANG="${LANG:-C.UTF-8}" TERM="${TERM:-xterm-256color}"
     DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}"
     __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
     PATH=/usr/local/bin:/usr/bin:/bin
     bash --rcfile "$venv/bin/activate")

if [[ "${1:-}" == "-n" ]]; then
    printf '%q ' "${cmd[@]}"; echo
    exit 0
fi
echo "px4shell: clean PX4 shell with px4_venv, no ROS; 'exit' to leave"
exec "${cmd[@]}"
