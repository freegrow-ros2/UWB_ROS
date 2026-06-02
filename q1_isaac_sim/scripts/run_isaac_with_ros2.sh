#!/usr/bin/env bash
# Wrapper to run an Isaac Lab / Isaac Sim Python script with the host's ROS2
# Humble stack discoverable, so messages cross between Isaac Sim and external
# `ros2 topic` tools.
#
# Required state on the host:
#   - Miniforge3 conda env `isaaclab` with isaacsim[all]==4.5.0 installed.
#   - System ROS2 Humble at /opt/ros/humble.
#   - IsaacLab clone at $HOME/IsaacLab (used for the kit launcher only).
#
# Usage: run_isaac_with_ros2.sh <python_script> [args...]
set -eo pipefail
# No `-u` — the conda activate hook references $PYTHONPATH unconditionally.

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" &> /dev/null && pwd)"

# Capture whatever PYTHONPATH the caller had (e.g. a colcon-sourced ros2_ws
# underlay where q1_isaac_sim itself lives) BEFORE conda activate wipes it.
# We splice this back in step 6 so `python -m q1_isaac_sim.demos.X` resolves.
_CALLER_PYTHONPATH="${PYTHONPATH:-}"

# 1) ROS2 system libraries discoverable to the dynamic loader.
export LD_LIBRARY_PATH="/opt/ros/humble/lib:${LD_LIBRARY_PATH:-}"

# 2) Pin RMW. Isaac Sim 4.5's bridge expects rmw_fastrtps_cpp on Humble.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

# 3) Force FastDDS to UDPv4-only. Without this, Isaac Sim's bundled FastDDS
#    and the system FastDDS pick incompatible SHM segment names and endpoints
#    discover each other but never match.
: "${FASTRTPS_DEFAULT_PROFILES_FILE:=${SCRIPT_DIR}/fastdds_udp_only.xml}"
export FASTRTPS_DEFAULT_PROFILES_FILE

# 4) Loopback only — keeps publisher and subscriber on the same NIC.
export ROS_LOCALHOST_ONLY=1

# 5) Activate isaaclab env. Its activate hook (ros2_isolate.sh) unsets
#    PYTHONPATH, so we must add the ROS2 bindings back AFTER activation.
source "$HOME/miniforge3/etc/profile.d/conda.sh"
conda activate isaaclab

# 6) Build PYTHONPATH so Isaac Sim can import:
#    (a) the system rclpy — so the bridge uses the same FastDDS as host
#        `ros2 topic` tools (ROS2 Humble installs to dist-packages, not
#        site-packages, on Ubuntu).
#    (b) whatever workspace the caller had on PYTHONPATH — typically the
#        colcon underlay holding q1_isaac_sim itself.
_ROS_PY="/opt/ros/humble/local/lib/python3.10/dist-packages:/opt/ros/humble/lib/python3.10/site-packages"
if [ -n "${_CALLER_PYTHONPATH}" ]; then
    export PYTHONPATH="${_ROS_PY}:${_CALLER_PYTHONPATH}"
else
    export PYTHONPATH="${_ROS_PY}"
fi

# 7) Run via isaaclab.sh -p so all kit ext search paths apply.
ISAACLAB_DIR="${ISAACLAB_DIR:-$HOME/IsaacLab}"
cd "$ISAACLAB_DIR"
exec ./isaaclab.sh -p "$@"
