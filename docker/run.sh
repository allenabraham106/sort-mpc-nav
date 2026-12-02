#!/usr/bin/env bash
# Run a command (default: an interactive shell) in the sort-mpc-nav dev container.
#
#   docker/run.sh                                     # shell, workspace at /ws
#   docker/run.sh colcon build --symlink-install      # build
#   docker/run.sh ros2 launch sort_mpc_nav rtmpose_realsense.launch.py
#
# The colcon workspace (the folder holding src/) is mounted at /ws. Host networking so other
# machines/containers see the topics, /dev so the RealSense is visible (also after it resets),
# and the X11 socket so RViz opens on your screen.
set -e
REPO_DIR=$(cd "$(dirname "$0")/.." && pwd)
WS_DIR=$(cd "$REPO_DIR/../.." && pwd)
IMAGE=${IMAGE:-sort-mpc-nav:humble}

xhost +si:localuser:root >/dev/null 2>&1 || true
TTY=-i; [ -t 0 ] && TTY=-it

# Hand the NVIDIA GPU to the container when there is one and Docker can use it
GPU=
if command -v nvidia-smi >/dev/null 2>&1; then
  if docker info 2>/dev/null | grep -qi nvidia; then
    GPU="--gpus all"
  else
    echo "run.sh: NVIDIA GPU found but Docker can't use it (install nvidia-container-toolkit); using CPU" >&2
  fi
fi

docker run $TTY $GPU --rm --net=host --ipc=host --privileged \
  --security-opt label=disable \
  -e DISPLAY -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} -e ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0} \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v /dev:/dev \
  -v "$WS_DIR":/ws -w /ws \
  "$IMAGE" bash -c 'source /opt/ros/humble/setup.bash
    [ -f install/setup.bash ] && source install/setup.bash
    if [ $# -eq 0 ]; then exec bash; else exec "$@"; fi' bash "$@" || status=$?

# The container runs as root; hand build output back to you
docker run --rm --security-opt label=disable -v "$WS_DIR":/ws "$IMAGE" \
  chown -R "$(id -u):$(id -g)" /ws/build /ws/install /ws/log 2>/dev/null || true
exit ${status:-0}
