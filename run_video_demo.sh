#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE="robo-wpr-noetic-video-demo:latest"
WS_VOL="robo-wpr-noetic-video-demo-ws"
DOCKERFILE="$ROOT/docker/ros-noetic-video-demo.Dockerfile"
DOCKER=(docker)

if ! docker version >/dev/null 2>&1; then
  if command -v sudo >/dev/null 2>&1; then
    echo "Docker needs elevated access on this machine; using sudo docker."
    DOCKER=(sudo docker)
  else
    echo "Docker is not accessible and sudo is not available." >&2
    exit 1
  fi
fi

python3 "$ROOT/wpr_simulation/scripts/generate_robocup_map.py"

if ! "${DOCKER[@]}" image inspect "$IMAGE" >/dev/null 2>&1; then
  "${DOCKER[@]}" build -t "$IMAGE" -f "$DOCKERFILE" "$ROOT/docker"
fi

if ! "${DOCKER[@]}" volume inspect "$WS_VOL" >/dev/null 2>&1; then
  "${DOCKER[@]}" volume create "$WS_VOL" >/dev/null
fi

container_script="$(mktemp /tmp/robo-video-demo-XXXXXX.sh)"
XHOST_OPENED=0
cleanup() {
  if [[ "$XHOST_OPENED" == "1" ]]; then
    xhost -SI:localuser:root >/dev/null || true
  fi
  rm -f "$container_script"
}
trap cleanup EXIT
cat >"$container_script" <<'EOF'
set -e
source /opt/ros/noetic/setup.bash
mkdir -p /tmp/robo_ws/src
ln -sfn /workspace/robo/wpr_simulation /tmp/robo_ws/src/wpr_simulation
ln -sfn /workspace/robo/wpb_home/wpbh_local_planner /tmp/robo_ws/src/wpbh_local_planner
ln -sfn /workspace/robo/unitree_ws/src/unitree_ros/robots/go2_description /tmp/robo_ws/src/go2_description
ln -sfn /workspace/robo/unitree_ws/src/unitree_ros/unitree_controller /tmp/robo_ws/src/unitree_controller
ln -sfn /workspace/robo/unitree_ws/src/unitree_ros/unitree_gazebo /tmp/robo_ws/src/unitree_gazebo
ln -sfn /workspace/robo/unitree_ws/src/unitree_ros/unitree_legged_control /tmp/robo_ws/src/unitree_legged_control
ln -sfn /workspace/robo/unitree_ws/src/unitree_ros/unitree_ros_to_real/unitree_legged_msgs /tmp/robo_ws/src/unitree_legged_msgs
cd /tmp/robo_ws
catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"
source devel/setup.bash
roslaunch wpr_simulation go2_robocup_click.launch
EOF
chmod +x "$container_script"

if [[ -n "${DISPLAY:-}" && -x "$(command -v xhost 2>/dev/null || true)" ]]; then
  if command -v xhost >/dev/null 2>&1; then
    xhost +SI:localuser:root >/dev/null
    XHOST_OPENED=1
  fi
  "${DOCKER[@]}" run --rm -it \
    --net=host \
    --ipc=host \
    --env DISPLAY="$DISPLAY" \
    --env QT_X11_NO_MITSHM=1 \
    --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --volume "$ROOT:/workspace/robo:rw" \
    --volume "$WS_VOL:/tmp/robo_ws" \
    --volume "$container_script:/tmp/run_demo.sh:ro" \
    "$IMAGE" \
    bash /tmp/run_demo.sh
else
  if [[ -n "${DISPLAY:-}" ]]; then
    echo "DISPLAY is set but xhost is unavailable; falling back to xvfb-run."
  fi
  "${DOCKER[@]}" run --rm -it \
    --net=host \
    --ipc=host \
    --volume "$ROOT:/workspace/robo:rw" \
    --volume "$WS_VOL:/tmp/robo_ws" \
    --volume "$container_script:/tmp/run_demo.sh:ro" \
    "$IMAGE" \
    xvfb-run -a bash /tmp/run_demo.sh
fi
