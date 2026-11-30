#!/usr/bin/env bash
# Automated sim2sim acceptance inside the finger-ros container.
#
#   ./test_sim.sh [duration_s] [warmup_s]
#
# Starts sim.launch.py headless, then listens (never commands, never records a
# bag) and checks:
#   * /finger/camera/image_rect + camera_info share one Unix acquisition stamp
#     and the camera_optical_frame frame, and detections copy that stamp;
#   * all four IMUs carry Unix stamps;
#   * /finger/sim/ground_truth moves every joint independently;
#   * /finger/controller/joints, interpolated truth at the controller header
#     stamp, stays within 2 deg p95 and 90% coverage after warmup.
#
# Exit status is non-zero on any violation.  FINGER_WS_SETUP lets an isolated
# build (e.g. /tmp/finger-install/setup.bash) be tested without touching the
# user's install tree.  FINGER_TEST_RENDER3D=false overrides the sim renderer
# when offscreen rendering is CPU-bound (the flat background still shows tags).
set -o pipefail

HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
SETUP=${FINGER_WS_SETUP:-/ws/ros2_ws/install/setup.bash}
DURATION=${1:-14}
WARMUP=${2:-4}
RENDER3D=${FINGER_TEST_RENDER3D:-}

if [ -f /opt/ros/jazzy/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash || exit
fi
if [ ! -f "$SETUP" ]; then
    echo "test_sim: missing workspace setup: $SETUP" >&2
    echo "test_sim: build the workspace or set FINGER_WS_SETUP" >&2
    exit 2
fi
# shellcheck disable=SC1090
source "$SETUP" || exit
set -u

LOG=$(mktemp /tmp/finger-sim-acceptance.XXXXXX.log)
LAUNCH=""
cleanup() {
    if [ -n "$LAUNCH" ]; then
        kill -INT -- "-$LAUNCH" 2>/dev/null || kill -INT "$LAUNCH" 2>/dev/null
        wait "$LAUNCH" 2>/dev/null
    fi
    rm -f "$LOG"
}
trap cleanup EXIT
trap 'cleanup; exit 130' INT TERM

LAUNCH_ARGS=(view_mode:=headless)
if [ -n "$RENDER3D" ]; then
    LAUNCH_ARGS+=(render3d:="$RENDER3D")
fi
echo "test_sim: launch finger_bringup sim.launch.py ${LAUNCH_ARGS[*]}"
setsid ros2 launch finger_bringup sim.launch.py "${LAUNCH_ARGS[@]}" \
    >"$LOG" 2>&1 &
LAUNCH=$!

timeout --signal=INT --kill-after=5 $((DURATION + 60)) \
    python3 "$HERE/test_sim_acceptance.py" \
    --duration "$DURATION" --warmup "$WARMUP"
STATUS=$?

if [ "$STATUS" -ne 0 ]; then
    echo "---- sim.launch.py log (tail) ----" >&2
    tail -n 60 "$LOG" >&2
fi
rm -f "$LOG"
exit "$STATUS"
