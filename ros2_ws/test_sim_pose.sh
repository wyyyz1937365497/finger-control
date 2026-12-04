#!/usr/bin/env bash
# End-to-end MuJoCo sequential one-way pose-control verification inside finger-ros.
#
#   ./test_sim_pose.sh
#
# Starts sim_control.launch.py headless (no physical hardware), then runs
# test_sim_pose_control.py across five scenarios:
#   1. Multi-joint sequential pose [20, 10, 30, 15] (auto-arm, J1->J2->J3->J4,
#      strict one-way non-reversal, MuJoCo ground-truth arrival).
#   2. Reverse pass + NaN-skipped axes [NaN, -10, NaN, -15].
#   3. Loose-shaft overshoot non-reversal (coast past target -> release, never reverse).
#   4. Manual STOP mid-pose (/finger/pose/stop -> /finger/sim/stop, disarm, release).
#   5. Stalled-axis timeout -> incomplete abort without advancing to later joints.
#
# FINGER_WS_SETUP overrides the workspace setup file.
# FINGER_TEST_RENDER3D=false disables offscreen 3D rendering on CPU-bound hosts.
set -o pipefail

HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
SETUP=${FINGER_WS_SETUP:-/ws/ros2_ws/install/setup.bash}
RENDER3D=${FINGER_TEST_RENDER3D:-}
MOVE_TIMEOUT=${FINGER_POSE_TIMEOUT_S:-7.0}

if [ -f /opt/ros/jazzy/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash || exit
fi
if [ ! -f "$SETUP" ]; then
    echo "test_sim_pose: missing workspace setup: $SETUP" >&2
    echo "test_sim_pose: build the workspace or set FINGER_WS_SETUP" >&2
    exit 2
fi
# shellcheck disable=SC1090
source "$SETUP" || exit
set -u

LOG=$(mktemp /tmp/finger-sim-pose.XXXXXX.log)
LAUNCH=""
cleanup() {
    if [ -n "$LAUNCH" ]; then
        kill -INT -- "-$LAUNCH" 2>/dev/null || kill -INT "$LAUNCH" 2>/dev/null
        for _ in 1 2 3 4 5 6 7 8 9 10; do
            kill -0 "$LAUNCH" 2>/dev/null || break
            sleep 0.3
        done
        if kill -0 "$LAUNCH" 2>/dev/null; then
            kill -TERM -- "-$LAUNCH" 2>/dev/null || kill -TERM "$LAUNCH" 2>/dev/null
            sleep 1
        fi
        if kill -0 "$LAUNCH" 2>/dev/null; then
            kill -KILL -- "-$LAUNCH" 2>/dev/null || kill -KILL "$LAUNCH" 2>/dev/null
        fi
        wait "$LAUNCH" 2>/dev/null
        LAUNCH=""
    fi
    rm -f "$LOG"
}
trap cleanup EXIT
trap 'cleanup; exit 130' INT TERM

LAUNCH_ARGS=(view_mode:=headless move_timeout_s:="$MOVE_TIMEOUT")
if [ -n "$RENDER3D" ]; then
    LAUNCH_ARGS+=(render3d:="$RENDER3D")
fi
echo "test_sim_pose: launch finger_bringup sim_control.launch.py ${LAUNCH_ARGS[*]}"
setsid ros2 launch finger_bringup sim_control.launch.py "${LAUNCH_ARGS[@]}" \
    >"$LOG" 2>&1 &
LAUNCH=$!

timeout --signal=INT --kill-after=5 120 \
    python3 "$HERE/test_sim_pose_control.py"
STATUS=$?

if [ "$STATUS" -ne 0 ]; then
    echo "---- sim_control.launch.py log (tail) ----" >&2
    tail -n 80 "$LOG" >&2
fi
rm -f "$LOG"
exit "$STATUS"
