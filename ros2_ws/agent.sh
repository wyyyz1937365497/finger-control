#!/usr/bin/env bash
# micro-ROS agent control for the ESP32 firmware.
#
#   ./agent.sh start    # UDP 8888 on the host network
#   ./agent.sh stop
#   ./agent.sh status   # prints the container state and recent lines
#
# The firmware dials the workstation's LAN address on the dedicated router.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
COMPOSE="docker compose -f $HERE/docker-compose.yml"
case "${1:-status}" in
    start)
        $COMPOSE up -d agent
        $COMPOSE logs --tail 20 agent
        ;;
    stop)
        $COMPOSE stop agent
        ;;
    status)
        $COMPOSE ps agent
        $COMPOSE logs --tail 20 agent 2>/dev/null || true
        ;;
    *)
        echo "usage: $0 {start|stop|status}" >&2
        exit 2
        ;;
esac
