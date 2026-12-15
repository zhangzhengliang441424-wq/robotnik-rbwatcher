#!/usr/bin/env bash
# Host-only tools. No ROS container is started and no physical device is selected by default.
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")/../.." && pwd)
host="$root/practice/oath"
python="${OATH_PYTHON:-$root/.run/oath-env/bin/python}"
upstream="${OATH_UPSTREAM:-$root/.run/oath}"
[[ -x "$python" ]] || { echo '请先运行 bash robotnik.sh oath-setup，软件在环另加 --sitl。' >&2; exit 1; }
action=$1
shift
run="$root/practice/results/$action-$(date -u +%Y%m%dT%H%M%S)-$$"
case "$action" in
    algorithm) exec "$python" "$host/program.py" "$@" ;;
    air-status) exec "$python" "$host/companion.py" status "$@" ;;
    air-field) exec "$python" "$host/companion.py" field --upstream "$upstream" --out "$run" "$@" ;;
    air-demo) exec "$python" "$host/demo.py" --upstream "$upstream" --out "$run" \
        --px4-sitl "${OATH_PX4_BUILD:-$root/.run/PX4-Autopilot/build/px4_sitl_default}" "$@" ;;
    oath-test) exec bash "$host/tests/run.sh" "$python" "$upstream" "$run" "$@" ;;
    *) echo "Unknown experiment command $action" >&2; exit 2 ;;
esac
