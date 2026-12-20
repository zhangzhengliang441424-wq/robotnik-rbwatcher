#!/usr/bin/env bash
# Independent of Podman/Docker. Never update an existing full author or PX4 checkout.
set -euo pipefail
cd -- "$(dirname -- "$0")/../.."
case "${1:-}" in ""|--sitl) ;; *) echo "Usage: bash robotnik.sh oath-setup [--sitl]" >&2; exit 2 ;; esac
mkdir -p .run
env_dir=.run/oath-env
[[ -x "$env_dir/bin/python" ]] || python3 -m venv "$env_dir"
"$env_dir/bin/python" -m pip install -r practice/oath/requirements-live.txt
"$env_dir/bin/python" practice/oath/prepare_station.py
if [[ "${1:-}" == --sitl ]]; then
    # A separate build environment keeps the PX4 toolchain out of the inspection solver.
    px4=.run/PX4-Autopilot
    read -r commit < practice/oath/px4-revisions.txt
    [[ -d "$px4" ]] || git clone --branch v1.16.2 --depth 1 https://github.com/PX4/PX4-Autopilot.git "$px4"
    if [[ "$(git -C "$px4" rev-parse HEAD)" != "$commit" ]] || ! git -C "$px4" diff --quiet HEAD; then
        echo "Expected a clean PX4 v1.16.2 checkout in $px4" >&2
        exit 1
    fi
    [[ -x .run/px4-env/bin/python ]] || python3 -m venv .run/px4-env
    source .run/px4-env/bin/activate
    python -m pip install 'cmake==3.31.6' ninja -r "$px4/Tools/setup/requirements.txt"
    make -C "$px4" -j"${OATH_BUILD_JOBS:-2}" px4_sitl_default
fi
