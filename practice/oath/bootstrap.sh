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
    exec bash practice/drone/setup_sitl.sh
fi
