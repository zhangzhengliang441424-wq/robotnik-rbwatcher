#!/usr/bin/env bash
# Independent of Podman/Docker. Default setup is map-only (no upstream OATH checkout required).
# Never update an existing full author or PX4 checkout.
set -euo pipefail
cd -- "$(dirname -- "$0")/../.."
case "${1:-}" in ""|--sitl|--map-only|--with-oath-upstream) ;; *) echo "Usage: bash robotnik.sh oath-setup [--map-only|--with-oath-upstream|--sitl]" >&2; exit 2 ;; esac
mkdir -p .run
env_dir=.run/oath-env
[[ -x "$env_dir/bin/python" ]] || python3 -m venv "$env_dir"
pip_args=(-r practice/oath/requirements-live.txt)
if "$env_dir/bin/python" -c 'import sys; raise SystemExit(0 if sys.version_info[:2] == (3, 12) else 1)'; then
    pip_args+=(-c docs/results/verification/constraints-py312.txt)
fi
"$env_dir/bin/python" -m pip install "${pip_args[@]}"
if [[ "${1:-}" == --with-oath-upstream ]]; then
    exec "$env_dir/bin/python" practice/oath/prepare_station.py
fi
"$env_dir/bin/python" practice/oath/prepare_station.py --map-only
if [[ "${1:-}" == --sitl ]]; then
    exec bash practice/drone/setup_sitl.sh
fi
