#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
if [[ "$(podman inspect --format '{{.State.Running}}' rb-fleet 2>/dev/null || true)" == true ]]; then
    echo "已有双车实验在运行。请先在原终端结束它，再启动演示。"
    exit 1
fi
out="practice/results/老师演示-$(date +%Y%m%d-%H%M%S)"
echo "正在启动变电站。请保持终端打开，等地图出现，两台车会自动出发。"
v="$(realpath ../references/oath-env)/bin/python"
rc=0
"$v" -u practice/oath/measure_amcl.py --demo --sites practice/oath/fixtures/station-eight.csv \
    --map practice/results/oath-stage2-eight/occupancy.npz --out "$out" || rc=$?
if [[ -d "$out/samples" ]]; then
    echo "本轮照片和激光点云保存在 $PWD/$out/samples"
    xdg-open "$out/samples" >/dev/null 2>&1 &
fi
exit "$rc"
