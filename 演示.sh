#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
case "${1:-eight}" in
    eight) sites=station-eight.csv ;;
    obstacle) sites=station-obstacle-showcase.csv ;;
    *) echo "用法：bash 演示.sh [eight|obstacle] [oath|oath_scarcity|dijkstra_nearest|euclid_nearest]" >&2; exit 2 ;;
esac
map=practice/results/oath-station-roadmap-aligned/occupancy.npz
if [[ ! -f "$map" ]]; then
    echo "请先按 practice/oath/README.md 生成对齐地图快照 $map" >&2
    exit 1
fi
mode="${2:-oath}"
case "$mode" in
    oath|oath_scarcity|dijkstra_nearest|euclid_nearest) ;;
    *) echo "不支持的模式: $mode" >&2; exit 2 ;;
esac
if [[ "$(podman inspect --format '{{.State.Running}}' rb-fleet 2>/dev/null || true)" == true ]]; then
    echo "已有双车实验在运行。请先在原终端结束它，再启动演示。"
    exit 1
fi
out="practice/results/老师演示-$(date +%Y%m%d-%H%M%S)"
echo "正在启动变电站。请保持终端打开，等地图出现，两台车会自动出发。"
v="$(realpath ../references/oath-env)/bin/python"
rc=0
"$v" -u practice/oath/measure_amcl.py --demo --mode "$mode" --sites "practice/oath/fixtures/$sites" \
    --map "$map" --timeout 600 --nav-timeout 600 --out "$out" || rc=$?
if [[ -d "$out/samples" ]]; then
    echo "本轮照片和激光点云保存在 $PWD/$out/samples"
    xdg-open "$out/samples" >/dev/null 2>&1 &
fi
exit "$rc"
