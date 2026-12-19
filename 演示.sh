#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
case "${1:-eight}" in
    eight) sites=station-eight.csv ;;
    obstacle) sites=station-obstacle-showcase.csv ;;
    *) echo "用法：bash 演示.sh [eight|obstacle] [oath|oath_scarcity|dijkstra_nearest|euclid_nearest]" >&2; exit 2 ;;
esac
mode="${2:-oath}"
case "$mode" in
    oath|oath_scarcity|dijkstra_nearest|euclid_nearest) ;;
    *) echo "不支持的模式: $mode" >&2; exit 2 ;;
esac
v="${OATH_PYTHON:-.run/oath-env/bin/python}"
if [[ -z "${OATH_PYTHON:-}" && ! -x "$v" ]]; then
    v=../references/oath-env/bin/python
fi
if [[ ! -x "$v" ]]; then
    echo "未找到 Python 环境，请先运行 bash robotnik.sh oath-setup。" >&2
    exit 1
fi
out="practice/results/老师演示-$(date +%Y%m%d-%H%M%S)"
echo "正在启动变电站。请保持终端打开，等地图出现，两台车会自动出发。"
rc=0
"$v" -u practice/oath/measure_amcl.py --demo --mode "$mode" --sites "practice/oath/fixtures/$sites" \
    --timeout 1200 --nav-timeout 600 --out "$out" || rc=$?
if [[ -d "$out/samples" ]]; then
    echo "本轮照片和激光点云保存在 $PWD/$out/samples"
    if command -v xdg-open >/dev/null; then xdg-open "$out/samples" >/dev/null 2>&1 & fi
fi
exit "$rc"
