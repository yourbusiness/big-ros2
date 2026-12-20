#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash patrol/02_run_patrol.sh [--site=<id|路径>] [--output-dir=DIR] [--skip-precheck]
  bash patrol/02_run_patrol.sh --help

先做 patrol 体检（可跳过），然后启动 big_patrol_client 跑完整巡检。
EOF
)
for arg in "$@"; do case "$arg" in -h|--help) printf '%s\n' "$BIG_USAGE"; exit 0 ;; esac; done
SITE=''; ARGS=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --site=*) SITE="${1#--site=}"; shift ;;
    --site) SITE="${2:-}"; shift 2 ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
[ -n "$SITE" ] && export BIG_ROS2_SITE="$SITE"
big_common_need=patrol
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../_common.sh"
set -- ${ARGS[@]+"${ARGS[@]}"}

PRECHECK=1; OUTPUT_DIR=''
for arg in "$@"; do
  case "$arg" in
    --skip-precheck) PRECHECK=0 ;;
    --output-dir=*) OUTPUT_DIR="${arg#--output-dir=}" ;;
    *) big_fail "不认识的参数：$arg"; exit 2 ;;
  esac
done
big_common_require_sim
big_common_matching_processes "$BIG_PATROL_CLIENT_PATTERN"
if [ -n "${BIG_PROCESS_LINES:-}" ]; then
  big_fail '已经有一个巡检客户端在运行（PID 命令行）：'
  big_common_print_processes | sed 's/^/         /'
  exit 1
fi
if [ "$PRECHECK" -eq 1 ]; then
  big_step '巡检前体检'
  ros2 run big_ros2_ros preflight --site "$BIG_ROS2_SITE" \
    --check-set patrol --timeout 30 || { big_fail '巡检体检未通过'; exit 1; }
else
  big_warn '按 --skip-precheck 跳过巡检前体检'
fi
if [ -n "$OUTPUT_DIR" ]; then
  exec ros2 run big_ros2_patrol big_patrol_client --site "$BIG_ROS2_SITE" \
    --ros-args -p "output_dir:=$OUTPUT_DIR"
fi
exec ros2 run big_ros2_patrol big_patrol_client --site "$BIG_ROS2_SITE"
