#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash patrol/03_monitor.sh [--site=<id|路径>] [--interval=秒]
  bash patrol/03_monitor.sh --help

只读巡检监控：打印巡检事件与定时位姿，Ctrl-C 退出。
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

exec ros2 run big_ros2_patrol big_patrol_monitor --site "$BIG_ROS2_SITE" "$@"
