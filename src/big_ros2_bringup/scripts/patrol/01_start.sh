#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash patrol/01_start.sh [--site=<id|路径>] [--headless] [--no-rviz] [-- <launch 参数>]
  bash patrol/01_start.sh --help

启动适配器 + 导航层 + 巡检体检 + 可选 RViz；前台运行，Ctrl-C 停止。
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

HEADLESS=false; USE_RVIZ=true; PASS=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --headless) HEADLESS=true; shift ;;
    --no-rviz) USE_RVIZ=false; shift ;;
    --) shift; PASS=("$@"); break ;;
    *) big_fail "不认识的参数：$1"; printf '%s\n' "$BIG_USAGE" >&2; exit 2 ;;
  esac
done
big_common_require_no_leftovers
exec ros2 launch big_ros2_bringup patrol.launch.py \
  "headless:=$HEADLESS" "use_rviz:=$USE_RVIZ" ${PASS[@]+"${PASS[@]}"}
