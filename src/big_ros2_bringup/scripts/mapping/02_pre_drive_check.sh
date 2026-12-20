#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash mapping/02_pre_drive_check.sh [--site=<id|路径>] [--timeout <秒>] [--verbose]
  bash mapping/02_pre_drive_check.sh --help

建图前体检：轮询等待所有 mapping 检查项通过，超时返回 1。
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
big_common_need=mapping
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../_common.sh"
set -- ${ARGS[@]+"${ARGS[@]}"}

TIMEOUT=90; VERBOSE=0
while [ "$#" -gt 0 ]; do
  case "$1" in
    --verbose) VERBOSE=1; shift ;;
    --timeout) TIMEOUT="${2:-}"; shift 2 ;;
    --timeout=*) TIMEOUT="${1#--timeout=}"; shift ;;
    *) big_fail "不认识的参数：$1"; exit 2 ;;
  esac
done
case "$TIMEOUT" in ''|*[!0-9.]*) big_fail "--timeout 要填秒数"; exit 2 ;; esac
if [ "$VERBOSE" -eq 1 ]; then
  big_step '健康快照（只读）'
  snapshot_script="$(big_common_tools_script health_snapshot.sh)" || exit 1
  T_SCAN="$(big_common_site_get profile.topics.scan)"
  T_ODOM="$(big_common_site_get profile.topics.odom)"
  T_JOINTS="$(big_common_site_get profile.topics.joints)"
  T_CLOCK="$(big_common_site_get profile.topics.clock)"
  REQUIRE_CLOCK="$(big_common_site_get profile.sensors.require_clock)"
  SNAPSHOT_TOPICS=("$T_SCAN" "$T_ODOM" /tf)
  if [ "$REQUIRE_CLOCK" != "false" ]; then SNAPSHOT_TOPICS+=("$T_CLOCK"); fi
  SNAPSHOT_TOPICS+=(/map)
  if [ -n "$T_JOINTS" ]; then SNAPSHOT_TOPICS+=("$T_JOINTS"); fi
  bash "$snapshot_script" "${SNAPSHOT_TOPICS[@]}"
fi
exec ros2 run big_ros2_ros preflight --site "$BIG_ROS2_SITE" \
  --check-set mapping --timeout "$TIMEOUT"
