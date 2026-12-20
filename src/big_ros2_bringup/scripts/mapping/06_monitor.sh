#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash mapping/06_monitor.sh [--site=<id|路径>] [snapshot|services|live|pose] [--interval=秒]
  bash mapping/06_monitor.sh --help

只读监控：健康快照、节点/话题/服务列表、位姿与速度（实时或一次性）。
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

MODE=snapshot; INTERVAL=2
for arg in "$@"; do
  case "$arg" in
    snapshot|services|live|pose) MODE="$arg" ;;
    --interval=*) INTERVAL="${arg#--interval=}" ;;
    *) big_fail "不认识的参数：$arg"; exit 2 ;;
  esac
done
case "$INTERVAL" in ''|*[!0-9]*) big_fail '--interval 要填正整数'; exit 2 ;; esac
[ "$INTERVAL" -ge 1 ] || { big_fail '--interval 至少 1 秒'; exit 2; }
TOPIC_ODOM="$(big_common_site_get profile.topics.odom)"

print_pose() {
  python3 -m big_ros2_ros.odom_snapshot "$TOPIC_ODOM"
}

case "$MODE" in
  snapshot)
    snapshot_script="$(big_common_tools_script health_snapshot.sh)" || exit 1
    T_SCAN="$(big_common_site_get profile.topics.scan)"
    T_JOINTS="$(big_common_site_get profile.topics.joints)"
    T_CLOCK="$(big_common_site_get profile.topics.clock)"
    T_CMD_VEL="$(big_common_site_get profile.topics.cmd_vel)"
    REQUIRE_CLOCK="$(big_common_site_get profile.sensors.require_clock)"
    SNAPSHOT_TOPICS=("$T_SCAN" "$TOPIC_ODOM" /tf /map)
    if [ "$REQUIRE_CLOCK" != "false" ]; then SNAPSHOT_TOPICS+=("$T_CLOCK"); fi
    if [ -n "$T_CMD_VEL" ]; then SNAPSHOT_TOPICS+=("$T_CMD_VEL"); fi
    if [ -n "$T_JOINTS" ]; then SNAPSHOT_TOPICS+=("$T_JOINTS"); fi
    printf '=== 健康快照 ===\n'
    bash "$snapshot_script" "${SNAPSHOT_TOPICS[@]}"
    printf '\n=== 机器人 ===\n'; print_pose ;;
  services)
    printf '=== 节点 ===\n'; ros2 node list
    printf '\n=== 话题 ===\n'; ros2 topic list -t
    printf '\n=== 服务 ===\n'; ros2 service list -t ;;
  pose) print_pose ;;
  live)
    trap 'printf "\n监控已退出\n"; exit 0' INT TERM
    while true; do
      printf '[%s]  ' "$(date +%H:%M:%S)"; print_pose; sleep "$INTERVAL"
    done ;;
esac
