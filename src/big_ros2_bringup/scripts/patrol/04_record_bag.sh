#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash patrol/04_record_bag.sh [--site=<id|路径>] [--with-camera] [--name=<标签>]
  bash patrol/04_record_bag.sh --help

录巡检相关话题；Ctrl-C 停止后检查必备话题消息数。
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

WITH_CAMERA=0; LABEL=''
for arg in "$@"; do
  case "$arg" in
    --with-camera) WITH_CAMERA=1 ;;
    --name=*) LABEL="${arg#--name=}" ;;
    *) big_fail "不认识的参数：$arg"; exit 2 ;;
  esac
done
big_common_require_sim
SITE_NAME="$(big_common_site_get site_name)"
T_SCAN="$(big_common_site_get profile.topics.scan)"
T_ODOM="$(big_common_site_get profile.topics.odom)"
T_JOINTS="$(big_common_site_get profile.topics.joints)"
T_CLOCK="$(big_common_site_get profile.topics.clock)"
T_CAMERA="$(big_common_site_get profile.topics.camera)"
T_CMD_VEL="$(big_common_site_get profile.topics.cmd_vel)"
REQUIRE_CLOCK="$(big_common_site_get profile.sensors.require_clock)"
BAGS_DIR="${BIG_ROS2_OUTPUT_ROOT}/bags"
mkdir -p "$BAGS_DIR"
BAG="$BAGS_DIR/${SITE_NAME}_patrol${LABEL:+_$LABEL}_$(date +%Y%m%d_%H%M%S)"
REQUIRED_TOPICS="$T_SCAN $T_ODOM /tf /amcl_pose /patrol/event"
OPTIONAL_TOPICS="/tf_static /map $T_CMD_VEL $T_JOINTS /plan"
if [ "$REQUIRE_CLOCK" != "false" ]; then OPTIONAL_TOPICS="$T_CLOCK $OPTIONAL_TOPICS"; fi
if [ "$WITH_CAMERA" -eq 1 ] && [ -n "$T_CAMERA" ]; then
  REQUIRED_TOPICS="$REQUIRED_TOPICS $T_CAMERA"
fi
INFO_FILE="$(mktemp "${TMPDIR:-/tmp}/big_ros2_bag_info.XXXXXX")"
bag_count() {
  awk -F'Count: ' -v topic="Topic: $1 |" 'index($0, topic) && NF > 1 { gsub(/[^0-9]/, "", $2); print $2 }' "$INFO_FILE"
}
on_exit() {
  local topic count failed=0
  printf '\n==> 检查 bag\n'
  if ! ros2 bag info "$BAG" >"$INFO_FILE" 2>&1; then
    cat "$INFO_FILE"; rm -f "$INFO_FILE"
    big_fail 'ros2 bag info 读不出这个 bag'; exit 1
  fi
  for topic in $REQUIRED_TOPICS; do
    count="$(bag_count "$topic")"
    if [ "${count:-0}" -gt 0 ] 2>/dev/null; then
      big_ok "$topic 录到 $count 条"
    else
      big_fail "$topic 一条都没录到"; failed=1
    fi
  done
  for topic in $OPTIONAL_TOPICS; do
    count="$(bag_count "$topic")"
    if [ "${count:-0}" -gt 0 ] 2>/dev/null; then
      printf '  [信息] %s 录到 %s 条\n' "$topic" "$count"
    else
      big_warn "$topic 一条都没录到"
    fi
  done
  rm -f "$INFO_FILE"
  [ "$failed" -eq 0 ] && big_ok "bag 可用：$BAG" || { big_fail 'bag 不完整'; exit 1; }
}
trap on_exit EXIT
printf '录包：%s\n' "$BAG"
ros2 bag record -o "$BAG" --topics $REQUIRED_TOPICS $OPTIONAL_TOPICS
