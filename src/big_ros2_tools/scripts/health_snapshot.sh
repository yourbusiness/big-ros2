#!/usr/bin/env bash
# Generic one-shot ROS 2 health snapshot; read-only, sends no commands.
# Usage: bash health_snapshot.sh [--duration=<秒>] [--lifecycle <node>]... [topic ...]
set -u

usage() {
  cat <<'EOF'
用法：
  bash health_snapshot.sh [--duration=<秒>] [--lifecycle <节点名>]... [topic ...]
  bash health_snapshot.sh --help

不加 topic 时不采样频率；生命周期节点通过 --lifecycle 显式传入。
EOF
}

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
  esac
done

DURATION=3
LIFECYCLE=()
TOPICS=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --duration=*) DURATION="${1#--duration=}"; shift ;;
    --duration)
      [ "$#" -ge 2 ] || { printf '%s\n' '--duration 缺少参数' >&2; exit 2; }
      DURATION="$2"; shift 2 ;;
    --lifecycle=*) LIFECYCLE+=("${1#--lifecycle=}"); shift ;;
    --lifecycle)
      [ "$#" -ge 2 ] || { printf '%s\n' '--lifecycle 缺少参数' >&2; exit 2; }
      LIFECYCLE+=("$2"); shift 2 ;;
    -*) printf '不认识的参数：%s\n' "$1" >&2; exit 2 ;;
    *) TOPICS+=("$1"); shift ;;
  esac
done

case "$DURATION" in
  ''|*[!0-9]*) printf '%s\n' '--duration 要填正整数秒' >&2; exit 2 ;;
esac
[ "$DURATION" -ge 1 ] || { printf '%s\n' '--duration 至少 1 秒' >&2; exit 2; }

if ! command -v ros2 >/dev/null 2>&1; then
  printf '%s\n' '找不到 ros2：请先 source ROS 2 和工作空间 setup' >&2
  exit 1
fi

echo '=== nodes ==='
ros2 node list 2>/dev/null | sort || true

echo
echo '=== lifecycle ==='
if [ "${#LIFECYCLE[@]}" -eq 0 ]; then
  echo '  （未通过 --lifecycle 指定节点）'
else
  for node in "${LIFECYCLE[@]}"; do
    printf '  %-24s ' "$node"
    ros2 lifecycle get "$node" 2>/dev/null || echo '(not running)'
  done
fi

echo
echo '=== topics ==='
ros2 topic list -t 2>/dev/null | sort || true

if [ "${#LIFECYCLE[@]}" -gt 0 ]; then
  echo
  echo '=== use_sim_time ==='
  for node in "${LIFECYCLE[@]}"; do
    printf '  %-24s ' "$node"
    ros2 param get "$node" use_sim_time 2>/dev/null || echo '(not running)'
  done
fi

if [ "${#TOPICS[@]}" -gt 0 ]; then
  echo
  echo '=== rates ==='
  for topic in "${TOPICS[@]}"; do
    log="$(mktemp "${TMPDIR:-/tmp}/big_ros2_health_hz.XXXXXX")"
    ros2 topic hz "$topic" >"$log" 2>&1 &
    pid=$!
    sleep "$DURATION"
    kill "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
    line="$(grep -E 'average rate' "$log" | tail -n 1)"
    if [ -n "$line" ]; then
      printf '  %-24s %s\n' "$topic" "$line"
    else
      printf '  %-24s (no data in %ss)\n' "$topic" "$DURATION"
    fi
    rm -f "$log"
  done
fi
