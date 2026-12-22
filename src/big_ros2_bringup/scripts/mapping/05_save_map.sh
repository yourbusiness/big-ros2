#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash mapping/05_save_map.sh [--site=<id|路径>]
  bash mapping/05_save_map.sh [--site=<id|路径>] --list
  bash mapping/05_save_map.sh [--site=<id|路径>] --promote [时间戳]
  bash mapping/05_save_map.sh [--site=<id|路径>] --rollback <时间戳>
  bash mapping/05_save_map.sh --help

无参数：体检 → 等待 /map 更新 → 保存候选地图 → map_check（检查不过的候选移到 map/rejected/，不会被 --promote 选中）。
--list/--promote/--rollback 不查仿真、不跑体检，只做地图文件操作（仍需 site 配置校验通过）。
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

MODE=save; STAMP=''
while [ "$#" -gt 0 ]; do
  case "$1" in
    --list) MODE=list; shift ;;
    --promote) MODE=promote; shift ;;
    --rollback) MODE=rollback; shift ;;
    -*) big_fail "不认识的参数：$1"; exit 2 ;;
    *) STAMP="$1"; shift ;;
  esac
done
case "$MODE" in
  list) [ -z "$STAMP" ] || { big_fail '--list 不带时间戳'; exit 2; } ;;
  save) [ -z "$STAMP" ] || { big_fail "要转正请写 --promote $STAMP"; exit 2; } ;;
  rollback) [ -n "$STAMP" ] || { big_fail '--rollback 后面要跟备份时间戳'; exit 2; } ;;
esac

MAP_YAML="$(big_common_site_get map_yaml)"
MAP_NAME="$(big_common_site_get map_name)"
MAPS_DIR="$(dirname "$MAP_YAML")"

if [ "$MODE" != save ]; then
  ARGS=("$MODE" --maps-dir "$MAPS_DIR" --name "$MAP_NAME")
  case "$MODE" in
    promote) [ -n "$STAMP" ] && ARGS+=(--candidate "$STAMP") ;;
    rollback) ARGS+=(--to "$STAMP") ;;
  esac
  python3 -m big_ros2_mapping.map_promote "${ARGS[@]}"
  exit $?
fi

big_common_require_sim
big_common_require_no_driver '等它结束或停车退出后再存图'
big_step '存图前体检'
ros2 run big_ros2_ros preflight --site "$BIG_ROS2_SITE" \
  --check-set mapping --timeout "${BIG_ROS2_SAVE_CHECK_TIMEOUT:-30}" || {
  big_fail '体检没过，没有存图'; exit 1; }
STAMP="$(date +%Y%m%d_%H%M%S)"
CANDIDATE_DIR="$MAPS_DIR/candidates/$STAMP"
CANDIDATE="$CANDIDATE_DIR/$MAP_NAME"
printf '存候选地图：%s\n' "$CANDIDATE_DIR"
printf '等待 /map 更新（8 秒）…\n'
sleep 8
mkdir -p "$CANDIDATE_DIR"
ros2 run nav2_map_server map_saver_cli -f "$CANDIDATE" || {
  rm -f "$CANDIDATE.yaml" "$CANDIDATE.pgm"
  rmdir "$CANDIDATE_DIR" 2>/dev/null || true
  big_fail '保存失败：确认建图仍在运行且地图检查通过'; exit 1; }
python3 -m big_ros2_mapping.map_check "$CANDIDATE.yaml" --site "$BIG_ROS2_SITE" || {
  mkdir -p "$MAPS_DIR/rejected"
  if mv "$CANDIDATE_DIR" "$MAPS_DIR/rejected/$STAMP"; then
    big_fail "map_check 没通过，这张候选不能用（已移到 map/rejected/${STAMP}，不会被 --promote 选中）"
  else
    big_fail 'map_check 没通过，这张候选不能用'
    big_warn "移到 map/rejected/ 失败，候选仍在 candidates/${STAMP}：不要用不带时间戳的 --promote"
  fi
  exit 1; }
big_ok "候选地图已保存：$CANDIDATE_DIR"
printf '\n人工验收通过后转正：\n  bash %s --promote %s\n' "$0" "$STAMP"
