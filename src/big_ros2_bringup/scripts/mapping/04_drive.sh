#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash mapping/04_drive.sh [--site=<id|路径>] auto|inner|all|manual
  bash mapping/04_drive.sh --help

auto/inner 走 site 配置路线；all = auto + inner + manual；manual 使用方向键遥控。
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

CHOICE="${1:-}"
if [ "$#" -gt 1 ]; then big_fail "多余的参数：$2"; exit 2; fi
case "$CHOICE" in ''|auto|inner|all|manual) ;; *) big_fail "不认识的参数：$CHOICE"; exit 2 ;; esac
big_common_require_sim

drive_route() {
  local title="$1" route="$2"
  if [ -z "$route" ]; then
    big_fail "当前 site 没有配置这条路线：$title"; exit 1
  fi
  big_common_require_no_driver '等它结束，或先停车退出，再重跑 04_drive.sh'
  big_step "$title"
  python3 -m big_ros2_mapping.route_driver \
    --site "$BIG_ROS2_SITE" --route "$route" || { big_fail '自动路线没有跑完'; exit 1; }
}

drive_manual() {
  big_common_require_no_driver '先停车退出，再重跑 04_drive.sh'
  big_step '方向键遥控（按住才走，空格停车，Ctrl-C 退出）'
  exec ros2 run big_ros2_tools teleop_arrow --site "$BIG_ROS2_SITE"
}

if [ -z "$CHOICE" ]; then
  if [ ! -t 0 ]; then big_fail '没有给参数且不是终端：请指定 auto/inner/all/manual'; exit 2; fi
  printf '请选择走图方式：\n  1) auto\n  2) inner\n  3) all（auto + inner + manual）\n  4) manual\n  0) 退出\n'
  IFS= read -r -p '输入序号 [3]: ' CHOICE < /dev/tty || CHOICE=3
  case "${CHOICE:-3}" in
    1) CHOICE=auto ;; 2) CHOICE=inner ;; 3|'') CHOICE=all ;; 4) CHOICE=manual ;; 0) exit 0 ;;
    *) big_fail "不认识的序号：$CHOICE"; exit 2 ;;
  esac
fi
case "$CHOICE" in
  auto) drive_route '自动路线 auto' "$(big_common_site_get auto_route)" ;;
  inner) drive_route '自动路线 inner' "$(big_common_site_get inner_route)" ;;
  all)
    drive_route '自动路线 auto' "$(big_common_site_get auto_route)"
    drive_route '自动路线 inner' "$(big_common_site_get inner_route)"
    drive_manual ;;
  manual) drive_manual ;;
esac
