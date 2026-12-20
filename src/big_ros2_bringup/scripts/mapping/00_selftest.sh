#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash mapping/00_selftest.sh [--site=<id|路径>] [--no-build]
  bash mapping/00_selftest.sh --help

步骤：残留进程检查 → 构建与测试（源码树存在时）→ launch 参数与安装产物 → site 自带测试。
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

DO_BUILD=1
for arg in "$@"; do
  case "$arg" in
    --no-build) DO_BUILD=0 ;;
    *) big_fail "不认识的参数：$arg"; printf '%s\n' "$BIG_USAGE" >&2; exit 2 ;;
  esac
done

big_step '1/4 残留进程检查'
big_common_require_no_leftovers
big_ok '没有上一轮留下的进程'

if [ "$DO_BUILD" -eq 1 ]; then
  big_step '2/4 构建与测试'
  if [ -d "$BIG_ROS2_WS_ROOT/src" ]; then
    (cd "$BIG_ROS2_WS_ROOT" && colcon build --symlink-install) || {
      big_fail '框架构建失败'; exit 1; }
    if [ -n "${BIG_ROS2_EXT_WS:-}" ] && [ -d "$BIG_ROS2_EXT_WS/src" ]; then
      (cd "$BIG_ROS2_EXT_WS" && colcon build --symlink-install) || {
        big_fail '扩展构建失败'; exit 1; }
    fi
    big_common_source_safe "$BIG_ROS2_WS_ROOT/install/setup.bash" || {
      big_fail 'source 框架 setup 失败'; exit 1; }
    if [ -n "${BIG_ROS2_EXT_WS:-}" ] && [ -f "$BIG_ROS2_EXT_WS/install/setup.bash" ]; then
      big_common_source_safe "$BIG_ROS2_EXT_WS/install/setup.bash" || {
        big_fail 'source 扩展 setup 失败'; exit 1; }
    fi
    (cd "$BIG_ROS2_WS_ROOT" && colcon test && colcon test-result --verbose) || {
      big_fail '框架测试失败'; exit 1; }
    if [ -n "${BIG_ROS2_EXT_WS:-}" ] && [ -d "$BIG_ROS2_EXT_WS/src" ]; then
      (cd "$BIG_ROS2_EXT_WS" && colcon test && colcon test-result --verbose) || {
        big_fail '扩展测试失败'; exit 1; }
    fi
  else
    big_ok 'install-only：未找到源码树，跳过构建与测试'
  fi
else
  big_ok '按 --no-build 跳过构建与测试'
fi

big_step '3/4 launch 参数与安装产物'
ros2 launch big_ros2_bringup mapping.launch.py --show-args >/dev/null || {
  big_fail 'mapping.launch.py --show-args 失败'; exit 1; }
adapter_pkg="$(big_common_site_get adapter_launch_package)"
adapter_file="$(big_common_site_get adapter_launch_file)"
ros2 launch "$adapter_pkg" "$adapter_file" --show-args >/dev/null || {
  big_fail "适配器 launch $adapter_pkg/$adapter_file --show-args 失败"; exit 1; }
SHARE="$BIG_ROS2_WS_ROOT/install/big_ros2_bringup/share/big_ros2_bringup/scripts"
for rel in mapping/00_selftest.sh mapping/01_start.sh mapping/02_pre_drive_check.sh \
  mapping/03_record_bag.sh mapping/04_drive.sh mapping/05_save_map.sh \
  mapping/06_monitor.sh mapping/07_cleanup.sh \
  patrol/00_selftest.sh patrol/01_start.sh patrol/02_run_patrol.sh \
  patrol/03_monitor.sh patrol/04_record_bag.sh patrol/05_cleanup.sh; do
  if [ ! -x "$SHARE/$rel" ]; then
    big_fail "缺少可执行脚本 $rel"; exit 1
  fi
done
big_ok 'launch 参数和安装脚本齐全'

big_step '4/4 场地测试'
site_dir="$(big_common_site_get site_dir)"
if [ -d "$site_dir/tests" ]; then
  python3 -m pytest "$site_dir/tests" -q -p no:cacheprovider || {
    big_fail '场地测试失败'; exit 1; }
else
  big_ok '该 site 没有自带测试'
fi
printf '\n'
big_ok '自测通过'
