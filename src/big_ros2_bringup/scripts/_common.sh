# Shared bash helpers for big_ros2 entry scripts. Source only; do not execute directly.
# Compatible with macOS bash 3.2.

_big_ros2_detect_workspace_root() {
  local scripts_dir pkg_dir derived expected preset preset_norm
  scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  pkg_dir="$(dirname "$scripts_dir")"
  if [ "$(basename "$pkg_dir")" = "big_ros2_bringup" ] && \
     [ "$(basename "$(dirname "$pkg_dir")")" = "src" ] && \
     [ -f "$pkg_dir/package.xml" ]; then
    derived="$(cd "$pkg_dir/../.." && pwd)"
  else
    derived="$(cd "$scripts_dir/../../../../.." && pwd)"
    expected="$derived/install/big_ros2_bringup/share/big_ros2_bringup/scripts"
    if [ ! -d "$expected" ] || \
       [ "$(cd "$expected" && pwd -P)" != "$(cd "$scripts_dir" && pwd -P)" ]; then
      printf '错误：无法从 %s 推导工作空间根：只支持默认的 isolated install 布局或源码树布局，请先构建并 source 对应工作空间\n' "$scripts_dir" >&2
      return 1
    fi
  fi
  preset="${BIG_ROS2_WS_ROOT:-}"
  if [ -n "$preset" ]; then
    preset_norm="$(cd "$preset" 2>/dev/null && pwd || printf '%s' "$preset")"
    if [ "$preset_norm" != "$derived" ]; then
      printf '警告：预设 BIG_ROS2_WS_ROOT=%s 与脚本推导值 %s 不一致，改用 %s\n' \
        "$preset" "$derived" "$derived" >&2
    fi
  fi
  BIG_ROS2_SCRIPTS_DIR="$scripts_dir"
  BIG_ROS2_WS_ROOT="$derived"
  export BIG_ROS2_SCRIPTS_DIR BIG_ROS2_WS_ROOT
  if [ -z "${BIG_ROS2_EXT_WS:-}" ] && \
     [ -d "$BIG_ROS2_WS_ROOT/../big-ros2-extensions/install" ]; then
    BIG_ROS2_EXT_WS="$(cd "$BIG_ROS2_WS_ROOT/../big-ros2-extensions" && pwd)"
    export BIG_ROS2_EXT_WS
  fi
  return 0
}

big_ok()   { printf '  [OK]   %s\n' "$*"; }
big_warn() { printf '  [WARN] %s\n' "$*"; }
big_fail() { printf '  [FAIL] %s\n' "$*" >&2; }
big_step() { printf '\n==> %s\n' "$*"; }

_big_ros2_cli_pythonpath() {
  local ws="$1" path='' dir
  for dir in "$ws"/install/big_ros2_core/lib/python*/site-packages; do
    if [ -d "$dir" ]; then
      path="${path:+$path:}$dir"
    fi
  done
  for dir in "$ws/build/big_ros2_core" "$ws/src/big_ros2_core"; do
    if [ -f "$dir/big_ros2_core/__init__.py" ]; then
      path="${path:+$path:}$dir"
    fi
  done
  printf '%s' "$path"
}

_big_ros2_site_cli() {
  local cli_path
  cli_path="$(_big_ros2_cli_pythonpath "$BIG_ROS2_WS_ROOT")"
  PYTHONPATH="${cli_path}${PYTHONPATH:+:$PYTHONPATH}" \
    "${BIG_ROS2_PYTHON:-python3}" -m big_ros2_core.site_cli "$@"
}

big_common_source_safe() {
  local nounset=0 status=0
  case $- in *u*) nounset=1 ;; esac
  set +u
  # shellcheck disable=SC1090
  source "$1" || status=$?
  if [ "$nounset" -eq 1 ]; then set -u; fi
  return "$status"
}

big_common_init() {
  BIG_ROS2_OUTPUT_ROOT="${BIG_ROS2_OUTPUT_ROOT:-$BIG_ROS2_WS_ROOT}"
  export BIG_ROS2_OUTPUT_ROOT
  local out='' cli_path
  cli_path="$(_big_ros2_cli_pythonpath "$BIG_ROS2_WS_ROOT")"
  if [ -z "$cli_path" ]; then
    big_fail "找不到 big_ros2_core：先在 $BIG_ROS2_WS_ROOT 执行 colcon build --symlink-install"
    return 1
  fi
  if [ -n "${BIG_ROS2_SITE:-}" ]; then
    out="$(_big_ros2_site_cli bootstrap --site "$BIG_ROS2_SITE" \
      --workspace-root "$BIG_ROS2_WS_ROOT" --format shell)" || {
      big_fail 'site 解析失败：检查 --site 或 BIG_ROS2_SITE'
      return 1
    }
  else
    out="$(_big_ros2_site_cli bootstrap \
      --workspace-root "$BIG_ROS2_WS_ROOT" --format shell)" || {
      big_fail 'site 解析失败：检查 --site 或 BIG_ROS2_SITE'
      return 1
    }
  fi
  eval "$out"
  export BIG_ROS2_SITE BIG_ROS2_SITE_DIR BIG_ROS2_RUNTIME_ENV BIG_ROS2_RUNTIME_PATTERN
  if [ -n "${BIG_ROS2_RUNTIME_ENV:-}" ]; then
    big_common_source_safe "$BIG_ROS2_RUNTIME_ENV" || {
      big_fail "加载运行环境失败：$BIG_ROS2_RUNTIME_ENV"
      return 1
    }
  fi
  _big_ros2_site_cli validate --site "$BIG_ROS2_SITE" \
    --workspace-root "$BIG_ROS2_WS_ROOT" --need "${big_common_need:-patrol}" || {
    big_fail "site 校验失败（need=${big_common_need:-patrol}）"
    return 1
  }
  return 0
}

big_common_site_get() {
  _big_ros2_site_cli get --site "${BIG_ROS2_SITE:-}" \
    --workspace-root "$BIG_ROS2_WS_ROOT" "$1"
}

big_common_tools_script() {
  local path="$BIG_ROS2_WS_ROOT/install/big_ros2_tools/share/big_ros2_tools/scripts/$1"
  if [ ! -f "$path" ]; then
    big_fail "找不到工具脚本：${path}（先构建 big_ros2_tools）"
    return 1
  fi
  printf '%s' "$path"
}

# 残留进程按命令行匹配。框架自己的可执行文件写安装路径（lib/<pkg>/<exe>）或带 python 解释器的 -m 模块名：
# 裸名字（teleop_arrow、big_ros2_ros/preflight …）会误伤在源码树上工作的编辑器、git、rg 和 pytest。
# 第三方可执行文件同样锚定子命令/路径或尾随参数特征（ros2 launch 带空格、gz sim -、lib/slam_toolbox/ 等），
# 降低把 rg -n "gz sim" 这类搜索命令误判成残留的概率；适配器后台模块按通用的 *adapter.<module> 匹配。
# 测试替身与本脚本自身/祖先进程由 big_common_matching_processes 排除。
BIG_LEFTOVER_PATTERN='ros2 launch |lib/ros_gz_(sim|bridge)/|ros2 bag record|gz sim -|lib/slam_toolbox/|lib/rviz2/rviz2|rviz2 -d|lib/robot_state_publisher/|nav2_map_server/map_server|nav2_map_server/map_saver_cli|nav2_amcl/amcl|nav2_controller/controller_server|nav2_smoother/smoother_server|nav2_planner/planner_server|nav2_route/route_server|nav2_behaviors/behavior_server|nav2_velocity_smoother/velocity_smoother|nav2_collision_monitor/collision_monitor|nav2_bt_navigator/bt_navigator|nav2_waypoint_follower/waypoint_follower|opennav_docking/opennav_docking|nav2_lifecycle_manager/lifecycle_manager|lib/big_ros2_patrol/big_patrol_|lib/big_ros2_ros/preflight|python[0-9.]* -m big_ros2_mapping\.(route_driver|map_check|map_promote)|python[0-9.]* -m [A-Za-z0-9_]*adapter\.[A-Za-z0-9_]+|lib/big_ros2_tools/teleop_arrow'
BIG_DRIVER_PATTERN='python[0-9.]* -m big_ros2_mapping\.route_driver|lib/big_ros2_tools/teleop_arrow'
BIG_PATROL_CLIENT_PATTERN='lib/big_ros2_patrol/big_patrol_client'

big_common_matching_processes() {
  local pattern="$1" line pid ppid ancestors=' '
  pid=$$
  ancestors=" $$ "
  while [ "$pid" -gt 1 ]; do
    ppid="$(ps -o ppid= -p "$pid" 2>/dev/null | tr -d '[:space:]' || true)"
    case "$ancestors" in *" $ppid "*) break ;; esac
    [ -n "$ppid" ] || break
    ancestors="$ancestors$ppid "
    pid="$ppid"
  done
  BIG_PROCESS_LINES=''
  while IFS= read -r line; do
    [ -n "$line" ] || continue
    pid="${line%%[[:space:]]*}"
    case "$ancestors" in *" $pid "*) continue ;; esac
    BIG_PROCESS_LINES="${BIG_PROCESS_LINES}${line}"$'\n'
  done < <(pgrep -fl "$pattern" 2>/dev/null || true)
  return 0
}

big_common_list_leftovers() {
  big_common_matching_processes "$BIG_LEFTOVER_PATTERN"
}

big_common_print_processes() {
  if [ -n "${BIG_PROCESS_LINES:-}" ]; then
    printf '%s\n' "$BIG_PROCESS_LINES"
  fi
  return 0
}

big_common_require_no_leftovers() {
  big_common_list_leftovers
  if [ -n "${BIG_PROCESS_LINES:-}" ]; then
    big_fail '上一轮的进程还在（PID 命令行）：'
    big_common_print_processes | sed 's/^/         /'
    big_fail '先停掉再继续：'
    big_fail "  bash $BIG_ROS2_SCRIPTS_DIR/mapping/07_cleanup.sh --kill（或 $BIG_ROS2_SCRIPTS_DIR/patrol/05_cleanup.sh --kill）"
    return 1
  fi
  return 0
}

big_common_require_sim() {
  local pattern="${BIG_ROS2_RUNTIME_PATTERN:-}"
  if [ -z "$pattern" ]; then
    return 0
  fi
  big_common_matching_processes "$pattern"
  if [ -z "$BIG_PROCESS_LINES" ]; then
    big_fail "仿真/运行环境没在跑（需要匹配 ${pattern}）"
    return 1
  fi
  return 0
}

big_common_require_no_driver() {
  big_common_matching_processes "$BIG_DRIVER_PATTERN"
  if [ -n "${BIG_PROCESS_LINES:-}" ]; then
    big_fail '遥控或自动路线还在运行（PID 命令行）：'
    big_common_print_processes | sed 's/^/         /'
    big_fail "  $*"
    return 1
  fi
  return 0
}

big_common_pids() {
  printf '%s' "${BIG_PROCESS_LINES:-}" | awk 'NF {print $1}'
}

big_common_stop_processes() {
  local force="$1" pid waited
  [ -n "${BIG_PROCESS_LINES:-}" ] || return 0
  for pid in $(big_common_pids); do
    kill -INT "$pid" 2>/dev/null || true
  done
  waited=0
  while [ "$waited" -lt 8 ]; do
    sleep 1
    waited=$((waited + 1))
    big_common_list_leftovers
    [ -n "${BIG_PROCESS_LINES:-}" ] || return 0
  done
  big_warn '发 SIGINT 后 8 秒还有进程没退，改发 SIGTERM：'
  big_common_print_processes | sed 's/^/         /'
  for pid in $(big_common_pids); do
    kill -TERM "$pid" 2>/dev/null || true
  done
  waited=0
  while [ "$waited" -lt 5 ]; do
    sleep 1
    waited=$((waited + 1))
    big_common_list_leftovers
    [ -n "${BIG_PROCESS_LINES:-}" ] || return 0
  done
  if [ "$force" = 1 ]; then
    big_warn '还有进程没退，发 SIGKILL：'
    big_common_print_processes | sed 's/^/         /'
    for pid in $(big_common_pids); do
      kill -KILL "$pid" 2>/dev/null || true
    done
    sleep 1
    big_common_list_leftovers
  fi
  return 0
}

if [ "${BASH_SOURCE[0]}" != "$0" ]; then
  _big_ros2_detect_workspace_root || return 1
  if [ "${big_common_need:-patrol}" != "none" ]; then
    big_common_init || return 1
  fi
fi
