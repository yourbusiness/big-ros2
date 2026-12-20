#!/usr/bin/env bash
set -euo pipefail
BIG_USAGE=$(cat <<'EOF'
用法：
  bash mapping/07_cleanup.sh [--kill] [--force]
  bash mapping/07_cleanup.sh --help

不带 --kill 只检查残留进程；--kill 先 SIGINT 再 SIGTERM；加 --force 最后 SIGKILL。
不依赖 site 配置与运行环境。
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
big_common_need=none
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../_common.sh"
set -- ${ARGS[@]+"${ARGS[@]}"}

KILL=0; FORCE=0
for arg in "$@"; do
  case "$arg" in
    --kill) KILL=1 ;;
    --force) FORCE=1 ;;
    *) big_fail "不认识的参数：$arg"; exit 2 ;;
  esac
done
[ "$FORCE" -eq 1 ] && [ "$KILL" -eq 0 ] && { big_fail '--force 要和 --kill 一起用'; exit 2; }

big_common_list_leftovers
if [ -z "${BIG_PROCESS_LINES:-}" ]; then
  big_ok '没有残留进程'; exit 0
fi
printf '发现残留进程（PID 命令行）：\n'
big_common_print_processes
if [ "$KILL" -eq 0 ]; then
  big_fail "要停掉它们：bash $0 --kill"; exit 1
fi
big_step '发送 SIGINT'
big_common_stop_processes "$FORCE"
if [ -z "${BIG_PROCESS_LINES:-}" ]; then
  big_ok '残留进程已全部退出'; exit 0
fi
big_fail '还有进程没停掉（PID 命令行）：'
big_common_print_processes
if [ "$FORCE" -eq 0 ]; then
  big_fail "用 SIGKILL 强杀：bash $0 --kill --force"
fi
exit 1
