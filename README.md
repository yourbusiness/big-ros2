# big-ros2

通用、配置驱动的 ROS 2 巡检机器人框架（ROS 2 Jazzy + Nav2）。框架仓库只放抽象契约与能力实现，不含任何
具体机器人、地图、场地或点位的名字：机器人适配器在独立的扩展工作空间（`big-ros2-extensions`），
站点数据在独立的 site 仓库（`big-ros2-sites`），通过配置与 entry point 接入。

- 施工图（包职责、配置规范、脚本与验收）：[docs/index.md](docs/index.md)
- 运行与技术分析手册（环境、跑通步骤、机制细节与排障）：[docs/execute.md](docs/execute.md)
- 迁移台账与行为变更：[docs/migration.md](docs/migration.md)
- 排障：[docs/troubleshooting.md](docs/troubleshooting.md)
- 2026-12-20 结构复核记录：[docs/review/2026-12-20-big-ros2-structure-review/](docs/review/2026-12-20-big-ros2-structure-review/)
- 实现计划：[docs/superpowers/plans/](docs/superpowers/plans/)

当前状态：Jazzy + Gazebo 仿真闭环（M0–M3：建图、导航、巡检）已实现；实机与 `big_ros2_safety`（M4）未做。

## 包

`src/` 下 9 个包，均为 `ament_python`：

| 包 | 职责 |
|---|---|
| `big_ros2_core` | 配置 dataclass 与校验、路径解析、适配器发现、`Sampler` 协议、site CLI、纯数学；不依赖 rclpy |
| `big_ros2_ros` | 体检（preflight）、Nav2 客户端、话题采集（`TopicSampler`）、TF 位姿、`cmd_vel` 构造、里程计快照 |
| `big_ros2_payload` | 通用 provider（capture / measurements / battery / charging）、条件评估、PNG 编解码；只依赖 core |
| `big_ros2_mapping` | SLAM launch、地图检查与转正/回退、路线驱动 |
| `big_ros2_navigation` | Nav2 参数模板（jazzy）、overrides 合并与参数改写、navigation launch |
| `big_ros2_patrol` | 巡检引擎（不 import rclpy）、报告、`big_patrol_client` / `big_patrol_monitor` / `big_patrol_config_summary` |
| `big_ros2_safety` | M4 预留（空包） |
| `big_ros2_bringup` | mapping / patrol 场景 launch 与全部入口脚本（`scripts/mapping`、`scripts/patrol`） |
| `big_ros2_tools` | 方向键遥控 `teleop_arrow`、雷达检查 `scan_health`、健康快照脚本 |

依赖方向：core ← ros / payload / mapping / navigation / patrol / tools，bringup 组合全部；无反向依赖。

## 环境

- ROS 2 Jazzy（本机 Homebrew 路径 `/opt/homebrew/opt/ros2-jazzy`）
- Python 3.11 + PyYAML、colcon
- 脚本兼容 macOS 自带的 bash 3.2

## 构建与测试

先构建框架，再构建扩展工作空间（扩展包依赖框架里的 `big_ros2_core` 与 entry point 注册）：

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh

cd ~/Desktop/big-ros2
colcon build --symlink-install
source install/setup.zsh

cd ~/Desktop/big-ros2-extensions
colcon build --symlink-install
source install/setup.zsh
```

测试需要同时 source 框架与扩展工作空间（两条契约测试要用真实适配器，缺适配器时会显式 skip）：

```bash
cd ~/Desktop/big-ros2
colcon test && colcon test-result --verbose
```

## 选择 site 与运行

site 数据在独立仓库（默认 `../big-ros2-sites/<site_id>/`）。选 site 的方式：

- 在 `sites/` 下放指向 site 目录的符号链接（已被 `.gitignore` 忽略），然后 `--site=<site_id>`；
- 或 `export BIG_ROS2_SITE=/绝对路径/site.yaml`。

入口脚本随 `big_ros2_bringup` 安装到 `install/big_ros2_bringup/share/big_ros2_bringup/scripts/`，会自己推导
工作空间、定位 site 并 source site 的 `runtime_env`（每个脚本都有 `--help`，不依赖 ROS 环境）：

```bash
S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts

bash $S/mapping/00_selftest.sh --site=<site_id>                       # 残留检查、构建测试、launch 参数、场地测试
bash $S/mapping/01_start.sh --site=<site_id> --headless --no-rviz     # 适配器 + SLAM + 体检 + 可选 RViz
bash $S/mapping/04_drive.sh --site=<site_id> auto                     # auto / inner / all / manual
bash $S/mapping/05_save_map.sh --site=<site_id>                       # 存候选图；--list / --promote / --rollback

bash $S/patrol/01_start.sh --site=<site_id> --headless --no-rviz      # 适配器 + 导航 + 体检 + 可选 RViz
bash $S/patrol/02_run_patrol.sh --site=<site_id>                      # 巡检；结果在 patrol_results/<run_id>/
bash $S/patrol/05_cleanup.sh --kill                                   # 清理残留进程（--force 追加 SIGKILL）
```

## 环境变量

| 变量 | 用途 | 默认 |
|---|---|---|
| `BIG_ROS2_SITE` | site id 或 site.yaml 绝对路径 | 无，必须可解析 |
| `BIG_ROS2_SITES_DIR` | 按 id 查找 site 的根目录 | `<workspace_root>/sites` |
| `BIG_ROS2_WS_ROOT` | 工作空间根（脚本一律按自身路径推导并覆盖） | 按规则推导 |
| `BIG_ROS2_OUTPUT_ROOT` | `patrol_results/`、`bags/` 的根 | `<workspace_root>` |
| `BIG_ROS2_EXT_WS` | 扩展工作空间根 | `<workspace_root>/../big-ros2-extensions` |
| `BIG_ROS2_PYTHON` | 脚本引导阶段调用 site_cli 的 Python | `python3` |

## 相关仓库

- [big-ros2-extensions](https://github.com/yourbusiness/big-ros2-extensions)：扩展工作空间，具体机器人适配包（通过 `big_ros2.robot_adapters` entry point 注册）
- [big-ros2-sites](https://github.com/yourbusiness/big-ros2-sites)：site 仓库，具体站点数据与场地专属测试
