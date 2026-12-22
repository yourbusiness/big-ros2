# big-ros2 运行与技术分析手册

> 适用对象：你自己（项目维护者 / 使用者）。
> 本文基于 `docs/index.md`（施工图）与代码基线 `e15a3b8` 核对编写。2026-12-22 的构建后测试、site 自测、无界面建图启动、无界面巡检启动实测在 macOS + Homebrew ROS 2 Jazzy 主机完成；Windows/Git Bash 等未安装 ROS 2 的环境不能直接执行，需先准备同等环境（见 2.1）。
> 2026-12-22 后续修订：收紧残留与 `require_sim` 进程匹配（`runtime_pattern` 改为 `gz sim -`）、`map_check` 不过的候选自动移到 `map/rejected/`、适配器 `setup.py` 过滤 `__pycache__`/`*.pyc`、`recharge_failed` 人工充电提示文案，并修正本手册与上述改动及代码细节不一致的段落（进程匹配、存图转正、14.1 场地测试约束、16.2 最短命令序列等）。脚本/代码改动后的完整 `colcon test` 需在 macOS 主机按 2.3 复跑；若这些修复仍在工作区未提交推送，干净 clone 或换机拉取不会包含它们（见 2.1 提醒）。
> 目标：从最小的配置逻辑开始，逐层往上，最后把「建图 → 存图转正 → 巡检 → 报告/清理」整条闭环真正跑通。

---

## 0. 先看全局

### 0.1 三个仓库

| 仓库 | 本机路径 | 放什么 | 不允许放什么 |
|---|---|---|---|
| 框架仓库 `big-ros2` | `~/Desktop/big-ros2` | 9 个通用框架包、launch、脚本、施工图与台账 | 具体机器人名、地图名、site 名、点位名 |
| 扩展工作空间 `big-ros2-extensions` | `~/Desktop/big-ros2-extensions` | 具体机器人适配包（`big_ros2_go2_adapter`）：驱动/模型/适配 launch/profile | 场地数据 |
| site 仓库 `big-ros2-sites` | `~/Desktop/big-ros2-sites` | 具体站点数据（`go2_factory_20x15`）：地图、世界、点位、路线、测量数据、场地测试 | 框架代码 |

当前状态：

- **已实现并验证**：Jazzy + Gazebo 仿真闭环（M0–M3）：建图、导航、2 点/12 点巡检、fake 集成测试。
- **未实现（M4）**：实机适配包、Humble 导航参数模板、`big_ros2_safety`（空包）、`charging: docking`、扩展 provider entry point。

### 0.2 本手册的阅读路线

1. **第 1 节** 看框架设计与两条主链（先有地图感）。
2. **第 2 节** 把三个仓库构建起来、跑通测试（所有后续操作的前提）。
3. **第 3–8 节** 自下而上拆解每一层：配置层 `core` → 通用能力 `payload` → ROS 层 `ros` → 导航层 `navigation` → 场景入口 `bringup`/适配器 → 建图工具。
4. **第 9 节** 脚本体系与参数注解。
5. **第 10 节** 按步骤跑通建图闭环；**第 11 节** 跑通巡检闭环。
6. **第 12 节** 深入巡检引擎代码逻辑。
7. **第 13–16 节** 排障、修改指南、闭环自检清单、速查表。

### 0.3 本次实测基线（2026-12-22）

| 验证项 | 命令 | 结果 |
|---|---|---|
| 框架全量测试（source 框架 + 扩展后在框架仓执行 `colcon test`） | `colcon test && colcon test-result --verbose` | **486 tests, 0 errors, 0 failures, 0 skipped**（`colcon test` 只测当前工作空间，扩展测试与 site 自带测试另跑） |
| mapping 自测（不构建） | `00_selftest.sh --site=go2_factory_20x15 --no-build` | 通过，site 自带测试 **34 passed in 2.13s** |
| 无界面建图启动 | `mapping/01_start.sh --site=go2_factory_20x15 --headless --no-rviz` | 约 **11.7 s** 输出体检通过；进程组 SIGINT 后退出码 **0** |
| 无界面巡检启动 | `patrol/01_start.sh --site=go2_factory_20x15 --headless --no-rviz` | 约 **13.1 s** 输出体检通过（11 项全部正常）；进程组 SIGINT 后退出码 **0** |
| 残留进程检查 | `mapping/07_cleanup.sh` | `没有残留进程` |

> 说明：这两个 skip 都来自 `big_ros2_bringup` 下的 `test_launch_args.py` 和 `test_site_contract.py`。缺 `sites/go2_factory_20x15` 时两者都报 `site 数据由 site 仓库提供`；site 在但适配器未安装时分别报 `适配器未安装` 与 `适配器未安装，跳过真实 site 契约检查`；`test_launch_args.py` 的检查顺序是 site → 适配器 → ROS（`run_show_args` 里查 `ros2`/`ROS_DISTRO`），所以没 source ROS 时只有当 site 和适配器都已就绪才会报 `需要先 source ROS 环境` 跳过（`test_site_contract.py` 顶层 import `route_driver` 会间接 import `rclpy`，完全没 ROS Python 环境时会在 pytest 收集阶段报 `ModuleNotFoundError`，而不是 skip）。skip 不是失败，但验收要求 0 skipped，见 2.3。

---

## 1. 项目框架设计

### 1.1 抽象边界

框架只认识抽象概念，具体实体全部由配置或外部仓库提供：

| 抽象概念 | 是什么 | 由谁提供 | 框架认识程度 |
|---|---|---|---|
| **RobotProfile** | 机器人接口契约：frames、topics、限速、能力、选用的适配器与 provider | YAML 配置（扩展包装配） | 只认 schema |
| **RobotAdapter** | 让某台机器人（仿真/实机）跑起来的代码与资产：launch、模型、桥接 | 独立扩展包，经 `big_ros2.robot_adapters` entry point 注册 | 只认 `RobotAdapterSpec` |
| **Site** | 一次部署场景：地图、世界、出生点、路线、测量数据、运行环境、场地测试 | `big-ros2-sites/<site_id>/` 独立目录 | 只认目录结构 |
| **Task** | 一次巡检流程：点位、动作、策略、充电点 | `task.yaml` | 只认 schema 与 action 注册表 |
| **Provider** | 拍照/测量/电池/充电的通用实现 | `big_ros2_payload` 内置，由 profile 选择 | 只认通用 provider id |
| **Capability** | 建图、导航、巡检、安全 | 框架包 | 认识（profile 中开关，启动前 `require()` 门控） |

底层约束（决定了很多代码写法）：

- 框架 `src/` 生产代码/配置里没有具体机器人、地图、site、点位名字（`test_slam_launch.py`、`test_params.py`、`test_providers.py` 等对各自模块有负向断言，但没有全目录统一扫描器，新增代码仍需自觉遵守）。
- 适配器通过 Python entry point 发现，不硬编码清单；坏掉的适配包不能拖垮别的 site（`resolve_adapter` 只加载要用的那一个）。
- `big_ros2_core` 不依赖 `rclpy`；`big_ros2_payload` 只依赖 `core`、不依赖 ROS；`big_ros2_patrol.engine` 不 import `rclpy`。只有 `ros` 层碰 ROS 订阅和 TF。
- 构建类型全部是 `ament_python`。

### 1.2 目录结构

```text
big-ros2/
├── README.md
├── docs/
│   ├── index.md                 # 施工图（规范与验收）
│   ├── migration.md             # 迁移台账与行为变更
│   ├── troubleshooting.md
│   ├── execute.md               # 本文
│   ├── review/                  # 结构复核工作记录
│   └── superpowers/{plans,specs}/
├── sites/
│   ├── README.md
│   └── go2_factory_20x15 -> ../../big-ros2-sites/go2_factory_20x15   # 符号链接（gitignore）
├── src/                         # 9 个框架包
│   ├── big_ros2_core/
│   ├── big_ros2_ros/
│   ├── big_ros2_payload/
│   ├── big_ros2_mapping/
│   ├── big_ros2_navigation/
│   ├── big_ros2_patrol/
│   ├── big_ros2_safety/         # M4 预留空包
│   ├── big_ros2_bringup/
│   └── big_ros2_tools/
├── bags/                        # 录包产物（gitignore）
├── patrol_results/              # 巡检结果（gitignore）
└── build/ install/ log/         # colcon 产物

big-ros2-extensions/
└── src/big_ros2_go2_adapter/
    ├── big_ros2_go2_adapter/    # adapter.py / gait.py / gait_anim.py / stand_pose.py
    ├── config/                  # go2_sim.yaml（profile）、runtime.env、go2_bridge.yaml
    ├── launch/sim.launch.py     # 适配器 launch
    ├── description/             # URDF/xacro/DAE
    └── test/

big-ros2-sites/go2_factory_20x15/
├── site.yaml                    # site 入口
├── dock.yaml                    # 出生位姿 = 充电点
├── task.yaml                    # 12 个点位 + 充电点 + policy
├── measurements.yaml            # 每点光照 + synthetic ranges
├── slam_params.yaml
├── map/{map.yaml,map.pgm,candidates/,backup/}
├── routes/{auto.yaml,inner.yaml}
├── rviz/{mapping.rviz,patrol.rviz}
├── world/*.xacro
└── tests/                       # 场地几何与契约测试
```

### 1.3 九个包职责与依赖

| 包 | 职责 | 关键文件 |
|---|---|---|
| `big_ros2_core` | 配置 dataclass 与校验、路径解析、适配器发现、`Sampler` 纯协议、site CLI、纯数学 | `paths.py`、`site_config.py`、`task_config.py`、`robot_profile.py`、`adapters.py`、`site_cli.py`、`sampler.py`、`pose_utils.py`、`timestamps.py` |
| `big_ros2_ros` | 体检、Nav2 客户端、话题采样、TF 位姿桥接、`cmd_vel` 构造、里程计快照 | `preflight.py`、`preflight_rules.py`、`topic_sampler.py`、`nav2_client.py`、`cmd_vel.py`、`odom_snapshot.py` |
| `big_ros2_payload` | 四类通用 provider、条件评估、PNG 编解码 | `providers.py`、`capture.py`、`measurements.py`、`battery.py`、`charging.py`、`conditions.py`、`image_io.py` |
| `big_ros2_mapping` | SLAM launch、存图转正/回退、地图检查、路线驱动 | `launch/slam.launch.py`、`map_check.py`、`map_promote.py`、`route_driver.py` |
| `big_ros2_navigation` | Jazzy Nav2 参数模板、overrides 合并与参数改写、导航 launch | `config/nav2_params_jazzy.yaml`、`params.py`、`launch/navigation.launch.py` |
| `big_ros2_patrol` | 巡检引擎（纯逻辑）、报告、客户端节点、监控、配置摘要 | `engine.py`、`node.py`、`reporting.py`、`monitor.py`、`config_summary.py` |
| `big_ros2_safety` | M4 预留（空包） | — |
| `big_ros2_bringup` | mapping/patrol 场景 launch、全部入口 shell 脚本 | `launch/{mapping,patrol}.launch.py`、`scripts/{_common.sh,mapping/*,patrol/*}` |
| `big_ros2_tools` | 方向键遥控、雷达健康检查、健康快照 | `teleop_arrow.py`、`arrow_keys.py`、`scan_health.py`、`scripts/health_snapshot.sh` |

依赖方向：

```text
                 big_ros2_core
        ┌───────┬───────┼────────┬──────────┐
        v       v       v        v          v
  big_ros2_ros  payload mapping navigation tools
        │       │
        ├───────┴──────────────┐
        v                      v
  big_ros2_patrol        big_ros2_bringup（组合全部）
                               │
                               v
                       big_ros2_safety（M4 空包）
```

### 1.4 两条主链

**启动链（mapping / patrol 共用骨架）**

```text
入口脚本 scripts/mapping/01_start.sh（或 patrol/01_start.sh）
  └─ source _common.sh
       ├─ 阶段 A：从自身路径推出 <ws> → 将 big_ros2_core 加进 PYTHONPATH
       │          → python3 -m big_ros2_core.site_cli bootstrap 解析 site / runtime_env
       ├─ 阶段 B：source runtime.env（ROS + 框架 install + 扩展 install + ROS_DOMAIN_ID 等）
       │          → site_cli validate --need mapping|patrol（加载配置 + 适配器发现）
       └─ 残留进程检查（残留则拒绝启动）
  └─ exec ros2 launch big_ros2_bringup mapping.launch.py|patrol.launch.py
       ├─ load_site_and_profile（分级校验）
       ├─ resolve_adapter(profile.runtime.adapter) → 找到扩展包的 launch 文件
       ├─ 并发启动：
       │    • adapter launch（Gazebo + 机器人模型 + 桥接 + 步态）
       │    • mapping：big_ros2_mapping/slam.launch.py；patrol：big_ros2_navigation/navigation.launch.py
       │    • big_ros2_ros preflight --check-set mapping|patrol（轮询到通过或超时）
       └─ OnProcessExit(preflight) 门控 RViz：退出码 0 且 site 有 rviz 文件才启动 RViz
```

**巡检执行链**

```text
patrol/02_run_patrol.sh
  ├─ preflight --check-set patrol --timeout 30（可 --skip-precheck 跳过）
  └─ exec ros2 run big_ros2_patrol big_patrol_client --site <site>
       └─ PatrolClient(Node)
            ├─ load_site_and_profile → require_task() + require_map_file()
            ├─ TopicSampler（订阅图像/里程计/电池 + TF 桥接）
            ├─ Nav2NavigateToPose（/navigate_to_pose Action 客户端）
            ├─ build_payload → 四个 provider
            ├─ RunReporter → <output_dir>/<run_id>/
            └─ PatrolEngine（工作线程）
                 ├─ 逐点导航 → 到点检查条件/拍照 → 低电量返航充电 → 最终返航充电
                 └─ 事件：records.jsonl + /patrol/event（monitor 订阅）+ 终端日志
执行器线程（主线程）：收消息 / 跑定时器 / 查 TF；后台线程只调 Sampler 快照接口
```

---

## 2. 环境与首次构建

### 2.1 环境前提

- macOS + Homebrew ROS 2 Jazzy：`/opt/homebrew/opt/ros2-jazzy`
- Python 3.11 + PyYAML（`python3`）
- `colcon`（本机 0.21.x）
- 系统 bash 3.2（脚本兼容；不要用 bash 4 语法）
- 三个仓库在相邻目录：`~/Desktop/big-ros2`、`~/Desktop/big-ros2-extensions`、`~/Desktop/big-ros2-sites`（远端分别为 `https://github.com/yourbusiness/big-ros2`、`.../big-ros2-extensions`、`.../big-ros2-sites`，先各自 clone 到同一父目录下）
- 外部工具前置：`xacro`、`gz`（Gazebo Harmonic）在 PATH 中——site 自带的 34 项场地测试里 21 项会调用外部 `xacro`（其中 1 项还要 `gz sdf -k`），缺了会报 error 而不是 skip；跑扩展 `test_runtime_env.py` 需要 `zsh` 在 PATH 中（缺 `zsh` 也是测试失败而非 skip）
- **拿到与手册一致的代码基线**：手册描述的存图 `rejected/` 隔离、`runtime_pattern: gz sim -`、适配器 `setup.py` 过滤 `__pycache__`、进程正则收紧、人工充电提示等修复，只有在对应仓库已提交并拉取到时才在干净 clone 生效。换机/重 clone 前用 `git status` 确认无未提交关键修复、`git log -1` 确认包含上述改动；未提交时把三个仓库的工作区改动一并带走或在原机提交推送后再 clone
- `~/Desktop/big-ros2/sites/go2_factory_20x15` 是指向 `~/Desktop/big-ros2-sites/go2_factory_20x15` 的符号链接（这样 `--site=go2_factory_20x15` 能按 id 解析）；该链接被 `.gitignore` 忽略，**新 clone 需要按 2.2 第 2 步创建一次**
- 以上环境以 macOS + Homebrew 为准；Windows/Git Bash 等未安装 ROS 2 的环境不能直接执行本文命令，需先准备同等 ROS 2 Jazzy 环境

### 2.2 构建（框架在前，扩展在后）

```bash
# 1) 加载 ROS 环境（终端是 zsh 就用 setup.zsh；是 bash 就用 setup.bash）
source /opt/homebrew/opt/ros2-jazzy/setup.zsh

# 2) 构建框架（9 个包）；新 clone 先创建 site 符号链接（被 .gitignore 忽略）
cd ~/Desktop/big-ros2
[ -e sites/go2_factory_20x15 ] || ln -s ../../big-ros2-sites/go2_factory_20x15 sites/go2_factory_20x15
colcon build --symlink-install
source install/setup.zsh

# 3) 构建扩展工作空间（必须先 source 框架 install；适配器依赖 core 与 entry point 注册）
cd ~/Desktop/big-ros2-extensions
colcon build --symlink-install
source install/setup.zsh
```

注解：

- 开发期用 `--symlink-install`：`install/<pkg>/...` 是指向 `build/<pkg>`、再指向 `src/<pkg>` 的符号链接。
- `--symlink-install` 下 `install/<pkg>/lib/python3.11/site-packages/` 里只有一个 `.egg-link`，真正的 Python 包在 `build/<pkg>/<pkg>`；脚本的引导阶段会把 `install/.../site-packages`、`build/<pkg>`（有 `__init__.py` 时）、`src/<pkg>` 三个候选依次加进 `PYTHONPATH`，所以既能跑 `--symlink-install` 也能跑普通安装。
- 扩展工作空间构建时，框架 install 必须已经存在并 source 过（`runtime.env` 和 `big_ros2_core` 都依赖它）。
- 不要用 zsh 去 source `setup.bash`（反之亦然）。本机实测：在 zsh 里 source `setup.bash` 时扩展的 AMENT/PYTHONPATH 没被正确追加，entry point 找不到，`colcon test` 会出现 2 skipped。一致地用 `.zsh` 或 `.bash` 即可。

### 2.3 测试

```bash
# 在同一个终端里：source ROS → source 框架 → source 扩展
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source ~/Desktop/big-ros2/install/setup.zsh
source ~/Desktop/big-ros2-extensions/install/setup.zsh

cd ~/Desktop/big-ros2
colcon test
colcon test-result --verbose

cd ~/Desktop/big-ros2-extensions
colcon test
colcon test-result --verbose
```

期望结果（486 / 265 是 2026-12-22 在 macOS 改动前代码的实测通过数；当前 486 / 265 静态收集项数与代码一致，但上述未提交代码修复后的运行复跑仍需在 macOS 主机按本节执行确认）：

```text
# 上面第一段（在 ~/Desktop/big-ros2 执行）：
Summary: 486 tests, 0 errors, 0 failures, 0 skipped
# 上面第二段（在 ~/Desktop/big-ros2-extensions 执行）：
Summary: 265 tests, 0 errors, 0 failures, 0 skipped
```

- `colcon test` 只测当前工作空间：在框架仓跑 `colcon test` 只跑框架 9 个包（486 项），source 扩展只是为了测试里能看到适配器 entry point；扩展的 265 项必须在扩展仓执行第二段 `colcon test` 才会测。
- site 自带的 34 项场地测试不属于任何 colcon 包，不由 `colcon test` 统计；它由 `mapping/00_selftest.sh` / `patrol/00_selftest.sh` 第 4 步对 `site/tests/` 跑 `pytest` 执行（也可手动 `python3 -m pytest ~/Desktop/big-ros2-sites/go2_factory_20x15/tests -q`）。这 34 项里 21 项需要外部 `xacro`（其中 1 项还要 `gz sdf -k`），不在 PATH 时会报 error 而非 skip。
- 如果出现 `2 skipped`：两个跳过项都在 `big_ros2_bringup` 的 `test_launch_args.py` 和 `test_site_contract.py`——缺 `sites/go2_factory_20x15` 符号链接（且未设 `BIG_ROS2_SITE`）时两者都跳过（原因 `site 数据由 site 仓库提供`）；site 在但适配器未安装时原因分别为 `适配器未安装` 和 `适配器未安装，跳过真实 site 契约检查`；`test_launch_args.py` 先查 site 再查适配器、最后才在 `run_show_args` 里查 ROS，所以没 source ROS 时只有前两者都满足才报 `需要先 source ROS 环境`。
  - 其他边界：只设 `BIG_ROS2_SITES_DIR` 不设 `BIG_ROS2_SITE` 时，`test_site_contract.py` 能找到 site 而 `test_launch_args.py` 的 `find_site()` 不看 `BIG_ROS2_SITES_DIR`（只看 `BIG_ROS2_SITE` 或 `<repo>/sites/*/site.yaml`），会出现 `1 skipped`；`BIG_ROS2_SITE` 指向坏路径时两者都会报错/FAIL 而不是 skip；完全没 source ROS Python 环境时 `test_site_contract.py` 在收集阶段 import `route_driver` 就会报错。验收要求按上面顺序 source 后两处均为 0 skipped。

验证扩展入口与配置：

```bash
python3 - <<'PY'
from importlib.metadata import entry_points
print(list(entry_points(group='big_ros2.robot_adapters')))
PY
# 期望看到 EntryPoint(name='go2_sim', value='big_ros2_go2_adapter.adapter:describe', ...)

cd ~/Desktop/big-ros2
python3 -m big_ros2_core.site_cli validate --site go2_factory_20x15 --need patrol
# 期望：校验通过: go2_factory_20x15 (patrol)
```

### 2.4 手动终端环境（后面排查/直接调 ros2 命令用）

入口脚本会自己 source `runtime.env`；手动终端里要直接运行 `ros2 topic list`、`ros2 run ...` 时，先执行：

```bash
export BIG_ROS2_WS_ROOT=~/Desktop/big-ros2
source ~/Desktop/big-ros2-extensions/install/big_ros2_go2_adapter/share/big_ros2_go2_adapter/config/runtime.env
```

`runtime.env` 负责：

- 设置 `ROS_DOMAIN_ID=75`（`ROS_DOMAIN_ID_OVERRIDE` 可覆盖）、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（直接设置同名变量覆盖）、`GZ_PARTITION=big_ros2_go2`（`GZ_PARTITION_OVERRIDE` 可覆盖）、`GZ_IP=127.0.0.1`（直接设置同名变量覆盖）；
- source ROS setup、框架 `<BIG_ROS2_WS_ROOT>/install/setup.*`、扩展 `<ext_ws>/install/setup.*`；
- 未设 `BIG_ROS2_EXT_WS` 时按自身路径推导扩展工作空间（兼容 bash/zsh）；
- source 前后保存/恢复 `set -u`（ROS setup 文件引用未定义变量）。

验证：

```bash
ros2 topic list          # 如果之前启动过仿真，应能看到 /clock /scan /odom /map /cmd_vel 等
```

---

## 3. 最小逻辑起点：配置层 `big_ros2_core`

这一层不依赖 ROS，是理解整个框架的起点。先搞清楚“一次加载到底校验了什么”。

### 3.1 加载入口与路径解析

核心入口在 [`load_site_and_profile`](../src/big_ros2_core/big_ros2_core/site_config.py#L300)，内部 `_load` 在 [site_config.py:220](../src/big_ros2_core/big_ros2_core/site_config.py#L220)。

**`workspace_root` 取值规则**（[paths.py:26](../src/big_ros2_core/big_ros2_core/paths.py#L26)）：

1. 显式参数；
2. 环境变量 `BIG_ROS2_WS_ROOT`；
3. 已安装且能取到 `big_ros2_core` share 时，`<share>` 向上 4 级（`install/<pkg>/share/<pkg>` → `<ws>`）；
4. 兜底：当前目录。

**脚本是例外**：`_common.sh` 永远按自身路径推导 `<ws>` 并覆盖 `BIG_ROS2_WS_ROOT`（只支持源码树布局和默认 isolated install 布局；不一致会打印警告）。

**`resolve_site` 解析顺序**（[paths.py:58](../src/big_ros2_core/big_ros2_core/paths.py#L58)）：

```text
参数 site_ref > 环境变量 BIG_ROS2_SITE
  1) 绝对路径：文件，或目录下的 site.yaml
  2) 相对路径：依次按当前目录、workspace_root 解析（文件/目录）
  3) 单段名字按 site id：<BIG_ROS2_SITES_DIR>/<id>/site.yaml
     （BIG_ROS2_SITES_DIR 默认 <workspace_root>/sites）
  4) 都找不到 → SiteConfigError，并列出可用 site id
```

**`resolve_asset` 解析规则**（[paths.py:96](../src/big_ros2_core/big_ros2_core/paths.py#L96)）：

- `pkg://<pkg>/<rel>`：先尝试 `ament_index_python.get_package_share_directory`；即使 ament 不可导入或抛 `PackageNotFoundError`，仍继续扫描候选前缀：
  - `BIG_ROS2_EXT_WS/install`（若设置）与 `<workspace_root>/../big-ros2-extensions/install`（默认布局，存在时），各自试 isolated（`<root>/<pkg>/share/<pkg>/<rel>`）和 merged（`<root>/share/<pkg>/<rel>`）布局；
  - `COLCON_PREFIX_PATH`、`AMENT_PREFIX_PATH` 里的 `<prefix>/share/<pkg>/<rel>`。
- 绝对路径原样；相对路径按 `base_dir` 拼；禁止 `src/` 开头；找不到时错误里列出尝试过的路径。

### 3.2 两级加载

这是“新建 site 也能先建图”的关键设计：

**第一级（总是执行）**（[site_config.py:220](../src/big_ros2_core/big_ros2_core/site_config.py#L220)–252）：

1. 解析 site.yaml → `SiteConfig`；
2. 解析 `robot_profile` → `RobotProfile`；
3. 校验 `site.mode == profile.mode`；
4. `resolve_adapter(profile.runtime.adapter)` 必须成功，且 `spec.mode == profile.mode`；
5. `mode: sim` 时要求 `spec.supports_world` 且 site 配置了 `world`；`mode: real` 时禁止 `world`；
6. `map_yaml` 必须直接位于 `<site_dir>/map/` 下（不要求文件已存在——它是建图产物）；
7. 解析 `dock.yaml` → `DockPose`；
8. `slam_params.yaml` 的 `map_frame`/`odom_frame`/`base_frame`/`scan_topic`/`resolution` 必须和 profile 一致。

**第二级（`site.yaml` 配置了 `task_config` 时自动执行）**（[site_config.py:257](../src/big_ros2_core/big_ros2_core/site_config.py#L257)–275）：

- 加载并校验 `task.yaml`（`_validate_task`）；
- 校验 `task.frame_id == profile.frames.map`、`charging_point` 与 `dock.yaml` 的 `(x, y, yaw)` 完全一致（1e-9 容差）等；
- provider 组合校验：`capture=none` 点位不能含 `capture` 动作、`illumination_range` 需要 measurements 且覆盖 `illumination_lux`、`scripted` 电量必须配置 `low_battery`、`battery=none` 不能配置 `low_battery`、`low_battery` 必须有 `charging_point` 等；
- 解析并校验 `measurements.yaml`，结果存入 `ResolvedSite.measurement_values`（`build_payload` 直接使用，不二次读盘）。

**按需提出要求**：

- `site.require_task()`：`task` 为 None 时抛 `SiteConfigError`（“先完成建图并测绘点位”）；
- `site.require_map_file()`：`map_yaml` 文件不存在时抛 `SiteConfigError`（“先建图并 --promote”）。

调用点：mapping launch / preflight mapping / route_driver / 建图脚本只需要第一级；patrol launch / preflight patrol / `02_run_patrol.sh` / `big_patrol_client` 要求 task 与正式地图；`navigation.launch.py` 要求正式地图。

### 3.3 当前 site 的配置之间如何咬合

用 `go2_factory_20x15` 做例子，理解每份文件的作用。

**`site.yaml`**（入口，决定选哪个 profile / 地图 / 任务 / 运行环境）：

```yaml
name: go2_factory_20x15
mode: sim
robot_profile: pkg://big_ros2_go2_adapter/config/go2_sim.yaml   # 指向扩展包 share 里的 profile
map_yaml: map/map.yaml                # 必须直接在 site/map/ 下
dock_yaml: dock.yaml                  # 出生位姿与充电点唯一出处
task_config: task.yaml                # 有它 → 触发第二级校验；冷启动可省略
measurements: measurements.yaml
world: world/world.sdf.xacro          # sim 必填
slam_params: slam_params.yaml
auto_route: routes/auto.yaml
inner_route: routes/inner.yaml
rviz:
  mapping: rviz/mapping.rviz
  patrol: rviz/patrol.rviz
teleop:                               # 遥控下发速度，不是运动上限
  linear_speed: 0.25
  angular_speed: 0.8
  key_timeout: 0.6
  publish_rate: 10.0
adapter_args: {}
runtime_env: pkg://big_ros2_go2_adapter/config/runtime.env
runtime_pattern: gz sim -             # 脚本用它判断仿真是否在跑（带空格与 -，匹配 gz sim -r/-g，减少被搜索命令误伤）
```

**RobotProfile `go2_sim.yaml`**（机器人契约，关键值）：

```yaml
name: go2_sim
mode: sim
runtime:
  adapter: go2_sim
  providers: { capture: camera_topic, measurements: synthetic, battery: scripted, charging: timed }
frames: { map: map, odom: odom, base: base_footprint, scan: base_scan, camera: front_camera }
topics:
  scan: /scan
  odom: /odom
  joints: /joint_states
  camera: /front_camera/image_raw
  clock: /clock
  cmd_vel: /cmd_vel
  cmd_vel_type: Twist
  battery: ''
sensors:
  require_clock: true
  scan_expected_points: 360
  joints_expected_count: 12
  camera_encoding: rgb8
  map_resolution: 0.05
lidar: { range_min: 0.15, range_max: 25.0 }
motion: { robot_radius: 0.35, max_linear_speed_mps: 0.5, max_angular_speed_rps: 1.9 }
nav2:
  distro: jazzy
  lifecycle_nodes: [map_server, amcl, controller_server, smoother_server, planner_server,
                    route_server, behavior_server, velocity_smoother, collision_monitor,
                    bt_navigator, waypoint_follower, docking_server]   # 12 个
capabilities: { mapping: true, navigation: true, patrol: true, safety: false }
```

**`slam_params.yaml` 必须对齐**：`map_frame: map`、`odom_frame: odom`、`base_frame: base_footprint`、`scan_topic: /scan`、`resolution: 0.05`，与 profile 不一致会在加载期直接报错。里面还有本机实测调过的扫描匹配参数（`correlation_search_space_smear_deviation: 0.02`、`coarse_angle_resolution: 0.0087` 等），注释里写了原因。

**`dock.yaml`** 与 **`task.yaml` 的充电点**：

```yaml
# dock.yaml
x: 9.40
y: 2.15
yaw: 0.0
```

```yaml
# task.yaml 片段
charging_point:
  name: charger
  pose: { x: 9.4, y: 2.15, yaw: 0.0 }   # 必须与 dock.yaml 一致
```

**`task.yaml` 关键内容**：

- 12 个点位（`machine_ne_right` … `machine_se_right`），每点 `actions: [check_conditions, capture]`；
- 第 4 个点 `machine_nc_left` 之后配置了低电量触发：

```yaml
policy:
  retry: { max_retries: 1, server_wait_timeout_s: 30.0, navigation_timeout_s: 120.0 }
  capture:
    settle_timeout_s: 8.0
    image_timeout_s: 5.0
    stable_linear_speed_mps: 0.03
    stable_angular_speed_rps: 0.05
    conditions: [motion_stable, image_fresh, illumination_range]
    illumination_min: 100.0
    illumination_max: 1200.0
    exposure_gain_min: 0.25
    exposure_gain_max: 4.0
    exposure_gain_step: 0.5
  charging: { duration_s: 10.0, initial_percent: 35.0 }
  low_battery:
    after_waypoint: machine_nc_left
    battery_percent: 15.0
    threshold_percent: 20.0
```

**`measurements.yaml`**（每点的光照 + synthetic 伪随机读数的区间）：

```yaml
machine_ne_right:
  illumination_lux: 300.0
  ranges: &id001                  # YAML 锚点定义在首点 machine_ne_right
    temperature_c: { min: 30.0, max: 55.0, digits: 2 }
    vibration_mm_s: { min: 1.0, max: 5.0, digits: 3 }
    pressure_mpa: { min: 0.45, max: 0.65, digits: 3 }
# ...
machine_nc_left:
  illumination_lux: 80.0          # < illumination_min=100 → 触发曝光调整（见 4 节）
  ranges: *id001                  # 其余点位用 YAML 别名 *id001 复用同一组 ranges 区间
# 其余点位 illumination_lux 为 200–300
```

> 注意 `measurements.yaml` 里的 `illumination_lux` 只用于条件判断，不写入报告 `measurements`；报告的 `measurements` 是 `<ranges>` 按种子 `f"{run_id}:{waypoint_id}"` 生成的字段，并带 `simulated: true`。

### 3.4 适配器发现（entry point）

[`adapters.py:78`](../src/big_ros2_core/big_ros2_core/adapters.py#L78) `resolve_adapter(adapter_id)`：

- 扫描 `importlib.metadata.entry_points()` 中 `group='big_ros2.robot_adapters'` 且名字匹配的 entry point；
- 调用其函数得到 `RobotAdapterSpec`，校验：
  - `spec.id == entry point 名`；
  - `mode ∈ {sim, real}`；
  - `launch_package`、`launch_file` 非空；
  - `supports_world`/`supports_headless` 为 bool；
  - `standard_args` 是 `('use_sim_time','x_pose','y_pose','z_pose','yaw')` 的子集；
- 找不到 → `AdapterNotFoundError` 并列出合法 id；坏了 → `AdapterLoadError`（带 entry point 名与原因）。一个适配包坏掉不会影响别的 site，因为只加载匹配的那一个。

扩展包注册（`big_ros2_go2_adapter/setup.py`）：

```python
entry_points={
    'big_ros2.robot_adapters': [
        'go2_sim = big_ros2_go2_adapter.adapter:describe',
    ],
},
```

`adapter.py` 返回：

```python
RobotAdapterSpec(id='go2_sim', mode='sim',
                 launch_package='big_ros2_go2_adapter',
                 launch_file='sim.launch.py',
                 supports_world=True, supports_headless=True)
```

### 3.5 `site_cli` 与两阶段引导

`big_ros2_core.site_cli` 是脚本在没有 ROS 环境时也能用的只读 CLI（[site_cli.py](../src/big_ros2_core/big_ros2_core/site_cli.py)）：

```bash
# 只用源码树里的 core（不 source ROS 也可以，但需要已安装 PyYAML）。
# 尚未 colcon build 时用 src/big_ros2_core；若已做 --symlink-install 构建，也可把路径换成 build/big_ros2_core
# （_common.sh 会按 install/.../site-packages → build/big_ros2_core → src/big_ros2_core 顺序自动找）。
# 按 id（go2_factory_20x15）解析需要 sites/ 符号链接或 BIG_ROS2_SITES_DIR；也可直接传 site.yaml 绝对路径。
PYTHONPATH=~/Desktop/big-ros2/src/big_ros2_core \
  python3 -m big_ros2_core.site_cli bootstrap \
  --site go2_factory_20x15 --workspace-root ~/Desktop/big-ros2 --format shell
```

示例输出（绝对路径随机器/用户变化）：

```bash
BIG_ROS2_SITE='/Users/<your-user>/Desktop/big-ros2-sites/go2_factory_20x15/site.yaml'
BIG_ROS2_SITE_DIR='/Users/<your-user>/Desktop/big-ros2-sites/go2_factory_20x15'
BIG_ROS2_RUNTIME_ENV='/Users/<your-user>/Desktop/big-ros2-extensions/install/big_ros2_go2_adapter/share/big_ros2_go2_adapter/config/runtime.env'
BIG_ROS2_RUNTIME_PATTERN='gz sim -'
```

- `bootstrap` 只读 `site.yaml` 顶层并解析 `runtime_env` 路径，不加载 profile、不扫描 adapter entry point（因为此时还没 source 扩展环境）；
- `get <key>` 读取单个标量（如 `map_name`、`adapter_launch_package`、`profile.topics.scan`），布尔输出小写 `true/false`，可选路径不存在输出空行且退出 0；
- `validate --need mapping|patrol` 做分级校验；`patrol` 额外要求 `require_task()` 和 `require_map_file()`。

为什么脚本要两阶段（`_common.sh`）：

1. **阶段 A**：从 `_common.sh` 自身路径推导 `<ws>` → 把 `big_ros2_core` 加进 `PYTHONPATH` → `site_cli bootstrap` 得到 site 路径和 `runtime_env` 路径；
2. **阶段 B**：`source "$BIG_ROS2_RUNTIME_ENV"` → `site_cli validate --need ...`。

因为 `runtime_env` 本身负责 source ROS 和两个工作空间，不能先 source 它再定位它，否则形成循环依赖。

### 3.6 本层动手练习

```bash
cd ~/Desktop/big-ros2
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
source ~/Desktop/big-ros2-extensions/install/setup.zsh

python3 -m big_ros2_core.site_cli validate --site go2_factory_20x15 --need mapping
python3 -m big_ros2_core.site_cli get --site go2_factory_20x15 map_name
python3 -m big_ros2_core.site_cli get --site go2_factory_20x15 adapter_launch_package

# 看解析后的巡检配置摘要（12 个点位、充电点、策略）
ros2 run big_ros2_patrol big_patrol_config_summary --site go2_factory_20x15
```

---

## 4. 通用能力层 `big_ros2_payload`

### 4.1 工厂与 `Sampler` 解耦

`build_payload(profile, site, task, sampler)`（[providers.py:65](../src/big_ros2_payload/big_ros2_payload/providers.py#L65)）按 profile 的 `runtime.providers` 选实现，返回 `PayloadBundle(capture, measurements, battery, charging)`。

`payload` 包**不 import rclpy**：图像、速度、电量、TF 位姿全部通过 `big_ros2_core.sampler.Sampler` 协议读取快照，由 `big_ros2_ros.TopicSampler` 实现。这样引擎逻辑可以用假 Sampler 做纯单元测试。

| kind | 当前 id | 行为 |
|---|---|---|
| capture | `camera_topic` | 取 `Sampler` 最近帧；仅当 `image_age() <= task.policy.capture.image_timeout_s` 才可用；按曝光增益缩放亮度后保存 `<run_dir>/images/<waypoint_id>.png` |
| capture | `none` | 不支持拍照；`sample_conditions` 仍可用（`image_ready=False`） |
| measurements | `table` | 返回 `measurements.yaml[waypoint_id]` 静态字段 |
| measurements | `synthetic` | 静态字段 + 按 `f"{run_id}:{waypoint_id}"` 种子从 `ranges` 生成读数，带 `simulated: true` |
| measurements | `none` | 不提供 |
| battery | `scripted` | 仅当 `waypoint.name == low_battery.after_waypoint` 返回 `battery_percent`，其余返回 None；`simulated=True` |
| battery | `battery_topic` | 从 `Sampler.battery_percent()` 取最近有效值（有限、0–100 百分比、未超过 `battery_timeout_s`）；底层回调已把 `BatteryState.percentage` 的原始 0–1 值经 `normalized_battery` 校验（须在 0–1）并乘 100，非法/超范围值存为 None；`simulated=False` |
| battery | `none` | 不支持 |
| charging | `timed` | 5 步从 initial 到 100，每步等待可被中断；写 target 并发 `charging_*` 事件；`simulated=True` |
| charging | `manual` | 只返回 `manual`，不写 target、不发事件 |
| charging | `docking` | 预留，加载/profile 校验阶段直接拒绝 |

当前 profile 选的是 `camera_topic / synthetic / scripted / timed`，全部是仿真安全的组合（`mode: real` 时 `scripted/timed/synthetic` 在 profile 校验阶段就被拒）。

### 4.2 条件评估（[conditions.py](../src/big_ros2_payload/big_ros2_payload/conditions.py)）

`evaluate_conditions(sample, policy)`（第 55 行）只评估 `policy.conditions` 列出的项，固定顺序：

1. `motion_stable`：`linear_speed`/`angular_speed` 来自 Sampler；为 None（里程计断流/没有里程计）判“没有里程计，无法确认机器人已停稳”；否则绝对值必须 ≤ `stable_*`；
2. `image_fresh`：`image_ready`；
3. `illumination_range`：`effective_lux = illumination_lux * exposure_gain`，必须在 `[illumination_min, illumination_max]`。

不满足光照时，`next_exposure_gain(lux, gain, policy)`（第 32 行）从**当前 gain** 走整数步长计算下一个增益：`effective < min` 时 `target=illumination_min`、`sign=+1`、`bound=exposure_gain_max`（超上限时对称取 `target=illumination_max`、`sign=-1`、`bound=exposure_gain_min`）；`required = target / lux`，`steps = max(1, ceil(|required - gain| / exposure_gain_step - 1e-9))`，`candidate = round(gain + sign * steps * exposure_gain_step, 6)`，再向 `bound` 方向夹住（不超 `exposure_gain_max`/`exposure_gain_min`）；若结果与当前 `gain` 差 `< 1e-9` 返回 `None`（没法再调）。

**用当前 site 手算 `machine_nc_left`**：

- `illumination_lux = 80.0`，初始 `gain = 1.0` → effective = 80 < 100，条件失败；
- `required = 100/80 = 1.25`，step=0.5 → steps = ceil(|1.25-1.0|/0.5) = 1 → next_gain = 1.5；
- 引擎记录 `condition_adjusted`，下一次尝试 gain=1.5 → effective = 120，在 [100, 1200] 内 → 通过；
- 所以该点的报告里 `condition_adjustments` 非空、`exposure_gain = 1.5`、`effective_lux = 120.0`。

### 4.3 拍照与测量字段

- `CameraCapture.capture`（[capture.py](../src/big_ros2_payload/big_ros2_payload/capture.py)）：
  - `image_age()` 为 None 或超过 `image_timeout_s` → `CaptureResult(ok=False, error='拍照时没有新鲜相机图像')`；
  - `sampler.lookup_pose(map, base)` 失败 → `CaptureResult(ok=False, error='拍照时无法获取实际位姿: ...')`；
  - 成功保存 PNG 并返回相对路径 `images/<name>.png`、`actual_pose`、UTC 时间戳；
  - 捕获内部异常并转成 `CaptureResult(ok=False, ...)`，由引擎按 attempt 重试/跳过（provider 不抛异常）。
- `SyntheticMeasurements.report_fields` 会过滤掉 `illumination_lux` 和 `ranges`，生成 `ranges` 中的字段并加 `simulated: true`。

---

## 5. ROS 适配层 `big_ros2_ros`

### 5.1 `TopicSampler`（[topic_sampler.py](../src/big_ros2_ros/big_ros2_ros/topic_sampler.py)）

- 构造时按 profile 创建订阅：
  - `Odometry` → `/odom`，保存 `(linear.x, angular.z, 到达时刻)`；
  - `Image` → `/front_camera/image_raw`（仅 `capture == camera_topic` 时）；
  - `BatteryState` → 仅当 `topics.battery` 非空时；回调里把有限且在 0–1 的 `percentage` × 100 保存快照。
- 快照过期规则：
  - 速度：超过 `odom_stale_after_s(odom_min_rate_hz)`（[sampler.py](../src/big_ros2_core/big_ros2_core/sampler.py)：至少 1 s，且不少于 3 个周期）没有新里程计 → 返回 `None`（旧速度不能当现在的速度，`motion_stable` 会判失败）；
  - 电池：超过 `profile.sensors.battery_timeout_s`（默认 5 s）→ `None`；
  - 图像：`image_age()` / `image_fresh(timeout_s)` / `latest_image()`。
- **TF 位姿桥接** `lookup_pose(map_frame, base_frame, timeout_s=3.0)`：
  - 可在巡检后台线程调用；构造一个请求并 `threading.Event().wait(timeout_s)` 阻塞等待；
  - 真正查 `tf2_ros.Buffer` 的是节点定时器 `_process_pose_request`（每 0.1 s，在执行器线程）——**绝不从后台线程直接读 TF Buffer**；
  - 超时或失败返回 `PoseLookup(pose=None, error=...)`；同一时刻只允许一个挂起请求。

### 5.2 `Nav2NavigateToPose`（[nav2_client.py](../src/big_ros2_ros/big_ros2_ros/nav2_client.py)）

- `ActionClient` 面向 `/navigate_to_pose`；
- `go_to(waypoint, frame_id, max_retries, navigation_timeout_s, server_wait_timeout_s, on_event, stop_requested)`：
  - 最多尝试 `max_retries + 1` 次；每次发 `navigation_started` 事件，成功 `navigation_succeeded`（带耗时），失败 `navigation_failed`（带原因/耗时）；
  - 发送目标后等应答（`server_wait_timeout_s`）；如果中断发生且应答很晚到，会取消迟到的目标（`_cancel_late_goal`），避免机器人在无人看管时移动；
  - 结果等待超过 `navigation_timeout_s` → 取消当前目标，返回超时；
  - `GoalStatus.SUCCEEDED` 才算成功；被拒/被取消/ABORTED/超时都返回原因；
  - 任何 rclpy 异常都转成失败原因，不向上抛。

### 5.3 `Preflight` 体检（[preflight.py](../src/big_ros2_ros/big_ros2_ros/preflight.py)）

命令行：

```bash
ros2 run big_ros2_ros preflight --site <id|路径> --check-set mapping|patrol --timeout 90
```

行为：

- 加载级别：mapping 不要求 task/正式地图，启动前 `profile.require('mapping')`；patrol 要求 task 与正式地图，并在启动前 `profile.require('navigation')`/`require('patrol')`；
- 轮询所有检查项直到全部通过（立即退出 0）或超时（打印失败项与原因，退出 1）；每 15 s 打印一次进度；
- 订阅规则：`topics.joints` 为空串时不建关节订阅（对应检查跳过）；相机订阅在 `patrol` 且 `providers.capture == camera_topic` 时创建（profile 校验已强制此时 `topics.camera` 非空）；电池订阅只在 `patrol`、task 配了 `low_battery` 且 `providers.battery == battery_topic` 时创建（`topics.battery` 非空同样由 profile 强制）；`/map` 用 `TRANSIENT_LOCAL + RELIABLE`；
- 生命周期状态用 `/{node}/get_state` 服务查询（`active == 3`）：已经查到 active 的节点结果被缓存、不再重查；非 active 的节点每 1 s（`LIFECYCLE_REQUERY_S = 1.0`）最多重查一次，已有在途请求（pending）的也不重复发，避免刷服务。

检查项（规则纯函数在 [preflight_rules.py](../src/big_ros2_ros/big_ros2_ros/preflight_rules.py)）：

| check_set | 检查项 | 通过条件 |
|---|---|---|
| 公共 | 仿真时钟（`require_clock` 时） | `/clock` 频率 ≥ `clock_min_rate_hz` |
| 公共 | 激光雷达 | frame == `frames.scan`、点数（`scan_expected_points` 非 0 时须精确相等，0 表示不限点数）、有效率 ≥ `scan_min_valid_ratio`、频率 ≥ `scan_min_rate_hz` |
| 公共 | 里程计 | `(odom, base)` frames、频率 ≥ `odom_min_rate_hz` |
| 公共 | 关节（话题非空时） | 数量（`joints_expected_count` 非 0 时须精确相等，0 表示至少 1 个）、频率 |
| 公共 | TF | mapping 查 `map → scan`；patrol 查 `map → base` |
| 公共 | 地图 `/map` | 宽高 ≥ 2、resolution 与 profile 误差 ≤1e-9、原点全有限 |
| 公共 | cmd_vel 类型 | `get_publishers_info_by_topic`：mapping 允许无发布者；patrol 必须存在发布者，且实际类型集合精确等于单一元素 `['geometry_msgs/msg/<cmd_vel_type>']`（如 `Twist` 或 `TwistStamped`，取决于 profile，混入其他类型会 FAIL） |
| mapping | SLAM | `/slam_toolbox/get_state` == active |
| patrol | 相机（`capture=camera_topic`） | 编码匹配（`camera_encoding` 非空时）、频率、图像年龄 ≤ `image_timeout_s` |
| patrol | AMCL | `/amcl/get_state` == active |
| patrol | Nav2 生命周期 | `profile.nav2.lifecycle_nodes` 全部 active |
| patrol | 导航 Action | `/navigate_to_pose` server ready |
| patrol | 电池（仅 `low_battery` 存在且 provider=`battery_topic` 时） | `BatteryState.percentage` 有限且在 0–1，样本年龄 ≤ `battery_timeout_s` |

本机实测：当前 `go2_sim` profile 下 **mapping 共 8 项**、**patrol 共 11 项**（电池项不启用，因为 provider 是 `scripted`）。

### 5.4 其他小模块

- `cmd_vel.py`：`build_command(cmd_vel_type, frame_id, stamp, linear_x, angular_z)` 构造 `Twist` 或 `TwistStamped`；mapping 的 `route_driver` 与 tools 的 `teleop_arrow` 共用。
- `pose_utils.py`：`waypoint_to_pose_stamped` 把 `Waypoint` 转 `PoseStamped`（依赖 `geometry_msgs`）；纯数学的四元数转换在 `big_ros2_core.pose_utils`。
- `odom_snapshot.py`：读一帧 `/odom` 打印一行 `位姿 x=… m  y=… m  朝向 …°     速度  前进 … m/s  转向 … rad/s`（只有 x/y 和朝向角度 yaw，不打印 z；速度为前进 `linear.x` 与转向 `angular.z`），`mapping/06_monitor.sh pose|live` 使用。
- `monitor.py`：通用位姿/事件订阅辅助，被 `big_patrol_monitor` 使用。

---

## 6. 导航层 `big_ros2_navigation`

### 6.1 参数生成流程（[params.py](../src/big_ros2_navigation/big_ros2_navigation/params.py)）

```text
build_params_file(site.profile, site.dock, site.nav2_overrides)      # overrides_path 非 None 时先读盘：yaml.safe_load(Path(...).read_text())
  → build_params(profile, dock, overrides)               # overrides 已是 dict（merge_overrides 不接收 Path）
    → load_template(distro)                              # share/config/nav2_params_<distro>.yaml
    → merge_overrides(template, overrides)               # 可选，overrides 非 None 时合并
    → build_param_rewrites(profile, dock, params)        # 从 profile/dock 推导改写表
    → apply_rewrites(params, rewrites)
  → 写临时 YAML（tempfile, delete=False）
  → navigation.launch.py 把临时路径作为 params_file 传给 nav2_bringup/bringup_launch.py
  → launch 结束时 OnShutdown 删除临时文件
```

**`merge_overrides` 类型校验**（[params.py:92](../src/big_ros2_navigation/big_ros2_navigation/params.py#L92)）：

- dict 递归合并；标量类型必须兼容（float 键接受 int 并转 float；bool 不当 int；bool/str/int 不跨类型）；
- 列表分两种：
  - **数值向量**（原列表非空且不全为字符串，如 `max_velocity`）：元素含义按位置固定，**长度必须一致**，逐个按标量规则校验；
  - **字符串列表**（插件名、critics 等）：允许增减并整体替换，元素必须是字符串；
- 模板中不存在的键允许新增，并在 stderr 打印警告（拼错的参数 Nav2 不会报错，只能靠这条警告发现）；
- 路径上某级已存在但不是映射 → 报错；任一步失败直接报错，不静默回退模板。

**`build_param_rewrites` 改写表**（[params.py:138](../src/big_ros2_navigation/big_ros2_navigation/params.py#L138)）：

- 按叶子键名全局替换：`robot_base_frame`、`base_frame_id`、`robot_radius`、`scan_topic`、`odom_topic`、`laser_max_range`、`laser_min_range`、`vx_max`、`wz_max`、字面键 `'initial_pose.x'`、`'initial_pose.y'`、`'initial_pose.yaw'`（注意它们本身带点号，是完整 key，不 split）；
- 按完整路径替换（同名叶子在不同节点含义不同；路径元组含完整层级如 `('local_costmap', 'local_costmap', 'ros__parameters', 'voxel_layer', 'scan', 'topic')` 和 `('global_costmap', 'global_costmap', 'ros__parameters', 'obstacle_layer', 'scan', 'topic')`）：`amcl.global_frame_id/odom_frame_id`、`bt_navigator.global_frame`、`behavior_server.global_frame/local_frame`、`global_costmap`/`local_costmap` 的 frame 与 scan topic（local 在 `voxel_layer`、global 在 `obstacle_layer`）、`collision_monitor` 的 `odom_frame_id/scan.topic/cmd_vel_out_topic`；
- jazzy 专属：
  - `docking_server.fixed_frame`、`docking_server.base_frame`；
  - 五个节点的 `enable_stamped_cmd_vel`：`controller_server`、`velocity_smoother`、`collision_monitor`、`behavior_server`、`docking_server`（都走 `nav2_util::TwistPublisher`；漏配会导致类型不匹配）；
- 速度上限两处都改：除了 `vx_max`/`wz_max`，还要改 `velocity_smoother.max_velocity` / `min_velocity` 的 x、yaw 分量（保留模板的 y 分量；模板列表必须 3 元素）；
- 如果模板缺少表里任何一个键 → `ParamsError`（防止模板与代码脱节）。

### 6.2 `navigation.launch.py`

[`navigation.launch.py`](../src/big_ros2_navigation/launch/navigation.launch.py) 在 `OpaqueFunction` 里：

1. 读取 `site` 参数（必填，`patrol.launch.py` 会传 resolved site.yaml 路径）；
2. `load_site_and_profile(site_ref)` → `require_map_file()`；
3. `use_sim_time` 为空则按 `profile.mode` 推导；
4. `build_params_file(profile, dock, nav2_overrides)`；
5. 调 `nav2_bringup/launch/bringup_launch.py`，传 `map`、`params_file`、`use_sim_time`、`autostart`、`use_composition`、`slam:=False`、`use_localization:=True`；
6. 用 `OnShutdown` 删除临时参数文件。

---

## 7. 场景入口 `big_ros2_bringup` 与 Go2 适配器

### 7.1 `mapping.launch.py`（[文件](../src/big_ros2_bringup/launch/mapping.launch.py)）

1. 生成描述时加载 site + `require('mapping')` + `resolve_adapter`；配置错误只打印一行 `错误: mapping.launch.py 无法启动：<原因>` 并退出码 1（不让 launch 包成 traceback，此时没有进程被启动）；
2. `adapter_arguments(site, spec)`：
   - 先放 `site.adapter_args` 的 `(key, value)`，再追加标准参数（`standard_args` 过滤后）：`use_sim_time`、`x_pose`/`y_pose`/`yaw`（来自 `dock.yaml`）——遍历 `spec.standard_args` 且该项存在于 `standard` 字典（只有 `use_sim_time/x_pose/y_pose/yaw` 四个）才追加；`world`（`supports_world` 时）、`headless`（`supports_headless` 时）只看这两个开关；**不传 `z_pose`**，用适配器默认 `0.0`；
   - 列表对传给 `IncludeLaunchDescription(launch_arguments=...)`，同名参数后者生效 → 标准参数优先，`adapter_args` 覆盖不了；
3. 同时启动：
   - 适配器 launch；
   - `big_ros2_mapping/slam.launch.py`（`slam_params_file=site.slam_params`、`use_sim_time`）；
   - `big_ros2_ros preflight --site <resolved site.yaml> --check-set mapping --timeout <check_timeout>`；
4. `RegisterEventHandler(OnProcessExit(target_action=preflight, on_exit=回调))`：回调里 `event.returncode == 0` 且 site 有 `rviz.mapping` 且 `use_rviz=true` 才启动 RViz；体检失败只打印日志，不启动 RViz，adapter/SLAM 保持运行方便排障。

launch 参数：`headless`（默认 `true`）、`use_rviz`（默认 `true`）、`use_sim_time`（默认按 profile）、`check_timeout`（默认 `90.0`）。

### 7.2 `patrol.launch.py`（[文件](../src/big_ros2_bringup/launch/patrol.launch.py)）

与 mapping 同构，差异：

- 启动前多 `require('navigation')`、`require('patrol')`、`require_task()`、`require_map_file()`；
- 启动 `navigation.launch.py`（传 `site` 与 `use_sim_time`）；
- preflight `--check-set patrol`；
- RViz 用 `site.rviz.patrol` 门控；
- launch 参数 `headless` 默认 `false`（注意脚本 `01_start.sh` 总是显式传 `headless:=`，所以以脚本为准）。

### 7.3 Go2 仿真适配器 `sim.launch.py`

`~/Desktop/big-ros2-extensions/src/big_ros2_go2_adapter/launch/sim.launch.py` 只负责“这台机器人”的仿真层：

1. 用 `xacro` 展开 site 的 world xacro 到临时 SDF 文件（`headless:=<bool>`），`OnShutdown` 删除临时文件；
2. 世界展开完成后（`OnProcessExit` 门控）启动：
   - `robot_state_publisher`（`robot_description` 由 `python3 -m big_ros2_go2_adapter.stand_pose --xacro .../go2_mapping.urdf.xacro` 生成）；
   - `ros_gz_sim create` 把模型（`-topic robot_description -name go2 -allow_renaming false -x/-y/-z/-Y`）生成进 Gazebo（`-allow_renaming false` 防止 Gazebo 里残留同名实体时被自动改名成 `go2_1`，导致按原名 `go2` 查找/桥接的对象错位）；
   - `gz sim -r -s -v 3 <world_sdf>` 服务端；`headless != true` 时再起 `gz sim -g -v 3` 图形端；
   - `ros_gz_bridge parameter_bridge`（配置文件 `config/go2_bridge.yaml`）；
   - `python3 -m big_ros2_go2_adapter.gait_anim` 步态动画节点；
3. `GZ_SIM_RESOURCE_PATH` 追加的是 `dirname(get_package_share_directory('big_ros2_go2_adapter'))`（share 的上一级）：URDF/xacro 里网格写的是 `package://big_ros2_go2_adapter/...`，转 SDF 后 Gazebo 可能按 `model://<adapter_pkg>/...` 解析，share 上一级目录正好让 `<adapter_pkg>/` 这一层能被找到；
4. 默认参数：`world=''`（由框架传入）、`headless='true'`、`use_sim_time='true'`、`x_pose/y_pose/z_pose/yaw='0.0'`。

### 7.4 `runtime.env` 与 profile 的关系

site 的 `runtime_env: pkg://big_ros2_go2_adapter/config/runtime.env` 经 `resolve_asset` 在扩展 install 的 share 下找到。脚本 source 它之后，`ROS_DOMAIN_ID=75`、CycloneDDS、`GZ_PARTITION=big_ros2_go2`、`GZ_IP=127.0.0.1` 生效，因此**所有终端（T1 启动、T2 驱动/存图/巡检、T3 监控）必须使用同一套环境**；用入口脚本启动会自动保持一致。

---

## 8. 建图工具

### 8.1 SLAM launch

`big_ros2_mapping/launch/slam.launch.py` 只是包含 `slam_toolbox/launch/online_async_launch.py`，参数文件来自 site 的 `slam_params.yaml`。`map_update_interval: 5.0` 意味着 `/map` 每 5 秒才可能更新一次——这直接决定了存图前要等待。

### 8.2 `map_check`（[map_check.py](../src/big_ros2_mapping/big_ros2_mapping/map_check.py)）

用法：

```bash
python3 -m big_ros2_mapping.map_check <地图.yaml> --site <site.yaml>
```

逻辑：

- 自己解析二进制 PGM（P5）头与像素（不依赖 Pillow/OpenCV）；
- 读取 YAML 的 `resolution`、`origin[0:2]`、`image`（要求 image 是同目录下的文件名）；
- 把世界坐标换算到像素格：`mx = floor((x - origin_x)/resolution)`，`my = height - 1 - floor((y - origin_y)/resolution)`；
- 像素值：`< 50` 障碍、`>= 250` 空闲、其余未知；
- 点位检查（对象包括全部 `waypoints`，**以及 `charging_point` 充电点**）：
  - 越界（`0 <= mx < width` 或 `0 <= my < height` 不满足）打印 `OUT_OF_MAP`，失败；
  - 中心像素必须 `>= 250`（`254` 空闲才算过；`205` 未知或 `<50` 障碍都判 `NOT_FREE`，失败）；
  - 局部空闲比例：取边长半径 `radius = max(1, int(0.3 / resolution))` 的**方形**窗口（当前 resolution 0.05 → 浮点商 `5.999999999999999` 被 `int` 截断为 **radius=5** → **11×11 格**、边长 0.55 m，贴边按地图边界截断），窗口内 `>= 250` 像素比例 `< 50%` 打印 `WARN`（不计入 `failures`，不判失败）；
- site 没有配置 task → 打印“未配置点位，跳过点位检查”，退出 0；
- 退出码：0 通过；1 有点位不可用；2 文件/格式/site 配置错误。

### 8.3 `map_promote`（[map_promote.py](../src/big_ros2_mapping/big_ros2_mapping/map_promote.py)）

目录约定（`<site>/map/` 下）：

```text
<name>.yaml + <name>.pgm                    正式地图
candidates/<时间戳>/<name>.yaml + .pgm      候选地图（map_check 没通过的会被 05_save_map 移到 rejected/）
rejected/<时间戳>/<name>.yaml + .pgm        未通过 map_check 的候选（promote 不读这个目录）
backup/<时间戳>/<name>.yaml + .pgm          转正时被替换下来的旧正式地图
```

```bash
python3 -m big_ros2_mapping.map_promote list     --maps-dir <site>/map --name <name>
python3 -m big_ros2_mapping.map_promote promote  --maps-dir <site>/map --name <name> [--candidate <时间戳>]
python3 -m big_ros2_mapping.map_promote rollback --maps-dir <site>/map --name <name> --to <时间戳>
```

安全规则：

- 候选必须是成对的（yaml+pgm 都在）；`NONE` 或 `BROKEN` 拒绝；
- 候选 YAML 的 `image:` 必须等于 `<name>.pgm`（防止保存后改名导致 `map_server` 加载失败）；
- 正式地图已存在时先把旧图备份到 `backup/<候选时间戳>/`，再原子替换（先写 `.tmp` 再 rename）；
- 正式地图原本已存在时，同一候选重复转正会被拒绝（`backup/<候选时间戳>/` 已存在）；首次建图（正式地图原本不存在）后不要重复转正同一候选，代码不会拒绝；
- 转正是**复制**候选到正式图，不会删除或移动 `candidates/<时间戳>/` 里的候选目录；因此裸 `--promote`（不带 `--candidate`）每次都会重新取 `candidates/` 里目录名最大的成对候选；
- 回退目标必须是成对备份（`backup/<时间戳>/` 下 yaml+pgm 齐全）；冷启动首次建图转正前没有正式图、不产生备份，所以对“第一次正式图”没有可回退的备份；
- 退出码：0 完成；1 拒绝执行；2 参数/读写错误。

### 8.4 `route_driver`（[route_driver.py](../src/big_ros2_mapping/big_ros2_mapping/route_driver.py)）

用法：

```bash
python3 -m big_ros2_mapping.route_driver --site <site.yaml> --route <路线.yaml>
```

- 路线文件字段：`linear_speed`、`angular_speed`（不得超过 profile.motion 上限）、`heading_tolerance`、`segment_timeout`、`odom_timeout`、`segments`（`turn` / `drive_x` / `drive_y`；每段有 `type` 和 `target`——`drive_x`/`drive_y` 的 `target` 是绝对 odom 坐标，另有 `heading`）；
- 节点设置 `use_sim_time = profile.use_sim_time`，订阅 odom、发布 cmd_vel（按 profile 的 `cmd_vel_type`，TwistStamped 带 header.frame_id/stamp）；
- 100 ms 定时器 `_tick`：
  - 等第一帧 odom（超过 `odom_timeout` 失败）；
  - **里程计断流保护**：`now - odom_received_at > odom_stale_after_s(odom_min_rate_hz)` → 立即停车并以失败结束（避免按冻结位姿盲开）；
  - 每段有 `segment_timeout`；
  - `turn`：`error = normalize(target - yaw)`，小于 `heading_tolerance` 进入下一段；角速度 `clamp(2.0*error)`；
  - `drive_x`/`drive_y`：根据 heading 的 cos/sin 符号判断是否到达目标；航向偏差 > 0.30 rad 时原地修正，否则前进并叠加比例角速度 `1.5*heading_error`；
- 停车指令在 `finally` 中无条件执行（连续发 5 次，`publish_stop_repeatedly(times=5)`）——正常完成、失败退出、Ctrl-C 三条路径都会发（因此显式关掉了 rclpy 默认信号处理并恢复 `SIGINT` 默认处理，保证停车指令发得出去）；
- 退出码：0 完成；1 失败/被中断；2 配置或路线解析错误。

---

## 9. 脚本体系与命令注解

所有入口脚本在 `$S` 下（`S` 是安装后的 share 路径）：

```bash
S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts
```

可用 `bash $S/<脚本> --help` 查看用法（`--help` 在任何环境加载之前返回，不依赖 ROS/Python/PyYAML）。

### 9.1 脚本清单

| 脚本 | 作用 | 关键参数 |
|---|---|---|
| `mapping/00_selftest.sh` | 残留检查 → 构建与测试（源码树存在时）→ launch 参数与安装产物 → site 自带测试 | `--site=`、`--no-build` |
| `mapping/01_start.sh` | 启动 mapping：适配器 + SLAM + preflight + 可选 RViz（前台 exec） | `--site=`、`--headless`、`--no-rviz`、`-- <launch 参数>` |
| `mapping/02_pre_drive_check.sh` | 建图前体检（映射到 `preflight --check-set mapping`） | `--site=`、`--timeout <秒>`（也支持 `--timeout=<秒>`）、`--verbose` |
| `mapping/03_record_bag.sh` | 录建图话题，Ctrl-C 后自动用 `ros2 bag info` 校验必备话题条数 | `--site=`、`--name=<标签>` |
| `mapping/04_drive.sh` | `auto`/`inner` 走 site 路线，`manual` 方向键遥控，`all` = auto+inner+manual；无参数时仅在交互终端（`-t 0`）出菜单（默认选项 3=`all`，最后进入 `manual` 方向键阶段；非 TTY 无参数报错退出 2） | `--site=`、模式 |
| `mapping/05_save_map.sh` | 无参数：体检 → 等 /map 更新（8 s）→ 保存候选 → `map_check`（不过的候选移到 `map/rejected/<时间戳>/`）；`--list/--promote/--rollback` 不查仿真、不跑 preflight，但仍需 `site_cli` 引导与校验通过 | `--site=`、`--list`、`--promote [时间戳]`（不支持 `--promote=<ts>` 写法）、`--rollback <时间戳>` |
| `mapping/06_monitor.sh` | 只读监控：`snapshot`（健康快照+位姿）、`services`（节点/话题/服务）、`live`（持续位姿+速度）、`pose`（一次性） | `--site=`、模式、`--interval=`（只支持等号形式，默认 2） |
| `mapping/07_cleanup.sh` | 检查/清理残留进程；不依赖 site 与运行环境 | `--kill`、`--force`（需与 `--kill` 同用） |
| `patrol/00_selftest.sh` | 同 mapping 版，`--need patrol`，检查 patrol launch 参数 | `--site=`、`--no-build` |
| `patrol/01_start.sh` | 启动 patrol：适配器 + 导航 + preflight + 可选 RViz（前台 exec） | `--site=`、`--headless`、`--no-rviz`、`-- <launch 参数>` |
| `patrol/02_run_patrol.sh` | patrol 体检（可跳过）→ `big_patrol_client` 跑完整巡检 | `--site=`、`--output-dir=DIR`、`--skip-precheck` |
| `patrol/03_monitor.sh` | 只读巡检监控：事件 + 定时位姿 | `--site=`、`--interval`（argparse，等号/空格均可，默认 2.0） |
| `patrol/04_record_bag.sh` | 录巡检话题，Ctrl-C 后校验 | `--site=`、`--with-camera`、`--name=` |
| `patrol/05_cleanup.sh` | 同 `07_cleanup.sh` | `--kill`、`--force` |

另外，`big_ros2_tools` 自带一个通用只读脚本 `health_snapshot.sh`（安装后位于 `<ws>/install/big_ros2_tools/share/big_ros2_tools/scripts/health_snapshot.sh`），不在上面 14 个 `$S` 入口之列：被 `06_monitor.sh snapshot` 和 `02_pre_drive_check.sh --verbose` 调用。它不 source `_common.sh`、不解析 site，只检查 PATH 里有 `ros2`；参数为 `--duration[=<秒>]`（默认 3）、可重复的 `--lifecycle[=<节点>]` 和位置参数话题列表，输出节点/lifecycle/话题/指定话题 hz 摘要。

### 9.2 入口脚本参数处理顺序（契约固定）

1. 最前面扫描 `-h|--help`，命中直接打印并退出 0（不 source `_common.sh`、不调 `site_cli`、不依赖 ROS/Python/PyYAML）；
2. 从参数取出 `--site=<id|路径>`（支持 `--site X` 和 `--site=X`），export `BIG_ROS2_SITE`；
3. 声明 `big_common_need`：`mapping/` 下为 `mapping`，`patrol/` 下为 `patrol`，两个 cleanup 为 `none`；
4. `source _common.sh`：推导 `<ws>` → 阶段 A bootstrap → source `runtime_env` → `site_cli validate --need`；`need=none` 时三步全跳过；
5. 再解析其余参数。

预扫描的边界细节（第 1、2 步）：扫描时不把 `--` 当分隔符——`--` 之后出现 `-h`/`--help` 仍会被脚本截获直接退出 0，`--` 之后的 `--site` 也会被剥成 site 配置参数而不是 launch 参数；孤立的 `--site`（后无值）会因 `shift 2` 在 `set -e` 下以退出码 1 结束（无自定义报错文案），`--site=` 空串不覆盖已有 `BIG_ROS2_SITE`。此外第 5 步发生在 `source _common.sh` **之后**：除两个 cleanup 外的脚本传未知参数时，会先完成 bootstrap / `runtime.env` / `site_cli validate` 再报 `不认识的参数` 退出 2（对没有 `--` 分支的脚本，参数里单独留个 `--` 也会走这条路径退出 2）。

`_common.sh` 另外提供：

- `big_common_source_safe`：source 前保存/恢复 `set -u` 状态（ROS setup 文件会引用未定义变量，`set -u` 下直接 source 会静默退出）；
- `big_common_require_no_leftovers`：按收紧后的命令行正则查残留——框架模块带解释器前缀（`python[0-9.]* -m big_ros2_mapping.(route_driver|map_check|map_promote)`，以及通用的适配器后台模块 `python[0-9.]* -m <…>adapter.<模块>`，例如 `gait_anim`），框架可执行文件按安装路径 `lib/<pkg>/<exe>` 匹配；第三方程序锚定子命令或路径特征（`ros2 launch ` 带尾随空格、`ros2 bag record`、`gz sim -`、`lib/ros_gz_(sim|bridge)/`、`lib/slam_toolbox/`、`lib/rviz2/rviz2` 或 `rviz2 -d`、`lib/robot_state_publisher/`、Nav2 各 `包名/可执行文件` 段）；匹配前排除脚本自身与祖先进程 PID。这样 `rg -n "gz sim"`、`grep -rn "ros2 launch"`、`vim route_driver.py` 等日常命令不会再被误判，但若特意搜索完整命令串（如 `rg "gz sim -"`）仍可能命中；
- `big_common_require_sim`：按 site 的 `runtime_pattern`（当前 `gz sim -`）确认仿真在跑；同样走 `big_common_matching_processes` 排除自身与祖先进程（避免把自身/外层命令行里含 pattern 的脚本误判成仿真在跑），匹配不到时报 `仿真/运行环境没在跑` 并返回 1；
- `big_common_stop_processes`：对匹配到的所有 PID **作为整体按阶段**处理（不是逐个 PID 各自走完周期）：先给全部目标 PID 发 SIGINT → 进入共用的最多 8 s 等待循环（每轮查剩余残留）→ 对剩余的发 SIGTERM → 共用最多 5 s 循环 →（`force=1` 时）SIGKILL 并等 1 s 复查；函数自身末尾固定返回 0，是否清干净由调用它的 cleanup 脚本根据残留列表决定退出码。它只对正 PID 发信号，不对整个进程组发负 PID 信号（避免误杀共享同一 PGID 的交互 shell）；它依赖 launch 收到 SIGINT 后自行级联退出子进程。若 launch 已被强杀或子进程成了孤儿，`gait_anim` 这类 Python `-m` 子进程也能被上述 `*adapter.*` 模式直接匹配并收到信号；
- `big_common_site_get`：封装 `site_cli get`，脚本不自己解析 YAML。

### 9.3 常用参数注解

- `--site=go2_factory_20x15`：按 id 解析时依次尝试 `<cwd>/<ref>` 与 `<ws>/<ref>`（候选是目录则补 `/site.yaml`），两者都不是文件且 `<ref>` 是单段名字时查 `<BIG_ROS2_SITES_DIR>/<ref>/site.yaml`（`BIG_ROS2_SITES_DIR` 默认 `<ws>/sites`，常见落点即 `<ws>/sites/go2_factory_20x15/site.yaml`）；也可传目录或绝对路径 `--site=/path/site.yaml`；不传则用环境变量 `BIG_ROS2_SITE`；
- `--headless`：给 01_start 传 `headless:=true`（关 Gazebo GUI）；不加则开 GUI（脚本显式传 `headless:=false`）；
- `--no-rviz`：给 01_start 传 `use_rviz:=false`；不加则体检通过后启动 RViz；
- `--output-dir=DIR`：`02_run_patrol.sh` 参数，内部转成 ROS 参数 `-p output_dir:=DIR`；相对路径按 `workspace_root` 解析；
- `--skip-precheck`：跳过 02_run_patrol 的 30 s patrol 体检（01_start 内部的体检/RViz 门控仍会发生）；
- `--force`：必须与 `--kill` 一起用。

---

## 10. 实操 A：建图闭环（一步一步）

> 建议开两个终端。T1 跑长驻的 `01_start.sh`，T2 跑驱动/保存/检查命令。所有脚本都会自己加载 `runtime.env`；只有手动跑 `ros2` 命令时才需要按 2.4 节手动 source。

先定义一个方便变量（每个终端都执行）：

```bash
S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts
```

### 步骤 1：自测（在 T2 执行一次即可）

```bash
bash $S/mapping/00_selftest.sh --site=go2_factory_20x15 --no-build
```

预期输出（本机实测）：

```text
校验通过: go2_factory_20x15 (mapping)

==> 1/4 残留进程检查
  [OK]   没有上一轮留下的进程
  [OK]   按 --no-build 跳过构建与测试

==> 3/4 launch 参数与安装产物
  [OK]   launch 参数和安装脚本齐全

==> 4/4 场地测试
..................................                                       [100%]
34 passed in 2.13s

  [OK]   自测通过
```

如果这里失败，先按错误提示修（残留进程 → `07_cleanup.sh --kill`；构建缺失 → 先做第 2 节）。

### 步骤 2：启动建图（T1，前台运行）

```bash
bash $S/mapping/01_start.sh --site=go2_factory_20x15 --headless --no-rviz
```

启动内容（并发）：Gazebo 服务端 + Go2 模型 + 桥接 + 步态动画 → SLAM Toolbox → mapping preflight → 通过后才会启动 RViz（这里 `--no-rviz` 关闭）。

等待终端出现：

```text
mapping 体检通过（用时 ... s）：8 项全部正常
```

本机实测约 11.7 s。**保持 T1 运行**。要停止时在 T1 按 `Ctrl-C`（进程组 SIGINT，退出码 0）。

### 步骤 3：二次体检（T2）

```bash
bash $S/mapping/02_pre_drive_check.sh --site=go2_factory_20x15 --verbose
```

- `--verbose` 会先打印 `health_snapshot.sh` 的话题健康快照，再跑 `preflight --check-set mapping`；
- 结果应输出 8 项 `[PASS]`。

### 步骤 4：（可选）监控

```bash
# 一次性健康快照 + 位姿
bash $S/mapping/06_monitor.sh --site=go2_factory_20x15 snapshot

# 节点/话题/服务列表
bash $S/mapping/06_monitor.sh --site=go2_factory_20x15 services

# 持续打印位姿与速度（每 2 秒），Ctrl-C 退出
bash $S/mapping/06_monitor.sh --site=go2_factory_20x15 live --interval=2
```

### 步骤 5：（可选）录包

在 T3 执行；Ctrl-C 结束时会自动检查 `/scan`、`/odom`、`/tf` 等必备话题条数：

```bash
bash $S/mapping/03_record_bag.sh --site=go2_factory_20x15 --name=first_map
```

录包写到 `<BIG_ROS2_OUTPUT_ROOT>/bags/`（默认 `~/Desktop/big-ros2/bags/`）。

### 步骤 6：让机器人走图（T2）

自动路线：

```bash
bash $S/mapping/04_drive.sh --site=go2_factory_20x15 auto
```

- `auto` 对应 `site.auto_route`（`routes/auto.yaml`，外圈主回环）；路线文件注释说明全程约 105 m、0.25 m/s，约 7.5 分钟；
- 脚本会先检查 `runtime_pattern`（仿真在跑）、再检查没有遥控/路线驱动在跑，然后运行 `python3 -m big_ros2_mapping.route_driver`；
- 走完自动停车并返回 0；Ctrl-C 会先发停车指令再返回 1。

也可以走内侧路线或手动：

```bash
bash $S/mapping/04_drive.sh --site=go2_factory_20x15 inner
bash $S/mapping/04_drive.sh --site=go2_factory_20x15 manual   # 方向键遥控，需要交互式终端
# all = auto + inner + manual；无参数在 TTY 下出菜单
```

遥控键位：`↑` 前进、`↓` 后退、`←` 左转、`→` 右转、空格停车、`Ctrl-C` 退出；速度/超时/频率来自 `site.teleop`（0.25 m/s、0.8 rad/s、0.6 s、10 Hz）。

> 走图结束后，在地图闭环里建议把车停在充电点（路线终点就是 dock），并等待至少一个 `/map` 更新周期。

### 步骤 7：保存候选地图并检查（T2，T1 保持运行）

```bash
bash $S/mapping/05_save_map.sh --site=go2_factory_20x15
```

脚本内部顺序（[05_save_map.sh](../src/big_ros2_bringup/scripts/mapping/05_save_map.sh)）：

1. 检查仿真在跑（`require_sim`）、没有驱动在跑；
2. 跑 `preflight --check-set mapping --timeout 30`（脚本内超时取 `${BIG_ROS2_SAVE_CHECK_TIMEOUT:-30}`，默认 30 s）；
3. 生成时间戳 `YYYYMMDD_HHMMSS`，`sleep 8` 等 `/map` 更新（SLAM 的 `map_update_interval=5.0`，避免刚停稳就存旧图）；
4. 创建 `map/candidates/<时间戳>/`，运行 `ros2 run nav2_map_server map_saver_cli -f <candidate>/<map_name>`（保存后**不要改名**，YAML 的 `image:` 已写成 `<map_name>.pgm`）；若 `map_saver_cli` 失败，脚本会先删掉残留的半成品 `.yaml`/`.pgm` 再 `rmdir` 空目录（删不掉也不留坏 yaml 在目录里），报错退出 1；
5. `python3 -m big_ros2_mapping.map_check <candidate>.yaml --site <site.yaml>`；若没通过，自动把整个候选目录移到 `map/rejected/<时间戳>/`（`rejected/` 不在 `map_promote` 的扫描范围内，**不会被 `--promote` 选中**），打印失败原因并退出 1（万一移动失败，会额外 WARN 提示候选还在 `candidates/` 下、切勿用裸 `--promote`）；
6. `map_check` 通过后打印候选目录和带时间戳的手动转正命令。候选目录在 `--promote` 后仍会保留（复制而非移动）。

### 步骤 8：验收、转正、回退

```bash
# 查看正式地图状态、候选与备份
bash $S/mapping/05_save_map.sh --site=go2_factory_20x15 --list

# 转正最新成对候选（只取 candidates/ 下时间戳目录名最大的那份；rejected/ 不参与）
bash $S/mapping/05_save_map.sh --site=go2_factory_20x15 --promote

# 转正指定候选：把下面 TS 的值换成 --list 或存图末尾打印的时间戳（直接粘贴含 <尖括号> 的占位符会被 shell 当成重定向报错）
TS=20261222_153000
bash $S/mapping/05_save_map.sh --site=go2_factory_20x15 --promote "$TS"

# 回退到某次备份（时间戳取 --list 里 backup 的目录名；同样把值换成真实备份时间戳）
BK=20261222_153000
bash $S/mapping/05_save_map.sh --site=go2_factory_20x15 --rollback "$BK"
```

转正与回退注意：

- 正式地图原本已存在时，`--promote` 先把旧正式图备份到 `map/backup/<候选时间戳>/` 再原子覆盖；本仓库自带的 `go2_factory_20x15` 原本就有正式图，所以第一次转正就会产生备份，`--rollback` 可用；
- **冷启动首次建图**（原本没有正式 `map.yaml`/`map.pgm`）转正时不产生备份，所以对第一次转正后的地图没有 `--rollback` 目标——这是正常的，后续再转正一次才有备份可回退；
- 同一候选重复转正（已有同名 `backup/<时间戳>/`）会被拒绝，防止覆盖当时的备份；回退后正式图变回备份内容；
- `--list/--promote/--rollback` 不查仿真、不跑 preflight，也不查残留驱动，**但仍要过脚本引导里的 `site_cli` 校验**（`site.yaml` 里配了 `task_config` 就会连 task 一起校验）。若 `task.yaml` 改坏挡住了回退，见 13 节排障表里的直调 `map_promote` 恢复命令。

验证文件（手动终端）：

```bash
ls -l ~/Desktop/big-ros2-sites/go2_factory_20x15/map/
ls -l ~/Desktop/big-ros2-sites/go2_factory_20x15/map/candidates/ ~/Desktop/big-ros2-sites/go2_factory_20x15/map/backup/
# map_check 没通过的候选在：
ls -l ~/Desktop/big-ros2-sites/go2_factory_20x15/map/rejected/ 2>/dev/null || true
```

### 步骤 9：收尾

先在 T1 按 Ctrl-C 正常停栈（launch 收到 SIGINT 会级联停子进程）。然后在 T2 只跑**检查**确认残留情况：

```bash
bash $S/mapping/07_cleanup.sh
```

- 输出 `没有残留进程` 时退出 0，直接继续下一步；
- 若有残留，该脚本退出码是 **1**（并打印残留 PID 和提示），确认都是上一轮建图进程后再跑 `bash $S/mapping/07_cleanup.sh --kill`（SIGINT → 等待 8 s → SIGTERM → 等待 5 s）；还有残留再 `--kill --force`；
- **不要把检查命令和 `--kill` 用 `set -e` 串在一段脚本里盲贴**，因为“有残留”本来就是检查脚本的退出码 1。

---

## 11. 实操 B：巡检闭环（一步一步）

前提：`map/map.yaml` 与 `map.pgm` 存在（建图闭环已完成转正）；`task.yaml`、`measurements.yaml` 已配置。

### 步骤 1：patrol 自测（T2）

```bash
bash $S/patrol/00_selftest.sh --site=go2_factory_20x15 --no-build
```

- `--need patrol` 会检查 task 与正式地图存在；
- 会校验 `patrol.launch.py --show-args`、适配器 launch `--show-args`、安装脚本可执行、site 自带 tests。

### 步骤 2：启动巡检场景（T1，前台运行）

```bash
bash $S/patrol/01_start.sh --site=go2_factory_20x15 --headless --no-rviz
```

启动内容：Go2 适配器（Gazebo + 模型 + 桥接 + 步态）→ `navigation.launch.py`（地图 + AMCL + Nav2 12 个生命周期节点）→ patrol preflight → 通过后可选 RViz。

等待终端出现（本机实测约 13.1 s，11 项全过）：

```text
---------------- patrol 体检 ----------------
[PASS] 仿真时钟：...
[PASS] 激光雷达：frame=base_scan，360 点，有效 360（100%），10.0 Hz
[PASS] 里程计：odom → base_footprint，...
[PASS] 关节状态：12 个关节，...
[PASS] 相机：640 × 480，rgb8，...
[PASS] TF：map → base_footprint 可以变换
[PASS] 地图：... 格，0.05 m/格，...
[PASS] 定位（AMCL）：/amcl/get_state 状态 active；要求 active（3）
[PASS] Nav2 生命周期：12 个节点都是 active
[PASS] Nav2 动作服务器：/navigate_to_pose 可用
[PASS] cmd_vel 类型：/cmd_vel 实际类型 geometry_msgs/msg/Twist；要求 geometry_msgs/msg/Twist
patrol 体检通过（用时 ... s）：11 项全部正常
```

**保持 T1 运行**。停止用 `Ctrl-C` 或 `patrol/05_cleanup.sh --kill`。

### 步骤 3：（可选）先看解析后的巡检配置

```bash
# 手动终端（已按 2.4 节 source runtime.env）：
ros2 run big_ros2_patrol big_patrol_config_summary --site go2_factory_20x15
```

能看到 12 个点位、每个点的动作与光照值、充电点、重试/拍照/充电/低电量策略。

### 步骤 4：监控（T3，可选）

```bash
bash $S/patrol/03_monitor.sh --site=go2_factory_20x15 --interval=2
```

监控订阅 `/patrol/event`（JSON 事件）并定时打印 TF 位姿、进度、成功/跳过计数、电量（`simulated=true` 时带“（模拟）”，真实电量不带后缀）、最终状态。Ctrl-C 退出，不影响巡检客户端。

### 步骤 5：跑巡检（T2）

```bash
bash $S/patrol/02_run_patrol.sh --site=go2_factory_20x15
```

脚本流程：

1. 检查仿真在跑（`runtime_pattern`）；
2. 检查没有另一个 `big_patrol_client` 在运行；
3. 默认先跑 `preflight --check-set patrol --timeout 30`（`--skip-precheck` 可跳过）；
4. `exec ros2 run big_ros2_patrol big_patrol_client --site "$BIG_ROS2_SITE"`。

可选参数：

```bash
# 自定义结果父目录（相对路径按 workspace root 解析）
bash $S/patrol/02_run_patrol.sh --site=go2_factory_20x15 --output-dir=/tmp/patrol_out

# 跳过 precheck
bash $S/patrol/02_run_patrol.sh --site=go2_factory_20x15 --skip-precheck
```

本 site 的预期执行过程（与引擎逻辑一致）：

1. 逐点导航到 12 个点（起点 dock `(9.4, 2.15, 0)`）；
2. 每个点动作 `[check_conditions, capture]`：
   - 等停稳（最多 `settle_timeout_s=8.0`）；
   - 等新鲜相机帧（`image_timeout_s=5.0`）；
   - 条件：`motion_stable` → `image_fresh` → `illumination_range`；
   - 第 4 个点 `machine_nc_left`（`illumination_lux=80`）会先失败一次并记录 `condition_adjusted`（gain 1.0 → 1.5），第二次通过（effective 120 lux）；
   - 拍照保存 `images/<waypoint>.png`，报告里写 synthetic 测量字段；
3. 第 4 个点之后触发低电量（`scripted` 读到 15.0% < 20%）：`battery_low`（模拟）→ 写 `progress.json`（`phase: recharging`）→ 导航回充电点 → `recharge_succeeded` → 模拟充电（10 s，15% → 100%）→ `progress.json` 更新为 `phase: resumed, battery_percent: 100.0` → `resume_started` → 继续剩余点位；
4. 全部点位结束后最终返航充电：导航回充电点 → 模拟充电从 `charging.initial_percent=35.0` 到 100%；
5. 终端打印巡检结果摘要（每个点成功/跳过、照片路径、曝光调整、充电行、结果目录、最终状态）；
6. 退出码：
   - `0`：`succeeded` 或 `completed_with_skips`；
   - `130`：`interrupted`（Ctrl-C）；
   - `1`：其它失败（包括配置加载失败、`charge_failed`、`recharge_failed`、`failed`）。

> Ctrl-C 行为：第一次 SIGINT 请求优雅停止（取消当前导航、等待工作线程收尾，保存已有记录，退出码 130）；第二次 SIGINT 恢复默认处理立即结束。`node.py` 的 `StopFlag` 实现这个两段逻辑。

### 步骤 6：检查结果产物

默认结果目录 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results/<run_id>/`，本机即 `~/Desktop/big-ros2/patrol_results/<run_id>/`：

```text
patrol_results/<run_id>/
├── images/<waypoint_id>.png     # 每个含 capture 且成功的点一张；本 site 预期 12 张
├── records.jsonl                # 逐条事件（一行一个 JSON）
├── summary.json                 # 最终总结（含 site/task/counts/points/recharge/charging/status）
└── progress.json                # 仅触发低电量时写
```

验证命令：

```bash
ls -l ~/Desktop/big-ros2/patrol_results/
LATEST=$(ls -1 ~/Desktop/big-ros2/patrol_results/ | sort | tail -1)
ls -l ~/Desktop/big-ros2/patrol_results/$LATEST/
ls -l ~/Desktop/big-ros2/patrol_results/$LATEST/images/

python3 -m json.tool ~/Desktop/big-ros2/patrol_results/$LATEST/summary.json | head -60
tail -n 8 ~/Desktop/big-ros2/patrol_results/$LATEST/records.jsonl
cat ~/Desktop/big-ros2/patrol_results/$LATEST/progress.json
```

关注点：

- `summary.json`：`status` 应为 `succeeded`；`counts.total == 12`、`counts.succeeded == 12`、`counts.skipped == 0`；`recharge.status == "charged"`、`recharge.simulated == true`；`charging.status == "charged"`；`machine_nc_left` 的 `condition_adjustments` 非空、`exposure_gain == 1.5`、`effective_lux == 120.0`；
- `records.jsonl`：能找到 `battery_low`、`progress_saved`、`recharge_started`、`recharge_succeeded`、`charging_started/progress/complete`、`resume_started`、`return_started/succeeded`、`run_finished`；
- `progress.json`：最终 `phase: "resumed"`、`battery_percent: 100.0`；
- `images/`：12 个 PNG（`machine_nc_left.png` 等）。

### 步骤 7：（可选）录巡检包

```bash
bash $S/patrol/04_record_bag.sh --site=go2_factory_20x15 --with-camera --name=full_patrol
```

必备话题：`/scan`、`/odom`、`/tf`、`/amcl_pose`、`/patrol/event`（加 `--with-camera` 再加相机话题）；Ctrl-C 后自动校验条数。

### 步骤 8：收尾

```bash
# T1 Ctrl-C，或：
bash $S/patrol/05_cleanup.sh --kill
```

---

## 12. 巡检引擎核心逻辑（`big_ros2_patrol`）

### 12.1 `PatrolClient` 节点装配（[node.py](../src/big_ros2_patrol/big_ros2_patrol/node.py)）

- `build_patrol_client`：加载 site → `profile.require('navigation')`、`require('patrol')`、`site.require_task()`、`site.require_map_file()`；失败时 `run()` 打印“巡检没有启动：<原因>”并返回 `failed`（退出码 1，**不建结果目录**）；
- `PatrolClient.__init__`（第 54 行）：
  - 声明 ROS 参数 `output_dir`（默认空串）；
  - 创建 `/patrol/event` 发布者（`std_msgs/String`，JSON）；
  - `TopicSampler(self, profile)`；
  - `Nav2NavigateToPose(self, 'navigate_to_pose')`；
  - `build_payload(profile, site, task, sampler)` 拆出四个 provider；
  - `RunReporter(resolve_output_dir(output_dir), new_run_id(), site=site.site_name, task=task.name)`；
  - 构造 `PatrolEngine`，注入 `nav/sampler/四个 provider/reporter/event_sink/clock=time.monotonic/interrupted/interrupt_reason`。
- `resolve_output_dir(explicit)`（第 41 行）：
  - explicit 非空：相对路径按 `resolve_workspace_root()`（`workspace_root`）解析；
  - 否则 `$BIG_ROS2_OUTPUT_ROOT`（未设则 workspace_root）/`patrol_results`；
  - 结果目录是 `<output_dir>/<run_id>/`。
- 线程模型（`run()` 第 172 行）：
  - 主线程创建 `SingleThreadedExecutor`，把节点加进去；后台 daemon 线程运行 `node.run_mission()`；
  - 主线程 `_spin_until(executor, lambda: stop.set or not worker.is_alive(), stop)`，每 0.1 s `spin_once`；
  - 所以所有订阅回调、定时器、TF 查询都在主线程执行器里；后台线程拿到的都是加锁快照；
  - 收到第一次 SIGINT：`StopFlag.handle` 置位 → 主线程退出循环 → `node.request_stop()`（置 `_stop_requested` 并取消当前导航）→ 最多等 `SHUTDOWN_TIMEOUT_S=30 s`，期间继续 spin 让 TF/回调可用 → 移除节点、shutdown、destroy；若 30 s 内工作线程仍未结束，`outcome` 为空，打印 `巡检线程没有正常结束，结果不完整` 并返回 `'failed'`（此时退出码是 1 而不是 130）；
  - 第二次 SIGINT：恢复 `SIG_DFL` 并重新给自己发 SIGINT 直接结束。
- 事件 sink `_sink_event`：把记录写日志（`_failed/_skipped` 用 warning，其余 info；`traceback` 字段额外 `log.error`），并发布到 `/patrol/event`；发布失败仅记 warning，不影响引擎。

### 12.2 `PatrolEngine`（[engine.py](../src/big_ros2_patrol/big_ros2_patrol/engine.py)）

构造注入：`task, profile, site, nav, sampler, capture, measurements, battery, charging, reporter, event_sink, clock, interrupted, interrupt_reason=None`。**不 import rclpy**，可完全用假对象单测。

主流程 `run()`（第 388 行）→ `_execute()`（第 348 行）：

```text
run():
  emit run_started(total, charging_point, output_dir)
  try:
    status = _execute()
  except Exception:
    emit run_failed(reason, traceback=完整调用栈)   # 引擎边界，不崩溃
    status = 'failed'
  emit run_finished(status, counts, charging=...)
  summary = reporter.finish(status, charging, recharge)   # 写 summary.json
  return status

_execute():
  等 nav.server_ready() 直到 server_wait_timeout_s
    超时 → 若被中断 → mark_interrupted；否则 emit run_failed → 'failed'
  for index, wp in enumerate(waypoints, 1):
    if interrupted → mark_interrupted
    emit point_started(name, index, total, device)
    arrived, reason = nav.go_to(wp, frame_id, max_retries, navigation_timeout_s,
                                server_wait_timeout_s, emit, interrupted)
    if interrupted → mark_interrupted
    if arrived: _inspect(wp)
    else: _skip(wp, reason)
    if interrupted → mark_interrupted
    if low_battery and wp.name == low_battery.after_waypoint:
       reading = battery.sample(wp)
       if reading is None: emit battery_unsupported(未收到有效电量读数)   # 继续
       elif reading < threshold_percent:
         status = _handle_low_battery(index, total, reading)
         if status is not None: return status   # recharge_failed / interrupted
  return _return_and_charge()
```

### 12.3 `_inspect(wp)`（第 93 行）与 `actions`

按 `wp.actions` 集合处理：

| actions | 行为 |
|---|---|
| 省略（默认 `[check_conditions, capture]`） | 等停稳 → 等新鲜图 → 条件评估 → 通过后拍照 → `photo_saved` |
| `[capture]` | 等停稳 → 等新鲜图 → 直接拍照（不评估条件）；`condition_adjustments=[]`、`effective_lux=null` |
| `[check_conditions]` | 等停稳 → 等新鲜图（若 `image_fresh` 在 conditions 中）→ 条件评估（失败可调整曝光/重试）→ 通过后取 TF 位姿 → `conditions_passed`；`photo=null`、`measurements=null` |
| `[]` | 只取 TF 位姿（`lookup_pose` 失败直接 skip，不重试）→ 写 succeeded 点结果 → `point_visited`；`photo=null`、`measurements=null`、`exposure_gain=1.0`、`effective_lux=null` |

循环细节：

- attempt 范围 `1 .. max_retries+1`；
- 每次 attempt 开头：若 `check_conditions` 或 `capture` 存在：
  - `_wait_until(_stable, settle_timeout_s)`（等待期间可被中断）；
  - 仅当 `capture in actions` 或 `image_fresh in conditions` 时，再 `_wait_until(sampler.image_fresh(image_timeout_s), image_timeout_s)`；
- 条件失败：`emit condition_failed(reason, effective_lux, exposure_gain)`；如果 `attempt > max_retries` 直接 break；否则若 `result.next_gain` 非空则更新 gain、记 `adjustments.append(reason)`、`emit condition_adjusted(previous_gain, exposure_gain)`，然后 `continue`（即使没有 next_gain 也会继续重试）；
- `check_conditions` 通过但无 `capture`：`sampler.lookup_pose(task.frame_id, profile.frames.base)`；失败 `emit pose_failed`，还有次数 `continue`，否则 break（最终 skip 的 reason 用这次失败原因）；
- 有 `capture`：`measurement_fields = measurements.report_fields(wp, run_id)`；`capture.capture(...)`；成功写入：
  - `photo`、`measurements`、`actual_pose`、`timestamp`、`exposure_gain`、`effective_lux`（仅当 actions 含 `check_conditions` 且非 None 时四舍五入 1 位，否则 null）、`condition_adjustments`；
  - `emit photo_saved`；
  - 失败：`emit capture_failed(reason)`，还有次数 `continue`，否则 break；
- 循环结束仍未成功且未中断 → `_skip(wp, reason)`，写 skipped 点结果 + `emit point_skipped`。

点结果（succeeded）统一字段：`name/device/status/target_pose/actual_pose/timestamp/photo/measurements/exposure_gain/effective_lux/condition_adjustments`。

### 12.4 低电量处理 `_handle_low_battery`（第 220 行）

触发条件：轮询到 `wp.name == low_battery.after_waypoint` 之后，调用 `battery.sample(wp)`（`scripted` 只在该点返回配置值；`battery_topic` 从 Sampler 取数），且值 `< threshold_percent`。

顺序：

1. `emit battery_low(battery_percent, threshold_percent, simulated=battery.simulated)`；
2. 写 `progress.json`（完整含 `run_id`、`reason='low_battery'`、`phase='recharging'`、`updated_at`、`triggered_after`、`battery_percent`、`threshold_percent`、`total`、`completed`、`remaining`、`next_waypoint`、`charging_point`；注意 `completed` 是 `{'name','status','photo'}` 字典列表，`remaining` 才是名称列表）；
3. `emit progress_saved`；
4. 构造 `recharge` 字典（`status='returning'`、`simulated`、`charging=None` 等），`emit recharge_started`；
5. `nav.go_to(charger, ...)`：
   - 被中断 → `mark_interrupted`；
   - 失败 → `recharge.status='not_reached'`（同时 `recharge['reason']` 被覆盖为导航失败原因），`emit recharge_failed` → 返回 `'recharge_failed'`（引擎以该状态结束）；
6. `emit recharge_succeeded`；`recharge.status='charging'`；调 `charging.charge(charger, duration_s, recharge_charging, reading, emit, interrupted, reason='low_battery')`：
   - `charged`：`recharge.status='charged'`；`progress.json` 更新 `phase='resumed'`、`battery_percent=100.0`；`emit resume_started`；返回 `None` 让主循环继续下一个点；
   - `manual`：`recharge.status='manual'`；`recharge.charging={'status':'manual','battery_percent':None,'simulated':False}`；`progress.json` 更新 `phase='recharge_manual'`（电量保持 reading）；`emit recharge_failed(reason='manual charging required')`；返回 `'recharge_failed'`；
   - `interrupted`：`recharge.status='interrupted'`；`mark_interrupted()`；返回 `'interrupted'`（`progress.json` 不重写，`phase` 保持 `recharging`）。

### 12.5 最终返航 `_return_and_charge`（第 310 行）

- `charging_point is None` → `charging.status='skipped'`，返回 `succeeded`/`completed_with_skips`；
- 否则 `return_started` → `nav.go_to(charger)`：
  - 中断 → `mark_interrupted`；
  - 失败 → `charging.status='not_reached'`，`return_failed` → 返回 `'charge_failed'`；
- `return_succeeded` → `charging.charge(..., initial_percent=task.policy.charging.initial_percent, ..., reason='')`：
  - `charged` → `charging.status='charged', battery_percent=100.0` → 返回点位状态；
  - `manual` → `charging={'status':'manual','battery_percent':None,'simulated':False'}`，`emit charging_manual_required` → 返回点位状态（注意：**最终返航进 manual 分支最终状态仍是 `succeeded`/`completed_with_skips`、退出码 0**，与上面 12.4 中途低电量 manual 返回 `recharge_failed`/退出码 1 不同）；
  - `interrupted` → `charging.status='interrupted'`，`mark_interrupted()` → `'interrupted'`。

### 12.6 状态词表与事件

最终状态：`succeeded / completed_with_skips / charge_failed / recharge_failed / failed / interrupted`。

`charging.status`：`not_started / charging / charged / manual / not_reached / interrupted / skipped`。

`recharge.status`：`returning / charging / charged / manual / not_reached / interrupted`。

`progress.json.phase`：`recharging / resumed / recharge_manual`（中断不重写进度文件）。

事件（`records.jsonl`，一行一个 JSON，字段含 `run_id/timestamp/event/point/attempt/...`）：

- 生命周期：`run_started`、`run_finished`、`run_failed`（异常时带 `traceback`）、`run_interrupted`；
- 点位：`point_started`、`point_skipped`、`photo_saved`、`conditions_passed`、`point_visited`（每个成功点位恰好触发这三个之一）、`condition_failed`、`condition_adjusted`、`pose_failed`、`capture_failed`；
- 导航：`navigation_started`、`navigation_succeeded`、`navigation_failed`；
- 电量/充电：`battery_low`、`battery_unsupported`、`progress_saved`、`recharge_started`、`recharge_succeeded`、`recharge_failed`、`resume_started`、`return_started`、`return_succeeded`、`return_failed`、`charging_started`、`charging_progress`、`charging_complete`、`charging_manual_required`。

### 12.7 报告与监控

- `RunReporter`（[reporting.py](../src/big_ros2_patrol/big_ros2_patrol/reporting.py)）：创建 `run_dir`（`mkdir(parents=True, exist_ok=False)`，已存在则抛 `FileExistsError`、不覆盖旧结果，在 `node.run` 里被当作启动失败捕获，打印 `巡检没有启动：...` 退出码 1），建 `images/`；`emit` 追加 `records.jsonl`；`write_progress` 先写临时文件再原子替换；`finish` 写 `summary.json`（含 `run_id`、`site`、`task` 字符串、`counts`、`points`、`recharge`、`charging`、`status`、`started_at/finished_at`）。其中 `counts` 为 `total/succeeded/skipped`，`counts.total` 是**已写入结果的点位数**（中途失败/中断时小于任务配置点位总数）；未触发低电量时 `recharge` 为 `None`（JSON `null`），触发过则为字典。另注意 `run_finished` 事件里的 `charging` 是状态字符串，`summary.json` 里的 `charging` 是字典。
- 时间戳：`summary.json` 顶层 `started_at` 和 `finished_at`、以及 `records.jsonl` 的事件 `timestamp` 都用 `wall_time()`（本地时间 ISO 8601 带时区，秒精度）；点位结果里的 `timestamp` 和充电结果的 `finished_at` 才用 `utc_timestamp()`（UTC，带 `+00:00`，默认微秒精度）。
- `recharge_failed` 文案区分原因：如果 `reason` 是 `manual charging required`（manual 充电模式下引擎已经导航回到充电点后发出的记录），打印 `已回到充电点 …，等待人工换电/充电（不自动充电）`；其他原因（如超时）才打印 `没有回到充电点 …：<原因>`。
- `big_patrol_monitor`（[monitor.py](../src/big_ros2_patrol/big_ros2_patrol/monitor.py)）：订阅 `/patrol/event` 更新 `MonitorState`（`photo_saved/conditions_passed/point_visited` 加 succeeded，`point_skipped` 加 skipped，电量事件按 `simulated` 显示“（模拟）/（实测）”；monitor 进度行里的电量仅在 `simulated=true` 时带“（模拟）”，真实电量不带后缀），定时通过 `PoseReader` 查 TF 打印位姿。
- `big_patrol_config_summary`：加载 site + `require_task()` + `build_payload`，打印任务/点位/策略摘要（前面 3.6 节已试过）。

---

## 13. 排障与固定做法

| 现象 | 原因 | 处理 |
|---|---|---|
| `colcon test` 出现 2 skipped | 缺少 `sites/go2_factory_20x15` 符号链接（且未设 `BIG_ROS2_SITE`）；或适配器 entry point 没被看到（没 source 扩展，或 zsh source 了 `setup.bash`） | 创建符号链接（见 2.2）；确认用同类型 setup 文件依次 source ROS → 框架 → 扩展（只设 `BIG_ROS2_SITES_DIR` 导致的 `1 skipped` 及无 ROS Python 时收集报错见 2.3） |
| 脚本报“找不到 big_ros2_core” / “site 解析失败” | 框架还没构建过；或没在框架工作空间根目录（`~/Desktop/big-ros2`）执行 `colcon build --symlink-install`；`--site=go2_factory_20x15` 还需 `sites/` 下的符号链接 | 先按第 2 节构建并创建符号链接 |
| `--site=go2_factory_20x15` 解析失败 | `sites/go2_factory_20x15` 符号链接不存在或目标不对 | 检查符号链接，或用 `--site=~/Desktop/big-ros2-sites/go2_factory_20x15/site.yaml`，或设 `BIG_ROS2_SITES_DIR` |
| 适配器找不到（`AdapterNotFoundError` / `AdapterLoadError`） | `AdapterNotFoundError`：扩展工作空间未构建/source，或 adapter id 找不到同名 entry point；`AdapterLoadError`：entry point 找到了但内部 `spec.id` 与 entry point 名不一致（或同组同名 entry point 多于 1 个） | 重新构建并 source 扩展；`python3 -c` 查 `entry_points(group='big_ros2.robot_adapters')` |
| `01_start.sh` 拒绝启动：残留进程 | 上一轮没停干净 | `bash $S/mapping/07_cleanup.sh --kill`（patrol 用 `patrol/05_cleanup.sh`）；配置坏了也能清，因为 cleanup 不解析 site |
| 被 sim 进程判定挡住：`仿真/运行环境没在跑` | `runtime_pattern`（当前 `gz sim -`）没匹配到非自身/祖先的进程 | 确认 T1 的 `01_start.sh` 还在跑且 Gazebo 服务端已拉起；不要只起 `ros2 launch` 而没起 `gz sim -r/-s` |
| preflight 某项一直不过 | 看 `[FAIL]` 行里的 detail（frame/点数/频率/编码/分辨率/active 状态） | 常见：`/clock` 没起（Gazebo 没起来）、TF 未就绪（SLAM/AMCL 没发 map→odom）、地图 resolution 与 profile 不一致、`cmd_vel` 类型不匹配、patrol 阶段无 cmd_vel 发布者 |
| 启动日志出现 `Failed to load entry point 'security': No module named 'nodl'` | Homebrew ROS 环境噪音 | 忽略，不影响功能 |
| `map_saver_cli` 失败或候选不可用 | 存图前 `/map` 还没更新；SLAM 未 active；候选被改名 | 用 `05_save_map.sh`（自带 8 s 等待 + 体检 + `map_check`）；`map_saver_cli` 失败会自动清理半成品，不要手动改候选文件名 |
| `map_check` 没过之后想找那张候选 | 失败候选已被移到 `map/rejected/<时间戳>/` | 到 `map/rejected/` 看（不会被 `--promote` 误选）；修图后重新 `05_save_map.sh` 存新候选 |
| `task.yaml` 改坏后，`05_save_map.sh --list/--promote/--rollback` 也报校验失败 | `site.yaml` 配了 `task_config` 就触发第二级 task/measurements 校验，文件子模式也不例外 | 首选修好 `task.yaml`。急需回退/转正可在已 source 框架环境的终端**绕过 site 加载直调纯文件工具**（`map_promote.py` 只依赖 PyYAML 与文件，不加载 site）：<br>`python3 -m big_ros2_mapping.map_promote rollback --maps-dir "$HOME/Desktop/big-ros2-sites/go2_factory_20x15/map" --name map --to <备份时间戳>`（把占位符换成真实目录名；转正用 `promote --maps-dir ... --name map --candidate <候选时间戳>`） |
| Ctrl-C 停栈时 `gait_anim` 打印 `KeyboardInterrupt` traceback，或 preflight 收尾报错，但 launch 退出码是 0 | `gait_anim` 是 Python `-m` 子进程，对 SIGINT 默认抛 `KeyboardInterrupt`；`preflight.py` 在 `SignalHandlerOptions.NO` 下若在打印结果后极短窗口内收到外部立即 SIGINT，可能在 `finally` 清理时被打断（既有行为） | launch 退出码仍为 0；停栈后跑 `bash $S/mapping/07_cleanup.sh`（或 patrol 的 `05_cleanup.sh`）确认无残留即可，必要时再 `--kill` |
| `--promote` 被拒绝：YAML `image` 不是 `<name>.pgm` | 候选地图被改过名 | 重新存一份候选；不要改 YAML 的 `image:` |
| `map_check` 报 `NOT_FREE` / `OUT_OF_MAP` | 点位不在空闲格或超出地图范围 | 检查 `task.yaml` 点位坐标与 `map.yaml` 的 origin/resolution；或重新建图 |
| 启动 `mapping.launch.py`/`patrol.launch.py` 只有一行 `错误: ... 无法启动：...` 并退出码 1 | 配置加载/能力门控/task/map 缺失（这是有意的干净报错，尚未启动任何进程；单独跑 `navigation.launch.py` 时 `require_map_file()` 在 `OpaqueFunction` 里未包这层捕获，报错形式不同） | 按原因修配置；用 `site_cli validate --site ... --need mapping\|patrol` 快速定位 |
| 巡检前没正式地图或没 task | `require_map_file()`/`require_task()` 报错 | 先完成建图 + `--promote`；冷启动 site 先省略 `task_config` |
| `ros2 node list` / 话题列表异常 | ros2 daemon 缓存或 RMW 不一致 | `ros2 daemon stop` 后重试；确认所有终端都 source 了同一个 `runtime.env` |
| 仿真里时间/定时器不动 | `use_sim_time=true` 但没有 `/clock` | 确认 Gazebo 桥接在发 `/clock`；preflight 会检查时钟频率 |
| 巡检 Ctrl-C 后终端提示收尾 | 正常：第一次 SIGINT 会取消导航、保存已有记录，30 s 内收尾完成退出 130（超时未收尾则按 failed 退出 1）；再按一次立即结束 | 等收尾完成，或第二次 Ctrl-C |
| `02_run_patrol.sh` 报已有一个巡检客户端在跑 | `BIG_PATROL_CLIENT_PATTERN` 匹配到残留 `big_patrol_client` | 等它退出或用 cleanup 清理 |
| 手动终端跑 `ros2` 命令看不到节点 | 没 source `runtime.env`（`ROS_DOMAIN_ID=75` 等不匹配） | 按 2.4 节 source |
| `grep` 找 site 名字出现在框架 `src/` | 生产代码/配置违反抽象边界（测试负向断言除外：`test_slam_launch.py`/`test_params.py`/`test_providers.py` 里各有一处针对特定文件的负向断言） | 框架生产代码/配置不能出现具体名字（测试代码/文档除外） |

更多台账与已修问题见 `docs/migration.md` 和 `docs/review/`。

---

## 14. 修改与扩展指南

### 14.1 改巡检任务（只改 YAML）

1. 修改 `big-ros2-sites/go2_factory_20x15/task.yaml`（点位/动作/policy）或 `measurements.yaml`；
2. 校验配置：

   ```bash
   # 手动终端已 source runtime.env 后：
   python3 -m big_ros2_core.site_cli validate --site go2_factory_20x15 --need patrol
   python3 -m big_ros2_mapping.map_check \
     ~/Desktop/big-ros2-sites/go2_factory_20x15/map/map.yaml \
     --site ~/Desktop/big-ros2-sites/go2_factory_20x15/site.yaml
   ```
3. 跑 site 自测（launch 参数检查 + site tests；`--no-build` 不会执行构建和 `colcon test`，需要跑框架/扩展测试时去掉它）：
   ```bash
   bash $S/patrol/00_selftest.sh --site=go2_factory_20x15 --no-build
   ```
4. 重新跑巡检即可，**引擎零改动**。

**当前 `go2_factory_20x15` 的场地测试硬约束（重要）**：该 site 的 `tests/test_factory_points.py` 用断言把场地布局锁死了：

- 12 个 waypoint、6 台设备各 2 个点，去程设备顺序固定 `machine_ne`×2 → `machine_nc`×2 → `machine_nw`×2、回程固定 `machine_sw`×2 → `machine_sc`×2 → `machine_se`×2；
- 去程 `y < 0` 且朝北（`sin(yaw) > 0`）、`x` 严格递减；回程 `y > 0` 且朝南、`x` 严格递增；去程末点在去程最西点（`outbound[-1].x == min(w.x for w in outbound)`），`outbound[-1].x` 与 `inbound[0].x` 各自距全局最小 `x` 的距离都 `< 1.0 m`；每台设备两个点的 x 偏移不同，且各设备的排序偏移模式 `(round(x偏移, 2), round(|y|, 2))` 元组互不相同；所有巡检点满足 `-0.5 < y < 0.5` 且 `x < dock.x`；充电点坐标必须等于 `dock.yaml` 的 `(x, y, yaw)`；
- 低电量锁定 `after_waypoint: machine_nc_left`（必须在 `waypoints` 索引 3，即第 4 个点，后面剩 8 个点）、`battery_percent: 15.0`、`threshold_percent: 20.0`。

所以增删点位、改设备顺序、换低电量触发点或改 15%/20% 这些阈值，虽然 `site_cli validate` 可能通过，但第 3 步 `00_selftest.sh` 的 `pytest site/tests` 会失败。对**本场地**做这类调整时，要么同步修改 `tests/test_factory_points.py` 的约束断言，要么按 14.2 另建一个独立的新 site（不带这套场地测试）再自由改点位。只改动作、条件增益/光照上下限（不撞上述断言的前提下）则不需要动场地测试。

配置校验要点：

- `actions` 可选 `[check_conditions, capture]`、`[capture]`、`[check_conditions]`、`[]`；顺序无关；不写默认前两项；
- `conditions` 非空、无重复；默认三项 `[motion_stable, image_fresh, illumination_range]` 与 provider 不兼容时（如 `capture=none` 含 `image_fresh`）必须显式写子集，不会自动裁剪；
- 低电量触发点不能是最后一个点；`battery_percent < threshold_percent`；
- `charging_point` 必须与 `dock.yaml` 的 `(x, y, yaw)` 一致；
- `illumination_range` 需要 measurements provider（且对应点位有 `illumination_lux` 值才能算有效光照）；`capture=none` 时任何点位都不能含 `capture` 动作；
- `conditions` 里 `image_fresh`（要求 `capture=camera_topic`）和 `illumination_range`（要求 `measurements != none`）这两项与 provider 的交叉限制，只在**至少存在一个含 `check_conditions` 动作的点位**时才触发（没有任何点位用 `check_conditions` 时，只跑导航/拍照不受影响）。

### 14.2 新建一个 site（冷启动闭环）

按「先建图、后巡检」的顺序：

1. 在 `big-ros2-sites/<new_site>/` 创建最小集合：
   - `site.yaml`：不写 `task_config`、不写 `measurements`；`map_yaml: map/map.yaml`（文件先不存在没关系）；`runtime_env` 指向适配器的运行环境文件，`runtime_pattern` 写仿真进程正则（建议写成 `gz sim -` 这种带子命令/参数形态的形式，既匹配 `gz sim -r` / `gz sim -g`，又不容易被 `rg "gz sim"` 误命中）；`world`（sim）等；
   - `dock.yaml`；
   - `slam_params.yaml`（frame/话题/resolution 必须与 profile 一致）；
   - `world/`（sim）；
   - 可选 `routes/`、`rviz/`；
2. 在 `big-ros2/sites/` 建符号链接（如 `ln -s ../../big-ros2-sites/<new_site> sites/<new_site>`），或使用 `BIG_ROS2_SITE=<绝对路径>` / `--site=<绝对路径>`；
3. `mapping/00_selftest.sh --site=<new_site>` 应通过（不要求 task 和正式地图；但若 `site.yaml` 已写 `task_config` 仍会触发 task 组合校验。除构建/测试外还会做框架与适配器 launch `--show-args`、安装脚本检查，以及 `site/tests/` 存在时的场地测试；新 site 没有 `tests/` 时打印 `[OK]   该 site 没有自带测试` 并继续，最终 `自测通过`）；
4. `mapping/01_start.sh --site=<new_site> --headless --no-rviz` → 体检通过；
5. `04_drive.sh` 走图（需第 1 步已配置对应 `routes/*.yaml`；若 `routes/` 未建，走图会报“当前 site 没有配置这条路线”退出 1，只能先用 `manual` 遥控）；
6. `05_save_map.sh --site=<new_site>` → 存候选；此时打印“未配置点位，跳过点位检查”；`--promote` 生成正式 `map/map.yaml`；
7. 补 `task.yaml`（点位 + 充电点）与 `measurements.yaml`（若 provider 需要），在 `site.yaml` 加上 `task_config: task.yaml`（和 `measurements: measurements.yaml`）；
8. `site_cli validate --need patrol` 通过后，再跑 `patrol/00_selftest.sh` 和巡检闭环。

### 14.3 换机器人 / 加新适配器

在扩展工作空间新建 `ament_python` 包：

- `setup.py` 注册 `entry_points={'big_ros2.robot_adapters': ['<adapter_id> = <pkg>.adapter:describe']}`；
- `adapter.py:describe()` 返回 `RobotAdapterSpec`（`id` 必须等于 entry point 名，`mode` 必须与 profile/site 一致）；`describe()` 里**不能**初始化 rclpy 或连 ROS（配置加载和 `--show-args` 都会调用它）；
- `data_files` 把 `launch/`、`config/`、`description/` 安装到 `<share>/<adapter_pkg>/`（`pkg://` 与 `get_package_share_directory` 只认安装后的 share）；用 `rglob` 收集文件时务必过滤掉 `__pycache__` 目录和 `*.pyc`（当前 `big_ros2_go2_adapter/setup.py` 已加过滤），否则在源码树里裸跑过 pytest 生成字节码缓存后再跑 `colcon build --symlink-install`，可能因把缓存目录软链进 share 或重复路径而报 `File exists` 错误，或把 `.pyc` 装进安装目录；
- 适配 launch 接受 `spec.standard_args` 里声明的参数（默认 `use_sim_time/x_pose/y_pose/z_pose/yaw`），`supports_world` 时接受 `world`，`supports_headless` 时接受 `headless`；其它参数通过 `site.adapter_args` 传；标准参数最后传入，覆盖同名 `adapter_args`；
- 提供 profile YAML：`runtime.providers` 四类选择、frames/topics/sensors/lidar/motion/nav2/capabilities；`mode: real` 时禁止 `scripted/timed/synthetic`；`cmd_vel_type: TwistStamped` 只允许 `nav2.distro: jazzy`；
- 提供 `config/runtime.env`：source ROS、框架 install、扩展 install，设置 domain/RMW/partition 等；路径推导兼容 bash/zsh；
- 适配包测试：模型/步态/launch 契约（默认值、`--show-args`）/profile/runtime.env。

### 14.4 实机（M4 未做）边界

- 目前只有 Jazzy 模板 `nav2_params_jazzy.yaml`；Humble 模板未生成（Humble nav2_bringup 没有 `docking_server`、不支持 `TwistStamped`）；
- `big_ros2_safety` 是空包，`/cmd_vel_nav_safe → /cmd_vel` mux 与 `/safety/status` 未实现；硬急停是独立硬件回路；
- `charging: docking` 在 profile 校验阶段直接报未实现；
- 实机 site 可以用 `mode: real`、`capture: camera_topic` 或 `none`、`measurements: none`、`battery: battery_topic` 或 `none`、`charging: manual`；task 在 `measurements=none` 且 `capture=camera_topic` 时必须显式写 `capture.conditions: [motion_stable, image_fresh]`（去掉 `illumination_range`）；若 `capture: none`，条件里还要去掉 `image_fresh`（例如 `[motion_stable]`），或让点位不含 `check_conditions`；`battery: none` 时 task 不写 `low_battery`；
- 实机冷启动顺序：先只建 `site.yaml`、`dock.yaml`、`slam_params.yaml` → 起适配器 + `preflight --check-set mapping` → 建图/转正 → 手动测绘点位 → 补 `task.yaml` → patrol。

---

## 15. 闭环自检清单

按顺序做完，就说明你已经完全跑通并掌握了：

- [ ] **L1 构建**：`~/Desktop/big-ros2` 与 `~/Desktop/big-ros2-extensions` 各自 `colcon build --symlink-install` 0 错误。
- [ ] **L2 测试**：source 框架 + 扩展后，在框架仓 `colcon test && colcon test-result --verbose` → `486 tests, 0 errors, 0 failures, 0 skipped`；切到 `~/Desktop/big-ros2-extensions` 再跑 `colcon test && colcon test-result --verbose` → `265 tests, 0 errors, 0 failures, 0 skipped`（site 的 34 项场地测试由 `00_selftest.sh` 验证，不在 `colcon test` 里）。
- [ ] **L3 配置层**：`site_cli validate --site go2_factory_20x15 --need patrol` 通过；`big_patrol_config_summary` 打印 12 个点位、`machine_nc_left` 80 lux、`low_battery.after_waypoint` 是第 4 个点 `machine_nc_left`（在该点之后触发低电量）。
- [ ] **L4 自测**：`mapping/00_selftest.sh --site=go2_factory_20x15 --no-build` 输出 `自测通过`，site tests 34 passed。
- [ ] **L5 建图启动**：`mapping/01_start.sh --site=go2_factory_20x15 --headless --no-rviz` 出现 `mapping 体检通过`（8 项）；`02_pre_drive_check.sh --verbose` 通过；Ctrl-C 后 `07_cleanup.sh` 显示没有残留进程。
- [ ] **L6 建图闭环**：`04_drive.sh` 走图（auto ~7.5 分钟 / inner / manual）→ `05_save_map.sh` 保存候选并通过 `map_check` → `--list` 看到候选 → `--promote` 后正式地图成对 →（可选）`--rollback` 恢复旧图：本场地原本已有正式图，第一次转正已生成 `backup/` 备份；若是冷启动首次建图则无备份、不能对首次图回退。
- [ ] **L7 巡检启动**：`patrol/01_start.sh --site=go2_factory_20x15 --headless --no-rviz` 出现 `patrol 体检通过`（11 项，12 个 Nav2 生命周期节点 active）。
- [ ] **L8 巡检闭环**：`patrol/02_run_patrol.sh --site=go2_factory_20x15` 退出码 0；`summary.json` 中 `status=succeeded`、12 点全成功、`machine_nc_left` 的 `condition_adjustments` 非空、`exposure_gain=1.5`、`effective_lux=120.0`、`recharge.status=charged`、`charging.status=charged`；`progress.json` 最终 `phase=resumed`；`images/` 12 张；`records.jsonl` 含 `battery_low`→`recharge_succeeded`→`resume_started`→`return_succeeded` 序列。
- [ ] **L9 收尾**：`patrol/05_cleanup.sh --kill` 后无残留；`git status` 只有你预期的文档/配置改动；结果目录和 bag 在 gitignore 内。

---

## 16. 速查表

### 16.1 环境变量

| 变量 | 用途 | 默认 |
|---|---|---|
| `BIG_ROS2_SITE` | site id 或 site.yaml 路径 | 无（必须可解析） |
| `BIG_ROS2_SITES_DIR` | 按 id 查找 site 的根目录 | `<workspace_root>/sites` |
| `BIG_ROS2_WS_ROOT` | 工作空间根（脚本按自身路径推导并覆盖） | 规则推导 |
| `BIG_ROS2_OUTPUT_ROOT` | `patrol_results/`、`bags/` 根目录 | `<workspace_root>` |
| `BIG_ROS2_EXT_WS` | 扩展工作空间根 | `<workspace_root>/../big-ros2-extensions`（目录不存在时视为未设置；`runtime.env` 也可由自身路径推导） |
| `BIG_ROS2_PYTHON` | 脚本引导阶段调用 `site_cli` 的 Python | `python3` |
| `ROS_DOMAIN_ID` | ROS domain（runtime.env 设 75） | 75（`ROS_DOMAIN_ID_OVERRIDE` 可覆盖） |
| `RMW_IMPLEMENTATION` | RMW（runtime.env 默认 cyclonedds） | `rmw_cyclonedds_cpp` |
| `GZ_PARTITION` | Gazebo partition | `big_ros2_go2`（`GZ_PARTITION_OVERRIDE` 覆盖） |
| `GZ_IP` | Gazebo 绑定地址 | `127.0.0.1` |
| `ROS_SETUP_BASH` / `ROS_SETUP_ZSH` | ROS setup 路径 | `/opt/homebrew/opt/ros2-jazzy/setup.*` |

### 16.2 一次跑完的最短命令序列

约定：**每个终端窗口的第一行都要先设置自己的 `S`**（shell 变量不会跨终端共享）。不要用 `--promote <时间戳>`、`<run_id>` 这类尖括号占位符直接粘贴执行（`<` 会被 bash/zsh 当成输入重定向）。下面所有时间戳/目录都用变量赋值或裸 `--promote`。

```bash
# ========== 终端 0：构建 + 全量测试（只需一次；跑完后再启动任何仿真） ==========
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd ~/Desktop/big-ros2
[ -e sites/go2_factory_20x15 ] || ln -s ../../big-ros2-sites/go2_factory_20x15 sites/go2_factory_20x15
colcon build --symlink-install && source install/setup.zsh

cd ~/Desktop/big-ros2-extensions && colcon build --symlink-install && source install/setup.zsh

# 框架测试（在框架仓跑，期望 486 / 0 / 0 / 0；source 扩展是为了测试能看到适配器 entry point）
cd ~/Desktop/big-ros2 && colcon test && colcon test-result --verbose
# 扩展测试（在扩展仓跑，期望 265 / 0 / 0 / 0）
cd ~/Desktop/big-ros2-extensions && colcon test && colcon test-result --verbose

S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts
bash "$S/mapping/00_selftest.sh" --site=go2_factory_20x15 --no-build

# ========== 终端 1：建图场景（前台保持运行，不要关） ==========
S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts
bash "$S/mapping/01_start.sh" --site=go2_factory_20x15 --headless --no-rviz
# 等到打印 mapping 体检通过（8 项）再继续终端 2

# ========== 终端 2：建图闭环 ==========
S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts
bash "$S/mapping/02_pre_drive_check.sh" --site=go2_factory_20x15 --verbose
bash "$S/mapping/04_drive.sh" --site=go2_factory_20x15 auto
bash "$S/mapping/05_save_map.sh" --site=go2_factory_20x15
bash "$S/mapping/05_save_map.sh" --site=go2_factory_20x15 --list
# 存图末尾已打印建议命令；裸 --promote 取 candidates/ 下最新的成对候选（map_check 不过的已被隔离，不会选到）
bash "$S/mapping/05_save_map.sh" --site=go2_factory_20x15 --promote
# 如需指定某一份，改成显式赋值（把等号右边换成 --list 输出的时间戳）：
# TS=20261222_153000; bash "$S/mapping/05_save_map.sh" --site=go2_factory_20x15 --promote "$TS"

# ========== 从建图切换到巡检：必须显式停净，否则 patrol/00_selftest 和 patrol/01_start 会被残留检查拦住 ==========
# 1) 先到终端 1 按 Ctrl-C，等提示符真正回来、进程退出
# 2) 回终端 2 检查残留（无残留退出 0；若有残留退出 1，确认是本轮进程后再执行注释里的 --kill）
bash "$S/mapping/07_cleanup.sh"
# 如有残留再执行：bash "$S/mapping/07_cleanup.sh" --kill

# ========== 终端 1：巡检场景（重新赋值 S，前台保持运行） ==========
# 确认建图已全部停净后，在终端 1 执行下面三行（停栈等待提示符回来后）：
S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts
bash "$S/patrol/00_selftest.sh" --site=go2_factory_20x15 --no-build
bash "$S/patrol/01_start.sh" --site=go2_factory_20x15 --headless --no-rviz
# 等到打印 patrol 体检通过（11 项）

# ========== 终端 2：巡检与查看结果（各自带 S） ==========
S=~/Desktop/big-ros2/install/big_ros2_bringup/share/big_ros2_bringup/scripts
bash "$S/patrol/02_run_patrol.sh" --site=go2_factory_20x15
# 不用手写 <run_id>：按修改时间取最新的结果目录
LATEST=$(ls -1dt ~/Desktop/big-ros2/patrol_results/*/ | head -1)
echo "$LATEST" && ls -l "$LATEST" "$LATEST/images"

# 巡检跑完后收尾：先在终端 1 按 Ctrl-C 停栈等提示符回来，再在终端 2 检查：
bash "$S/patrol/05_cleanup.sh"
# 有残留再执行：bash "$S/patrol/05_cleanup.sh" --kill
```

> 提示：`mapping/00_selftest.sh` / `patrol/00_selftest.sh` 和 `01_start.sh` 都会检查残留进程。16.2 按顺序执行的硬性前提是：**终端 1 建图按 Ctrl-C 后确实等提示符恢复，并跑过 `07_cleanup.sh` 确认无残留**，再去终端 1 启动巡检；否则 `patrol/00_selftest.sh` 或 `patrol/01_start.sh` 会因上一轮的 launch/子进程还活着而拒绝继续。

### 16.3 关键文件索引

| 主题 | 文件 |
|---|---|
| 配置路径/资产解析 | [src/big_ros2_core/big_ros2_core/paths.py](../src/big_ros2_core/big_ros2_core/paths.py) |
| site/task/profile 校验与两级加载 | [src/big_ros2_core/big_ros2_core/site_config.py](../src/big_ros2_core/big_ros2_core/site_config.py)、[task_config.py](../src/big_ros2_core/big_ros2_core/task_config.py)、[robot_profile.py](../src/big_ros2_core/big_ros2_core/robot_profile.py) |
| 适配器 entry point | [src/big_ros2_core/big_ros2_core/adapters.py](../src/big_ros2_core/big_ros2_core/adapters.py) |
| site CLI | [src/big_ros2_core/big_ros2_core/site_cli.py](../src/big_ros2_core/big_ros2_core/site_cli.py) |
| provider 工厂/条件 | [src/big_ros2_payload/big_ros2_payload/providers.py](../src/big_ros2_payload/big_ros2_payload/providers.py)、[conditions.py](../src/big_ros2_payload/big_ros2_payload/conditions.py) |
| 话题采样与 TF 桥接 | [src/big_ros2_ros/big_ros2_ros/topic_sampler.py](../src/big_ros2_ros/big_ros2_ros/topic_sampler.py) |
| 体检 | [src/big_ros2_ros/big_ros2_ros/preflight.py](../src/big_ros2_ros/big_ros2_ros/preflight.py)、[preflight_rules.py](../src/big_ros2_ros/big_ros2_ros/preflight_rules.py) |
| Nav2 客户端 | [src/big_ros2_ros/big_ros2_ros/nav2_client.py](../src/big_ros2_ros/big_ros2_ros/nav2_client.py) |
| Nav2 参数改写 | [src/big_ros2_navigation/big_ros2_navigation/params.py](../src/big_ros2_navigation/big_ros2_navigation/params.py)、[navigation.launch.py](../src/big_ros2_navigation/launch/navigation.launch.py) |
| mapping/patrol launch | [src/big_ros2_bringup/launch/mapping.launch.py](../src/big_ros2_bringup/launch/mapping.launch.py)、[patrol.launch.py](../src/big_ros2_bringup/launch/patrol.launch.py) |
| 脚本与公共库 | [src/big_ros2_bringup/scripts/_common.sh](../src/big_ros2_bringup/scripts/_common.sh)、[scripts/mapping/](../src/big_ros2_bringup/scripts/mapping/)、[scripts/patrol/](../src/big_ros2_bringup/scripts/patrol/) |
| 建图工具 | [src/big_ros2_mapping/big_ros2_mapping/map_check.py](../src/big_ros2_mapping/big_ros2_mapping/map_check.py)、[map_promote.py](../src/big_ros2_mapping/big_ros2_mapping/map_promote.py)、[route_driver.py](../src/big_ros2_mapping/big_ros2_mapping/route_driver.py) |
| 巡检引擎/节点/报告 | [src/big_ros2_patrol/big_ros2_patrol/engine.py](../src/big_ros2_patrol/big_ros2_patrol/engine.py)、[node.py](../src/big_ros2_patrol/big_ros2_patrol/node.py)、[reporting.py](../src/big_ros2_patrol/big_ros2_patrol/reporting.py)、[monitor.py](../src/big_ros2_patrol/big_ros2_patrol/monitor.py) |
| 工具 | [src/big_ros2_tools/big_ros2_tools/teleop_arrow.py](../src/big_ros2_tools/big_ros2_tools/teleop_arrow.py)、[scan_health.py](../src/big_ros2_tools/big_ros2_tools/scan_health.py) |
| Go2 适配器 | `~/Desktop/big-ros2-extensions/src/big_ros2_go2_adapter/`（`adapter.py`、`launch/sim.launch.py`、`config/go2_sim.yaml`、`config/runtime.env`） |
| 站点数据 | `~/Desktop/big-ros2-sites/go2_factory_20x15/`（`site.yaml`、`task.yaml`、`measurements.yaml`、`dock.yaml`、`slam_params.yaml`） |
| 施工图与台账 | [docs/index.md](index.md)、[docs/migration.md](migration.md)、[docs/troubleshooting.md](troubleshooting.md) |
