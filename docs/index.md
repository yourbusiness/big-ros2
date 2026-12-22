# big-ros2 实施方案

> 2026-12-17 初稿；2026-12-18 评审修订（分级加载、脚本引导规则、site 仓库归属、`Sampler` 电量接口等，条目见第 12 节）；2026-12-18 二次复核修订（建包命令、普通安装 site 解析、`Sampler.lookup_pose` 线程契约、zsh 下 runtime.env、配置校验补全、Nav2 distro 分表等，条目见第 12 节）；2026-12-20 结构复核修订（依赖表、文件清单、时间戳与 `battery.simulated`、进程模式与 bash 3.2 等，详见 docs/migration.md 的 “Structure review fixes — 2026-12-20”）；2026-12-21 文档与代码再次对齐（launch 参数、参数改写签名、测试清单、目录树）
> 本文是施工图：框架内只出现抽象概念（robot / adapter / provider / site / task / map / capability），
> 具体机器人、地图、场景、点位、模拟数据全部由配置与外部扩展包提供，不进入框架的包名与目录名。
> 按第 1–8 节建工程，按第 9 节搬迁现有成果，按第 10 节分层验收。

---

## 1. 抽象边界

| 抽象概念 | 是什么 | 由谁提供 | 框架是否认识 |
|---|---|---|---|
| **RobotProfile** | 机器人接口契约：frames、topics、限速、能力、选用的适配器与 provider | 配置文件（装在上层/扩展包或 site 引用） | 只认 schema |
| **RobotAdapter** | 让某台机器人（仿真或实机）跑起来的代码与资产：驱动/桥接/模型/launch | 独立扩展包，通过 entry point 注册 | 只认 `RobotAdapterSpec` |
| **Site** | 一次部署场景：地图、世界、出生点、参数、RViz、路线、测量数据、运行环境、场地专属测试 | `big-ros2-sites/<site_id>/`（独立 site 仓库；可放任意目录） | 只认目录结构 |
| **Task** | 一次巡检流程：点位、动作、策略、充电点 | `task.yaml` 配置 | 只认 schema 与 action 注册表 |
| **Provider** | 负载/测量/电池/充电的通用实现（话题采集、表格数据、脚本触发、定时充电等） | `big_ros2_payload` 内置，由 profile 选择 | 只认通用 provider id |
| **Capability** | 建图、导航、巡检、安全的能力实现 | 框架包 | 认识 |

约束：

- 框架仓库 `big-ros2` 的包名、目录名、变量名、脚本名中**不出现任何具体机器人、地图、场景、工厂、尺寸名称**；
- 具体适配器代码放**扩展工作空间**（单独 repo 或目录，按 entry point 安装），框架不硬编码适配器清单；
- 具体地图、世界、点位、模拟数据、运行环境放 **site 目录**，由 `BIG_ROS2_SITE` 选择；site 数据连同它的专属测试放**独立的 site 仓库**（默认布局 `big-ros2-sites/`，与框架仓库、扩展工作空间并列）；框架仓库的 `sites/` 只作默认查找目录（可放指向 site 仓库的符号链接），具体 site 数据不提交进框架仓库；
- 框架代码中不允许写死机器人名、地图名、默认 site、默认配置文件名。

---

## 2. 最终形态与完成标准

```text
big-ros2/                              # 框架仓库：全抽象
├── README.md
├── docs/
│   ├── index.md                       # 本文
│   ├── execute.md                     # 运行与技术分析手册
│   ├── migration.md                   # 搬迁时逐项打勾
│   ├── troubleshooting.md
│   ├── review/                        # 结构复核的工作记录（按日期归档）
│   └── superpowers/{plans,specs}/     # 实施计划与设计记录
├── sites/                             # 默认 site 查找目录（只提交 README；可放指向 site 仓库的符号链接）
│   └── README.md
├── src/                               # 9 个框架包，全部通用、全部 ament_python
│   ├── big_ros2_core/
│   ├── big_ros2_ros/
│   ├── big_ros2_payload/
│   ├── big_ros2_mapping/
│   ├── big_ros2_navigation/
│   ├── big_ros2_patrol/
│   ├── big_ros2_safety/
│   ├── big_ros2_bringup/
│   └── big_ros2_tools/
├── bags/                              # 运行产物
└── patrol_results/                    # 运行产物

big-ros2-extensions/                   # 扩展工作空间：具体适配器（独立 repo/目录，不在框架内）
├── README.md
└── src/
    ├── <adapter_pkg>/
    │   ├── package.xml
    │   ├── setup.py                   # entry_points: big_ros2.robot_adapters
    │   ├── <adapter_pkg>/
    │   │   ├── adapter.py             # describe() -> RobotAdapterSpec
    │   │   └── ...                    # 平台专属节点（步态、驱动适配等）
    │   ├── launch/<bringup>.launch.py
    │   ├── config/<robot_profile>.yaml    # 至少一份 RobotProfile
    │   ├── config/<runtime>.env           # 可选运行环境变量（site.runtime_env 引用）
    │   ├── description/               # URDF/xacro/meshes
    │   └── test/                      # 适配器测试（模型、步态、launch 契约）
    └── <adapter_pkg_2>/ ...

big-ros2-sites/                        # site 仓库：具体站点数据与场地专属测试（独立 repo，不在框架内）
├── README.md
└── <site_id>/                         # 一个目录就是一个完整的 <site_dir>（见下）

<site_dir>/                            # 具体 site（默认就是 big-ros2-sites/<site_id>/，可放任意目录）
├── site.yaml
├── dock.yaml
├── task.yaml                          # 可省：建图阶段还没有点位时不建此文件
├── measurements.yaml                  # 可选，provider=table/synthetic 时提供
├── slam_params.yaml
├── nav2_overrides.yaml                # 可选，覆盖 Nav2 模板字段
├── map/
│   ├── map.yaml                       # 首次建图转正后才有
│   ├── map.pgm
│   ├── candidates/<时间戳>/map.{yaml,pgm}
│   ├── rejected/<时间戳>/map.{yaml,pgm}   # map_check 没通过的候选由 05_save_map 自动移到这里，promote 不扫描
│   └── backup/<时间戳>/map.{yaml,pgm}
├── world/                             # 仅 mode=sim：世界 xacro 及引用资产
├── routes/                            # 可选：自动走图路线
├── rviz/{mapping.rviz,patrol.rviz}    # 可选
└── tests/                             # 可选：该场地专属的测试（布局、路线、点位几何断言）
```

扩展工作空间的构建与加载：

```bash
cd ~/Desktop/big-ros2 && colcon build --symlink-install && source install/setup.zsh
cd ~/Desktop/big-ros2-extensions && colcon build --symlink-install && source install/setup.zsh
```

开发期用 `--symlink-install`；要验证“不依赖源码树”（完成标准 5）时**不要移走源码树**，改为不带 `--symlink-install`、并把构建和安装目录指到独立位置（命令见完成标准 5）。`--symlink-install` 的 `install/` 是指向 `src/` 的符号链接（实测为 `install/<pkg>/share/… → build/<pkg>/… → src/<pkg>/…` 两级），不能用来做这项验证；同一个工作空间在“带 / 不带 `--symlink-install`”之间切换前先删掉 `build/ install/`，避免两种模式的产物混在一起。

**扩展包的安装契约**：适配包必须通过 `data_files` 把 `launch/`、`config/`（含 profile 与 `*.env`）、`description/`（URDF/xacro/meshes/世界引用的资产）安装到 `<share>/<adapter_pkg>/` 下，因为 `pkg://<adapter_pkg>/...` 与 `get_package_share_directory` 都只认安装后的 share；`python -m <adapter_pkg>.xxx` 直接以源码方式运行的脚本除外（迁移阶段可保留）。适配包的 `config/runtime.env` 被 source 时要能 source ROS setup、框架工作空间 `<BIG_ROS2_WS_ROOT>/install/setup.*` 与扩展工作空间 `<ext_ws>/install/setup.*`：当 `BIG_ROS2_EXT_WS` 未设时，env 按自身路径推导 `<ext_ws>`——安装布局 `<ext_ws>/install/<adapter_pkg>/share/<adapter_pkg>/config/runtime.env` 的 `config/` 向上 5 级；源码树布局 `<ext_ws>/src/<adapter_pkg>/config/runtime.env` 的 `config/` 向上 3 级。`runtime.env` 同时被 bash 脚本和 zsh 手动终端 source，自身路径必须兼容两种 shell：bash 用 `${BASH_SOURCE[0]}`，zsh 用 `${(%):-%N}`（不要假设 `BASH_SOURCE` 在 zsh 存在，也不要使用数组或 `${var,,}` 等非 POSIX 语法）；`--symlink-install` 下若取到安装路径，向上 5 级；若解析到源码树路径，向上 3 级，两者都指向同一个 `<ext_ws>`。`BIG_ROS2_WS_ROOT` 未设时沿用旧行为默认 `$PWD`（手动终端应先 `export BIG_ROS2_WS_ROOT=<ws>` 并在真实工作空间目录下 source；脚本会先由自身路径推导并导出正确值，见 4.2、7.4）。手动终端应 `export BIG_ROS2_WS_ROOT=<ws>` 并 source 安装后的 share 路径，而不是源码树路径。

完成标准（迁移后的验收）：

1. `colcon build --symlink-install` 两处均 0 错误；`colcon test` 全部通过（含扩展包内迁入的测试）。
2. 站点流程可跑，并且**从一个还没建过图的新 site 开始也走得通**：先只有 `site.yaml`、`dock.yaml`、`slam_params.yaml`（仿真再加 `world/`）→ 启动 bringup + SLAM → 体检通过 → 自动/手动走图 → 存候选图 → 转正 → 补 `task.yaml`（及 `measurements.yaml`）→ 巡检。
3. 巡检无界面端到端跑通：配置的全部点位、配置声明的动作/条件/重试/低电量返航/充电行为与报告产物齐全。
4. `grep` 框架 `src/` 找不到任何已注册适配器 id、site id、地图名、点位名。（`src/*/test/` 里有 3 处作为“禁止出现”负向断言字面量的 `'go2'`/`'factory_20x15'` 字符串本身不算业务引用；若用裸 `go2` 子串检查，注意排除这 3 行负向断言。）
5. 把 `<site_dir>` 拷到任意绝对路径，只设 `BIG_ROS2_SITE=/该路径/site.yaml`，配置加载与体检可运行；并用下面的命令把两处工作空间各构建成**不依赖源码树**的安装目录（都不带 `--symlink-install`），之后只 source 这两处 `install/`，脚本与节点同样可运行：

   ```bash
   source /opt/homebrew/opt/ros2-jazzy/setup.zsh
   cd ~/Desktop/big-ros2 && colcon --log-base /tmp/big-ros2-plain/log build \
     --build-base /tmp/big-ros2-plain/big-ros2/build --install-base /tmp/big-ros2-plain/big-ros2/install
   source /tmp/big-ros2-plain/big-ros2/install/setup.zsh     # 扩展工作空间要叠在这份安装上构建
   cd ~/Desktop/big-ros2-extensions && colcon --log-base /tmp/big-ros2-plain/log-ext build \
     --build-base /tmp/big-ros2-plain/big-ros2-extensions/build --install-base /tmp/big-ros2-plain/big-ros2-extensions/install
   ```

   两个安装目录故意保持 `big-ros2` 与 `big-ros2-extensions` 相邻：脚本按自身路径推出的 `<ws>` 是 `/tmp/big-ros2-plain/big-ros2`，`BIG_ROS2_EXT_WS` 的默认值 `<ws>/../big-ros2-extensions` 正好是第二处，不需要额外设置。`--log-base` 是 `colcon` 的全局选项，必须写在 `build` 之前。实测这种构建的 `install/` 里没有指向 `src/` 的符号链接，source 之后 `PYTHONPATH` 里也没有 `build/` 目录，所以源码树在不在都不影响运行。

   **注意**：普通安装不会把仓库根目录的 `sites/` 拷到 `/tmp/big-ros2-plain/big-ros2/`，此时 `BIG_ROS2_SITES_DIR` 的默认值 `<workspace_root>/sites` 不存在，`--site=<site_id>` 会解析失败。普通安装验证必须使用 `BIG_ROS2_SITE=/绝对路径/site.yaml`，或显式 `export BIG_ROS2_SITES_DIR=<源码仓库>/sites`（详见 M2 验收第 6 项）。

---

## 3. 包清单与依赖

| 包 | 构建类型 | 依赖（关键项） | 内容 |
|---|---|---|---|
| `big_ros2_core` | `ament_python` | `python3-yaml`、`ament_index_python`（懒加载） | 配置 dataclass、校验、路径解析、适配器规格与插件发现、provider id 注册表、`Sampler`/`PoseLookup` 纯协议、纯逻辑；`ResolvedSite` 的分级要求（`require_task()` / `require_map_file()`） |
| `big_ros2_ros` | `ament_python` | `rclpy`、`nav2_msgs`、`nav_msgs`、`sensor_msgs`、`std_msgs`、`geometry_msgs`、`lifecycle_msgs`、`rosgraph_msgs`、`action_msgs`、`tf2_ros`、`big_ros2_core`；测试另依赖 `builtin_interfaces` | 统一体检、Nav2 客户端、话题采集（图像、里程计速度、电池读数、TF 位姿）、监控、`cmd_vel.py`（Twist / TwistStamped 构造，mapping 与 tools 共用）、`odom_snapshot.py`（一帧里程计的位姿与速度，`06_monitor.sh` 用） |
| `big_ros2_payload` | `ament_python` | `big_ros2_core`；测试另依赖 `python3-yaml` | 通用 provider、条件评估、图像 PNG 编解码（`conditions.py`/`image_io.py` 纯标准库，不依赖 rclpy/sensor_msgs；`battery_topic` 也只从 `Sampler` 取读数） |
| `big_ros2_mapping` | `ament_python` | `big_ros2_core`、`big_ros2_ros`（`cmd_vel.build_command`）、`rclpy`、`geometry_msgs`、`nav_msgs`、`python3-yaml`、`launch`、`ament_index_python`、`slam_toolbox`；测试另依赖 `builtin_interfaces` | SLAM launch、存图/转正、地图检查、路线驱动 |
| `big_ros2_navigation` | `ament_python` | `big_ros2_core`、`launch`、`ament_index_python`、`python3-yaml`；运行依赖 `nav2_bringup` | Nav2 参数模板（按 distro）、`params.py` 改写模块、`navigation.launch.py`；`setup.py` 的 `data_files` 安装 `config/` 与 `launch/`（不再用 `nav2_common` 的 `RewrittenYaml`） |
| `big_ros2_patrol` | `ament_python` | `big_ros2_core`、`big_ros2_ros`、`big_ros2_payload`、`rclpy`、`std_msgs`；测试另依赖 `geometry_msgs`、`nav2_msgs`、`nav_msgs`、`sensor_msgs`、`tf2_ros`、`python3-yaml` | 巡检引擎、步骤、条件、报告、入口节点 |
| `big_ros2_safety` | `ament_python` | 空包 | M4 预留 |
| `big_ros2_bringup` | `ament_python` | 依赖全部框架包、`rviz2`、`nav2_map_server`（`map_saver_cli`）、`python3-pytest`（selftest 跑 site 测试）、`launch`、`launch_ros`、`ament_index_python`；测试另依赖 `python3-yaml` | 场景 launch、适配器发现、脚本（`scripts/*.sh` 安装到 share） |
| `big_ros2_tools` | `ament_python` | `rclpy`、`big_ros2_core`、`big_ros2_ros`（`cmd_vel.build_command`）、`geometry_msgs`、`sensor_msgs`；测试另依赖 `python3-yaml`、`builtin_interfaces` | `teleop_arrow`、`scan_health`、`health_snapshot.sh` |

建包骨架：

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh     # ros2 pkg create 需要 ROS 环境
mkdir -p ~/Desktop/big-ros2/{docs,sites,src,bags,patrol_results}
cd ~/Desktop/big-ros2
git init && printf 'build/\ninstall/\nlog/\nbags/\npatrol_results/\n__pycache__/\n*.pyc\n.pytest_cache/\nsites/*\n!sites/README.md\n' > .gitignore
touch sites/README.md
(
  cd src                                          # 必须 cd 到 src 后传纯包名，不能传 "src/$p"
  for p in big_ros2_core big_ros2_ros big_ros2_payload big_ros2_mapping big_ros2_navigation big_ros2_patrol big_ros2_safety big_ros2_bringup big_ros2_tools; do
    ros2 pkg create --build-type ament_python --license Apache-2.0 "$p"
    # ros2 pkg create 会把传进去的字符串当 package name：必须确认包名/目录正确
    grep -q "<name>${p}</name>" "$p/package.xml" || { echo "package name 错误: $p"; exit 1; }
    test -f "$p/$p/__init__.py" || { echo "包目录布局错误: $p"; exit 1; }
    # 与旧仓库的生产包一致：不保留 pkg create 自带的三个 lint 测试
    rm -f "$p/test/test_copyright.py" "$p/test/test_flake8.py" "$p/test/test_pep257.py"
  done
)
```

各包 `package.xml` 按上表填写依赖（`big_ros2_core` 不依赖 `rclpy`），并删掉 `ros2 pkg create` 写入的三个 lint `<test_depend>`（`ament_copyright`、`ament_flake8`、`ament_pep257`）。原因：本机这三个 lint 包都装着，不删的话 `colcon test` 会真的去跑它们，而带中文长注释的模块过不了 flake8/pep257，M0 的验收就先是红的。`big_ros2_navigation` 没有 C++ 代码，用 `ament_python` 就能用 `data_files` 安装 `config/` 和 `launch/`，测试也自动走 pytest，不需要 CMake 与 `ament_cmake_python`。

上表与代码真实 import 的一致性由 `big_ros2_bringup/test/test_source_contract.py` 守住：生产代码用到的都要声明为 `<depend>`，只有测试用到的放 `<test_depend>`，声明了的都要有用处（bringup 按“依赖全部框架包”声明的 `big_ros2_payload`、`big_ros2_safety` 除外）。按名字引用的依赖也算用到：`ros2 run` / `ros2 launch` / `python3 -m`、launch 里的 `package=` 与 `get_package_share_directory`。

---

## 4. 配置层规范（`big_ros2_core`）

### 4.1 文件

```text
src/big_ros2_core/big_ros2_core/
├── __init__.py
├── errors.py             # ConfigError / SiteConfigError 基类
├── _validation.py        # YAML 读取与字段校验的纯函数（read_yaml / require_* / field_names）
├── timestamps.py         # utc_timestamp()：报告里机器可读时间戳的唯一出处
├── paths.py              # resolve_asset / resolve_site / resolve_workspace_root（ResolvedSite 在 site_config.py）
├── robot_profile.py      # RobotProfile、RuntimeConfig
├── providers.py          # 内置 provider id 注册表（只放 id/kind，不放实现）
├── site_config.py        # SiteConfig、load_site_and_profile、ResolvedSite（含 require_task / require_map_file）
├── task_config.py        # TaskConfig、Waypoint、Policy、measurements 读取
├── dock_pose.py          # DockPose
├── adapters.py           # RobotAdapterSpec + entry point 发现
├── sampler.py            # Sampler/PoseLookup 纯协议类型（big_ros2_ros 实现、payload/patrol 引用）；里程计有效期规则 odom_stale_after_s
├── pose_utils.py         # 纯数学姿态转换（yaw_to_quaternion / quaternion_to_yaw），不依赖 ROS 消息
└── site_cli.py           # 给脚本调用的只读 CLI（bootstrap / get / validate；--json 仅调试）
```

### 4.2 路径解析（`paths.py`）

```python
def resolve_asset(ref: str, base_dir: Path, find_package=None) -> Path:
    """pkg://<pkg>/<rel>  ->  find_package(pkg)/rel
       绝对路径           ->  原样
       相对路径           ->  base_dir / ref
       禁止以 src/ 开头；找不到抛 ConfigError（附尝试过的候选路径）。"""

def resolve_site(site_ref: str | None, workspace_root: Path, env=None) -> Path:
    """优先级：显式参数 > 环境变量 BIG_ROS2_SITE。
       显式参数和环境变量的解释顺序相同：
         1) 绝对路径：文件，或目录下取 site.yaml；
         2) 相对路径：依次按当前目录、workspace_root 解析（文件，或目录下取 site.yaml）；
         3) 以上都不是已存在的路径时按 site id：<BIG_ROS2_SITES_DIR>/<id>/site.yaml
            （BIG_ROS2_SITES_DIR 默认 workspace_root/sites）。
       都没有：抛 SiteConfigError，并打印默认目录下可用的 site id。"""
```

`resolve_asset` 的 `pkg://` 解析：优先用 `ament_index_python.get_package_share_directory`（可导入时）；但以下两种情况都必须继续按顺序扫描候选前缀，不能直接失败：1) `ament_index_python` 不可导入（还没 source ROS，bootstrap 阶段）；2) `ament_index_python` 可导入但 `get_package_share_directory` 抛 `PackageNotFoundError`（已 source ROS 但未 source 扩展工作空间，此时候选里仍有 `<ws>/../big-ros2-extensions/install`）。候选前缀顺序：`BIG_ROS2_EXT_WS/install`（已设时）、`<workspace_root>/../big-ros2-extensions/install`（§2 默认扩展工作空间布局，存在时）——这两类扩展安装根下依次试 isolated 布局 `<root>/<pkg>/share/<pkg>/<rel>` 与 merged 布局 `<root>/share/<pkg>/<rel>`；然后是 `COLCON_PREFIX_PATH`、`AMENT_PREFIX_PATH`（冒号分隔，存在时）里的 `<prefix>/share/<pkg>/<rel>`；仍找不到才报错并列出尝试过的候选路径。`site_cli bootstrap` 阶段按同一候选顺序解析，不依赖 ament index。

`workspace_root` 的取值规则（launch、节点、`site_cli` 共用）：

1. 显式参数；
2. 环境变量 `BIG_ROS2_WS_ROOT`；
3. 已安装且能 `get_package_share_directory('big_ros2_core')` 时，取 `<share>` 向上 4 级
   （`<ws>/install/<pkg>/share/<pkg>` → `<ws>`）；
4. 以上都没有（纯源码测试）时取当前目录。

脚本是例外，不走第 2 步的“环境变量优先”：`_common.sh` **永远以自身路径推导出的 `<ws>` 为准**（判定规则见下文阶段 A 第 1 步），再 `export BIG_ROS2_WS_ROOT=<ws>` 交给后面的 `site_cli`、`ros2 launch` 和 `runtime.env`。调用前如果已经设有 `BIG_ROS2_WS_ROOT` 且与推导值不同，打印一行警告后覆盖——脚本属于它所在的那套安装目录，不能被外部变量指到别的工作空间。

环境变量：

| 变量 | 用途 | 默认 |
|---|---|---|
| `BIG_ROS2_SITE` | site id 或 site 目录/site.yaml 绝对路径 | 无，必须可解析 |
| `BIG_ROS2_SITES_DIR` | 按 id 查找 site 的根目录 | `<workspace_root>/sites` |
| `BIG_ROS2_WS_ROOT` | 工作空间根；launch、节点、`site_cli` 按上面第 2 步使用；脚本一律由自身路径推导后 `export` | 按上面的规则推导 |
| `BIG_ROS2_OUTPUT_ROOT` | `patrol_results/`、`bags/` 根 | `<workspace_root>` |
| `BIG_ROS2_EXT_WS` | 扩展工作空间根（可选；`pkg://<adapter_pkg>/...` 的候选前缀，`runtime.env` source 扩展 install 时的根） | `<workspace_root>/../big-ros2-extensions`（§2 布局，目录不存在时视为未设置）；`runtime.env` 也可由自身安装路径推导 |
| `BIG_ROS2_PYTHON` | 脚本在 source `runtime_env` 之前调用 `site_cli` 用的 Python 解释器（只要求标准库 + PyYAML） | `python3` |

**脚本在 source `runtime_env` 之前的引导（两阶段，避免循环依赖）**：

- 阶段 A：bootstrap，只定位 site 与 `runtime_env`，不加载 profile、不扫描 adapter entry point、不做组合校验：
  1. `_common.sh` 从自身被 source 的路径推导框架工作空间根 `<ws>`。令 `d` 为 `_common.sh` 所在目录（`cd "$(dirname "${BASH_SOURCE[0]}")" && pwd`，得到的是被 source 时用的路径，不解析符号链接），按下面的顺序判定，只认两种布局：
     - **源码树布局**：`d` 上两级的目录名是 `src`，且 `d/../../big_ros2_bringup/package.xml` 存在（即 `<repo>/src/big_ros2_bringup/scripts`）→ `<ws>` 是 `d` 向上 3 级；
     - **安装布局**（其它一切情况）：`<ws>` 是 `d` 向上 5 级（`<ws>/install/big_ros2_bringup/share/big_ros2_bringup/scripts`），并回查 `<ws>/install/big_ros2_bringup/share/big_ros2_bringup/scripts` 与 `d` 是同一个目录。回查不通过（`--merge-install`、脚本被单独拷走等）就报错退出，说明“只支持默认的 isolated install 布局或源码树布局”，并提示先构建和 source；
  2. `export BIG_ROS2_WS_ROOT=<ws>`（否则 `--site=<id>` 会按当前目录找 `sites/`）；若 `BIG_ROS2_EXT_WS` 未设且 `${ws}/../big-ros2-extensions/install` 存在，则 `export BIG_ROS2_EXT_WS="${ws}/../big-ros2-extensions"`；
  3. 把 `big_ros2_core` 加进 `PYTHONPATH`。候选按下面的顺序，排在前面的优先；一个都没有就报错并提示“先在 `<ws>` 执行 `colcon build --symlink-install`”（全新 clone 还没构建过时任何脚本都引导不了，这是前提）：
     - `<ws>/install/big_ros2_core/lib/python3*/site-packages`：普通安装时这里是包的真实副本。实测这种构建下 `build/<pkg>/` 里没有包目录，source 之后 `PYTHONPATH` 也不含 `build/`；
     - `<ws>/build/big_ros2_core`：`--symlink-install` 时 `big_ros2_core/__init__.py` 在这里（指向源码树的符号链接）；仅当该文件存在时加入，普通安装时不满足、不会误加；
     - `<ws>/src/big_ros2_core`：兜底，仅当 `<ws>/src/big_ros2_core/big_ros2_core/__init__.py` 存在时加入。

     只加 site-packages 在 `--symlink-install` 下会 `ModuleNotFoundError`（那里只有一个 `.egg-link`，实测），所以三种候选都要由契约测试覆盖；
  4. 用 `${BIG_ROS2_PYTHON:-python3} -m big_ros2_core.site_cli bootstrap --site <ref> --workspace-root <ws> --format shell` 解析；该子命令只读 `site.yaml` 顶层并解析 `runtime_env`/`runtime_pattern` 的路径，输出 shell 转义（单引号 `'` 写成 `'\''`）后的 `BIG_ROS2_SITE=...`、`BIG_ROS2_SITE_DIR=...`、`BIG_ROS2_RUNTIME_ENV=...`、`BIG_ROS2_RUNTIME_PATTERN=...`（缺省为空串），脚本 `eval` 后 `export`。解释器缺 PyYAML 时打印明确错误，提示安装 python3-yaml 或改用已 source ROS 的 Python（`site_cli.py` 顶层不直接 `import yaml`，自己捕获 `ImportError` 再以退出码 2 结束；否则解释器在进入 `site_cli` 之前就抛 `ModuleNotFoundError`，脚本只能看到一段 traceback）；`pkg://` 的候选前缀按上文 `resolve_asset` 的顺序扫描；
- 阶段 B：`source "$BIG_ROS2_RUNTIME_ENV"`（若为空则要求调用方已 source ROS 与两个工作空间）；之后再执行 `site_cli validate --site "$BIG_ROS2_SITE" --workspace-root "$BIG_ROS2_WS_ROOT" --need <级别>`（加载 profile、`resolve_adapter`、按级别做校验，见 4.5）。launch 与节点在 ROS 环境已 source 时直接调用 `load_site_and_profile`，不走 bootstrap；
- `site_cli` 其余子命令（供 bash 3.2、无 jq 使用，不自行用 awk 解析 YAML）：
  - `site_cli get --site <ref> --workspace-root <ws> <key>`：加载后输出单个标量字段，`key` 取：
    - site 级：`site_dir`、`site_path`、`site_name`、`mode`、`map_yaml`、`map_name`、`dock_yaml`、`task_yaml`、`measurements`、`slam_params`、`world`、`nav2_overrides`、`auto_route`、`inner_route`、`rviz.mapping`、`rviz.patrol`、`runtime_env`、`runtime_pattern`；
    - 适配器：`adapter_id`、`adapter_launch_package`、`adapter_launch_file`；
    - profile 点分键：`profile.topics.<scan|odom|joints|camera|clock|cmd_vel|battery>`、`profile.sensors.require_clock`、`profile.frames.<map|odom|base|scan|camera>`。

    `get` 不要求 task/正式地图（不调用 `require_task()`/`require_map_file()`；若 site 配了 `task_config`，加载时仍会按 4.2 自动做第二级校验）：没有 `task_config` 也能取值，取不到的字段输出空行；失败退出非 0。标量输出约定：布尔值一律小写 `true`/`false`（`profile.sensors.require_clock` 等供 bash 直接比较）；可选路径不存在输出空行且退出码为 0；未知 key 或加载失败退出非 0。录包脚本要的话题名、健康快照要的 `require_clock`、bag 文件名要的 `site_name`、自检要的适配 launch 都从这里取；
  - `site_cli validate --site <ref> --workspace-root <ws> [--need mapping|patrol]`：`--need mapping` 只做第一级校验（建图阶段用：没有 task、没有正式地图也能通过）；`--need patrol`（默认）另外要求 `require_task()` 与 `require_map_file()` 成功；失败打印原因并退出非 0；
  - `--json` 仅作调试输出，不作为脚本消费契约；
- `--help` 在调用 `site_cli` 之前返回，不依赖 ROS、Python 或 PyYAML（对应契约测试的裸环境断言）。

`load_site_and_profile(site_ref=None, workspace_root=None, env=None) -> ResolvedSite` 返回的 `ResolvedSite` 所有路径均为绝对 `Path`，字段完整列出：`site_path`、`site_dir`、`site_name`、`profile_path`、`profile`、`map_yaml`、`map_name`（`map_yaml.stem`）、`dock_yaml`、`dock`（`DockPose`）、`task_yaml`（`Path | None`）、`task`（`TaskConfig | None`）、`measurements`（`Path | None`）、`slam_params`、`world`（`Path | None`）、`nav2_overrides`（`Path | None`）、`auto_route`（`Path | None`）、`inner_route`（`Path | None`）、`rviz`（含 `mapping`/`patrol` 两个 `Path | None`，对应 `site.rviz.mapping/patrol`）、`teleop`（`TeleopConfig`，缺省内置保守默认）、`adapter_args`、`runtime_env`（`Path | None`）、`runtime_pattern`、`measurement_values`（`dict | None`：第二级校验时解析并校验过的 measurements 数据；`build_payload` 直接用它，不再读盘）。

**加载分两级**：

- 第一级（总是执行）：`site.yaml`、profile、`dock.yaml`、adapter 可解析、`slam_params` 与 profile 一致（见 4.5）。建图、体检 `mapping`、路线驱动、录包、遥控不要求 task 与正式地图；
- 第二级（在 `site.yaml` 配了 `task_config` 时自动执行，**即使调用点只使用第一级数据**；`task_config` 未配置时跳过，`task`、`task_yaml`、`measurements` 记为 `None`）：`task.yaml` 全部校验、measurements 覆盖、与 provider 的组合校验、充电点与 dock 一致。因此建图阶段要么省略 `task_config`，要么保证现有 task 配置合法；调用点只要求第一级时不会因为“没有 task / 没有正式地图”而失败；
- `ResolvedSite.require_task() -> TaskConfig`：`task` 为 `None` 时抛 `SiteConfigError`（“site 未配置 `task_config`：先完成建图并测绘点位”），否则返回 `task`；
- `ResolvedSite.require_map_file() -> Path`：`map_yaml` 不是已存在的文件时抛 `SiteConfigError`（“正式地图不存在：先建图并 `--promote`”），否则返回路径。加载器本身不检查 `map_yaml` 文件是否存在，因为它是建图的产物。

直接 `ros2 launch` 时需设置 `BIG_ROS2_SITE=<绝对路径>`（或同时设置 `BIG_ROS2_SITES_DIR`），脚本会自动 `export`。

### 4.3 适配器发现（`adapters.py`）

```python
@dataclass(frozen=True)
class RobotAdapterSpec:
    id: str
    mode: str                  # sim | real
    launch_package: str
    launch_file: str
    supports_world: bool = False
    supports_headless: bool = False
    standard_args: tuple[str, ...] = ('use_sim_time', 'x_pose', 'y_pose', 'z_pose', 'yaw')

def list_adapters() -> dict[str, RobotAdapterSpec]:
    """扫描 Python entry points group='big_ros2.robot_adapters'，每个 entry point 调用后应返回 RobotAdapterSpec。
    合法的按 id 收进返回值；describe() 抛异常、返回不合法规格、或 spec.id 与 entry point 名不一致的条目
    从返回值里剔除，并把带 entry point 名和原因的错误打到 stderr——不静默丢弃。"""

def resolve_adapter(adapter_id: str) -> RobotAdapterSpec:
    """只加载与 adapter_id 同名的那一个 entry point：合法则返回；该 entry point 存在但 describe() 抛异常
    或规格不合法时抛 AdapterLoadError（带 entry point 名与原因）；不存在时抛 AdapterNotFoundError，
    列出当前合法可用的 adapter id。"""
```

适配包在 `setup.py` 注册：

```python
entry_points={'big_ros2.robot_adapters': [
    '<adapter_id> = <adapter_pkg>.adapter:describe',
]}
```

一个适配包损坏不能拖垮别的 site：`load_site_and_profile` 走的是 `resolve_adapter`，只碰它要的那一个 entry point；`list_adapters` 用于诊断和测试，坏条目在那里集中报出来。

适配包必须遵守的契约：

- `describe()` 返回合法的 `RobotAdapterSpec`，且**不得**在调用时初始化 rclpy 节点或连接 ROS 网络（配置加载与 `--show-args` 也会调用它）；`spec.mode` 必须与 profile/site 的 `mode` 一致（由 4.5 的加载校验检查）；
- 资产安装到 `<share>/<adapter_pkg>/`；`ros2 launch <launch_package> <launch_file> --show-args` 成功；
- launch 接受 `standard_args`：`x_pose`、`y_pose`、`yaw` 的默认值都是 `'0.0'`；`z_pose` 的默认值固定为 `'0.0'`（dock 不含 z，不要求从配置推导）；`use_sim_time` 的默认值由 `spec.mode` 决定——`sim` 为 `true`、`real` 为 `false`，这样仿真适配器被单独启动排障时（没有人从外面传这个参数）节点仍然用 `/clock`。这几个默认值由适配包自己的契约测试断言；bringup 的 `adapter_arguments()` 按 `spec.standard_args` 决定传哪些标准参数（声明了才传；`z_pose` 不传，一律用适配器自己的默认值）；`standard_args` 只能是这五个名字的子集，写错的名字在加载期报 `AdapterLoadError`——否则会被 bringup 静默跳过，适配器收不到那个参数；`supports_world=True` 时额外接受 `world`；`supports_headless=True` 时接受 `headless`（bringup 仅在为 True 时传递，否则忽略不报错）；
- 其它参数有默认值，可由 `site.adapter_args` 传入 `key:=value`（值一律字符串）；合并顺序为 `adapter_args` 先放入、随后写入由 site/profile 推导的标准参数（`use_sim_time`、出生位姿、`world`），标准参数优先，避免被 `adapter_args` 覆盖；launch 必须能接受重复传入同名参数（以最后一次为准）；
- 只产出 profile 声明的接口（话题、TF、Action 服务端）；
- 适配器自己的后台进程必须随 launch 的 SIGINT 退出（或能被 `_common.sh` 以 `ros2 launch` 父进程为单位停掉）。

### 4.4 `<robot_profile>.yaml`（RobotProfile）

未知字段报错；所有阈值可被 site 引用或覆盖的情况见 4.5。

```yaml
name: <profile_name>              # 必填，非空字符串
mode: sim                         # 必填；sim | real
runtime:                          # 必填
  adapter: <adapter_id>           # 必填；必须能由 entry point 解析（4.5 加载期校验）
  providers:                      # 必填；四个子键均必填
    capture: camera_topic         # camera_topic | none
    measurements: table           # table | synthetic | none
    battery: scripted             # scripted | battery_topic | none
    charging: timed               # timed | manual（docking 仅在注册表保留，首版校验直接报未实现）
frames: {map: map, odom: odom, base: <base_frame>, scan: <scan_frame>, camera: <camera_frame>}  # 必填；五项均非空
topics:                           # 必填
  scan: <scan_topic>              # 非空
  odom: <odom_topic>              # 非空
  joints: <joints_topic>          # 可为空串（空串 = 不要求关节状态）
  camera: <camera_topic>          # capture=camera_topic 时必须非空
  clock: <clock_topic>            # 非空
  cmd_vel: <cmd_vel_topic>        # 非空
  cmd_vel_type: Twist             # 必填；Twist | TwistStamped（TwistStamped 仅 nav2.distro=jazzy）
  battery: ''                     # provider=battery_topic 时必须非空，其余可为空串
sensors:                          # 必填；下列字段缺省时使用右侧默认值
  require_clock: true
  clock_min_rate_hz: 5.0          # require_clock=true 时 /clock 最低频率
  scan_min_rate_hz: 5.0
  scan_min_valid_ratio: 0.3
  scan_expected_points: 0         # 0 = 不限制点数（迁移旧配置的 null 写 0）
  odom_min_rate_hz: 10.0
  joints_min_rate_hz: 5.0
  joints_expected_count: 0        # 0 = 不限制（迁移旧配置的 null 写 0）
  camera_min_rate_hz: 1.0
  camera_encoding: rgb8           # 空串 = 不检查编码
  map_resolution: 0.05            # 体检时要求 /map 的 resolution 与此一致
  battery_timeout_s: 5.0          # battery_topic 最近一次有效读数的有效期（preflight 与 provider 共用）
lidar: {range_min: 0.0, range_max: 0.0}   # 必填；range_min >= 0 且 range_max > range_min（0.0 仅为占位，不能原样照抄）
motion: {robot_radius: 0.0, max_linear_speed_mps: 0.0, max_angular_speed_rps: 0.0}  # 必填；三项均 > 0
nav2:                             # 必填
  distro: jazzy                   # jazzy | humble
  lifecycle_nodes: [...]          # 非空列表、无重复
capabilities:                     # 必填；每项 true/false
  mapping: true
  navigation: true
  patrol: true
  safety: false
```

字段必填/默认约定：顶层除 `sensors` 内可缺省字段外均必填；`runtime.providers` 恰好四个子键；`frames`/`topics` 的子键全部必填（`topics.joints`/`topics.battery` 可为空串，见上）；`lidar`/`motion` 必须显式给出合法值（schema 里示例的 `0.0` 只是占位，不通过校验）；`nav2.distro`/`capabilities` 必填。

校验规则（`load_robot_profile(path)`，只做 profile 内部校验）：

- 未知顶层/小节字段报错；顶层必填字段缺失报错；
- `mode ∈ {sim, real}`；`runtime.adapter` 非空（可解析性与 mode 一致性在 4.5 校验）；provider id 必须在 `providers.py` 对应 kind 的注册表内；`charging: docking` 直接报“未实现”；
- provider 与 `mode` 的约束：`mode: real` 时 `battery` 不能是 `scripted`、`charging` 不能是 `timed`、`measurements` 不能是 `synthetic`——实机的报告里不允许出现模拟电量、模拟充电或模拟读数，加载直接报错；
- `nav2.distro ∈ {jazzy, humble}`；`nav2.lifecycle_nodes` 必填、非空、无重复、每项非空字符串；
- `topics.scan/odom/clock/cmd_vel` 必须非空；`topics.joints` 可为空串（空串时 preflight 与录包跳过关节检查）；`capture: camera_topic` 要求 `topics.camera` 非空；`battery: battery_topic` 要求 `topics.battery` 非空；
- `topics.cmd_vel_type ∈ {Twist, TwistStamped}`；`TwistStamped` 要求 `nav2.distro == 'jazzy'`（Humble 的 Nav2 不支持 `enable_stamped_cmd_vel`）；
- `lidar.range_min >= 0` 且 `lidar.range_max > lidar.range_min`；`motion` 三项 > 0；`frames` 全部非空；`capabilities` 每项必须是 bool；`sensors` 数字合法（`clock_min_rate_hz`/读数频率/`battery_timeout_s` > 0，比例 0–1，`scan_expected_points`/`joints_expected_count` 为 0 或正整数，`camera_encoding` 可为空串）；
- `use_sim_time = mode == 'sim'`；`supports(capability)` 查 `capabilities`；`require(capability)` 在 capability 为 false 时抛 `ConfigError`（信息含 profile 名与 capability 名）。调用点：`mapping.launch.py` 与 `preflight --check-set mapping` 启动前 `require('mapping')`；`patrol.launch.py`、`preflight --check-set patrol` 与 `big_patrol_client` 启动前 `require('navigation')` 与 `require('patrol')`；`big_ros2_safety`（M4）启动前 `require('safety')`；
- 依赖 site/task 的跨文件校验（measurements 是否存在、actions 与 provider 组合、adapter 可解析性与 mode 等）统一在 `load_site_and_profile` 做（见 4.5），不在这里做。

### 4.5 `site.yaml`（SiteConfig）

```yaml
name: <site_id>
mode: sim                         # 必须等于 profile.mode
robot_profile: <ref>              # pkg://... / 绝对路径 / 相对本 site 目录
map_yaml: map/map.yaml            # 必须直接位于本 site 的 map/ 目录内（相对路径）；首次建图转正前文件可以不存在
dock_yaml: dock.yaml
task_config: task.yaml            # 可省：建图阶段还没有点位时省略；巡检前必须提供
measurements: measurements.yaml   # 可省；profile measurements=table|synthetic 时必填（随 task 一起要求）
world: world/world.sdf.xacro      # mode=sim 必填；mode=real 必须省略或空串
slam_params: slam_params.yaml
nav2_overrides: nav2_overrides.yaml   # 可省；省略即用导航模板
auto_route: routes/auto.yaml      # 可省
inner_route: routes/inner.yaml    # 可省
rviz:
  mapping: rviz/mapping.rviz      # 可省
  patrol: rviz/patrol.rviz        # 可省
teleop: {linear_speed: 0.25, angular_speed: 0.8, key_timeout: 0.6, publish_rate: 10.0}  # 可省；遥控标称速度/超时/频率（不是运动上限）
adapter_args: {}                  # 可省；适配 launch 额外参数
runtime_env: pkg://<adapter_pkg>/config/<runtime>.env   # 可省；脚本/手动终端 source 的环境文件
runtime_pattern: ''               # 可省；脚本判断“运行时已在跑”的进程正则（如仿真进程），空 = 不做进程检查
```

校验与加载：

- 必填：`name/mode/robot_profile/map_yaml/dock_yaml/slam_params`；`task_config` 可省（省略时 `task`、`task_yaml`、`measurements` 为 `None`）；
- `mode` 与 profile 一致；`world` 与 mode 的约束（sim 必填，real 必须省略或空串）；
- 相对路径相对本 site 目录解析；`pkg://` 与绝对路径走 `resolve_asset`；`map_yaml` 解析后必须**直接位于** `<site_dir>/map/` 下（`map_yaml.parent == <site_dir>/map`，不能再套子目录），否则加载失败（候选、备份与转正都只操作 `<site_dir>/map/<name>.*`，地图名取 `map_yaml.stem`）；加载时**不要求 `map_yaml` 指向的文件存在**——它是建图的产物，需要正式地图的调用点用 `require_map_file()`；
- `site.runtime_env` 的 `pkg://` 解析按 4.2 的候选前缀规则（脚本在 source 它之前尚未加载 ROS 环境）；
- `adapter_args` 必须是映射，key 非空且匹配 `^[A-Za-z_][A-Za-z0-9_]*$`，value 必须是字符串（YAML 数值/布尔直接报错并提示加引号）；
- `teleop` 可省；提供时 `linear_speed`/`angular_speed`/`key_timeout`/`publish_rate` 必须为 > 0 的数字，且 `linear_speed <= profile.motion.max_linear_speed_mps`、`angular_speed <= profile.motion.max_angular_speed_rps`；省略时使用内置保守默认 `0.25/0.8/0.6/10.0`，其中 `linear_speed`/`angular_speed` 分别截到不超过 `profile.motion.max_linear_speed_mps`/`max_angular_speed_rps`（避免慢速 profile 的默认遥控速度超过运动上限）；
- `load_site_and_profile(site_ref=None, workspace_root=None, env=None) -> ResolvedSite` 分两级加载（规则见 4.2）；直接 `ros2 launch` 时需设置 `BIG_ROS2_SITE=<绝对路径>`（或同时设置 `BIG_ROS2_SITES_DIR`），脚本会自动 `export`；
- 第一级校验（总是执行）：
  - `resolve_adapter(profile.runtime.adapter)` 必须成功且 `spec.mode == profile.mode`（失败信息列出已安装的 adapter id）；`mode: sim` 时还要求 `spec.supports_world`，否则 `world` 传不进适配 launch，加载失败；
  - `slam_params.yaml` 顶层 `slam_toolbox.ros__parameters` 里的 `map_frame`/`odom_frame`/`base_frame` 必须等于 `profile.frames.map/odom/base`，`scan_topic` 等于 `profile.topics.scan`，`resolution` 等于 `profile.sensors.map_resolution`——SLAM 参数里的 frame 和话题与 profile 是同一份事实的两处书写，加载期对不上直接失败；
- 第二级校验（`task_config` 存在时执行；所有跨文件的静态组合规则只在这里实现一次，加载期直接失败）：
  - `task.frame_id` 必须等于 `profile.frames.map`；
  - 存在点位 `actions` 含 `check_conditions` 且 `capture.conditions` 含 `image_fresh` 时，`profile.runtime.providers.capture` 必须是 `camera_topic`；
  - `profile.runtime.providers.capture` 是 `none` 且存在 `actions` 含 `capture` 的点位：加载失败。这样的点必然被跳过，属于配置错误，不留到运行期；`capture=none` 的 site 必须给每个点显式写 `actions: []` 或 `[check_conditions]`（省略 `actions` 等于默认含 `capture`）；
  - 存在点位 `actions` 含 `check_conditions` 且 `capture.conditions` 含 `illumination_range` 时，`measurements` provider 不能是 `none`，且 site 的 `measurements.yaml` 覆盖这些点位的 `illumination_lux`（`actions` 不含 `check_conditions` 的点位不要求）；
  - `profile.runtime.providers.measurements ∈ {table, synthetic}` 时 site 必须提供 `measurements.yaml`；
  - `profile.runtime.providers.battery = scripted` 时 task 必须配置 `low_battery`；
  - `profile.runtime.providers.battery = none` 且 task 配置了 `low_battery`：加载失败（永远不会触发）。实机没有电量话题时 task 不写 `low_battery`；
  - task 配置了 `low_battery` 时必须存在 `charging_point`；`charging=docking` 已在 profile 校验拒绝；
  - task 配置了 `charging_point` 时，其 `pose` 的 `(x, y, yaw)` 必须与 `dock.yaml` 的 `(x, y, yaw)` 一致（浮点按 `abs(a - b) <= 1e-9` 比较），不一致加载失败。
- 需要完整数据的调用点显式提出要求：
  - 不要求 task/正式地图（只需第一级数据；若 site 配了 `task_config`，加载时仍按 4.2 自动做第二级校验）：`mapping.launch.py`、`slam.launch.py`、`preflight --check-set mapping`、`route_driver`、`teleop_arrow`、`big_patrol_monitor`、全部建图脚本；
  - `require_map_file()`：`navigation.launch.py`；
  - `require_task()` 与 `require_map_file()`：`patrol.launch.py`、`preflight --check-set patrol`、`02_run_patrol.sh`、`big_patrol_client`；
  - `require_task()`：`big_patrol_config_summary`；
  - `map_check --site`：`task` 存在时检查全部点位，不存在时打印“未配置点位，跳过点位检查”。

### 4.6 `task.yaml`（TaskConfig）

```yaml
name: <task_name>
frame_id: map                     # 必须等于 profile.frames.map（4.5 加载期校验）
waypoints:
  - name: <waypoint_id>
    device: <device_id>           # 可省，仅写入报告
    pose: {x: 0.0, y: 0.0, yaw: 0.0}
    actions: [check_conditions, capture]   # 省略时默认这两项；显式 [] 表示只导航到达
charging_point: {name: <dock_point_id>, pose: {x: 0.0, y: 0.0, yaw: 0.0}}   # 可省；与 waypoint 同形
policy:
  retry: {max_retries: 1, server_wait_timeout_s: 30.0, navigation_timeout_s: 120.0}
  capture:
    settle_timeout_s: 8.0
    image_timeout_s: 5.0
    stable_linear_speed_mps: 0.03
    stable_angular_speed_rps: 0.05
    # 省略时默认 [motion_stable, image_fresh, illumination_range]；
    # 默认项与 provider 不兼容时（capture=none 含 image_fresh，或 measurements=none 含 illumination_range）
    # 且存在 check_conditions 点位，加载直接报错——不会自动裁剪，必须显式写出可用子集
    conditions: [motion_stable, image_fresh, illumination_range]
    illumination_min: 100.0
    illumination_max: 1200.0
    exposure_gain_min: 0.25
    exposure_gain_max: 4.0
    exposure_gain_step: 0.5
  charging: {duration_s: 10.0, initial_percent: 35.0}
  low_battery: {after_waypoint: <waypoint_id>, battery_percent: 15.0, threshold_percent: 20.0}  # 可省
```

校验：

- `task.name` 必填非空；`frame_id` 必填非空，且必须等于 `profile.frames.map`（4.5 加载期校验）；`waypoints` 必须是非空列表；
- waypoint id 唯一且匹配 `^[A-Za-z0-9_-]+$`；`device` 可省，必须是字符串；`pose` 的 `x/y/yaw` 必须是有限数字；
- `charging_point` 可省（`low_battery` 配置时必填，并和 `dock.yaml` 的 `(x, y, yaw)` 一致，一致性由 4.5 加载期校验）；提供时 `name` 必须非空且匹配同一正则、不能与任何 waypoint 重名，`pose` 的 x/y/yaw 必须有限；
- `low_battery.after_waypoint` 必须存在且不能是最后一个点；`battery_percent`、`threshold_percent` 必须在 0–100 之间且 `battery_percent < threshold_percent`；`charging_point` 必须存在；
- `retry.max_retries` 必须是非负整数；`retry.server_wait_timeout_s`、`retry.navigation_timeout_s`、`capture.settle_timeout_s`、`capture.image_timeout_s`、`charging.duration_s` 必须 > 0；`capture.stable_linear_speed_mps`、`capture.stable_angular_speed_rps` 必须 >= 0；`charging.initial_percent` 必须在 0–100 之间；省略的 `retry`/`capture`/`charging` 子键沿用默认值（与旧实现相同），未知子键报错；
- `actions` 必须是列表，每项在注册表 `{'check_conditions', 'capture'}`，不允许重复，按集合语义处理（顺序无关；引擎始终先条件后拍照）；显式写 `actions: null` 视为配置错误（只能省略表示默认动作，或写 `[]` 表示只到达）；
- `capture.conditions` 非空，每项在 `{'motion_stable', 'image_fresh', 'illumination_range'}`，不允许重复；
- `capture` 数值合法：`illumination_min >= 0`、`illumination_min < illumination_max`、`exposure_gain_min > 0`、`exposure_gain_min <= exposure_gain_max`、`exposure_gain_step > 0`；
- 省略 `capture.conditions` 且存在 `actions` 含 `check_conditions` 的点位时，默认列表中的 `image_fresh` 与 `capture=none` 冲突、或 `illumination_range` 与 `measurements=none` 冲突，加载失败并提示显式写 `conditions` 子集（不做自动裁剪）；
- 存在点位 `actions` 含 `check_conditions` 且 `capture.conditions` 含 `illumination_range` 时，profile measurements 不是 `none` 且 `measurements.yaml` 覆盖这些点位的 `illumination_lux`，否则加载失败并说明原因；
- 省略 `actions` 与显式 `actions: []` 在 YAML 解析时必须是 `None` 与 `[]` 两种值，不能都归一成空列表。
- `charging_point` 与 waypoint 用同一种写法：`name` 加 `pose: {x, y, yaw}`；`TaskConfig.charging_point: Waypoint | None`，但**解析充电点时 `actions` 固定为 `()`**（不套用 waypoint 的默认 `[check_conditions, capture]`），`device` 为空串。这样 `nav.go_to`、`map_check` 和引擎只处理一种点位结构，不需要“waypoint 读 `pose`、充电点读扁平字段”的两套取值；`dock.yaml` 仍是扁平的 `x/y/yaw`，两者一致由 4.5 的加载期校验保证。旧配置里扁平的 `charging_point` 迁移时改成 `pose` 写法，且充电点不参与巡检动作。

`actions` 组合语义：`[check_conditions, capture]` 为默认完整巡检；`[capture]` 跳过条件检查直接等停稳/新图后拍照；`[]` 只导航到达并记录（不拍照）；`[check_conditions]` 单独使用合法，只做条件判定不保存照片（结果记入报告，见第 8 节）。`capture: none` 的 profile 下不能有含 `capture` 的点位（4.5 加载期拒绝）。

数据类：`Waypoint(name, device, x, y, yaw, actions)`、`RetryPolicy`、`CapturePolicy`、`ChargingPolicy(duration_s, initial_percent)`、`LowBatteryPolicy`、`TaskConfig`、`TeleopConfig(linear_speed, angular_speed, key_timeout, publish_rate)`（site 可选 `teleop` 小节解析结果，缺省内置保守默认）。充电方式由 `profile.runtime.providers.charging` 决定，task 不写。

`charging.initial_percent` 只用于**全部点位结束后最终返航**的 timed 充电起点（保持现有实现语义）；中途低电量返航时 timed 充电的起点使用当时的实际电量读数（`scripted` 为 `low_battery.battery_percent`，`battery_topic` 为采样值）。

### 4.7 `dock.yaml` 与 `measurements.yaml`

```yaml
# dock.yaml：只允许 x/y/yaw 三个有限数字；是出生位姿与充电点的唯一出处
x: 0.0
y: 0.0
yaw: 0.0

# measurements.yaml：provider=table|synthetic 时使用；键为 waypoint id
# table：直接记录测量值（任意静态字段）；
# synthetic：静态字段原样返回，另把 ranges 按 f"{run_id}:{waypoint_id}" 种子（与现有实现一致）
#            生成读数字段，并带 simulated: true
<waypoint_id>:
  illumination_lux: 300.0            # 条件 illumination_range 读取该键
  # table 示例：temperature_c: 40.2
  ranges:                            # 仅 synthetic 使用：字段 -> {min, max, digits}
    temperature_c: {min: 30.0, max: 55.0, digits: 2}
    vibration_mm_s: {min: 1.0, max: 5.0, digits: 3}
    pressure_mpa: {min: 0.45, max: 0.65, digits: 3}
```

说明：上面 ranges 的区间只是格式示例；搬迁现有站点时应把旧 `reporting.py` 的 `SIMULATED_MEASUREMENT_RANGES` 原值搬进 `measurements.yaml`，不要沿用示例数字。

要求：

- `measurements.yaml` 必须覆盖 task 中全部 waypoint（provider=table|synthetic 时）；task 使用 `illumination_range` 的点位必须含 `illumination_lux`；静态字段名与 `ranges` 字段名不能冲突（冲突加载失败）；
- `illumination_lux` 必须是有限数字（只作条件输入，不写入报告 measurements）；保留字段名 `ranges`、`simulated` 不能作为静态测量字段（与 `simulated: true` 标记冲突，加载失败）；
- `synthetic` 的 `ranges` 可省略（省略时不生成额外模拟读数字段，结果仍带 `simulated: true`）；提供时必须是映射，每个字段的 `min`/`max` 为有限数字且 `min <= max`、`digits` 为非负整数；静态字段值必须是可 JSON 序列化的标量；
- `synthetic` 的 `ranges` 字段名/区间合法且每个区间 `min <= max`、`digits >= 0`；每个字段生成值 = `round(rng.uniform(min, max), digits)`，种子字符串固定 `f'{run_id}:{waypoint_id}'`；
- 拍照结果里的 `measurements` 字段只包含“静态测量字段 + synthetic 生成字段”，**不包含** `ranges` 和 `illumination_lux`（后者只作条件输入，报告点位的 `effective_lux` 单独记录）；`synthetic` 结果必须带 `simulated: true`，`table` 结果不带；
- `charging_point` 与 `dock.yaml` 的 `(x, y, yaw)` 必须一致（加载期校验，见 4.5）；
- 点位必须在正式地图空闲格（由 `map_check --site` 与 site 仓库自带的测试检查）。

---

## 5. 通用 Provider（`big_ros2_payload`）

所有 provider 与机器人无关，由 profile 的 `runtime.providers` 选择；provider id 注册表在 `big_ros2_core/providers.py`，实现全在 `big_ros2_payload`。`big_ros2_payload` 只依赖 `big_ros2_core`；`conditions.py`、`image_io.py` 为纯 Python / 标准库实现（沿用现有 `ros2_demo_go2_patrol` 版本），不依赖 rclpy、sensor_msgs 或图像库。需要 ROS 订阅的数据（相机图像、里程计速度、电池读数、TF 位姿）一律由 `big_ros2_ros.topic_sampler` 采集，provider 只通过下面的 `Sampler` 协议读快照——`battery_topic` 也不例外，payload 里没有也不需要有 `sensor_msgs` 的 import。

| kind | id | 行为 | 配置依据 |
|---|---|---|---|
| capture | `camera_topic` | 从 `Sampler` 取 `profile.topics.camera` 最近帧（仅当 `image_age() <= task.policy.capture.image_timeout_s` 才可用，过期帧不得拍照），按曝光增益缩放亮度并编码 PNG（`image_io`），写到 `<run_dir>/images/<waypoint_id>.png`；`supports_capture=True` | profile、task |
| capture | `none` | `supports_capture=False`；`sample_conditions` 仍可用（速度来自 sampler、光照来自 `measurement_fields.get('illumination_lux')`、`image_ready=False`）。不能与含 `capture` 动作的点位同用（4.5 加载期拒绝，引擎里没有“provider 为 none 就跳过”的分支） | — |
| measurements | `table` | 返回 `site.measurements.yaml[waypoint_id]` 的静态测量字典 | site |
| measurements | `synthetic` | 同上静态字段，另按 `f'{run_id}:{waypoint_id}'` 种子从 `ranges` 生成固定伪随机读数并标 `simulated: true` | site |
| measurements | `none` | 不提供光照等测量，条件 `illumination_range` 不可用 | — |
| battery | `scripted` | 仅当 `waypoint == low_battery.after_waypoint` 时返回 `low_battery.battery_percent`，其余时刻返回 `None` | task |
| battery | `battery_topic` | 从 `Sampler.battery_percent()` 取最近一次有效读数（0–100）；`topics.battery` 为空、从未收到、样本年龄超过 `profile.sensors.battery_timeout_s`（默认 5 s）、NaN 或越界都返回 `None`。provider 自己不订阅 ROS | profile |
| battery | `none` | 不支持电量；与 task 的 `low_battery` 同时出现时加载期拒绝（4.5），运行期不再出现“电量未知”的低电量分支 | — |
| charging | `timed` | 分 5 步从传入的 `initial_percent` 到 100，每步用可被中断的等待（事件/轮询，不用不可中断的 `sleep`）；`duration_s` 由引擎按 `task.policy.charging.duration_s` 传入 | task |
| charging | `manual` | 只返回 `manual`，不写 target、不发充电事件；中途低电量时不能自动恢复 | — |
| charging | `docking` | M4 预留；首版加载期报未实现 | — |

接口约定：`Sampler`/`PoseLookup` 协议（纯类型，无 ROS 依赖）定义在 `big_ros2_core/sampler.py`（`big_ros2_ros.topic_sampler` 实现，payload 与 patrol 通过 core 引用，避免 ROS 层反向依赖 payload）；provider 协议与条件评估在 `big_ros2_payload`（`providers.py` / `conditions.py`，`big_ros2_patrol` 只依赖它们）：

```python
@dataclass(frozen=True)
class PoseLookup:
    pose: dict | None                  # 成功时 {frame_id, x, y, orientation: {x, y, z, w}}
    error: str | None = None           # 失败原因（超时、TF 查不到等）

class Sampler(Protocol):                    # 由 big_ros2_ros.topic_sampler 提供
    def linear_speed(self) -> float | None: ...    # 最近一帧；里程计断流超过有效期返回 None
    def angular_speed(self) -> float | None: ...   # 同上
    def image_fresh(self, timeout_s: float) -> bool: ...   # 最近一帧到达时间在 timeout_s 内
    def image_age(self) -> float | None: ...               # 最近一帧年龄（秒）；无帧返回 None
    def latest_image(self): ...                            # 最近一帧（可能过期，是否可用由调用方按年龄判断）
    def battery_percent(self) -> float | None: ...         # 最近一帧 BatteryState.percentage*100；无有效样本/过期返回 None
    def lookup_pose(self, map_frame: str, base_frame: str,
                    timeout_s: float = 3.0) -> PoseLookup: ...

@dataclass(frozen=True)
class ConditionSample:
    linear_speed: float | None
    angular_speed: float | None
    image_ready: bool
    illumination_lux: float | None      # measurements 缺失或未要求光照时为 None
    exposure_gain: float = 1.0

@dataclass(frozen=True)
class ConditionResult:
    ok: bool
    reason: str
    effective_lux: float | None         # illumination_lux 为 None 时为 None
    next_gain: float | None = None      # 不通过且还能调整时给出建议的曝光增益；None 表示不用调或调不了

@dataclass(frozen=True)
class CaptureResult:
    ok: bool
    photo: str | None = None            # 相对 run_dir，如 images/<waypoint_id>.png
    actual_pose: dict | None = None
    timestamp: str | None = None
    error: str | None = None            # ok=False 时的失败原因

class CaptureProvider(Protocol):
    supports_capture: bool                       # camera_topic=True；none=False
    def sample_conditions(self, waypoint, gain: float, sampler: Sampler,
                          measurement_fields: dict) -> ConditionSample: ...
    def capture(self, waypoint, gain: float, sampler: Sampler,
                measurement_fields: dict, run_dir: Path) -> CaptureResult: ...

class MeasurementProvider(Protocol):
    def lookup(self, waypoint) -> dict: ...          # 缺失返回 {}；返回原始字典（含 illumination_lux/ranges）
    def report_fields(self, waypoint, run_id: str) -> dict: ...  # 用于报告 measurements 的过滤/生成结果

class BatteryProvider(Protocol):
    simulated: bool                              # scripted=True；battery_topic / none=False
    def sample(self, waypoint) -> float | None: ...  # None = 不支持/未知

class ChargingBehavior(Protocol):
    simulated: bool                              # timed=True；manual=False
    def charge(self, charging_point, duration_s: float, target: dict, initial_percent: float,
               emit, interrupted, reason: str = '') -> str: ...  # charged | manual | interrupted
    # charging_point 是任务里的 Waypoint（取 .name 用于事件），与任务 charging_point 同形
```

线程契约：`Sampler.lookup_pose()` 可由巡检引擎后台线程调用；`TopicSampler` 内部必须把 TF 查询投递到持有 executor 的执行器线程（定时器/回调），后台线程等待结果或超时，**绝不从后台线程直接读 `tf2_ros.Buffer`**。失败返回 `PoseLookup(pose=None, error=...)`，不抛异常。`CaptureProvider` 构造时从 `profile` 保存 `frames.map`/`frames.base`，拍照时用同一个 `sampler.lookup_pose(...)` 取 `actual_pose`。

接口约定：

- 引擎调用 provider 前自己取测量字典：`sample_conditions` 收到 `measurements.lookup(wp)`（原始字典）；`capture` 收到 `measurements.report_fields(wp, run_id)`（已过滤/生成、可直接写入报告的字典），成功时点结果的 `measurements` 由引擎填入这份字典，所以 `CaptureResult` 不重复携带它；
- 图像新鲜规则：`capture` provider 在 `build_payload` 构造时保存 `task.policy.capture.image_timeout_s`；只有 `sampler.image_age()` 非 None 且 `<= image_timeout_s` 时才使用 `sampler.latest_image()`，否则返回 `CaptureResult(ok=False, error='拍照时没有新鲜相机图像')`（超时后的旧帧不得用于拍照，按一次 attempt 失败重试/跳过）。`sample_conditions` 的 `image_ready` 用 `sampler.image_fresh(image_timeout_s)`；`[capture]`（无条件）遇到无新鲜帧同样捕获失败走重试；
- `CaptureProvider.capture` 不抛异常：读不到 TF 位姿（`sampler.lookup_pose()` 返回 `pose=None`）、没有新鲜图像、`image_io` 不支持的编码等都返回 `CaptureResult(ok=False, error='...')`，由引擎记 `capture_failed` 并按尝试次数重试；
- `Sampler.linear_speed()` / `angular_speed()`：`TopicSampler` 给每帧里程记的速度快照记下到达时刻；超过有效期 `big_ros2_core.sampler.odom_stale_after_s(profile.sensors.odom_min_rate_hz)`（至少 1 s，且不少于 profile 最小频率的 3 个周期）没有新里程计时返回 `None`，`motion_stable` 随之按“没有里程计，无法确认机器人已停稳”判不通过——里程计断流后不得拿旧速度判定停稳；`route_driver` 的停车判定共用同一条有效期规则（7.3）；
- `Sampler.battery_percent()`：`TopicSampler` 仅在 `profile.topics.battery` 非空时创建 `sensor_msgs/BatteryState` 订阅（空话题名 rclpy 不接受）；回调里把有限且在 0–1 的 `percentage` 乘 100，连同到达时刻存成快照，其它线程只读快照；样本年龄超过 `profile.sensors.battery_timeout_s` 时也返回 `None`。体检里的电池检查（第 6 节）使用同一套“有限、0–1、年龄 <= battery_timeout_s”的有效判定，避免体检通过而引擎读到 `None`；
- `ChargingBehavior.charge` 写入 `target` dict 和发出充电事件；`duration_s` 由引擎传 `task.policy.charging.duration_s`，`target` 总由引擎传入一个 dict（timed 与 manual 相同），不需要 provider 判断 None：
  - `timed`：`simulated=True`；开始前写 `{'status': 'charging', 'battery_percent': initial_percent, 'initial_percent': initial_percent, 'simulated': True}`；每步更新 `battery_percent`；完成时写 `status='charged'`、`battery_percent=100.0`、`finished_at`；被中断时写 `status='interrupted'`。事件 `charging_started` / `charging_progress` / `charging_complete` 均带 `simulated=True`，并透传 `reason`（低电量返航时为 `'low_battery'`，最终返航为空）；返回 `charged | interrupted`；
  - `manual`：`simulated=False`；不写 `target`、不发充电事件，返回 `manual`；引擎写 `target.update({'status': 'manual', 'battery_percent': None, 'simulated': False})`（最终返航写入 `summary.charging`；中途低电量写入 `recharge.charging`，`recharge.status=manual`，见第 8 节）；
- `capture=none` 的 `sample_conditions` 返回 `linear_speed/angular_speed`（来自 sampler）、`image_ready=False`、`illumination_lux=measurement_fields.get('illumination_lux')`、`exposure_gain=gain`，供 `[check_conditions]` 且条件不含 `image_fresh` 的场景使用；
- 点位结果的 `timestamp` 与充电的 `finished_at` 统一取 `big_ros2_core.timestamps.utc_timestamp()`（UTC、带时区的 ISO 8601），不因点位动作不同而格式不同；事件时间戳与运行的 `started_at` / `finished_at` 仍是本地时间（给人看时间轴用的）。

条件评估（`conditions.py`，沿用现有实现）：

- `effective_lux = illumination_lux * gain`（`illumination_lux` 为 None 时为 None）；`next_exposure_gain` 按 `illumination_min/max`、`exposure_gain_min/max/step` 计算下一步增益，已到极限或无法调整时返回 `None`；
- `evaluate_conditions(sample, policy)` 只评估 `policy.conditions` 中列出的项，固定顺序：`motion_stable`（需要 odom 速度）→ `image_fresh`（需要相机最近帧）→ `illumination_range`（需要 `illumination_lux`）；不含的项不检查，也不要求对应数据；`illumination_range` 不在列表里时 `effective_lux` 允许为 None；
- `CaptureProvider.sample_conditions` 用 `measurement_fields.get('illumination_lux')` 取光照值（缺失为 None；不要求光照的 `[check_conditions]` 点位不会因 `KeyError` 失败）；conditions 含 `illumination_range` 时缺失由加载期校验保证不会发生。

依赖方向：`big_ros2_payload` 只依赖 `big_ros2_core`，不反向依赖 `big_ros2_patrol`；`ConditionSample / ConditionResult / CaptureResult / evaluate_conditions / next_exposure_gain` 都定义在 `big_ros2_payload/conditions.py`。

工厂 `build_payload(profile, site, task, sampler) -> PayloadBundle(capture, measurements, battery, charging)`：只按**已经通过 `load_site_and_profile` 校验**的配置构造实现；遇到未实现项（如 `docking`）抛 `PayloadConfigError`，不在运行中假装有数据。组合校验规则不在这里重复实现。`PayloadBundle` 的四个成员就是第 8 节引擎构造函数要注入的四个 provider，`node.py` 原样拆开传入，不再有别的打包方式。

---

## 6. ROS 适配层（`big_ros2_ros`）

```text
src/big_ros2_ros/big_ros2_ros/
├── preflight_rules.py   # 纯函数规则 + CheckResult(name, ok, detail)
├── preflight.py         # Node + CLI，按 check_set 轮询输出结论，退出码 0/1
├── nav2_client.py       # Nav2NavigateToPose：server_ready/go_to/cancel；Waypoint → PoseStamped 在这里转换
├── pose_utils.py        # waypoint_to_pose_stamped（依赖 geometry_msgs；纯数学的 yaw_to_quaternion 在 big_ros2_core）
├── topic_sampler.py     # 图像最近帧、里程计速度、电池读数、TF 位姿轮询（执行器线程查 TF）；实现 5 节的 Sampler 协议
├── cmd_vel.py           # build_command：Twist / TwistStamped 构造（mapping 与 tools 共用这一份）
├── odom_snapshot.py     # 读一帧里程计并打印位姿与速度（06_monitor.sh 用）
└── monitor.py           # 通用位姿/事件监控逻辑
```

命令行：

```bash
ros2 run big_ros2_ros preflight --site <site_id|路径> --check-set mapping --timeout 90
ros2 run big_ros2_ros preflight --site <site_id|路径> --check-set patrol  --timeout 90
```

加载级别：`--check-set mapping` 不要求 task 与正式地图（新建 site 没有 task、没有正式地图也能体检；若配了 `task_config` 仍按 4.2 自动做第二级校验）；`--check-set patrol` 另外要求 `require_task()` 与 `require_map_file()` 成功（见 4.5）。

体检行为：启动后**轮询**所有检查项，直到全部通过（立即退出 0）或超过 `--timeout`（打印未通过项及原因，退出 1）；每 15 s 打印一次进度。launch 内与节点同时启动，不依赖启动顺序（见 7.1）。

检查项全部从 profile/site（及 site 的 task）推导：

| check_set | 检查项 | 通过条件 |
|---|---|---|
| mapping | 时钟（仅 `require_clock`） | 频率 ≥ `profile.sensors.clock_min_rate_hz` |
| mapping | 雷达 | topic、frame、点数（非 0 时）、有效率、频率 |
| mapping | 里程计 | `(frames.odom, frames.base)`、频率 |
| mapping | 关节（`topics.joints` 非空时） | 数量（非 0 时）、频率 |
| mapping | TF `frames.map → frames.scan` | 随总体检轮询，直到可查到或超过 `--timeout` |
| mapping | 地图 `/map` | 宽高 ≥ 2、`resolution == profile.sensors.map_resolution`（误差 1e-9）、原点有限 |
| mapping | SLAM | `/slam_toolbox/get_state` == active |
| mapping | cmd_vel 类型 | 若有发布者（`get_publishers_info_by_topic(profile.topics.cmd_vel)`）则实际消息类型必须与 `profile.topics.cmd_vel_type` 一致；无发布者记“未发现发布者”并通过 |
| patrol | 时钟、雷达、里程计、关节 | 同上 |
| patrol | 相机（`capture=camera_topic`） | 编码（`camera_encoding` 为空串时不检查）、频率、图像新鲜（最近一帧到达时间 ≤ `task.policy.capture.image_timeout_s`） |
| patrol | TF `frames.map → frames.base` | 同上（随总体检轮询，没有单项超时） |
| patrol | 地图 `/map` | 同上 |
| patrol | AMCL | lifecycle state == active（`/amcl/get_state`） |
| patrol | 生命周期 | `profile.nav2.lifecycle_nodes` 全部 active |
| patrol | 导航 Action | `/navigate_to_pose` server ready |
| patrol | 电池（task 配置了 `low_battery` 且 `battery=battery_topic` 时） | 最近一次有效 `BatteryState` 的 `percentage` 为有限数且在 0–1，且样本年龄 `<= profile.sensors.battery_timeout_s`（与 `Sampler.battery_percent()` 同一套“有限、0–1、未过期”有效判定；NaN/越界/过期为未提供有效电量，并在 detail 中说明原因）；未配置 `low_battery` 时不检查电池，避免没用电池的实机被体检卡住 |
| patrol | cmd_vel 类型 | 必须存在发布者且实际消息类型与 `profile.topics.cmd_vel_type` 一致（不能因启动瞬间无发布者而跳过） |

订阅的建立规则（与 `preflight.py` 一致）：`topics.joints` 非空才建关节订阅；相机订阅只在 `check_set == 'patrol'` 且 `capture == 'camera_topic'` 时建立（对应相机检查项同条件加入）；电池订阅只在 `_checks_battery()` 且 `topics.battery` 非空时建立——其中 `_checks_battery()` 要求 `check_set == 'patrol'`、`task.policy.low_battery` 非空且 `battery` provider 为 `battery_topic`。而巡检节点的 `TopicSampler` 电池订阅只看 `topics.battery` 非空（不看 low_battery 或 provider）。

注意：巡检 `TF` 检查显式用 `map → base`（与旧实现 `map → scan` 不同，旧测试断言需按新规则更新）；地图检查保留 `sensors.map_resolution` 比对；`scan_expected_points`/`joints_expected_count` 的 `0 = 不限` 在规则函数里必须判定为 `expected == 0`（旧实现是 `expected is None`，迁移时同步改，否则 `0` 会被当作“要求 0 个点”而失败）；`cmd_vel` 类型用 `get_publishers_info_by_topic()` 核对发布者的 `topic_type`（要求类型集合精确等于单一元素 `['geometry_msgs/msg/' + profile.topics.cmd_vel_type]`）；`battery_topic` 的 NaN 和超过 `battery_timeout_s` 的过期样本都视为无效（与 5 节 battery provider 返回 None 的行为一致，避免体检通过但引擎读不到电量）；`--check-set mapping` 启动前 `profile.require('mapping')`，`--check-set patrol` 启动前 `profile.require('navigation')` 与 `profile.require('patrol')`。

---

## 7. 场景入口（`big_ros2_bringup`）

### 7.1 launch

```text
src/big_ros2_bringup/launch/
├── mapping.launch.py
└── patrol.launch.py
```

两者都调用 `load_site_and_profile` → `resolve_adapter(profile.runtime.adapter)`，用 `spec.launch_package`/`spec.launch_file` 通过 `get_package_share_directory` 拼出适配 launch 路径，不写死任何包名。启动前按能力门控：`mapping.launch.py` 调 `profile.require('mapping')`；`patrol.launch.py` 调 `profile.require('navigation')` 与 `profile.require('patrol')`（false 时直接报错退出，不静默降级）。这一步的配置错误（`ConfigError`：没选 site、能力未启用、没有 task 或正式地图、适配器找不到）只向 stderr 打印一行 `错误: <launch 文件名> 无法启动：<原因>` 并以退出码 1 结束，不让 `ros2 launch` 把它包成 traceback；此时还没有任何进程被启动。`navigation.launch.py` 的加载在 `OpaqueFunction` 里，launch 自己会报一行 `[ERROR] [launch]: Caught exception in launch (see debug for traceback): <原因>` 并以 1 退出，不需要额外处理。

加载级别：`mapping.launch.py` 不要求 task 与正式地图（第一级数据）——新建 site 还没有 task、没有正式地图，也必须能启动建图；若 site 配了 `task_config` 则按 4.2 自动做第二级校验。`patrol.launch.py` 另外调 `site.require_task()` 与 `site.require_map_file()`（见 4.5）。

适配 launch 的参数用 `IncludeLaunchDescription(launch_arguments=[(name, value), ...])` 传入**列表对**（不能用 dict：dict 无法保留同名重复键）：先放 `site.adapter_args` 的 `(key, value)`，再放标准参数（`use_sim_time`、`x_pose`/`y_pose`/`yaw` 来自 `dock.yaml`、`z_pose` 不传用适配器默认 0.0；只传 `spec.standard_args` 里声明了的，`test_mapping_launch.py` / `test_patrol_launch.py` 断言；`spec.supports_world` 时传 `world`；`spec.supports_headless` 时传 `headless`），`ros2 launch` 对同名参数最后一次生效，因此标准参数优先。

`mapping.launch.py` 组成（并发启动 + 事件门控，不是串行等待）：

1. adapter launch：如上；
2. `big_ros2_mapping/launch/slam.launch.py`（`slam_params_file=<site.slam_params>`、`use_sim_time`）；
3. `big_ros2_ros preflight --site <resolved site.yaml> --check-set mapping --timeout <check_timeout>`（内部轮询到通过或超时）；
4. RViz（`use_rviz` 为 true 时）：`RegisterEventHandler(OnProcessExit(target_action=preflight, on_exit=<函数>))`，回调签名是 `(event, context)`，在里面读 `event.returncode`（本机 launch 版本实测：`on_exit` 传**函数**时收到的就是 `ProcessExited` 事件，带 `returncode`）：
   - 为 0 且 `site.rviz.mapping` 存在 → 返回 RViz 节点；
   - 为 0 但 site 没有 rviz 文件 → 返回一行 `LogInfo`（“site 未配置 rviz 文件，不启动 RViz”），不启动 RViz；
   - 非 0 → 返回 `LogInfo`（打印体检失败，提示排障），**不启动 RViz**，保持 adapter/slam 运行供排障（由用户 Ctrl-C 或 cleanup 收尾）。

   `on_exit` 传**动作列表**（`on_exit=[...]`）时拿不到 `returncode`，所以要传函数；不需要为这件事写 `EventHandler` 子类。

launch 参数：`headless`（默认 `true`；仅 `supports_headless=True` 的 adapter 接收，否则忽略）、`use_rviz`（默认 `true`）、`use_sim_time`（默认由 `profile.mode` 推导）、`check_timeout`（默认 `90.0`）。

`patrol.launch.py` 组成：

1. 同上的 adapter launch；
2. `big_ros2_navigation/launch/navigation.launch.py`（传 `site=<resolved site.yaml>` 与 `use_sim_time`；navigation launch 在 `OpaqueFunction` 内调用 `load_site_and_profile` 并 `require_map_file()`，`use_sim_time` 参数为空时按 `profile.mode` 推导；地图取 `site.map_yaml`、覆盖取 `site.nav2_overrides`、AMCL 初始位姿取 `site.dock` 的 x/y/yaw 作为默认值（与旧 `navigation.launch.py` 从 dock 读取一致，`patrol.launch.py` 不重复传 `initial_pose`）；`autostart`/`use_composition` 同旧 launch，并把 `slam:=False`、`use_localization:=True` 传给 `nav2_bringup`）；
3. `big_ros2_ros preflight --site <resolved site.yaml> --check-set patrol --timeout <check_timeout>`（同样轮询）；
4. RViz（`site.rviz.patrol`）：同样由 preflight 的退出码门控，规则与建图一致。

launch 参数：`headless`（默认 `false`，与旧巡检 launch 一致）、`use_rviz`（默认 `true`）、`use_sim_time`（默认由 `profile.mode` 推导，并原样传给 adapter launch 与 navigation launch，保证两边时钟一致）、`check_timeout`（默认 `90.0`）。脚本 `01_start.sh` 不依赖这些默认值，总是显式传 `headless:=` 与 `use_rviz:=`（见 7.4）。

### 7.2 导航层（`big_ros2_navigation`）

```text
src/big_ros2_navigation/
├── config/nav2_params_jazzy.yaml      # 通用模板（不含具体场地）
├── launch/navigation.launch.py
├── big_ros2_navigation/
│   └── params.py                      # build_param_rewrites(profile, dock, params) / build_params(profile, dock, overrides) / build_params_file(profile, dock, overrides_path)
├── test/test_params.py
└── setup.py                           # ament_python：data_files 安装 config/ 与 launch/
```

模板定位：优先 `get_package_share_directory('big_ros2_navigation')/config/nav2_params_<distro>.yaml`；取不到（没 source ROS 的单元测试）时用包源码树里的 `config/`（`Path(__file__).resolve().parents[1] / 'config'`，即包根下的 `config/`）。

参数改写表按 `profile.nav2.distro` 生成，分公共表与 jazzy/humble 专属表；表里列出的路径/键在对应 distro 模板中必须存在，缺键在构造改写表时直接报错：

```text
# 公共：按叶子键名改写（覆盖模板中所有同名键，与旧 RewrittenYaml 等价）
# 注意：匹配的是原始 YAML key 字符串，不 split('.')；'initial_pose.x' 本身就是一个完整 key
robot_base_frame, base_frame_id, robot_radius, scan_topic, odom_topic,
laser_max_range, laser_min_range, vx_max, wz_max,
'initial_pose.x', 'initial_pose.y', 'initial_pose.yaw'

# 公共：按完整路径改写（同名叶子在多处含义不同，必须按路径）
amcl.ros__parameters.global_frame_id                      = profile.frames.map
bt_navigator.ros__parameters.global_frame                 = profile.frames.map
behavior_server.ros__parameters.global_frame              = profile.frames.map
behavior_server.ros__parameters.local_frame               = profile.frames.odom
global_costmap.global_costmap.ros__parameters.global_frame = profile.frames.map
amcl.ros__parameters.odom_frame_id                        = profile.frames.odom
collision_monitor.ros__parameters.odom_frame_id           = profile.frames.odom
local_costmap.local_costmap.ros__parameters.global_frame  = profile.frames.odom
local_costmap.local_costmap.ros__parameters.voxel_layer.scan.topic = profile.topics.scan
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.topic = profile.topics.scan
collision_monitor.ros__parameters.scan.topic              = profile.topics.scan
collision_monitor.ros__parameters.cmd_vel_out_topic       = profile.topics.cmd_vel
# 速度平滑器会对输出做硬限幅：不改写的话 profile.motion 只是 controller_server 的上限，整机上限仍是模板值。
# x / yaw 分量取 profile.motion，y 分量保留模板值，列表长度必须与模板一致（3）
velocity_smoother.ros__parameters.max_velocity            = [profile.motion.max_linear_speed_mps, <模板 y>, profile.motion.max_angular_speed_rps]
velocity_smoother.ros__parameters.min_velocity            = [-profile.motion.max_linear_speed_mps, <模板 y>, -profile.motion.max_angular_speed_rps]

# jazzy 专属（Humble 的 nav2_bringup 没有 docking_server，不生成这些路径/键，也不校验）
docking_server.ros__parameters.fixed_frame                = profile.frames.odom
docking_server.ros__parameters.base_frame                 = profile.frames.base
# 以下五个 enable_stamped_cmd_vel 仅 jazzy 模板有；humble 不生成、不校验（4.4 已拒绝 humble + TwistStamped）
controller_server.ros__parameters.enable_stamped_cmd_vel  = (profile.topics.cmd_vel_type == 'TwistStamped')
velocity_smoother.ros__parameters.enable_stamped_cmd_vel  = (profile.topics.cmd_vel_type == 'TwistStamped')
collision_monitor.ros__parameters.enable_stamped_cmd_vel  = (profile.topics.cmd_vel_type == 'TwistStamped')
behavior_server.ros__parameters.enable_stamped_cmd_vel    = (profile.topics.cmd_vel_type == 'TwistStamped')
docking_server.ros__parameters.enable_stamped_cmd_vel     = (profile.topics.cmd_vel_type == 'TwistStamped')
```

（`TwistStamped` 只在 `nav2.distro == jazzy` 合法。Jazzy 的 `controller_server`、`velocity_smoother`、`collision_monitor`、`behavior_server`、`docking_server` 都通过 `nav2_util::TwistPublisher` 声明 `enable_stamped_cmd_vel`（默认 `false`）——`behavior_server` 的这个参数是由它的各个行为插件库（spin、backup、drive_on_heading 等）声明的，`TwistPublisher` 是 header-only，所以只有插件库里有这个参数名，对 1.3.14 的二进制核实过。漏写会导致它们发出 `Twist` 而 `velocity_smoother` 收 `TwistStamped`；上游的 `nav2_params.yaml` 和旧模板里都没有这五个键，所以 Jazzy 模板中必须自己补上，默认 `false`。Humble 模板没有 `docking_server` 节和这五个键，改写表按 distro 不生成它们；Humble 模板也不得为了凑路径而伪造无关键。profile 校验已在 4.4 拒绝 `humble + TwistStamped`。）

`navigation.launch.py` 声明 `site`（必填）与可选的 `use_sim_time` 参数，以及 `autostart`（默认 `true`）与 `use_composition`（默认 `false`，原样传给 `nav2_bringup`）；`use_sim_time` 为空/缺省时按 `profile.mode` 推导，`patrol.launch.py` 把自身解析后的 `use_sim_time` 传入，保证 adapter 与 Nav2 使用同一时钟设置。

流程（在 `OpaqueFunction` 中）：

1. `yaml.safe_load` 模板 `nav2_params_<profile.nav2.distro>.yaml` 与可选的 `site.nav2_overrides.yaml`；
2. 深合并：dict 递归覆盖，其余类型直接替换；**类型校验**：模板中已有的标量键，覆盖值的类型必须兼容（float 键接受 int 并转 float；bool/str/int 不得跨类型；Python 里 `bool` 是 `int` 子类，判断类型时先排除 `bool`）；模板中已有的列表键分两种：**数值向量**（如 `velocity_smoother.max_velocity`，每个位置的含义固定），覆盖列表的长度必须与模板一致，元素逐个按标量规则校验；**字符串列表**（`plugins`、`critics`、`behavior_plugins` 这类插件名），允许增减元素、整体替换，元素必须是字符串；模板没有的键允许新增并保持 YAML 原生类型，同时在 stderr 打印一条警告（模板外的参数 Nav2 不报错也不生效，拼错的键只能靠这条警告发现），但若路径上某级已存在且不是映射则报错；不兼容直接报错退出；
3. 按上面改写表写入 profile/dock 推导值，直接写 Python 原生类型（float 写 float、frame/topic 写 str、bool 写 bool、`max_velocity`/`min_velocity` 写 float 列表），不要写成字符串再交给 `RewrittenYaml(convert_types=False)`；等价于现有 `RewrittenYaml(convert_types=True)` 的类型保持效果；
4. `yaml.safe_dump(..., sort_keys=False)` 写到临时 YAML（`tempfile`），把路径传给 `nav2_bringup/bringup_launch.py` 的 `params_file:=`；临时文件在 launch 生命周期内保留，用 `RegisterEventHandler(OnShutdown(...))` 删除；任一步失败直接报错退出，不静默回退到模板。

### 7.3 建图能力（`big_ros2_mapping`）

```text
src/big_ros2_mapping/
├── launch/slam.launch.py
├── big_ros2_mapping/
│   ├── map_promote.py                 # --maps-dir 与 --name 必传，无默认地图名
│   ├── map_check.py                   # 读 PGM/YAML + task 点位空闲格检查
│   └── route_driver.py                # --site + --route 必传；话题/类型/速度从 profile 与路线文件读取
└── setup.py
```

（`slam_params` 是 site 必填项，不存在兜底默认模板。）

地图操作固定针对 `resolved_site.site_dir / 'map'`（加载时已校验 `map_yaml.parent == <site_dir>/map`），地图名取 `site.map_yaml.stem`。三个工具都用模块方式运行，不需要 console_script：

```bash
python3 -m big_ros2_mapping.map_promote list     --maps-dir <site>/map --name <name>
python3 -m big_ros2_mapping.map_promote promote  --maps-dir <site>/map --name <name> [--candidate <时间戳>]
python3 -m big_ros2_mapping.map_promote rollback --maps-dir <site>/map --name <name> --to <时间戳>
python3 -m big_ros2_mapping.route_driver --site "$BIG_ROS2_SITE" --route <路线文件>
```

存图顺序：体检 mapping → **先 `sleep 8` 等待 `/map` 更新至少一个周期，再 `mkdir -p <site>/map/candidates/<ts>/`**（`slam_toolbox` 默认 `map_update_interval: 5.0`，`05_save_map.sh` 实现就是 `sleep 8` 在 `mkdir` 之前；不要刚停稳立刻存）→ `map_saver_cli -f <site>/map/candidates/<ts>/<name>`（保存后不得改名，YAML 的 `image:` 已写死 `<name>.pgm`；`map_saver_cli` 失败时脚本清理残留半成品 `.yaml`/`.pgm` 并删空目录，退出 1）→ `python3 -m big_ros2_mapping.map_check <candidate.yaml> --site "$BIG_ROS2_SITE"`（没通过时 `05_save_map.sh` 自动把整个候选目录移到 `map/rejected/<ts>/` 并退出 1，**避免失败候选留在 `candidates/` 被裸 `--promote` 选中**）→ 人工验收 → `--promote`。`--promote` 是复制候选到正式图（旧正式图先备份到 `backup/<候选时间戳>/`，首次建图无正式图时不产生备份），转正后候选目录仍留在 `candidates/`；裸 `--promote` 只从 `candidates/` 的成对候选中取时间戳最大的，不读 `rejected/`。另注意 `05_save_map.sh` 的 `--list/--promote/--rollback` 虽然不查仿真和残留驱动，但仍过 `_common.sh` 的 `site_cli` 校验——`site.yaml` 写了 `task_config` 时若 `task.yaml` 损坏会拦住文件子模式，此时可在 source 框架环境后直调 `python3 -m big_ros2_mapping.map_promote`（纯文件操作，只依赖 PyYAML）恢复。`05_save_map.sh` 存候选后必须执行这条带 `--site` 的 `map_check`；`map_promote` 不提供默认地图名，`<name>` 一律取 `site.map_yaml.stem`；`05_save_map.sh --promote <时间戳>` 内部传 `--candidate <时间戳>`。

`map_check --site` 不要求正式地图（加载第一级；若 site 配了 `task.yaml`，第二级照常校验）：检查地图与 task 全部点位（waypoint 和充电点同形，都是 `pose: {x,y,yaw}`，一套解析；充电点使用固定空 actions）；还没配 task（新建 site 首次建图）时打印“未配置点位，跳过点位检查”，只做地图文件检查并以 0 退出。正式地图还不存在不影响 `map_check`——它检查的是命令行给出的那张候选图；位置参数可以是候选/正式/任意路径的 YAML，不受 `site.map_yaml.parent == <site>/map` 约束（该约束只校验 `site.yaml` 的 `map_yaml`）。

路线文件（`site.auto_route` / `site.inner_route`）格式沿用现有路线文件：

```yaml
linear_speed: 0.25          # m/s，必须 <= profile.motion.max_linear_speed_mps
angular_speed: 0.8          # rad/s，必须 <= profile.motion.max_angular_speed_rps
heading_tolerance: 0.08
segment_timeout: 300.0
odom_timeout: 15.0
segments:
  - {type: turn, target: -1.5708}                  # 原地转向到 target（rad）
  - {type: drive_x, target: 0.0, heading: -1.5708} # 沿 x 走到 target，保持 heading
  - {type: drive_y, target: 6.45, heading: 1.5708}
```

`route_driver` 不要求 task/正式地图（新建 site 没有 task 也要能自动走图；配了 `task_config` 时第二级照常校验）；它从 profile 读取 odom/cmd_vel 话题与 `cmd_vel_type`（`Twist`/`TwistStamped`）、frame，从路线文件读取速度与分段；速度超限或 `segments` 为空直接报错；不提供默认 route。行驶中被 Ctrl-C 中断时先发停车指令再退出（退出码 1，表示路线没跑完）；行驶中里程计断流（按节点时钟计，超过 `odom_stale_after_s(profile.sensors.odom_min_rate_hz)`，见第 5 节）同样立即停车并以 1 退出，`odom_timeout` 只管启动等待。

### 7.4 脚本（`big_ros2_bringup/scripts/`）

脚本名与参数保持通用，不含具体实体名；脚本随包安装到 `<share>/big_ros2_bringup/scripts/`（开发期 `--symlink-install` 下源码路径与安装路径是同一个文件：实测安装路径是指向 `build/<pkg>/…` 的符号链接，后者再指向 `src/<pkg>/…`）。`setup.py` 的 `data_files` 必须按子目录分别映射，不能平铺：`scripts/*.sh` → `share/<pkg>/scripts`，`scripts/mapping/*.sh` → `share/<pkg>/scripts/mapping`，`scripts/patrol/*.sh` → `share/<pkg>/scripts/patrol`；入口脚本安装后保留可执行位（实测两种构建都保留；契约测试只断言入口脚本 `os.access(..., os.X_OK)`，`_common.sh` 自身不带可执行位）。子目录里的入口脚本用 `source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../_common.sh"` 引用公共文件。

```text
scripts/
├── _common.sh
├── mapping/
│   ├── 00_selftest.sh
│   ├── 01_start.sh              # ros2 launch big_ros2_bringup mapping.launch.py（sim/real 通用；前台 exec，T1）
│   ├── 02_pre_drive_check.sh    # big_ros2_ros preflight --check-set mapping
│   ├── 03_record_bag.sh
│   ├── 04_drive.sh              # auto/inner/all 用 site.routes（all = auto + inner + manual）；manual 用 teleop_arrow；无参数出菜单
│   ├── 05_save_map.sh           # 无参数存候选；--list / --promote [时间戳] / --rollback <时间戳>
│   ├── 06_monitor.sh            # 健康快照 / 节点话题服务 / 位姿与速度（python3 -m big_ros2_ros.odom_snapshot）
│   └── 07_cleanup.sh            # --kill 停进程；--kill --force 最后 SIGKILL
└── patrol/
    ├── 00_selftest.sh
    ├── 01_start.sh              # ros2 launch big_ros2_bringup patrol.launch.py（前台 exec，T1）
    ├── 02_run_patrol.sh         # preflight patrol → big_patrol_client；支持 --output-dir=、--skip-precheck
    ├── 03_monitor.sh            # big_patrol_monitor
    ├── 04_record_bag.sh
    └── 05_cleanup.sh            # 参数同 07_cleanup.sh
```

每个入口脚本的参数处理顺序固定（契约测试覆盖）：

1. 先扫描 `-h|--help`：命中立即打印用法并退出 0，不 source `_common.sh`、不调用 `site_cli`，不依赖 ROS/Python/PyYAML；
2. 从参数中取出 `--site=<id|路径>`（没有则保留环境变量 `BIG_ROS2_SITE`），`export BIG_ROS2_SITE=<该值>`；
3. 声明本脚本需要的 site 级别：`big_common_need=mapping`（`mapping/` 下的脚本）、`big_common_need=patrol`（`patrol/` 下的脚本）、`big_common_need=none`（两个 cleanup）；不声明按 `patrol` 处理；
4. `source _common.sh`：按 4.2 的两阶段引导执行（bootstrap `site_cli` → source `runtime_env` → `site_cli validate --need "$big_common_need"`）；`big_common_need=none` 时这三步全部跳过；
5. 其余参数（如 `--headless`、`--no-rviz`、`--output-dir=`、`--skip-precheck`、`--` 后透传 launch 参数）由入口脚本在 site 初始化之后解析。

`_common.sh` 规则：

- 只定义函数；直接执行 `bash _common.sh` 时不解析 site、无输出并退出 0（旧契约测试保留）；
- 工作空间根推导：按 4.2 阶段 A 第 1 步，从自身被 source 的路径区分源码树布局与安装布局，只认这两种；然后 `export BIG_ROS2_WS_ROOT=<ws>`；
- site 选择：`--site=<id|路径>`（已由入口脚本 export 成 `BIG_ROS2_SITE`）> `BIG_ROS2_SITE`；解析统一调用 `big_ros2_core.site_cli`（shell 不自己用 awk 解析 YAML、不重复实现 `resolve_site`）：`site_cli bootstrap --site ... --workspace-root <ws> --format shell` 解析出 `BIG_ROS2_SITE`/`BIG_ROS2_SITE_DIR`/`BIG_ROS2_RUNTIME_ENV`/`BIG_ROS2_RUNTIME_PATTERN` 并 `export`；site 无法解析时打印可用 site id 列表并退出 1；
- `big_common_need=none`（只用于两个 cleanup）：**不解析 site、不加载运行环境、不做校验**，只提供进程函数。要清理残留进程的时候配置可能正是坏的，不能让 cleanup 先被 site 校验挡住；残留进程的匹配模式本身是通用的，不依赖 site（旧 `07_cleanup.sh` 就是不加载任何环境直接查进程）。cleanup 不带 `--site` 也能跑；
- 运行环境：`BIG_ROS2_RUNTIME_ENV` 非空（bootstrap 已解析为绝对路径）时 `source` 它（source 前后保存/恢复 `set -u` 状态，setup 文件会引用未定义变量；`runtime.env` 同时被 bash 与 zsh 手动终端 source，自身路径推导必须兼容 zsh，规则见 §2、§12；内部负责 ROS setup、框架 `<BIG_ROS2_WS_ROOT>/install/setup.*`、扩展工作空间 `<ext_ws>/install/setup.*`（`<ext_ws>` 取 `BIG_ROS2_EXT_WS`，未设时由 env 自身路径推导：安装布局向上 5 级、源码树布局向上 3 级）、`ROS_DOMAIN_ID`/`RMW_IMPLEMENTATION`/`GZ_PARTITION` 等）；为空则要求调用方已 source ROS 与两个工作空间；之后执行 `site_cli validate --site "$BIG_ROS2_SITE" --workspace-root "$BIG_ROS2_WS_ROOT" --need "$big_common_need"`，失败直接报错退出；
- 取字段：后续一律用 `site_cli get --site "$BIG_ROS2_SITE" --workspace-root "$BIG_ROS2_WS_ROOT" <key>`（键见 4.2）。录包脚本的话题名、`02_pre_drive_check.sh --verbose` 健康快照的 `require_clock`、bag 文件名里的 `site_name`、自检用的适配 launch 都从这里取；
- 输出根：`BIG_ROS2_OUTPUT_ROOT` 默认 `<workspace_root>`（按 4.2 规则推导）；结果目录 `patrol_results/<run_id>/`、录包目录 `bags/` 在其下；
- 进程检查与清理：默认要求无残留进程才能启动；模式锚定安装路径/模块调用形式，不用裸子串——框架自己的可执行文件按安装路径 `lib/<pkg>/<exe>` 匹配（`big_patrol_client`/`big_patrol_monitor`/`big_patrol_config_summary`、`big_ros2_ros` 的 `preflight`、`teleop_arrow`）；`big_ros2_mapping` 工具（`route_driver`/`map_check`/`map_promote`）按 `python[0-9.]* -m big_ros2_mapping.<tool>` 匹配；适配器后台 Python 模块按通用模式 `python[0-9.]* -m [A-Za-z0-9_]*adapter\.[A-Za-z0-9_]+` 匹配（覆盖如 `gait_anim` 这类 `<pkg>_adapter.<module>` 子进程，框架代码不写具体机器人名）；第三方组件锚定子命令或路径（`ros2 launch ` 带尾随空格、`ros2 bag record`、`gz sim -`、`lib/ros_gz_(sim|bridge)/`、`lib/slam_toolbox/`、`lib/rviz2/rviz2` 或 `rviz2 -d`、`lib/robot_state_publisher/`、Nav2 各 `pkg/exe` 路径段、含 `map_saver_cli`）。裸名字（`teleop_arrow`、`gz sim`、不带空格的 `ros2 launch` 等）会把源码树上工作的编辑器、git、rg、pytest 当成残留进程，不能用（`test_script_contract.py` 断言正负样本，含 `rg "gz sim"`/`grep "ros2 launch"` 等误伤用例）。`big_common_matching_processes` 排除脚本自身与祖先进程 PID；停止顺序是对匹配到的**单 PID** 发 SIGINT → 等 8 s → SIGTERM → 等 5 s →（`--force`）SIGKILL（不对负 PGID 发信号，以免误杀共享进程组的交互 shell）；正常情况下子进程随 `ros2 launch` 收到 SIGINT 级联退出，若 launch 提前死掉留下 `*adapter.*` 孤儿模块进程，模式本身也能直接匹配到它；
- `runtime_pattern` 非空时 `require_sim` 用它判断仿真是否在跑（当前 go2 site 配 `'gz sim -'`，匹配服务端 `gz sim -r -s ...` 与 GUI `gz sim -g ...`），并且同样经 `big_common_matching_processes` 排除自身和祖先 PID；为空（实机或已由 preflight 保证）则跳过进程检查；`02_run_patrol.sh` 用 `BIG_PATROL_CLIENT_PATTERN` 判断是否已有巡检客户端在跑；`--headless`/`--no-rviz` 转成 launch 参数 `headless:=`/`use_rviz:=`，`--` 后透传 launch 参数；长驻脚本用 `exec` 让 Ctrl-C 直达；`04_drive.sh manual` 用 `ros2 run big_ros2_tools teleop_arrow --site "$BIG_ROS2_SITE"`（话题/类型从 profile 读取，速度/超时/频率从 `site.teleop` 读取，见 4.5、9.4）；
- `01_start.sh` 的默认值：不带参数时开 Gazebo 界面、开 RViz（`headless:=false`、`use_rviz:=true`），`--headless` 关 Gazebo 界面，`--no-rviz` 关 RViz；launch 文件自己的默认值（7.1）与此无关；
- `02_run_patrol.sh --output-dir=DIR` 把 DIR 原样作为节点 ROS 参数 `-p output_dir:=DIR` 传入（相对路径按 workspace_root 解析；省略时节点用默认 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results`，结果写 `<output_dir>/<run_id>/`，见第 8 节）；
- bash 3.2 兼容：变量后紧跟中文或全角标点必须写 `${var}`——bash 3.2 在 UTF-8 locale 下会把多字节字符的首字节并入变量名，`set -u` 下直接以 `unbound variable` 退出（`_common.sh` 的两条报错提示犯过）；不使用 4.x 语法；`test_script_contract.py` 有静态断言和 UTF-8 locale 下的行为断言；
- 不出现任何具体机器人、地图、site 名称。

**`00_selftest.sh` 的固定流程**（`mapping/` 与 `patrol/` 两份流程相同，只有内部 `big_common_need`（`mapping`/`patrol`）和第 3/4 步检查的 launch 文件不同；脚本内 `big_step` 实际打印 `1/4`–`4/4` 四个编号标题，下面前两步是脚本内不打印编号的前导动作）：

1. `--help`：不依赖 ROS、Python、PyYAML；
2. 引导：阶段 A → source `runtime_env` → `site_cli validate --need <mapping|patrol>`；
3. 残留进程检查（脚本标题 `1/4 残留进程检查`）：有残留就退出 1，提示先跑 cleanup（Gazebo 运行时不能构建）；
4. 构建与测试（脚本标题 `2/4 构建与测试`；带 `--no-build` 时整个 `if` 分支跳过、不打印 `2/4` 标题，只打印 `[OK]   按 --no-build 跳过构建与测试`）：
   - `<ws>/src` 存在（源码树在）：先在 `<ws>` 执行 `colcon build --symlink-install`，随后在 `<ext_ws>/src` 存在时在扩展工作空间同样执行（先框架、后扩展）；构建后必须用保存/恢复 `set -u` 的 helper 重新 source 两处 `install/setup.bash`（顺序框架 → 扩展；ROS setup 文件会引用未定义变量，直接 source 会被 `set -u` 打断），再在两处各执行 `colcon test && colcon test-result --verbose`；
   - `<ws>/src` 不存在（只凭 `install/` 运行，即完成标准 5 的验证场景）：打印“install-only：未找到源码树，跳过构建与测试”，不算失败；
5. launch 参数与安装产物（脚本标题 `3/4 launch 参数与安装产物`）：`ros2 launch big_ros2_bringup <mapping|patrol>.launch.py --show-args`；`ros2 launch <adapter_launch_package> <adapter_launch_file> --show-args`（两个名字用 `site_cli get` 取）；`<share>/big_ros2_bringup/scripts/` 下的入口脚本齐全且可执行；
6. 场地测试（脚本标题 `4/4 场地测试`）：`<site_dir>/tests/` 存在时执行 `python3 -m pytest <site_dir>/tests -q -p no:cacheprovider`（`site_dir` 用 `site_cli get site_dir` 取）；不存在时打印 `[OK]   该 site 没有自带测试`（不视为失败）。

全部通过后打印“自测通过”。前提：框架工作空间至少成功构建过一次——阶段 A 要从 `install/` 或 `build/` 里导入 `big_ros2_core`；扩展工作空间也要至少构建过一次（site 的 `runtime_env`/profile 通过 `pkg://` 指向适配包）。全新 clone 先按 §2 手动执行两处 `colcon build --symlink-install`。

---

## 8. 巡检引擎（`big_ros2_patrol`）

```text
src/big_ros2_patrol/big_ros2_patrol/
├── engine.py       # PatrolEngine：不 import rclpy；条件评估从 big_ros2_payload 引入
├── reporting.py    # RunReporter、事件/报告格式
├── node.py         # PatrolClient(Node) + entrypoint big_patrol_client
├── monitor.py      # big_patrol_monitor
└── config_summary.py  # big_patrol_config_summary
```

（`image_io.py` 只在 `big_ros2_payload` 一份，patrol 通过 payload 使用，不重复拷贝。）

`PatrolEngine` 构造注入：`task, profile, site, nav, sampler, capture, measurements, battery, charging, reporter, event_sink, clock, interrupted`（另有可选参数 `interrupt_reason`，缺省返回 `'收到停止请求'`；`sampler` 同时用于条件采样和 `lookup_pose()`；中间四个 provider 就是 `build_payload` 返回的 `PayloadBundle` 成员，`node.py` 拆开传入）。`node.py` 只负责用 `ResolvedSite`（先 `require_task()` 与 `require_map_file()`）装配这些对象与管理线程（执行器线程拥有 executor 并查 TF/收消息，后台线程顺序执行引擎；共享状态用锁/快照；`sampler.lookup_pose()` 在后台线程阻塞等待，由执行器线程的定时器完成 TF 查询，后台线程不直接访问 tf2 buffer，见第 5 节）。

状态机（行为与现有实现等价，`actions` 与 provider 为新增扩展）：

```text
run():
  等 /navigate_to_pose server ready（超时 server_wait_timeout_s）→ 超时 failed
  for index, wp in enumerate(waypoints, 1):
    emit point_started
    arrived = nav.go_to(wp, frame_id, max_retries, nav_timeout, server_wait, emit, interrupted)
    若 interrupted → mark_interrupted()
    若 arrived → inspect(wp)，否则 skip(wp, reason)
    若 interrupted → mark_interrupted()                       # inspect 期间被中断（包括 [check_conditions] / []）
    if low_battery 且 wp.name == after_waypoint:      # 该点被跳过时同样触发（现有行为）
       reading = battery.sample(wp)
       if reading is None:
          emit battery_unsupported（battery_topic 未收到有效读数）→ 继续下一个点
       elif reading < low_battery.threshold_percent:
          低电量处理（见下）→ 返回 None 继续，否则返回 interrupted / recharge_failed
       # reading >= threshold: 不触发，继续
  返回 return_and_charge()

inspect(wp):
  actions = wp.actions（默认 [check_conditions, capture]，按集合语义；[] 只记录到达）
  if not actions:
     pose_lookup = sampler.lookup_pose(frame_id, profile.frames.base)
     pose_lookup.pose 为 None → skip(wp, f'读取机器人位姿失败：{pose_lookup.error}')，不重试
     写 visited 点结果（status=succeeded，photo=null，measurements=null，
       exposure_gain=1.0，effective_lux=null，condition_adjustments=[]）
     → emit point_visited → return
  gain = 1.0; adjustments = []
  for attempt in 1..max_retries+1:
    若 interrupted: return
    若 actions 含 check_conditions 或 capture:
      等停稳（settle_timeout_s）；仅当 actions 含 capture 或 conditions 含 image_fresh 时
      等到最近一帧年龄 <= image_timeout_s（等不到则等到超时，不单独计数；超过 image_timeout_s 的旧帧不得用于拍照，
      随后的条件判定/拍照失败按一次 attempt 处理）
    若 actions 含 check_conditions:
      sample = capture.sample_conditions(wp, gain, sampler, measurements.lookup(wp))
      result = evaluate_conditions(sample, policy.capture)   # 只评估 policy.capture.conditions
      若不满足:
        emit condition_failed（effective_lux=round(result.effective_lux,1) 或 null）；若 attempt > max_retries → break
        若 result.next_gain 非空 → emit condition_adjusted；gain=result.next_gain;
                                  adjustments.append(result.reason)
        continue
      若 actions 不含 capture:
        pose_lookup = sampler.lookup_pose(frame_id, profile.frames.base)
        pose_lookup.pose 为 None → reason = f'读取机器人位姿失败：{pose_lookup.error}'；
          emit pose_failed(reason=reason)；还有次数 continue，否则 break
        记录 succeeded 点结果：photo=null，measurements=null，
        effective_lux=(round(result.effective_lux,1) 若不为 None 否则 null)，exposure_gain=gain，
        condition_adjustments=adjustments，actual_pose=pose_lookup.pose，timestamp
        → emit conditions_passed（effective_lux，exposure_gain）→ return
    若 actions 含 capture:
      measurement_fields = measurements.report_fields(wp, run_id)
      capture_result = capture.capture(wp, gain, sampler, measurement_fields, run_dir)
      成功 → 写点结果：status=succeeded，photo=capture_result.photo，
             measurements=measurement_fields，actual_pose=capture_result.actual_pose，
             timestamp=capture_result.timestamp，exposure_gain=gain，
             effective_lux=(round(result.effective_lux,1) 若 actions 含 check_conditions 且非 None，否则 null)，
             condition_adjustments=adjustments（actions 不含 check_conditions 时为 []）
             → emit photo_saved → return
      失败 → emit capture_failed(reason=capture_result.error)；还有次数 continue，否则 break
  未成功 → skip(wp, reason)

  # 引擎里没有“capture provider 为 none 就跳过该点”的分支：capture=none 与含 capture 的点位
  # 是加载期错误（4.5），到不了运行期

点结果（succeeded）统一字段：
  name / device / status / target_pose{x,y,yaw} /
  actual_pose{frame_id,x,y,orientation{x,y,z,w}} / timestamp /
  photo（相对 run_dir 或 null）/ measurements（dict 或 null）/
  exposure_gain / effective_lux（number 或 null）/ condition_adjustments（list）
  [] 与 [check_conditions] 的点 photo=null、measurements=null；所有 succeeded 点都有 actual_pose 与 timestamp
  actual_pose 的来源：capture 动作由 CaptureProvider 通过 sampler.lookup_pose() 取；[] 与 [check_conditions] 由引擎取
  pose_failed 的 reason 必须写入最终 skip(wp, reason)，不能留成未定义或旧值

低电量（reading 为 scripted 配置值或 battery_topic 采样值）：
  simulated = battery.simulated                        # 取自电池 provider；引擎不认识 provider id
  emit battery_low（battery_percent=reading，threshold_percent=...，simulated=simulated）
  recharge['simulated'] = simulated            # 供 summary/format_recharge_line 输出“模拟/实测”
  写 progress.json（reason/phase=recharging/triggered_after/battery_percent=reading/
    threshold_percent/total/completed/remaining/next_waypoint/charging_point）
  emit progress_saved（file='progress.json'，completed/total/remaining/next_waypoint）
  recharge.status = returning；emit recharge_started
  → 导航回充电点（失败 recharge.status=not_reached，emit recharge_failed → recharge_failed）
  → emit recharge_succeeded（point=充电点名）                       # 与现有实现/集成测试一致
  → recharge.status=charging；recharge['charging']={}；
    charging.charge(charging_point, policy.charging.duration_s, recharge['charging'], reading,
      emit, interrupted, reason='low_battery')：
      charged → recharge.status=charged；更新 progress.json（phase=resumed，battery_percent=100.0）
                → emit resume_started → 继续下一个点
      manual → recharge.status=manual（reason='manual charging required'）；
               recharge['charging']={'status':'manual','battery_percent':None,'simulated':False}
               → 更新 progress.json（phase=recharge_manual，battery_percent 保持 reading，不写 100%）
               → emit recharge_failed（reason='manual charging required'）
               → 返回 recharge_failed（不继续剩余点位）
      interrupted → recharge.status=interrupted（provider 已把 recharge['charging'].status 写为 interrupted）
               → mark_interrupted() → 返回 interrupted；progress.json 不重写，phase 保持 recharging
  interrupted（导航/等待期间）→ mark_interrupted()；progress.json 不重写（已写过则 phase 保持 recharging）

mark_interrupted():
  emit run_interrupted（reason='收到停止请求' 或 'ROS 上下文已关闭'）
  若 charging.status == 'charging' → charging.status = 'interrupted'
  若 recharge.status in {'returning', 'charging'} → recharge.status = 'interrupted'
  返回 'interrupted'

return_and_charge():
  charging_point 为空 → charging.status=skipped → 按是否跳过返回 succeeded/completed_with_skips
  emit return_started → 导航失败 → charging.status=not_reached；emit return_failed → 返回 charge_failed
  导航成功 → emit return_succeeded：
    manual → charging.charge(charging_point, ...) 返回 manual；写 charging={'status':'manual','battery_percent':None,'simulated':False}；
             emit charging_manual_required；
             按是否跳过返回 succeeded/completed_with_skips
    timed  → charging.charge(charging_point, policy.charging.duration_s, charging, policy.charging.initial_percent,
               emit, interrupted, reason='')：
               charged → charging.status=charged，battery_percent=100.0；按是否跳过返回
               interrupted → charging.status=interrupted；mark_interrupted()；返回 interrupted
  导航期间 interrupted → mark_interrupted()
  最终状态：succeeded / completed_with_skips / charge_failed / recharge_failed / failed / interrupted
```

状态词表固定：

- 最终状态：`succeeded / completed_with_skips / charge_failed / recharge_failed / failed / interrupted`；
- `charging.status`：`not_started / charging / charged / manual / not_reached / interrupted / skipped`；
- `recharge.status`：`returning / charging / charged / manual / not_reached / interrupted`；
- `progress.json.phase`：`recharging / resumed / recharge_manual`（中断期间不重写进度文件，已写过的 `phase` 保持 `recharging`，与现有集成测试断言一致；`interrupted` 是内存中的 `recharge.status`，不写入 `phase`）。

事件清单（`records.jsonl`；每个 succeeded 点位恰好触发 `photo_saved` / `conditions_passed` / `point_visited` 之一）：

| 事件 | 触发 | monitor/格式要求 |
|---|---|---|
| `run_started` / `run_finished` / `run_failed` / `run_interrupted` | 生命周期 | `run_started` 清空计数；`run_finished` 记 status；`run_failed` 由未捕获的异常引起时带 `traceback` 字段（完整调用栈，写进 `records.jsonl`），客户端日志同时输出，`format_event` 仍只显示 `reason` |
| `point_started` | 开始处理点位 | 更新当前点与 index/total（`record.index` 从 1 起） |
| `navigation_started` / `navigation_succeeded` / `navigation_failed` | Nav2 客户端 | 仅显示 |
| `condition_failed` / `condition_adjusted` | 条件不满足 / 调整曝光 | 仅显示 |
| `pose_failed`（新） | `[check_conditions]` 条件通过后读位姿失败（可重试） | 仅显示；不再复用 `capture_failed` |
| `capture_failed` | 含 `capture` 动作的拍照/位姿失败 | 仅显示 |
| `photo_saved` | `[capture]` 或默认动作成功 | `succeeded += 1` |
| `conditions_passed`（新） | `[check_conditions]` 成功（字段 `effective_lux`、`exposure_gain`） | `succeeded += 1` |
| `point_visited`（新） | `[]` 点位成功（只到达） | `succeeded += 1` |
| `point_skipped` | 点位跳过 | `skipped += 1` |
| `battery_low` | 电量低于阈值（带 `simulated`） | 记录电量与 `simulated`；`format_event` 仅 `simulated=true` 时写“（模拟）”，否则写“（实测）” |
| `battery_unsupported`（新） | `battery_topic` 在触发点读不到有效读数（未收到、超时、NaN/越界） | 记录 `point` 与 reason，仅显示，不改计数 |
| `progress_saved` | 写 `progress.json` | 仅显示 |
| `recharge_started` / `recharge_succeeded` / `recharge_failed` | 低电量返航 | 仅显示 |
| `resume_started` | 低电量充电完成恢复巡检 | 仅显示 |
| `return_started` / `return_succeeded` / `return_failed` | 最终返航 | 仅显示 |
| `charging_started` / `charging_progress` / `charging_complete` | timed 充电（`simulated=true`） | 更新电量与 `simulated` |
| `charging_manual_required` | 最终返航 manual | 仅显示 |

`run_id` 保持现有生成规则 `datetime.now().strftime('%Y%m%d_%H%M%S_%f')`。结果目录契约统一为：

- 默认输出根 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results`，结果目录 `<output_dir>/<run_id>/`（默认即 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results/<run_id>/`）；录包目录在 `<BIG_ROS2_OUTPUT_ROOT>/bags/` 下；
- `big_patrol_client` 通过 ROS 参数 `output_dir` 接收父目录（`-p output_dir:=DIR`；默认 `$BIG_ROS2_OUTPUT_ROOT/patrol_results`，`BIG_ROS2_OUTPUT_ROOT` 未设时按 4.2 取 workspace_root）；`DIR` 的相对路径按 workspace_root 解析；`--output-dir=DIR` 是脚本 `02_run_patrol.sh` 的 CLI 参数，内部转成 `output_dir:=DIR`，不是节点自己的 CLI flag；
- 节点入口 `big_patrol_client` 支持 `--site=<id|路径>`（缺省 `BIG_ROS2_SITE`）；`big_patrol_monitor` 支持 `--site`（缺省 `BIG_ROS2_SITE`，读 profile 的 frames/topics 与事件话题）与 `--interval`；`big_patrol_config_summary` 支持 `--site`（缺省 `BIG_ROS2_SITE`），输出解析后的 task/measurements 摘要；
- 进程退出码（`big_patrol_client`，沿用旧实现）：0 = `succeeded` 或 `completed_with_skips`；130 = 被 Ctrl-C 中断（`interrupted`）；1 = 其它失败，包括 site/task 配置加载失败（这时还没有建任何结果目录）。

`summary.json` 在原有结构上增加 `site`、`task` 两个字符串字段（分别是 `site.name` 与 `task.name`）。报告与格式要求：`format_point_line` 兼容 `photo=null` 的 succeeded 点（`[]` 与 `[check_conditions]`，照片位置显示 `-`）；`format_recharge_line` 兼容 `recharge.status=manual`（输出“等待人工换电/充电，剩余点位未巡检”），并按 `recharge.simulated` 输出“模拟/实测”（`battery_topic` 的真实读数不得显示成“模拟”）；`format_event` 增加 `conditions_passed`/`point_visited`/`pose_failed`/`battery_unsupported` 分支，并对 `battery_low` 与充电事件按记录的 `simulated` 输出“（模拟）/（实测）”；`format_charging_line` 按 `charging.simulated` 决定是否写“模拟”；`patrol_monitor.MonitorState.update` 按上表在 `photo_saved`/`conditions_passed`/`point_visited` 增加 succeeded、在 `point_skipped` 增加 skipped，电量显示仅在最新电量/充电事件 `simulated=true` 时带“（模拟）”。对应测试同步更新（原旧事件集合断言按上表扩充，`format_event`/monitor 单测覆盖新事件）。

产物：

```text
patrol_results/<run_id>/
├── images/<waypoint_id>.png
├── records.jsonl
├── summary.json
└── progress.json        # 仅触发低电量时写
```

---

## 9. 搬迁现有成果

> 只有本节列旧仓库的实际文件名用于定位源文件；搬迁后的框架目录与包名不含这些具体名称。
> 先复制到新仓库，旧仓库 `ros2-demo` 在 M2 验收前保持可运行，且之后也不删除旧仓库。旧仓库地址：`~/Desktop/ros2-demo`。

### 9.1 core

| 旧文件 | 新位置 | 修改 |
|---|---|---|
| `ros2_demo_robot_profile/robot_profile.py` | `big_ros2_core/robot_profile.py` | 包名；`charging_mode: simulated/manual` 改 `runtime.providers.charging: timed/manual`；加 `runtime.adapter`、`cmd_vel_type`、`capabilities`（配套 `require(capability)`，在 launch/preflight/node 实际调用）、`sensors.clock_min_rate_hz`（旧 `check_rules.py` 常量 5.0）、`sensors.battery_timeout_s`（默认 5.0，预检与 provider 共用）；旧 `null` 语义（`scan_expected_points`/`joints_expected_count`）改 0=不限，实机配置同步改；`camera_encoding: ''` 保留“不检查”；移除路径默认值；按 4.4 的必填/默认约定实现（`lidar.range_min >= 0` 且 `range_max > range_min`、`motion` 三项 > 0、`capabilities` 为 bool）；校验 `nav2.distro`、`TwistStamped` 仅 jazzy、`topics.joints` 可为空 |
| `ros2_demo_robot_profile/site_config.py` | `big_ros2_core/site_config.py` | 重写为 `resolve_site` + `ResolvedSite`；删默认 site 与源码相对路径；site 相对路径改为相对 site 目录；新增 `runtime_env`、`runtime_pattern`、`teleop`（可省，校验速度/超时/频率并对照 profile 上限；省略默认值按 4.5 截到 profile 上限）、`adapter_args`（key/value 类型校验）、`map_yaml.parent == <site>/map` 校验（不要求文件存在）；`task_config` 可省，`ResolvedSite.task` 可为 `None`，由 `require_task()` / `require_map_file()` 按需提出要求（4.2；注意第二级在 `task_config` 存在时自动校验）；加载期校验 charging_point 与 dock `(x,y,yaw)` 一致、adapter 可解析且 `spec.mode == profile.mode`、sim 要求 `supports_world`、`slam_params` 的 frame/话题/分辨率与 profile 一致、`task.frame_id` 等于 `profile.frames.map`；跨文件组合校验集中在此（`capture=none` + `capture` 动作、`battery=none` + `low_battery` 在加载期拒绝，仅 `check_conditions + image_fresh` 要求 `camera_topic`） |
| `ros2_demo_go2_patrol/patrol_config.py` | `big_ros2_core/task_config.py` | 拆数据类；waypoint 改 `pose: {x,y,yaw}`、去掉 `simulated_light_lux`；`charging_point` 与 waypoint 同形，改成 `{name, pose: {x,y,yaw}}`（解析后同为 `Waypoint`，但充电点 `actions` 固定为 `()`、不与 waypoint 重名）；去 `RobotConfig` 与 `charging.mode`；`capture.illumination_min_lux/max_lux` 改名 `illumination_min/max`；加 `actions`、`capture.conditions`（非空、默认三项；默认项与 provider 不兼容时加载报错，不自动裁剪）；删 `output_dir`、`robot_profile`；补 `name`/`frame_id` 必填非空、`waypoints` 非空、`retry.max_retries` 非负整数、百分比 0–100、超时 > 0/稳定阈值 >= 0、`actions: null` 拒绝、`low_battery` 需要 `charging_point` 的校验与 provider 交叉校验 |
| `ros2_demo_patrol/patrol_logic.py`、`pose_utils.py` | `yaw_to_quaternion` 等纯数学函数 → `big_ros2_core/pose_utils.py`；`waypoint_to_pose_stamped`（依赖 `geometry_msgs`）→ `big_ros2_ros/pose_utils.py` | 不整体迁 `patrol_logic.py`：其中 `PatrolStateMachine` 在生产 `patrol_client.py` 中未被使用，旧 `test_patrol_logic.py` 中仍有效的状态机断言改写为 `big_ros2_patrol` 的 engine 集成测试后移除；core 保持不依赖 `geometry_msgs`/`rclpy` |
| `ros2_demo_go2_mapping/dock_pose.py` | `big_ros2_core/dock_pose.py` | 删 import 期默认路径，`path` 必传；`test_dock_pose.py` 的通用解析/校验断言迁到 `big_ros2_core/test/test_dock_pose.py`，场地坐标几何断言随 site 测试走（见 9.4、9.5） |
| `ros2_demo_robot_profile/test/test_profiles.py` | `big_ros2_core/test/test_robot_profile.py` | 改字段/import/charging 映射；补 `clock_min_rate_hz`、distro、TwistStamped、joints 空串、topics 必填校验、`require(capability)` 行为断言 |
| `ros2_demo_go2_patrol/test/test_patrol_config.py` | `big_ros2_core/test/test_task_config.py` | 删模拟光照与 charging.mode 断言，改为条件/provider 组合校验（含 capture=none + capture 合法、默认 conditions 冲突报错）、actions 校验、conditions 非空/默认值、low_battery 校验、measurements 字段冲突校验 |

新建 `paths.py`、`sampler.py`（`Sampler`/`PoseLookup` 纯协议）、`providers.py`、`adapters.py`、`site_cli.py`（`bootstrap`/`get`/`validate` 三个子命令）、measurements 读取（并入 `task_config.py`）。

### 9.2 ROS 与 provider

| 旧文件 | 新位置 | 修改 |
|---|---|---|
| `ros2_demo_go2_mapping/check_rules.py` | `big_ros2_ros/preflight_rules.py` | 包名，保留 profile 分支；默认值分支可删；时钟规则改用 `profile.sensors.clock_min_rate_hz`；地图检查保留 resolution 比对；`scan_expected_points`/`joints_expected_count` 判定从 `expected is None` 改为 `expected == 0`（否则 0 会被当成“要求 0 个点”全判失败） |
| `ros2_demo_go2_mapping/pre_drive_check.py` + `ros2_demo_go2_patrol/patrol_preflight.py` | `big_ros2_ros/preflight.py` | 合并，统一 CLI `--site/--check-set/--timeout`；保留轮询到通过/超时；巡检 TF 改 map→base、AMCL 改 lifecycle active、相机仅 camera_topic 时检查并检查图像新鲜（用 `task.policy.capture.image_timeout_s`）、新增 cmd_vel 类型检查、battery_topic 检查仅在 task 配置了 `low_battery` 时启用（NaN/越界/样本年龄超过 `profile.sensors.battery_timeout_s` 都算未提供有效电量，属有意行为变化，同步改测试断言）；`--check-set` 启动前按 4.4 `require(capability)` |
| `ros2_demo_go2_patrol/navigation.py` | `big_ros2_ros/nav2_client.py` | 改 import |
| 新文件 | `big_ros2_ros/topic_sampler.py` | 实现第 5 节 `Sampler` 协议：图像/里程计速度/电池快照（订阅仅在话题非空时创建、电池样本按 `battery_timeout_s` 过期）以及 `lookup_pose()` 线程桥接（后台线程阻塞请求，执行器线程定时器查 TF，失败返回 `PoseLookup(pose=None, error=...)`） |
| `ros2_demo_go2_patrol/{conditions.py,image_io.py}` | `big_ros2_payload/{conditions.py,image_io.py}` | 条件/图像/PNG 编解码，保持纯标准库；`conditions.py` 改 import core 的 `CapturePolicy` 并支持 `conditions` 子集与 `illumination_lux` 可空（float 或 None）；`simulated_measurements` 的区间移入 site `measurements.yaml` 的 `ranges`，种子固定 `f'{run_id}:{waypoint_id}'`；光照从 `illumination_lux` 用 `.get()` 读取（缺省 None）；补 `CaptureResult` 等 dataclass |
| `ros2_demo_go2_patrol/patrol_client.py` 中充电/电池部分 | `big_ros2_payload/charging.py`、`battery.py` | timed/manual/scripted/topic 四种 provider；`charge(charging_point, duration_s, target, initial_percent, emit, interrupted, reason=...)` 由引擎传 `task.policy.charging.duration_s` 与 target dict：最终返航传 `charging.initial_percent`，中途低电量传实际读数并带 `reason='low_battery'`；timed 等待可中断；manual 不写 target、不发事件，返回 `manual` 后由引擎写 `{'status':'manual','battery_percent':None,'simulated':False}`；battery_topic 对未收到/过期/NaN/越界返回 None——它的 ROS 订阅在 `big_ros2_ros/topic_sampler.py`（`Sampler.battery_percent()`），payload 只读快照 |
| 对应旧测试 `test_preflight.py`、`test_pre_drive_check_node.py`、`test_check_rules.py`、`test_conditions.py`、`test_image_io.py` | `big_ros2_ros/test/`、`big_ros2_payload/test/` | 改 import/命令；`test_conditions` 增加 conditions 子集、effective/gain 公式、illumination 可空、`measurement_fields.get` 无键不报错；`test_image_io` 随 `image_io` 放 payload；payload 的测量测试自带 fixture YAML，不依赖某个真实 site 数据；`big_ros2_ros/test` 新增 `test_topic_sampler.py`（电池订阅只在话题非空时创建、有效读数换算、NaN/越界/超过 `battery_timeout_s` 过期返回 None、`lookup_pose()` 后台线程调用与超时错误） |

### 9.3 扩展适配包（在扩展工作空间新建）

| 旧文件 | 新位置 | 修改 |
|---|---|---|
| `ros2_demo_description/robots/go2/` 与网格、`config/robots.yaml`、`test/test_model_descriptions.py` | `<adapter_pkg>/description/` + `<adapter_pkg>/test/` | 包名引用改适配包；资产安装到 share |
| `ros2_demo_go2_mapping/urdf/go2_mapping.urdf.xacro` | `<adapter_pkg>/description/` | 路径引用（`$(find <adapter_pkg>)`） |
| `ros2_demo_go2_mapping/{gait,gait_anim,stand_pose}.py` 及 `test_gait.py`、`test_gait_anim.py`、`test_stand_pose.py`、`test_go2_model.py` | `<adapter_pkg>/<adapter_pkg>/` + `<adapter_pkg>/test/` | 改 import 与默认 xacro 路径 |
| `ros2_demo_go2_mapping/config/{go2_bridge.yaml,runtime.env}` | `<adapter_pkg>/config/` | 原样；runtime.env 由 site.runtime_env 引用；env 内负责 source ROS、框架工作空间（`BIG_ROS2_WS_ROOT`，未设默认 `$PWD`）与扩展工作空间（`BIG_ROS2_EXT_WS` 未设时按自身路径推导：安装布局向上 5 级、源码树布局向上 3 级）两个 install，并设 domain/RMW/partition、负责 `set -u` 保存恢复；自身路径推导必须同时兼容 bash 与 zsh（`BASH_SOURCE` / `${(%):-%N}`，见 §2） |
| `ros2_demo_go2_mapping/launch/sim.launch.py` | `<adapter_pkg>/launch/<bringup>.launch.py` | world 由参数传入；标准参数名与 4.3 一致（`x_pose`/`y_pose`/`yaw`/`z_pose` 默认 `'0.0'`；`use_sim_time` 的默认值由 `spec.mode` 决定，本适配器是 `true`）；`supports_headless=True`；`GZ_SIM_RESOURCE_PATH` 追加的是**适配包 share 目录的上一级**，即 `os.path.dirname(get_package_share_directory('<adapter_pkg>'))`——URDF 转 SDF 后网格路径变成 `model://<adapter_pkg>/description/...`，Gazebo 在该变量的每个目录下找 `<adapter_pkg>/` 这一层，指到 share 目录本身会多出一层（旧代码对 `ros2_demo_description` 用的就是这个规则）；默认出生位姿删除（标准参数默认 0） |
| `ros2_demo_robot_profile/config/go2_sim.yaml` | `<adapter_pkg>/config/<profile>.yaml` | 按 4.4 重写：填 adapter id、providers（capture=camera_topic, measurements=synthetic, battery=scripted, charging=timed）、cmd_vel_type、capabilities、`clock_min_rate_hz: 5.0`、`battery_timeout_s: 5.0`（可省，默认 5.0）；`scan_expected_points: 360`、`joints_expected_count: 12` 原值保留 |
| `ros2_demo_rosdog_bringup/config/robot.yaml`、`launch/robot.launch.py`、`config/runtime.env`、`test/test_bringup_contract.py` | 第二个扩展适配包同名通用位置 | 按 4.4 重写，`mode: real`，`providers`（capture=camera_topic, measurements=none, battery=none 或 battery_topic, charging=manual），`null`→`0`，`camera_encoding: ''`；adapter 用实机实现；吸收旧 `vendor_launch/urdf_file/robot_profile` 能力；`--show-args` 通过；runtime.env 同上改用 `BIG_ROS2_WS_ROOT`/`BIG_ROS2_EXT_WS` 变量名（未设时的默认/推导见 §2，路径推导兼容 zsh） |
| 新文件 | `<adapter_pkg>/<adapter_pkg>/adapter.py` + `setup.py` entry point | `describe()` 返回 `RobotAdapterSpec`，含 `supports_world`/`supports_headless`；适配包 `test/` 里新增 launch 契约测试：`--show-args` 列出 `standard_args` 与 `world`/`headless`，并断言 4.3 规定的默认值（旧 `ros2_demo_go2_mapping/test/test_package_contract.py` 中针对 `sim.launch.py` 的断言迁到这里、按新默认值更新） |

### 9.4 site 数据

在 `<site_dir>`（= `big-ros2-sites/<site_id>/`，独立 git 仓库，目录名即 site id；想让 `--site=<id>` 直接可用，就在框架仓库的 `sites/` 下放一个指向它的符号链接）下组装：

| 旧文件 | 新位置 | 修改 |
|---|---|---|
| `ros2_demo_go2_mapping/config/dock.yaml` | `<site_dir>/dock.yaml` | 原样（x/y/yaw） |
| `ros2_demo_go2_patrol/config/go2_factory_20x15.yaml` | 拆成 `<site_dir>/task.yaml` 与 `<site_dir>/measurements.yaml` | task：waypoint 与 `charging_point` 的扁平 x/y/yaw → `pose: {x,y,yaw}`（`charging_point` 变成 `{name, pose: {…}}`，其 actions 固定为空）；删 `simulated_light_lux`/`robot_profile`/`output_dir`/`charging.mode`，`illumination_min_lux/max_lux` 改 `illumination_min/max`，补 `actions` 默认值；measurements：每个 waypoint 的 `illumination_lux` 与 `ranges`（数值取自旧 `reporting.py` 的 `SIMULATED_MEASUREMENT_RANGES`，种子规则不变；不得使用保留名 `simulated`/`ranges` 作静态字段） |
| `ros2_demo_robot_profile/config/sites/go2_factory_20x15_sim.yaml` | `<site_dir>/site.yaml` | 按 4.5 重写：字段改名（`patrol_config`→`task_config`，`slam_params_file`→`slam_params`）；`robot_profile` 用 `pkg://<adapter_pkg>/config/go2_sim.yaml`；`map_yaml: map/map.yaml`；`world` 指本 site `world/`；删 `nav2_params_file`/`bringup_launch`（由模板+overrides、adapter launch 取代）；`runtime_env: pkg://<adapter_pkg>/config/runtime.env`、`runtime_pattern: 'gz sim -'`；`teleop:` 小节取旧 teleop.yaml 数值 |
| `ros2_demo_go2_mapping/config/{slam_params.yaml}` | `<site_dir>/slam_params.yaml` | 原样；其中的 `odom_frame`/`map_frame`/`base_frame`/`scan_topic`/`resolution` 必须与 profile 一致（4.5 加载期校验），换机器人时一起改 |
| `ros2_demo_go2_mapping/config/route_factory_20x15*.yaml` | `<site_dir>/routes/{auto,inner}.yaml` | 原样（格式见 7.3） |
| `ros2_demo_go2_mapping/config/teleop.yaml` | 并入 `<site_dir>/site.yaml` 的 `teleop:` 小节 | 数值照搬（`linear_speed: 0.25`、`angular_speed: 0.8`、`key_timeout: 0.6`、`publish_rate: 10.0`，不要拿 profile 的运动上限 0.5/1.9 代替）；`teleop_arrow` 话题/类型/`use_sim_time` 从 profile 读取，速度/超时/频率从 `site.teleop` 读取；`TwistStamped` 时 `header.frame_id=profile.frames.base`、`header.stamp` 用节点时钟 |
| `ros2_demo_go2_mapping/worlds/factory_20x15*.xacro` | `<site_dir>/world/` | 检查 xacro 对适配包 description 的引用（`model://`/package 路径）并同步 |
| `ros2_demo_go2_mapping/maps/factory_20x15.{yaml,pgm}` | `<site_dir>/map/map.{yaml,pgm}` | **YAML 内 `image:` 同步改为 `map.pgm`**，改后立即 `map_check <map.yaml> --site <site.yaml>` 验证 |
| `ros2_demo_go2_mapping/rviz/mapping.rviz`、`ros2_demo_go2_patrol/rviz/patrol.rviz` | `<site_dir>/rviz/` | 检查其中写死的固定话题/路径是否需要按 profile 参数化（至少去掉具体包路径） |
| `ros2_demo_rosdog_bringup/config/{site.yaml,dock.yaml,slam_params_rosdog.yaml,patrol_rosdog.yaml.template}` | 实机 `<site_dir>/`（`site.yaml`、`dock.yaml`、`slam_params.yaml`、`task.yaml`） | 按 4.5/4.6 重写。**冷启动顺序**：先只放 `site.yaml`、`dock.yaml`、`slam_params.yaml` 三个文件——`site.yaml` 里 `map_yaml: map/map.yaml` 指向还不存在的地图，`task_config` 整行省略；此时 `preflight --check-set mapping`、建图、遥控、`05_save_map.sh` 因 `task_config` 省略而跳过第二级加载，能直接跑；一旦补上 `task_config`，所有加载点都会自动校验 task 合法性。建图转正、测绘点位之后，再补 `task.yaml` 并在 `site.yaml` 写上 `task_config: task.yaml`。其它要求：无 `world`（mode=real）、routes/rviz 可省；`runtime_env: pkg://<real_adapter_pkg>/config/runtime.env`、`runtime_pattern: ''`；profile measurements=none 且 capture=camera_topic，task 必须显式写 `capture.conditions: [motion_stable, image_fresh]`（去掉 `illumination_range`），否则 4.6 校验（默认 conditions 与 provider 冲突）报错；若 capture=none，条件里还要去掉 `image_fresh`（如 `[motion_stable]`），或让点位不含 `check_conditions`；profile `battery: none` 时 task 不写 `low_battery`；`teleop:` 按实机手动遥控需求填写 |
| `ros2_demo_navigation/config/nav2_params.yaml` | `big_ros2_navigation/config/nav2_params_jazzy.yaml`（通用模板） | 保留旧改写键在模板中的位置，并补齐 §7.2 公共按路径改写的键：`behavior_server.local_frame`、`collision_monitor.cmd_vel_out_topic`、各扫描源 `scan.topic`、`global_frame`/`odom_frame_id`/`global_frame_id`；Jazzy 模板另需 `docking_server.base_frame`/`fixed_frame` 和五个 `enable_stamped_cmd_vel: false`（`controller_server`/`velocity_smoother`/`behavior_server`/`collision_monitor`/`docking_server`）；`velocity_smoother.max_velocity`/`min_velocity` 模板里已有，保持 3 个元素；`initial_pose.x/y/yaw` 保持带点号的字面键；清掉模板里 TB3 相关的注释；具体机器人值由 profile 改写；其余场地相关值放 site `nav2_overrides.yaml`；Humble 模板 M4 单独生成，**不含** `docking_server` 节与五个 `enable_stamped_cmd_vel` 键，改写表按 distro 不生成/不校验它们 |
| `ros2_demo_go2_mapping/test/test_world_20x15.py`、`test_world_dock.py`、`test_dock_pose.py`、`ros2_demo_go2_patrol/test/test_factory_points.py` 中的场地几何断言 | `<site_dir>/tests/`（如 `test_world.py`、`test_points.py`） | 这些断言描述的是“这个厂房”的布局（设备/货架对称、路线离障碍 ≥ 0.45 m、充电桩在 dock 正前方 0.48 m、点位绕行顺序、dock 坐标范围等），随 site 数据进 site 仓库；读取路径改为相对本测试文件的 site 目录，不再用包内路径；`00_selftest.sh` 第 4/4 步（场地测试）会跑它们；`test_dock_pose.py` 的通用解析/校验断言仍留框架 `big_ros2_core/test/test_dock_pose.py` |

### 9.5 能力层与入口

| 旧文件 | 新位置 | 修改 |
|---|---|---|
| `ros2_demo_go2_mapping/launch/slam.launch.py` | `big_ros2_mapping/launch/slam.launch.py` | 包名 |
| `ros2_demo_go2_mapping/map_promote.py`、`tools/map_check.py`、`tools/drive_factory_loop.py` 及 `test_map_check.py` | `big_ros2_mapping/{map_promote,map_check,route_driver}.py` + `test/` | 去掉默认地图名/默认 route；参数必传；三个工具都用 `python3 -m` 运行；`route_driver` 支持 `--site --route`、按 profile 选 Twist/TwistStamped（stamped 补 `header.frame_id`/`stamp`）、`use_sim_time` 按 profile；速度上限校验；`map_check <map.yaml> --site <site.yaml>` 检查 task 全部点位（waypoint 与充电点同形，一套解析；充电点 actions 固定为空；位置参数可以是任意候选/正式路径），site 没有 task 时打印“未配置点位，跳过点位检查”；两者都不要求 task/正式地图（配了 `task_config` 时第二级照常校验），新建 site 也能用；`05_save_map.sh` 存候选前等待 `/map` 更新至少一个周期（沿用 8 s 等待） |
| `ros2_demo_go2_patrol/launch/navigation.launch.py` + `param_rewrites` | `big_ros2_navigation/launch/navigation.launch.py` + `params.py` | launch 声明 `site=<resolved site.yaml>`（必填）与可选 `use_sim_time`（缺省按 `profile.mode` 推导），内部加载 `ResolvedSite` 并 `require_map_file()`（地图/overrides/dock 初始位姿都从 site 读）；把 `slam:=False`、`use_localization:=True` 传给 `nav2_bringup`；加 `overrides` 深合并与类型校验（先排除 bool 再判 int）；按 7.2 写原生类型临时 YAML（不再用 `RewrittenYaml(convert_types=False)`）；改写表按 `profile.nav2.distro` 分公共/jazzy/humble（jazzy 专属五个 `enable_stamped_cmd_vel` + `docking_server` frame；humble 不生成/不校验；`initial_pose.x` 等按原始字面键精确匹配）；导航包是 `ament_python`（`data_files` 安装 `config/`、`launch/`）；旧 `test_package_contract.py` 的类型保持与 launch 参数断言迁到 `big_ros2_navigation/test/test_params.py` 并同步更新 |
| `ros2_demo_go2_patrol/patrol_client.py` | `big_ros2_patrol/{node,engine}.py` | engine 不 import rclpy；node 只装配（启动时 `require_task()` 与 `require_map_file()`；把 `Sampler` 与 `PayloadBundle` 拆成四个 provider 注入引擎）；线程分工保留：`Sampler.lookup_pose()` 后台线程阻塞请求、执行器线程定时器查 TF、失败返回 `PoseLookup(pose=None, error=...)`；按第 8 节实现 actions、provider、状态词表、统一 succeeded 点结果 schema、manual 低电量、`recharge.simulated` 与 pose 失败处理；节点入口 `--site` + ROS 参数 `output_dir`（默认 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results`，结果 `<output_dir>/<run_id>/`）；退出码 0 / 130 / 1 |
| `ros2_demo_go2_patrol/{reporting,patrol_monitor,config_summary}.py` 及 `test_reporting.py`、`test_monitor.py`、`test_config_summary.py`、`test_patrol_client_entrypoint.py` | `big_ros2_patrol/{reporting,monitor,config_summary}.py` + `test/` | 改读取方式；summary 增 `site`/`task` 字符串（取 `site.name`/`task.name`）；删默认配置路径；`config_summary` 从 task+measurements 读取并支持 `--site`；`format_point_line` 兼容 `photo=null`（`[]` 与 `[check_conditions]` 显示 `-`），`format_recharge_line` 兼容 `recharge.status=manual` 并按 `recharge.simulated` 输出模拟/实测（不得把真实电量写成“模拟”）；`format_event`/`format_charging_line` 按 `simulated` 输出模拟/实测并覆盖新事件；monitor 按第 8 节事件表计数，`--site` 读 profile frames/topics；`SIMULATED_MEASUREMENT_RANGES`/`simulated_measurements` 迁出 reporting，单测自带 measurements fixture |
| `ros2_demo_go2_patrol/launch/patrol.launch.py`、`ros2_demo_go2_mapping/launch/mapping.launch.py` | `big_ros2_bringup/launch/{patrol,mapping}.launch.py` | 按第 7 节；用 `resolve_adapter`；启动前 `profile.require(...)`；adapter 参数用列表对合并（标准参数优先）；RViz 由 `OnProcessExit(on_exit=<函数>)` 读 preflight 退出码门控；`headless` 仅支持时传入；navigation launch 传 `site` 与 `use_sim_time`（patrol 自身解析后的值，保证与 adapter 时钟一致）；`patrol.launch.py` 要求 task 与正式地图，`mapping.launch.py` 不要求 |
| `ros2_demo_go2_mapping/scripts/*`、`ros2_demo_go2_patrol/scripts/*` | `big_ros2_bringup/scripts/{mapping,patrol}/` | 按 7.4；site 必选；去具体名称；路径改 site 内；入口脚本按固定顺序处理参数（`--help` → `--site` → 声明 `big_common_need` → source `_common.sh`）；`_common.sh` 只定义函数（直接执行无输出退出 0）并加 runtime_env/进程精确匹配完整列表、4.2 的两阶段 pre-env site_cli bootstrap（site-packages + build 目录 + src 目录三个候选）、按自身路径区分源码树/安装布局推导 `<ws>`、`site_cli get/validate --need`、nounset 保存恢复；`runtime.env` 路径推导兼容 zsh；cleanup 声明 `big_common_need=none`，不依赖 site 与运行环境；`00_selftest.sh` 按 7.4 的固定步骤重写（先框架后扩展构建；重新 source `install/setup.bash` 用保存/恢复 `set -u` 的 helper；源码树不在时打印 install-only 并跳过构建与测试）；保留 `--headless/--no-rviz`、`04_drive.sh auto/inner/all/manual`（all = auto + inner + manual）、`05_save_map.sh --list/--promote/--rollback`（存候选前等 `/map` 更新至少一个周期，存候选后调用带 `--site` 的 `map_check`；`--promote <时间戳>` 传 `--candidate`）、`02_run_patrol.sh --output-dir=/--skip-precheck`（`--output-dir` 转 `output_dir:=` ROS 参数）；`04_drive.sh manual` 调 `big_ros2_tools teleop_arrow --site`；录包脚本的话题名、健康快照的 `require_clock`、bag 文件名的 `site_name` 都用 `site_cli get` 取 |
| `ros2_demo_go2_mapping/test/test_scripts_with_fake_sim.py`、`ros2_demo_go2_patrol/test/test_scripts.py`、`ros2_demo_go2_patrol/test/test_package_contract.py` | `big_ros2_bringup/test/`（脚本与包契约） | 改路径/命令；保留“--help 不依赖 ROS、入口脚本可执行、`_common.sh` 直接运行无输出且退出 0、cleanup 模式、包契约”等断言，并按新参数集更新；site 切换/未知 site 测试按 4.2 两阶段引导规则调整（不再 source awk，改为注入 big_ros2_core 路径 + 假 site/adapter）；覆盖 `--symlink-install` 与普通安装两种 `site_cli bootstrap` 路径；新增断言：cleanup 能匹配新的 `big_ros2_ros`/`preflight`/`big_patrol_*` 名字且不带 site 也能查杀、selftest 重新 source setup 时在 `set -u` 下不退出、selftest 在源码树不在时打印 install-only、`<ws>` 推导在源码树与安装两种布局下都正确、runtime.env 在 bash 与 zsh 两种 shell、源码/安装两种布局下推导正确、预设 `BIG_ROS2_WS_ROOT` 与推导值不同时打印警告、bringup 传给适配 launch 的 `x_pose`/`y_pose`/`yaw` 等于 dock 且与 `adapter_args` 同名时标准参数生效 |
| `tools/{scan_health.py,health_snapshot.sh}`、`ros2_demo_mapping/ros2_demo_mapping/{teleop_arrow,arrow_keys}.py`、`ros2_demo_mapping/test/test_arrow_keys.py` | `big_ros2_tools/` + `test/` | 话题/路径参数化；teleop 支持 `--site`（或 `BIG_ROS2_SITE`），从 profile 读 topic/type 与 `use_sim_time`、从 `site.teleop` 读速度/超时/频率、支持 TwistStamped（header frame/stamp） |
| `ros2_demo_patrol/test/test_patrol_logic.py`、`ros2_demo_go2_mapping/test/{test_dock_pose,test_world_20x15,test_world_dock}.py`、`ros2_demo_go2_patrol/test/test_factory_points.py` | 按内容归位：纯数学 `yaw_to_quaternion`→`big_ros2_core/test/test_pose_utils.py`，状态机有效断言→`big_ros2_patrol/test/test_engine.py`，dock 通用解析/校验→`big_ros2_core/test/test_dock_pose.py`；场地/世界/路线/dock/点位的几何断言→ **site 仓库**的 `<site_dir>/tests/`（`test_world.py`、`test_points.py`），通过 `BIG_ROS2_SITE` 或相对本测试文件的路径读 site 目录；框架 `big_ros2_bringup/test/test_site_contract.py` 只做通用检查（见第 11 节） | `test_world_20x15.py`/`test_world_dock.py` 读取的均改为 site 目录下的 `world/`、`routes/`、`dock.yaml`（不再用包内路径与 `load_dock_pose()` 默认值）；`test_factory_points.py` 的 dock 一致性断言保持 x/y/yaw 全等；`test_dock_pose.py` 里的坐标范围断言（如 9.0 < x < 10.0）进 site 测试，通用解析断言进 core；对加载期校验本身的单测放 `big_ros2_core/test/test_site_config.py`；具体点位名称只出现在 site 仓库的测试里，不进入框架测试代码 |
| `docs/mapping/mapping.md`、`docs/patrol/patrol.md` 及脚本/preflight 里的文档链接 | `docs/troubleshooting.md` 等新文档 | 旧测试/脚本里断言的旧 docs 路径同步改掉 |

### 9.6 旧仓库其他包的明确去留

以下包不迁入框架仓库，M2 前保持 `ros2-demo` 可运行，之后不删除旧仓库：

- `pkg_demo`、`ros2_demo_tutorial`：教学示例，不迁移；
- `ros2_demo_bringup`（tb3/gz_split/legged launch）：早期示例，不迁移；
- `ros2_demo_navigation` 中除 `nav2_params.yaml` 外的地图/旧 slam 参数（60×30、tb3 等）：不迁移；
- `ros2_demo_mapping`（60×30 路线/地图/世界）、`ros2_demo_patrol`（旧 `patrol_logic`/点位配置）：仅迁 `pose_utils.py` 的 `waypoint_to_pose_stamped`（到 `big_ros2_ros`）、`patrol_logic.py` 的纯函数 `yaw_to_quaternion`（到 `big_ros2_core`）以及有效测试断言；`PatrolStateMachine` 旧类不迁（生产代码未使用），其余不迁移。

---

## 10. 实施顺序与验收

### M0 骨架（半天）

执行第 3 节建包；每包最小 `setup.py`、空模块、空测试（`big_ros2_navigation` 的 `setup.py` 里先写好 `data_files` 的 `config/`、`launch/` 两条映射，并放一份最小的 `config/nav2_params_jazzy.yaml` 占位——M2a 再用旧模板补全）。建包后立即断言每个 `package.xml` 的 `<name>` 等于目录名且 `<pkg>/<pkg>/__init__.py` 存在（`ros2 pkg create` 必须传纯包名，见第 3 节）。

```bash
cd ~/Desktop/big-ros2 && colcon build --symlink-install && source install/setup.zsh
ros2 pkg list | grep big_ros2_    # 9 个包
colcon test && colcon test-result --verbose    # 此时应全绿
```

### M1 core（1 天）

完成第 4 节与 9.1；测试：字段校验（含 `clock_min_rate_hz`、`battery_timeout_s`、`nav2.distro`、`TwistStamped` 仅 jazzy、`topics.joints` 空串、必填/默认约定、`lidar.range_min >= 0` 与 `range_max > range_min`、`motion` > 0、`capabilities` bool）、`pkg://`/相对/绝对解析（含无 `ament_index_python` 的前缀回退、**可导入但 `get_package_share_directory` 抛 `PackageNotFoundError` 时的前缀回退**、默认 `<ws>/../big-ros2-extensions/install` 候选）、`map_yaml` 直接位于 `map/` 且加载时不要求文件存在、缺 site 报错、`workspace_root` 四级推导、adapters entry point 发现（测试里注入假 entry point）、`resolve_adapter` 只加载匹配的 entry point（另一个假适配包损坏时本 site 仍能加载；匹配的那个损坏时抛 `AdapterLoadError`；找不到时抛 `AdapterNotFoundError` 并列出合法 id）、`list_adapters` 对坏条目打印错误且不进结果、`load_site_and_profile` 解析 adapter 且 `spec.mode` 必须一致、`require(capability)` 为 false 报错、**分级加载**（没有 `task_config` 的 site 能通过第一级加载；`require_task()` / `require_map_file()` 在数据缺失时抛 `SiteConfigError`；配了 task 时第二级校验照常执行）、`site_cli validate --need mapping|patrol`、`slam_params` 的 frame/话题/分辨率与 profile 不一致时加载失败、`task.frame_id` 与 `profile.frames.map` 不一致时加载失败、real 模式下 `battery: scripted` / `charging: timed` / `measurements: synthetic` 被拒绝、sim 模式下 adapter 不支持 `world` 时加载失败、provider 注册表与组合校验（含 `scripted` 需要 `low_battery`、`low_battery` 需要 `charging_point`、`check_conditions+image_fresh` 需要 camera_topic、`capture=none` + `capture` 动作被拒绝、`battery=none` + `low_battery` 被拒绝、默认 conditions 与 provider 冲突报错、`illumination_range` 需要 measurements）、task 校验（`name`/`frame_id` 必填非空、`waypoints` 非空、`actions: null` 拒绝、conditions 非空/默认三项、超时 > 0/稳定阈值 >= 0、`retry.max_retries` 非负整数、百分比 0–100、`charging_point` 重名拒绝、充电点 `actions` 固定为空）、`charging_point` 与 waypoint 的 `pose` 写法、`adapter_args` key/value 校验、`teleop` 校验与默认值（含默认速度按 profile 上限截断）、measurements 加载与输出字段过滤/保留字段 `simulated`/`ranges` 冲突/`illumination_lux` 有限数校验、dock 与 charging_point 的 x/y/yaw 一致性（加载期）、dock 通用解析/校验（`test_dock_pose.py`）、`site_cli bootstrap/get/validate`（bootstrap 在扩展包未安装/未 source ROS/已 source ROS 但未 source 扩展时仍能解析 `pkg://` runtime_env；`get` 的新增键 `site_name`/`mode`/`adapter_*`/`profile.*` 点分键在无 task 的 site 上也能取值、布尔输出小写、空路径输出空行且退出 0；`get` 输出 shell 转义安全；`validate` 失败退出非 0）。

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh && source install/setup.zsh
colcon test --packages-select big_ros2_core && colcon test-result --verbose
```

### M2 全链路闭环（拆成三段，每段结束都有可运行的验收点）

完成第 5–9 节；在扩展工作空间建好现有仿真机器人的适配包（含迁入的适配器测试），在 `big-ros2-sites/<site_id>/` 组装现有站点数据（含 runtime.env 引用）。

- **M2a ROS 层与 provider**（第 5、6 节，7.2 的 `params.py`）：`TopicSampler`（含电池与 `lookup_pose()` 线程桥接、样本按 `battery_timeout_s` 过期）、体检合并（电池有效性与 provider 同判定）、`nav2_client`、payload 四类 provider（`CaptureProvider` 用 `lookup_pose()` 取 actual_pose）、Nav2 模板补键与按 distro 分表的参数改写（jazzy/humble 分开、字面键匹配）。验收：这几个包的 `colcon test` 全过，含 `test_topic_sampler.py` 与 `test_params.py`；
- **M2b 建图与启动**（7.1–7.3，9.3 的仿真适配包，9.4 的 site 组装）：两个 bringup launch、`slam.launch.py`、建图工具。验收：下面的第 3、5 两项；
- **M2c 脚本与巡检闭环**（7.4、第 8 节，9.3 的实机适配包，9.5 的测试迁移）：`_common.sh` 与全部脚本、巡检引擎与报告、第二个适配包。验收：下面的第 1、2、4、6、7 各项。

验收：

1. 两处 `colcon build --symlink-install && colcon test` 全部通过（含扩展包与 §11 列出的全部迁入测试；site 合同测试在有 site 数据时全部执行，不能只看 skip 通过）；
2. **新终端未 source 任何 setup**，只设 `BIG_ROS2_SITE=<site.yaml 绝对路径>`（或 `--site=<site_id>`，后者需 `sites/<id>` 符号链接或 `BIG_ROS2_SITES_DIR`）执行 `bash <ws>/install/big_ros2_bringup/share/big_ros2_bringup/scripts/mapping/00_selftest.sh --site=<site_id>`（及源码树路径版本）通过——验证阶段 A bootstrap 在 `--symlink-install` 下能导入 `big_ros2_core`、解析 `pkg://` runtime_env、source `runtime_env` 后完成阶段 B 校验；
3. 无界面建图冒烟：`01_start.sh --site=<site_id> --headless --no-rviz` 出现体检通过 → `04_drive.sh auto --site=<site_id>` → `05_save_map.sh --site=<site_id>` 存候选并通过 `map_check <candidate.yaml> --site <site.yaml>` → `--promote` 后 `--list` 为完整一对 → `--rollback` 可恢复；
4. 无界面巡检：`01_start.sh --site=<site_id> --headless --no-rviz` 体检通过 → `02_run_patrol.sh --site=<site_id>`：输出约定点位总数、成功数；现有站点 fixture 中低电量触发点（lux=80，min=100，gain 1.0→1.5）的 `condition_adjustments` 记录非空；records.jsonl 中低电量返航成功后有 `recharge_succeeded`；`recharge.status == charged`、`charging.status == charged`、`summary.status == succeeded`、结果目录位于 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results/<run_id>/`、`images/` 张数等于成功且含 `capture` 的点位数（即不含 `[]` 与 `[check_conditions]` 点）；
5. `grep -rn -E '<已注册的 adapter_id>|<site_id>|<地图名>' src/ --exclude-dir=test` 无命中（测试夹具与文档除外）；
6. 拷贝 site 到任意目录并只设 `BIG_ROS2_SITE` 运行配置加载与 `preflight`，通过（`preflight` 需要先 source 两处 `install/setup.*`；也可同时用 `BIG_ROS2_WS_ROOT`）；手动终端按 §2 方式 `export BIG_ROS2_WS_ROOT=<ws>` 后 source 安装后的 `share/<adapter_pkg>/config/runtime.env`（也验证源码树布局与 zsh/bash 两种 shell source 可用）；然后按 §2 完成标准 5 的命令构建两处**不依赖源码树的安装**，在只 source 这两处的终端里重跑 share 路径脚本（`00_selftest.sh --help`、`02_pre_drive_check.sh --help`，以及不带 `--help` 的 `BIG_ROS2_SITE=<绝对路径>/site.yaml BIG_ROS2_SITES_DIR=<源码仓库>/sites 00_selftest.sh`——此时期望它打印“install-only：未找到源码树，跳过构建与测试”并最终“自测通过”；普通安装的 `<ws>` 在 `/tmp/big-ros2-plain/big-ros2`，没有 `sites/` 目录，不能只靠 `--site=<site_id>`）与节点，通过。不必移走源码树；
7. **新 site 冷启动**：在临时目录建一个只有 `site.yaml`、`dock.yaml`、`slam_params.yaml`、`world/` 的 site（复用同一世界与适配包；`task_config` 省略），`01_start.sh --site=<新 site> --headless --no-rviz` 体检通过 → `05_save_map.sh --site=<新 site>` 存候选并打印“未配置点位，跳过点位检查” → `--promote` 成功、`map/map.yaml` 出现；随后 `02_run_patrol.sh --site=<新 site>` 被 `require_task()` 明确拒绝（提示先测绘点位），不是一段 traceback。新 site 上 `mapping/00_selftest.sh --site=<新 site>` 同样打印“自测通过”：框架契约测试对未转正地图、未配 task 的 site 只检查已有数据（第 11 节）。

### M3 换任务与假机器人（1 天）

- 同一 site 下新增一份不同点序/子集、含 `actions: []` 与 `actions: [check_conditions]` 的 task 并在 site 中切换，引擎零改动跑通；
- fake 导航/负载注入跑引擎集成测试：成功、跳过、低电量（含触发点被跳过仍触发、`recharge_succeeded` 顺序、进度中断保持 `phase=recharging`、`recharge.simulated` 字段与 `format_recharge_line` 模拟/实测文案）、中断、`[check_conditions]` 成功/失败（位姿失败 `pose_failed`，reason 写入最终 skip）、`[capture]`、`capture=none` 下的 `[check_conditions]`（条件不含 `image_fresh`；含 `capture` 的点位在加载期就被拒绝，进不了引擎）、`[]` 点位结果 schema 与 `point_visited`、`lookup_pose()` 返回 `PoseLookup(pose=None, error=...)` 时的重试/跳过与 final skip reason、电池 `scripted/battery_topic/none` 各路径（`battery_topic` 的 NaN、超过 `battery_timeout_s`、未收到返回 None 并记 `battery_unsupported`；`battery=none` 的 task 不配置 `low_battery`）、`charging=manual` 低电量 `recharge.status=manual`/`recharge.charging.status=manual` 且 `recharge_failed`；
- 新增一个临时 site（可复用同一地图与世界）验证 site 切换零代码：1 个点配 `battery: none` profile（task 不写 `low_battery`），或 2 个点（首点设为 `low_battery.after_waypoint`）配 `scripted` profile——单点 `scripted` + `low_battery` 不满足触发点不能是最后一点的校验，不要这样建。

验收：只改 YAML 后 `00_selftest.sh` 与 fake 集成测试全部通过；框架 `src/` 无改动。

### M4 实机与安全（按硬件进度排期）

- 在 Ubuntu 22.04 + Humble 环境生成 `big_ros2_navigation/config/nav2_params_humble.yaml`（Humble 的 nav2_bringup 没有 `route_server`/`docking_server`，模板不含 `docking_server` 节与五个 `enable_stamped_cmd_vel` 键；改写表按 distro 不生成/不校验它们；profile 校验已禁止 `humble + TwistStamped`）；
- 实机适配包实现 `mode: real` 的 launch 与 profile（`providers.measurements: none`——首版 provider 集合封闭，实机传感器 provider 通过后续单独的 `big_ros2.providers` entry point 扩展，不在本阶段；`battery: battery_topic|none`；`charging: manual`）；实机 site 的 task 显式写 `capture.conditions: [motion_stable, image_fresh]`（见 9.4）；
- 实机 site 先按 9.4 的冷启动顺序只建 `site.yaml`、`dock.yaml`、`slam_params.yaml` 三个文件（没有 task，也没有地图）：先只起适配包，跑 `preflight --check-set mapping` 核对话题/frame/频率/类型（QoS 由 profile/适配包契约保证）；再建图、`--promote`、手动导航并测绘点位；最后补 `task.yaml`，再跑 2–3 点 task；
- 如实机配置 `battery_topic` 且 task 配置 `low_battery`，验证采样值与阈值比较、`battery_unsupported` 记录（NaN/未收到/超时）、返航/`recharge_failed` 行为；
- `big_ros2_safety`：实现 `/cmd_vel_nav_safe → /cmd_vel` mux 与 `/safety/status`；接入所需的 profile 字段（如 `topics.cmd_vel_chain`）在 M4 开工时同步补进 schema、校验、测试（当前 §4.4 schema 不含该字段）。硬急停仍是独立硬件回路。

### M5 收口

`docs/migration.md` 逐项打勾；旧仓库 README 加迁移提示；不删除旧仓库；清理脚本/preflight 中指向旧 docs 路径的提示。

---

## 11. 测试清单

| 位置 | 文件 | 内容 |
|---|---|---|
| `big_ros2_core/test` | `test_robot_profile.py`、`test_site_config.py`、`test_task_config.py`、`test_paths.py`、`test_adapters.py`、`test_site_cli.py`、`test_pose_utils.py`、`test_dock_pose.py`、`test_measurements_config.py`、`test_primitives.py`、`test_timestamps.py` | schema（含 `clock_min_rate_hz`、`battery_timeout_s`、distro、TwistStamped、joints 空串、real 模式 provider 限制、必填/默认约定、`lidar`/`motion` 校验、`capabilities` bool）、`require(capability)`、路径（含 `pkg://` 前缀回退、ament_index 可导入但包缺失时的回退、默认 ext ws 候选）、workspace_root 推导、缺项报错、entry point 发现（`resolve_adapter` 只加载匹配项、`list_adapters` 报坏条目）与 mode 一致性、sim 需 `supports_world`、分级加载（无 task 可加载、`require_task()`/`require_map_file()`、`validate --need`、配 task 时自动第二级校验）、provider/动作/条件组合（捕获 none + `capture` 动作拒绝、battery none + `low_battery` 拒绝、默认 conditions 冲突报错、condition 默认值）、task 校验（name/frame_id 必填、waypoints 非空、actions:null 拒绝、超时/阈值范围、max_retries、charging_point 重名与固定空 actions）、low_battery/charging_point 校验、`charging_point` 与 waypoint 的 `pose` 写法、`task.frame_id`、`slam_params` 交叉校验、`adapter_args`/`teleop` 校验（含默认速度截断）、dock 通用解析/校验、dock 与 charging_point 加载期一致性、measurements 过滤与字段冲突/保留名/illumination_lux 有限数校验、`site_cli bootstrap/get/validate` 与 shell 转义（`get` 的新增键、布尔小写、空路径空行且退出 0）、纯数学姿态函数 |
| `big_ros2_ros/test` | `test_preflight_rules.py`、`test_preflight.py`（CLI、加载级别、订阅的建立规则）、`test_topic_sampler.py`、`test_pose_utils.py`、`test_nav2_client.py`、`test_cmd_vel.py`、`test_odom_snapshot.py`、`test_ros_monitor.py` | 规则与 check_set（含 map resolution、TF map→base 巡检、cmd_vel 类型、battery_topic 仅在 task 有 low_battery 时检查且 NaN/越界/超过 `battery_timeout_s` 不通过、`0=不限`、相机图像新鲜用 task 超时、轮询等待/超时、`require(capability)`、空话题名不建订阅）；`TopicSampler` 的电量快照（订阅只在话题非空时创建、有效读数换算、NaN/越界/超过 `battery_timeout_s` 返回 None）、里程计速度快照过期（断流超过 `odom_stale_after_s` 返回 None，有效期随 `odom_min_rate_hz` 放宽）与 `lookup_pose()`（后台线程请求、执行器线程查询、超时返回 `PoseLookup(pose=None, error=...)`）；`waypoint_to_pose_stamped` |
| `big_ros2_payload/test` | `test_capture.py`、`test_measurements.py`、`test_battery.py`、`test_charging.py`、`test_conditions.py`、`test_image_io.py`、`test_providers.py` | 各 provider（含 table/synthetic/none、capture none 的 `supports_capture` 与 `sample_conditions`、`sample_conditions` 用 `.get` 无光照键不报错、过期帧 `image_age > image_timeout_s` 不用于拍照、`lookup_pose()` 失败返回 `CaptureResult(ok=False)`、不支持的图像编码返回 `CaptureResult(ok=False)`、scripted/topic（用假 `Sampler`，不需要 ROS）、battery_topic 按 `battery_timeout_s` 过期、timed/manual 返回与 target 写入、`charge` 接收 `charging_point` 与 `duration_s`）、条件评估/子集/illumination 可空/曝光增益公式、PNG 编解码、不支持时的显式行为、自带 measurements fixture 不依赖真实 site |
| `big_ros2_patrol/test` | `test_reporting.py`、`test_engine.py`、`test_engine_report_sources.py`、`test_client_integration.py`、`test_monitor.py`、`test_config_summary.py`、`test_entrypoint.py`、`fake_robot.py` | 状态机、actions 全部组合、`[]`/`[check_conditions]` 结果 schema 与 photo=null 格式化、`capture=none` 下 `[check_conditions]` 的运行路径、`pose_failed` 重试与 final skip reason、`lookup_pose()` 返回 `PoseLookup(pose=None, error=...)` 的路径、里程计中途断流后 `[check_conditions]` 点位以“没有里程计”跳过（真实 `PatrolClient` 的集成测试）、低电量阈值/触发点跳过/中断、`recharge_succeeded` 顺序、`recharge.simulated` 与 `format_recharge_line` 模拟/实测文案、中断时 `progress.json.phase` 保持 `recharging`、`recharge.status=manual` 与 `recharge.charging.status=manual`、`conditions_passed`/`point_visited`/`battery_unsupported` 事件、引擎内部异常时 `run_failed` 记录 traceback 且客户端日志输出（引擎单测与真实 `PatrolClient` 集成测试各一）、monitor 计数与 simulated 文案、summary site/task 字符串、`output_dir` ROS 参数与 `<output_dir>/<run_id>/` 路径、退出码 0/130/1、`require_task()` 失败时不建结果目录并以 1 退出 |
| `big_ros2_mapping/test` | `test_map_promote.py`、`test_map_check.py`、`test_route_driver.py`、`test_slam_launch.py` | 候选/转正/回退、地图检查 waypoint 与充电点（同形 `pose`）、site 没有 task 时提示跳过点位检查、路线解析/速度上限/TwistStamped header、被 Ctrl-C 中断时先发停车指令（子进程里对真实 `main()` 发 SIGINT，含继承 `SIG_IGN` 的启动方式）、行驶中里程计断流即停车（注入时钟，含“恰好等于有效期不算断流”） |
| `big_ros2_navigation/test` | `test_params.py`、`test_navigation_launch.py` | 导航参数类型保持与 §7.2 公共/jazzy/humble 分表改写（jazzy 五个 `enable_stamped_cmd_vel` + docking/behavior frame + `velocity_smoother` 限速列表；humble 分支用最小模板 fixture 断言不生成 docking/stamped 键且不要求它们存在）；带点号字面键 `initial_pose.x/y/yaw` 精确匹配；overrides 深合并与类型校验（数值向量长度锁定、字符串列表可增减、新增键打印警告、bool 不当 int）；按路径键在模板中缺失时报错；launch 声明 `site`（必填）与可选 `use_sim_time` 参数 |
| `big_ros2_bringup/test` | `test_site_contract.py`、`test_launch_args.py`、`test_scripts.py`、`test_package_contract.py`、`test_mapping_launch.py`、`test_patrol_launch.py`、`test_script_contract.py`、`test_script_flows.py`、`test_selftest_script.py`、`test_source_contract.py` | `test_site_contract.py` 对找到的 site（`BIG_ROS2_SITE` 或 `sites/*`、`BIG_ROS2_SITES_DIR`）只做**通用**检查：资产存在、地图直接位于 `map/` 内、点位在空闲格、充电点与 dock x/y/yaw 一致、路线速度不超过 profile 上限；地图与点位相关的断言只在对应数据存在时执行——还没转正地图、还没配 task 的冷启动 site 同样通过（否则新 site 上 `00_selftest.sh` 第 2/4 步（构建与测试）的 `colcon test` 会红），已建图的 site 照常严格检查；场地专属的几何断言在 site 仓库的 `<site_dir>/tests/`，不在这里；无 site 时显式 skip 并注明“site 数据由 site 仓库提供”。launch `--show-args`、bringup 传给适配 launch 的参数（`x_pose`/`y_pose`/`yaw` 等于 dock；`adapter_args` 与标准参数同名时标准参数生效）、RViz 退出码门控（退出码 0 但没有 rviz 文件时只打印提示）、capability 门控、`mapping.launch.py` 在没有 task 与地图的 site 上能生成 launch 描述而 `patrol.launch.py` 明确拒绝（拒绝时是一行原因加退出码 1；`test_launch_args.py` 在冷启动 site 上用真实 `ros2 launch` 断言这一点）；脚本 `--help` 无 ROS/Python/PyYAML、两阶段 pre-env `site_cli bootstrap`（同时覆盖 `--symlink-install`、普通安装、三种 PYTHONPATH 候选、源码树与安装两种 `<ws>` 布局、扩展包尚未安装/未 source ROS/已 source ROS 但未 source 扩展时仍能解析 `pkg://` runtime_env）、未知 site 拒绝、runtime_env nounset 与 bash/zsh 自身路径推导、`_common.sh` 直接运行无输出退出 0、entry 脚本可执行而 `_common.sh` 不可执行、bash 3.2、cleanup 不带 site 也能查杀且匹配 `big_ros2_ros`/`preflight`/`big_patrol_*` 等新名字、`00_selftest.sh` 重新 source setup 时在 `set -u` 下不退出、`00_selftest.sh` 在源码树不在时打印 install-only、site 切换、入口脚本 `--help`→`--site`→`big_common_need`→`_common.sh` 的顺序；无 site/未装适配器时 `test_launch_args.py` 显式 skip 并注明依赖，M2 必须带 site 全跑；冷启动 site（没有正式地图或没有 task）上 `test_launch_args.py` 只检查 mapping launch 与适配 launch（导航层、巡检层本来就不该启动） |
| `big_ros2_tools/test` | `test_arrow_keys.py`、`test_teleop.py`、`test_scan_health.py` | 按键映射与参数读取（含 `--site`、`site.teleop`、`use_sim_time`、TwistStamped header） |
| 扩展包内 `test/`（扩展工作空间） | 仿真适配包：`test_adapter.py`、`test_profile.py`、`test_runtime_env.py`、`test_model_descriptions.py`、`test_gait.py`、`test_gait_anim.py`、`test_stand_pose.py`、`test_go2_model.py`、`test_launch_contract.py`；实机适配包（M4 待做）：`test_bringup_contract.py` | 模型/步态；适配 launch 的 `--show-args` 与 4.3 规定的默认值（`use_sim_time` 由 mode 决定）；实机 bringup `--show-args`；随扩展包 `colcon test` 运行（site 数据类测试不放扩展包） |
| site 仓库 `<site_dir>/tests/` | `test_world_20x15.py`、`test_world_dock.py`、`test_factory_points.py`、`test_site_contract.py`（按场地命名） | 该场地的布局/路线/dock/点位几何断言（原 `test_world_20x15`/`test_world_dock`/`test_dock_pose` 的坐标范围部分/`test_factory_points` 的场地部分），以及站点加载/冷启动契约（`test_site_contract.py`）；由 `00_selftest.sh` 第 4/4 步执行，不属于任何 `colcon test` |

框架 9 个包各有一个 `test_import.py`（包可导入；扩展包没有单独的 `test_import.py`）。`big_ros2_bringup/test` 在结构复核后新增四个文件：`test_script_contract.py`（脚本静态契约：每个脚本过系统 bash 3.2 的 `-n`；变量后紧跟中文必须写 `${var}`，且 UTF-8 locale 下报错路径不崩；长驻脚本用 `exec`；启动、巡检、走图、监控脚本的参数接线；两份 selftest 的固定步骤；残留进程模式既匹配真实进程的命令行，又不误伤编辑器、git、rg、pytest），`test_script_flows.py`（用假的 `site_cli` / `ros2` / `colcon` / `pgrep` 驱动真实脚本，断言它们实际交给 launch、节点、`ros2 bag`、`map_promote` 的参数），`test_selftest_script.py`（selftest 在安装布局与源码树布局下的流程，含 `set -u` 下重新 source 不退出），`test_source_contract.py`（`package.xml` 与真实 import 一致；生产模块没有未使用的导入；`build_command` 只有一份实现）。

规则：行为不变，测试只改包名/import/路径；对预检检查项、导航改写方式（含按 distro 分表）、报告字段、事件/进度语义（含 `recharge.simulated`）、配置校验补齐等**有意变更**的地方，在 `docs/migration.md` 逐项记录并同步改断言；不得放宽断言或 skip（`test_site_contract.py` 在没有 site 时以显式 `skip` 标记并注明 site 数据由 site 仓库提供）。

测试对扩展工作空间/site 的依赖策略（保证框架仓库干净 clone 上 `colcon test` 可预测）：只依赖 core/payload 纯逻辑的测试自带 fixture（不读真实 site，payload 的 measurements 测试自带 YAML fixture；`battery_topic` provider 用假 `Sampler`）；entry point 发现用 monkeypatch 注入假 entry point；`site_cli bootstrap`/脚本参数解析测试用临时假 site 目录 + 临时假扩展 `install/<pkg>/share/<pkg>/config/runtime.env`，不要求真实适配包已安装；需要真实 site 或已安装适配器的 `test_site_contract.py`、真实 `--show-args`/完整 `validate` 的 `test_launch_args.py` 在缺少 `BIG_ROS2_SITE` 或适配器时显式 `skip` 并注明原因（`validate`/`runtime_env` 相关测试需先 `source install/setup.*`）；M2 验收时带 site 与扩展包完整执行，不能只以 skip 通过。

---

## 12. 已知坑与固定做法

| 坑 | 做法 |
|---|---|
| RViz `earlier than all the data` | 先起 adapter/SLAM，RViz 由 `OnProcessExit(target_action=preflight, on_exit=<函数>)` 门控：回调签名 `(event, context)`，读 `event.returncode == 0` 后启动（本机 launch 版本实测：`on_exit` 传**函数**时收到的就是带 `returncode` 的 `ProcessExited` 事件；传动作列表才拿不到，所以不要写 `on_exit=[...]`，也不需要 `EventHandler` 子类）；不依赖 launch 列表顺序 |
| 脚本 pre-env 解析 site | 两阶段引导：阶段 A 先按自身路径推出 `<ws>` 并 `export BIG_ROS2_WS_ROOT=<ws>`，把存在的 `<ws>/install/big_ros2_core/lib/python3*/site-packages`、`<ws>/build/big_ros2_core`（判断有 `big_ros2_core/__init__.py`）、`<ws>/src/big_ros2_core`（同样判断）依次加入 `PYTHONPATH`，用 `${BIG_ROS2_PYTHON:-python3} -m big_ros2_core.site_cli bootstrap --site ... --workspace-root <ws> --format shell` 只定位 site 与 runtime_env；source runtime_env 后再 `site_cli validate --need` 做分级校验；bootstrap 不加载 profile、不扫描 adapter entry point；`--help` 在最前面返回；解释器缺 PyYAML 给出明确错误 |
| `--symlink-install` 下只加 install 的 site-packages | 实测 `--symlink-install` 时 `install/<pkg>/lib/python3*/site-packages` 只有一个指向 `build/<pkg>` 的 `.egg-link`，`build/<pkg>/<pkg>` 是指向源码树的符号链接，实际包在 `<ws>/build/<pkg>`；普通安装时 site-packages 是真实副本、`build/<pkg>/` 下没有包目录（所以用 `__init__.py` 的存在性作守卫）。引导必须同时考虑两种布局，契约测试分别覆盖 `--symlink-install` 与普通 `colcon build` |
| `pkg://` 在 bootstrap 时找不到扩展包 | 干净的终端里还没 source 扩展工作空间；`ament_index_python` 可导入但 `get_package_share_directory` 抛 `PackageNotFoundError`（已 source ROS 未 source 扩展）也必须回退扫描；候选前缀按 `BIG_ROS2_EXT_WS/install`（已设时）→ `<ws>/../big-ros2-extensions/install`（§2 默认布局）→ `COLCON_PREFIX_PATH` → `AMENT_PREFIX_PATH` 扫描，bootstrap 只解析单个文件路径，不调用 `resolve_adapter` |
| `<ws>` 推导算错而不是失败 | 纯算术上移不会失败，只会指到错误的目录：`_common.sh` 先判源码树布局（上两级目录名是 `src` 且有 `package.xml`），否则按安装布局上移 5 级并回查“推出的 `<ws>/install/big_ros2_bringup/share/big_ros2_bringup/scripts` 就是自身目录”；回查不过就报错。脚本一律用推导值，预设的 `BIG_ROS2_WS_ROOT` 不同只告警 |
| 新 site / 实机首次建图加载失败 | 加载分两级（4.2）：`task_config` 可省、`map_yaml` 不要求文件存在；`task_config` 省略时第二级跳过，配了 `task_config` 时第二级自动校验（即使 mapping 调用点也如此）；建图相关入口不要求 task/map，巡检相关入口显式 `require_task()` / `require_map_file()`；`site_cli validate --need mapping\|patrol`；M2 验收第 7 项专门验证冷启动 |
| `slam_params.yaml` 与 profile 的 frame 不一致 | `slam_params.yaml` 随 site 走，但里面的 `map_frame`/`odom_frame`/`base_frame`/`scan_topic`/`resolution` 必须等于 `profile.frames.*`/`profile.topics.scan`/`profile.sensors.map_resolution`，加载期校验；换机器人时这份文件要一起改 |
| 实机用了模拟 provider | profile 校验：`mode: real` 时 `battery: scripted`、`charging: timed`、`measurements: synthetic` 一律加载报错 |
| 静态可判定的坏组合留到运行期 | `capture=none` + 含 `capture` 的点位、`battery=none` + `low_battery` 在加载期拒绝，不在运行期 skip 或记 `battery_unsupported`；`battery_unsupported` 只留给 `battery_topic` 读不到有效读数的情况 |
| 仿真适配器单独启动时时钟错乱 | 适配 launch 的 `use_sim_time` 默认值由 `spec.mode` 决定（sim 为 true）；`x_pose`/`y_pose`/`yaw`/`z_pose` 默认 `'0.0'`；由适配包契约测试断言 |
| `battery_topic` 让 payload 依赖 ROS | 电池订阅放 `big_ros2_ros.topic_sampler`（`Sampler.battery_percent()`，话题为空不建订阅，样本超过 `profile.sensors.battery_timeout_s`（默认 5 s）视为 `None`）；preflight 电池检查使用同一套“有限、0–1、未过期”判定；payload 只读快照，保持只依赖 `big_ros2_core` |
| Gazebo 找不到机器人网格 | `GZ_SIM_RESOURCE_PATH` 追加 `dirname(get_package_share_directory('<adapter_pkg>'))`，即 share 目录的**上一级**，不是 share 目录本身 |
| 速度上限有两处 | 除了 controller_server 的 `vx_max`/`wz_max`，`velocity_smoother.max_velocity`/`min_velocity` 的 x、yaw 分量也按 `profile.motion` 改写（保留模板的 y 分量） |
| cleanup 被 site 校验挡住 | cleanup 脚本声明 `big_common_need=none`：不解析 site、不加载环境、不校验，只用进程函数；配置坏了也要能清进程；进程模式必须列全新可执行名；框架自己的可执行文件按安装路径 `lib/<pkg>/<exe>` 或 `python3 -m big_ros2_mapping.<tool>` 匹配——裸名字会把在源码树上工作的编辑器、git、rg、pytest 当成残留进程，`cleanup --kill` 会把它们停掉 |
| 脚本取不到 profile 字段 | 录包话题、`require_clock`、bag 文件名的 `site_name`、适配 launch 名一律用 `site_cli get` 的点分键（4.2），不在 shell 里解析 YAML |
| 一个适配包坏掉拖垮所有 site | `resolve_adapter` 只加载匹配 id 的 entry point；坏条目只在 `list_adapters` 里集中报错 |
| `/map` latched 话题收不到 | 订阅用 `TRANSIENT_LOCAL` + `RELIABLE`；命令行加 `--qos-reliability reliable --qos-durability transient_local` |
| map_saver 段错误 | 存图前先体检确认 `/map` 宽高与 data 一致；SLAM 未 active 不存图 |
| 候选地图改名 | 候选存最终名 `<name>.yaml/.pgm`，YAML 的 `image:` 与文件名一致；`map_yaml.parent` 必须就是 `<site>/map`，地图名取 `map_yaml.stem`（无默认名）；存候选前等 `/map` 更新至少一个周期（沿用 8 s 等待），存候选后 `map_check <candidate.yaml> --site <site.yaml>` 检查 task 点位（waypoint 与充电点同形、充电点 actions 为空；没有 task 时提示跳过；候选路径本身不受 `map_yaml.parent` 约束） |
| `Twist` / `TwistStamped` | 体检按 `profile.topics.cmd_vel_type` 用 `get_publishers_info_by_topic()` 核对实际发布类型；巡检阶段无发布者算失败（mapping 阶段允许无发布者）；`params.py` 按 distro 分公共/jazzy/humble 表：jazzy 专属把 `enable_stamped_cmd_vel` 写进 controller_server/velocity_smoother/collision_monitor/behavior_server/docking_server 五个节点（都走 `nav2_util::TwistPublisher`，漏掉 behavior_server/docking_server 会发 Twist 与 velocity_smoother 的 TwistStamped 不匹配），同时写 `docking_server.base_frame`/`fixed_frame`；humble 表不生成/不校验 `docking_server.*` 和这五个键（Humble 没有 docking_server 节点），profile 加载期拒绝 `humble + TwistStamped` |
| Nav2 参数类型 | 自研改写用 `yaml.safe_load/safe_dump` 写原生类型（等价 `RewrittenYaml(convert_types=True)` 的类型保持）；覆盖值类型必须与模板一致，float 键接受 int 并转 float（判断类型先排除 bool），数值向量列表（`max_velocity` 等）长度必须一致，字符串列表（插件名等）可增减，模板没有的键新增时在 stderr 打印警告；禁止 `convert_types=False` 写字符串；按路径改写的键在对应 distro 模板中缺失时报错；`initial_pose.x/y/yaw` 是带点号的字面键，精确匹配原始 key，不 split |
| `capture=none` 与校验冲突 | 只有 `check_conditions` 且 `conditions` 含 `image_fresh` 才要求 `camera_topic`；`capture=none` + 点位含 `capture` 在加载期拒绝；默认 `conditions` 三项与 `capture=none`/`measurements=none` 冲突时加载报错，不自动裁剪；`sample_conditions` 用 `.get('illumination_lux')` |
| 过期图像被用于拍照 | `Sampler` 提供 `image_age()`；`capture` provider 构造时保存 `image_timeout_s`，只接受 `image_age <= image_timeout_s` 的帧，超时后旧帧不得拍照（返回 `CaptureResult(ok=False)` 按 attempt 重试/跳过） |
| 输出目录与 run 目录 | 默认 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results/<run_id>/`；节点 ROS 参数 `output_dir`（默认 `$BIG_ROS2_OUTPUT_ROOT/patrol_results`）表示父目录，`02_run_patrol.sh --output-dir=DIR` 转成 `output_dir:=DIR`，相对路径按 workspace_root 解析 |
| 低电量事件与进度 | 返航成功先 `recharge_succeeded` 再 `charging_started`；中断期间不重写 `progress.json`，`phase` 保持 `recharging`（与旧集成测试一致）；manual 时引擎写 `recharge.status=manual` 且 `recharge.charging={'status':'manual','battery_percent':None,'simulated':False}`；`recharge.simulated = battery.simulated`（scripted provider 为 True，其余为 False），`format_recharge_line` 按它输出模拟/实测；`conditions_passed`/`point_visited`/`pose_failed`/`battery_unsupported` 与 monitor 计数按第 8 节事件表 |
| launch 追加 `--ros-args` | 自定义 argparse 节点先 `remove_ros_args` 再用 `sys.argv[1:]` |
| `adapter_args` 与标准参数同名 | `IncludeLaunchDescription` 的 `launch_arguments` 传 `[(key, value), ...]` 列表（不能传 dict），`adapter_args` 在前、标准参数在后；测试断言标准参数生效 |
| macOS bash 3.2 中文变量 | 写 `"${var}"`；禁用 4.x 语法。bash 3.2 在 UTF-8 locale 下会把紧跟变量名的多字节字符首字节并入变量名，`set -u` 下直接 `unbound variable`（`_common.sh` 的两条报错提示犯过）；`test_script_contract.py` 有静态断言和 UTF-8 locale 下的行为断言 |
| `package.xml` 与真实 import 不一致 | 生产代码用到的都要 `<depend>`，只有测试用到的放 `<test_depend>`，声明的都要有用处；`big_ros2_bringup/test/test_source_contract.py` 逐包扫描守住 |
| 录包用了已废弃的位置参数 | 两份录包脚本都用 `ros2 bag record -o … --topics …`（Jazzy 对位置参数打印 deprecation 警告）；`test_script_contract.py` 与 `test_script_flows.py` 守住 |
| 声明了的配置没人读 | `RobotAdapterSpec.standard_args` 曾只被校验、不被使用；bringup 现在按它决定传哪些标准参数，`test_mapping_launch.py` / `test_patrol_launch.py` 断言 |
| runtime.env 与工作空间 | site.runtime_env 指向适配包 env 文件；脚本先 export `BIG_ROS2_WS_ROOT` 再 source（保存/恢复 `set -u`）；env 未设 `BIG_ROS2_WS_ROOT` 时默认 `$PWD`，`BIG_ROS2_EXT_WS` 未设时按自身路径推导（安装布局 `<ext_ws>/install/<pkg>/share/<pkg>/config` 向上 5 级；源码树布局 `<ext_ws>/src/<pkg>/config` 向上 3 级）；路径推导必须兼容 bash（`BASH_SOURCE`）与 zsh（`${(%):-%N}`），不能假设 zsh 有 `BASH_SOURCE`；env 负责 source ROS、`<BIG_ROS2_WS_ROOT>/install/setup.*` 与扩展工作空间 install 并设 domain/RMW/partition；手动终端 source 安装后的 share 路径 |
| `--symlink-install` 与源码树 | 开发用 `--symlink-install`；验证“不依赖源码树”必须用不带它的 `colcon build`，并把 `--build-base`/`--install-base` 指到独立目录（§2 完成标准 5），不要移走源码树；`colcon` 的 `--log-base` 是全局选项，要写在 `build` 之前；同一工作空间切换构建模式前删 `build/ install/` |
| `ros2 pkg create` 把路径当包名 | 必须在 `src/` 目录下传纯包名（或 `--destination-directory src <name>`），不能传 `"src/<pkg>"`；否则 `<name>` 变成 `src/<pkg>`、目录多嵌一层。建包后断言 `package.xml` 的 `<name>` 等于目录名且 `<pkg>/<pkg>/__init__.py` 存在 |
| `ros2 pkg create` 自带 lint 测试 | 它会生成 copyright/flake8/pep257 三个测试和对应的 `<test_depend>`，本机 lint 包齐全，不删的话 `colcon test` 在 M0 就红；建包后删掉（与旧仓库的生产包一致） |
| 普通安装验收用 `--site=<id>` | 普通安装的 `<ws>` 在 `/tmp/big-ros2-plain/big-ros2`，没有仓库根目录的 `sites/`，`<ws>/sites/<id>` 不存在；普通安装终端必须用 `BIG_ROS2_SITE=<绝对路径>/site.yaml` 或显式 `BIG_ROS2_SITES_DIR=<源码仓库>/sites`，不能只传 `--site=<id>` |
| 里程计断流后拿旧数据判定停稳 / 盲开 | `TopicSampler` 的速度快照带到达时刻，超过 `odom_stale_after_s(profile.sensors.odom_min_rate_hz)`（至少 1 s，且不少于 3 个最小周期）没有新里程计就返回 `None`，`motion_stable` 按“没有里程计，无法确认机器人已停稳”判不通过；这条有效期规则定义在 `big_ros2_core.sampler`，`route_driver` 共用 |
| `route_driver` 里程计断流后盲开 | `odom_timeout` 只管启动等待。行驶中按节点时钟判断里程计到达时刻（仿真时它与定时器是同一个时钟，暂停仿真不会被误判成断流），超过有效期立即停车并以 1 退出；修复前会按冻结的位姿一直开到 `segment_timeout` |
| `Sampler.lookup_pose()` 线程冲突 | TF 缓冲区只能在执行器线程查：`TopicSampler.lookup_pose()` 由后台线程阻塞等待，内部把查 TF 请求投递到执行器线程定时器，返回 `PoseLookup(pose|None, error)`；禁止后台线程直接读 `tf2_ros.Buffer`；`CaptureProvider` 与引擎都通过它取 `actual_pose` |
| `00_selftest.sh` 重新 source setup 被 `set -u` 打断 | 构建后重新 source `install/setup.bash` 必须走保存/恢复 `set -u` 的 helper，不能直接 source；测试在 `set -euo pipefail` 下执行 |
| 省略 `site.teleop` 越过运动上限 | 默认 `0.25/0.8` 的线速度/角速度要按 `profile.motion.max_linear_speed_mps`/`max_angular_speed_rps` 截断，慢速 profile 不能让默认遥控速度超过上限 |
| `ros2 daemon` / RMW 不一致 | `node list` 异常先 `ros2 daemon stop` |
| rclpy 私有上下文 | 用 `SingleThreadedExecutor(context=ctx)`；不调用无参 `spin_once` |
| 直接 `ros2 launch` 遇到配置问题是一段 traceback | launch 加载描述文件时会把 `generate_launch_description()` 里的异常包成 `InvalidLaunchFileError`（还附带 “may have a syntax error”）加 traceback。`mapping.launch.py` / `patrol.launch.py` 在生成描述时做配置检查，`ConfigError` 只打印一行 `错误: <launch 文件名> 无法启动：<原因>` 再 `raise SystemExit(1)`；此时还没有任何进程被启动，直接退出不会留下进程。`navigation.launch.py` 在 `OpaqueFunction` 里加载，launch 自己会报一行 `[ERROR] [launch]: Caught exception in launch`（实测 overrides 类型不合法时 0.5 s 退出、没有残留进程），不要在那里照搬 `SystemExit`；另在单独实验里观察到 `OpaqueFunction` 抛异常时已启动的子进程可能不随 launch 退出，所以导航参数的生成要保持在适配器进程启动之前 |
| rclpy 默认信号处理让退出前发不出停车指令 | Jazzy 实测：默认处理收到 SIGINT 先关 context，`finally` 里 `publish` 抛 `RCLError`，`spin_once` 抛的是 `ExternalShutdownException`（`except KeyboardInterrupt` 进不去）。要在退出前发停车指令或落盘的节点（`route_driver`、preflight、`big_patrol_client`、`scan_health`）一律 `rclpy.init(..., signal_handler_options=SignalHandlerOptions.NO)`。关掉之后 SIGINT 交给 Python 的默认处理，而从忽略 SIGINT 的父进程启动时（非交互 shell 的后台任务、`nohup`）Python 不会自己装默认处理，所以 `route_driver` 显式 `signal.signal(SIGINT, signal.default_int_handler)`；`big_patrol_client`、`teleop_arrow` 本来就自己注册 SIGINT。测试里要给节点发信号的用子进程（信号处理是进程级的），“继承忽略 SIGINT”的场景在子进程里自己先 `SIG_IGN` 再调用入口 |
| 测试需要先 source | 脚本测试先 `source install/setup.zsh`；`destroy_node` 不释放 ActionServer，测试显式取消/等待 |
| 临时文件残留 | launch 参数临时 YAML 用 `OnShutdown` 删除（与现有 sim.launch 展开世界临时文件一致） |

---

## 13. 默认约定

- 框架包统一 `big_ros2_*`，构建类型统一 `ament_python`；具体机器人适配包只存在于扩展工作空间，通过 `big_ros2.robot_adapters` entry point 注册，资产必须安装到 share。
- site 数据连同场地专属测试放独立的 site 仓库（默认布局 `big-ros2-sites/<site_id>/`，不入框架仓库；框架的 `sites/<id>` 可以是指向它的符号链接）；部署时用 `BIG_ROS2_SITE` 指到任意绝对路径，不要求装进 ROS share。
- `workspace_root` 统一按 4.2 取值：launch、节点、`site_cli` 是“环境变量 > share 路径向上 4 级 > 当前目录”；脚本是例外，一律按自身路径推导后 `export`。默认输出根与默认 sites 目录都基于它。
- 脚本在 source `runtime_env` 之前经两阶段引导解析 site：阶段 A `site_cli bootstrap` 只定位 site/runtime_env（不加载 profile、不扫描适配器），阶段 B source `runtime_env` 后再 `site_cli validate --need` 做分级校验；cleanup 声明 `big_common_need=none`，不走这两步；扩展工作空间根由 `BIG_ROS2_EXT_WS`、默认 `<ws>/../big-ros2-extensions` 或 `runtime.env` 自身安装路径确定（路径推导兼容 bash/zsh）；重新 source 任何 setup 文件都要保存/恢复 `set -u`。
- 加载分两级：第一级总是执行；第二级在配置了 `task_config` 时自动校验、未配置时跳过（建图相关入口不要求 task/map，巡检相关入口显式 `require_task()` 与 `require_map_file()`）。`Sampler.lookup_pose()` 是后台线程可调用的阻塞接口，TF 查询由执行器线程完成。
- 输出目录默认 `<BIG_ROS2_OUTPUT_ROOT>/patrol_results/<run_id>/`、录包在 `<BIG_ROS2_OUTPUT_ROOT>/bags/`；节点参数 `output_dir` 表示结果父目录；`big_patrol_client` 退出码 0 / 130 / 1。
- `teleop` 速度/超时/频率来自 `site.teleop`（可省，省略用内置保守默认，默认线/角速度按 `profile.motion` 上限截断），不拿 `profile.motion` 的运动上限当下发速度；`use_sim_time` 来自 `profile.mode`（`patrol.launch.py` 同时传给 adapter 与 navigation），`TwistStamped` 必须填 `header.frame_id` 与 `header.stamp`。
- 第一版导航模板只提供 Jazzy；Humble 模板在 M4 增加，按 profile `nav2.distro` 选择（Humble 的 nav2_bringup 没有 `docking_server`，也不支持 `TwistStamped`；改写表分公共/jazzy/humble，jazzy 专属含 `docking_server` 与五个节点的 `enable_stamped_cmd_vel`，humble 不生成/不校验）。
- 地图名取 `site.map_yaml` 的文件名主干，`map_yaml` 必须直接位于 `<site_dir>/map/` 下，加载时不要求文件已存在；候选与备份都放该 site 的 `map/` 下。
- 第一版内置 provider 集合封闭（§5 表）；`mode: real` 不允许 `scripted` 电量、`timed` 充电、`synthetic` 测量；扩展 provider 通过独立设计后续引入。`battery_topic` 样本有效期由 `profile.sensors.battery_timeout_s`（默认 5 s）控制，preflight 与 provider 共用同一套有效性判定。
- 事件与计数：`photo_saved`/`conditions_passed`/`point_visited` 三选一标记每个成功点位；`recharge_succeeded` 在返航成功与充电开始之间；`recharge.simulated` 区分模拟/实测电量输出；`progress.json.phase` 仅 `recharging/resumed/recharge_manual`（中断不重写）。
- 流程保持线性“逐点导航 + 到点动作/条件/拍照 + 低电量返航 + 最终返航充电”；`actions`、条件列表与 provider 通过配置扩展，新流程只写新 `task.yaml`。
