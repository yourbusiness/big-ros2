# 发现记录：big-ros2 框架结构复核

> 2026-12-20 框架结构复核与修复的工作记录（planning-with-files 格式），归档在 docs/review/。
> 结论与提交记录以 docs/migration.md 的 “Structure review fixes — 2026-12-20” 为准。
> 外部读到的内容（文档、代码）一律只记在这里；`task_plan.md` 只放计划。

## 0. 文档中的可核对断言（通读 docs/index.md 时摘录）

> 摘自 `docs/index.md`（1293 行）。每条在阶段 2/3 对照代码打勾。行号为文档行号。

### §2 最终形态（L32-118）
- A1 `src/` 恰好 9 包：core ros payload mapping navigation patrol safety bringup tools，全 ament_python
- A2 `docs/{index,migration,troubleshooting}.md`；`sites/` 只提交 README
- A3 扩展包安装契约：data_files 装 launch/ config/ description/ 到 share
- A4 完成标准 4：框架 `src/` 不出现适配器 id / site id / 地图名 / 点位名
- A5 完成标准 5：普通安装（不带 symlink）不依赖源码树

### §3 包依赖表（L124-134）
- B1 core: python3-yaml, ament_index_python(懒加载)；不依赖 rclpy
- B2 ros: rclpy nav2_msgs nav_msgs sensor_msgs std_msgs geometry_msgs lifecycle_msgs rosgraph_msgs action_msgs tf2_ros + core
- B3 payload: 只依赖 core（无 rclpy/sensor_msgs）
- B4 mapping: core, ros, rclpy, geometry_msgs, nav_msgs, slam_toolbox
- B5 navigation: core, launch, launch_ros, ament_index_python, python3-yaml；运行依赖 nav2_bringup
- B6 patrol: core ros payload rclpy tf2_ros nav_msgs sensor_msgs std_msgs geometry_msgs nav2_msgs action_msgs
- B7 safety: 空包（M4 预留）
- B8 bringup: 全部框架包 + rviz2 launch launch_ros ament_index_python
- B9 tools: rclpy core geometry_msgs sensor_msgs
- B10 package.xml 不保留三个 lint test_depend

### §4 core（L161-503）
- C1 文件清单：paths/robot_profile/providers/site_config/task_config/dock_pose/adapters/sampler/pose_utils/site_cli（文档未列 `_validation.py`、`errors.py`）
- C2 `resolve_asset`：pkg:// → ament index → 候选前缀回退；禁 `src/` 开头
- C3 `resolve_site` 优先级：显式 > BIG_ROS2_SITE；绝对/相对( cwd, ws )/site id
- C4 `workspace_root` 四级：显式 > BIG_ROS2_WS_ROOT > share 向上 4 级 > cwd
- C5 `RobotAdapterSpec` 字段与默认 `standard_args`
- C6 `list_adapters` / `resolve_adapter` 语义与异常类型（AdapterLoadError / AdapterNotFoundError）
- C7 profile schema 全字段 + 全部校验规则（L353-363）
- C8 site.yaml schema + 一级/二级校验（L398-410）
- C9 `ResolvedSite` 字段完整清单（L248）+ `require_task()` / `require_map_file()`
- C10 task.yaml schema + 校验（L449-464）；`charging_point` 解析成 Waypoint，actions=()
- C11 measurements 规则（L493-501）
- C12 `site_cli` 三个子命令、`get` 的键清单、标量输出约定、退出码
- C13 调用点加载级别清单（L412-416）

### §5 payload（L505-607）
- D1 文件：providers/conditions/image_io/battery/charging/capture/measurements；无 rclpy import
- D2 `Sampler`/`PoseLookup`/`ConditionSample`/`ConditionResult`/`CaptureResult` 及各 Protocol 签名
- D3 `odom_stale_after_s` 规则（≥1s 且 ≥3 周期）
- D4 timed/manual charging 行为细节（L594-596）
- D5 `build_payload(...) -> PayloadBundle(capture, measurements, battery, charging)`；未实现抛 `PayloadConfigError`

### §6 ros（L611-658）
- E1 文件清单：preflight_rules/preflight/nav2_client/pose_utils/topic_sampler/monitor
- E2 preflight CLI `--site --check-set --timeout`；轮询；15 s 进度；退出码 0/1
- E3 检查项表（L636-654）逐项

### §7 bringup/navigation/mapping/脚本（L662-867）
- F1 bringup launch：mapping/patrol；配置错误一行 + 退出码 1；capability 门控；require_task/require_map_file
- F2 adapter 参数：列表对；adapter_args 先、标准参数后
- F3 RViz 由 preflight `OnProcessExit(on_exit=函数)` 门控
- F4 launch 参数默认：mapping headless=true use_rviz=true check_timeout=90.0；patrol headless=false
- F5 navigation：`params.py` 的 `build_param_rewrites` / `build_params_file`；模板定位；改写表（公共/jazzy/humble）；overrides 合并与类型校验；临时文件 OnShutdown 删除
- F6 mapping：slam.launch.py；map_promote（list/promote/rollback，--maps-dir --name 必传）；map_check；route_driver
- F7 脚本清单与固定参数处理顺序（L832-838）；`_common.sh` 规则（L840-854）；selftest 固定 6 步（L856-867）

### §8 patrol（L871-1053）
- G1 文件：engine/reporting/node/monitor/config_summary；engine 不 import rclpy
- G2 `PatrolEngine` 构造注入清单（L884）
- G3 状态机（L888-1004）逐分支
- G4 状态词表（L1006-1011）；事件清单（L1015-1034）
- G5 退出码 0/130/1；`output_dir` 参数；产物目录结构

### §9 搬迁清单 / §10 里程碑 / §11 测试清单（L1057-1225）
- H1 9.1–9.5 每一行“旧文件 → 新位置”是否落实
- H2 §11 测试文件清单 vs 实际测试文件（文档列 `test_preflight_cli.py`、`test_providers.py` 是否存在等）
- H3 M0–M3 完成度；M4/M5 未做的部分在代码里是否有“假完成”痕迹

### §12/§13
- I1 固定做法逐条是否在代码中体现（尤其：TRANSIENT_LOCAL 订阅 /map、remove_ros_args、单线程 executor+context、SignalHandlerOptions.NO 名单）

## 1. 差异与问题（带证据）

状态：`待复核` → `已确认` / `已推翻`

### 1.1 已确认：代码侧问题

| # | 类别 | 位置 | 问题 | 证据 | 严重度 | 状态 |
|---|------|------|------|------|------|------|
| C1 | 依赖声明 | `src/big_ros2_mapping/package.xml:11` | 声明了 `big_ros2_ros`，但包内任何文件都没 import 它（route_driver/map_check/map_promote/slam.launch 均只用 core+rclpy+两个 msgs） | AST 脚本：DECLARED BUT NOT IMPORTED: big_ros2_ros | 低 | 已确认 |
| C2 | 依赖声明 | `src/big_ros2_mapping/package.xml` | `route_driver.py:21`、`map_check.py:14`、`map_promote.py:23` 都 `import yaml`，但 package.xml 没有 `python3-yaml`（靠 core 传递才没炸） | AST 脚本：IMPORTED ... NOT DECLARED: python3-yaml | 低 | 已确认 |
| C3 | 依赖声明 | `src/big_ros2_patrol/package.xml:14-20` | `tf2_ros nav_msgs sensor_msgs geometry_msgs nav2_msgs` 只在 test/ 里 import，生产代码只用 `rclpy std_msgs`；`action_msgs` 全包无人 import | AST 脚本 | 低 | 已确认 |
| C4 | 依赖声明 | `src/big_ros2_navigation/package.xml:12` | `launch_ros` 未被 import（navigation.launch.py 只 import `launch`） | AST 脚本 | 低 | 已确认 |
| C5 | 依赖声明 | `src/big_ros2_bringup/scripts/mapping/06_monitor.sh:38-61` | 脚本内嵌一段 Python（`import rclpy`、`from nav_msgs.msg import Odometry`），rclpy/nav_msgs 未在 bringup 的 package.xml 声明；且内嵌代码重写了一遍四元数转 yaw（core 已有 `quaternion_to_yaw`），pytest 测不到 | AST 脚本 + 读码 | 低-中 | 已确认 |
| C6 | L3 接线 | `src/big_ros2_core/big_ros2_core/adapters.py:31` | `RobotAdapterSpec.standard_args` 只被校验和测试断言，框架 launch **从不读取**：两个 bringup launch 的 `adapter_arguments()` 用字面量硬写 `use_sim_time/x_pose/y_pose/yaw/world/headless` | grep 全仓库只有 `test_adapters.py:77` 一处使用 | 中 | 已确认 |
| C7 | 重复 | `mapping/route_driver.py:91-103` ↔ `tools/teleop_arrow.py:31-42` | `build_command()` 两份逐字相同（Twist/TwistStamped 构造）；两包互不能 import，天然归宿是 `big_ros2_ros`（`waypoint_to_pose_stamped` 就在那）——放了那里 C1 的依赖也就变成真的 | 读码 diff | 中 | 已确认 |
| C8 | 已废弃用法 | `bringup/scripts/mapping/03_record_bag.sh:80` | `ros2 bag record -o "$BAG" $TOPICS` 用位置参数，本机 Jazzy 已标 `(deprecated)`；`patrol/04_record_bag.sh:83` 已用 `--topics`，两份不一致 | `ros2 bag record --help` 输出 | 低-中 | 已确认 |
| C9 | 死值 | `bringup/scripts/_common.sh:129` | 进程模式里的 `big_patrol_preflight` 不存在（`ros2 pkg executables` 只有 preflight / big_patrol_client / big_patrol_config_summary / big_patrol_monitor / teleop_arrow / scan_health）；文档 L849 也这么写 | `ros2 pkg executables` | 低 | 已确认 |
| C10 | 死参数 | `patrol/engine.py:11,16` | `PatrolEngine(..., site, ...)` 收了 `site` 但全文没用（只赋值）；文档 L884 的注入清单就这么写的 | grep `self.site` 仅 1 处 | 低 | 已确认 |
| C11 | 抽象泄漏 | `patrol/engine.py:246` | 引擎硬编码 provider id `'scripted'` 判断是否模拟；`ChargingBehavior` 有 `simulated` 属性而 `BatteryProvider` 没有，接口不对称（文档 L962 的伪代码即如此） | 读码 | 低 | 已确认 |
| C12 | 不一致 | `patrol/config_summary.py:29-30` | 不走 `site.require_task()`，自己抛 `ConfigError('site 未配置 task_config')`；文档 L415 规定该入口用 `require_task()` | 读码 | 低 | 已确认 |
| C13 | 不一致 | `payload/capture.py:62`（UTC、微秒）vs `patrol/reporting.py:12`（本地时区、秒）vs `payload/charging.py:23`（UTC、微秒） | 同一份 summary.json 里 `points[].timestamp` 有两种格式；`finished_at` 第三处 | 读码 | 低 | 已确认 |
| C14 | 重复读取 | `payload/providers.py:41` | `build_payload` 再次 `load_measurements()` 读盘解析，`load_site_and_profile` 已解析过一次（`ResolvedSite.measurements` 只存 Path） | 读码 | 低 | 已确认 |
| C15 | 未使用导入 | `core/site_cli.py:4`（Path）、`core/site_config.py:7`（require_bool）、`ros/preflight.py:32`（CheckResult） | 3 处未使用导入 | AST 脚本 | 极低 | 已确认 |
| C16 | 重复 | `core/robot_profile.py:126`、`site_config.py:121`、`task_config.py:87` | `_names()` 三份相同 → 触发“第三次重复必须抽象” | 读码 | 极低 | 已确认 |

### 1.2 已确认：文档与代码不符（文档侧）

| # | 文档位置 | 文档说 | 实际 | 判定 |
|---|------|------|------|------|
| D1 | §3 L129 | mapping 依赖 core、ros、rclpy、geometry_msgs、nav_msgs、slam_toolbox | 代码不依赖 ros；实际还 import `yaml`、`launch`、`ament_index_python` | 文档表过时/不准 |
| D2 | §3 L131 | patrol 依赖 6 个消息包 | 生产代码只直接用 rclpy、std_msgs | 文档表不准 |
| D3 | §3 L130 | navigation 依赖 launch_ros | 未 import | 文档表不准 |
| D4 | §4.1 L166-178 | core 文件清单 10 个；`paths.py` 注释里写了 `ResolvedSite` | 实有 12 个（多 `_validation.py`、`errors.py`）；`ResolvedSite` 在 `site_config.py` | 文档漏列、自相矛盾；代码合理 |
| D5 | §11 L1213 | `big_ros2_ros/test/test_preflight_cli.py` | 不存在；实际是 `test_preflight.py`（10 个用例） | 文档文件名错 |
| D6 | §7.4 L849 | 进程模式列 `big_patrol_preflight` | 无此可执行文件 | 文档与代码都残留 |
| D7 | §6 L642/648 | TF “10 s 内可查到” | 无单项 10 s 超时，由总 `--timeout` 管 | 文档措辞沿袭旧实现 |
| D8 | §11 各行 | 只列了部分测试文件 | 每包都还有 `test_import.py`，另有 `test_measurements_config.py`、`test_primitives.py`、`test_nav2_client.py`、`test_ros_monitor.py`、`test_providers.py`、`test_slam_launch.py`、`test_navigation_launch.py`、`test_mapping_launch.py`、`test_patrol_launch.py`、`test_scan_health.py` | 文档漏列（多测不是问题） |

### 1.3 结构性观察（需用户判断是否处理）

| # | 观察 | 证据 |
|---|------|------|
| S1 | `nav2_params_jazzy.yaml` 名为“通用模板”，但只有 12 个叶子键 + 14 条路径被 profile 改写；其余机器人相关调参值（MPPI `vx_min: -0.35`/`az_max`、`inflation_radius: 0.7`、local_costmap `3×3`、`max_accel`、behavior_server 转速上限…）在框架里既不属于 RobotProfile 也不属于适配包，只能由每个 site 的 `nav2_overrides.yaml` 各写一遍 | `params.py:140-196` vs 模板全文 |
| S2 | 模板残留 `loopback_simulator` 节（bringup 不启动）和 TB3 风格值 | 模板 L452-465 |
| S3 | `_common.sh` 进程模式与 `01_start.sh` 用法文案写死 Gazebo（`gz sim`、`ros_gz`、“打开 Gazebo 界面”）——文档 L849 明确要求，但与“框架不认识具体仿真器”的边界有张力 | `_common.sh:129`、`01_start.sh:8` |
| S4 | 两份 bringup launch 的 `adapter_arguments()`（14 行逐字相同）与 `rviz_after_preflight()`（仅 3 行不同）；两份 selftest（93 行仅 2 处不同）、两份 cleanup、两份录包脚本的 `bag_count/on_exit`（30 行）——均为“第 2 次重复” | diff |
| S5 | payload 的 4 个 `Protocol` 类无任何引用：实现类不继承、也不用于类型注解，纯文档作用 | AST 脚本 B |
| S6 | `site_cli get` 的 34 个键里 19 个没有任何脚本调用（site_path/mode/dock_yaml/task_yaml/measurements/slam_params/world/nav2_overrides/rviz.mapping/rviz.patrol/runtime_env/runtime_pattern/adapter_id/profile.topics.battery 共 14 个，加 profile.frames.* 5 个）——文档 L238-241 要求提供 | grep |
| S7 | `map_check.py:23-24` 的 `LOCAL_FREE_RADIUS_M=0.3`、`LOCAL_FREE_RATIO_MIN=0.5` 与 `route_driver.py:214-241` 的控制增益 `2.0`/`1.5`/阈值 `0.30` 是框架内写死的调参常量 | 读码 |

## 2. 实跑结果

### 2.1 构建 + 全量测试（2026-12-20 本会话实跑）

```
colcon --log-base /tmp/big-ros2-review/log build --symlink-install   → BUILD_EXIT=0，Summary: 9 packages finished [11.9s]
colcon test（只 source ROS）                                          → 427 tests, 0 errors, 0 failures, 2 skipped
  skipped: test_launch_args::test_bringup_launches_list_expected_arguments / test_site_contract::test_found_sites_satisfy_generic_contract
  原因: "适配器未安装"——本次没 source 扩展工作空间
colcon test --packages-select big_ros2_bringup（source 框架 + 扩展）   → 427 tests, 0 errors, 0 failures, 0 skipped  ✅
```

分包：bringup 37 / core 147 / mapping 28 / navigation 26 / patrol 47 / payload 56 / ros 47 / safety 1 / tools 38。

### 2.2 真实 ROS 环境核对

- `ros2 pkg list | grep big_ros2_` → 框架 9 个 + `big_ros2_go2_adapter`
- `ros2 pkg executables`：`big_ros2_ros preflight`；`big_patrol_client`/`big_patrol_config_summary`/`big_patrol_monitor`；`teleop_arrow`/`scan_health`
- `--show-args` 默认值：mapping `headless=true use_rviz=true use_sim_time=true check_timeout=90.0`；patrol `headless=false use_rviz=true use_sim_time=true check_timeout=90.0`；navigation `site='' use_sim_time='' autostart=true use_composition=false`；slam `slam_params_file='' use_sim_time=true`；适配器 `world='' headless=true use_sim_time=true x/y/z_pose=0.0 yaw=0.0` —— 全部与文档一致
- nav2_bringup 1.3.14 `navigation_launch.py:43-53` 的 lifecycle_nodes 含 `route_server`、`docking_server`（`opennav_docking`）→ 模板的 docking_server/route_server 节与 profile 的 12 个节点清单是对的
- `ros2 bag record --help`：位置参数标 `(deprecated)`
- 分层：core←{ros,payload,mapping,navigation,patrol,tools}；patrol→{core,ros,payload}；bringup→core（其余按包名引用）。无反向依赖、无环
- 具体实体名（go2/factory/20x15/tb3/点位名）：框架 `src/` 生产代码 0 命中
- 单文件最大行数：生产 `engine.py` 406，测试 `test_engine.py` 480（均 < 500）
- 无 TODO/FIXME/NotImplementedError；空 catch 只有 4 处“ament_index 不可导入则回退”的有意设计

## 3. 与 ros2-demo 的对账

- **有效 Nav2 参数**：旧文件+旧 12 个叶子改写 vs 新模板+`params.py` → 338 个键中 332 个有效值相同；差异 6 处均为有意改进（5 个 `enable_stamped_cmd_vel` 新增；`velocity_smoother` 角速度上限 2.0→1.9 按 profile 收紧；`collision_monitor` 的 `cmd_vel_out_topic`/`scan.topic` 按 profile 对齐；`docking_server.base_frame` base_link→base_footprint）；另少了无用的 `amcl.initial_pose.z`。旧仓库那份本来就是上游模板 → **不是回归**。
- **脚本行为**：`01_start`/`04_drive`/`05_save_map`/`02_run_patrol` 与旧版逐步等价；仅 `06_monitor.sh pose` 少打印了速度。
- **地图**：site 的 `map.pgm` 与旧 `factory_20x15.pgm` SHA-256 相同（6ef0cde8…）。
- **残留进程模式**：旧模式同样没有 `map_saver`（继承，不是回归）；新模式多覆盖了 Nav2 可执行文件与 `big_*` 名字，少了 `tf2_echo|ros2 topic`。
- **迁移中丢失的测试断言**（旧有、新无，已 grep 证实为 0）：
  - 每个脚本 `bash -n` 语法检查（旧 2 处）
  - `LEFTOVER_PATTERN` 匹配 Nav2/`big_*` 名字、且不误伤无关进程（旧 2 个用例）
  - 长驻脚本用 `exec` 让 Ctrl-C 直达（旧 1 个用例）
  - `05_save_map.sh --list/--promote/--rollback` 脚本级、`06_monitor.sh pose` 打印位姿与速度（旧 fake-sim 4 个用例）；`02_run_patrol.sh` 先体检/拒绝第二个客户端、`01_start.sh` 传 headless/use_rviz
  - RViz 配置可解析/显示类型可用（旧 3 个用例；site 测试里也没有）
  - package.xml 声明与实际复用一致（旧 1 个用例）
  - 文档 §11 点名但新测试没有：selftest 在 `set -u` 下不退出、selftest 打印 install-only、脚本级未知 site 拒绝
- **未迁移的操作文档**：旧仓库 `troubleshooting.md`(20KB)、`mapping_developer_guide.md`(33KB)、`patrol_developer_guide.md`(34KB)、`patrol_demo_runbook.md`(22KB)、`docs/mapping|patrol/*.md`(≈110KB)；新仓库 `docs/troubleshooting.md` 只有 11 行 2 条。

## 2.3 真实仿真冒烟（本会话，`env -i` 干净环境，项目脚本）

```
mapping/01_start.sh --site=go2_factory_20x15 --headless --no-rviz
  → mapping 体检通过（用时 4.2 s）：8 项全部正常（墙钟 11.0 s）
  → 进程组 SIGINT：launch 退出码 0，0.3 s 收尾，traceback 0，残留进程 0
patrol/01_start.sh --site=go2_factory_20x15 --headless --no-rviz
  → patrol 体检通过（用时 7.1 s）：11 项全部正常（墙钟 13.0 s）
     AMCL active、Nav2 生命周期 12 个节点都是 active、/navigate_to_pose 可用、cmd_vel 类型 Twist
  → 进程组 SIGINT：launch 退出码 0，9.2 s 收尾，残留进程 0
mapping/00_selftest.sh --site=go2_factory_20x15 --no-build（env -i）
  → 退出码 0，场地测试 34 passed，“自测通过”
```

未在本会话重跑（沿用仓库内 `docs/migration.md` 对同一提交的记录）：12 点完整巡检、新 site 冷启动、普通安装重建。

## 4. 需向用户确认的模棱两可点

| # | 问题 | 选项 | 我的建议 |
|---|------|------|------|
| Q1 | `RobotAdapterSpec.standard_args` 声明+校验但框架不读 | a) 在 `adapter_arguments()` 里按 `spec.standard_args` 过滤标准参数；b) 删字段 | a（不动公开 API，补上 L3） |
| Q2 | `build_command` 在 mapping 与 tools 各一份；mapping 声明了 ros 却不用 | a) 提到 `big_ros2_ros`，mapping/tools 都引用（tools 需新增对 ros 的依赖，文档 §3 同步）；b) 保留两份，删掉 mapping 的无用依赖 | a（让文档的依赖表变成真的，消掉重复） |
| Q3 | 重复的第二份（两份 launch 辅助函数、selftest、cleanup、录包 `on_exit`） | 按“第 2 次容忍”保留 / 抽公共 | 保留 |
| Q4 | Nav2 模板里未被改写的机器人调参值没有归属（只能每个 site 写 `nav2_overrides`） | 维持 / 增加“适配包默认 overrides”层 | 维持（新功能，另议） |
| Q5 | 框架 `_common.sh`/`01_start.sh` 文案写死 Gazebo 进程名 | 维持（文档 L849 要求）/ 改由适配器声明进程模式 | 维持 |
| Q6 | 适配包 `config/robots.yaml` 生产代码不引用（只有一个测试读它） | 删 / 留 | 请你定（可能是进行中的功能） |
| Q7 | 旧仓库的操作文档是否迁入新仓库 | 迁 / 不迁 | 建议至少迁 troubleshooting 与两份 developer guide 的通用部分 |
