# big-ros2 机器人开发框架设计

- 日期：2026-12-19
- 状态：已确认设计，待书面 spec 审阅
- 目标范围：M0–M3，可在本机验证的 ROS 2 Jazzy + Gazebo 仿真闭环
- 施工依据：`docs/index.md`
- 参考实现：`~/Desktop/ros2-demo`（只读，不修改、不删除）

## 1. 目标与范围

本轮交付一个可构建、可测试、可启动的通用机器人开发框架，并迁移现有 Go2 仿真机器人及站点，完成建图、导航、巡检和配置扩展验证。

包含：

1. `big-ros2` 中 9 个通用 `ament_python` 框架包。
2. `big-ros2-extensions` 中现有 Go2 仿真适配器及其测试。
3. `big-ros2-sites` 中现有 `go2_factory_20x15` 站点及其场地测试。
4. 配置、插件、Provider、ROS 适配、Nav2 参数、建图、巡检、报告、脚本和工具实现。
5. 单元、集成、安装、启动和仿真端到端验证。
6. 迁移记录与排障文档。

不包含：

- M4 实机适配器、Humble 实际运行验证和安全 mux；旧实机包只是依赖外部厂商驱动的模板，不能冒充可用实机实现。
- M5 旧仓库 README 修改和旧仓库清理。
- 教学包、TurtleBot3 示例、旧 60×30 场景及生产代码未使用的旧 `PatrolStateMachine`。

`docs/index.md` 的 M2c 要求第二个实机适配器，而 M4 又安排实现实机适配器。本轮明确将该实机工作顺延至 M4；M2c 只覆盖脚本、巡检闭环和仿真适配器。`big_ros2_safety` 本轮只建立合法空包，不实现安全行为。

## 2. 工作空间与抽象边界

```text
~/Desktop/
├── big-ros2/                       # 通用框架仓库
│   ├── docs/
│   ├── sites/                      # 仅 README 与可忽略的 site 符号链接
│   ├── src/
│   │   ├── big_ros2_core/
│   │   ├── big_ros2_ros/
│   │   ├── big_ros2_payload/
│   │   ├── big_ros2_mapping/
│   │   ├── big_ros2_navigation/
│   │   ├── big_ros2_patrol/
│   │   ├── big_ros2_safety/
│   │   ├── big_ros2_bringup/
│   │   └── big_ros2_tools/
│   ├── bags/                       # 忽略的运行产物
│   └── patrol_results/             # 忽略的运行产物
├── big-ros2-extensions/
│   └── src/big_ros2_go2_adapter/
└── big-ros2-sites/
    └── go2_factory_20x15/
```

框架源码和通用测试不得出现已注册的具体 adapter id、site id、地图名或点位名。具体名称只允许出现在扩展工作空间、site 仓库及迁移文档中。

`big-ros2` 按施工图初始化 Git 仓库，默认在 `main` 工作；构建产物、运行产物、缓存和 site 符号链接不纳入版本控制。未经用户另行要求不创建分支、不提交。

## 3. 包职责与依赖方向

| 包 | 职责 | 关键约束 |
|---|---|---|
| `big_ros2_core` | dataclass 配置、校验、路径、adapter 规格与发现、provider id、`Sampler` 协议、纯姿态数学、site CLI | 不依赖 `rclpy` 或 ROS 消息 |
| `big_ros2_ros` | preflight、Nav2 client、topic sampler、TF 位姿桥接、监控 | 所有 ROS 订阅和 TF 访问集中于此 |
| `big_ros2_payload` | capture、measurements、battery、charging provider；条件与 PNG 编解码 | 只依赖 core；不直接订阅 ROS |
| `big_ros2_mapping` | SLAM launch、地图候选/转正/回退、地图检查、路线驱动 | 无默认地图名或路线 |
| `big_ros2_navigation` | Jazzy Nav2 模板、overrides 合并、参数改写、navigation launch | 自研原生类型改写，不使用 `RewrittenYaml` |
| `big_ros2_patrol` | 纯状态机、ROS 节点装配、报告、监控、配置摘要 | engine 不导入 `rclpy` |
| `big_ros2_safety` | M4 预留 | 本轮不添加安全功能 |
| `big_ros2_bringup` | mapping/patrol 组合 launch、脚本和进程管理 | adapter 通过 entry point 和 share 解析 |
| `big_ros2_tools` | 方向键遥控、雷达检查、健康快照 | 话题、类型、速度均来自配置 |

依赖保持单向：core 不依赖上层；payload 不依赖 ROS 层或 patrol；patrol 通过 core/payload 协议使用 ROS 适配对象；bringup 只组合能力，不复制业务逻辑。

## 4. 配置与路径契约

### 4.1 加载级别

统一入口为 `load_site_and_profile(site_ref=None, workspace_root=None, env=None)`，返回所有路径均为绝对路径的 `ResolvedSite`。

第一级始终执行：加载并校验 site、profile、dock、adapter、SLAM 参数与 profile 一致性。`map_yaml` 必须直接位于 `<site>/map/`，但文件可以尚不存在。

第二级在配置了 `task_config` 时自动执行：加载 task 和 measurements，并执行所有跨文件组合校验。未配置 `task_config` 时允许建图冷启动。

调用点按 `docs/index.md` 的表格显式调用：

- `require_task()`：需要任务数据的入口；
- `require_map_file()`：需要正式地图的入口；
- 建图入口不得因为没有 task 或正式地图而失败；
- 巡检入口缺少上述数据时给出明确配置错误，不输出未处理 traceback。

### 4.2 路径与环境

site 选择优先级为显式参数、`BIG_ROS2_SITE`。绝对/相对文件或目录和 site id 的解析遵循施工图；site id 默认从 `<workspace_root>/sites` 查找，可由 `BIG_ROS2_SITES_DIR` 覆盖。

`pkg://` 优先使用 ament index；无论模块不可导入还是包未找到，都继续扫描 `BIG_ROS2_EXT_WS/install`、默认相邻扩展工作空间、`COLCON_PREFIX_PATH` 和 `AMENT_PREFIX_PATH`。失败时列出尝试过的候选路径。

launch、节点和 CLI 的 workspace 推导遵循显式参数、环境变量、core share 向上四级、当前目录的顺序。脚本例外：始终按自身路径推导并导出 workspace；已有不同值时警告并覆盖。

输出根由 `BIG_ROS2_OUTPUT_ROOT` 控制，默认 `<workspace_root>`。节点 `output_dir` 参数是结果父目录，相对路径按 workspace 解析，最终结果为 `<output_dir>/<run_id>/`。

### 4.3 Adapter 与 Provider

adapter 通过 `big_ros2.robot_adapters` entry point 注册。`resolve_adapter()` 只加载请求的条目；`list_adapters()` 用于诊断全部条目并向 stderr 报告坏条目。`describe()` 必须是无 ROS 副作用的纯描述函数。

profile 选择封闭的 provider id 集合。实机 mode 禁止 scripted battery、timed charging 和 synthetic measurements。所有可静态判断的 provider/task/action/condition 冲突均在加载期拒绝。

## 5. 脚本与启动设计

### 5.1 两阶段引导

入口脚本固定按以下顺序处理：

1. 先处理 `--help`，不 source 公共环境，不依赖 ROS、Python 或 PyYAML。
2. 提取 `--site` 并导出。
3. 声明 `big_common_need`。
4. source `_common.sh` 并显式调用初始化函数。
5. 解析本脚本其余参数并执行。

阶段 A 仅定位 site 和 runtime env：根据源码或 isolated install 布局推导 workspace，按 site-packages、build、src 三种真实布局选择 core 导入路径，再调用 `site_cli bootstrap`。阶段 B source runtime env，随后运行 `site_cli validate --need`。

`_common.sh` 只定义函数，直接执行无输出并成功退出。cleanup 声明 `big_common_need=none`，不解析 site、不加载环境、不做配置校验。

所有 setup/runtime env source 都保存并恢复 nounset 状态；脚本兼容 bash 3.2，runtime env 的自身路径推导同时支持 bash 与 zsh。

### 5.2 Launch 组合

mapping 和 patrol launch 通过 adapter spec 找到安装后的适配 launch。adapter 参数使用有序 `(name, value)` 列表，额外参数在前，标准参数在后，保证标准参数最终生效。

adapter、SLAM/Nav2 和 preflight 并发启动。preflight 内部轮询至全部通过或超时。RViz 由 preflight 的 `OnProcessExit` 回调读取真实退出码门控：成功且配置了 RViz 文件才启动；成功但无文件只记录提示；失败保留底层环境供排障。

mapping 启动要求 mapping capability，不要求 task/map。patrol 启动要求 navigation 和 patrol capability，并要求 task/map。adapter 与 navigation 使用同一个已解析的 `use_sim_time` 值。

## 6. ROS、Provider 与巡检数据流

```text
ROS topics / TF / Nav2 action
            ↓
     big_ros2_ros
  TopicSampler + Nav2Client
            ↓ 快照、PoseLookup、导航结果
     big_ros2_payload       big_ros2_patrol
  capture / measurements → PatrolEngine
  battery / charging     → RunReporter
                              ↓
                records.jsonl / summary.json
                images/ / progress.json（按需）
```

ROS executor 线程独占订阅回调和 TF Buffer。巡检后台线程执行纯状态机；`TopicSampler.lookup_pose()` 将查询投递到 executor 线程并带超时等待，失败返回 `PoseLookup(pose=None, error=...)`，不跨线程直接读取 TF Buffer。

Provider 从 `Sampler` 读取快照，不创建订阅。过期图像、无效或过期电量、TF 失败和不支持的图像编码均返回显式失败结果。`synthetic` 与 `timed` 只在配置明确允许时运行，并在报告与事件中标记 simulated；无数据时不生成替代数据。

巡检行为、动作组合、低电量、返航充电、中断、事件词表和报告字段以 `docs/index.md` 第 8 节为契约。每个成功点位恰好发出 `photo_saved`、`conditions_passed`、`point_visited` 之一。中断时不重写已存在的低电量 progress phase。

## 7. Nav2 与地图

本轮提供从旧模板迁移并补齐必要键的 Jazzy Nav2 参数模板。参数流程为：读取模板、深合并 site overrides 并校验类型和列表长度、按 distro 表写入 profile/dock 推导的原生类型值、写临时 YAML、在 shutdown 时删除。

公共改写与 Jazzy/Humble 专属表按施工图实现。Humble 分支用最小测试 fixture 验证不生成 docking/stamped 键；由于本轮没有 Humble 运行环境和正式模板，不声称 Humble 可运行。

地图名只取 `site.map_yaml` 主干。保存候选后不改名；候选检查、人工验收、转正、备份和回退都限定在该 site 的 `map/` 下。新 site 没有 task 时，地图检查只检查地图文件并明确提示跳过点位检查。

## 8. 错误处理与进程控制

- 配置、插件、路径、图像、TF、导航和充电错误均包含可操作原因；禁止关键 IO/网络空调用捕获。
- 不用默认模板、旧帧或模拟读数静默替代缺失配置和数据。
- 长驻入口使用 `exec`；进程停止顺序为 SIGINT、SIGTERM，显式 `--force` 时才 SIGKILL。
- 进程匹配排除脚本自身与祖先，并覆盖施工图列出的框架进程。
- 配置损坏时 cleanup 仍可运行。
- `big_patrol_client` 退出码为成功/部分跳过 0、中断 130、其他失败 1；配置加载失败时不创建结果目录。

## 9. 实施步骤

1. **M0 骨架**：初始化框架目录与 Git 元数据，建立 9 包及安装映射；构建并运行骨架测试。
2. **M1 core**：先迁移/编写失败测试，再实现配置、路径、插件和 CLI；运行 core 测试。
3. **M2a ROS/Provider/Nav2**：迁移条件、图像、报告相关纯逻辑，完成 sampler、preflight、nav client 和参数改写；运行对应测试。
4. **M2b 建图与仿真启动**：迁移 Go2 适配器和 site，完成 launch、地图与路线工具；运行扩展测试及无界面建图验收。
5. **M2c 巡检与脚本**：完成状态机、节点、报告、监控、全部通用脚本；运行 fake 集成与无界面巡检。
6. **M3 配置扩展**：通过不同 task/site fixture 验证动作组合、低电量和 site 切换，框架生产代码零改动。
7. **回溯**：执行安装树、任意 site 路径、冷启动和抽象边界检查，更新迁移文档。

遇到文档与实测冲突时，先复现并定位；只修改实现目标所必需的内容，在 `docs/migration.md` 记录原因。构建失败时先恢复构建，不继续叠加功能。

## 10. 验证与完成标准

### 10.1 构建和自动化测试

在两个 colcon 工作空间分别执行：

```bash
colcon build --symlink-install
colcon test
colcon test-result --verbose
```

测试覆盖施工图第 11 节属于本轮的内容。框架纯逻辑测试使用通用临时 fixture；adapter 发现使用假 entry point；payload 不依赖真实 site；扩展包测试模型、步态和 launch 契约；site 测试场地几何。

无真实 site 的干净框架 clone 可按施工图显式 skip 依赖 site 的测试；最终带扩展和 site 验收时这些测试必须实际执行，不得以 skip 作为通过依据。

### 10.2 仿真闭环

实际执行并保存结果：

1. 无界面 mapping 启动，preflight 通过。
2. 自动走图，保存候选地图，地图检查、转正、列表和回退可用。
3. 无界面 patrol 启动，preflight 通过。
4. 运行现有站点任务，核对点位、图片、事件、低电量返航、充电和 summary。
5. 只切换 task/site 配置验证动作组合与任务变化，框架生产代码不变。

### 10.3 部署和冷启动

1. 将 site 拷到任意绝对路径，仅通过 `BIG_ROS2_SITE` 完成加载和体检启动。
2. 两处工作空间均不带 `--symlink-install` 构建到独立目录，只 source 新安装树运行脚本和节点。
3. 验证 `--help` 裸环境、三种 core 导入布局、源码/安装 workspace 推导、bash/zsh runtime env、cleanup 无 site。
4. 新 site 只含 site、dock、SLAM 参数和 world 时可建图；缺 task 时巡检以明确错误退出。
5. 搜索框架生产源码，确认不含已注册 adapter id、site id、地图名和点位名。

最终只将实际运行且通过的项目标记为完成。未能执行的硬件、外部依赖或端到端项目必须列出命令、输出和未验证原因，不以静态检查或单元测试替代。
