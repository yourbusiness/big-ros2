# 进度日志：big-ros2 框架结构复核 → 修复

> 2026-12-20 框架结构复核与修复的工作记录（planning-with-files 格式），归档在 docs/review/。
> 结论与提交记录以 docs/migration.md 的 “Structure review fixes — 2026-12-20” 为准。

## 第一轮：结构复核（已完成，只检查未改代码）

结论与证据在 `findings.md`；汇报已在会话里给出。

## 第二轮：按用户点头的建议修复

计划文件（已提交，勾选最后随 Task 18 提交）：`docs/superpowers/plans/2026-12-20-big-ros2-structure-fixes.md`。
执行方式：main 上逐任务内联执行，每个修复先写失败测试、看到红再改，原子提交。

### 已提交（按顺序）

| Task | 提交 | 内容 |
|---|---|---|
| 0 | `d456713` | 修复计划 |
| 1 | `16ca388` | `_common.sh` 报错提示变量加花括号（bash 3.2 + UTF-8 locale） |
| 2 | `84f3a8a` | `mapping/03_record_bag.sh` 改用 `--topics` |
| 3 | `98a8930` | 残留进程模式收紧；删 `big_patrol_preflight`；加 `map_saver_cli`；`BIG_PATROL_CLIENT_PATTERN` |
| 4 | `ec6ac0b` | 补回 8 条脚本静态契约断言 |
| 5 | `4d500b8` | `build_command` 提到 `big_ros2_ros/cmd_vel.py` |
| 6 | `22a61f5` | `big_ros2_ros/odom_snapshot.py`；`06_monitor.sh` 改用，恢复速度输出 |
| 7 | `545d732` | `adapter_arguments()` 按 `spec.standard_args` 传 |
| 5b | `02c4699` | “build_command 单一实现”断言移到 bringup 静态检查 |
| 8 | `ece31d8` | 依赖契约测试 + 7 个 package.xml 订正 |
| 9 | `cbf697e` | 电池 provider `simulated`；引擎不再硬编码 `'scripted'` |
| 10 | `5b00993` | `config_summary` 走 `require_task()` |
| 11 | `2d4754a` | `big_ros2_core/timestamps.py`；点位 timestamp 统一 UTC ISO |
| 12 | `f9600f4` | `ResolvedSite.measurement_values`；measurements 只解析一次 |
| 13 | `0957eb5` | 删 3 处未使用导入 + AST 守卫（test_preflight 改从 preflight_rules 导入 CheckResult） |
| 14 | `f1634ff` | `_names()` 三份合一为 `_validation.field_names` |
| 15 | `dc950e5` | 脚本流程级测试（script_fixture.py、test_script_flows.py，16 条） |
| 16 | `5cc1956` | selftest 流程测试（test_selftest_script.py，4 条；反向验证过） |
| 17 | `ca5aa82` | site 契约测试检查 RViz 配置（夹具换成最小合法 rviz） |

最近一次全量测试（Task 17 后，bringup 单包 483 项 0 失败 0 skipped；全量在 Task 14 后为 461，此后 bringup 新增 22 条）。

### 待做

- **Task 18** 订正 `docs/index.md`（计划里 Task 18 的表格逐行：§3、§4.1、§4.2、§4.3、§5、§6、§7.4、§11、§12）
  + `docs/migration.md` 追加 “Structure review fixes — 2026-12-20” + 勾选计划并一起提交
- **Task 19** 最终验证：全量构建/测试、真实 `00_selftest.sh`（`env -i`，不带 --no-build）、无界面冒烟
  （mapping + patrol，运行期间真实跑 `06_monitor.sh pose` 与 `03_record_bag.sh`）、UTF-8 locale 下
  `04_drive.sh auto` 的真实报错路径、独立评审（code-reviewer 子代理）、更新记忆

### 有意的行为变更（写 migration.md 用）

1. `_common.sh` 两条报错路径在 UTF-8 locale 下不再 `unbound variable`
2. 残留进程模式按安装路径匹配（`lib/<pkg>/<exe>` / `python3 -m big_ros2_mapping.<tool>`），不再误伤编辑器/测试/检索
3. `mapping/03_record_bag.sh` 用 `--topics`
4. `06_monitor.sh pose/snapshot/live` 恢复打印速度，实现移到 `big_ros2_ros.odom_snapshot`
5. bringup 按 `spec.standard_args` 决定传哪些标准参数
6. `recharge.simulated` 取自电池 provider 的 `simulated`
7. `[]` / `[check_conditions]` 点位的 `timestamp` 由本地时间改为 UTC ISO（与拍照点一致）
8. `big_patrol_config_summary` 缺 task 时用标准的 `require_task()` 提示
9. measurements.yaml 只在加载 site 时读一次；加载后删文件不影响已加载的 site（文件缺失仍在加载时报错）
10. `test_payload_config_failure_creates_no_result_directory` 的触发方式随之调整（断言不变）

### 辅助脚本（/tmp/big-ros2-review/）

`ct.sh [colcon test 参数]`、`pt.sh <包名> <pytest 参数>`、`tick.py <Task 号>`、`smoke.py`（无界面冒烟驱动）。
注意：`pt.sh` 的参数全部传给 pytest；临时 Python 片段要写成文件再跑；PYTHONPATH 要追加不要覆盖。

### 本轮踩到的坑（后半段）

| 坑 | 处理 |
|------|------|
| 依赖契约测试误报（相对导入、夹具字符串、同目录测试模块） | 修正分类：跳过 `level>0`、按名字识别只对生产文件做、排除同目录模块 |
| Task 5 的 ros 测试反向 import 了上层包 | 断言改成 bringup 里的静态检查（02c4699） |
| `preflight.py` 的 `CheckResult` 被测试经由转出口导入 | 测试改从 `preflight_rules` 导入 |
| 整体替换 `_names(` 命中自己刚改过的 `field_names(` → `fieldfield_names(` | 测试当场报红；修正；先整体替换再做定点编辑 |
| Task 12 后“加载后删 measurements 文件”的集成测试不再触发失败 | 触发方式改为 `replace(site, measurement_values=None)`，另加“加载时文件缺失即报错”的测试 |
| 替身脚本的 `case` 结尾写成 `")*)`；`${*##* }` 对每个位置参数分别删除；macOS `sleep` 不接受多余参数；`x in lines()` 是整行相等 | 逐一修正并同步进计划文件 |
| 非交互 shell 里 `&` 起的 `ros2 bag record` 忽略 SIGINT | 用 `start_new_session=True` + `os.killpg` |
| 含 `rm -rf` 的 `bash -c` 被安全检查拦截 | 不删除，改用 `mktemp -d` |

### 评审后的收尾提交

| 提交 | 内容 |
|---|---|
| `595f20a` | `standard_args` 写错名字在加载期报 `AdapterLoadError`（评审 Important） |
| `0e53726` | `test_engine.py` 拆回 480 行（评审 Minor，500 行规则） |
| `25e6796` | 脚本测试固定 `/bin/bash`（评审 Minor） |
| `35866fb` | `odom_snapshot` 的朝向不再显示 `-0°` |
| `21a11ea` | migration.md 台账 + 计划全勾 |
| `567bad2` | 台账的提交数改为不依赖计数的表述 |

最终：基线 `5767bad` 之上 26 个提交，HEAD `567bad2`；全量 `colcon test`（source 框架+扩展）486 tests, 0 errors, 0 failures, 0 skipped。
