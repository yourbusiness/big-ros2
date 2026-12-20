# 任务计划：big-ros2 框架结构复核 → 修复

> 2026-12-20 框架结构复核与修复的工作记录（planning-with-files 格式），归档在 docs/review/。
> 结论与提交记录以 docs/migration.md 的 “Structure review fixes — 2026-12-20” 为准。

## 目标

**第一轮**：以 `docs/index.md`（施工图）为基准复核 big-ros2 框架的真实结构（已完成并汇报）。
**第二轮**：用户点头后，按汇报里的建议修复：① 依赖声明 / 废弃用法 / 死值 / 卫生项；② `build_command` 提到 ros、
`standard_args` 接线；③ 补回迁移时丢失的测试断言并订正施工图。要求：注意验证、注意细节。

## 第二轮计划（20 个 Task，详见已提交的计划文件）

`docs/superpowers/plans/2026-12-20-big-ros2-structure-fixes.md`

| # | Task | 状态 | 提交 |
|---|------|------|------|
| 0 | 提交计划 | complete | `d456713` |
| 1 | bash 3.2 UTF-8 区域下两条报错路径崩溃 | complete | `16ca388` |
| 2 | 建图录包改用 `--topics` | complete | `84f3a8a` |
| 3 | 残留进程模式收紧、补 `map_saver_cli`、删 `big_patrol_preflight` | complete | `98a8930` |
| 4 | 补回 8 条脚本静态契约断言 | complete | `ec6ac0b` |
| 5 | `build_command` 提到 `big_ros2_ros/cmd_vel.py`（+ `02c4699` 断言移到 bringup） | complete | `4d500b8` |
| 6 | `odom_snapshot` 模块，`06_monitor.sh` 改用，恢复速度输出 | complete | `22a61f5` |
| 7 | `standard_args` 接线 | complete | `545d732` |
| 8 | 依赖契约测试 + 7 个 `package.xml` 订正 | complete | `ece31d8` |
| 9 | 电池 provider `simulated` | complete | `cbf697e` |
| 10 | `config_summary` 走 `require_task()` | complete | `5b00993` |
| 11 | 点位 `timestamp` 统一 UTC ISO（`core/timestamps.py`） | complete | `2d4754a` |
| 12 | measurements 只解析一次（`ResolvedSite.measurement_values`） | complete | `f9600f4` |
| 13 | 未使用导入 + AST 守卫 | complete | `0957eb5` |
| 14 | `_names()` 三份合一 | complete | `f1634ff` |
| 15 | 脚本流程级测试（16 条） | complete | `dc950e5` |
| 16 | selftest 流程测试（4 条，反向验证过） | complete | `5cc1956` |
| 17 | RViz 配置的通用检查 | complete | `ca5aa82` |
| 18 | 订正施工图 + 台账 | complete | `29f55e7`、`21a11ea`、`567bad2` |
| 19 | 最终验证与独立评审 | complete | 见下 |

## Task 19 最终验证进度

- [x] Step 1 全量构建 9/9；全量测试 483 项 0 失败 0 skipped（复核时 427）；只 source ROS 时 0 失败 2 skipped
- [x] Step 2 干净 shell `00_selftest.sh`（完整构建+测试）：框架 483/0/0/0，扩展 265/0/0/0，场地 34 passed，自测通过
- [x] Step 3 无界面冒烟：mapping 体检 8/8、patrol 体检 11/11，launch 退出码 0，零残留；
      仿真运行期间真实跑了 `06_monitor.sh pose`（位姿=dock、速度一行）与 `03_record_bag.sh`（`--topics`、核对通过、无 deprecation 警告）
- [x] Step 4 UTF-8 locale 下 `04_drive.sh auto` 的真实报错路径：`[FAIL] 仿真/运行环境没在跑（需要匹配 gz sim）`，退出码 1，无 `unbound variable`
- [x] Step 5 独立评审：无 Critical；Important 两条（台账已补；`standard_args` 笔误静默跳过 → `595f20a`）；Minor 处理后：`test_engine.py` 拆回 480 行（`0e53726`）、测试固定 `/bin/bash`（`25e6796`）、`odom_snapshot` 的 `-0°`（`35866fb`）
- [x] Step 6 计划 91 项全勾（`21a11ea`）、migration.md 已写、记忆已更新

## 待处理 / 待定

- 冒烟里发现：巡检 launch 收尾时 `preflight` 可能在 `finally` 的清理过程中被 SIGINT 打断而打出 Traceback
  （本轮没动过这段代码；驱动脚本一看到“体检通过”就立刻发 SIGINT 才会撞上）。时序实验 `/tmp/big-ros2-review/timing.py` 在跑。
- `odom_snapshot` 真实输出里出现“朝向 -0°”（yaw 是极小的负数）；旧的内嵌实现同样如此。可在收尾的小提交里顺手修并加测试。
- `go2_gait_anim` 收尾时的 Traceback 是扩展包的已知旧问题，不在本轮范围。
- 本轮不动（已在计划里列明）：`PatrolEngine` 的 `site` 参数、适配包 `robots.yaml`、旧仓库操作文档迁移、
  适配包与 site 仓库的遗留问题、第二次出现的重复。

## 决策记录

- 2026-12-20 规划文件放项目根目录；不提交。
- 2026-12-20 第二轮：在 main 上逐任务原子提交（用户规则：默认直接在 main 上改并提交，不建分支）；
  内联执行而非子代理逐任务执行（任务通过共享测试文件与 package.xml 紧密耦合），最后派独立评审。

## 遇到的错误

见 `progress.md` 的“踩到的坑”两张表。
