# 导航试次：录制 → triage → replay 现行 runbook

> 最后核验：2026-12-07。本文替代 [`测试体系/`](测试体系/) 里“`bag_analyze.py` 未实现（P1-1）”
> 等过期描述；测试体系正文尚未逐页改写，以本文为准。
>
> 适用分支：`F1` + `navigation` 的 **`hmj`** 线（`real_test` 同步有工具）。
> `main` 尚未合并这些工具与本文；合并后本节删除。

## 0. 先决条件

| 项 | 要求 |
|---|---|
| 仓 | 完整 clone `F1` 并 `--recurse-submodules`；`navigation` 在 `hmj` |
| 地图 | 仓内 `navigation/planning/humanoid_sim/maps/robot_lab_20261030.pgm/.yaml`（已跟踪） |
| triage 依赖 | Python 3 + `Pillow`（读 pgm）；`bag_analyze.py` 在 `navigation/tools/` |
| replay 依赖 | `rclpy` + nav2（`nav2_bringup`）、`ros2 bag`；在 WSL 或 81 上跑 |
| 真机录制 | `run_nav_real.sh` 栈已起、小脑 `aimrt_main` 已起 |

工具入口：

- triage：`navigation/tools/triage/nav_triage.py`（说明见同目录 `README.md` / `SKILL.md`）
- 离线指标：`navigation/tools/bag_analyze.py`
- 回放：`navigation/tools/nav_replay.py`

## 1. 录制

```bash
cd <F1>
# A. 显式 label（推荐给要归档/对照的腿）
scripts/record_nav_trial.sh T3_goal_01 -- 2.0 0.0

# B. 顺带录包（label 自动 auto_<HHMMSS>）
scripts/send_nav_goal_real.sh --record 1.0 0.0
```

**落点**：`<F1>/reports/nav_test_record/<YYYYMMDD>_<HHMMSS>_<label>/`，内含

```
bag/              ros2 bag（sqlite3）
recorder.log
qos_override.yaml
pre_snapshot.txt
bag_info.txt      # 末尾有 /cmd_vel 帧数质检；0/缺失 → INVALID-RECORD
notes.md
```

并在 `<F1>/reports/nav_test_record/trial_log.csv` 追加一行（`goal_args` 供 triage
自动取目标，人工列留空待填）。`reports/` 已被 gitignore，包不入仓。

注意：

- `ros2 bag record -o` 目标目录不能预建；脚本已处理，不要手工 `mkdir bag`。
- 默认 `--tail 10` 秒；事故余波要看更久用 `--tail <sec>`。
- 人工取消语义：`Ctrl+C` 一次 = 取消导航（CANCEL + safe_stand），录包继续到 tail。

**拉回本机**（包在真机/minipc 上时）：

```bash
cd <F1>
# 默认只拉日志/CSV；带 --bag 才整目录拉 bag
scripts/archive_nav_run.sh --bag Robot_github/F1/reports/nav_test_record/<ts>_<label>/bag <label>
# 产物：F1/reports/nav_pull/<timestamp>_<label>/
```

> `~/bags/minipc_nav_test_record/` 只是旧批次（11-18 等）在 WSL 上的整理副本，
> **不是**录制落点。triage 默认先找 `F1/reports/nav_test_record`，找不到才退它。

## 2. triage（离线、只读、零 ROS）

两遍：脚本算数 → AI/人写 `judgment.json` → 再渲染。

```bash
cd <F1>
python3 navigation/tools/triage/nav_triage.py --list

OUT=/tmp/triage_goalA
python3 navigation/tools/triage/nav_triage.py --only 160608,171816 --out "$OUT"   # ① 骨架
# ② 读 $OUT/metrics.json，写 $OUT/judgment.json（字段见 navigation/tools/triage/judgment.md）
python3 navigation/tools/triage/nav_triage.py --only 160608,171816 --out "$OUT"   # ③ 成页
```

- 包根：默认 `F1/reports/nav_test_record` → `~/bags/minipc_nav_test_record` →
  `./reports/nav_test_record`；`--root` 或 `NAV_TRIAGE_ROOT` 覆盖。
- 底图：默认仓内 robot_lab_20261030；`--map-pgm`（yaml 默认同名）覆盖。
- 只算指标：`--no-render`。
- 输出：`index.html`、`metrics.json`、`judgment.json`（实际生效的那份）。

红线：**数由脚本算、判断只写 judgment**；包目录只读；`classify()` 不改；缺证据写
进 `cannot`；归因落到 L0–L4 任一层即达标。历史页与旧归档的数值口径不要重算。

要留证据，按 `navigation/tools/triage/AUDIT_TEMPLATE.md` 建归档目录
（`README.md` + `index.html` + `metrics/judgment` + `params/` + `runs/` 清单；
原始 bag 不入仓）。

## 3. replay（决策层回放，需 nav2）

```bash
cd <F1>
# 单腿：goal 自动取 trial_log.csv，也可 --goal 覆盖
python3 navigation/tools/nav_replay.py replay \
  reports/nav_test_record/<ts>_<label> --out /tmp/r1

# 参数 A/B：同一轨迹换 yaml
python3 navigation/tools/nav_replay.py replay <trial> --params <yaml> --out /tmp/r2
python3 navigation/tools/nav_replay.py compare <trial> /tmp/r1
```

- 原理：`ros2 bag play --clock` 白名单重放 `/tf /tf_static /odom /odom2map /Odometry`，
  喂 stock `nav2_bringup`（`nav2_real.yaml` + 仓内地图），到 goal 锚点发目标，录
  `/cmd_vel`、`/plan`，再与真机命令侧对比（统计指纹，不做逐帧匹配）。
- 不在真机上跑：WSL/81 起仿真栈即可。
- 限制：真机包无点云 → 回放 costmap 只有 static+inflation；回放预算=源 bag 窗口，
  晚于 EOF 的结果不可信（看 `status` / `bag_eof`）。

## 4. 读结论与归档

- 单腿结论看 `index.html` 的结论卡、归因台阶与 `cannot`；数字出处是 `metrics.json`。
- 归档命名 `YYYY-MM-DD_<topic>/`，结论写回主档（`docs/sim2real/`、`docs/nav/`，
  在工作区文档里），归档只放证据与复现命令。
- 当前示例：`<workspace>/docs/audit/2026-12-02_trial_triage/`（11-18 门点分层审计）。

## 5. 常见问题

| 症状 | 处理 |
|---|---|
| `--list` 找不到试次 | 对短号/完整 label/目录名；确认 `--root` 指到含 `<ts>_<label>/bag` 的目录 |
| `缺 goal` | `trial_log.csv` 该行无 `goal_args`：补日志或换包 |
| `ModuleNotFoundError: PIL` | `pip install Pillow`（只需 triage） |
| `bag_analyze` 读错 yaw | 用 `hmj` 线 v2（10 元组）；旧目录同名文件是 v1 |
| replay 起不来 | 先确认 `ros2`/nav2 可用；在 81 上按 sim 启动纪律起栈 |
| 页面数字与旧页不一致 | 旧页是当时口径；现行以 `metrics.json` 为准，不要手改数字 |