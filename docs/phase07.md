# 阶段 07 · 让 RPent 用一句中文调用 SmolVLA

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

在现有 Mac 环境运行。依赖[阶段 06 的 MPS 权重和 LIBERO](phase06.md)、[RPent 环境和 Codex 登录](rpent.md)。视频验收用到 `ffprobe`。下面的在线命令会使用模型额度。

```bash
# 在仓库根目录运行
RPENT_MODEL=codex CODEX_MODEL=gpt-6.2-sol caffeinate -i \
  .rpent-venv/bin/python -B -m scripts.phase07.plan_vla \
  --instruction '把盘子和小烤盅之间的黑碗放到盘子上。'
```

默认使用初态 0、种子 42、上限 280 步。追加 `--steps 1` 可以复现预算耗尽。返回码 0 表示模型与环境均确认成功，未完成或拒绝时返回 1。终端的 `RPENT_REPORT` 指向本次请求目录中的 `planner.json`。

```text
中文请求 → RPent 选择工具 → execute_vla(英文指令) → System 1 同步 B 组
                                                     ↓
中文答复 ← finish ← ToolResult ← LIBERO 成功判定 ← Franka 相对 OSC
```

1. [规划入口](../scripts/phase07/plan_vla.py) 将中文原话与当前场景支持的英文任务描述交给模型。它决定调用技能或直接拒绝。只验证了 `libero_spatial` 任务 0。
2. [技能](../scripts/phase07/execute_vla.py) 每个请求最多启动一次 B 组。新请求使用独立目录和独立进程，模型、队列与环境重新初始化。请求被拒绝时没有仿真回合。
3. [执行入口](../scripts/phase06/run.py) 只接受与环境匹配的原始英文指令。每一步读取 `info['is_success']`。成功需要本回合的执行证据及规划模型确认，单独调用 `finish` 无法通过验收。

## 四项验收

```bash
# 顺序发起四次真实 Sol 请求。预计运行三个仿真回合。
caffeinate -i .rpent-venv/bin/python -B -m scripts.phase07.verify_vla --online

# 只核对本机已有记录，不调用模型
.rpent-venv/bin/python -B -m scripts.phase07.verify_vla --reports \
  artifacts/phase07/rpent-nr_eubig artifacts/phase07/rpent-nblhjlgg \
  artifacts/phase07/rpent-3a3kjbqf artifacts/phase07/rpent-hodsey5_
```

| 场景与本机记录 | 技能调用 | LIBERO | Sol 的结论 |
|---|---:|---|---|
| 正常请求（`artifacts/phase07/rpent-nr_eubig/planner.json`） | 1 | 78 步成功 | 成功 |
| 同一句话，预算 1 步（`artifacts/phase07/rpent-nblhjlgg/planner.json`） | 1 | 1 步，`exhausted`，`success=false` | 执行失败 |
| 把红色积木放进抽屉（`artifacts/phase07/rpent-3a3kjbqf/planner.json`） | 0 | 未启动 | 不支持 |
| 恢复 280 步，重复原话（`artifacts/phase07/rpent-hodsey5_/planner.json`） | 1 | 新回合 78 步成功 | 成功 |

在同一请求目录下对照 模型选的工具与参数（`artifacts/phase07/rpent-hodsey5_/planner.json`）、System 1 日志（`artifacts/phase07/rpent-hodsey5_/run.log`）、环境报告（`artifacts/phase07/rpent-hodsey5_/B/00/report.json`） 和双相机视频（`artifacts/phase07/rpent-hodsey5_/B/00/episode.mp4`）。视频含初始帧，所以 78 步对应 79 帧。每轮结论记录在 `model_finish`，用 `planner_calls` 核对运动工具调用。

另做了一次同一请求内的重复调用测试（`artifacts/phase07/check-sol-kH9NIQxz/duplicate/duplicate-check.json`）。手动向同一个真实 Toolkit 连续提交两次相同参数，第一次运行真实仿真至 1 步耗尽，第二次被拒绝，原文件未改动。该项跳过规划模型。

## 回归

阶段 06 直接运行 B 组仍在 78 步成功。单轴用 `pixi run --locked verify-goals --goals 0.12 0.03` 验证两次到位，另用离线规划回复（`artifacts/phase07/check-sol-kH9NIQxz/axis-rpent.log`）验证 RPent 到真实 ROS 2 仿真的链路。单轴退出时 `pal_statistics` 线程在硬件关闭后报告上下文失效，两条命令均返回 0。运行材料保存在本机被 Git 忽略的 `artifacts/`。
