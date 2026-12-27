# 阶段 08 · 让模型看图检查黑碗有没有放好

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

任务是「把盘子和小烤盅之间的黑碗放到盘子上」。沿用[阶段 07](phase07.md) 的 Mac 环境、RPent、SmolVLA 和 LIBERO。视觉判断只做对照，不控制动作、触发重试或改变任务结果。下面的路径指向本机被 Git 忽略的实验产物。

## 8.4　真实联调

```bash
# 在仓库根目录运行
RPENT_MODEL=codex CODEX_MODEL=gpt-6.2-sol caffeinate -i \
  .rpent-venv/bin/python -B -m scripts.phase07.plan_vla \
  --instruction '把盘子和小烤盅之间的黑碗放到盘子上。' --vision-check
```

去掉 `--vision-check` 就是原版，仍写入 `artifacts/phase07/rpent-*/`。开启后每次使用新的 `artifacts/phase08/rpent-*/` 目录。在线运行会使用模型额度。

```text
中文指令 → RPent → execute_vla → System 1 同步 B 组 → LIBERO
                                                    ↓
                                  保存初帧、末帧和环境判据
                                                    ↓
                                  RPent 落盘并输出原有答复
                                                    ↓  仅当开关打开且有有效回合
                                  独立视觉会话 → vision.json
```

1. [仿真入口](../scripts/phase06/run.py) 已在环境稳定后保存主相机 `main.png`，最后一次有效步进后保存 `last.png`，此时尚未重置。
2. [规划入口](../scripts/phase07/plan_vla.py) 先保存 `planner.json`，确定返回码并输出原答复。有效的成功、步数耗尽和正常终止回合都允许检查。没有启动技能、未执行任何步、被取消或执行报错时跳过。
3. [视觉函数](../scripts/phase08/judge.py) 在独立临时会话中仅接收任务和两张图片的像素。回合 ID、步号和图像哈希只在本机记录。原回复先输出，命令会等待视觉检查完成后退出。调用失败及解析错误写入 `error`，不计为模型的 `unknown`。

### 实测回合 `rpent-401_nynx`

| 第 0 步 | 第 78 步 |
|---|---|
| 初始主相机（`artifacts/phase08/rpent-401_nynx/B/00/main.png`） | 最后一次步进（`artifacts/phase08/rpent-401_nynx/B/00/last.png`） |

- 执行日志（`artifacts/phase08/rpent-401_nynx/run.log`） 记录一次 `execute_vla`。初态 0，任务 0，种子 42。环境报告（`artifacts/phase08/rpent-401_nynx/B/00/report.json`） 在第 78 步确认成功。仿真时间 3.90 秒，动作循环墙钟时间 6.11 秒。双相机视频（`artifacts/phase08/rpent-401_nynx/B/00/episode.mp4`） 共 79 帧，含初帧。
- RPent 原答复（`artifacts/phase08/rpent-401_nynx/planner.json`） 为「成功将盘子与小烤盅之间的黑碗放到盘子上，仿真验证通过。回合 ID rpent-401_nynx，实际 78 步。」
- 独立视觉记录（`artifacts/phase08/rpent-401_nynx/vision.json`） 返回 `completed`，用时 11.057 秒。原文为「目标黑碗已位于盘子内，夹爪在黑碗上方，部分遮挡碗口。」
- 事后动作回放（`artifacts/phase08/rpent-401_nynx/replay-check.json`） 核实初末帧像素与环境结果一致，水平中心距 9.20 mm。此距离没有发给模型。

## 8.1 至 8.3　复查三组离线图片

```bash
# 在仓库根目录运行
# 仅对照已保存的真实回复，无需模型或仿真
.rpent-venv/bin/python -B -m scripts.phase08.compare \
  --samples artifacts/phase08/samples-mjhiz7lw --blind artifacts/phase08/blind-jgi9m_yg

# 可选。用历史动作在本机回放并重新导出图片，不调用模型
"${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}" -B scripts/phase08/prepare_samples.py

# 可选。对已保存的三组图片重新发起三次在线视觉调用
.rpent-venv/bin/python -B -m scripts.phase08.judge --samples artifacts/phase08/samples-mjhiz7lw
```

每次都会打印新的 `OUTPUT`。重新评测时将对应目录传给 `--samples` 和 `--blind`。先保存盲测原文，再核对图片哈希、步号、环境与回放结果。未对齐的样本不参与判对或判错。

图文对照页（`artifacts/phase08/compare-97t_id8p/index.html`） · 逐例 JSON（`artifacts/phase08/compare-97t_id8p/comparison.json`） · 固定提示（`artifacts/phase08/blind-jgi9m_yg/prompt.txt`）

一步测试和 B/05 的判断与环境一致。C/05 被误报完成。B/05 和 C/05 都接触了盘子，水平中心距分别为 15.85 和 37.74 mm。当前任务的 `On` 判据还要求碗中心不低于盘子中心，水平中心距小于 30 mm。单个视角难以精确核实这项距离。三个样本只验证流程，不推算总体准确率。

## 回归与故障注入

```bash
# 只检查本次真实回合的日志、视频帧数、图片哈希和原始回答，不调用模型
.rpent-venv/bin/python -B -m scripts.phase08.verify_live --report artifacts/phase08/rpent-401_nynx

# 可选。四次真实规划请求，前两次会运行仿真。仅替换视觉调用以统计次数或模拟超时
for case_name in timeout off reject reject-on; do
  caffeinate -i .rpent-venv/bin/python -B -m scripts.phase08.verify_live --online "$case_name"
done
```

| 场景 | 实测结果 | 记录 |
|---|---|---|
| 模拟视觉超时 | 真实 B 组第 78 步成功，视觉调用一次并记录 TimeoutError，原回复保留，退出码 0 | 错误（`artifacts/phase08/rpent-ckhrpmjr/vision.json`） · 原回复（`artifacts/phase08/rpent-ckhrpmjr/planner.json`） |
| 默认关闭 | 第 78 步成功，视觉调用 0 次，无视觉文件 | 关闭测试（`artifacts/phase08/regression-jugiUdjh/off.log`） |
| 红色积木请求，关闭 | 拒绝，未启动机械臂，视觉调用 0 次 | 原回复（`artifacts/phase07/rpent-lyot77k6/planner.json`） |
| 红色积木请求，开启 | 拒绝，未启动机械臂，视觉调用 0 次 | 原回复（`artifacts/phase08/rpent-1dq8dwff/planner.json`） |

原有四组验收记录复查（`artifacts/phase08/regression-jugiUdjh/previous.log`） 全部通过。上述回归复用[阶段 07 的验收函数](../scripts/phase07/verify_vla.py)。不支持的请求以退出码 1 结束，测试程序确认正确拒绝后返回 0。
