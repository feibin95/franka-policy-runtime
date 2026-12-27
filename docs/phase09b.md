# 09B · 同一个 execute_vla，换句话能换抓取目标吗？

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

打开实测对照页（`artifacts/phase09b/paired-SfgjiMlb/index.html`） · 逐项配对核验（`artifacts/phase09b/paired-SfgjiMlb/review.json`） · 09A 四项回归（`artifacts/phase09b/paired-SfgjiMlb/09a-regression.json`）

**指令能换，抓取只成功了一项。** 同一初态下，SmolVLA 收到了两种不同的单物体目标，首个动作也发生变化。奶油奶酪盒成功入篮。黄油没有被抓起。只测了这一对，无法估计总体成功率，也没有证据说明黄油失败的唯一原因。

## 先看语言从哪里来

```text
启动参数选场景和初态 → LIBERO 稳定后暂停，提供主相机图
                                      ↓
中文请求 → RPent 看图决定 → 允许尝试 → RPent 调用 execute_vla(instruction)
                                             ↓
                         System 1 · 同步 B 组 → SmolVLA → OSC
                                             ↓
                         LIBERO 逐步状态 → 单目标判据 → 停止并反馈
```

- [live.py](../scripts/phase09a/live.py) 的 LiveScene 只按启动参数准备现场。[scene.py](../scripts/phase09a/scene.py) 在稳定后、看图后和策略开始前核对现场。请求之间使用独立进程和规划会话。每次重新初始化策略、队列和采样器。一个回合内从取图到动作不再重置仿真。
- [plan_vla.py](../scripts/phase07/plan_vla.py) 的 LIVE_PROMPT 只要求保留原请求的物体、限定和目的地。场景名、总任务英文和评分目标都不进入规划提示。未通过看图决策时不会创建执行会话。
- [execute_vla.py](../scripts/phase07/execute_vla.py) 的 VlaToolkit 只允许一次调用，空指令停止。[run.py](../scripts/phase06/run.py) 的 episode 将实参传给每次推理，Driver 在模型实际使用的语言张量上按有效掩码取 token。新路径不回退到环境指令。原阶段 06 独立基线和 07 固定任务入口保持原行为。
- [metrics.py](../scripts/phase09b/metrics.py) 的 BasketMetrics 在环境每步完成后读状态。实验参数 `--score-target` 只选取评分对象，允许达标后停止。它不生成指令、不参与模型输入或动作生成。测试者需要把评分对象配对正确，当前系统没有自动核对任意自然语言与评分条件是否等价的能力。

## 真实配对

| 请求 | 现场判断 / VLA 次数 | 工具实参与模型解码（末尾另有换行） | 首次抓起 | 最终位置 | 停止与 LIBERO 总判定 |
| --- | --- | --- | --- | --- | --- |
| T0 黄油（`artifacts/phase09b/live-ndl4a12c/decision.json`） | 黑碗现场，missing / 0 | 无 | 无 | 未执行 | 看图后结束，未评分 |
| T1 黄油（`artifacts/phase09b/live-_ghqqs0r/B/00/episode.mp4`） | 双物体，execute / 1 | pick up the butter and place it in the basket | 两件均未明确抓起 | 两件在篮外 | 280 步耗尽，false |
| T2 奶油奶酪盒（`artifacts/phase09b/live-j57dse8w/B/00/episode.mp4`） | 双物体，execute / 1 | pick up the cream cheese box and place it in the basket | 第 62 步奶油奶酪盒 | 奶油奶酪盒在篮内，黄油在篮外 | 第 141 步实验程序停止，false |

黑碗初帧（`artifacts/phase09b/live-ndl4a12c/initial.png`） · T1 初帧（`artifacts/phase09b/live-_ghqqs0r/initial.png`） · T2 初帧（`artifacts/phase09b/live-j57dse8w/initial.png`）

按本地任务名查询到 libero_10 的任务编号 **1**，初态编号 **0**，seed 42。稳定 10 步后，两件物品均在篮外，未接触夹爪。T1、T2 的初始物理状态、两路相机、8 维状态、处理后的首帧张量和前 15 块采样噪声均一致。看图使用同一主相机的 900 × 900 原生渲染，策略仍用 360 × 360 双相机。

GPT-6.2 Sol 负责看图和工具调用。SmolVLA 使用本机缓存的 lerobot/smolvla_libero，revision `1611e7bf8e0769ca05e39c7604fdee32a96dd82d`，LeRobot 0.7.1，MPS，B 组相对 OSC 20 Hz，每次预测 50 步、执行窗口 10 步。T1 的 28 个推理块均为 11 个有效 token，T2 的 15 个块均为 13 个。首条七维动作的最大分量绝对差为 0.0270。两回合停止后队列和在途请求均为零。

### 如何判断抓起、入篮和停止

- 抓起要求双指抓握且比初始位置抬高至少 3 cm。T1 没有触碰黄油，只在第 117 步接触奶油奶酪盒，后者最高抬升约 7.7 mm，未检出双指抓握。视频中可见牛奶盒被碰倒。没有出现两轮均抓起同一件的情形，未追加直调对照。
- 读取原任务两个独立的 In 条件。实验要求指定物在篮内、与夹爪脱离、另一件在篮外，同时线速度不超过 0.03 m/s、角速度不超过 0.5 rad/s，连续保持 5 步。T2 第 127 步脱离夹爪，第 130 步首次检测到入篮，第 137 至 141 步稳定。没有继续发下一步，也没有验证更长时间的保持。
- 原始环境要求两件同时入篮。原生标志保存在 B/00/report.json 的 success，单目标另存 target_success。result.json 分别记录 environment_success 和 success。第八阶段视觉复核只用于黑碗，另外两项均记录 not_adapted。
- T2 原答复（`artifacts/phase09b/live-j57dse8w/live.json`）混淆了单目标和总任务。现已将总判定仅留在日志里，规划器只接收当前目标的执行结论。修正后用真实 Sol 和原执行记录回放了 T1（`artifacts/phase09b/paired-SfgjiMlb/T1-feedback-replay.json`） 与 T2（`artifacts/phase09b/paired-SfgjiMlb/T2-feedback-replay.json`） 的答复，未重新驱动机械臂。原始回复保留。

## 复现

在仓库根目录使用已配置的本地缓存和 Codex 登录。前两条只读历史结果或运行独立单元测试，不请求在线模型。

```bash
# 在仓库根目录运行
.rpent-venv/bin/python -B -m scripts.phase09b.review artifacts/phase09b/paired-SfgjiMlb
python3 -B -m unittest scripts.phase09b.test_metrics

# 只在模型输入边界核实语言，不发动作。依赖 9B.1 保存的本机观测
.rpent-venv/bin/python -B -m scripts.phase09b.probe_input

# 同一初态，先只看图和初始物理记录，不运行规划或策略
pair=LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket
.rpent-venv/bin/python -B -m scripts.phase09a.live --preview --suite libero_10 \
  --task-name "$pair" --score-target butter --initial-state 0 --inspection-size 900

# 真实 T0、T1、T2。每次创建新的 paired-* 目录，自动核对并写 review.json
caffeinate -i scripts/phase09b/pair.sh

# 09A 四项。准备现场和执行都经过同一个在线入口
export RPENT_MODEL=codex CODEX_MODEL=gpt-6.2-sol
for text in '把盘子和小烤盅之间的黑碗放到盘子上。' '把黄油放进篮子。' '帮我下楼取快递。' '把它放进去。'; do
  .rpent-venv/bin/python -B -m scripts.phase09a.live --instruction "$text" --vision-check
done

# 原始独立 B 组
scripts/phase06/mac.sh --group B --ids 0 --output "$(mktemp -d "$PWD/artifacts/phase09b/baseline-XXXXXXXX")"
```

[配对脚本](../scripts/phase09b/pair.sh) 会继续记录未成功的回合。某项 exit=1 时核对该项日志和 live.json。最后的 [review.py](../scripts/phase09b/review.py) 检查证据与可比性，正常退出不等于机器人完成了所有任务。对照页是本次实测快照。

### 回归和调试记录

- 09A 黑碗请求 1 次，79 步，原生成功，独立视觉判定 completed。黄油缺物、下楼取快递、指代不明依次返回 missing、unsupported、clarify，后三项均零调用。原始 B 组 78 步成功。
- 离线探针（`artifacts/phase09b/probe-kuxfbi18/inputs.json`） 核对工具交接、有效 token，策略动作 0。还检查了缺参、空白和重复请求。4 项物体判据单测和 6 项阶段 06 比较测试通过。
- 首次黑碗回归中，英文含 small ramekin，环境成功但文字等值检查拦截了确认。已修正并独立重测。1080 像素尝试时 SDK 日志没有完整图像回执，三项均暂停且零动作，保留在本批 receipt1080 日志指向的原始目录。统一改用 900 后三项回执全部核对成功。

## 本轮文件

| 范围 | 文件 |
| --- | --- |
| 语言输入、取样与停止 | [phase06/run.py](../scripts/phase06/run.py) |
| RPent 规划和技能结果 | [plan_vla.py](../scripts/phase07/plan_vla.py)、[execute_vla.py](../scripts/phase07/execute_vla.py) |
| 现场准备与回归 | [live.py](../scripts/phase09a/live.py)、[scene.py](../scripts/phase09a/scene.py)、[verify_live.py](../scripts/phase09a/verify_live.py) |
| 离线输入与物理判据 | [probe_input.py](../scripts/phase09b/probe_input.py)、[metrics.py](../scripts/phase09b/metrics.py)、[test_metrics.py](../scripts/phase09b/test_metrics.py) |
| 配对运行与核验 | [pair.sh](../scripts/phase09b/pair.sh)、[review.py](../scripts/phase09b/review.py) |
| 说明 | [README](../README.md)、[09A 历史版本说明](phase09a.md)、本页 |

本次独立产物位于 paired-SfgjiMlb（`artifacts/phase09b/paired-SfgjiMlb/index.html`） 和该目录日志指向的各回合目录。答复复验使用这份一次性回放程序（`artifacts/phase09b/paired-SfgjiMlb/feedback_replay.py`），读取之前两次实测的报告，只在文本完全一致时返回历史结果。未修改权重、控制器、调度参数或原始环境判据。
