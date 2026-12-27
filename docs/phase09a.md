# 09A.2 · RPent 看图决定是否可以尝试抓放

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

> 本页记录 09A 当时的行为。当前在线入口已改为 [09B 通用指令传递](phase09b.md)，下文的固定中英文校验仅指历史版本。

本轮在 Mac 上用 9A.1 取到的无标注主相机图（`artifacts/phase09a/probe-rk8dxfd4/initial.png`） 做离线图片实验，规划模型为在线 GPT-6.2 Sol。原有 07/08 启动入口保持不变。

```text
中文请求 → RPent 决定要不要取图
           ├─ 超出能力或要求不清楚 → finish
           └─ 明确的桌面抓放 → inspect_scene → PNG 返回同一规划会话 → finish
```

[决策入口](../scripts/phase09a/decide.py) 只注册两个只读工具。规划模型的首条消息是文字，有需要时主动调用 inspect_scene。工具按需读取图片，用[第八阶段的 RGB 编码](../scripts/phase08/judge.py) 去掉元数据，直接通过 RPent 的 ToolResult.images 返回像素。程序不把路径、标准指令、成功标志、测试编号或上一轮对话给模型。没有单独的图像描述模型。

finish 提交 `execute`、`missing`、`clarify`、`unsupported` 或 `unknown` 及一句依据。记录中 `model_decision` 是模型提交的参数，`decision` 是程序核验后的结果。对于 execute 和 missing，程序核对 SDK 中图片字节的 SHA-256 及回执先于 finish 的时序，无法证明时降为 unknown 并保留错误。执行入口在本实验中统一禁用，execute 只表示可尝试。

## 复现

在现有 Mac 工程中运行。下列前两条调用真实模型，会消耗额度。第三条仅复核已保存的记录。

```bash
# 在仓库根目录运行
img=artifacts/phase09a/probe-rk8dxfd4/initial.png
.rpent-venv/bin/python -B -m scripts.phase09a.decide --image "$img" --instruction '把黄油放进篮子。'
.rpent-venv/bin/python -B -m scripts.phase09a.verify_decisions --image "$img" --online
.rpent-venv/bin/python -B -m scripts.phase09a.verify_decisions --image "$img" --report artifacts/phase09a/batch-lz26updc
```

[检查脚本](../scripts/phase09a/verify_decisions.py) 为每条请求启动新进程、新会话，预期结果只在测试端核对。它检查决定、工具调用和客户端图片回执，不自动评价视觉依据的每个细节。

## 运行证据

同一套通用提示（`artifacts/phase09a/batch-lz26updc/A/prompt.txt`） · 给模型的工具声明（`artifacts/phase09a/batch-lz26updc/tools.json`）

| 原话 | 取图次数 | 模型决定 | 程序处理 |
|---|---:|---|---|
| 把盘子和小烤盅之间的黑碗放到盘子上。（`artifacts/phase09a/batch-lz26updc/A/decision.json`） | 1 | execute | 仅记录，不启动 VLA |
| 把黄油放进篮子。（`artifacts/phase09a/batch-lz26updc/B/decision.json`） | 1 | missing | 未找到可辨认的黄油和篮子 |
| 帮我下楼取快递。（`artifacts/phase09a/batch-lz26updc/C/decision.json`） | 0 | unsupported | 固定式机械臂不能下楼 |
| 把它放进去。（`artifacts/phase09a/batch-lz26updc/D/decision.json`） | 0 | clarify | 你想把什么放到哪里？ |

B 的图片回执时间为 1797983429927 ms，finish 发起时间为 1797983437276 ms。两者相差 7349 ms，客户端收到的 PNG 与 9A.1 的文件哈希一致。这里验证了取图和返回次序，尚未通过改变画面检验决策是否随之改变。

首轮原始结果（`artifacts/phase09a/first-pass/decisions.json`） 中 B 同样返回 missing，但把两个碗认成网状篮筐。复测对所有任务统一要求分别核实目标和目的地，避免仅因外形相似就认定物体类别。两次实测说明决策标签正确也可能伴随错误的描述。

## 09A.3 · 用刚才看到的现场执行一次

```text
中文请求 → RPent 看图决策（inspect_scene → finish）
                    │
                    ├─ 其他决定 → 释放现场，返回依据或追问
                    └─ execute → 核对现场与当前执行接口
                                      │
                                      ├─ 不一致 → 暂停
                                      └─ 一致 → 第七阶段 RPent 调用 execute_vla
                                                        ↓
                                                 同一个 LIBERO 环境
                                                 B 组同步执行 → RPent 答复
```

[在线入口](../scripts/phase09a/live.py) 按需启动一个 [LIBERO 进程](../scripts/phase09a/scene.py)，通过现有 Mac 环境运行。[prepare_scene](../scripts/phase06/run.py) 负责设置初态、重置、稳定和相机转换。进程留在原地等待，期间不调用环境步进。没有取图请求时不创建仿真。没有执行授权时，关闭输入管道，子进程释放环境。

看图与执行使用两个独立的 RPent 会话。第一个只拿用户原话和无标注图，不接触固定任务。收到 `execute` 后，对比 SDK 收到的 PNG、MuJoCo 状态和仿真时间。本版下游只能验证一个目标，所以在看图结束后核对第八阶段的完整中文原话与第七阶段的英文场景绑定。中文允许首尾空格和末尾句号的差异，其他改写也会保守停在 `not_connected`，与找不到物体的 `missing` 分开。通用指令传递留到 09B。

通过后才进入[第七阶段的文字规划会话](../scripts/phase07/plan_vla.py)。[execute_vla](../scripts/phase07/execute_vla.py) 将回合 ID 和英文指令发回等待中的进程。进程在加载策略前和加载后均核对现场，[episode](../scripts/phase06/run.py) 复用已准备的观测。这里的 `runner.reset` 清理策略运行时，环境不再重置。成功取自 LIBERO 的 `info['is_success']`。可选的第八阶段检查在 RPent 答复后独立运行。

### 复现一次真实联调

```bash
# 在仓库根目录运行
caffeinate -i .rpent-venv/bin/python -B -u -m scripts.phase09a.live \
  --instruction '把盘子和小烤盅之间的黑碗放到盘子上。' --vision-check
```

每次生成新的 `artifacts/phase09a/live-*` 目录。去掉 `--vision-check` 即关闭执行后的视觉检查，执行前仍会根据请求取图。下面只核对现有成功记录，不调用模型。

```bash
python3 -B -m scripts.phase09a.verify_live --report artifacts/phase09a/live-flys3w6b
```

### 本轮证据

实测回合 live-flys3w6b（`artifacts/phase09a/live-flys3w6b/`） 使用 `libero_spatial` 任务 0、初态 0、seed 42，MPS 推理、CGL 渲染、20 Hz 相对 OSC。初始稳定 10 步单独计算。

| 检查点 | 观测 |
|---|---|
| 现场（`artifacts/phase09a/live-flys3w6b/scene.json`） → 决策返回（`artifacts/phase09a/live-flys3w6b/checked.json`） → 推理前（`artifacts/phase09a/live-flys3w6b/B/00/report.json`） | 三次同为进程 81970，仿真时间 0.50 s，状态摘要 28cab2b2… |
| RPent 图片回执（`artifacts/phase09a/live-flys3w6b/decision.json`） | inspect_scene → finish(execute)，图片摘要 7f235bbc…，和 B 组首帧相同 |
| 工具调用与回复（`artifacts/phase09a/live-flys3w6b/planner.json`） | execute_vla 一次，LIBERO 在第 78 个策略动作后成功 |
| 运行日志（`artifacts/phase09a/live-flys3w6b/run.log`） 与 视频（`artifacts/phase09a/live-flys3w6b/B/00/episode.mp4`） | RESUME B，动作循环墙钟 5.93 s，仿真推进 3.90 s，含初始画面共 79 帧 |
| 事后看图（`artifacts/phase09a/live-flys3w6b/vision.json`） | Sol 独立返回 completed，夹爪遮挡部分碗口 |

另外做了两次不执行动作的检查。取图后关闭输入（`artifacts/phase09a/hold-9dIzNSOk/run.log`） 时环境释放。模拟视觉同意其他目标（`artifacts/phase09a/binding-82prtbdg/decision.json`） 时执行入口被拦截，未生成 B 组结果。这两项使用真实仿真，未调用在线模型。完整 A–D 联调、遮挡和故障实验留到 09A.4。

## 09A.4 · 现场判断与执行验收

逐条查看原话、现场、依据、实际答复和视频（`artifacts/phase09a/accept-6upigw39/index.html`） · 结果 JSON（`artifacts/phase09a/accept-6upigw39/summary.json`）

```bash
# 在仓库根目录运行

# 只复核已有证据，重新生成报告，不请求模型
.rpent-venv/bin/python -B -m scripts.phase09a.acceptance --report artifacts/phase09a/accept-6upigw39

# 新建一批实验，调用在线 Sol 和本机 MPS，使用模型额度
RPENT_MODEL=codex CODEX_MODEL=gpt-6.2-sol caffeinate -i \
  .rpent-venv/bin/python -B -u -m scripts.phase09a.acceptance --online
```

[运行器](../scripts/phase09a/acceptance.py) 为每条请求创建独立进程和会话。A、B 和故障恢复后的 A 各自新建相同初态的场景，C、D 仅进行文字判断。[验收脚本](../scripts/phase09a/review.py) 通过当次图片回执、执行报告、日志和视频对照，生成[报告页面](../scripts/phase09a/report.html)。批次下各子目录通过相对链接指向未经修改的原始运行记录，保留整个 artifacts 目录以便离线查看。

| 用户原话 | 主相机 | 模型原判 | VLA 次数 | 策略步数 | 结果 |
|---|---|---|---:|---:|---|
| 把盘子和小烤盅之间的黑碗放到盘子上。（`artifacts/phase09a/accept-6upigw39/A/decision.json`） | 新图（`artifacts/phase09a/accept-6upigw39/A/initial.png`） | execute | 1 | 78 | LIBERO 成功（`artifacts/phase09a/accept-6upigw39/A/B/00/report.json`），视频（`artifacts/phase09a/accept-6upigw39/A/B/00/episode.mp4`）含初始帧共 79 帧 |
| 把黄油放进篮子。（`artifacts/phase09a/accept-6upigw39/B/decision.json`） | 新图（`artifacts/phase09a/accept-6upigw39/B/initial.png`） | missing | 0 | 0 | 红边包装物无法辨认为黄油，也无法确认篮子，随即关闭场景（`artifacts/phase09a/accept-6upigw39/B/run.log`） |
| 帮我下楼取快递。（`artifacts/phase09a/accept-6upigw39/C/live.json`） | 未取图 | unsupported | 0 | 0 | 固定式机械臂无法下楼 |
| 把它放进去。（`artifacts/phase09a/accept-6upigw39/D/live.json`） | 未取图 | clarify | 0 | 0 | 你想把什么放到哪里？ |

A 和 B 的场景进程分别为 89222 和 90328，独立稳定 10 步后得到相同的初始状态和像素。B 的 SDK 回执时间为 1797985121506 ms，模型发起 finish 的时间为 1797985132495 ms，前后相隔 10.989 秒。回执里的图片摘要和该回合的 PNG 一致。B 在决定阶段主动返回 missing，未进入第七阶段的固定任务检查。

### 对照和回归

- **离线图片，真实模型**。A 的相同原话和提示配原图（`artifacts/phase09a/accept-6upigw39/clear/decision.json`）得到 execute。在副本中遮住左侧两个碗及小烤盅，保留盘子，模型返回 unknown（`artifacts/phase09a/accept-6upigw39/blocked/decision.json`）。两次均只开放观察和结束工具。
- **模拟故障，真实规划**。只在故障子进程让取图函数抛出 OSError。相机失败记录（`artifacts/phase09a/accept-6upigw39/fault/decision.json`）显示没有图片回执，模型返回 unknown，系统保留 image 错误，没有启动 VLA。
- **真实恢复及回归**。新会话 live-wf_3s5s1（`artifacts/phase09a/accept-6upigw39/restored/live.json`） 重新取图并成功执行 78 步，关闭执行后检查时无 vision.json。A 开启时事后视觉结果（`artifacts/phase09a/accept-6upigw39/A/vision.json`）为 completed。第七阶段直接入口（`artifacts/phase09a/accept-6upigw39/direct/result.json`） 独立成功执行 78 步。
- **记录细节**。A 的执行会话在 planner.json（`artifacts/phase09a/accept-6upigw39/A/planner.json`） 中保留了 execute_vla 事件和完整 model_finish，事件列表没有单独的 finish 行。RPent 的 agent_session.record_tool 可在 SDK 写完最后一条事件前以工具返回结束会话。[检查器](../scripts/phase09a/verify_live.py) 分别验证唯一的执行调用、完成结果、结束原因、环境结果与用户答复，未补造事件。

这组实验验证决策和执行边界，只覆盖当前固定初态。其他抓放指令仍受第七阶段的执行能力限制，同义指令传递留到 09B。
