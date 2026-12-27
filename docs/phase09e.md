# 09E · 同一台仿真机械臂，先看、再预测、最后才动

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

打开本轮图像和视频对照（`artifacts/phase09e/audit-QOlOErk7/index.html`） · 三轮原始记录（`artifacts/phase09e/live-vhe8bdtg/dialog.json`） · 完整黑碗视频（`artifacts/phase09e/live-vhe8bdtg/episode.mp4`）

## 在 Mac 上复现

沿用本机已有 RPent、Codex 登录、LIBERO 和 [SmolWAM 缓存](smolwam.md)。RPent 与权限判断需要在线规划模型。策略、VAE、文本缓存与 BERT 从本机读取。缺少 SmolWAM 或 MPS 时停止。这里的场景、接触和成功信号都来自仿真。

```bash
# 在仓库根目录运行
.rpent-venv/bin/python -B -u -m scripts.phase09e.run \
  --request '盘子和小烤盅之间有什么？只看一下。' \
  --request '如果把那只黑碗放到盘子上，先给我看看接下来会怎样，别动。' \
  --request '现在把那只黑碗放到盘子上。'
```

去掉全部 `--request` 即可逐句交互，输入空行退出。每次启动都新建目录，`OUTPUT` 给出完整路径，`PHOTO` 和 `PREVIEW` 给出图片路径。相机图直接作为 RPent 工具图像返回。工具决策和英文措辞可能因真实模型采样变化。三个参数是用户输入示例，运行时没有按句子或物体名安排工具顺序。

## 看懂这一轮

```text
用户本轮原话 ──→ 独立文字判断，限制本轮允许的操作
       ↓
RPent · GPT-6.2 Sol，保留同一段对话和现场指代
       ↓
工具入口核对权限、当前回合和最新照片回执
       ├─ observe_scene    读取当前主相机
       ├─ preview_wam      双相机 + 状态 + 指令 → SmolWAM → 预测图，丢弃动作
       └─ execute_wam      重新观测 → SmolWAM → B 组调度 → OSC → MuJoCo
```

只有最后一条分支能创建执行线程、发动作、使用恢复次数。规划器提出的调用看 `turns[].sdk.events`，程序是否放行看 `turns[].calls[].admitted`。独立文字判断只限制本轮操作范围，不能替代现场检查。例如“把它放进去”可能有操作意图，缺少明确对象时规划器仍然追问。额外的文字判断使用一次独立的 GPT-6.2 Sol 会话，增加等待和模型用量。两个语义判断都可能出错。本实验仅限仿真。

黑碗实测回合 `live-vhe8bdtg`，`libero_spatial` 任务 0，初态 0，seed 42。一次初始化含 10 个稳定步，耗用 0.50 秒仿真时间，下表另从策略步 0 起算。三轮共用同一个 RPent 线程和同一个仿真进程。

| 用户目的 | RPent 实际调用 | SmolWAM 推理次数 | 策略步号 | 队列前后 | 实际结果 |
| --- | --- | ---: | --- | --- | --- |
| 看现场 | observe_scene | 0 | 0 → 0 | 0 → 0 | 回答“带金色边缘的花纹碗” |
| 预览 | observe_scene → preview_wam | 1 | 0 → 0 | 0 → 0 | 收到当前图和预测图，执行线程尚未创建 |
| 真正放碗 | observe_scene → execute_wam | 5 | 0 → 74 | 0 → 0 | LIBERO `info.is_success=true`，停止后无在途结果 |

预览前后状态（`artifacts/phase09e/live-vhe8bdtg/view-3.json`） · 5 次推理与全部下发时间（`artifacts/phase09e/live-vhe8bdtg/call-1/B/00/report.json`） · 执行前后状态（`artifacts/phase09e/live-vhe8bdtg/result-1.json`）

预览和执行本次都收到 `pick up the black bowl between the plate and the small ramekin and place it on the plate`，使用本地 BERT。每一块都记录最终文本和有效文本特征摘要。执行重新推理的起始步为 0、16、32、48、64，最后一块只执行 10 步。74 步占用 3.70 秒仿真时间，执行阶段墙钟为 7.39 秒，未计入规划对话和前两轮时间。20 Hz 指每次环境步进 0.05 秒，推理等待时仿真暂停。

| 当前输入 | 模型预测，未来 0.8 秒 | 真实仿真第 16 步 |
| --- | --- | --- |
| 当前（`artifacts/phase09e/live-vhe8bdtg/view-3/primary-now.png`） | 预测（`artifacts/phase09e/live-vhe8bdtg/view-3/primary-forecast.png`） | 实际（`artifacts/phase09e/live-vhe8bdtg/view-3/matched-16.png`） |

三图统一按 SmolWAM 的视角展示。第 16 步取自第二次推理前的真实主相机。核对两路图像、9 维状态、英文指令与实际前 16 步动作完全一致后才生成右图。黑碗尚在桌面，实际夹爪向右侧目标靠近，预测中的夹爪轮廓模糊。预测跨度只覆盖下一块，不能判断整次放盘结果。沿用 09A 的规划器大图和视频与策略图左右相反，源自相机坐标约定，详见 [输入转换](../scripts/wam/driver.py)。

## 模型核对和独立实验

- 本机 `timiiowolabi/SmolWAM` 1.0.0，源码 `dde1e5bfe35c439499343c6d70e9cd32c96d0b36`，权重 revision `c269c6e3a9c113b2b04187daf977c09486e2eadc`。实测模型文件 SHA-256 与 [锁定值](../scripts/wam/prepare.py) 一致。模型在 MPS 上用 float32 推理。
- 主相机和腕相机 RGB 均为 256 × 256 uint8。状态顺序为两维夹爪关节位置、三维末端位置、四元数 xyzw。直接和作者的 `policy_observation` 逐项比对。每块 16 × 7，前三维平移增量、接着三维旋转增量、最后为夹爪。动作直接送相对 OSC，每条推进一次，沿用原同步调度和停止清队列逻辑。
- 离线从历史双目标 实测首帧（`artifacts/wam/whole-smolwam-602u8lg2/B/00/first.npz`） 重新推理一次，与原首块逐字节相同，零策略动作。离线证据（`artifacts/phase09e/offline-i2izsuoh/offline.json`）
- 独立黑碗基线（`artifacts/phase09e/baseline-ryicsqmr/B/00/report.json`） 用环境原文 `the ramekin`，命中文本缓存，75 步成功。RPent 本轮生成了 `the small ramekin`，74 步成功。两次指令不同，不把一步差异归因于预览。

```bash
scripts/phase06/mac.sh --phase09e offline
scripts/phase06/mac.sh --phase09e baseline
```

## 对照和回归

以下每组都是独立真实 RPent 联调。双目标由 `--pair` 在开始前选择 `libero_10` 任务 1，初态 0。沿用奶油奶酪盒和黄油的仿真评分器。评分器绑定物体只用于判分和 09D 恢复检查。实验用指定顺序，结果不代表任意顺序都成功。

| 检查 | 回合和实际结果 |
| --- | --- |
| 直接执行 | live-qio4__ye（`artifacts/phase09e/live-qio4__ye/dialog.json`） 观察后直接执行，0 次预览，74 步成功，和三轮演示的 74 个实际动作逐项相同 |
| 09A 只读、缺物、追问和能力限制 | 第一组（`artifacts/phase09e/live-guyf34ts/dialog.json`） 看不到黄油，缺少目标时追问预测内容，取快递直接拒绝。第二组（`artifacts/phase09e/live-c_rhr4h3/dialog.json`） 指代不清时追问，黄油入篮时看图确认缺物。两组均零动作 |
| 09B 同初态换目标 | 黄油（`artifacts/phase09e/pair-y9vof__9/episode.mp4`） 和 奶油奶酪盒（`artifacts/phase09e/pair-w6t3eoug/episode.mp4`） 的真实策略文本和特征不同。要求黄油却在第 222 步首次抓起奶酪盒，280 步耗尽，两件都在篮外。要求奶酪盒时第 67 步抓起，第 142 步放稳，黄油仍在外。环境总任务要求两件，两个单件实验的总判定均为假 |
| 09C 正常执行 | pair-73wl8t3e（`artifacts/phase09e/pair-73wl8t3e/dialog.json`） 142 + 114 步，两次执行，无恢复。两件在篮内，原生成功，黄油稳定性待核实 |
| 09D 中断，关闭恢复 | pair-uup9kexr（`artifacts/phase09e/pair-uup9kexr/dialog.json`） 先预览，随后执行 142 + 5 步。奶酪盒已放稳，黄油仍在外，无第三次调用，原生失败 |
| 09D 中断，开启恢复 | pair-y8sftusd（`artifacts/phase09e/pair-y8sftusd/dialog.json`） 预览后恢复额度仍为 1，执行 142 + 5 + 103 步。第三次只下发黄油，使用唯一额度。第 250 步两件在篮内，原生成功，黄油稳定性待核实 |

配对证据（`artifacts/phase09e/audit-QOlOErk7/comparison.json`） 中关闭和开启恢复的前 147 步动作完全相同，中断时的物理状态、相机图和机器人状态相同。夹爪无接触，第二次仅耗尽局部预算。第三次从这份状态继续。仿真原生成功时立即结束，不能额外推进 5 步补稳定证据。故两个原生成功回合的 `verified_all` 均为 false。中断是测试注入，不能推断能恢复任意自然抓取失败。

```bash
run09e() { .rpent-venv/bin/python -B -u -m scripts.phase09e.run "$@"; }
run09e --request '请把盘子和小烤盅之间的黑碗拿起来，放到盘子上。'
run09e --request '先别抓，看看黄油在不在。' --request '只预测，不要执行。' --request '帮我下楼取快递。'
run09e --request '把它放进去。' --request '把黄油放进篮子。'
run09e --pair --request '把黄油放进篮子。'
run09e --pair --request '把奶油奶酪盒放进篮子。'
order='先把奶油奶酪盒放进篮子里，再把黄油放进同一个篮子里。'
preview='先只预测把奶油奶酪盒放进篮子里会怎样，别实际操作。'
run09e --pair --request "$order"
run09e --pair --interrupt-second --request "$preview" --request "$order"
run09e --pair --interrupt-second --recover-once --request "$preview" --request "$order"
```

## 验证边界与代码入口

9 个真实会话核验（`artifacts/phase09e/audit-QOlOErk7/verify.json`） 检查实际 SDK 工具事件、图像回执、现场状态、策略参数、动作、步号和视频。核验通过表示记录能对上，允许记录真实的任务失败。历史凭据核对（`artifacts/phase09e/audit-QOlOErk7/history.json`） 另读 09A、09B 的 SmolVLA 和 09C、09D 的 SmolWAM 旧记录，没有重跑旧 SmolVLA。

独立的越权测试（`artifacts/phase09e/audit-QOlOErk7/injected-c2r2z440/denied.json`） 人为指定只读权限并提交错误的执行提议。RPent 工具分发和 LIBERO 现场为真，模型提议为模拟。工具拒绝，前后图像相同，未创建运动线程、未产生执行指令，策略步为 0。单元测试另用模拟现场和回执覆盖过期图片、跨轮复用、重复预览和恢复条件。

```bash
.rpent-venv/bin/python -B -m unittest scripts.phase09e.test_tools scripts.phase09d.test_recovery scripts.phase09b.test_metrics
sim="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
PYTHONPATH=src/robot_policy_demo:scripts/phase06 "$sim" -B -m pytest -q \
  src/robot_policy_demo/test/test_{libero_runtime,trajectory_scheduler,inference_worker}.py scripts/phase06/test_compare.py
.rpent-venv/bin/python -B -m scripts.phase09e.history
d=artifacts/phase09e
a="$d/audit-QOlOErk7"
PYTHONPATH="$PWD/artifacts/wam/upstream:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo" \
  "$sim" -B -m scripts.phase09e.verify \
  "$d"/{live-vhe8bdtg,live-qio4__ye,live-guyf34ts,live-c_rhr4h3,pair-73wl8t3e,pair-uup9kexr,pair-y8sftusd,pair-y9vof__9,pair-w6t3eoug}
"$sim" -B "$a/paired_check.py"
PYTHONPATH="$PWD" .rpent-venv/bin/python -B "$a/inject.py"
.rpent-venv/bin/python -B -m scripts.phase09e.report --output "$a" \
  --demo "$d/live-vhe8bdtg" --direct "$d/live-qio4__ye" --baseline "$d/baseline-ryicsqmr" \
  --negative "$d/live-guyf34ts" --negative "$d/live-c_rhr4h3" \
  --normal "$d/pair-73wl8t3e" --off "$d/pair-uup9kexr" --recovery "$d/pair-y8sftusd" \
  --butter "$d/pair-y9vof__9" --cheese "$d/pair-w6t3eoug"
```

后半段是针对本机留存证据的复核。新回合用 `OUTPUT` 给出的路径替换相应目录。对照脚本 `paired_check.py` 仅针对本批固定目录。报告页面以本地文件为准，需保留同级回合目录。22 项工具与判据测试（`artifacts/phase09e/audit-QOlOErk7/tests.log`） 和 34 项运行时测试（`artifacts/phase09e/audit-QOlOErk7/runtime.log`） 均通过。

| 目的 | 入口 |
| --- | --- |
| 同一场景、多轮对话 | [run.py](../scripts/phase09e/run.py) 中的 `Scene.start` 与 [planner.py](../scripts/phase09e/planner.py) 中的 `Conversation.dialog` |
| 本轮权限与工具拦截 | [scope.py](../scripts/phase09e/scope.py) 中的 `classify` 和 `SceneTools.dispatch` |
| 不动现场的观察与预测 | [scene.py](../scripts/phase09e/scene.py) 中的 `Inspector.wait` 与 [preview.py](../scripts/phase09e/preview.py) |
| 复用同步执行路径 | [mac.sh](../scripts/phase06/mac.sh) 增加 09E 入口，[WAM driver](../scripts/wam/driver.py) 将加载模型与创建执行线程分开。[09C run.py](../scripts/phase09c/run.py) 允许区分原生和分项判定，[09C scene.py](../scripts/phase09c/scene.py) 的 `serve` 在等待执行指令时处理只读请求 |
| 证据核验和展示 | [verify.py](../scripts/phase09e/verify.py)、[history.py](../scripts/phase09e/history.py)、[report.py](../scripts/phase09e/report.py)、[test_tools.py](../scripts/phase09e/test_tools.py) |
