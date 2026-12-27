# 09D 历史对照 · SmolVLA

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

本页只保留早期对照。当前实验见 [SmolWAM 恢复实验](phase09d.md)。

两段连续视频与逐次对照（`artifacts/phase09d/results-_vhaj9np/index.html`） · 工具 ID 和实际策略文本（`artifacts/phase09d/results-_vhaj9np/calls.json`） · 中断点核对（`artifacts/phase09d/results-_vhaj9np/pair.json`）

**RPent 选对了剩余物品，System 1 从原位置再次执行，黄油最终仍在篮外。** 本次验证了空夹爪、未触物时的局部预算中断。没有验证滑落或卡爪恢复。

## 先看执行顺序

```text
人在一个请求中给出两件物品和篮子
  ↓
RPent 看图，逐件调用 execute_vla
  ↓
第二次局部预算耗尽 → 停止旧动作，保留同一环境
  ↓
RPent 收到两件物品的最新状态和本次新图，决定结束或再做一件
  ↓
程序核对现场、可见性和额度 → 只允许一次新调用 → 两件重新验收
```

原 09C 默认最多两次。09D 沿用同一个同步 B 组进程、SmolVLA LIBERO `1611e7bf`、MPS、相对 OSC、20 Hz、固定初态 0、seed 42。每段默认 280 个策略动作，整轮最多 520 步。10 步初始化单独计数。提示和工具参数没有固定谁先谁后。

## 实际运行

直接说“把黄油和奶油奶酪盒都放进篮子里。”时，真实 RPent（`artifacts/phase09d/live-6w9mkm62/planner.json`） 自主先选黄油。第一件 280 步失败，0/2，未到达注入点，没有追加运动。原始视频（`artifacts/phase09d/live-6w9mkm62/episode.mp4`）

为了能检验第二件中断，配对实验明确要求先放奶油奶酪盒。这是独立实验，每次只输入一句话。两轮均由真实 GPT-6.2 Sol 通过 RPent 逐次调用，未使用固定脚本或人工放行。

| 恢复与回合 | 调用 / 全局步 | RPent 目标 | 奶油奶酪盒 / 黄油 | 结束时夹爪 | 停止原因 | 余恢复 / 余步 | LIBERO |
|---|---|---|---|---|---|---|---|
| 关闭 live-on231ku7（`artifacts/phase09d/live-on231ku7/episode.mp4`） | 1 / 1–141 | 奶油奶酪盒 | 放稳 / 篮外 | 空闲 | 连续稳定 5 步 | 0 / 379 | false |
| 同回合 | 2 / 142–146 | 黄油 | 放稳 / 篮外 | 空闲 | 单次预算 5 步用完 | 0 / 374 | false |
| 开启 live-xcihxgqa（`artifacts/phase09d/live-xcihxgqa/episode.mp4`） | 1 / 1–141 | 奶油奶酪盒 | 放稳 / 篮外 | 空闲 | 连续稳定 5 步 | 1 / 379 | false |
| 同回合 | 2 / 142–146 | 黄油 | 放稳 / 篮外 | 空闲 | 单次预算 5 步用完 | 1 / 374 | false |
| 同回合 | 3 / 147–426 | 再处理黄油 | 放稳 / 篮外 | 接触字母汤罐 | 单次预算 280 步用完 | 0 / 94 | false |

- 两组前 146 步的已执行动作文件逐字节一致。第 146 步状态摘要均为 `efbe5c012f…`。第二段末端相对起点位移 47.34 mm，五个控制步均未检出夹爪接触。此时未终止、未截断，队列中未执行的 5 步清掉，在途请求为 0。中断前（`artifacts/phase09d/live-xcihxgqa/before-2.png`） · 中断后（`artifacts/phase09d/live-xcihxgqa/after-2.png`） · 第三次开始（`artifacts/phase09d/live-xcihxgqa/before-3.png`）
- 规划记录（`artifacts/phase09d/live-xcihxgqa/planner.json`）有 inspect_scene、三次 execute_vla 和 finish。恢复调用  显式确认目标和篮子可见。第三段的 28 次策略推理（`artifacts/phase09d/live-xcihxgqa/call-3/B/00/report.json`） 均收到 `pick up the butter and place it in the basket`。仿真在等待规划的约 4.71 秒内维持在 7.80 秒、全局步 146，PID、相机和物理状态不变。新代次为 3，没有重放旧队列。
- 第三次结果（`artifacts/phase09d/live-xcihxgqa/result-3.json`）显示奶酪盒一直放稳。夹爪在全局第 178 步首次接触番茄酱罐，第 371 步首次接触字母汤罐，始终没有接触黄油。接触记录不能证明抓起。没有第四次调用。两份视频按仿真步记录初始帧加每步一帧，共 147 和 427 帧。
- 原 09C 未注入回归（`artifacts/phase09c/live-_hnn9ikv/episode.json`）也是 141 + 280 步，1/2，0 次恢复。正常两步全部成功一项未通过。旧 SmolWAM 和整句直推结果不计入。
- 离线决策（`artifacts/phase09d/offline-vr9z_5y2/acceptance.json`）有三个独立真实模型会话，使用模拟分项证据，未发送现场照片或运动。只剩黄油、只剩奶油奶酪盒、两件已放稳时，分别选择黄油、奶油奶酪盒、结束。首次离线记录因验收器对工具顺序和同义名称过严而误判，保留在 offline-ja4aw6hn。修正验收后独立重跑三组均通过。

## 复现

需本机原有 RPent 登录、SmolVLA 缓存和 Mac 仿真依赖。每次命令都会新建回合。规划模型选择可能不同，未到达第二件或中断条件不符时，不能记作复现成功。

```bash
# 在仓库根目录运行
P=.rpent-venv/bin/python
ORDER='先把奶油奶酪盒放进篮子里，再把黄油放进同一个篮子里。'
# 对照组，恢复关闭
"$P" -B -m scripts.phase09c.run --backend smolvla --interrupt-second --instruction "$ORDER"
# 实验组，恢复开启
"$P" -B -m scripts.phase09c.run --backend smolvla --interrupt-second --recover-once --instruction "$ORDER"
# 一句话自由选序
"$P" -B -m scripts.phase09c.run --backend smolvla --interrupt-second --recover-once --instruction '把黄油和奶油奶酪盒都放进篮子里。'
# 不注入，走原版
"$P" -B -m scripts.phase09c.run --backend smolvla --instruction "$ORDER"
# 离线模拟证据，仍调用真实规划器
"$P" -B -m scripts.phase09d.offline

# 只读核对本次配对记录，复跑时换成对应的 OUTPUT 路径
"$P" -B -m scripts.phase09d.compare artifacts/phase09d/live-on231ku7 artifacts/phase09d/live-xcihxgqa
"$P" -B -m unittest scripts.phase09d.test_recovery scripts.phase09b.test_metrics
```

## 最小改动和边界

- [run.py](../scripts/phase09c/run.py) 增加两个独立开关，`--interrupt-second` 仅限仿真，`--recover-once` 仅在条件满足时允许额外调用。发出新命令前扣减唯一额度，回执丢失也不自动补发。
- [scene.py](../scripts/phase09c/scene.py) 保留第一件和第二件的物理状态。复用原运行时的 retire、epoch 和策略重置。每次调用前重读画面与物理状态，变化时停止。未放宽环境终止或整轮预算。
- [recovery.py](../scripts/phase09d/recovery.py) 按原 In 谓词、松爪、线速度 ≤ 0.03 m/s、角速度 ≤ 0.5 rad/s 和连续 5 步稳定检查两件。空闲采用保守判据，末步与篮子和场上所有可移动物体均无夹爪接触。夹爪接触不等于夹持。实机和不同场景均未验证。
- [planner.py](../scripts/phase09c/planner.py) 在启用恢复时沿用 execute_vla，额外传回 RPent 对当前目标和篮子可见性的两个布尔确认，程序校验上一张图的 SDK 回执。没有第二个视觉模型独立验证可见性。恢复要求原句明确点名目标和篮子，程序核对已批准目标与原句中的中英文名称。本版在线只恢复实际顺序中的第二件，第一件掉出的情况仅验证离线决策。未使用黑碗视觉评分。
- [verify.py](../scripts/phase09c/verify.py) 和 [compare.py](../scripts/phase09d/compare.py) 检查证据一致性及中断可比性。通过不代表抓取成功。[offline.py](../scripts/phase09d/offline.py) 与 [test_recovery.py](../scripts/phase09d/test_recovery.py) 分开测试真实规划决策和模拟拒绝条件，包括取消、遮挡、已截断、旧动作未停、恢复又失败、回执不明和禁止第四次调用。

若 LIBERO 在刚刚入篮时终止，无法继续凑足稳定时间。保留环境结果并报告稳定性待核实。本轮未改变原生判据。
