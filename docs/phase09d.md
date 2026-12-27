# 09D · SmolWAM 从中断现场继续执行

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

四段未剪接视频与逐步记录（`artifacts/phase09d/wam-TyfgITRn/index.html`） · 工具 ID 和策略实参（`artifacts/phase09d/wam-TyfgITRn/calls.json`） · 中断点配对（`artifacts/phase09d/wam-TyfgITRn/pair.json`） · [历史 SmolVLA 对照](phase09d-smolvla.md)

**指定先放奶油奶酪盒时，RPent 正确恢复了黄油任务。第 250 步 LIBERO 确认两件在篮内，黄油的稳定性待核实。** 自由选序时，RPent 先选黄油，策略误抓了奶油奶酪盒。两次实验的结论不同。

## 现在谁在执行

```text
中文请求 → RPent（GPT-6.2 Sol）看图、选下一件
          ↓ execute_vla(instruction)
System 1 · SmolWAM → 同步 B 组调度 → LIBERO 相对 OSC
          ↓ 单次预算耗尽，清空动作，保留物理现场
RPent 重新看图和分项证据 → 结束，或只为剩余目标申请一次恢复
```

09C、09D 与整句实验默认用 [SmolWAM](smolwam.md)。`execute_vla` 是原工具名。实际加载 `timiiowolabi/SmolWAM` 的 revision `c269c6e3a9c113b2b04187daf977c09486e2eadc`，Mac MPS，每块 16 个 7 维动作。加载记录（`artifacts/phase09d/live-cp7u1b45/run.log`）与第三次调用的模型报告（`artifacts/phase09d/live-cp7u1b45/call-3/B/00/report.json`）可逐块核对。单轴及 06 至 09B 的历史复现入口保留原配置。

四个独立真实回合使用 libero_10 任务 1、初态 0、seed 42 和 20 Hz。每回合只初始化一次，准备 10 步另计。沿用环境的 520 步整轮预算和单次最多 280 步，恢复不增加总预算。没有人工放行或脚本代替 RPent 选目标。

## 关闭与开启恢复

两组都给出同一句“先把奶油奶酪盒放进篮子里，再把黄油放进同一个篮子里。”。只在第二次调用注入局部 5 步预算。

| 回合 | 调用 / 全局步 | RPent 选定目标 | 奶酪盒 / 黄油 | 末步夹爪 | 停止原因 | 余恢复 / 余步 | LIBERO |
|---|---|---|---|---|---|---|---|
| 关闭 live-6zve7jkw（`artifacts/phase09d/live-6zve7jkw/episode.mp4`） | 1 / 1–142 | 奶酪盒 | 放稳 / 篮外 | 空闲 | 连续稳定 5 步 | 0 / 378 | false |
| 同回合 | 2 / 143–147 | 黄油 | 放稳 / 篮外 | 空闲 | 单次预算耗尽 | 0 / 373 | false |
| 开启 live-cp7u1b45（`artifacts/phase09d/live-cp7u1b45/episode.mp4`） | 1 / 1–142 | 奶酪盒 | 放稳 / 篮外 | 空闲 | 连续稳定 5 步 | 1 / 378 | false |
| 同回合 | 2 / 143–147 | 黄油 | 放稳 / 篮外 | 空闲 | 单次预算耗尽 | 1 / 373 | false |
| 同回合 | 3 / 148–250 | 黄油 | 放稳 / 已释放入篮，稳定待核 | 空闲 | LIBERO 成功并终止 | 0 / 270 | true |

- **同一中断。** 前两次调用的动作文件哈希分别相等。两组第 147 步物理状态摘要均为 `4b88d7b066f4…`。中断前末端移动 27.69 mm，5 步内未检出夹爪接触。环境未终止或截断，清掉未执行的 11 步，在途请求为 0。中断前（`artifacts/phase09d/live-cp7u1b45/before-2.png`） · 中断后（`artifacts/phase09d/live-cp7u1b45/after-2.png`） · 恢复起点（`artifacts/phase09d/live-cp7u1b45/before-3.png`）
- **重新决策。** RPent 的第三次调用（`artifacts/phase09d/live-cp7u1b45/planner.json`）  确认目标和篮子可见。规划等待 4.05 秒，仿真时间仍为 7.85 秒，交接前后的进程、物理状态和相机图一致。新代次 3 的 7 个推理块都收到 `pick up the butter and place it in the basket`。没有第四次运动。
- **最终判据。** 第 250 步（`artifacts/phase09d/live-cp7u1b45/result-3.json`） 两件物品都满足原生入篮条件，夹爪已经松开。黄油速度仍为 1.16 m/s，稳定计数 0/5，环境已经终止。保留 `native_success=true` 和 `verified_all=false`，没有为等待稳定而继续步进。两组视频分别有 148 和 251 帧，包括初始帧。

## 两个独立对照

- **未指定顺序。** 原句实测（`artifacts/phase09d/live-9oopy68y/episode.json`）“把黄油和奶油奶酪盒都放进篮子里。”。RPent 先选黄油，策略输入和物体跟踪（`artifacts/phase09d/live-9oopy68y/call-1/B/00/report.json`）显示收到黄油指令，第 222 步首次明确抓起奶酪盒。第 280 步两件都在篮外，0/2，未到达第二次调用的注入点。视频（`artifacts/phase09d/live-9oopy68y/episode.mp4`）
- **指定顺序，不注入。** 09C 回归（`artifacts/wam/live-es5k5zor/episode.json`） 两次运动共 142 + 114 = 256 步，原生成功，黄油稳定性待核实。模型第一次提交的 `finish(status="unverified")` 未通过枚举校验，随后修正为 `unknown`，记录核对提示 WARN，没有追加动作。视频（`artifacts/wam/live-es5k5zor/episode.mp4`）
- **独立离线验证。** 复用已有三个真实规划会话（`artifacts/phase09d/offline-vr9z_5y2/acceptance.json`），输入为模拟状态，分别选择黄油、奶酪盒、结束，不调用运动模型。恢复再次失败、撤销、截断与不可见等条件由本地单元测试覆盖。这些不计入四次仿真。本实验只验证单次局部预算中断，未验证卡爪或滑落恢复。

## 复现

需本机原有 RPent 登录、SmolWAM 缓存和 Mac 仿真依赖。每次命令都会新建回合。规划模型选择可能不同，未到达第二件或中断条件不符时，不能记作复现成功。

```bash
# 在仓库根目录运行
P=.rpent-venv/bin/python
ORDER='先把奶油奶酪盒放进篮子里，再把黄油放进同一个篮子里。'
# 对照组，恢复关闭
"$P" -B -m scripts.phase09c.run --interrupt-second --instruction "$ORDER"
# 实验组，恢复开启
"$P" -B -m scripts.phase09c.run --interrupt-second --recover-once --instruction "$ORDER"
# 一句话自由选序
"$P" -B -m scripts.phase09c.run --interrupt-second --recover-once --instruction '把黄油和奶油奶酪盒都放进篮子里。'
# 不注入，走原版
"$P" -B -m scripts.phase09c.run --instruction "$ORDER"
# 离线模拟证据，仍调用真实规划器
"$P" -B -m scripts.phase09d.offline

# 只读核对本次配对记录，复跑时换成对应的 OUTPUT 路径
"$P" -B -m scripts.phase09d.compare artifacts/phase09d/live-6zve7jkw artifacts/phase09d/live-cp7u1b45
"$P" -B -m unittest scripts.phase09d.test_recovery scripts.phase09b.test_metrics
```

## 最小改动和边界

- [run.py](../scripts/phase09c/run.py) 增加两个独立开关，`--interrupt-second` 仅限仿真，`--recover-once` 仅在条件满足时允许额外调用。发出新命令前扣减唯一额度，回执丢失也不自动补发。
- [scene.py](../scripts/phase09c/scene.py) 保留第一件和第二件的物理状态。复用原运行时的 retire、epoch 和策略重置。每次调用前重读画面与物理状态，变化时停止。未放宽环境终止或整轮预算。
- [recovery.py](../scripts/phase09d/recovery.py) 按原 In 谓词、松爪、线速度 ≤ 0.03 m/s、角速度 ≤ 0.5 rad/s 和连续 5 步稳定检查两件。空闲采用保守判据，末步与篮子和场上所有可移动物体均无夹爪接触。夹爪接触不等于夹持。实机和不同场景均未验证。
- [planner.py](../scripts/phase09c/planner.py) 在启用恢复时沿用 execute_vla，额外传回 RPent 对当前目标和篮子可见性的两个布尔确认，程序校验上一张图的 SDK 回执。没有第二个视觉模型独立验证可见性。恢复要求原句明确点名目标和篮子，程序核对已批准目标与原句中的中英文名称。本版在线只恢复实际顺序中的第二件，第一件掉出的情况仅验证离线决策。未使用黑碗视觉评分。
- [verify.py](../scripts/phase09c/verify.py) 和 [compare.py](../scripts/phase09d/compare.py) 检查证据一致性及中断可比性。通过不代表抓取成功。[offline.py](../scripts/phase09d/offline.py) 与 [test_recovery.py](../scripts/phase09d/test_recovery.py) 分开测试真实规划决策和模拟拒绝条件，包括取消、遮挡、已截断、旧动作未停、恢复又失败、回执不明和禁止第四次调用。

若 LIBERO 在刚刚入篮时终止，无法继续凑足稳定时间。保留环境结果并报告稳定性待核实。本轮未改变原生判据。
