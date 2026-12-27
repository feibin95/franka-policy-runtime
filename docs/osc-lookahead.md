# 原生 OSC + 前瞻 Hermite 实验

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

目标是分开检验“增加插值”和“提前看下一条动作”各自能改善什么。这里只改变 robosuite OSC 的世界系 XYZ 参考位置。旋转、夹爪、刚度、阻尼、姿态补偿、动作块和调度器均沿用原配置。默认 OSC、KDL + JTC 和 CRISP 的选择不变。

## 在这台 Mac 复现

只跑实验 C，使用当前的 11 阶段环境、同步闭环和初态 00。

```bash
# 在仓库根目录运行
caffeinate -i scripts/phase06/mac.sh --phase11 --warm --cases S:0 --arm-backend osc --osc-profile hermite
```

要先回放，再分别跑三个真实闭环并生成对照图和 JSON，执行下面的命令。依赖本机已有的 74 条历史动作和模型输出（`artifacts/phase11c/pair-sdbL12Pw/osc/S-00-0-00/S/00/`）、已构建的 11C.6 控制桥及 MPS 权重。每次生成独立的 `artifacts/phase11c/osc-lookahead-*` 目录。

```bash
# 在仓库根目录运行
caffeinate -i scripts/phase11c/osc_pair.sh
```

|`--osc-profile`|下发给原生 OSC 的目标|是否取下一条动作作参考|
|---|---|---|
|省略|沿用旧入口，不额外记录控制拍|否|
|`direct`|目标直接更新，采集控制拍作为 A 组|否|
|`hermite-zero`|50 ms 三次 Hermite，每段末速度为零|否|
|`hermite`|50 ms 三次 Hermite，使用相邻目标估计末速度，即实验 C|只读下一条，绝不提前执行|

System 1 每次只消费一个动作。System 0 从 ros2_control 接收这一个绝对目标，实验模块在 robosuite OSC 前每 2 ms 提供一个参考位置。每段连续 25 拍，第一段从实测位置和速度开始，以后从上一段参考终点和末速度开始。C 用下一条相对指令估计未来位置，逐轴采用与 11C 相同的 PCHIP 斜率规则。队列空、持平或换向时相应末速度取零。该速度仅决定曲线形状，未给 OSC 增加速度前馈。未来目标只是估计，真正下发时仍以当时的实测位姿换算。

[调度器读取](../scripts/phase06/run.py) → [System 0 选路](../scripts/phase11c/backend.py) → [OSC 参考生成与记录](../scripts/phase11c/osc_hermite.py) · [单元测试](../scripts/phase11c/test_osc_hermite.py)

## 同一初态的实测

`libero_spatial` 任务 0、初态 00、seed 42，SmolWAM `c269c6e3a9c113b2b04187daf977c09486e2eadc`，MPS FP32。各自预热，使用同步的 16 × 7 预测块和 280 步上限。未调用在线 RPent。本次的 A、C 指控制实验，两者在命令中都是 `S:0`。

**同动作回放。** 原生 A 从第 1 步到第 74 步的末端位姿、夹爪、碗位置和终止信息逐步复现。两组插值按相同顺序执行完 74 条旧动作均未抓起碗。回放保留原始分块边界，不能提前看到下一块。相同增量作用在不同的实际位置上，会产生不同的绝对目标。第 16 步，C 的末端位置与 A 相差 20.87 mm。旧回放按原计划在第 35 步开始闭爪，此时两者末端相差 36.84 mm。这里是不同轨迹的距离，不能直接当作对各自目标的跟踪误差。

**真实闭环。** 三个回合从相同状态开始，首个模型输入和首块动作逐项一致。前 16 步各自与对应回放的 400 拍记录完全相同。两组插值从第 17 步起的模型输出都与 A 不同，夹爪指令也随观测调整。下表为首次运行。

|方法|首次闭爪|首次抓起|LIBERO 成功步|墙钟|策略推理|
|---|---:|---:|---:|---:|---:|
|A 原生（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/direct/S-00-0-00/S/00/episode.mp4`）|35|51|74|6.54 s|5|
|插值不前瞻（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/hermite-zero/S-00-0-00/S/00/episode.mp4`）|39|56|73|6.25 s|5|
|C 前瞻一步（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/hermite/S-00-0-00/S/00/episode.mp4`）|39|56|76|6.12 s|5|

用完整命令复跑一次（`artifacts/phase11c/osc-lookahead-2ilrbrjd/osc-summary.json`），三个配置分别为 74 步 / 6.16 s、73 步 / 5.85 s、76 步 / 6.43 s。同一配置两次的动作和全部控制拍记录逐项一致，墙钟排名发生变化。重复相同初态不增加独立场景样本数。原工具默认入口也完成回归，观察和预览后仍在第 0 步，执行 74 步成功。默认入口日志（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/old-default.log`） · 65 项测试（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/tests.log`） · 22 项工具和恢复测试（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/rpent.log`）

抓起沿用项目判据，双指夹住且碗抬升至少 30 mm。三个回合 LIBERO 报成功时夹爪仍接触碗，均未确认释放后稳定。C 的 76 步中有 72 步可前瞻，第 16、32、48、64 步没有偷看下一块。每次计算耗时有波动，本次不推断速度或成功率提升。

三种参考与实际速度（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/osc-comparison.png`）

## 平滑与跟踪的取舍

只比较首个 16 步自由运动块，共 15 个交接点。用相邻 2 ms 的末端实测速度差除以 0.002 s 估计加速度。交接突变取换目标前后两个加速度向量之差的模，再对交接点取平均。全段指标对每一对相邻加速度做同样计算。跟踪误差取换目标前末端到上一段原始绝对目标的距离。它包括动态跟踪滞后，不是最终放置误差。

|方法|交接处平均加速度变化 m/s²|全段相邻拍平均加速度变化 m/s²|交接处平均位置误差 mm|
|---|---:|---:|---:|
|A 原生|2.042|0.1619|34.79|
|插值不前瞻|0.193|0.0364|36.05|
|C 前瞻一步|0.232|0.0338|36.07|

C 相比原生，交接处平均加速度变化降低约 89%，位置误差增加约 1.28 mm。与不前瞻插值相比，C 在交接处的变化略大，全段平均变化略小。当前证据支持把插值作为可选项，无法说明前瞻一定有额外收益。未测异步换块、其他初态或实机。

原生回放一致性（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/baseline-check.json`） · 首轮汇总（`artifacts/phase11c/osc-lookahead-Pz1Gw3UT/osc-summary.json`） · [回放代码](../scripts/phase11c/replay_osc.py) · [核对与指标](../scripts/phase11c/compare_osc.py) · [作图](../scripts/phase11c/plot_osc.py)
