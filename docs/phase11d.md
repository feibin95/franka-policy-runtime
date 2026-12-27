# 11D · 在 LIBERO 接入 CRISP OSC，同时修正 KDL + JTC 的轨迹衔接

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

另见 [原生 OSC 的 Hermite 前瞻实验](osc-lookahead.md)，包含不前瞻对照、速度曲线、动作回放和三组 SmolWAM 闭环。

三个常规后端只接收当前一步。KDL + JTC 的默认轨迹已简化为 `hermite-zero`，只对本步目标求逆解。下文保留此前的前瞻实验数据。CRISP 由此前的 `execute_wam` 工具实测，76 步触发 LIBERO 成功。

CRISP 完整视频（`artifacts/phase11b/tool-jjpx6ps6/episode.mp4`） · 执行记录（`artifacts/phase11d/arm-aCy2CydQ/verified-final.json`） · JTC 前后对照（`artifacts/phase11c/hermite-bXTGjMnt/summary-hermite.json`） · [11C.6 的历史记录](phase11c6.md)

## 从一条动作到 Franka

```text
System 2   RPent Toolkit → execute_wam
                               ↓
System 1   SmolWAM → 调度器每 50 ms 选出一个末端增量和夹爪指令
                               ↓
System 0   ArmExecution → ManagedSession → 换算本步绝对目标
                               ↓
           启动时三选一，ros2_control 独占本次手臂控制权
           ├─ osc       → robosuite OSC（默认）
           ├─ kdl-jtc   → KDL 逆解 → JTC 三次插值 → 关节伺服
           └─ crisp     → CRISP CartesianController → 七关节力矩
                               ↓
           同一个 LIBERO / MuJoCo 场景，夹爪独立，每步 25 个物理子步
```

每次只运行一个后端。CRISP 在隔离的 Jazzy 进程中使用自己的 Controller Manager，激活时申请 7 路 effort，结束时释放。原来的 OSC 和 JTC 共享另一套构建。当前支持启动时选路，未做三个插件在同一管理器内热切换。观察、预览不启动手臂控制。MuJoCo 是唯一物理时钟。

## 当前 KDL + JTC 路径

第一段从实测关节位置和速度起步。后续每段从前一段的参考终点和末速度接着走，每段的末速度都设为零。JTC 仍在 50 ms 内做三次插值，每 2 ms 更新一次，共 25 拍。实测状态仍用于计算本步末端目标、求逆解和关节伺服。停止时清空接点记录。

System 1 仍可异步预取下一块。例如本次异步第 9 步剩 7 条动作时已请求下一块。System 0 在计算当前段时不会读取下一条动作。历史参数 `--jtc-profile hermite` 已移除。仅显式开启 OSC 实验 `--osc-profile hermite` 才读取下一条可用动作。

SmolWAM、MPS FP32、`libero_spatial` 任务 0，初态 00，seed 42。第一次运行与加计数后的复跑逐步指令相同。

|调度|LIBERO 结果|逆解次数|读取下一条动作|控制拍|参考位置和速度连续的接点|实测仍有运动的接点|
|---|---|---:|---:|---:|---:|---:|
|同步|75 步成功|75|0|1,875|74/74|74/74|
|异步|79 步成功|79|0|1,975|78/78|78/78|

接点取下一段首拍的实测值，至少一个关节绝对速度超过 1e-6 rad/s 即算仍有运动。两组接点的参考位置差和速度差都为零。该检查无法证明加速度连续。两组结束时碗都在盘上，夹爪仍接触碗，独立的松爪放稳判据均未通过。异步也未记录到双指同时接触且碗抬升至少 3 cm 的采样点。

轨迹检查（`artifacts/phase11c/jtc-single-u48697g8/hermite-zero/summary-hermite.json`） · 同步计数（`artifacts/phase11c/jtc-single-u48697g8/audit/S-00-0-00/S/00/audit.json`） · 异步计数（`artifacts/phase11c/jtc-single-u48697g8/audit/A-00-0-00/A/00/audit.json`） · 同步视频（`artifacts/phase11c/jtc-single-u48697g8/hermite-zero/S-00-0-00/S/00/episode.mp4`） · 异步视频（`artifacts/phase11c/jtc-single-u48697g8/hermite-zero/A-00-0-00/A/00/episode.mp4`）

```bash
# 在仓库根目录运行
out=$(mktemp -d artifacts/phase11c/jtc-single-XXXXXXXX)
caffeinate -i scripts/phase06/mac.sh --phase11 --warm --cases S:0 A:0 \
  --arm-backend kdl-jtc --output "$out"
"${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}" -B -m scripts.phase11c.check_hermite "$out"
```

## 历史对照 · 实测起点与带前瞻的参考轨迹

旧 JTC 每段都从实测关节位置和速度重新起步，把段末参考速度设成零。实测位置落后于上一个参考终点时，新参考会往回跳。机器人本身有惯性，参考速度归零也不意味着机器人已停稳。

1. 第一段使用当前实测状态。后续段沿用上一段末尾的**参考位置和参考速度**。当前动作仍然从实测末端位姿换算，实际状态也一直参与关节伺服。
2. 调度器只读下一条可用动作，估计下一目标的逆解。它不会提前出队或下发。逐关节在前后两段同向时取斜率的调和平均，换向、持平、缺下一点或预看逆解失败时取零。预看只是估计，异步换块可以改变下一目标。
3. 将起止位置和速度交给 JTC 原生三次插值。保留 50 ms 时长、2 ms 控制周期，每段 25 次更新。允许分段末速度非零，JTC 输出的速度用于衔接参考。关节伺服保留原实测速率阻尼。试过全量目标速度前馈，第 11 步逆解失败，未采用。试验日志（`artifacts/phase11c/hermite-bXTGjMnt/new.log`）

通用做法是用相邻点确定切线，再使用控制器支持的样条。JTC 支持位置与速度组合的三次样条，等间隔的 PCHIP 斜率规则能避免在明显换向点继续沿原方向运动。这套在线估计不保证全程加速度连续或所有关节无超调。[JTC 轨迹表示](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html) · [末速度参数](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/parameters.html) · [PCHIP 斜率](https://docs.scipy.org/doc/scipy/reference/generated/scipy.interpolate.PchipInterpolator.html)

关节 2 前八段的参考与实际速度（`artifacts/phase11c/hermite-bXTGjMnt/joint-2.png`）

### 对照结果

`libero_spatial` 任务 0、初态 00、seed 42、MPS FP32。SmolWAM 源码 `dde1e5bfe35c439499343c6d70e9cd32c96d0b36`，权重 `c269c6e3a9c113b2b04187daf977c09486e2eadc`，每块 16 × 7。S 同步，A 异步。旧版和新版的初始物理状态、稳定后状态、首块模型输入输出已逐项核对。以下为预热后单次回合。误差对各自的关节参考取均方根，各回合长度不同。

|轨迹与调度|LIBERO 结果|墙钟|首次抓起|位置误差 rad|速度误差 rad/s|力矩饱和控制拍|
|---|---|---:|---:|---:|---:|---:|
|旧版 S|185 步成功|14.76 s|145|0.0325|1.118|25|
|新轨迹 S|75 步成功|6.07 s|56|0.0544|0.283|0|
|旧版 A|280 步耗尽|22.27 s|未抓起|0.0269|0.926|27|
|新轨迹 A|77 步成功|5.54 s|55|0.0551|0.309|0|

S 的 74 个接点、A 的 76 个接点，前段终点和后段起点的参考位置、速度差均为零，各有 70 个接点带非零速度。实际速度误差下降，位置误差反而增加。独立对照仅继承参考起点、把途经点速度设为零，S 和 A 也分别在 75、79 步成功。可见单独修正起点已足以让这次任务通过，不能把成功归因于速度估算，也不能用本次数据推算成功率。旧版 S 成功时夹爪已离开碗，新版两个回合终止时还未离开。

旧轨迹（`artifacts/phase11c/hermite-bXTGjMnt/stop/index.html`） · 只接续起点（`artifacts/phase11c/hermite-bXTGjMnt/anchor/index.html`） · 接续起点与速度（`artifacts/phase11c/hermite-bXTGjMnt/hermite/index.html`） · 两段样条精度（`artifacts/phase11c/managed-bridge-2c4iqman/bridge-summary.json`） · 旧模式回放（`artifacts/phase11c/managed-replay-iclsihv2/comparison.json`）

## 11D 五项验收

|项目|判定|可核对的结果|
|---|---|---|
|11D.1 原生加载|通过，使用兼容补丁|M4 Pro，Rosetta=0，加载器和动态库均为 arm64。pluginlib 实例化 `crisp_controllers/CartesianController`，退出码 0。编译（`artifacts/phase11d/arm-aCy2CydQ/native/native-build-patched-retry3.log`） · 架构与链接（`artifacts/phase11d/arm-aCy2CydQ/native/native-binaries.log`）|
|11D.2 OSC 出力|通过|控制器 active，`use_operational_space=true`，固定关节对照每组 126 次更新均进入 OSC，七路力矩有限，5 mm 目标改变输出。首拍与重力项最大差 8.41e-14 Nm。固定反馈试验（`artifacts/phase11d/arm-aCy2CydQ/fixed-final.log`）|
|11D.3 真实物理步进|通过|保持末误差 0.027 mm。沿基座 X 轴要求 5 mm，实测 4.923 mm，横向 0.097 mm，三维误差 0.124 mm，姿态漂移 0.051°。返回误差 0.108 mm，各终点小于预设 0.25 mm，无幅值饱和。原始记录（`artifacts/phase11d/probe-i09y1zud/result.json`）|
|11D.4 接回 LIBERO|通过|同一物理实例提供相机、关节、物体状态与任务判据。相同初态下前 16 条指令与原 OSC 相同，首个绝对目标相同，首步实际末端差 0.295 mm。旧会话和旧代次都被拒绝，重新接管以实测姿态初始化。重新接管（`artifacts/phase11d/arm-aCy2CydQ/restart.log`） · 几何与动力学（`artifacts/phase11d/geometry/verification.json`）|
|11D.5 原工具闭环|通过 LIBERO 判据|`tool-jjpx6ps6` 观察和预览后仍是第 0 步，预览另算 1 次推理。正式工具调用 1 次、SmolWAM 推理 5 次、76 个目标、1,900 次 OSC 更新。第 52 步抓起，第 76 步碗接触盘子，`info.is_success=true`。仿真 3.80 s，回合墙钟 6.13 s。工具日志（`artifacts/phase11d/arm-aCy2CydQ/verified-tool.log`） · 逐步记录（`artifacts/phase11b/tool-jjpx6ps6/call-1/B/00/report.json`）|

初始化 10 个稳定步单列。往返测试 3,000 拍、仿真 6 s、墙钟 2.92 s，无限速，仿真最大周期 2 ms，墙钟最大间隔 108.39 ms，不能据此宣称 Mac 达到硬实时 500 Hz。此次工具选择由脚本指定，使用真实 Toolkit、SmolWAM 和 LIBERO，未调用远程规划模型。另一次独立闭环与本次工具路径逐项核对，全部动作、关节位置、速度、请求力矩和限幅后力矩一致。核对脚本（`artifacts/phase11d/arm-aCy2CydQ/verify-final.py`） · 独立回合（`artifacts/phase11d/arm-aCy2CydQ/rate2/index.html`）

## CRISP 适配与失败记录

[上游控制器](https://github.com/learnsyslab/crisp_controllers/blob/0279dc8f1196dab6a2b2cd5af853dd3d4dc3a969/src/cartesian_controller.cpp) 固定在 `0279dc8f1196dab6a2b2cd5af853dd3d4dc3a969`，31 个源文件核验后另存补丁副本。校验记录（`artifacts/phase11d/arm-aCy2CydQ/native/source-verification.log`） · 独立环境（`artifacts/phase11d/arm-aCy2CydQ/native/native-environment.log`）

- 独立 Pixi 环境使用 Jazzy、ros2_control 4.43.0、Pinocchio 3.9.0、Eigen 3.4.0。修正构建环境 PATH、Eigen 私有头、系统头、库搜索路径、RPATH 和 Python 链接。原始失败日志保留在 `$CRISP_ROOT/native-build*.log`。工程原 Pixi 清单和锁文件与本次开始时校验一致。
- CRISP 接收每次更新一次的绝对 `PoseStamped`，在发送前从世界系换到 `arm_base`，目标为 `control_point`，单位米、四元数 xyzw。每个 2 ms 仿真拍读取关节状态，CRISP 计算含重力和科氏补偿的力矩，经原执行器限幅写入，再推进物理。手臂只有一个写入者。Pinocchio 里的夹爪按建模时开度固定，实际夹爪由仿真独立运动。
- 首次保持在 200 ms 内下沉约 33.6 mm。第 2 关节需要约 −19.35 Nm，初始力矩从零爬升过慢。激活时用当前重力项初始化限速器，保留变化率限制。首次异常（`artifacts/phase11d/probe-e4wvp6oe/result.json`）
- 黑碗闭环依次对照了原刚度 500（`artifacts/phase11b/tool-amxgq5ox/episode.mp4`）、平移刚度 150（`artifacts/phase11b/tool-1e5bjdpl/episode.mp4`）、再补 MuJoCo 转子惯量（`artifacts/phase11d/arm-aCy2CydQ/matched/index.html`）。三次均耗尽 280 步。补惯量后 6,999 次变化里 6,591 次至少一轴达到变化率限制。最后仅将 `max_delta_tau` 从 0.5 调为 2.0，滤波系数 0.5，实际每拍变化上限 1 Nm，1,899 次中触限 575 次，幅值饱和 0 次。这个参数仅针对本仿真。修改后的插件包括分支计数、重力初始化和转子惯量补丁。

## 复现与回退

本机已有编译产物。每条命令开新回合，远程规划器不参与该组验证。

```bash
# 在仓库根目录运行
caffeinate -i scripts/phase11d/mac.sh tool --preview
# 回退到原 OSC
caffeinate -i .rpent-venv/bin/python -B -u -m scripts.phase11.tool_smoke --arm-backend osc --preview
# 选择新 JTC
caffeinate -i .rpent-venv/bin/python -B -u -m scripts.phase11.tool_smoke --arm-backend kdl-jtc --preview
```

回退 OSC 74 步（`artifacts/phase11b/tool-t1qp8ins/episode.mp4`） · JTC 工具单独运行 74 步（`artifacts/phase11b/tool-fgjsm8f9/episode.mp4`）。该入口与预热后的 S/A 对照分开记录。

重新编译本机已准备好的验证包副本及执行桥，检查插件和往返运动。首轮原始加载验证与后续带仿真补丁的插件分别构建。

```bash
export CRISP_ROOT="${CRISP_ROOT:?请设置为已准备好的 CRISP Mac 工作区路径}"
pushd "$CRISP_ROOT"
bash check-mac-patched.sh --doctor
bash -o pipefail -c 'bash check-mac-patched.sh 2>&1 | tee "native-build-$(date +%s).log"'
popd
scripts/phase11c/kin/build.sh
scripts/phase11c/bridge/build.sh
scripts/phase11d/bridge/build.sh
scripts/phase11d/mac.sh geometry
python3 scripts/phase11d/bridge/check_fixed.py
scripts/phase11d/mac.sh probe
```

复现每段从实测起步的旧版 `stop` 与当前接续参考起点的 `hermite-zero` 对照。两组的段末参考速度均为零。

```bash
# 在仓库根目录运行
d=$(mktemp -d artifacts/phase11c/hermite-XXXXXXXX)
for p in stop hermite-zero; do
  caffeinate -i scripts/phase06/mac.sh --phase11 --warm --cases S:0 A:0 \
    --arm-backend kdl-jtc --jtc-profile "$p" --output "$d/$p"
done
"${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}" -B -m scripts.phase11c.check_hermite "$d"
```

## 改动范围与回归

- [执行入口](../scripts/phase06/run.py) 和 [11 实验参数](../scripts/phase11/run.py) 将前瞻限制在显式启用的 OSC 实验内，保留原队列时序。
- [手臂会话](../scripts/phase11c/backend.py)、[JTC 桥](../scripts/phase11c/bridge/)、[单步测试](../scripts/phase11c/test_jtc_no_preview.py) 和 [轨迹检查](../scripts/phase11c/check_hermite.py) 负责起止状态与控制路径验证。控制与调度 67 项（`artifacts/phase11c/jtc-single-u48697g8/tests.log`） 和 工具与恢复 22 项（`artifacts/phase11c/jtc-single-u48697g8/rpent.log`） 均通过。
- [CRISP 接口](../scripts/phase11d/crisp.py)、`phase11d/{geometry,test_geometry,diagnose}.py`、[控制桥、配置与补丁](../scripts/phase11d/bridge/)、[平台补丁](../scripts/phase11d/crisp-macos.patch)、[验证脚本补丁](../scripts/phase11d/validation-script.patch) 和 [mac.sh](../scripts/phase11d/mac.sh) 负责原生插件与单臂力矩反馈。
- `scripts/phase09c/scene.py`、`scripts/phase09e/{run,scene,verify}.py`、`scripts/phase11/{tool_smoke,analyze}.py` 透传后端选择、记录和检查执行证据。默认仍为 `osc`。
- 运行时与调度 62 项（`artifacts/phase11c/hermite-bXTGjMnt/pytest-final.log`）、工具、恢复与指标 22 项（`artifacts/phase11c/hermite-bXTGjMnt/rpent-final.log`）、单轴 3 项（`artifacts/phase11c/hermite-bXTGjMnt/ctest-final.log`） 均通过。原 OSC 双物体中断回归中两件入篮且 LIBERO 返回成功，黄油稳定计数为 0，独立核实仍未通过。回归记录（`artifacts/phase11/regression-ehhkzlzn/`） CRISP 双物体恢复、远程模型自主选路、实机均未测。
