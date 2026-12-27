# 11B / 11C · 同一条 SmolWAM 指令，换两种 Franka 控制器

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

> 本页保留统一管理前的实测数据和架构演进。当前实现、构建依赖和新回合见 [11C.6](phase11c6.md)。

在 Apple Silicon Mac 上实跑。只覆盖 LIBERO 仿真，任务为 `libero_spatial` 第 0 题、固定初态 00。**两条路径都触发了环境成功。保留原生 OSC 为默认选项。**

两段视频与按步查看（`artifacts/phase11c/pair-sdbL12Pw/index.html`） · 对照数据（`artifacts/phase11c/pair-sdbL12Pw/comparison.json`） · 原生 OSC（`artifacts/phase11c/pair-sdbL12Pw/osc/S-00-0-00/S/00/episode.mp4`） · KDL + JTC（`artifacts/phase11c/pair-sdbL12Pw/kdl-jtc/S-00-0-00/S/00/episode.mp4`）

## 先跑一次

这台 Mac 已有 Pixi Jazzy、MPS 模型、本地 LIBERO 资源和 09E 的真实指令记录。下面从工作区根目录构建两个小型本地组件，分别预热、运行、保存独立回合，最后核对两次起点。新目录由 `mktemp` 生成。无需调用在线规划模型。

```bash
# 在仓库根目录运行
caffeinate -i scripts/phase11c/pair.sh
```

只跑一边可以用下面两条命令中的任意一条。从 11C.6 起，两条路径都要先完成上面的构建。省略 `--arm-backend` 使用受管 OSC。

```bash
scripts/phase06/mac.sh --phase11 --warm --cases S:0 --record-steps
scripts/phase06/mac.sh --phase11 --warm --cases S:0 --arm-backend kdl-jtc
```

用原工具入口做回归。这里脚本替代在线模型的工具选择和图像回执，真实调用 RPent Toolkit、SmolWAM 和仿真。结果不证明规划模型重新做过决策。

```bash
.rpent-venv/bin/python -B -m scripts.phase11.tool_smoke
.rpent-venv/bin/python -B -m scripts.phase11.tool_smoke --arm-backend kdl-jtc
```

工具调用 A（`artifacts/phase11b/tool-5vw9maey/run.log`） 为 5 次推理、74 次后端调用、74 步确认。工具调用 B（`artifacts/phase11b/tool-fp7bekr7/run.log`） 为 12 次推理、185 次调用、185 步确认。每次在初始观察后仅调用一次 `execute_wam`。对比同后端的独立预热回合，A 全部动作相同。B 在第 177 步起最后 9 条动作有微小差异，最大分量差 0.000659，夹爪指令完全相同，实测末端位置差最大 0.0243 mm。两个 B 回合都是新推理，均在第 185 步成功。差异来源未单独定位。原 09E 交互入口也支持选择后端，本轮未再调用在线规划模型。

```bash
.rpent-venv/bin/python -B -m scripts.phase09e.run --arm-backend kdl-jtc --request '把盘子和小烤盅之间的黑碗放到盘子上。'
```

## 11B · 谁执行这一条动作

```text
System 2    RPent 选择 execute_wam(instruction, evidence, …)
                             ↓
System 1    SmolWAM → 动作块 16×7 → 调度器按顺序取 1×7
                             ↓
System 0    ArmExecution.execute_step，核对代次、步号和七个数值
                             ↓ 11C.6 同一管理器二选一
            A  末端位姿 → OSC          B  KDL → JTC → 关节伺服
                        ↘              ↙
                  同一回合的 Franka 与夹爪
                             ↓
            LIBERO 给出新观测、奖励、终止、截断和成功标志
```

1. [SceneTools.execute_wam → dispatch](../scripts/phase09e/planner.py) 经 [ContinuousScene.execute](../scripts/phase09c/run.py) 把已获准的单步英文任务交给 [serve](../scripts/phase09c/scene.py)。场景持有者只初始化一次。观察与预览沿用 [Inspector.wait](../scripts/phase09e/scene.py)，不创建执行后端。
2. [episode → Driver.next_action](../scripts/phase06/run.py) 让 [LiberoRuntime.observe / publish_action / take_action](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py) 调度 [WamDriver.predict_action_chunk](../scripts/wam/driver.py)。11C 的 A、B 仅表示控制器选择，两边均为 11A 的同步 S，等价于 09E 技能的同步 B 组。初态稳定 10 步另计，策略步号在报告从 1 起算，执行接口游标从 0 起算。
3. [ArmExecution](../src/robot_policy_demo/robot_policy_demo/arm_execution.py) 每次接收一步，返回原始五元组。调用前校验顺序、代次、形状和有限值，成功返回才增加完成数。步进抛错或反馈缺失就停止，尝试数与完成数不同标记 unknown，不自动重发。重复停止不产生零动作。调度器在 finally 里 retire，下一次调用创建新会话。仿真停止仅表示不再发指令。
4. 后端只引用已准备好的环境。早期两个后端分别调用环境。11C.6 的 SmolWAM 路径共用 [ManagedSession.step](../scripts/phase11c/backend.py)，每次只调一次 `env.step`。依次经过 LeRobot 的 `LiberoEnv.step`、LIBERO 的 `BDDLBaseDomain.step`、robosuite 的 `MujocoEnv.step` 和 `SingleArm.control`。手臂与夹爪写入之后才调用 `sim.step`，更新观测，最终由原环境报告 `info['is_success']`。准备场景的稳定步、[旧路径回放](../scripts/phase11/replay.py) 和 [运动学对照](../scripts/phase11c/check_kinematics.py) 仍能直接步进，正式动作统一经过 System 0。

**原单轴复用边界。** 复用现有 ROS 2 环境、控制器管理器、JTC 和生命周期思路。[单轴控制器](../src/single_axis_control/src/controller.cpp) 中按控制周期接入 JTC、切换与保持的设计可参考。单轴 `RobotInterface.read/write`、米制位置序列、100 Hz、[effort PID 4/0/4](../src/single_axis_control/config/controllers.yaml) 以及原 `/scheduler/stop`、`/scheduler/reset` 服务仍属于单轴。机械臂独立使用七维末端动作和本回合反馈。

**等价回放。** 取 11B 原始 74 条环境动作（`artifacts/phase11b/original-M62SZei6/trial/S-00-0-00/S/00/report.json`），复原同一初态和稳定流程，原入口两次、新 OSC 后端一次。每次 74 次外层调用、1,850 个物理子步，第 74 步成功终止。四项最大偏差均为 0，分别是末端位置、相对旋转角、夹爪关节和黑碗位置。所有步并列，报告列第 1 步。回放直接读取已后处理的动作，不重新推理。逐项核对（`artifacts/phase11b/replay-48ex1wvm/comparison.json`）

## 11C.1 · 一条动作到底代表什么

| 本机组件 | 实测版本或状态 |
| --- | --- |
| macOS arm64 / ROS 2 | Pixi Python 3.14.11，Jazzy。模型与仿真用独立 Python 3.12.12、LeRobot 0.7.1、hf-libero 0.1.5、robosuite 1.4.0、MuJoCo 3.3.2、PyTorch 2.14.1 |
| controller_manager / hardware_interface | 4.50.0，硬件插件已加载 |
| joint_trajectory_controller / joint_state_broadcaster | 4.43.1，七轴接口测试均 active |
| kdl_parser / orocos_kdl_vendor / Orocos KDL | 2.11.0 / 0.5.2 / 1.5.4，实际编译并执行 |
| cartesian_trajectory_controller、kinematics_interface_kdl、mujoco_ros2_control | 当前 ament 索引未找到，未切换 ROS 发行版。本次只实现 KDL + JTC |
| SmolWAM | timiiowolabi/SmolWAM，权重 c269c6e3a9c113b2b04187daf977c09486e2eadc，代码 dde1e5bfe35c439499343c6d70e9cd32c96d0b36，MPS FP32 |

依赖清单（`artifacts/phase11c/kin-dependencies.json`） · 实际控制器与资源（`artifacts/phase11c/mock-acceptance.cli.log`） · 机械臂、执行器与完整固定变换（`artifacts/phase11c/kin-geometry.json`）

按真实首条动作读数，前三维为世界坐标系平移，接下来三维为轴角增量，最后一维驱动夹爪。夹爪 -1 张开、+1 闭合。

| 位置 | XYZ | 旋转 | 夹爪 |
| --- | --- | --- | --- |
| 模型内部归一化值 | 0.233679, 0.164507, 0.035587 | −0.167396, 0.011781, −0.013484 | −1.006337 |
| 作者实现反归一化、夹爪二值化，调度器取出 | 0.219074, 0.154225, 0.033363 | −0.002635, 0.004418, 0.000373 | −1 |
| 环境入口 | 与上一行逐项相同 | 与上一行逐项相同 | −1 |
| 手臂裁剪至 ±1 并缩放 | +10.954, +7.711, +1.668 mm | −0.001317, +0.002209, +0.000186 rad | 独立处理 |

缩放上限为 0.05 m 和 0.5 rad。位置以此步开始时的实测控制点为基准，从 (−0.211243, −0.011091, 1.174248) m 得到 (−0.200289, −0.003380, 1.175916) m。非零转角左乘当前旋转矩阵，零转角沿用上次目标方向。B 复用相同换算，手臂不计算 OSC 力矩。原始动作及目标矩阵（`artifacts/phase11c/kin-replay.json`）

## 11C.2 / 11C.3 · 解出关节目标，再确认参考轨迹

从实际装载的 MountedPanda MJCF 提取到 `gripper0_grip_site` 的链，生成同一份 URDF（`artifacts/phase11c/kin-arm.urdf`） 供 KDL 和桥接端使用。基座世界位置 (−0.66, 0, 0.912) m，朝向为单位矩阵，法兰到控制点沿 Z 轴 97 mm 并绕 Z 轴转 −90°。按 `robot0_joint1…7` 映射 qpos 和关节限位，转动关节零位均为 0。检查过顺序打乱再恢复、三姿态正解和 74 步目标转换。三个姿态的最大正解误差约 7.3×10⁻¹⁶ m、3.7×10⁻¹⁴° 以内。新后端在该对照中写入 0 次。

| rad | 关节 1 | 2 | 3 | 4 | 5 | 6 | 7 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 实测起点 | −0.000131 | −0.170836 | −0.024106 | −2.452567 | −0.006121 | 2.225902 | 0.767745 |
| 基座 X +5 mm 的解 | 0.000088 | −0.156196 | −0.024056 | −2.436661 | −0.005653 | 2.224632 | 0.767644 |
| 首条真实抓取动作的解 | 0.007542 | −0.140741 | −0.014396 | −2.414369 | −0.003954 | 2.215566 | 0.783319 |

[运动学](../scripts/phase11c/kinematics.py) 以实际关节角为初值，[KDL NR_JL + 伪逆](../scripts/phase11c/kin/chain.cpp) 带上下限。5 mm 目标为 (−0.206243, −0.011091, 1.174248) m，方向不变，解回算误差 1.75×10⁻⁹ m、8.84×10⁻⁹°。首条动作回算 1.22×10⁻⁷ m、1.11×10⁻⁵°。不可达、非有限值、起点越限、关节跳跃大于 0.5 rad 四种用例均拒绝。雅可比最小奇异值低于 10⁻⁵ 的拒绝分支未独立造例。没有做碰撞规划。

独立 GenericSystem 测试（`artifacts/phase11c/mock-acceptance.json`） 在 /phase11c_mock 用 100 Hz 仿真钟，七个 position 资源均被 JTC 占用。600 ms 目标在 610 ms 时收到成功结果，反馈等于表中第二行。四条 200 ms 轨迹每 50 ms 替换，均在下一拍朝新目标运动，随后保持 25 个采样。独立 桥接插值测试（`artifacts/phase11c/bridge-summary.json`） 使用合成关节读数，76 拍最大参考误差 4.44×10⁻¹⁶ rad，新实例无旧目标。以上两项只验证命令与参考。

## 11C.4 · 用同一台仿真机械臂验证动力学

| 频率 | 真实执行顺序 |
| --- | --- |
| 每个策略步 20 Hz | 只调用一次 env.step，JointServo.set_goal 按当前位姿换算一次增量，KDL 解出七关节角。第一拍提交一个 50 ms 轨迹点，末速度为 0 |
| 每个物理子步 500 Hz | 读取当前 q、dq 和 MuJoCo 时间 → [管道](../scripts/phase11c/jtc.py) → [LiberoPorts.read](../scripts/phase11c/bridge/hardware.cpp) → [ControllerManager.update 与 JTC](../scripts/phase11c/bridge/main.cpp) → write 返回绝对关节参考 |
| 同一子步 | JointPositionController 用质量矩阵、关节 PD 和一次偏置补偿产生力矩。SingleArm.control 限幅，刷新夹爪，写 ctrl。原环境推进 2 ms |
| 25 个子步完成 | 返回原场景的相机、状态和任务判据。模型等待期间不推进仿真 |

JTC 由 C++ 子进程同步调用，使用原生 JointTrajectory 验证和插值，关闭外部命令订阅与 Action 入口，防止第二个发送源。进程只返回参考角。物理、接触、相机和任务对象均在 LIBERO 进程。JTC position 不加 PID。底层关节伺服固定 Kp 150、阻尼比 1，Kd 约 24.495，向 7 个单位传动比的力矩电机输出 N·m。两个夹爪位置伺服保留原配置。控制管理器的通用限幅关闭，URDF 的速度和力矩字段为占位值。KDL、JTC 参考检查使用真实关节位置范围，实际电机用 MJCF 力矩限制。未验证实机速度、碰撞安全或墙钟硬实时。

无接触诊断（`artifacts/phase11c/diagnose-mx2o72hn/summary.json`） 共 75 个策略步，实数 1,875 次 JTC 更新、1,875 次物理推进、0 次 OSC 力矩调用、0 次饱和。保持 6 步漂移约 0.011 mm，随后在 1.2 秒内重复跟踪同一固定世界目标，每次只请求剩余位移。实测位移 (+4.826, −0.130, −0.085) mm，三维误差 0.233 mm、姿态误差 0.035°。返回误差 0.258 mm，闭爪和开爪后指间距分别为 21.45、58.82 mm。最后单独走原记录的前 5 步。重置后旧代次命令被拒绝。

| 策略步 | 目标 X / 实测 X，mm | 关节 2 参考 / 实测，rad | 碗位置，mm |
| --- | --- | --- | --- |
| 7，开始平移 | −206.243 / −211.036 | −0.156196 / −0.170113 | −63.474, 202.026, 898.404 |
| 30，完成平移诊断 | −206.243 / −206.417 | −0.156196 / −0.156794 | −63.474, 202.026, 898.404 |

诊断视频（`artifacts/phase11c/diagnose-mx2o72hn/episode.mp4`） · 每步状态（`artifacts/phase11c/diagnose-mx2o72hn/joint_steps.json`） · 每拍数据（`artifacts/phase11c/diagnose-mx2o72hn/ticks.npz`）

## 11C.5 · 真正抓碗

固定起点配对记录（`artifacts/phase11c/pair-sdbL12Pw/comparison.json`）核对了 seed 42、实际初态和稳定后的状态哈希、主相机、腕部相机、9 维状态、文本特征、模型和控制配置。指令为 `pick up the black bowl between the plate and the small ramekin and place it on the plate`。每批最多 16 步，预算 280 步，FP32 同步。两边均重新取图推理。墙钟从第一条策略请求前到终止，包含推理、仿真和节拍等待，排除预热、加载、准备环境和桥接进程启动。

| 实测项目 | A · OSC | B · KDL + JTC |
| --- | ---: | ---: |
| LIBERO / 终止 / 截断 | true / true / false | true / true / false |
| 模型调用 / 策略步 / 控制周期 | 5 / 74 / 1,850 | 12 / 185 / 4,625 |
| 仿真时间 / 回合墙钟 | 3.70 / 6.05 s | 9.25 / 14.64 s |
| 位姿目标独立复算最大偏差 | 0 mm / 4.21×10⁻⁷° | 0 mm / 5.36×10⁻⁷° |
| 每 50 ms 末实际对该步目标的平均误差 | 32.620 mm / 1.320° | 30.429 mm / 1.204° |
| 同一指标的最大误差 | 44.414 mm / 3.307° | 50.036 mm / 3.694° |
| 逆解失败 / 步末关节到限或越限 | 不适用 / 0 | 0 / 0 |
| 任一手臂关节力矩请求超出范围的周期数 | 0 | 25，首次在第 24 步 |
| JTC 接收 / 后续换段 / 提前覆盖 | 不适用 | 185 / 184 / 0 |
| 结束时碗在盘上并脱离夹爪 | 否 | 是 |
| 结束时额外的低速判据满足 | 否 | 否 |

B 全程逆解回算最大误差 0.00116 mm、0.000036°。每段第 25 拍的 JTC 参考都等于关节目标，但步末实测关节误差最大 0.187 rad。跟踪误差按各自运动中的即时目标计算，两个回合长短、接触阶段和后续指令都不同，不能直接据此评价哪一个控制器精度更好。

| 事件，步号及碗的世界 XYZ，mm | A · OSC | B · KDL + JTC |
| --- | --- | --- |
| 首次闭爪指令 | 35 · (−63.47, 202.03, 898.40) | 57 · (−63.47, 202.03, 898.40) |
| 首次夹爪接触碗 | 39 | 98 |
| 双指接触且抬升至少 30 mm | 51 · (−40.91, 172.79, 935.32) | 145 · (−27.12, 194.14, 933.41) |
| 抬起后的首次开爪指令 | 终止前未发生 | 175 · (36.18, 210.20, 913.72) |
| 抬起后首次脱离夹爪 | 终止前未发生 | 176 · (36.30, 210.12, 914.58) |

**先看第 1 步，再看第 17 步。** 两组前 16 条指令完全相同。首步要求 X 增量 10.954 mm，50 ms 后实际分别前进 1.073 mm 和 0.474 mm。第 17 步开始，模型已依据不同现场发出不同动作。B 第 57 步闭爪，第 84 步又张开，直到第 98 步才首次接触碗。额外 111 步、7 次推理和更晚的抓取是直接观测到的差异。尚未单独分离插值、伺服增益、接触或策略反馈各自的影响。没有调参或把提前开爪当作放好。

两组都严格在原生成功处停下。A 末帧夹爪仍接触碗。B 末帧已经离爪，未满足额外的低速检查。未在终止后补帧，没有验证长期稳定性。单个初态无法推断成功率。

OSC 全量轨迹（`artifacts/phase11c/pair-sdbL12Pw/osc/S-00-0-00/S/00/report.json`） · JTC 全量轨迹（`artifacts/phase11c/pair-sdbL12Pw/kdl-jtc/S-00-0-00/S/00/report.json`） · 关节目标与实测（`artifacts/phase11c/pair-sdbL12Pw/kdl-jtc/S-00-0-00/S/00/joint_steps.json`） · 500 Hz 周期数据（`artifacts/phase11c/pair-sdbL12Pw/kdl-jtc/S-00-0-00/S/00/ticks.npz`）

## 分项复现与回归

在工作区根目录使用本机已配置的环境。运动学对照与小动作诊断读取 11B.1 已归档动作。固定名的诊断报告会重新生成，正式闭环、回放和工具回归每次创建新目录。

```bash
scripts/phase11c/kin/build.sh
scripts/phase11c/bridge/build.sh
(
  export PYTHONPATH="$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo"
  export MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
  export HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false
  py="${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}"
  "$py" -B -m scripts.phase11.replay
  "$py" -B -m scripts.phase11c.check_kinematics
  "$py" -B -m scripts.phase11c.bridge.verify
  "$py" -B -m scripts.phase11c.diagnose
)
ROS_DOMAIN_ID=141 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST pixi run --as-is python scripts/phase11c/mock/verify.py artifacts/phase11c/kin-5mm.json artifacts/phase11c/mock-acceptance.json
.rpent-venv/bin/python -B -m scripts.phase11.regression --normal
.rpent-venv/bin/python -B -m scripts.phase11.regression
```

| 验证 | 结果与边界 |
| --- | --- |
| [记录后端测试](../src/robot_policy_demo/test/test_arm_execution.py) | 应用实际调度器，策略与后端使用替身。同步与异步都依次收到两条动作，停止后仍为两次。维度错误、NaN、Inf 均零调用。旧代次、终止、截断、缺反馈和步进异常均有测试 |
| 策略、执行、调度与时序测试（`artifacts/phase11c/pair-gpnV6M3l/unit.log`） / 工具与恢复测试（`artifacts/phase11c/pair-gpnV6M3l/tools.log`） | 59 项 / 22 项通过。另有 1 项场景探针测试（`artifacts/phase11b/integration-D5UJUsGv/motion.log`） 通过 |
| 原生后端同步和异步（`artifacts/phase11b/integration-D5UJUsGv/closed/index.html`） | 74 步和 73 步均成功。KDL + JTC 的本次配对只跑同步 |
| 09C 正常（`artifacts/phase11/regression-h_jgdgt9/dialog.json`） / 09D 中断（`artifacts/phase11/regression-7565l01u/dialog.json`） | 脚本分发，默认 OSC，真实模型和物理。观察和预览均零步进。正常 142 + 114 步。中断 142 + 5 + 103 步，最后只恢复黄油一次。两轮环境均成功，黄油稳定计数 0/5，额外稳定判据仍待确认 |
| 单轴测试（`artifacts/phase11c/mock-single-axis-ctest.log`） / 真实单轴链路（`artifacts/phase11c/mock-single-axis.json`） | CTest 3 项、原 JTC effort 集成 17 项通过。[单轴与七轴 mock 复现](../scripts/phase11c/mock/README.md) |

## 修改位置与回退

- 11B 的新执行会话及测试在 `src/robot_policy_demo/robot_policy_demo/arm_execution.py`、`src/robot_policy_demo/test/test_arm_execution.py`。组装位置为 `scripts/phase06/run.py`。只读记录、回放、工具回归见 `scripts/phase11/{record_original,replay,tool_smoke}.py`。
- `scripts/phase09e/{run,scene,verify}.py` 与 `scripts/phase11/{run,analyze}.py` 传递配置或核对真实控制器。RPent 工具参数、权重、模型处理、队列和调度算法维持原样。
- `scripts/phase11c/` 下的 `kin/`、`kinematics.py` 负责解算，`bridge/`、`jtc.py` 负责 JTC 与硬件端口，`backend.py` 切换唯一手臂控制源。其余为独立诊断、mock、配对脚本与对照分析。说明在本页和根 README。
- 回退时结束当前回合，在新回合使用 `--arm-backend osc` 或省略后端参数。若希望绕过新接口复查原环境，可用 `scripts.phase11.replay --original-only`。不在线热切换，不并行写电机，不把模拟器停止解释成硬件急停。

参考实现可查 [Jazzy JTC 文档](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)、[Orocos 带限位逆解源码](https://github.com/orocos/orocos_kinematics_dynamics/blob/master/orocos_kdl/src/chainiksolverpos_nr_jl.hpp)、[Lyrical 笛卡尔控制器](https://control.ros.org/lyrical/doc/ros2_controllers/cartesian_trajectory_controller/doc/userdoc.html)。上文数字均来自本机实验。
