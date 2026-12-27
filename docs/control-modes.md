# 从控制模式到可替换本体

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

先看一件事。手腕正在转动，想把位置控制换成速度控制，滑轨能不能继续前进？

## 2.1.3　先在两个关节上换控制权

```text
                   Controller Manager  ·  100 Hz
                   同一命令接口只能被独占一次
                  ↙                         ↘
    axis  直线滑轨                      wrist  旋转关节
    速度控制器一直工作                   位置 → 速度 → 力矩
    0.45 m/s                           0.9 rad → −0.75 rad/s → 2 N·m
                  ↘                         ↙
                 SystemInterface  ·  每个关节只用一种命令
                       ↓                 ↑
                两个独立物体          /joint_states
```

这里有两种不同的限制。第一种由 [Controller Manager](https://control.ros.org/jazzy/doc/ros2_control_demos/example_3/doc/userdoc.html) 检查。两个控制器都想写 `wrist/position`，后来的申请会被拒绝。第二种由[本项目的硬件驱动](../src/single_axis_control/src/hardware.cpp)检查。虽然 `wrist/velocity` 还空着，手腕已有位置控制器在写。这个驱动约定同一关节同时只能用一种命令，所以直接申请速度也会失败。不同关节可以同时用不同模式，状态接口可以共享读取。

交接使用一次 `STRICT` 请求同时释放旧接口、申请新接口。[prepare](../src/single_axis_control/include/single_axis_control/mode.hpp) 先检查整组申请。通过后，perform 在控制周期内只重置换手关节的命令。位置指令初始化为当前位置，速度和力矩指令初始化为零。物理位置与速度保留。释放后空闲的关节用位置伺服保持释放时的位置。这里验证了资源冲突时整组拒绝，未覆盖任意插件启动失败时的事务回滚。

| 命令 | 滑轨单位 | 转轴单位 | 这套模拟驱动器如何处理 |
| --- | --- | --- | --- |
| position | m | rad | 用位置误差和实际速度算力或力矩，默认 Kp 和 Kd 都为 4 |
| velocity | m/s | rad/s | 用速度误差乘以 Kv，默认 Kv 为 4 |
| effort | N | N·m | 直接将力或力矩交给动力学模型 |

### 自动演示

在仓库根目录运行。单独看双轴实验可用第一条。第二条覆盖两个本体、双轴实验和单轴系统，第三条读取两份双轴报告绘图。

```sh
pixi run --locked verify-modes --plant mujoco
pixi run --locked verify-hardware
pixi run --locked plot-modes
```

双轴运行时换控制模式的实测曲线（`artifacts/modes/mujoco.png`）

读图时先看最下面一行。滑轨一直跟踪 0.45 m/s。再看第一行，转轴先正转，再按速度命令反转。切入力矩模式后先等约 0.1 s 才施加 +2 N·m。零力矩期间角速度仍是负值，施加正力矩后角速度才逐渐回到零并变正。这段惯性说明交接时没有清空物理速度。力矩本身可以突变，当前没有做无冲击切换。

### 手动试一次

终端 A 启动实验，等待“仿真就绪”。这里只启动双轴仿真和官方 Forward 控制器，命令接口初始空闲。退出按 Ctrl+C。

```sh
# 在仓库根目录运行
pixi run --locked demo-modes --plant mujoco --domain 145
```

终端 B 用同一 ROS 域，先让滑轨与转轴分别接受速度和位置指令。

```sh
# 在仓库根目录运行
export ROS_DOMAIN_ID=145 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
pixi run --locked ros2 control switch_controllers --strict --activate axis_velocity wrist_position
pixi run --locked ros2 topic pub --once /axis_velocity/commands std_msgs/msg/Float64MultiArray '{data: [0.45]}'
pixi run --locked ros2 topic pub --once /wrist_position/commands std_msgs/msg/Float64MultiArray '{data: [0.9]}'
pixi run --locked ros2 control list_hardware_interfaces
```

试着抢占手腕。第一条应被拒绝，第二条仍能看到 `axis/velocity` 和 `wrist/position` 显示为 `claimed`。

```sh
pixi run --locked ros2 control switch_controllers --strict --activate wrist_velocity
pixi run --locked ros2 control list_hardware_interfaces
```

把停旧和启新放在同一条命令里，再检查占用。最后释放两个关节。

```sh
pixi run --locked ros2 control switch_controllers --strict --deactivate wrist_position --activate wrist_velocity
pixi run --locked ros2 topic pub --once /wrist_velocity/commands std_msgs/msg/Float64MultiArray '{data: [-0.75]}'
pixi run --locked ros2 control switch_controllers --strict --deactivate wrist_velocity --activate wrist_effort
pixi run --locked ros2 control list_hardware_interfaces
pixi run --locked ros2 topic echo --once /joint_states
pixi run --locked ros2 control switch_controllers --strict --deactivate wrist_effort axis_velocity
```

手动流程只交接到零力矩。要看非零力矩，运行上面的自动演示即可。Forward 会保持最后一条指令，力矩不归零时无摩擦的转轴会一直加速。此实验仅用于仿真。

## 2.1.4　让同一控制器驱动两种本体

```text
System 2  RPent → MotionClient
              ↓ MoveTo 目标              ↑ 实测反馈与终态
System 1  Policy Runtime
              ↓ 定时位置轨迹              ↑ 实际状态和执行进度
System 0  Forward Position 或 JTC Position / Velocity / Effort
              ↓ 一种命令                 ↑ 位置、速度、力
Robot     hardware_interface::SystemInterface
              ├─ simple   自研半隐式欧拉积分
              └─ mujoco   MJCF → 关节电机 → mj_step
```

单轴控制对照用 `verify-goals` 重跑固定路线，控制器和本体在启动时选定。自然语言任务从 [RPent 演示](rpent.md) 启动。双轴实验单独验证运行中交接，不在执行 System 1 的途中换 JTC。两条路径复用相同的[硬件插件](../src/single_axis_control/hardware.xml)。更换本体无需修改 System 1 或 System 2。

```sh
pixi run --locked verify-goals --plant simple --controller jtc_velocity --goals 3 1 10 --inference-delay-ms 100
pixi run --locked verify-goals --plant mujoco --controller jtc_velocity --goals 3 1 10 --inference-delay-ms 100
pixi run --locked verify-goals --plant mujoco --controller jtc_effort --goals 3 1 10 --inference-delay-ms 100
```

[MuJoCo 后端](../src/single_axis_control/src/mujoco_plant.cpp)按关节名查找位置、速度和执行器，不依赖关节排列。驱动器将命令换算为广义力，写入 `ctrl`，每拍调用一次 [mj_step](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-step)，从 `qpos`、`qvel`、`qfrc_actuator` 读取结果。[单轴](../src/single_axis_control/config/axis.xml)与[双轴模型](../src/single_axis_control/config/two_axes.xml)固定步长 10 ms，默认滑轨质量 1 kg，转轴惯量 1 kg·m²。关闭重力、摩擦和接触，两个关节独立。这里验证的是物理引擎替换，尚未测试耦合机械臂、碰撞或真机。

### 本机验收

- [双轴验收](../scripts/verify_modes.py)对自研本体（`artifacts/modes/simple.json`）和 MuJoCo（`artifacts/modes/mujoco.json`） 各通过 23 项检查。检查了实际激活的插件、控制器占用、硬件接口和运动结果。双轴申请中若手腕冲突，滑轨仍为空闲，手腕原指令继续生效。重新激活后未重放旧力矩。
- 端到端验收（`artifacts/modes/acceptance.json`）覆盖 2 种本体 × 4 种控制器 × 100、400 ms 两种推理延迟，共 16 组。400 ms 时首批能完整走完。分别比较每个控制器在两套本体上的前 50 拍，实测位置、速度、力最大绝对差均为 0。该比较不包括墙钟时延和后续异步换批。
- [动力学单测](../src/single_axis_control/test/mujoco_plant_test.cpp)对 1 kg 和 2.5 kg 分别验证 400 拍，与自研积分结果的差值小于 1e−12。另验证双轴反序映射、错误模型和输入。三项 CTest 均通过。

MuJoCo 三站任务使用 100 ms 模拟推理延迟。下表保留迁移到 ROS 2 Action 前的实测位置，耗时按第一站目标确认至末站保持确认计算，不含启动。每种配置运行一次。

| 控制器 | 3 m | 1 m | 10 m | 耗时 | 末站保持 |
| --- | ---: | ---: | ---: | ---: | --- |
| JTC Velocity（`artifacts/modes/route-mujoco-velocity.log`） | 3.00069 | 0.99938 | 10.00043 | 79.52 s | 已确认 |
| JTC Effort（`artifacts/modes/route-mujoco-effort.log`） | 3.00102 | 0.99900 | 10.00077 | 80.23 s | 已确认 |

资源冲突测试故意触发拒绝日志。另有本机已知的 `pal_statistics` 退出日志，发生在硬件报告 shutdown 成功之后，三站演示退出码均为 0。本地报告保存在被 Git 忽略的 `artifacts/modes/`，三站日志需要单独运行并重定向输出。

### 下一步可以从哪里接入

- **真实机器人**可以实现 [SystemInterface](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html)，由 `read` 读编码器等状态，`write` 下发设备支持的命令。把对应 URDF、控制器配置交给 [launch_manager](../scripts/ros2_control_backend.py)。当前 CLI 只允许两个仿真插件。接真机仍需处理设备协议、量纲、限位、急停和丢指令保护。
- **学习型控制器**可先在双轴仿真订阅 `/joint_states`，按关节名取实际状态，激活 `wrist_effort` 后向 `/wrist_effort/commands` 发 `Float64MultiArray`，单元素单位 N·m。这条命令通路已通过固定力矩验证，尚未接神经网络。要在控制循环中运行，可实现 `controller_interface::ControllerInterface`，用 `mode_configuration()` 取得配置并注册插件，交给 `launch_manager`，同样申请独占的命令接口。模型若只输出带时间的位置轨迹，可继续走 System 1。
