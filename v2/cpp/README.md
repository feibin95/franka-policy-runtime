# C++ 版 SmolVLA 机械臂策略执行系统

> `artifacts/` 为本地生成的实验文件，未随仓库发布。

任务是让模拟机械臂从木柜上拿起黑碗，放到盘子上。Mac 上有三个独立的 C++ ROS 2 进程。模拟器给策略看当前场景，策略提出动作，Guard 检查通过后执行端才会移动机械臂。每次重新决策都能看到上一组动作在物理世界里造成的变化。

## 一个回合如何运行

```mermaid
flowchart LR
    S["仿真执行端 · MuJoCo"] -->|"图像、机器人状态、任务"| P["策略 · LibTorch / SmolVLA"]
    S -->|"同一份观测与时间戳"| G["执行保护 · Guard"]
    P -->|"动作建议、独立心跳"| G
    G -->|"放行的动作组、定期更新的许可"| S
```

| 进程 | 输入 | 工作 | 输出 |
| --- | --- | --- | --- |
| 策略 | 两张 256 × 256 RGB 图像、8 个机器人状态量、任务指令 | C++ 归一化输入，通过 LibTorch 运行 SmolVLA，再把动作还原为控制器使用的数值 | 模型生成 50 步，策略向 Guard 提交前 10 步。[推理](policy/policy.cpp) · [ROS 节点](nodes/policy_node.cpp) |
| Guard | 观测、动作建议、策略心跳 | 核对代号、观测编号、时间戳、响应期限和动作有效性，定期续发或撤销许可 | 放行的动作组与执行许可。[Guard](guard/src/execution_guard.cpp) |
| 仿真执行端 | 放行的动作组、许可 | 每步前核对许可与观测年龄，将 7 个数解释为末端平移、旋转和夹爪动作。控制器计算关节力矩，MuJoCo 更新物理状态 | 场景相机图像、腕部相机图像、机器人状态及任务是否成功。[执行端](nodes/episode.cpp) · [控制器](sim/osc.cpp) · [物理与相机](sim/sim.cpp) |

推理使用官方 LIBERO 微调权重 `lerobot/smolvla_libero@1611e7bf8e0769ca05e39c7604fdee32a96dd82d`。离线准备时，Python 导出权重计算图，把这条固定英文指令编码进图，并保存初始化后的随机数状态。C++ 每轮输入当前图像、状态和新采样的噪声，执行视觉模型和 10 次去噪。仿真从 LIBERO 初始状态 0 的实际预热终点起步，恢复 MuJoCo 编译模型、积分状态和夹爪控制器状态。导出的模型图和场景资产可重复使用。模型清单（`../artifacts/native-assets/manifest.json`） · [场景准备](../tests/parity/capture.py)

## 在这台 Mac 上复现

以下命令从 `~/ros2_ws/v2` 执行。工作区使用 Pixi 的 ROS 2 Jazzy 工具链、已有实验环境里的 LibTorch 与 MuJoCo 3.3.2、macOS OpenGL，以及系统安装的 json-c。C++ 推理运行在 CPU，使用 FP32 和 6 个计算线程。

```bash
cd ~/ros2_ws/v2
pixi run --locked run-cpp
pixi run --locked test-cpp
```

本机已有资产。需要从缓存权重与 LIBERO 资源重新导出时，先运行 `pixi run --locked prepare-cpp`。构建完成后，`bash cpp/run.sh episode` 可直接启动三个二进制。普通回合的报告写入 `artifacts/cpp-run/`，验收证据写入 `artifacts/cpp-acceptance/`。测试驱动用 Python 发起验收和读取报告。正常回合的动态加载记录覆盖三个进程，策略加载 LibTorch，仿真加载 MuJoCo，三者均使用 rclcpp。[启动器](run.sh) · [验收脚本](../tests/accept_cpp.py)

## 本机验收

本次验收从 `v2/` 执行 `pixi run --locked test-cpp`。迁移前的结果也可查阅。历史验收记录（`../artifacts/native/summary.json`）

下表采用同一个黑碗任务、初始状态 0、随机种子 42。固定动作回放用于比较两套仿真；闭环回合每轮都由 C++ 策略读取新观测并重新决策，因此两种实验分别统计步数。

| 验证 | 做法与实测结果 |
| --- | --- |
| 模型算得对吗 | 用两组不同的双相机图像与机械臂状态，给 Python 和 C++ 相同的随机数起点。两组共 140 个执行动作分量逐项比较，最大绝对差为 0。推理对照（`../artifacts/cpp-acceptance/policy-parity.json`） |
| 仿真做的是同一件事吗 | 把 Python 成功回合的全部 114 步动作原样交给 C++。两边均在第 114 步首次成功。8 维状态的最大绝对误差为 0.00081，两路图像平均绝对像素误差分别为 0.30 和 0.90，像素范围是 0 到 255。仿真对照（`../artifacts/cpp-acceptance/sim-parity.json`） |
| 真正闭环能完成吗 | C++ 自己取图、算动作并操纵机械臂。一次正常回合调用模型 16 次，执行 152 步后把碗放上了盘子。报告逐组记录观测到命令的时间、每步耗时与最终步数。实时闭环（`../artifacts/cpp-acceptance/episode.json`） |
| 模型回复太晚怎么办 | 故意延迟首组推理。Guard 超时后撤销许可，显式 reset 后实际收到旧推理结果，旧命令数为 0。新观测触发的动作最终完成任务。超时恢复（`../artifacts/cpp-acceptance/timeout.json`） |
| 执行到一半进程退出怎么办 | 分别在动作组内杀掉策略或 Guard 进程。执行端停住并丢弃剩余动作，两次采样确认 MuJoCo 时钟、步数和机器人状态相同。重启并显式 reset 后完成任务。故障注入时加长了步间等待，以观察许可失效。策略退出（`../artifacts/cpp-acceptance/policy-loss.json`） · Guard 退出（`../artifacts/cpp-acceptance/guard-loss.json`） |
| 消息约束还有效吗 | 12 项独立 ROS 消息测试通过，覆盖重复、迟到、非法动作、心跳丢失和旧代号重放。消息测试（`../artifacts/cpp-acceptance/contract.json`） |

这组实验验证固定任务的集成、行为对照和故障恢复。速度数据采用 Mac CPU 上的真实闭环，模型加载和预热单独完成。跨语言速度结论需要在相同设备和负载下另做比较。完整验收记录（`../artifacts/cpp-acceptance/summary.json`）
