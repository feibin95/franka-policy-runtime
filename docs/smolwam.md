# SmolWAM 在 09C 的同场景对照

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

视频和未来画面对照（`artifacts/wam/index.html`） · 逐次数据（`artifacts/wam/comparison.json`） · 真实 RPent 调用（`artifacts/wam/live-omac5mbb/planner.json`）

这台 M4 Pro（24 GB）可以使用 MPS 直接运行 SmolWAM。09C、09D 和整句实验默认使用 SmolWAM。工具仍叫 `execute_vla`，需要复现历史 SmolVLA 记录时传入 `--backend smolvla`。两件入篮由 LIBERO 原生条件判定。09C 另外要求两件均松爪、低速且连续稳定 5 步，本次所有环境成功回合都在满足入篮条件时终止，最后一件的稳定性未核实。

## 实验设计

固定 libero_10 中的 LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket，任务 1，初态 0，seed 42，初始化稳定 10 步。全部对照的仿真状态摘要相同（ace7ae43 开头）。RPent 所见 900 px 初始图也相同。单次运动最多 280 步，整轮 520 步，20 Hz 相对 OSC。视频按仿真时间记录，不重复插入等待帧。

```text
RPent 看图并选一件 → execute_vla(instruction) → System 1 B 组同步调度 → LIBERO
                                     ↓
                     可选 SmolVLA 或 SmolWAM
```

另做独立的整句对照。将环境完整任务 "put both the cream cheese box and the butter in the basket" 交给 System 1，跳过 RPent 和中途切换。仍然逐块重新看图、推理。完整描述匹配基准的标准指令，不能据此证明对任意同义指令都有效。

| 入口 | SmolVLA | SmolWAM |
| --- | --- | --- |
| 自主选序，都先选黄油 | 旧回合（`artifacts/phase09c/live-8_6x_o2m/episode.mp4`） 280 步失败 | 本次（`artifacts/wam/live-d2ti2de2/episode.mp4`） 280 步失败，222 步误抓奶酪盒 |
| 指定奶酪盒先，RPent 两次调用 | 旧回合（`artifacts/phase09c/live-rj3tjh_g/episode.mp4`） 141+280 步，只完成奶酪盒 | 本次（`artifacts/wam/live-omac5mbb/episode.mp4`） 142+114 步，环境成功 |
| 同顺序固定脚本，本轮复测 | 421 步（`artifacts/phase09c/fixed-rzh_xco7/episode.json`），环境失败 | 256 步（`artifacts/wam/fixed-41rw08ht/episode.json`），环境成功 |
| 整句直推，本轮实测 | 227 步（`artifacts/wam/whole-smolvla-veyorf37/B/00/report.json`），17.73 秒，23 块 | 241 步（`artifacts/wam/whole-smolwam-602u8lg2/B/00/report.json`），21.49 秒，16 块 |

两组整句均先抓奶酪盒后抓黄油，LIBERO 均返回成功。执行墙钟时间不含加载模型和启动环境。整句实验 System 1 首次请求到推理返回的耗时与后续各块一起取中位数，SmolVLA 216 ms，SmolWAM 550 ms。两者的原生执行窗口与视觉处理不同，仅比较实际配置，不能单独归因于模型架构。固定脚本和对应的两次 RPent 调用逐段动作数组完全相同。本次只测一个初态。

在 SmolWAM 第二次调用（`artifacts/wam/live-omac5mbb/result-2.json`） 前，第一段结束时仿真时间和当前时钟均为 7.60 秒，PID、物体、关节和相机相同，旧队列清空。第 209 步抓起黄油，第 256 步黄油松爪入篮时速度仍有 1.18 m/s。环境成功，RPent 保留 unknown。自主选序的 失败日志（`artifacts/wam/live-d2ti2de2/planner.json`） 中第一次 finish 的状态 failed 不在枚举内，模型改成 incomplete。核验器给出 WARN，确认只有一次运动。两次已接受的 finish 和重复动作仍然报错。

## 复现

使用已有阶段 06 仿真环境和阶段 09C 的 RPent 环境。首次准备按固定提交下载约 4.47 GB 文件（本机已缓存），后续策略推理离线运行。规划器沿用现有 Codex 登录与 GPT-6.2 Sol，真实选择可能变化。

```bash
# 在仓库根目录运行
python3 -B -m scripts.wam.prepare
scripts/phase06/mac.sh --wam-probe

# 真实 RPent
caffeinate -i .rpent-venv/bin/python -B -m scripts.phase09c.run --backend smolwam --instruction '把黄油和奶油奶酪盒都放进篮子里。'
caffeinate -i .rpent-venv/bin/python -B -m scripts.phase09c.run --backend smolwam --instruction '先把奶油奶酪盒放进篮子里，再把黄油放进同一个篮子里。'

# 固定顺序，两种模型都不调用 RPent
.rpent-venv/bin/python -B -m scripts.phase09c.run --fixed --backend smolwam
.rpent-venv/bin/python -B -m scripts.phase09c.run --fixed --backend smolvla

# 整句诊断，两种模型均直接读取原生任务
scripts/phase06/mac.sh --whole --backend smolwam
scripts/phase06/mac.sh --whole --backend smolvla

# 复核本机已有记录
.rpent-venv/bin/python -B -m scripts.phase09c.verify artifacts/wam/{live-omac5mbb,live-d2ti2de2,fixed-41rw08ht} artifacts/phase09c/fixed-rzh_xco7
"${VLA_PYTHON:?请设置为仿真环境的 Python 可执行文件路径}" -B artifacts/wam/check_evidence.py
```

## 如何接入

- [准备文件](../scripts/wam/prepare.py) 固定 [SmolWAM 代码](https://github.com/iitimii/SmolWAM/tree/dde1e5bfe35c439499343c6d70e9cd32c96d0b36) 与 [权重](https://huggingface.co/timiiowolabi/SmolWAM/tree/c269c6e3a9c113b2b04187daf977c09486e2eadc)，校验模型、文本缓存、BERT 和 Wan VAE 大文件。按模型卡限非商业研究和教学。上游 [逐回合记录](https://github.com/iitimii/SmolWAM/blob/main/results/libero_full_smolwam.json) 的该任务 9/10 是标准整句、A100 评测，与本次分步实验分开。
- [适配器](../scripts/wam/driver.py) 使用双路 256 px RGB，恢复仅上下翻转，保留夹爪、末端位置和原始四元数共 9 维。SmolWAM 处理图像和反归一化，输出 16×7 相对 OSC，采用上游 16 步窗口和模型固定噪声。无动作探针（`artifacts/wam/probe-im6v1efl/probe.json`） 核对三种指令的有效 BERT 特征和首批动作，且双相机、状态与上游读取逐项相等。
- [整句对照](../scripts/wam/whole.py) 保存第一块的当前画面、模型预测和真实第 16 步画面。预测只用来观察，不能参与判定。主相机与腕部两路未来特征形状为 2×16×28×28。原始执行视频维持项目方向，模型输入图按上游约定，左右相反。
- [运行入口](../scripts/phase09c/run.py) 和 [场景](../scripts/phase09c/scene.py) 保持单一环境。正常路径至多两次运动，[09D](phase09d.md) 开启恢复时有一次额外机会。执行端继续复用 [System 1 调度](../src/robot_policy_demo/robot_policy_demo/libero_runtime.py) 与 [B 组步进](../scripts/phase06/run.py)。原先的归一化动作报告只用于 SmolVLA。SmolWAM 的 first.npz 保存已反归一化的 osc_chunk、实际文本特征与未来特征。
