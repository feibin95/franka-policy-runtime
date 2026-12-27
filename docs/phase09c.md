# 09C · 一句话、两次调用、一个连续场景

> `artifacts/` 路径相对于仓库根目录，指向本地实验产物，未随仓库发布。

四组实测与视频（`artifacts/phase09c/batch-KNA8tt2t/index.html`） · 逐次结果（`artifacts/phase09c/batch-KNA8tt2t/summary.json`） · 两次真实工具调用（`artifacts/phase09c/live-rj3tjh_g/planner.json`） · 完整连续视频（`artifacts/phase09c/live-rj3tjh_g/episode.mp4`）

**场景接续、真实工具调度、顺序切换和失败停止均有实测证据。两件同时入篮未通过。** 自由选择顺序时 RPent 先选黄油，第一件未抓起，结束于 0/2。指定先拿奶油奶酪盒时 RPent 在同一个会话里完成两次 VLA 调用，最终 1/2。

## 从一次请求看三个层次

```text
用户的完整请求 → System 2 · RPent 看图、选择一件
                         ↓
                  execute_vla(instruction)
                         ↓
                 System 1 · SmolVLA + 同步 B 组调度
                         ↓
                 同一 LIBERO 环境 · OSC + 物理步进
                         ↓
         交还单目标结果和新图 → RPent 决定继续或结束
```

[入口](../scripts/phase09c/run.py) 选定 libero_10 的 LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket。本机查询到 task_id=1，初态 0，seed 42。相机、物体和初态都由实验配置确定。启动后准备一次现场并稳定 10 步，两个目标都在篮外。每次最多 280 步，整轮读取环境预算 520 步。准备动作不计入策略步号。

[场景进程](../scripts/phase09c/scene.py) 保留同一个环境、模型和视频写入器。每次使用原 [episode](../scripts/phase06/run.py) 推进一段，模型为本地 SmolVLA LIBERO 1611e7bf，MPS，20 Hz 相对 OSC，预测 50 步、同步窗口 10 步。只在物理环境真实步进时写入一帧。影片按仿真时间播放，含初始帧，没有剪接或等待时重复帧。

[规划器](../scripts/phase09c/planner.py) 使用真实 GPT-6.2 Sol 和同一个 RPent 线程。沿用 09A 的无标注看图和图像回执校验，复用 [execute_vla](../scripts/phase07/execute_vla.py)。每次运动前核对前一张图片是否已回到 SDK。只回传执行状态、物品进度和新图，不提供场景名、标准任务文本或坐标。单个英文实参原样送进模型。只为该固定场景将单物体英文短语绑定到相应物理判据，无法绑定时停止。脚本顺序仅用于 --fixed。

## 真实记录

| 回合及调用 | 全局步 | 实际模型文本 | 奶油奶酪盒 / 黄油 | 停止原因 | 原生总判定 |
| --- | --- | --- | --- | --- | --- |
| 自主 live-8_6x_o2m（`artifacts/phase09c/live-8_6x_o2m/episode.mp4`） | 1–280 | pick up the butter and place it in the basket | 外 / 外 | 单次预算耗尽，停止 | false |
| 指定 live-rj3tjh_g 第一次（`artifacts/phase09c/live-rj3tjh_g/result-1.json`） | 1–141 | pick up the cream cheese box and place it in the basket | 内 / 外 | 松爪后稳定 5 步 | false |
| 同回合第二次（`artifacts/phase09c/live-rj3tjh_g/result-2.json`） | 142–421 | pick up the butter and place it in the basket | 内 / 外 | 单次预算耗尽 | false |
| 固定脚本 fixed-7izkcwi1（`artifacts/phase09c/fixed-7izkcwi1/episode.mp4`） | 1–141、142–421 | 同上两次 | 内 / 外 | 第一件稳定，第二件预算耗尽 | false |
| 限步 live-jqujpmnd（`artifacts/phase09c/live-jqujpmnd/planner.json`） | 1 | pick up the butter and place it in the basket | 外 / 外 | 首次预算 1 步，未发第二次 | false |

初始图（`artifacts/phase09c/live-rj3tjh_g/initial.png`） · 第一次结束（`artifacts/phase09c/live-rj3tjh_g/after-1.png`） · 第二次开始（`artifacts/phase09c/live-rj3tjh_g/before-2.png`） · 第二次结束（`artifacts/phase09c/live-rj3tjh_g/after-2.png`）

- 第 62 步抓起奶油奶酪盒，第 127 步脱离夹爪，第 130 步入篮，第 137–141 步稳定。第一段丢弃 9 个未发动作，队列和在途推理均清零。第 141 步结束与第二次开始时 PID 均为 60559，仿真时间均为 7.55 秒，物理状态摘要均以 f7946dcf 开头。关节、篮子、物体、双相机内容也相同。
- 同一个 SDK 线程收到第一步现场图后，约 5.19 秒后发起第二次调用。仿真进程等待约 5.28 秒，两者的计时起点不同。第一段 15 块、第二段 28 块，所有有效文本与本次工具参数一致。epoch 从 1 变为 2，第二段局部步号从 0 重新计数，完整视频 422 帧。固定脚本与指定顺序回合的两段实际动作数组均逐项相同。
- 自主顺序的失败回合在第 117 步短暂碰到奶油奶酪盒，没有接触黄油。在连续回合的第二段，夹爪 280 步内从未接触黄油，奶油奶酪盒一直在篮内。未观察到目标抓握或滑落。可以定位到接触目标之前，现有记录不能确定更早哪一拍开始偏离，也不能确定策略失败的根因。
- [逐步判据](../scripts/phase09b/metrics.py) 分开记录两个原生 In 条件、夹爪脱离、线速度 ≤0.03 m/s、角速度 ≤0.5 rad/s 和连续 5 步稳定。第二段需要同时确认两件，若第一件被碰出会清零。LIBERO 可能在两件首次同时满足 In 时立即终止，无法继续凑足 5 步。此时必须保留原生成功与独立稳定性未核实两个结果，不能宣称完全通过。此次真实实验没有进入这个分支。黑碗专用的第八阶段检查未用于双物体。
- 调试记录保留在独立目录。首次 脚本交接（`artifacts/phase09c/fixed-d_bj8atr/run.log`） 把两项派生统计误当成物理状态，第二段发出动作前停止，已统一快照。与主实验同提示的 首次反向实验（`artifacts/phase09c/live-7df2ru65/planner.json`） 两次调用均完成，但 finish 缺少参数。补充收尾参数说明和缺失答复时的实测进度提示后，在新回合 live-rj3tjh_g 验证了完整中文回复。未进行失败自动重试。
- 最终 黑碗回归（`artifacts/phase09b/live-06lqlk5d/live.json`） 78 步环境成功，独立 视觉复核（`artifacts/phase09b/live-06lqlk5d/vision.json`） 为 completed。早一次独立复核在同样成功的黑碗回合中给出 unknown（`artifacts/phase09c/regression-SGdQoh/live-ivke9xjr/vision.json`），不影响原判。黑碗现场要求黄油（`artifacts/phase09b/live-87cbwnii/decision.json`） 看图后 missing，零执行。

## 复现历史 SmolVLA 对照

当前 09C 和 09D 的默认策略为 SmolWAM，工具名仍为 `execute_vla`。下列命令显式选择当时使用的 SmolVLA，以便核对本页记录。

使用原 Mac 环境、已缓存权重和已有 Codex 登录。每一次启动都创建全新目录。真实规划有变化的可能，指定顺序对照以实际主实验选择为准。

```bash
# 在仓库根目录运行
# 一句中文，真实规划器选顺序
caffeinate -i .rpent-venv/bin/python -B -m scripts.phase09c.run --backend smolvla --instruction '把黄油和奶油奶酪盒都放进篮子里。'

# 由测试脚本决定顺序，真实仿真和模型
caffeinate -i .rpent-venv/bin/python -B -m scripts.phase09c.run --backend smolvla --fixed
# 本次主实验先选黄油，故要求先拿奶油奶酪盒
caffeinate -i .rpent-venv/bin/python -B -m scripts.phase09c.run --backend smolvla --instruction '先把奶油奶酪盒放进篮子里，再把黄油放进同一个篮子里。'
# 真实首步预算故障
caffeinate -i .rpent-venv/bin/python -B -m scripts.phase09c.run --backend smolvla --instruction '把黄油和奶油奶酪盒都放进篮子里。' --first-steps 1

# 离线核验，不调用规划器或仿真
.rpent-venv/bin/python -B -m scripts.phase09c.verify artifacts/phase09c/{fixed-7izkcwi1,live-8_6x_o2m,live-rj3tjh_g,live-jqujpmnd}
python3 -B -m unittest scripts.phase09b.test_metrics
# 旧入口
.rpent-venv/bin/python -B -m scripts.phase09a.live --instruction '把盘子和小烤盅之间的黑碗放到盘子上。' --vision-check
.rpent-venv/bin/python -B -m scripts.phase09a.live --instruction '把黄油放进篮子。'
```

[核验脚本](../scripts/phase09c/verify.py) 的 PASS 只说明证据一致。实际成败还要查看 episode.json 的 calls、verified_all 和原生结果。核验覆盖身份、时钟、照片回执、指令、单物体判据、停止条件和视频帧数。

## 文件

新增 scripts/phase09c 下的 run.py、scene.py、planner.py、verify.py 以及本页。修改 scripts/phase06/mac.sh、scripts/phase06/run.py、scripts/phase07/execute_vla.py、scripts/phase09a/live.py、scripts/phase09b/metrics.py、scripts/phase09b/test_metrics.py 和 README.md。没有更换模型、调参、加入自动恢复或修改原始物理环境。
