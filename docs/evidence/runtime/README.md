# 九个仿真回合，如何核对

[返回首页](../../../README.md) · [审计规则](../../../scripts/phase12/audit.py) · [控制器检查](../../../scripts/phase11c/audit.py)

这些记录来自 Mac M4 Pro 上的 RPent、SmolWAM 和 LIBERO 联调。故障由测试脚本注入，执行步和控制器反馈来自实际仿真。公开版按字段精简，保留任务与执行标识、工具参数、步号、单调时间、物理状态指纹和控制器计数。未包含规划器会话、完整提示词、本机路径或模型文件。

| 记录 | 每次调用的动作步数 | 应核对的现象 |
| --- | ---: | --- |
| [同步黑碗](sync/dialog.json) | 74 | 5 次推理，LIBERO 成功 |
| [异步黑碗](normal/dialog.json) · [视频](../../media/black-bowl.mp4) | 74 | 9 次推理，LIBERO 成功。与同步组的英语措辞有差异，速度比较另见[配对实验](../scheduling.json) |
| [暂扣结果后取消](cancel/events-1.jsonl) | 16 | 第二块结果被丢弃 |
| [推理中取消](cancel-running/events-1.jsonl) | 9 | 禁止接收新动作后，推理才结束 |
| [扣住回执](lost/events-1.jsonl) | 5 | 第 5 步只执行一次，查询已完成，停止任务 |
| [连续两件](pair/dialog.json) | 142 + 114 | 同一场景，两个执行 ID |
| [关闭恢复](pair-off/dialog.json) | 142 + 5 | 第二件局部预算耗尽，未继续 |
| [开启恢复](pair-on/dialog.json) · [视频](../../media/recovery.mp4) | 142 + 5 + 103 | 只对黄油再调用一次，LIBERO 总判定成功 |
| [同现场取消](pair-cancel/dialog.json) | 142 + 5 | 取消优先，没有第三次调用 |

## 从一次中断读起

在仓库根目录运行下列命令。它们只读取文件，不启动仿真。

```bash
python3 -B -m scripts.phase12.verify
python3 -B -m scripts.phase12.audit cancel-running docs/evidence/runtime/cancel-running
```

在[逐步事件](cancel-running/events-1.jsonl)中找到 `T0`，将该行的 `monotonic_s` 作为零点。下表按实际先后排列。

| 相对时间 | 观测 |
| ---: | --- |
| 0 ms | 收到停止请求 |
| 2.118 ms | 执行端禁止接收新动作，此后没有新的 `accepted` |
| 413.222 ms | 在途推理结束。该请求已被标记丢弃 |
| 414.298 ms | 调度收尾，待确认动作已清空 |
| 488.404 ms | [停止答复记录](cancel-running/stop-1.json)确认停止 |

同一 `execution_id` 下，动作步从 0 编号。核对每步的 `submit → accepted → completed → environment_return → receipt`，再检查[控制器报告](cancel-running/call-1/B/00/report.json)中的 9 个目标和 225 次控制更新。一次外层动作推进 50 ms 仿真时间，内部更新 25 次。视频按仿真节拍播放，墙钟推理等待不占视频帧。

## 为什么要保留失败组

三个中断实验都在第 147 步停下，核对了仿真时间、物理状态和相机画面指纹。奶油奶酪盒已放好。只有允许恢复时，RPent 才再次选择黄油，沿用现场执行到第 250 步。此时两件均在篮内，黄油的速度约 1.16 m/s，稳定计数仍为 0。任务触发了环境成功条件，尚无连续 5 步稳定的证据。

上述数字是具体回合的记录。重新运行时模型措辞、耗时与动作可能变化。完整环境和故障开关见[运行时实验说明](../../stage12_runtime_reliability.md)。
