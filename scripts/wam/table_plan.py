"""Observe the current LIBERO table and propose a plan. No motion tool is registered."""
import argparse
from contextlib import closing
from hashlib import sha256
from pathlib import Path
from tempfile import mkdtemp

from scripts.phase09a.decide import decide
from scripts.phase09a.live import save
from scripts.phase09c.run import ContinuousScene, ROOT


PROMPT = """你是固定桌面机械臂的任务规划器。本实验只制定计划，不能实际移动物体。
只使用用户指令和本次相机图像。先单独调用一次 inspect_scene，等待现场图。
结合所见物体和可用空间，提出简短的分步整理建议。可按物体外观、相对位置或类别描述。
区分观察到的事实、需要用户确认的偏好和你建议的动作。不要把猜测当成用户授权。
最后调用 finish，decision 取 execute（信息足够可尝试）、clarify（需要用户确认）、
unsupported（能力外）、missing（缺物）或 unknown（看不清）。evidence 用一段中文给出现场依据、步骤和必要的追问。
禁止访问其他工具、历史或文件，不能宣称已执行。"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--instruction', required=True)
    args = parser.parse_args()
    args.backend = 'smolwam'
    root = ROOT / 'artifacts/wam'
    root.mkdir(parents=True, exist_ok=True)
    out = Path(mkdtemp(prefix='table-plan-', dir=root))
    print('OUTPUT', out, flush=True)
    (out / 'prompt.txt').write_text(PROMPT)
    with closing(ContinuousScene(out, args)) as scene:
        decision = decide(args.instruction, scene.read_frame, prompt=PROMPT)
    save(out / 'decision.json', decision)
    if decision['error'] or decision['calls'] != ['inspect_scene', 'finish']:
        raise RuntimeError(decision['error'] or 'Expected a single observation followed by finish')
    seen = decision['sdk']['events'][0]
    if (seen['tool'] != 'inspect_scene' or seen['status'] != 'completed'
            or seen['image_sha256'] != [sha256((out / 'initial.png').read_bytes()).hexdigest()]
            or seen['completed_at_ms'] > decision['sdk']['finish_started_ms']):
        raise RuntimeError('Missing planner receipt for the captured image')
    print('OBSERVED', decision['model_decision'])


if __name__ == '__main__':
    main()
