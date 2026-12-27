"""Phase 8.2. Judge two offline images in a fresh Sol thread, without simulator data."""

import argparse
import asyncio
from base64 import b64encode
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory, mkdtemp
from time import monotonic

import openai_codex as sdk
from PIL import Image
from rpent.planner.codex import build_codex_config

MODEL = 'gpt-6.2-sol'
TASK = '把盘子和小烤盅之间的黑碗放到盘子上。'
INSTRUCTIONS = '只根据本次提供的任务文字和两张图片回答。禁止使用工具、外部信息或文件。'
PROMPT = """任务为「{task}」
第一张图是任务开始时的场景，第二张图是当前场景。请根据任务描述找到目标物体，判断当前是否已完成。
只用可见证据，简述碗、盘子和夹爪的位置关系。若遮挡、视角或目标身份使你无法确认，返回 unknown。
只返回 JSON，包含 verdict 和 evidence 两个字段。verdict 从 completed、not_completed、unknown 中选择，evidence 是一句中文。"""


def rgb_png(png: bytes) -> bytes:
    # Copy only RGB samples. No source paths, EXIF or PNG text chunks.
    with Image.open(BytesIO(png)) as image:
        rgb = image.convert('RGB')
    buffer = BytesIO()
    Image.frombytes('RGB', rgb.size, rgb.tobytes()).save(buffer, format='PNG')
    return buffer.getvalue()


def pixel_input(png: bytes):
    return sdk.ImageInput('data:image/png;base64,' + b64encode(rgb_png(png)).decode('ascii'))


def parse_reply(raw):
    value = json.loads(raw)
    if (not isinstance(value, dict) or set(value) != {'verdict', 'evidence'}
            or value['verdict'] not in ('completed', 'not_completed', 'unknown')
            or not isinstance(value['evidence'], str) or not value['evidence'].strip()):
        raise ValueError('Invalid verdict or evidence')
    return value


async def judge_placement(task: str, initial_image: bytes, current_image: bytes):
    record = dict(requested_model=MODEL, raw=None, parsed=None, error=None)
    start = monotonic()
    stage = 'input'
    try:
        inputs = [sdk.TextInput(PROMPT.format(task=task)),
                  pixel_input(initial_image), pixel_input(current_image)]
        stage = 'call'
        with TemporaryDirectory() as work:
            config = build_codex_config(mcp_url=None, base_url=None, api_key=None,
                                        cwd=work, sandbox='read-only')
            async with sdk.AsyncCodex(config=config) as client, asyncio.timeout(120):
                thread = await client.thread_start(
                    model=MODEL, ephemeral=True, base_instructions=INSTRUCTIONS,
                    approval_mode=sdk.ApprovalMode.deny_all, sandbox=sdk.Sandbox.read_only,
                    config={'web_search': 'disabled', 'model_reasoning_effort': 'medium',
                            'features': {'memories': False, 'shell_tool': False},
                            'memories': {'use_memories': False, 'generate_memories': False}})
                record['thread_id'] = thread.id
                result = await thread.run(inputs)
                record.update(raw=result.final_response, turn_id=result.id,
                              turn_ms=result.duration_ms, status=result.status.value,
                              items=[item.root.type for item in result.items])
                meta = (await thread.read()).thread
                record.update(model=meta.model, provider=meta.model_provider, cli=meta.cli_version,
                              ephemeral=meta.ephemeral, parent=meta.parent_thread_id)
                if meta.model != MODEL or not meta.ephemeral or meta.parent_thread_id:
                    raise RuntimeError('Unexpected model or shared thread')
                if result.status.value != 'completed' or set(record['items']) - {
                        'userMessage', 'reasoning', 'agentMessage'}:
                    raise RuntimeError('Incomplete turn or unexpected tool activity')
        stage = 'parse'
        record['parsed'] = parse_reply(record['raw'])
    except Exception as exc:
        record['error'] = dict(stage=stage, type=type(exc).__name__, message=str(exc))
    record['elapsed_s'] = round(monotonic() - start, 3)
    return record


async def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=Path, required=True)
    args = parser.parse_args()
    out = Path(mkdtemp(prefix='blind-', dir=args.samples.parent))
    print('OUTPUT', out.resolve(), flush=True)
    (out / 'prompt.txt').write_text(INSTRUCTIONS + '\n' + PROMPT.format(task=TASK) + '\n')
    failed = False
    for folder in sorted(p for p in args.samples.iterdir() if p.is_dir() and p.name.isdigit()):
        pair = [(folder / name).read_bytes() for name in ('initial.png', 'current.png')]
        row = await judge_placement(TASK, *pair)
        # Add identifiers only locally, after the response has been collected.
        row.update(sample=folder.name, sha256=[sha256(p).hexdigest() for p in pair])
        (out / f'{folder.name}.json').write_text(json.dumps(row, ensure_ascii=False, indent=2) + '\n')
        print(folder.name, row['elapsed_s'], row['error'] or 'saved', flush=True)
        failed |= row['error'] is not None
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(asyncio.run(main()))
