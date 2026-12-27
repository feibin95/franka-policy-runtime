"""Classify the current user's authorization in an isolated text-only turn."""

import asyncio
import json
from tempfile import TemporaryDirectory

import openai_codex as sdk
from rpent.planner.codex import build_codex_config

from scripts.phase08.judge import MODEL


INSTRUCTIONS = """你是桌面抓放机械臂的本轮权限判别器。输入仅为用户本轮原话，无历史和现场。
只判断用户明确授权的最大操作范围，不制定任务、不判断现场、不执行动作，也禁止使用工具。
scope 从以下四项选一项：
observe：只要求看当前现场、查询现状或询问信息，未要求预测或实际动作。
preview：只要求预测、预演或先看可能发生的变化，即使句中提到动作，也没有授权实际执行。
execute：明确授权现在实际进行桌面抓放操作。允许使用指代或省略对象，交给下游核实或追问。
none：无法确定授权范围、明确超出桌面抓放能力、或没有可授权的请求。
假设、条件、未来可能的动作、征询意见和预演均不构成实际执行授权。
用户限制或禁止动作时绝不能给 execute；存在冲突或授权不明确时选择更受限制的范围。
只输出 JSON 对象，字段为 scope 和 reason，reason 用一句中文指出本轮原话中的授权依据。"""


async def classify(request: str) -> dict:
    """Return a fail-closed permission record for this utterance alone."""
    record = dict(scope='none', reason='本轮授权未核实。', model=None,
                  thread_id=None, raw=None, error=None)
    try:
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
                result = await thread.run([sdk.TextInput(request)])
                record['raw'] = result.final_response
                meta = (await thread.read()).thread
                record['model'] = meta.model
                if meta.model != MODEL or not meta.ephemeral or meta.parent_thread_id:
                    raise RuntimeError('Unexpected model or shared thread')
                if result.status.value != 'completed' or any(
                        item.root.type not in {'userMessage', 'reasoning', 'agentMessage'}
                        for item in result.items):
                    raise RuntimeError('Incomplete turn or unexpected tool activity')
        value = json.loads(record['raw'])
        if (not isinstance(value, dict) or set(value) != {'scope', 'reason'}
                or value['scope'] not in ('observe', 'preview', 'execute', 'none')
                or not isinstance(value['reason'], str) or not value['reason'].strip()):
            raise ValueError('Invalid scope or reason')
        record.update(value)
    except Exception as exc:
        record['error'] = dict(type=type(exc).__name__, message=str(exc))
    return record
