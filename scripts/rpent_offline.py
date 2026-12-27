"""Replay only model replies. RPent still owns the loop, validation and dispatch."""

import json

from pydantic_ai.messages import ModelResponse, ToolCallPart, ToolReturnPart
from pydantic_ai.models.function import DeltaToolCall, FunctionModel


def recorded_model(replies):
    def reply(messages, _info):
        results = [part for message in messages for part in message.parts
                   if isinstance(part, ToolReturnPart)]
        if results:
            # Refuse to ask for another move without a real result for the previous call.
            content = results[-1].content
            data = json.loads(content[0] if isinstance(content, list) else content)
            if data.get('status') != 'succeeded' or data.get('actual_m') is None:
                raise RuntimeError('previous move did not settle')
        call = replies[len(results)]
        return ModelResponse(parts=[ToolCallPart(call['name'], call['args'])])

    async def stream(messages, info):
        part = reply(messages, info).parts[0]
        yield {0: DeltaToolCall(name=part.tool_name, json_args=part.args_as_json_str())}

    return FunctionModel(reply, stream_function=stream)
