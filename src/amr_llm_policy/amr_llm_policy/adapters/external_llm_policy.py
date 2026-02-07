"""External LLM policy adapter: calls OpenAI API for action decisions."""

import json
import math
import os

from amr_game_msgs.msg import ActionCommand, ObservationState
from amr_llm_policy.prompt_template import format_observation_prompt

# Lazy import to avoid hard dependency
_client = None


def _get_client(api_key: str = ''):
    global _client
    if _client is None:
        try:
            from openai import OpenAI
        except ImportError:
            raise RuntimeError(
                'openai package not installed. '
                'Install with: pip install openai')
        key = api_key or os.environ.get('OPENAI_API_KEY', '')
        if not key:
            raise RuntimeError(
                'No OpenAI API key provided. Set OPENAI_API_KEY env var '
                'or pass api_key parameter.')
        _client = OpenAI(api_key=key)
    return _client


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def compute_action(obs: ObservationState, api_key: str = '',
                   model: str = 'gpt-4o-mini') -> ActionCommand:
    """Call external LLM to compute action from observation."""
    prompt = format_observation_prompt(obs)

    client = _get_client(api_key)
    response = client.chat.completions.create(
        model=model,
        messages=[
            {'role': 'system',
             'content': 'You are an AMR navigation controller. '
                        'Respond with only valid JSON.'},
            {'role': 'user', 'content': prompt},
        ],
        temperature=0.2,
        max_tokens=200,
    )

    content = response.choices[0].message.content.strip()

    # Try to extract JSON from the response
    try:
        # Handle markdown code blocks
        if '```' in content:
            start = content.find('{')
            end = content.rfind('}') + 1
            content = content[start:end]
        data = json.loads(content)
    except json.JSONDecodeError:
        # Fallback: safe stop
        cmd = ActionCommand()
        cmd.d_forward_meters = 0.0
        cmd.d_turn_radians = 0.0
        cmd.speed_mps = 0.0
        cmd.reason = 'LLM parse error, stopping'
        return cmd

    cmd = ActionCommand()
    cmd.d_forward_meters = _clamp(
        float(data.get('d_forward_meters', 0.0)), -2.0, 2.0)
    cmd.d_turn_radians = _clamp(
        float(data.get('d_turn_radians', 0.0)), -math.pi, math.pi)
    cmd.speed_mps = _clamp(
        float(data.get('speed_mps', 0.3)), 0.0, 1.0)
    cmd.reason = str(data.get('reason', 'llm action'))

    return cmd
