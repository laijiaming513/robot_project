"""Ollama budgeting for the local spoken chat preset."""

from contextvars import ContextVar
import re

from nanobot.providers.openai_compat_provider import OpenAICompatProvider
from nanobot.providers.registry import find_by_name
from nanobot.utils.helpers import estimate_prompt_tokens_chain

from llm.llm import SENTENCE_END

# The local counter estimates Qwen's tokenizer; leave room for template overhead.
CONTEXT_MARGIN = 256
VOICE_SEGMENTS = ContextVar("voice_segments", default=None)


def sentence_key(text):
    return re.sub(r"[\W_]+", "", text.casefold())


class VoiceOllama(OpenAICompatProvider):
    def __init__(self, config):
        preset = config.resolve_preset()
        connection = config.get_provider(preset=preset)
        super().__init__(
            api_key=connection.api_key if connection else None,
            api_base=config.get_api_base(preset=preset),
            default_model=preset.model,
            provider_name="ollama",
            spec=find_by_name("ollama"),
        )
        self.generation = preset.to_generation_settings()
        self.supports_images = preset.supports_images
        self.context_window_tokens = preset.context_window_tokens

    async def chat_stream(self, messages, tools=None, model=None, max_tokens=4096, **kwargs):
        delivered = VOICE_SEGMENTS.get()
        if delivered is not None:
            input_tokens, _ = estimate_prompt_tokens_chain(self, model, messages, tools)
            max_tokens = max(1, self.context_window_tokens - input_tokens - CONTEXT_MARGIN)
        response = await super().chat_stream(
            messages, tools=tools, model=model, max_tokens=max_tokens, **kwargs,
        )
        if delivered is not None and response.finish_reason in ("stop", "length"):
            keys = {key for sentence in SENTENCE_END.split(response.content or "")
                    if (key := sentence_key(sentence))}
            if response.finish_reason == "length" and keys and keys <= delivered:
                # The continuation added no new spoken text. Let nanobot finish
                # normally so its pending-turn state is still committed.
                response.finish_reason = "stop"
            delivered.update(keys)
        return response
