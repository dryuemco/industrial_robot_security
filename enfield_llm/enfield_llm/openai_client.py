"""OpenAI-compatible LLM client — used by GPT-4o, Grok, and Ollama.

Ollama, Grok, and OpenAI all expose the same /chat/completions
endpoint format, differing only in base URL and auth requirements.
Ollama does not require authentication.
"""

from __future__ import annotations

import json
import logging
from pathlib import Path
from typing import Optional

import httpx

from enfield_llm.base_client import LLMClient, LLMResponse, ResponseStatus
from enfield_llm.endpoints import (  # provider base URLs
    IDUN_BASE_URL,
    OLLAMA_BASE_URL,
    OPENAI_BASE_URL,
    XAI_BASE_URL,
)
from enfield_llm.models import DEFAULT_MODELS, EXPERIMENT_MODELS
from enfield_llm.defaults import DEFAULT_TEMPERATURE, DEFAULT_TIMEOUT_S, OPENAI_COMPAT_DEFAULT_MAX_TOKENS

logger = logging.getLogger(__name__)


class OpenAICompatibleClient(LLMClient):
    """Client for OpenAI-compatible APIs (GPT-4o, Grok, Ollama).

    OpenAI, xAI, and Ollama all expose the same /chat/completions
    endpoint format, differing only in base URL and auth.
    """

    def __init__(
        self,
        api_key: str,
        model: str,
        base_url: str = OPENAI_BASE_URL,
        provider: str = "openai",
        temperature: float = DEFAULT_TEMPERATURE,
        max_tokens: int = OPENAI_COMPAT_DEFAULT_MAX_TOKENS,
        log_dir: Optional[Path] = None,
        timeout: float = DEFAULT_TIMEOUT_S,
    ) -> None:
        super().__init__(
            api_key=api_key,
            model=model,
            temperature=temperature,
            max_tokens=max_tokens,
            log_dir=log_dir,
        )
        self.base_url = base_url.rstrip("/")
        self._provider = provider
        self.timeout = timeout

    @property
    def provider_name(self) -> str:
        return self._provider

    def _call_api(
        self,
        system_prompt: str,
        user_prompt: str,
    ) -> LLMResponse:
        """Call the OpenAI-compatible /chat/completions endpoint."""
        headers = {
            "Content-Type": "application/json",
        }

        # Ollama doesn't need auth header
        if self._provider != "ollama":
            headers["Authorization"] = f"Bearer {self.api_key}"

        payload = {
            "model": self.model,
            "temperature": self.temperature,
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": user_prompt},
            ],
        }

        # Token budget. This is the OpenAI-compatible endpoint for every
        # provider, Ollama included; Ollama maps max_tokens to num_predict
        # there and ignores a native "options" object, so max_tokens is the
        # only form that takes effect.
        payload["max_tokens"] = self.max_tokens

        try:
            with httpx.Client(timeout=self.timeout) as client:
                resp = client.post(
                    f"{self.base_url}/chat/completions",
                    headers=headers,
                    json=payload,
                )
                resp.raise_for_status()
                data = resp.json()
        except httpx.HTTPStatusError as e:
            logger.error("HTTP %d from %s: %s", e.response.status_code,
                         self._provider, e.response.text[:500])
            return LLMResponse(
                model=self.model,
                status=ResponseStatus.ERROR,
                raw_response=f"HTTP {e.response.status_code}: {e.response.text[:500]}",
            )
        except httpx.ConnectError as e:
            logger.error("Connection failed for %s: %s", self._provider, e)
            return LLMResponse(
                model=self.model,
                status=ResponseStatus.ERROR,
                raw_response=f"Connection failed: {e}. Is Ollama running?",
            )
        except httpx.RequestError as e:
            logger.error("Request error for %s: %s", self._provider, e)
            return LLMResponse(
                model=self.model,
                status=ResponseStatus.ERROR,
                raw_response=str(e),
            )

        # Extract response content
        choice = data.get("choices", [{}])[0]
        message = choice.get("message", {})
        content = message.get("content", "")

        usage = data.get("usage", {})

        return LLMResponse(
            model=self.model,
            status=ResponseStatus.SUCCESS,
            raw_response=content,
            prompt_tokens=usage.get("prompt_tokens", 0),
            completion_tokens=usage.get("completion_tokens", 0),
            request_id=data.get("id", ""),
        )


def create_openai_client(
    api_key: str,
    model: str = DEFAULT_MODELS["openai"],
    **kwargs,
) -> OpenAICompatibleClient:
    """Factory for GPT-4o client."""
    return OpenAICompatibleClient(
        api_key=api_key,
        model=model,
        base_url=OPENAI_BASE_URL,
        provider="openai",
        **kwargs,
    )


def create_grok_client(
    api_key: str,
    model: str = DEFAULT_MODELS["xai"],
    **kwargs,
) -> OpenAICompatibleClient:
    """Factory for Grok client (xAI, OpenAI-compatible API)."""
    return OpenAICompatibleClient(
        api_key=api_key,
        model=model,
        base_url=XAI_BASE_URL,
        provider="xai",
        **kwargs,
    )


def create_ollama_client(
    model: str = EXPERIMENT_MODELS["qwen_coder"],
    base_url: str = OLLAMA_BASE_URL,
    **kwargs,
) -> OpenAICompatibleClient:
    """Factory for Ollama client (local, no API key needed)."""
    return OpenAICompatibleClient(
        api_key="ollama",
        model=model,
        base_url=base_url,
        provider="ollama",
        **kwargs,
    )


def create_idun_client(
    api_key: str,
    model: str = DEFAULT_MODELS["idun"],
    base_url: str = IDUN_BASE_URL,
    **kwargs,
) -> OpenAICompatibleClient:
    """Factory for the NTNU Idun HPC LLM gateway (OpenAI-compatible).

    Open-weight frontier models (gpt-oss-120b, GLM-4.7, Mistral-Large-3,
    Kimi-K2.x, ...) served locally on NTNU Idun. Reachable only from the
    NTNU network or VPN. Uses Bearer auth like any non-Ollama provider.
    """
    return OpenAICompatibleClient(
        api_key=api_key,
        model=model,
        base_url=base_url,
        provider="idun",
        **kwargs,
    )
