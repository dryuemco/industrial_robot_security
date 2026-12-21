"""Base URLs of the OpenAI-compatible endpoints.

Kept free of third-party imports so that the factory can be imported
(for example by the mock smoke tests) without httpx installed.
"""

OLLAMA_DEFAULT_HOST = "http://localhost:11434"
OLLAMA_BASE_URL = f"{OLLAMA_DEFAULT_HOST}/v1"

ANTHROPIC_BASE_URL = "https://api.anthropic.com/v1"
ANTHROPIC_API_VERSION = "2023-06-01"

ENV_OLLAMA_HOST = "OLLAMA_HOST"
ENV_IDUN_BASE_URL = "IDUN_BASE_URL"
ENV_NVIDIA_BASE_URL = "NVIDIA_BASE_URL"
ENV_NEMOTRON_API_KEY = "NEMOTRON_API_KEY"

OPENAI_BASE_URL = "https://api.openai.com/v1"
XAI_BASE_URL = "https://api.x.ai/v1"
IDUN_BASE_URL = "https://llm.hpc.ntnu.no/v1"
NEMOTRON_BASE_URL = "https://integrate.api.nvidia.com/v1"
