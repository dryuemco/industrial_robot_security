"""Base URLs of the OpenAI-compatible endpoints.

Kept free of third-party imports so that the factory can be imported
(for example by the mock smoke tests) without httpx installed.
"""

OPENAI_BASE_URL = "https://api.openai.com/v1"
XAI_BASE_URL = "https://api.x.ai/v1"
OLLAMA_BASE_URL = "http://localhost:11434/v1"
IDUN_BASE_URL = "https://llm.hpc.ntnu.no/v1"  # NTNU Idun HPC gateway (LiteLLM, OpenAI-compatible)
NEMOTRON_BASE_URL = "https://integrate.api.nvidia.com/v1"  # NVIDIA NIM OpenAI-compatible endpoint
