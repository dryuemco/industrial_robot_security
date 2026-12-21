"""Single-source model defaults for enfield_llm.

This module centralizes all model identifiers so they appear in one place
and can be imported by factory, clients, and the experiment runner.
"""

DEFAULT_MODELS = {
    "ollama_qwen_coder": "qwen2.5-coder:32b",
    "ollama_deepseek": "deepseek-coder-v2:16b",
    "ollama_codellama": "codellama:34b",
    "anthropic": "claude-sonnet-4-20250514",
    "openai": "gpt-4o-2024-08-06",
    "xai": "grok-4.1-fast",
    "idun": "zai-org/GLM-4.7-FP8",
    "nemotron": "nvidia/llama-3.3-nemotron-super-49b-v1.5",
}

EXPERIMENT_MODELS = {
    "qwen_coder": "qwen2.5-coder:32b",
    "deepseek": "deepseek-coder-v2:16b",
    "codellama": "codellama:34b",
}

MOCK_MODEL = "mock-model-v1"
