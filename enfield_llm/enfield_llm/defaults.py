"""Global defaults for enfield_llm.

Kept as stdlib-only (no third-party imports) so the factory and clients
can be imported without httpx, etc. installed.
"""

DEFAULT_TEMPERATURE = 0.0
DEFAULT_TIMEOUT_S = 300.0
DEFAULT_MAX_TOKENS = 4096
OPENAI_COMPAT_DEFAULT_MAX_TOKENS = 1024
CLAUDE_DEFAULT_TIMEOUT_S = 120.0
