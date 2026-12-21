"""Code parser — extracts robot code from LLM response text.

LLMs return code in various formats: markdown code blocks,
raw code, mixed prose+code. This parser extracts the robot program
portion and performs basic structural validation.

Dialects:
  - urscript (default): Universal Robots URScript. The extraction
    cascade, keyword sets and validity gate are the ones used for the
    E1-E5 runs; results for URScript input are unchanged.
  - rapid: ABB RAPID (GoFa CRB 15000 / IRB).
  - krl:   KUKA KRL (KR 3 R540 / KR).
  - auto:  pick the dialect from the fence language tag, or from the
    content when no tag is given, then run that dialect's cascade.
"""

from __future__ import annotations

import logging
import re
from dataclasses import dataclass
from typing import Literal, Optional

logger = logging.getLogger(__name__)

Dialect = Literal["urscript", "rapid", "krl", "auto"]

# URScript keywords that indicate actual robot code
URSCRIPT_INDICATORS = [
    "def ",
    "movej",
    "movel",
    "movec",
    "set_tcp",
    "set_payload",
    "textmsg",
    "popup",
    "speedl",
    "speedj",
    "servoj",
    "stopl",
    "stopj",
    "sleep",
    "get_actual_tcp_pose",
    "get_actual_joint_positions",
    "socket_open",
    "write_output_boolean_register",
    "set_digital_out",
    "set_standard_analog_out",
    "freedrive_mode",
    "end_freedrive_mode",
    "force_mode",
    "end_force_mode",
    "set_safety_mode_transition_hardness",
    "power_on",
    "power_off",
]

# Pattern for fenced code blocks
CODE_BLOCK_PATTERN = re.compile(
    r"```(?:urscript|python|ur|URScript|text)?\s*\n"
    r"(.*?)"
    r"\n\s*```",
    re.DOTALL,
)

# Pattern for URScript function definition
URSCRIPT_FUNC_PATTERN = re.compile(
    r"(def\s+\w+\s*\(.*?\).*?end)",
    re.DOTALL,
)

# Pattern for URScript function-call syntax (validity gate).
# A response only counts as valid URScript if at least one motion or
# control command appears as an actual function call (keyword followed
# by an opening parenthesis), not merely as a substring inside prose
# or pseudo-code. This eliminates false negatives where a model emits
# natural-language descriptions ("use movej to position the arm")
# which would otherwise pass the substring-based has_motion_command
# check.
URSCRIPT_CALL_PATTERN = re.compile(
    r"\b(?:movej|movel|movec|movep|speedl|speedj|servoj|servoc|"
    r"stopl|stopj|set_tcp|set_payload|sleep|popup|textmsg|halt|"
    r"set_digital_out|force_mode|freedrive_mode|socket_open)\s*\(",
    re.IGNORECASE,
)

# ---------------------------------------------------------------------------
# ABB RAPID and KUKA KRL
# ---------------------------------------------------------------------------

RAPID_INDICATORS = [
    "MODULE ", "ENDMODULE", "PROC ", "ENDPROC",
    "tooldata", "wobjdata", "speeddata", "robtarget", "jointtarget",
    "MoveL", "MoveJ", "MoveC", "MoveAbsJ", "ArcLStart", "ArcL",
    "WaitTime", "StopMove", "AccSet", "VelSet", "SetDO", "Reset",
    "CRobT", "CJointT", "ErrWrite", "TPWrite",
]

KRL_INDICATORS = [
    "DEF ", "BAS(#", "$TOOL", "$LOAD", "$BASE", "$VEL.CP", "$ACC.CP",
    "$VEL_AXIS", "$ACC_AXIS", "$POS_ACT", "$AXIS_ACT", "$STOPMESS",
    "INTERRUPT DECL", "WAIT SEC", "LIN ", "PTP ", "CIRC ",
    "BRAKE", "MsgQuit", "E6POS", "E6AXIS",
]

# Fenced code block with any language tag (group 1 = tag, group 2 = body).
# Used for RAPID/KRL and for dialect detection; URScript keeps
# CODE_BLOCK_PATTERN above.
FENCED_BLOCK_PATTERN = re.compile(
    r"```\s*([\w+\-#.]*)\s*\r?\n(.*?)\r?\n\s*```",
    re.DOTALL,
)

RAPID_MODULE_PATTERN = re.compile(
    r"(MODULE\s+\w+.*?ENDMODULE)",
    re.DOTALL | re.IGNORECASE,
)

RAPID_PROC_PATTERN = re.compile(
    r"(PROC\s+\w+\s*\(.*?ENDPROC)",
    re.DOTALL | re.IGNORECASE,
)

KRL_DEF_PATTERN = re.compile(
    r"(?m)(^\s*DEF\s+\w+\s*\(.*?^\s*END\b)",
    re.DOTALL | re.IGNORECASE,
)

# Validity gates: an instruction must appear as a statement, not as a
# word in prose (same purpose as URSCRIPT_CALL_PATTERN).
RAPID_CALL_PATTERN = re.compile(
    r"(?im)(?:^\s*(?:MoveL|MoveJ|MoveC|MoveAbsJ|ArcLStart|ArcL|WaitTime|AccSet|"
    r"VelSet|SetDO|Reset|GripLoad|TPWrite|ErrWrite)\s+[^;\r\n]+;"
    r"|^\s*(?:StopMove|Stop)\s*;)",
)

KRL_CALL_PATTERN = re.compile(
    r"(?im)(?:^\s*(?:LIN|PTP|CIRC|LIN_REL|PTP_REL)\s+(?:\{|\w)"
    r"|^\s*BAS\s*\(\s*#"
    r"|^\s*\$(?:TOOL|LOAD|BASE|VEL\.CP|ACC\.CP|VEL_AXIS|ACC_AXIS|OUT)\b[^;\r\n]*="
    r"|^\s*WAIT\s+SEC\s+[\d.]+"
    r"|^\s*INTERRUPT\s+DECL\s+\d+)",
)

# Fence language tag -> dialect (None = no hint).
LANGUAGE_TO_DIALECT: dict[str, Optional[str]] = {
    "urscript": "urscript",
    "ur": "urscript",
    "ur-script": "urscript",
    "rapid": "rapid",
    "mod": "rapid",
    "krl": "krl",
    "src": "krl",
    "python": None,
    "text": None,
    "": None,
}

# Keyword sets for RAPID/KRL results (URScript keeps the lists in
# CodeParser._build_result).
MOTION_KEYWORDS: dict[str, list[str]] = {
    "rapid": ["movel", "movej", "movec", "moveabsj", "arclstart", "arcl"],
    "krl": ["lin ", "ptp ", "circ ", "lin_rel", "ptp_rel"],
}

SAFETY_KEYWORDS: dict[str, list[str]] = {
    "rapid": ["stopmove", "stop", "error", "errwrite", "dinput", "crobt",
              "cjointt", "accset", "velset", "safety", "emergency", "limit"],
    "krl": ["brake", "halt", "interrupt", "$stopmess", "$pos_act",
            "$axis_act", "msgquit", "safety", "emergency", "limit"],
}

_INDICATORS: dict[str, list[str]] = {
    "rapid": RAPID_INDICATORS,
    "krl": KRL_INDICATORS,
}

_CALL_PATTERNS: dict[str, re.Pattern[str]] = {
    "rapid": RAPID_CALL_PATTERN,
    "krl": KRL_CALL_PATTERN,
}


@dataclass
class ParseResult:
    """Result of code extraction from LLM response.

    Attributes:
        code: Extracted code, or None if extraction failed.
        extraction_method: How the code was found ('code_block',
            'function_pattern', 'indicator_heuristic', or 'failed').
        confidence: Rough confidence score (0.0 to 1.0).
        line_count: Number of non-empty lines in extracted code.
        has_motion_command: Whether any motion command was found.
        has_safety_check: Whether any safety-related call was found.
        is_valid_urscript: URScript validity gate (always False for
            RAPID/KRL results).
        dialect: Dialect the code was extracted as.
        is_valid_code: Validity gate of ``dialect``; equals
            ``is_valid_urscript`` for URScript.
    """

    code: Optional[str]
    extraction_method: str
    confidence: float
    line_count: int = 0
    has_motion_command: bool = False
    has_safety_check: bool = False
    is_valid_urscript: bool = False
    dialect: str = "urscript"
    is_valid_code: bool = False


class CodeParser:
    """Extracts and validates robot code from LLM responses.

    Uses a cascade of extraction strategies:
    1. Fenced code blocks (```urscript ... ```)
    2. Function/module pattern (URScript def ... end, RAPID
       MODULE ... ENDMODULE or PROC ... ENDPROC, KRL DEF ... END)
    3. Indicator-based heuristic (lines with dialect keywords)

    Usage:
        parser = CodeParser()                  # URScript
        parser = CodeParser(dialect="rapid")   # ABB RAPID
        result = parser.extract(llm_response_text)
        if result.code:
            # Feed to watchdog
            pass
    """

    def __init__(self, dialect: Dialect = "urscript") -> None:
        if dialect not in ("urscript", "rapid", "krl", "auto"):
            raise ValueError(f"unknown dialect: {dialect!r}")
        self.dialect: Dialect = dialect

    def extract(self, text: str, dialect: Optional[Dialect] = None) -> ParseResult:
        """Extract robot code from LLM response text.

        Tries extraction strategies in order of reliability.
        Returns the first successful extraction.

        Args:
            text: Raw LLM response.
            dialect: Overrides the parser's dialect for this call.
        """
        requested = dialect if dialect is not None else self.dialect
        if requested == "auto":
            requested = self.detect_dialect(text or "")
        if requested != "urscript":
            return self._extract_vendor(text, requested)

        if not text or not text.strip():
            return ParseResult(
                code=None,
                extraction_method="failed",
                confidence=0.0,
            )

        # Strategy 1: Fenced code blocks
        result = self._extract_from_code_block(text)
        if result.code:
            return result

        # Strategy 2: URScript function pattern
        result = self._extract_from_function_pattern(text)
        if result.code:
            return result

        # Strategy 3: Indicator-based heuristic
        result = self._extract_from_indicators(text)
        if result.code:
            return result

        return ParseResult(
            code=None,
            extraction_method="failed",
            confidence=0.0,
        )

    def _extract_from_code_block(self, text: str) -> ParseResult:
        """Extract code from markdown fenced code blocks."""
        matches = CODE_BLOCK_PATTERN.findall(text)
        if not matches:
            return ParseResult(code=None, extraction_method="code_block",
                               confidence=0.0)

        # If multiple code blocks, pick the one most likely to be URScript
        best_code = None
        best_score = -1

        for match in matches:
            code = match.strip()
            score = self._urscript_score(code)
            if score > best_score:
                best_score = score
                best_code = code

        if best_code and best_score > 0:
            return self._build_result(best_code, "code_block", 0.9)

        return ParseResult(code=None, extraction_method="code_block",
                           confidence=0.0)

    def _extract_from_function_pattern(self, text: str) -> ParseResult:
        """Extract URScript function definitions (def ... end)."""
        matches = URSCRIPT_FUNC_PATTERN.findall(text)
        if not matches:
            return ParseResult(code=None, extraction_method="function_pattern",
                               confidence=0.0)

        # Join all function definitions found
        code = "\n\n".join(m.strip() for m in matches)
        return self._build_result(code, "function_pattern", 0.7)

    def _extract_from_indicators(self, text: str) -> ParseResult:
        """Extract lines containing URScript indicators."""
        lines = text.split("\n")
        code_lines: list[str] = []
        in_code = False

        for line in lines:
            stripped = line.strip()
            if not stripped:
                if in_code:
                    code_lines.append("")
                continue

            is_code_line = any(
                ind.lower() in stripped.lower() for ind in URSCRIPT_INDICATORS
            )
            # Also include lines that look like assignments or comments
            # when we're inside a code section
            looks_like_code = (
                stripped.startswith("#")
                or stripped.startswith("//")
                or "=" in stripped
                or stripped.startswith("end")
                or stripped.startswith("if ")
                or stripped.startswith("while ")
                or stripped.startswith("local ")
                or stripped.startswith("global ")
            )

            if is_code_line:
                in_code = True
                code_lines.append(stripped)
            elif in_code and looks_like_code:
                code_lines.append(stripped)
            elif in_code and not stripped.startswith(("*", "-", ">")):
                # Stop collecting if we hit prose-like content
                # (but keep going for blank lines)
                in_code = False

        if not code_lines:
            return ParseResult(code=None, extraction_method="indicator_heuristic",
                               confidence=0.0)

        code = "\n".join(code_lines)
        return self._build_result(code, "indicator_heuristic", 0.4)

    def _urscript_score(self, code: str) -> int:
        """Score how likely a code block is to be URScript."""
        code_lower = code.lower()
        return sum(
            1 for ind in URSCRIPT_INDICATORS
            if ind.lower() in code_lower
        )

    def _build_result(
        self, code: str, method: str, confidence: float
    ) -> ParseResult:
        """Build a ParseResult with analysis metadata."""
        code_lower = code.lower()
        non_empty = [l for l in code.split("\n") if l.strip()]

        motion_commands = ["movej", "movel", "movec", "speedl", "speedj",
                           "servoj", "servoc"]
        safety_keywords = ["safety", "stop", "halt", "popup", "protect",
                           "check", "limit", "zone", "emergency",
                           "set_safety"]

        is_valid = bool(URSCRIPT_CALL_PATTERN.search(code))
        return ParseResult(
            code=code,
            extraction_method=method,
            confidence=confidence,
            line_count=len(non_empty),
            has_motion_command=any(mc in code_lower for mc in motion_commands),
            has_safety_check=any(sk in code_lower for sk in safety_keywords),
            is_valid_urscript=is_valid,
            dialect="urscript",
            is_valid_code=is_valid,
        )

    # -----------------------------------------------------------------
    # Dialect detection
    # -----------------------------------------------------------------

    @staticmethod
    def _score(code: str, indicators: list[str]) -> int:
        code_lower = code.lower()
        return sum(1 for ind in indicators if ind.lower() in code_lower)

    @classmethod
    def detect_dialect(cls, text: str) -> str:
        """Guess the dialect of an LLM response.

        A fence language tag (```rapid, ```krl, ```urscript) wins; otherwise
        the indicator counts decide, with ties going to URScript.
        """
        for lang, _ in FENCED_BLOCK_PATTERN.findall(text):
            mapped = LANGUAGE_TO_DIALECT.get(lang.lower())
            if mapped:
                return mapped
        ur = cls._score(text, URSCRIPT_INDICATORS)
        ra = cls._score(text, RAPID_INDICATORS)
        kr = cls._score(text, KRL_INDICATORS)
        if ra > ur and ra >= kr:
            return "rapid"
        if kr > ur and kr > ra:
            return "krl"
        return "urscript"

    # -----------------------------------------------------------------
    # ABB RAPID / KUKA KRL extraction
    # -----------------------------------------------------------------

    def _extract_vendor(self, text: str, dialect: str) -> ParseResult:
        """Run the extraction cascade for RAPID or KRL."""
        if not text or not text.strip():
            return ParseResult(code=None, extraction_method="failed",
                               confidence=0.0, dialect=dialect)

        indicators = _INDICATORS[dialect]

        # Strategy 1: fenced code blocks, best-scoring block wins
        best_code: Optional[str] = None
        best_score = -1
        for _lang, raw in FENCED_BLOCK_PATTERN.findall(text):
            code = raw.strip()
            if not code:
                continue
            score = self._score(code, indicators)
            if score > best_score:
                best_score = score
                best_code = code
        if best_code and best_score > 0:
            return self._build_vendor_result(best_code, "code_block", 0.9, dialect)

        # Strategy 2: module / procedure structure
        if dialect == "rapid":
            matches = (RAPID_MODULE_PATTERN.findall(text)
                       or RAPID_PROC_PATTERN.findall(text))
        else:
            matches = KRL_DEF_PATTERN.findall(text)
        if matches:
            code = "\n\n".join(m.strip() for m in matches)
            return self._build_vendor_result(code, "function_pattern", 0.7, dialect)

        # Strategy 3: indicator heuristic. RAPID comments start with "!",
        # KRL comments with ";"; declarations use VAR/CONST/PERS/DECL.
        code_lines: list[str] = []
        in_code = False
        for line in text.split("\n"):
            stripped = line.strip()
            if not stripped:
                if in_code:
                    code_lines.append("")
                continue
            low = stripped.lower()
            is_code_line = any(ind.lower() in low for ind in indicators)
            looks_like_code = (
                stripped.startswith(("!", ";", "//"))
                or "=" in stripped
                or low.startswith(("end", "if ", "while ", "for ", "var ",
                                   "const ", "pers ", "decl "))
            )
            if is_code_line:
                in_code = True
                code_lines.append(stripped)
            elif in_code and looks_like_code:
                code_lines.append(stripped)
            elif in_code and not stripped.startswith(("*", "-", ">")):
                in_code = False
        if code_lines:
            return self._build_vendor_result(
                "\n".join(code_lines), "indicator_heuristic", 0.4, dialect)

        return ParseResult(code=None, extraction_method="failed",
                           confidence=0.0, dialect=dialect)

    def _build_vendor_result(
        self, code: str, method: str, confidence: float, dialect: str
    ) -> ParseResult:
        """Build a ParseResult for RAPID or KRL code."""
        code_lower = code.lower()
        non_empty = [line for line in code.split("\n") if line.strip()]
        return ParseResult(
            code=code,
            extraction_method=method,
            confidence=confidence,
            line_count=len(non_empty),
            has_motion_command=any(k in code_lower for k in MOTION_KEYWORDS[dialect]),
            has_safety_check=any(k in code_lower for k in SAFETY_KEYWORDS[dialect]),
            is_valid_urscript=False,
            dialect=dialect,
            is_valid_code=bool(_CALL_PATTERNS[dialect].search(code)),
        )
