from __future__ import annotations

DIALECTS = ("urscript", "rapid", "krl")

COMMENT_MARKER = {"urscript": "#", "rapid": "!", "krl": ";"}

SHORT_LABEL: dict[str, str] = {"urscript": "URScript", "rapid": "RAPID", "krl": "KRL"}

LABEL = {"urscript": "URScript", "rapid": "ABB RAPID", "krl": "KUKA KRL"}

TEMPLATE_EXT = {"urscript": ".script", "rapid": ".mod", "krl": ".src"}

RESULT_EXT = {"urscript": ".urscript", "rapid": ".mod", "krl": ".src"}

SOURCE_EXT_TO_DIALECT = {".script": "urscript",
                         ".urscript": "urscript",
                         ".mod": "rapid",
                         ".src": "krl"}
