# -*- coding: utf-8 -*-
"""OCC 形体校验。"""

from __future__ import annotations

try:
    from OCC.Core.BRepCheck import BRepCheck_Analyzer

    OCC_AVAILABLE = True
except Exception:
    OCC_AVAILABLE = False


def validate_shape(shape) -> bool:
    if not OCC_AVAILABLE:
        raise ImportError("pythonocc-core 不可用，无法校验 OCC shape。")
    analyzer = BRepCheck_Analyzer(shape)
    return bool(analyzer.IsValid())
