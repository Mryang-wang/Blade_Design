# -*- coding: utf-8 -*-
"""连续性报告对象。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional

import numpy as np


@dataclass(frozen=True)
class ContinuityTarget:
    side_a: str
    side_b: str
    target: str
    tolerance: float = 1.0e-4


@dataclass
class ContinuityReport:
    side_a: str
    side_b: str
    position_gap: float
    tangent_gap_deg: Optional[float]
    target: str
    passed: bool
    metadata: Dict[str, object] = field(default_factory=dict)


def estimate_tangent_gap_deg(vec_a, vec_b) -> Optional[float]:
    a = np.asarray(vec_a, dtype=float)
    b = np.asarray(vec_b, dtype=float)
    norm_a = float(np.linalg.norm(a))
    norm_b = float(np.linalg.norm(b))
    if norm_a < 1.0e-15 or norm_b < 1.0e-15:
        return None
    cos_val = float(np.dot(a, b) / (norm_a * norm_b))
    cos_val = max(min(cos_val, 1.0), -1.0)
    return float(np.degrees(np.arccos(cos_val)))
