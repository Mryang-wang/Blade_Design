# -*- coding: utf-8 -*-
"""曲线基础校验。"""

from __future__ import annotations

from typing import Dict

import numpy as np

from core.nurbs.curve import NurbsCurve2D, NurbsCurve3D


def _estimate_polyline_length(points) -> float:
    if len(points) < 2:
        return 0.0
    total = 0.0
    for p0, p1 in zip(points[:-1], points[1:]):
        total += float(np.linalg.norm(np.asarray(p1, dtype=float) - np.asarray(p0, dtype=float)))
    return total


def summarize_curve(curve) -> Dict[str, object]:
    samples = curve.sample(25)
    return {
        "degree": curve.degree,
        "dimension": curve.dimension,
        "domain": curve.domain,
        "sample_count": len(samples),
        "estimated_length": _estimate_polyline_length(samples),
    }


def validate_curve(curve) -> None:
    if not isinstance(curve, (NurbsCurve2D, NurbsCurve3D)):
        raise TypeError("validate_curve 仅接受内部 NurbsCurve 对象。")
    if len(curve.control_points) <= curve.degree:
        raise ValueError("曲线控制点数量不足。")
