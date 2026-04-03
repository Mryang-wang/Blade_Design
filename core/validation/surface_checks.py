# -*- coding: utf-8 -*-
"""曲面基础校验。"""

from __future__ import annotations

from typing import Dict

from core.nurbs.surface import NurbsSurface


def summarize_surface(surface: NurbsSurface) -> Dict[str, object]:
    return {
        "degree_u": surface.degree_u,
        "degree_v": surface.degree_v,
        "control_rows": len(surface.control_points),
        "control_cols": len(surface.control_points[0]) if surface.control_points else 0,
        "domain_u": surface.domain_u,
        "domain_v": surface.domain_v,
    }


def validate_surface(surface: NurbsSurface) -> None:
    if not isinstance(surface, NurbsSurface):
        raise TypeError("validate_surface 仅接受 NurbsSurface。")
    if len(surface.control_points) <= surface.degree_u:
        raise ValueError("U 向控制点数量不足。")
    if len(surface.control_points[0]) <= surface.degree_v:
        raise ValueError("V 向控制点数量不足。")
