# -*- coding: utf-8 -*-
"""
文件用途：
- 计算叶身壳体与接口支撑面（叶根/围带）的真实截线。
- 在截线上建立局部弦向坐标系，并抽取 LE/TE 等几何特征点。

主要函数：
- `solve_interface_section()`：本文件唯一入口，返回 `InterfaceSection`。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List


@dataclass
class InterfaceSection:
    """单个接口（Root 或 Shroud）的截线与局部几何信息。"""
    interface_id: str
    interface_label: str
    support_face: Any
    section_wire: Any
    section_edges: List[Any]
    section_points: List[Any]
    section_center: Any
    frame: Dict[str, Any]
    feature_points: Dict[str, Any]
    section_segments: Dict[str, Any]
    metadata: Dict[str, Any] = field(default_factory=dict)


def solve_interface_section(
    blade_shell,
    support_face,
    tolerance,
    span_axis=None,
    interface_id: str = "IF-01",
    interface_label: str = "Interface",
    logger=None,
) -> InterfaceSection:
    """
    求解单接口截线并构建局部坐标信息。

    返回内容包括：
    - 截线 wire/edge/采样点；
    - 局部 frame（弦向、法向、展向）；
    - LE/TE 与分段信息，供后续 footprint、分段和补面使用。
    """
    from core.algo import fillet_algo as _fa

    section = _fa._sb_make_section(blade_shell, support_face, float(tolerance))
    section_points, _, _, _ = _fa._sb_sample_wire(section["edges"], samples_per_edge=14)
    frame = _fa._sb_plane_frame(support_face, section_points)
    frame, section_segments = _fa._sb_section_segments(section_points, frame)
    feature_points = dict(section_segments["feature_points"])

    resolved_span_axis = None
    if span_axis is not None:
        try:
            import numpy as np

            axis_arr = np.asarray(span_axis, dtype=float).reshape(3)
            norm_val = float(np.linalg.norm(axis_arr))
            if norm_val > 1.0e-12:
                resolved_span_axis = (axis_arr / norm_val).tolist()
        except Exception:
            resolved_span_axis = None
    if resolved_span_axis is None:
        resolved_span_axis = [0.0, 0.0, 1.0]
    frame["span_axis"] = list(resolved_span_axis)

    return InterfaceSection(
        interface_id=str(interface_id),
        interface_label=str(interface_label),
        support_face=support_face,
        section_wire=section["wire"],
        section_edges=list(section["edges"]),
        section_points=list(section_points),
        section_center=_fa._sb_face_center(support_face),
        frame=frame,
        feature_points=feature_points,
        section_segments=section_segments,
        metadata={
            "section_length": float(section["length"]),
            "tolerance": float(tolerance),
            "span_axis": list(resolved_span_axis),
        },
    )
