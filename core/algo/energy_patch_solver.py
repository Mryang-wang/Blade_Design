# -*- coding: utf-8 -*-
"""
文件用途：
- 基于多截线（blade + 多条中间导引 + support）生成能量更低的过渡面。
- 作为 Filling/Coons 前置尝试，降低飞面与局部扭曲概率。

主要函数：
- `build_energy_patch_face()`：生成单段过渡面。
"""

from __future__ import annotations

from typing import Any, Dict, List


def _make_wire_from_points(points: List[Any], tolerance: float):
    """从点列构建开口 wire。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire
    from core.algo import fillet_algo as _fa

    edges = _fa._sb_make_polyline_edges(list(points or []))
    if not edges:
        raise RuntimeError("energy patch: wire points insufficient")
    wire_builder = BRepBuilderAPI_MakeWire()
    for edge in edges:
        wire_builder.Add(edge)
    if not wire_builder.IsDone():
        raise RuntimeError("energy patch: wire build failed")
    wire = wire_builder.Wire()
    if _fa._sb_is_null(wire):
        raise RuntimeError("energy patch: wire is null")
    return wire


def _extract_largest_face(shape):
    """从 shape 中提取面积最大的面。"""
    from OCC.Core.TopAbs import TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods
    from core.algo import fillet_algo as _fa

    best_face = None
    best_area = -1.0
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        try:
            face = topods.Face(exp.Current())
            area = float(_fa._sb_face_area(face))
            if area > best_area:
                best_area = area
                best_face = face
        except Exception:
            pass
        exp.Next()
    if best_face is None:
        raise RuntimeError("energy patch: no face extracted")
    return best_face


def build_energy_patch_face(
    blade_points: List[Any],
    support_points: List[Any],
    mid_guides: List[Dict[str, Any]],
    *,
    tolerance: float = 1.0e-4,
    logger=None,
    label: str = "SEG",
):
    """
    用多截线 ThruSections 构造过渡面。

    说明：
    - 该方法不是严格 G2 求解器，但在边界点数偏少时比直接 Coons 更稳。
    - 输出面后应继续执行 shared-edge 重建，才能进入可靠 sewing。
    """
    from OCC.Core.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    from core.algo import fillet_algo as _fa

    blade_wire = _make_wire_from_points(blade_points, tolerance)
    support_wire = _make_wire_from_points(support_points, tolerance)
    guide_wires = []
    for guide in list(mid_guides or []):
        pts = list((guide or {}).get("points") or [])
        if len(pts) < 2:
            continue
        try:
            guide_wires.append(_make_wire_from_points(pts, tolerance))
        except Exception:
            continue

    if not guide_wires:
        raise RuntimeError("energy patch: no valid mid-guides")

    loft = BRepOffsetAPI_ThruSections(False, False, float(tolerance))
    loft.SetSmoothing(True)
    loft.AddWire(blade_wire)
    for wire in guide_wires:
        loft.AddWire(wire)
    loft.AddWire(support_wire)
    loft.Build()
    if not loft.IsDone():
        raise RuntimeError("energy patch: thru sections failed")
    shape = loft.Shape()
    if _fa._sb_is_null(shape):
        raise RuntimeError("energy patch: null shape")
    face = _extract_largest_face(shape)

    if logger is not None:
        _fa._sb_log(
            logger,
            f"{label}: energy patch built by thru-sections "
            f"(guides={len(guide_wires)}, mode=energy_thru_sections)",
        )
    return face, "energy_thru_sections"

