# -*- coding: utf-8 -*-
"""Boundary segmentation helpers for shell-first blade transitions."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List


@dataclass
class InterfaceSegments:
    interface_id: str
    interface_label: str
    blade_segments: Dict[str, Any]
    support_segments: Dict[str, Any]
    feature_vertices: Dict[str, Any]
    preview_guides: List[Any]
    preview_guide_items: List[Dict[str, Any]] = field(default_factory=list)
    preview_lambda_sections: List[Dict[str, Any]] = field(default_factory=list)
    metadata: Dict[str, Any] = field(default_factory=dict)


def build_interface_segments(section, footprints, radius, logger=None) -> InterfaceSegments:
    """Split blade/support footprints into PS/LE/SS/TE using section-based features."""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from core.algo import fillet_algo as _fa

    blade_segments = _fa._sb_segment_loop(
        footprints.blade_points,
        section.frame,
        feature_points=section.feature_points,
    )
    support_segments = _fa._sb_segment_loop(
        footprints.support_points,
        section.frame,
        orientation_sign=blade_segments["orientation_sign"],
        feature_points=section.feature_points,
    )

    preview_guides = []
    preview_guide_items = []
    preview_lambda_sections = []
    guide_mode = "legacy_bridge"
    try:
        from core.algo.arc_guides import build_interface_arc_guides

        arc_payload = build_interface_arc_guides(
            blade_segments["segments"],
            support_segments["segments"],
            frame=section.frame,
            radius=float(radius),
            interface_label=str(section.interface_label),
            support_plane_point=section.section_center,
            logger=logger,
        )
        preview_guide_items = list(arc_payload.get("guide_items") or [])
        preview_lambda_sections = list(arc_payload.get("lambda_items") or [])
        preview_guides = [item["shape"] for item in preview_guide_items if item.get("shape") is not None]
        guide_mode = "arc_pointwise"
    except Exception as arc_exc:
        if logger is not None:
            _fa._sb_log(logger, f"{section.interface_label}: arc guides failed, fallback to legacy bridge: {arc_exc}")
        for name in ("LE", "SS", "TE", "PS"):
            blade_segment, support_segment = _fa._sb_segment_alignment(
                blade_segments["segments"][name],
                support_segments["segments"][name],
            )
            edge = _fa._sb_make_bridge_curve(
                blade_segment["points"][0],
                support_segment["points"][0],
                section.frame["normal"],
                float(radius),
            )
            preview_guides.append(edge)
            preview_guide_items.append(
                {
                    "shape": edge,
                    "label": f"{section.interface_label} {name} Guide",
                    "color": (0.2, 1.0, 0.3),
                    "width": 2.5,
                }
            )

    feature_vertices = {}
    for name, point in section.feature_points.items():
        feature_vertices[name] = BRepBuilderAPI_MakeVertex(point).Vertex()

    return InterfaceSegments(
        interface_id=section.interface_id,
        interface_label=section.interface_label,
        blade_segments=blade_segments,
        support_segments=support_segments,
        feature_vertices=feature_vertices,
        preview_guides=preview_guides,
        preview_guide_items=preview_guide_items,
        preview_lambda_sections=preview_lambda_sections,
        metadata={
            "radius": float(radius),
            "guide_mode": guide_mode,
            "guide_count": int(len(preview_guides)),
            "lambda_section_count": int(len(preview_lambda_sections)),
        },
    )
