# -*- coding: utf-8 -*-
"""
Arc guides + lambda sections for trim-preview.

Root-cause oriented simplification:
- Keep one stable pipeline, remove cross-segment seam anchor forcing.
- Build each segment independently from stable correspondence points.
- Keep neighboring guide direction propagation inside the same segment only.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Tuple

import numpy as np


def _to_vec3(value: Any, default: Tuple[float, float, float]) -> np.ndarray:
    try:
        if isinstance(value, (tuple, list)) and len(value) >= 3:
            arr = np.asarray([float(value[0]), float(value[1]), float(value[2])], dtype=float)
            if np.linalg.norm(arr) > 1.0e-12:
                return arr
    except Exception:
        pass
    try:
        arr = np.asarray([float(value.X()), float(value.Y()), float(value.Z())], dtype=float)
        if np.linalg.norm(arr) > 1.0e-12:
            return arr
    except Exception:
        pass
    return np.asarray(default, dtype=float)


def _normalize(vec: np.ndarray, fallback: Tuple[float, float, float]) -> np.ndarray:
    norm_val = float(np.linalg.norm(vec))
    if norm_val <= 1.0e-12:
        return np.asarray(fallback, dtype=float)
    return np.asarray(vec, dtype=float) / norm_val


def _pick_bulge_direction(chord_dir: np.ndarray, preferred_dir: np.ndarray) -> np.ndarray:
    candidate = preferred_dir - float(np.dot(preferred_dir, chord_dir)) * chord_dir
    if float(np.linalg.norm(candidate)) > 1.0e-9:
        return _normalize(candidate, (1.0, 0.0, 0.0))
    for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
        test = np.asarray(axis, dtype=float)
        candidate = test - float(np.dot(test, chord_dir)) * chord_dir
        if float(np.linalg.norm(candidate)) > 1.0e-9:
            return _normalize(candidate, (1.0, 0.0, 0.0))
    return _normalize(np.cross(chord_dir, np.asarray((0.0, 0.0, 1.0), dtype=float)), (1.0, 0.0, 0.0))


def _signed_distance_to_plane(point_vec: np.ndarray, plane_point: np.ndarray, plane_normal: np.ndarray) -> float:
    normal = _normalize(plane_normal, (0.0, 0.0, 1.0))
    return float(np.dot(point_vec - plane_point, normal))


def _sample_edge_signed_distances(
    edge: Any,
    *,
    plane_point: np.ndarray,
    plane_normal: np.ndarray,
    sample_count: int = 25,
) -> List[float]:
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

    adaptor = BRepAdaptor_Curve(edge)
    u0 = float(adaptor.FirstParameter())
    u1 = float(adaptor.LastParameter())
    out: List[float] = []
    n = max(3, int(sample_count))
    for idx in range(n):
        ratio = float(idx) / float(n - 1)
        pt = adaptor.Value(u0 + (u1 - u0) * ratio)
        p_vec = np.asarray((float(pt.X()), float(pt.Y()), float(pt.Z())), dtype=float)
        out.append(_signed_distance_to_plane(p_vec, plane_point, plane_normal))
    return out


def _edge_outside_signed_distance_band(
    edge: Any,
    *,
    plane_point: np.ndarray | None,
    plane_normal: np.ndarray | None,
    d_start: float | None,
    d_end: float | None,
    tol: float = 1.0e-6,
) -> bool:
    if plane_point is None or plane_normal is None or d_start is None or d_end is None:
        return False
    lower = min(float(d_start), float(d_end)) - abs(float(tol))
    upper = max(float(d_start), float(d_end)) + abs(float(tol))
    try:
        values = _sample_edge_signed_distances(
            edge,
            plane_point=plane_point,
            plane_normal=plane_normal,
            sample_count=25,
        )
        return any((val < lower) or (val > upper) for val in values)
    except Exception:
        return False


def _make_arc_guide_edge(
    start_point: Any,
    end_point: Any,
    *,
    preferred_dir: np.ndarray,
    user_radius: float,
    plane_point: np.ndarray | None = None,
    plane_normal: np.ndarray | None = None,
    prev_bulge_dir: np.ndarray | None = None,
) -> Tuple[Any, float, np.ndarray]:
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCC.Core.GC import GC_MakeArcOfCircle
    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    ax = float(start_point.X())
    ay = float(start_point.Y())
    az = float(start_point.Z())
    bx = float(end_point.X())
    by = float(end_point.Y())
    bz = float(end_point.Z())

    chord = np.asarray((bx - ax, by - ay, bz - az), dtype=float)
    chord_len = float(np.linalg.norm(chord))
    local_radius = max(float(user_radius), 1.0e-6)
    if chord_len <= 1.0e-9:
        edge = BRepBuilderAPI_MakeEdge(start_point, end_point).Edge()
        return edge, float(local_radius), _normalize(preferred_dir, (1.0, 0.0, 0.0))

    chord_dir = chord / chord_len
    exact_arc_solvable = chord_len <= 2.0 * local_radius - 1.0e-9
    half_chord = 0.5 * chord_len
    if exact_arc_solvable:
        h = math.sqrt(max(local_radius * local_radius - half_chord * half_chord, 0.0))
        bulge_base = max(local_radius - h, 1.0e-6)
    else:
        # c > 2R: fixed-radius arc unsolved; keep radius as bulge scale (no auto enlargement).
        bulge_base = float(local_radius)

    start_vec = np.asarray((ax, ay, az), dtype=float)
    end_vec = np.asarray((bx, by, bz), dtype=float)
    d_start = None
    d_end = None
    if plane_point is not None and plane_normal is not None:
        d_start = _signed_distance_to_plane(start_vec, plane_point, plane_normal)
        d_end = _signed_distance_to_plane(end_vec, plane_point, plane_normal)

    dir_pos = _pick_bulge_direction(chord_dir, preferred_dir)
    dir_neg = _pick_bulge_direction(chord_dir, -preferred_dir)
    sign_order = (1.0, -1.0)
    if prev_bulge_dir is not None:
        prev = _normalize(prev_bulge_dir, (1.0, 0.0, 0.0))
        if float(np.dot(dir_neg, prev)) > float(np.dot(dir_pos, prev)):
            sign_order = (-1.0, 1.0)

    for sign in sign_order:
        bulge_dir = dir_pos if sign > 0.0 else dir_neg
        if plane_normal is not None:
            pn = _normalize(plane_normal, (0.0, 0.0, 1.0))
            tangent_dir = bulge_dir - float(np.dot(bulge_dir, pn)) * pn
            if float(np.linalg.norm(tangent_dir)) > 1.0e-9:
                bulge_dir = _normalize(tangent_dir, tuple(bulge_dir.tolist()))
        if prev_bulge_dir is not None and float(np.dot(bulge_dir, prev_bulge_dir)) < 0.0:
            bulge_dir = -bulge_dir

        for bulge_scale in (1.0, 0.85, 0.65, 0.45, 0.30, 0.18, 0.10, 0.05, 0.0):
            this_bulge = float(bulge_base) * float(bulge_scale)
            mid_vec = np.asarray(
                (
                    0.5 * (ax + bx) + float(bulge_dir[0] * this_bulge),
                    0.5 * (ay + by) + float(bulge_dir[1] * this_bulge),
                    0.5 * (az + bz) + float(bulge_dir[2] * this_bulge),
                ),
                dtype=float,
            )
            mid_pt = gp_Pnt(float(mid_vec[0]), float(mid_vec[1]), float(mid_vec[2]))

            edge = None
            if exact_arc_solvable:
                try:
                    arc = GC_MakeArcOfCircle(start_point, mid_pt, end_point)
                    if arc.IsDone():
                        edge = BRepBuilderAPI_MakeEdge(arc.Value()).Edge()
                except Exception:
                    edge = None
            if edge is None:
                edge = _fa._sb_make_bspline_edge([start_point, mid_pt, end_point])
            if edge is None or _fa._sb_is_null(edge):
                continue

            if _edge_outside_signed_distance_band(
                edge,
                plane_point=plane_point,
                plane_normal=plane_normal,
                d_start=d_start,
                d_end=d_end,
                tol=1.0e-5,
            ):
                continue
            return edge, float(local_radius), bulge_dir

    edge = BRepBuilderAPI_MakeEdge(start_point, end_point).Edge()
    return edge, float(local_radius), dir_pos


def _edge_point_at_lambda(edge: Any, lam: float) -> Any:
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

    adaptor = BRepAdaptor_Curve(edge)
    u0 = float(adaptor.FirstParameter())
    u1 = float(adaptor.LastParameter())
    ratio = max(0.0, min(1.0, float(lam)))
    return adaptor.Value(u0 + (u1 - u0) * ratio)


def _segment_levels(segment_name: str) -> Tuple[float, ...]:
    upper = str(segment_name).upper()
    if upper in {"LE", "TE"}:
        return (0.20, 0.40, 0.60, 0.80)
    return (0.25, 0.50, 0.75)


def _segment_samples(segment_name: str) -> int:
    # LE/TE display guides were visually too dense; keep side segments unchanged
    # and moderately reduce LE/TE sampling density.
    return 32 if str(segment_name).upper() in {"LE", "TE"} else 36


def build_segment_arc_guides(
    blade_segment: Dict[str, Any],
    support_segment: Dict[str, Any],
    *,
    frame: Dict[str, Any],
    radius: float,
    segment_name: str,
    interface_label: str = "Interface",
    support_plane_point: Any = None,
    logger=None,
) -> Dict[str, Any]:
    from core.algo import fillet_algo as _fa
    from core.algo.transition_correspondence import build_segment_correspondence

    aligned_blade, aligned_support = _fa._sb_segment_alignment(blade_segment, support_segment)
    correspondence = build_segment_correspondence(
        aligned_blade,
        aligned_support,
        sample_count=_segment_samples(segment_name),
        logger=logger,
        label=f"{interface_label}:{segment_name}",
    )

    span_axis = _to_vec3(frame.get("span_axis"), (0.0, 0.0, 1.0))
    normal = _to_vec3(frame.get("normal"), (0.0, 0.0, 1.0))
    base_dir = _normalize(span_axis + 0.35 * normal, (0.0, 0.0, 1.0))
    iface_text = str(interface_label).strip().lower()
    is_shroud = ("shroud" in iface_text) or ("围带" in str(interface_label))
    preferred = _normalize(base_dir if is_shroud else -base_dir, (0.0, 0.0, 1.0))

    plane_point_arr = _to_vec3(support_plane_point, (0.0, 0.0, 0.0)) if support_plane_point is not None else None
    plane_normal_arr = _normalize(normal, (0.0, 0.0, 1.0))

    guide_edges: List[Any] = []
    local_radii: List[float] = []
    prev_dir = None
    for blade_pt, support_pt in zip(correspondence.blade_points, correspondence.support_points):
        guide_edge, local_r, used_dir = _make_arc_guide_edge(
            blade_pt,
            support_pt,
            preferred_dir=preferred,
            user_radius=float(radius),
            plane_point=plane_point_arr,
            plane_normal=plane_normal_arr,
            prev_bulge_dir=prev_dir,
        )
        guide_edges.append(guide_edge)
        local_radii.append(float(local_r))
        prev_dir = used_dir

    guide_items = []
    for idx, edge in enumerate(guide_edges, start=1):
        guide_items.append(
            {
                "shape": edge,
                "label": f"{interface_label} {segment_name} Guide {idx:02d}",
                "color": (0.2, 1.0, 0.3),
                "width": 1.8,
                "kind": "guide",
            }
        )

    lambda_items = []
    levels = _segment_levels(segment_name)
    for lam in levels:
        section_points = []
        for edge in guide_edges:
            try:
                section_points.append(_edge_point_at_lambda(edge, lam))
            except Exception:
                continue
        if len(section_points) < 2:
            continue
        edge = _fa._sb_make_bspline_edge(section_points)
        if edge is None:
            continue
        lambda_items.append(
            {
                "shape": edge,
                "label": f"{interface_label} {segment_name} lambda={lam:.2f}",
                "color": (0.15, 0.95, 0.95),
                "width": 1.4,
                "kind": "lambda_section",
                "segment": str(segment_name),
                "lambda": float(lam),
            }
        )

    if logger is not None and local_radii:
        _fa._sb_log(
            logger,
            f"{interface_label}:{segment_name}: guide radius input={float(radius):.4f}, "
            f"local[min,max]=({min(local_radii):.4f},{max(local_radii):.4f}), guides={len(guide_edges)}",
        )

    return {
        "segment": str(segment_name),
        "guide_edges": guide_edges,
        "guide_items": guide_items,
        "lambda_items": lambda_items,
        "blade_points": list(correspondence.blade_points),
        "support_points": list(correspondence.support_points),
        "local_radii": list(local_radii),
    }


def build_interface_arc_guides(
    blade_segments: Dict[str, Dict[str, Any]],
    support_segments: Dict[str, Dict[str, Any]],
    *,
    frame: Dict[str, Any],
    radius: float,
    interface_label: str = "Interface",
    support_plane_point: Any = None,
    segment_order: Iterable[str] = ("PS", "LE", "SS", "TE"),
    logger=None,
) -> Dict[str, Any]:
    from core.algo import fillet_algo as _fa

    all_guide_items: List[Dict[str, Any]] = []
    all_lambda_items: List[Dict[str, Any]] = []
    by_segment: Dict[str, Dict[str, Any]] = {}

    for name in tuple(segment_order):
        blade_seg = (blade_segments or {}).get(name)
        support_seg = (support_segments or {}).get(name)
        if blade_seg is None or support_seg is None:
            continue
        payload = build_segment_arc_guides(
            blade_seg,
            support_seg,
            frame=frame,
            radius=float(radius),
            segment_name=str(name),
            interface_label=str(interface_label),
            support_plane_point=support_plane_point,
            logger=logger,
        )
        by_segment[str(name)] = payload
        all_guide_items.extend(list(payload.get("guide_items") or []))
        all_lambda_items.extend(list(payload.get("lambda_items") or []))

    if logger is not None:
        _fa._sb_log(
            logger,
            f"{interface_label}: arc guides ready "
            f"(guides={len(all_guide_items)}, lambda_sections={len(all_lambda_items)})",
        )
    return {
        "guide_items": all_guide_items,
        "lambda_items": all_lambda_items,
        "by_segment": by_segment,
    }
