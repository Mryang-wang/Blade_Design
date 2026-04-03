# -*- coding: utf-8 -*-
"""
Segment correspondence for arc-guide generation.

Root-cause fix:
- Use one stable source only: ordered `segment["points"]`.
- Do not re-sample from fragmented edges first.
- Keep sample count controlled by segment target (36/48), not raw point count.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, List, Sequence


@dataclass
class SegmentCorrespondence:
    blade_points: List[Any]
    support_points: List[Any]
    sample_count: int


def _dedupe_points(points: Sequence[Any], tol: float = 1.0e-7) -> List[Any]:
    out: List[Any] = []
    for pt in list(points or []):
        if out and float(out[-1].Distance(pt)) <= float(tol):
            continue
        out.append(pt)
    return out


def _arc_length_params(points: Sequence[Any]) -> List[float]:
    if not points:
        return []
    if len(points) == 1:
        return [0.0]
    s_vals = [0.0]
    total = 0.0
    for idx in range(1, len(points)):
        total += float(points[idx].Distance(points[idx - 1]))
        s_vals.append(total)
    if total <= 1.0e-12:
        return [float(i) / float(max(len(points) - 1, 1)) for i in range(len(points))]
    return [float(v / total) for v in s_vals]


def _sample_polyline(points: Sequence[Any], sample_count: int) -> List[Any]:
    from OCC.Core.gp import gp_Pnt

    pts = _dedupe_points(points or [])
    if len(pts) < 2:
        return list(pts)
    count = max(2, int(sample_count))
    s_vals = _arc_length_params(pts)
    if len(s_vals) != len(pts):
        return list(pts)

    out = []
    cursor = 0
    for idx in range(count):
        t_val = float(idx) / float(max(count - 1, 1))
        while cursor + 1 < len(s_vals) and s_vals[cursor + 1] < t_val:
            cursor += 1
        if cursor + 1 >= len(s_vals):
            out.append(gp_Pnt(pts[-1].X(), pts[-1].Y(), pts[-1].Z()))
            continue
        s0 = s_vals[cursor]
        s1 = s_vals[cursor + 1]
        p0 = pts[cursor]
        p1 = pts[cursor + 1]
        ratio = 0.0 if abs(s1 - s0) <= 1.0e-14 else (t_val - s0) / (s1 - s0)
        ratio = max(0.0, min(1.0, float(ratio)))
        out.append(
            gp_Pnt(
                float(p0.X() + (p1.X() - p0.X()) * ratio),
                float(p0.Y() + (p1.Y() - p0.Y()) * ratio),
                float(p0.Z() + (p1.Z() - p0.Z()) * ratio),
            )
        )

    out[0] = gp_Pnt(pts[0].X(), pts[0].Y(), pts[0].Z())
    out[-1] = gp_Pnt(pts[-1].X(), pts[-1].Y(), pts[-1].Z())
    return out


def _collect_segment_points(segment: dict) -> List[Any]:
    """
    Stable source for correspondence:
    1) Prefer segment points prepared by boundary segmenter.
    2) Fallback to edge sampling when points are missing/degenerate.
    """
    from core.algo import fillet_algo as _fa

    pts = _dedupe_points(segment.get("points") or [])
    if len(pts) >= 2:
        return pts

    edges = list(segment.get("edges") or [])
    if edges:
        # For single spline-like segment edge, chain endpoints are only 2 points.
        # Use curve sampling to preserve segment shape.
        if len(edges) <= 2:
            sample_pts, _, _, _ = _fa._sb_sample_wire(edges, samples_per_edge=14)
            sample_pts = _dedupe_points(sample_pts)
            if len(sample_pts) >= 2:
                return sample_pts
        chain_pts = _dedupe_points(_fa._sb_chain_points_from_edges(edges))
        if len(chain_pts) >= 2:
            return chain_pts

    # Conservative fallback only when both sources are missing.
    if edges:
        sample_pts, _, _, _ = _fa._sb_sample_wire(edges, samples_per_edge=6)
        sample_pts = _dedupe_points(sample_pts)
        if len(sample_pts) >= 2:
            return sample_pts
    return pts


def build_segment_correspondence(
    blade_segment: dict,
    support_segment: dict,
    *,
    sample_count: int = 36,
    logger=None,
    label: str = "SEG",
) -> SegmentCorrespondence:
    blade_raw = _collect_segment_points(blade_segment)
    support_raw = _collect_segment_points(support_segment)
    if len(blade_raw) < 2 or len(support_raw) < 2:
        raise RuntimeError(f"{label}: correspondence build failed (insufficient boundary points)")

    # Keep deterministic fixed density per segment; do not amplify by raw point count.
    target_count = max(16, min(64, int(sample_count)))
    blade_points = _sample_polyline(blade_raw, target_count)
    support_points = _sample_polyline(support_raw, target_count)
    if len(blade_points) != len(support_points):
        raise RuntimeError(f"{label}: correspondence sample count mismatch")

    if logger is not None:
        from core.algo import fillet_algo as _fa

        blade_edges = len(list(blade_segment.get("edges") or []))
        support_edges = len(list(support_segment.get("edges") or []))
        _fa._sb_log(
            logger,
            f"{label}: correspondence ready (samples={len(blade_points)}, "
            f"blade_raw={len(blade_raw)}, support_raw={len(support_raw)}, "
            f"blade_edges={blade_edges}, support_edges={support_edges})",
        )

    return SegmentCorrespondence(
        blade_points=list(blade_points),
        support_points=list(support_points),
        sample_count=len(blade_points),
    )
