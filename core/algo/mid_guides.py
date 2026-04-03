# -*- coding: utf-8 -*-
"""
文件用途：
- 在 blade/support 边界之间生成中间导引曲线（内部约束）。
- 使用离散弯曲能量平滑，降低 LE/TE 区域局部扭曲。

主要函数：
- `build_mid_guides()`：生成多条中间导引曲线。
"""

from __future__ import annotations

from typing import Any, Dict, Iterable, List


def _smooth_polyline(points: List[Any], iterations: int = 6, alpha: float = 0.35) -> List[Any]:
    """对点列做离散最小弯曲平滑（端点固定）。"""
    from OCC.Core.gp import gp_Pnt

    pts = list(points or [])
    if len(pts) < 3:
        return pts

    coords = [[float(p.X()), float(p.Y()), float(p.Z())] for p in pts]
    for _ in range(max(0, int(iterations))):
        new_coords = [list(c) for c in coords]
        for idx in range(1, len(coords) - 1):
            prev_pt = coords[idx - 1]
            cur_pt = coords[idx]
            next_pt = coords[idx + 1]
            target = [
                0.5 * (prev_pt[0] + next_pt[0]),
                0.5 * (prev_pt[1] + next_pt[1]),
                0.5 * (prev_pt[2] + next_pt[2]),
            ]
            new_coords[idx][0] = cur_pt[0] + float(alpha) * (target[0] - cur_pt[0])
            new_coords[idx][1] = cur_pt[1] + float(alpha) * (target[1] - cur_pt[1])
            new_coords[idx][2] = cur_pt[2] + float(alpha) * (target[2] - cur_pt[2])
        coords = new_coords
    return [gp_Pnt(float(x), float(y), float(z)) for x, y, z in coords]


def _interpolate_points(blade_points: List[Any], support_points: List[Any], lam: float) -> List[Any]:
    """按同参数点对进行线性插值，生成一条中间曲线。"""
    from OCC.Core.gp import gp_Pnt

    if len(blade_points) != len(support_points):
        raise RuntimeError("中间导引曲线插值失败：两侧点数不一致")
    ratio = max(0.0, min(1.0, float(lam)))
    out = []
    for blade_pt, support_pt in zip(blade_points, support_points):
        out.append(
            gp_Pnt(
                float(blade_pt.X() * (1.0 - ratio) + support_pt.X() * ratio),
                float(blade_pt.Y() * (1.0 - ratio) + support_pt.Y() * ratio),
                float(blade_pt.Z() * (1.0 - ratio) + support_pt.Z() * ratio),
            )
        )
    return out


def build_mid_guides(
    blade_points: List[Any],
    support_points: List[Any],
    *,
    levels: Iterable[float] = (0.25, 0.50, 0.75),
    smooth_iterations: int = 6,
    logger=None,
    label: str = "SEG",
) -> List[Dict[str, Any]]:
    """
    生成多条中间导引曲线。

    返回格式：
    - [{"lambda": 0.25, "points": [...]}, ...]
    """
    guides: List[Dict[str, Any]] = []
    for lam in levels:
        pts = _interpolate_points(blade_points, support_points, float(lam))
        pts = _smooth_polyline(pts, iterations=smooth_iterations, alpha=0.35)
        # 强制端点与插值端点一致，保证边界连通稳定。
        if pts:
            pts[0] = _interpolate_points(blade_points[:1], support_points[:1], float(lam))[0]
            pts[-1] = _interpolate_points(blade_points[-1:], support_points[-1:], float(lam))[0]
        guides.append({"lambda": float(lam), "points": list(pts)})

    if logger is not None:
        from core.algo import fillet_algo as _fa

        _fa._sb_log(
            logger,
            f"{label}: mid-guides built (count={len(guides)}, levels={[float(g['lambda']) for g in guides]})",
        )
    return guides

