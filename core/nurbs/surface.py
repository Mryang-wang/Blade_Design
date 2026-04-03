# -*- coding: utf-8 -*-
"""NURBS 曲面对象。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .eval import expand_knot_vector, surface_point


Point3D = Tuple[float, float, float]
ControlGrid = Tuple[Tuple[Point3D, ...], ...]


def _as_grid(grid: Sequence[Sequence[Sequence[float]]]) -> ControlGrid:
    return tuple(
        tuple((float(p[0]), float(p[1]), float(p[2])) for p in row)
        for row in grid
    )


def _normalize(vec: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(vec))
    if norm < 1.0e-15:
        return np.zeros_like(vec)
    return vec / norm


@dataclass(frozen=True)
class NurbsSurface:
    degree_u: int
    degree_v: int
    control_points: ControlGrid
    knots_u: Tuple[float, ...]
    knots_v: Tuple[float, ...]
    mults_u: Tuple[int, ...]
    mults_v: Tuple[int, ...]
    weights: Optional[Tuple[Tuple[float, ...], ...]] = None
    metadata: Dict[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.degree_u < 1 or self.degree_v < 1:
            raise ValueError("NURBS 曲面两个方向的阶次必须 >= 1。")
        if len(self.control_points) <= self.degree_u:
            raise ValueError("U 向控制点数量必须大于 degree_u。")
        if not self.control_points or len(self.control_points[0]) <= self.degree_v:
            raise ValueError("V 向控制点数量必须大于 degree_v。")
        width = len(self.control_points[0])
        for row in self.control_points:
            if len(row) != width:
                raise ValueError("曲面控制网格每行长度必须一致。")
        if len(self.knots_u) != len(self.mults_u) or len(self.knots_v) != len(self.mults_v):
            raise ValueError("曲面 knot 与 multiplicity 数组长度不一致。")
        if self.weights is not None:
            if len(self.weights) != len(self.control_points):
                raise ValueError("曲面 weights 行数与控制网格不一致。")
            for row_weights, row_points in zip(self.weights, self.control_points):
                if len(row_weights) != len(row_points):
                    raise ValueError("曲面 weights 列数与控制网格不一致。")

    @property
    def knot_vector_u(self) -> np.ndarray:
        return expand_knot_vector(self.knots_u, self.mults_u)

    @property
    def knot_vector_v(self) -> np.ndarray:
        return expand_knot_vector(self.knots_v, self.mults_v)

    @property
    def domain_u(self) -> Tuple[float, float]:
        vec = self.knot_vector_u
        return float(vec[0]), float(vec[-1])

    @property
    def domain_v(self) -> Tuple[float, float]:
        vec = self.knot_vector_v
        return float(vec[0]), float(vec[-1])

    def point(self, u: float, v: float) -> Point3D:
        value = surface_point(
            degree_u=self.degree_u,
            degree_v=self.degree_v,
            control_points=self.control_points,
            knots_u=self.knots_u,
            mults_u=self.mults_u,
            knots_v=self.knots_v,
            mults_v=self.mults_v,
            u=float(u),
            v=float(v),
            weights=self.weights,
        )
        return float(value[0]), float(value[1]), float(value[2])

    def derivatives(self, u: float, v: float, delta: float = 1.0e-4) -> Dict[str, Point3D]:
        """使用有限差分计算一阶和二阶导数。"""

        u0, u1 = self.domain_u
        v0, v1 = self.domain_v
        du = max(min(float(delta), (u1 - u0) * 0.25), 1.0e-6)
        dv = max(min(float(delta), (v1 - v0) * 0.25), 1.0e-6)
        uc = min(max(float(u), u0 + du), u1 - du)
        vc = min(max(float(v), v0 + dv), v1 - dv)
        p = np.asarray(self.point(uc, vc), dtype=float)
        pu_minus = np.asarray(self.point(uc - du, vc), dtype=float)
        pu_plus = np.asarray(self.point(uc + du, vc), dtype=float)
        pv_minus = np.asarray(self.point(uc, vc - dv), dtype=float)
        pv_plus = np.asarray(self.point(uc, vc + dv), dtype=float)
        puv_mm = np.asarray(self.point(uc - du, vc - dv), dtype=float)
        puv_mp = np.asarray(self.point(uc - du, vc + dv), dtype=float)
        puv_pm = np.asarray(self.point(uc + du, vc - dv), dtype=float)
        puv_pp = np.asarray(self.point(uc + du, vc + dv), dtype=float)
        du_vec = (pu_plus - pu_minus) / (2.0 * du)
        dv_vec = (pv_plus - pv_minus) / (2.0 * dv)
        duu_vec = (pu_plus - (2.0 * p) + pu_minus) / (du * du)
        dvv_vec = (pv_plus - (2.0 * p) + pv_minus) / (dv * dv)
        duv_vec = (puv_pp - puv_pm - puv_mp + puv_mm) / (4.0 * du * dv)
        normal = _normalize(np.cross(du_vec, dv_vec))
        return {
            "point": tuple(float(vv) for vv in p),
            "du": tuple(float(vv) for vv in du_vec),
            "dv": tuple(float(vv) for vv in dv_vec),
            "duu": tuple(float(vv) for vv in duu_vec),
            "duv": tuple(float(vv) for vv in duv_vec),
            "dvv": tuple(float(vv) for vv in dvv_vec),
            "normal": tuple(float(vv) for vv in normal),
        }

    def project_point(self, point: Sequence[float], samples_u: int = 32, samples_v: int = 32) -> Dict[str, object]:
        """第一版投影使用规则网格粗搜索。"""

        target = np.asarray(point, dtype=float)
        u0, u1 = self.domain_u
        v0, v1 = self.domain_v
        best = None
        for u in np.linspace(u0, u1, max(int(samples_u), 2)):
            for v in np.linspace(v0, v1, max(int(samples_v), 2)):
                p = np.asarray(self.point(float(u), float(v)), dtype=float)
                dist = float(np.linalg.norm(p - target))
                if best is None or dist < best["distance"]:
                    best = {
                        "u": float(u),
                        "v": float(v),
                        "point": (float(p[0]), float(p[1]), float(p[2])),
                        "distance": dist,
                    }
        return best or {"u": u0, "v": v0, "point": self.point(u0, v0), "distance": float("inf")}

    def sample_grid(self, count_u: int, count_v: int) -> List[List[Point3D]]:
        count_u = max(int(count_u), 2)
        count_v = max(int(count_v), 2)
        u0, u1 = self.domain_u
        v0, v1 = self.domain_v
        grid = []
        for u in np.linspace(u0, u1, count_u):
            row = []
            for v in np.linspace(v0, v1, count_v):
                row.append(self.point(float(u), float(v)))
            grid.append(row)
        return grid

    @classmethod
    def from_lists(
        cls,
        degree_u: int,
        degree_v: int,
        control_points: Sequence[Sequence[Sequence[float]]],
        knots_u: Sequence[float],
        mults_u: Sequence[int],
        knots_v: Sequence[float],
        mults_v: Sequence[int],
        weights: Optional[Sequence[Sequence[float]]] = None,
        metadata: Optional[Dict[str, object]] = None,
    ) -> "NurbsSurface":
        weight_grid = None
        if weights is not None:
            weight_grid = tuple(tuple(float(v) for v in row) for row in weights)
        return cls(
            degree_u=int(degree_u),
            degree_v=int(degree_v),
            control_points=_as_grid(control_points),
            knots_u=tuple(float(v) for v in knots_u),
            knots_v=tuple(float(v) for v in knots_v),
            mults_u=tuple(int(v) for v in mults_u),
            mults_v=tuple(int(v) for v in mults_v),
            weights=weight_grid,
            metadata=dict(metadata or {}),
        )
