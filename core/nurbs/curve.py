# -*- coding: utf-8 -*-
"""NURBS 曲线对象。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .eval import curve_point, expand_knot_vector


Point = Tuple[float, ...]


def _as_point_tuple(points: Sequence[Sequence[float]]) -> Tuple[Point, ...]:
    return tuple(tuple(float(value) for value in row) for row in points)


@dataclass(frozen=True)
class _NurbsCurveBase:
    degree: int
    control_points: Tuple[Point, ...]
    knots: Tuple[float, ...]
    multiplicities: Tuple[int, ...]
    weights: Optional[Tuple[float, ...]] = None
    metadata: Dict[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.degree < 1:
            raise ValueError("NURBS 曲线阶次必须 >= 1。")
        if len(self.control_points) <= self.degree:
            raise ValueError("控制点数量必须大于曲线阶次。")
        if len(self.knots) != len(self.multiplicities):
            raise ValueError("knots 与 multiplicities 长度不一致。")
        if self.weights is not None and len(self.weights) != len(self.control_points):
            raise ValueError("weights 数量必须与控制点数量一致。")
        dim = self.dimension
        for point in self.control_points:
            if len(point) != dim:
                raise ValueError("控制点维度不一致。")

    @property
    def dimension(self) -> int:
        raise NotImplementedError

    @property
    def knot_vector(self) -> np.ndarray:
        return expand_knot_vector(self.knots, self.multiplicities)

    @property
    def domain(self) -> Tuple[float, float]:
        vector = self.knot_vector
        return float(vector[0]), float(vector[-1])

    def point(self, parameter: float) -> Point:
        value = curve_point(
            degree=self.degree,
            control_points=self.control_points,
            knots=self.knots,
            multiplicities=self.multiplicities,
            u=float(parameter),
            weights=self.weights,
        )
        return tuple(float(v) for v in value)

    def sample(self, count: int) -> List[Point]:
        count = max(int(count), 2)
        u0, u1 = self.domain
        params = np.linspace(u0, u1, count)
        return [self.point(float(p)) for p in params]

    @classmethod
    def from_lists(
        cls,
        degree: int,
        control_points: Sequence[Sequence[float]],
        knots: Sequence[float],
        multiplicities: Sequence[int],
        weights: Optional[Sequence[float]] = None,
        metadata: Optional[Dict[str, object]] = None,
    ) -> "_NurbsCurveBase":
        return cls(
            degree=int(degree),
            control_points=_as_point_tuple(control_points),
            knots=tuple(float(v) for v in knots),
            multiplicities=tuple(int(v) for v in multiplicities),
            weights=None if weights is None else tuple(float(v) for v in weights),
            metadata=dict(metadata or {}),
        )


@dataclass(frozen=True)
class NurbsCurve2D(_NurbsCurveBase):
    @property
    def dimension(self) -> int:
        return 2


@dataclass(frozen=True)
class NurbsCurve3D(_NurbsCurveBase):
    @property
    def dimension(self) -> int:
        return 3
