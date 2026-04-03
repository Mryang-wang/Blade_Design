# -*- coding: utf-8 -*-
"""NURBS 辅助操作。"""

from __future__ import annotations

from .curve import NurbsCurve2D, NurbsCurve3D
from .surface import NurbsSurface


def sample_curve(curve: NurbsCurve2D, count: int):
    return curve.sample(count)


def sample_curve3d(curve: NurbsCurve3D, count: int):
    return curve.sample(count)


def sample_surface(surface: NurbsSurface, count_u: int, count_v: int):
    return surface.sample_grid(count_u, count_v)
