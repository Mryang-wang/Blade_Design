# -*- coding: utf-8 -*-
"""NURBS 曲面到 OCC 几何对象的编译。"""

from __future__ import annotations

from core.nurbs.surface import NurbsSurface

try:
    from OCC.Core.Geom import Geom_BSplineSurface
    from OCC.Core.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal, TColStd_Array2OfReal
    from OCC.Core.TColgp import TColgp_Array2OfPnt
    from OCC.Core.gp import gp_Pnt

    OCC_AVAILABLE = True
except Exception:
    OCC_AVAILABLE = False


def _require_occ() -> None:
    if not OCC_AVAILABLE:
        raise ImportError("pythonocc-core 不可用，无法编译 OCC 曲面。")


def _build_real_array(values):
    array = TColStd_Array1OfReal(1, len(values))
    for idx, value in enumerate(values, 1):
        array.SetValue(idx, float(value))
    return array


def _build_int_array(values):
    array = TColStd_Array1OfInteger(1, len(values))
    for idx, value in enumerate(values, 1):
        array.SetValue(idx, int(value))
    return array


def compile_surface(surface: NurbsSurface):
    _require_occ()
    row_count = len(surface.control_points)
    col_count = len(surface.control_points[0])
    poles = TColgp_Array2OfPnt(1, row_count, 1, col_count)
    for row_idx, row in enumerate(surface.control_points, 1):
        for col_idx, point in enumerate(row, 1):
            poles.SetValue(row_idx, col_idx, gp_Pnt(float(point[0]), float(point[1]), float(point[2])))
    knots_u = _build_real_array(surface.knots_u)
    mults_u = _build_int_array(surface.mults_u)
    knots_v = _build_real_array(surface.knots_v)
    mults_v = _build_int_array(surface.mults_v)
    if surface.weights is None:
        return Geom_BSplineSurface(
            poles,
            knots_u,
            knots_v,
            mults_u,
            mults_v,
            int(surface.degree_u),
            int(surface.degree_v),
            False,
            False,
        )
    weights = TColStd_Array2OfReal(1, row_count, 1, col_count)
    for row_idx, row in enumerate(surface.weights, 1):
        for col_idx, value in enumerate(row, 1):
            weights.SetValue(row_idx, col_idx, float(value))
    return Geom_BSplineSurface(
        poles,
        weights,
        knots_u,
        knots_v,
        mults_u,
        mults_v,
        int(surface.degree_u),
        int(surface.degree_v),
        False,
        False,
    )
