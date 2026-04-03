# -*- coding: utf-8 -*-
"""NURBS 曲线到 OCC 几何对象的编译。"""

from __future__ import annotations

from core.nurbs.curve import NurbsCurve2D, NurbsCurve3D

try:
    from OCC.Core.Geom import Geom_BSplineCurve
    from OCC.Core.Geom2d import Geom2d_BSplineCurve
    from OCC.Core.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal
    from OCC.Core.TColgp import TColgp_Array1OfPnt, TColgp_Array1OfPnt2d
    from OCC.Core.gp import gp_Pnt, gp_Pnt2d

    OCC_AVAILABLE = True
except Exception:
    OCC_AVAILABLE = False


def _require_occ() -> None:
    if not OCC_AVAILABLE:
        raise ImportError("pythonocc-core 不可用，无法编译 OCC 曲线。")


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


def compile_curve3d(curve: NurbsCurve3D):
    _require_occ()
    poles = TColgp_Array1OfPnt(1, len(curve.control_points))
    for idx, point in enumerate(curve.control_points, 1):
        poles.SetValue(idx, gp_Pnt(float(point[0]), float(point[1]), float(point[2])))
    knots = _build_real_array(curve.knots)
    mults = _build_int_array(curve.multiplicities)
    if curve.weights is None:
        return Geom_BSplineCurve(poles, knots, mults, int(curve.degree), False)
    weights = _build_real_array(curve.weights)
    return Geom_BSplineCurve(poles, weights, knots, mults, int(curve.degree), False)


def compile_curve2d(curve: NurbsCurve2D):
    _require_occ()
    poles = TColgp_Array1OfPnt2d(1, len(curve.control_points))
    for idx, point in enumerate(curve.control_points, 1):
        poles.SetValue(idx, gp_Pnt2d(float(point[0]), float(point[1])))
    knots = _build_real_array(curve.knots)
    mults = _build_int_array(curve.multiplicities)
    if curve.weights is None:
        return Geom2d_BSplineCurve(poles, knots, mults, int(curve.degree), False)
    weights = _build_real_array(curve.weights)
    return Geom2d_BSplineCurve(poles, weights, knots, mults, int(curve.degree), False)
