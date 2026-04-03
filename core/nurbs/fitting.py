# -*- coding: utf-8 -*-
"""内部 NURBS 拟合/构造辅助函数。

当前版本以“控制点直构”为主，用来把结构化点列和点网格快速转换成
内部 NURBS 对象，先打通 NURBS-first 架构。后续可替换为真正的
插值、最小二乘拟合或连续性约束求解器。
"""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

from .curve import NurbsCurve2D, NurbsCurve3D
from .surface import NurbsSurface


def make_open_uniform_knots(control_count: int, degree: int) -> Tuple[Tuple[float, ...], Tuple[int, ...]]:
    """生成压缩形式的 open-uniform knot 数据。

    返回 `(knots, multiplicities)`，适配内部 `NurbsCurve/NurbsSurface` 定义。
    """

    control_count = int(control_count)
    degree = int(degree)
    if control_count < 2:
        raise ValueError("至少需要 2 个控制点。")
    if degree < 1:
        raise ValueError("degree 必须 >= 1。")
    if control_count <= degree:
        degree = control_count - 1
    interior_count = max(control_count - degree - 1, 0)
    if interior_count == 0:
        return (0.0, 1.0), (degree + 1, degree + 1)
    step = 1.0 / float(interior_count + 1)
    knots = [0.0]
    mults = [degree + 1]
    for idx in range(1, interior_count + 1):
        knots.append(step * idx)
        mults.append(1)
    knots.append(1.0)
    mults.append(degree + 1)
    return tuple(knots), tuple(mults)


def make_curve3d_from_points(
    points: Sequence[Sequence[float]],
    degree: int = 3,
    metadata: Optional[dict] = None,
    exact_polyline: bool = False,
) -> NurbsCurve3D:
    """由 3D 点列构造内部曲线。

    `exact_polyline=True` 时退化为一阶折线，保证样本点逐点通过。
    """

    points = tuple(tuple(float(v) for v in row) for row in points)
    if len(points) < 2:
        raise ValueError("3D 曲线至少需要 2 个点。")
    local_degree = 1 if exact_polyline else min(int(degree), len(points) - 1)
    knots, mults = make_open_uniform_knots(len(points), local_degree)
    return NurbsCurve3D.from_lists(
        degree=local_degree,
        control_points=points,
        knots=knots,
        multiplicities=mults,
        metadata=dict(metadata or {}),
    )


def make_curve2d_from_points(
    points: Sequence[Sequence[float]],
    degree: int = 3,
    metadata: Optional[dict] = None,
    exact_polyline: bool = False,
) -> NurbsCurve2D:
    """由 2D 点列构造内部曲线。"""

    points = tuple(tuple(float(v) for v in row) for row in points)
    if len(points) < 2:
        raise ValueError("2D 曲线至少需要 2 个点。")
    local_degree = 1 if exact_polyline else min(int(degree), len(points) - 1)
    knots, mults = make_open_uniform_knots(len(points), local_degree)
    return NurbsCurve2D.from_lists(
        degree=local_degree,
        control_points=points,
        knots=knots,
        multiplicities=mults,
        metadata=dict(metadata or {}),
    )


def make_surface_from_grid(
    grid_points: Sequence[Sequence[Sequence[float]]],
    degree_u: int = 3,
    degree_v: int = 3,
    metadata: Optional[dict] = None,
    exact_grid: bool = False,
) -> NurbsSurface:
    """由结构化点网格构造内部曲面。

    第一版直接把点网格当作控制网格：
    - `exact_grid=True` 时使用一阶张量积面，方便保形调试
    - 默认使用低阶光顺控制网格，为后续真正拟合器预留接口
    """

    rows = tuple(tuple(tuple(float(v) for v in point) for point in row) for row in grid_points)
    if len(rows) < 2 or len(rows[0]) < 2:
        raise ValueError("曲面点网格至少需要 2x2。")
    row_width = len(rows[0])
    for row in rows:
        if len(row) != row_width:
            raise ValueError("曲面点网格每行列数必须一致。")
    local_degree_u = 1 if exact_grid else min(int(degree_u), len(rows) - 1)
    local_degree_v = 1 if exact_grid else min(int(degree_v), row_width - 1)
    knots_u, mults_u = make_open_uniform_knots(len(rows), local_degree_u)
    knots_v, mults_v = make_open_uniform_knots(row_width, local_degree_v)
    return NurbsSurface.from_lists(
        degree_u=local_degree_u,
        degree_v=local_degree_v,
        control_points=rows,
        knots_u=knots_u,
        mults_u=mults_u,
        knots_v=knots_v,
        mults_v=mults_v,
        metadata=dict(metadata or {}),
    )
