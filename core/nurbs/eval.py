# -*- coding: utf-8 -*-
"""纯 Python / NumPy 的基础 NURBS 求值器。"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np


def expand_knot_vector(knots: Sequence[float], multiplicities: Sequence[int]) -> np.ndarray:
    if len(knots) != len(multiplicities):
        raise ValueError("knots 与 multiplicities 长度不一致。")
    expanded = []
    for knot, mult in zip(knots, multiplicities):
        expanded.extend([float(knot)] * int(mult))
    if not expanded:
        raise ValueError("展开后的 knot vector 为空。")
    return np.asarray(expanded, dtype=float)


def _clamp_parameter(u: float, knot_vector: np.ndarray) -> float:
    lower = float(knot_vector[0])
    upper = float(knot_vector[-1])
    if u <= lower:
        return lower
    if u >= upper:
        return upper - 1.0e-12
    return float(u)


def find_span(degree: int, knot_vector: np.ndarray, ctrl_count: int, u: float) -> int:
    n = ctrl_count - 1
    if n < degree:
        raise ValueError("控制点数量不足以支撑当前阶次。")
    u = _clamp_parameter(u, knot_vector)
    if u >= knot_vector[n + 1]:
        return n
    low = degree
    high = n + 1
    mid = (low + high) // 2
    while u < knot_vector[mid] or u >= knot_vector[mid + 1]:
        if u < knot_vector[mid]:
            high = mid
        else:
            low = mid
        mid = (low + high) // 2
    return mid


def basis_functions(span: int, u: float, degree: int, knot_vector: np.ndarray) -> np.ndarray:
    u = _clamp_parameter(u, knot_vector)
    basis = np.zeros(degree + 1, dtype=float)
    left = np.zeros(degree + 1, dtype=float)
    right = np.zeros(degree + 1, dtype=float)
    basis[0] = 1.0
    for j in range(1, degree + 1):
        left[j] = u - knot_vector[span + 1 - j]
        right[j] = knot_vector[span + j] - u
        saved = 0.0
        for r in range(j):
            denom = right[r + 1] + left[j - r]
            temp = 0.0 if abs(denom) < 1.0e-15 else basis[r] / denom
            basis[r] = saved + right[r + 1] * temp
            saved = left[j - r] * temp
        basis[j] = saved
    return basis


def curve_point(
    degree: int,
    control_points: Sequence[Sequence[float]],
    knots: Sequence[float],
    multiplicities: Sequence[int],
    u: float,
    weights: Optional[Sequence[float]] = None,
) -> np.ndarray:
    ctrl = np.asarray(control_points, dtype=float)
    if ctrl.ndim != 2:
        raise ValueError("curve control_points 必须是二维数组。")
    full_knot = expand_knot_vector(knots, multiplicities)
    span = find_span(int(degree), full_knot, ctrl.shape[0], float(u))
    basis = basis_functions(span, float(u), int(degree), full_knot)
    first = span - int(degree)
    window = ctrl[first:span + 1]
    if weights is None:
        return np.sum(window * basis[:, None], axis=0)
    weights_arr = np.asarray(weights, dtype=float)
    if len(weights_arr) != ctrl.shape[0]:
        raise ValueError("curve weights 长度与控制点数量不一致。")
    weight_window = weights_arr[first:span + 1]
    weighted_basis = basis * weight_window
    denom = np.sum(weighted_basis)
    if abs(denom) < 1.0e-15:
        raise ValueError("有理曲线求值出现零权重分母。")
    return np.sum(window * weighted_basis[:, None], axis=0) / denom


def surface_point(
    degree_u: int,
    degree_v: int,
    control_points: Sequence[Sequence[Sequence[float]]],
    knots_u: Sequence[float],
    mults_u: Sequence[int],
    knots_v: Sequence[float],
    mults_v: Sequence[int],
    u: float,
    v: float,
    weights: Optional[Sequence[Sequence[float]]] = None,
) -> np.ndarray:
    ctrl = np.asarray(control_points, dtype=float)
    if ctrl.ndim != 3:
        raise ValueError("surface control_points 必须是三维数组。")
    ku = expand_knot_vector(knots_u, mults_u)
    kv = expand_knot_vector(knots_v, mults_v)
    span_u = find_span(int(degree_u), ku, ctrl.shape[0], float(u))
    span_v = find_span(int(degree_v), kv, ctrl.shape[1], float(v))
    basis_u = basis_functions(span_u, float(u), int(degree_u), ku)
    basis_v = basis_functions(span_v, float(v), int(degree_v), kv)
    first_u = span_u - int(degree_u)
    first_v = span_v - int(degree_v)
    patch = ctrl[first_u:span_u + 1, first_v:span_v + 1, :]
    if weights is None:
        result = np.zeros(ctrl.shape[2], dtype=float)
        for i in range(basis_u.shape[0]):
            for j in range(basis_v.shape[0]):
                result += patch[i, j] * basis_u[i] * basis_v[j]
        return result
    w = np.asarray(weights, dtype=float)
    if w.shape != ctrl.shape[:2]:
        raise ValueError("surface weights 尺寸与控制网格不一致。")
    patch_weights = w[first_u:span_u + 1, first_v:span_v + 1]
    numerator = np.zeros(ctrl.shape[2], dtype=float)
    denominator = 0.0
    for i in range(basis_u.shape[0]):
        for j in range(basis_v.shape[0]):
            factor = basis_u[i] * basis_v[j] * patch_weights[i, j]
            numerator += patch[i, j] * factor
            denominator += factor
    if abs(denominator) < 1.0e-15:
        raise ValueError("有理曲面求值出现零权重分母。")
    return numerator / denominator
