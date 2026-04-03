# -*- coding: utf-8 -*-
"""参数层数据对象。

这层只保存设计意图和工程语义，不保存 OCC shape。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional, Sequence, Tuple


Point2D = Tuple[float, float]
Point3D = Tuple[float, float, float]


def _as_float_tuple_2d(points: Optional[Sequence[Sequence[float]]]) -> Tuple[Point2D, ...]:
    if points is None:
        return tuple()
    if len(points) == 0:
        return tuple()
    return tuple((float(row[0]), float(row[1])) for row in points)


def _as_float_tuple_3d(points: Optional[Sequence[Sequence[float]]]) -> Tuple[Point3D, ...]:
    if points is None:
        return tuple()
    if len(points) == 0:
        return tuple()
    return tuple((float(row[0]), float(row[1]), float(row[2])) for row in points)


@dataclass(frozen=True)
class BladeSectionDef:
    """单个叶型截面定义。"""

    section_id: str
    profile_points: Tuple[Point2D, ...]
    geometry: object = None
    suction_points: Tuple[Point2D, ...] = field(default_factory=tuple)
    pressure_points: Tuple[Point2D, ...] = field(default_factory=tuple)
    chord_axis: Optional[Tuple[Point2D, Point2D]] = None
    metadata: Dict[str, object] = field(default_factory=dict)

    @classmethod
    def from_raw(
        cls,
        section_id: str,
        geometry: object = None,
        profile_points: Optional[Sequence[Sequence[float]]] = None,
        suction_points: Optional[Sequence[Sequence[float]]] = None,
        pressure_points: Optional[Sequence[Sequence[float]]] = None,
        chord_axis: Optional[Sequence[Sequence[float]]] = None,
        metadata: Optional[Dict[str, object]] = None,
    ) -> "BladeSectionDef":
        axis = None
        if chord_axis is not None and len(chord_axis) == 2:
            axis = (
                (float(chord_axis[0][0]), float(chord_axis[0][1])),
                (float(chord_axis[1][0]), float(chord_axis[1][1])),
            )
        return cls(
            section_id=str(section_id),
            geometry=geometry,
            profile_points=_as_float_tuple_2d(profile_points),
            suction_points=_as_float_tuple_2d(suction_points),
            pressure_points=_as_float_tuple_2d(pressure_points),
            chord_axis=axis,
            metadata=dict(metadata or {}),
        )

    def validate(self) -> None:
        if len(self.profile_points) < 4 and not (self.suction_points and self.pressure_points):
            raise ValueError("BladeSectionDef 至少需要完整轮廓点，或同时提供吸力面/压力面点集。")


@dataclass(frozen=True)
class BladeSpanDef:
    """展向定义与安装角/扭转分布。"""

    stations: Tuple[float, ...]
    stagger_angles_deg: Tuple[float, ...]
    handedness: str = "right"
    sweep_offsets: Tuple[Point2D, ...] = field(default_factory=tuple)
    lean_offsets: Tuple[Point2D, ...] = field(default_factory=tuple)
    metadata: Dict[str, object] = field(default_factory=dict)

    def validate(self) -> None:
        if not self.stations:
            raise ValueError("BladeSpanDef.stations 不能为空。")
        if len(self.stations) != len(self.stagger_angles_deg):
            raise ValueError("展向站位数与安装角数量不一致。")
        if self.sweep_offsets and len(self.sweep_offsets) != len(self.stations):
            raise ValueError("sweep_offsets 数量必须与展向站位一致。")
        if self.lean_offsets and len(self.lean_offsets) != len(self.stations):
            raise ValueError("lean_offsets 数量必须与展向站位一致。")


@dataclass(frozen=True)
class RootDef:
    """叶根定义。"""

    name: str
    parameters: Dict[str, float]
    interface_roles: Tuple[str, ...] = ("root",)
    reference_points: Tuple[Point3D, ...] = field(default_factory=tuple)
    metadata: Dict[str, object] = field(default_factory=dict)

    @classmethod
    def from_raw(
        cls,
        name: str,
        parameters: Optional[Dict[str, float]] = None,
        interface_roles: Optional[Sequence[str]] = None,
        reference_points: Optional[Sequence[Sequence[float]]] = None,
        metadata: Optional[Dict[str, object]] = None,
    ) -> "RootDef":
        return cls(
            name=str(name),
            parameters={str(k): float(v) for k, v in (parameters or {}).items()},
            interface_roles=tuple(interface_roles or ("root",)),
            reference_points=_as_float_tuple_3d(reference_points),
            metadata=dict(metadata or {}),
        )


@dataclass(frozen=True)
class ShroudDef:
    """围带定义。"""

    name: str
    parameters: Dict[str, float]
    interface_roles: Tuple[str, ...] = ("shroud",)
    reference_points: Tuple[Point3D, ...] = field(default_factory=tuple)
    metadata: Dict[str, object] = field(default_factory=dict)

    @classmethod
    def from_raw(
        cls,
        name: str,
        parameters: Optional[Dict[str, float]] = None,
        interface_roles: Optional[Sequence[str]] = None,
        reference_points: Optional[Sequence[Sequence[float]]] = None,
        metadata: Optional[Dict[str, object]] = None,
    ) -> "ShroudDef":
        return cls(
            name=str(name),
            parameters={str(k): float(v) for k, v in (parameters or {}).items()},
            interface_roles=tuple(interface_roles or ("shroud",)),
            reference_points=_as_float_tuple_3d(reference_points),
            metadata=dict(metadata or {}),
        )


@dataclass(frozen=True)
class TransitionDef:
    """过渡区求解参数。

    `base_offset` 对应用户输入的传统圆角半径，但几何意义改为基础偏移距离。
    """

    base_offset: float
    tolerance: float = 1.0e-4
    blade_continuity: str = "G2"
    support_continuity: str = "G2"
    guide_continuity: str = "C0"
    segment_labels: Tuple[str, ...] = ("PS", "LE", "SS", "TE")
    local_frame_mode: str = "section_chord"
    curvature_adaptive_offset: bool = True
    metadata: Dict[str, object] = field(default_factory=dict)

    def validate(self) -> None:
        if self.base_offset <= 0:
            raise ValueError("TransitionDef.base_offset 必须为正值。")
        if self.tolerance <= 0:
            raise ValueError("TransitionDef.tolerance 必须为正值。")
        if len(self.segment_labels) != 4:
            raise ValueError("当前过渡算法要求固定四分段：PS/LE/SS/TE。")


def make_span_def(
    stations: Sequence[float],
    stagger_angles_deg: Sequence[float],
    handedness: str = "right",
    sweep_offsets: Optional[Sequence[Sequence[float]]] = None,
    lean_offsets: Optional[Sequence[Sequence[float]]] = None,
    metadata: Optional[Dict[str, object]] = None,
) -> BladeSpanDef:
    """便捷构造函数，避免上层反复转 tuple。"""

    return BladeSpanDef(
        stations=tuple(float(v) for v in stations),
        stagger_angles_deg=tuple(float(v) for v in stagger_angles_deg),
        handedness=str(handedness).lower(),
        sweep_offsets=_as_float_tuple_2d(sweep_offsets),
        lean_offsets=_as_float_tuple_2d(lean_offsets),
        metadata=dict(metadata or {}),
    )
