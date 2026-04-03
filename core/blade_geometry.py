# -*- coding: utf-8 -*-
"""叶片几何模块。

本模块现在同时保留两条路径：
1. `Blade3D`：兼容现有 UI / OCC 生成链路的截面堆叠对象。
2. `BladeSurfaceBuilder`：新的 NURBS-first 结构化叶身构造器，输出
   PS / SS / LE / TE 四块基础面片和显式拓扑壳体模型。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

from .blade_section import BladeSection
from .model import BladeDefinition, BladeSectionDef, TransitionDef, make_span_def
from .nurbs import NurbsCurve3D, NurbsSurface, make_curve3d_from_points, make_surface_from_grid
from .topology import AssemblyModel, LoopEdgeRef, ShellModel, TopoEdge, TopoFace, TopoVertex, TrimLoop


Point2D = Tuple[float, float]
Point3D = Tuple[float, float, float]


def _points2d_to_3d(points_2d: Sequence[Sequence[float]], z_value: float) -> Tuple[Point3D, ...]:
    return tuple((float(row[0]), float(row[1]), float(z_value)) for row in points_2d)


def _rotate_points_2d(points: Sequence[Sequence[float]], angle_deg: float) -> np.ndarray:
    pts = np.asarray(points, dtype=float)
    if pts.size == 0:
        return np.empty((0, 2), dtype=float)
    angle_rad = np.radians(float(angle_deg))
    rot = np.array(
        [
            [np.cos(angle_rad), -np.sin(angle_rad)],
            [np.sin(angle_rad), np.cos(angle_rad)],
        ],
        dtype=float,
    )
    return np.dot(pts, rot.T)


def _mirror_points_2d(points: Sequence[Sequence[float]]) -> np.ndarray:
    pts = np.asarray(points, dtype=float).copy()
    if pts.size == 0:
        return np.empty((0, 2), dtype=float)
    pts[:, 1] *= -1.0
    return pts


@dataclass(frozen=True)
class StructuredSectionRecord:
    section_id: str
    station_index: int
    z: float
    stagger_deg: float
    full_profile_3d: Tuple[Point3D, ...]
    ss_points_3d: Tuple[Point3D, ...]
    ps_points_3d: Tuple[Point3D, ...]
    le_arc_points_3d: Tuple[Point3D, ...]
    te_arc_points_3d: Tuple[Point3D, ...]
    key_points: Dict[str, Point3D] = field(default_factory=dict)
    metadata: Dict[str, object] = field(default_factory=dict)


@dataclass(frozen=True)
class BladePatchModel:
    role: str
    face_id: str
    boundary_edge_ids: Tuple[str, ...]
    surface: NurbsSurface
    metadata: Dict[str, object] = field(default_factory=dict)


@dataclass
class StructuredBladeModel:
    name: str
    blade_definition: BladeDefinition
    shell_model: ShellModel
    section_records: Tuple[StructuredSectionRecord, ...]
    patches: Dict[str, BladePatchModel] = field(default_factory=dict)
    feature_curves: Dict[str, NurbsCurve3D] = field(default_factory=dict)
    metadata: Dict[str, object] = field(default_factory=dict)

    def as_assembly_model(self) -> AssemblyModel:
        return AssemblyModel(assembly_id=self.name, blade_shell=self.shell_model, metadata=dict(self.metadata))

    def to_semantic_snapshot(self) -> Dict[str, object]:
        """导出稳定的 structured 语义摘要，供缓存 / UI 恢复使用。"""
        section_ids = [str(record.section_id) for record in self.section_records]
        station_z = [float(record.z) for record in self.section_records]
        patch_roles = sorted(str(role) for role in (self.patches or {}).keys())
        feature_ids = sorted(str(key) for key in (self.feature_curves or {}).keys())
        return {
            "name": str(self.name),
            "section_count": len(self.section_records),
            "section_ids": section_ids,
            "station_z": station_z,
            "face_count": len(getattr(self.shell_model, "faces", {})),
            "edge_count": len(getattr(self.shell_model, "edges", {})),
            "patch_roles": patch_roles,
            "feature_curve_ids": feature_ids,
            "metadata": dict(self.metadata or {}),
        }


class Blade3D:
    """兼容现有流程的截面堆叠对象。"""

    def __init__(
        self,
        section_data,
        spacing=1.0,
        stagger_a=(0, 0.0),
        stagger_b=(0, 0.0),
        handedness="right",
        axis_dist_a=0.0,
    ):
        self.section_data = section_data
        self.spacing = float(spacing)
        self.stagger_a = stagger_a
        self.stagger_b = stagger_b
        self.handedness = str(handedness).lower()
        self.axis_dist_a = float(axis_dist_a)
        self.sections = []

    def _interpolate_stagger(self):
        count = len(self.section_data)
        if count == 0:
            return []
        idx_a, ang_a = self.stagger_a
        idx_b, ang_b = self.stagger_b
        if idx_a < 0 or idx_b < 0 or idx_a >= count or idx_b >= count:
            raise ValueError("Stagger reference indices are out of range.")
        if idx_a == idx_b:
            return np.full(count, ang_a, dtype=float)
        if idx_a > idx_b:
            idx_a, idx_b = idx_b, idx_a
            ang_a, ang_b = ang_b, ang_a
        return np.interp(np.arange(count, dtype=float), [idx_a, idx_b], [ang_a, ang_b])

    @staticmethod
    def _rotate_section(section, angle_deg):
        if section.x_coords is None or section.y_coords is None:
            return
        angle_rad = np.radians(angle_deg)
        rot = np.array(
            [
                [np.cos(angle_rad), -np.sin(angle_rad)],
                [np.sin(angle_rad), np.cos(angle_rad)],
            ]
        )
        coords = np.dot(rot, np.vstack([section.x_coords, section.y_coords]))
        section.x_coords = coords[0, :]
        section.y_coords = coords[1, :]
        if section.suction_side is not None:
            ss = np.dot(rot, np.vstack(section.suction_side))
            section.suction_side = (ss[0, :], ss[1, :])
        if section.pressure_side is not None:
            ps = np.dot(rot, np.vstack(section.pressure_side))
            section.pressure_side = (ps[0, :], ps[1, :])
        if getattr(section, "leading_edge_arc", None) is not None:
            section.leading_edge_arc = np.dot(section.leading_edge_arc, rot.T)
        if getattr(section, "trailing_edge_arc", None) is not None:
            section.trailing_edge_arc = np.dot(section.trailing_edge_arc, rot.T)
        if getattr(section, "segment_points", None):
            section.segment_points = {
                key: np.dot(np.asarray(value, dtype=float), rot.T)
                for key, value in section.segment_points.items()
            }
        if getattr(section, "transition_key_points", None):
            rotated_points = {}
            for key, value in section.transition_key_points.items():
                if len(value) != 2:
                    rotated_points[key] = value
                    continue
                xy = np.dot(np.asarray(value, dtype=float), rot.T)
                rotated_points[key] = (float(xy[0]), float(xy[1]))
            section.transition_key_points = rotated_points

    @staticmethod
    def _mirror_section(section):
        if section.x_coords is None or section.y_coords is None:
            return
        section.y_coords = -section.y_coords
        if section.suction_side is not None:
            section.suction_side = (section.suction_side[0], -section.suction_side[1])
        if section.pressure_side is not None:
            section.pressure_side = (section.pressure_side[0], -section.pressure_side[1])
        if getattr(section, "leading_edge_arc", None) is not None:
            section.leading_edge_arc[:, 1] *= -1.0
        if getattr(section, "trailing_edge_arc", None) is not None:
            section.trailing_edge_arc[:, 1] *= -1.0
        if getattr(section, "segment_points", None):
            mirrored = {}
            for key, value in section.segment_points.items():
                arr = np.asarray(value, dtype=float).copy()
                arr[:, 1] *= -1.0
                mirrored[key] = arr
            section.segment_points = mirrored
        if getattr(section, "transition_key_points", None):
            mirrored_points = {}
            for key, value in section.transition_key_points.items():
                if len(value) != 2:
                    mirrored_points[key] = value
                    continue
                mirrored_points[key] = (float(value[0]), float(-value[1]))
            section.transition_key_points = mirrored_points

    def stack_sections(self):
        if self.spacing <= 0:
            raise ValueError("Section spacing must be positive.")
        stagger_angles = self._interpolate_stagger()
        self.sections = []
        for idx, (data, stagger_deg) in enumerate(zip(self.section_data, stagger_angles)):
            section = BladeSection(
                data.section_id,
                data.geometry,
                data.points,
                suction_points=data.suction_points,
                pressure_points=data.pressure_points,
            )
            if section.generate_profile() is None:
                raise ValueError("Section '%s' profile generation failed." % data.section_id)
            self._rotate_section(section, stagger_deg)
            if self.handedness == "left":
                self._mirror_section(section)
            idx_a, _ = self.stagger_a
            z = (idx - idx_a) * self.spacing + self.axis_dist_a
            self.sections.append((z, section))

    def build_structured_model(
        self,
        section_sample_count: int = 64,
        arc_sample_count: int = 18,
        surface_degree_span: int = 3,
        surface_degree_profile: int = 3,
        exact_grid: bool = False,
        transition_def: Optional[TransitionDef] = None,
        logger=None,
    ) -> StructuredBladeModel:
        builder = BladeSurfaceBuilder.from_blade3d(
            self,
            section_sample_count=section_sample_count,
            arc_sample_count=arc_sample_count,
            surface_degree_span=surface_degree_span,
            surface_degree_profile=surface_degree_profile,
            exact_grid=exact_grid,
            transition_def=transition_def,
            logger=logger,
        )
        return builder.build()

    def plot_3d(self):
        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection="3d")
        for z, section in self.sections:
            z_vals = np.full_like(section.x_coords, z)
            ax.plot(section.x_coords, section.y_coords, z_vals, "b-", alpha=0.6)
        for idx in range(len(self.sections) - 1):
            z1, s1 = self.sections[idx]
            z2, s2 = self.sections[idx + 1]
            x_vals = np.array([s1.x_coords, s2.x_coords])
            y_vals = np.array([s1.y_coords, s2.y_coords])
            z_vals = np.array([np.full_like(s1.x_coords, z1), np.full_like(s2.x_coords, z2)])
            ax.plot_surface(x_vals, y_vals, z_vals, color="cyan", alpha=0.3, edgecolor="none")
        ax.set_xlabel("X (Axial, mm)")
        ax.set_ylabel("Y (Tangential, mm)")
        ax.set_zlabel("Z (Span, mm)")
        ax.set_title("3D Turbine Blade (Excel Reconstruction)")
        limits = np.array([ax.get_xlim(), ax.get_ylim(), ax.get_zlim()])
        max_range = np.max(limits[:, 1] - limits[:, 0]) / 2.0
        mid_x = (ax.get_xlim()[0] + ax.get_xlim()[1]) / 2.0
        mid_y = (ax.get_ylim()[0] + ax.get_ylim()[1]) / 2.0
        mid_z = (ax.get_zlim()[0] + ax.get_zlim()[1]) / 2.0
        ax.set_xlim(mid_x - max_range, mid_x + max_range)
        ax.set_ylim(mid_y - max_range, mid_y + max_range)
        ax.set_zlim(mid_z - max_range, mid_z + max_range)
        plt.show()


class BladeSurfaceBuilder:
    """新的结构化叶身构造器。

    第一版目标：
    - 不影响现有 `Blade3D` / OCC 生成链路
    - 从 legacy section_data 输出显式 `ShellModel`
    - 先构造叶身的 4 张基础面片：SS / PS / LE / TE
    """

    def __init__(
        self,
        blade_definition: BladeDefinition,
        section_data,
        spacing: float,
        stagger_a=(0, 0.0),
        stagger_b=(0, 0.0),
        handedness: str = "right",
        axis_dist_a: float = 0.0,
        section_sample_count: int = 64,
        arc_sample_count: int = 18,
        surface_degree_span: int = 3,
        surface_degree_profile: int = 3,
        exact_grid: bool = False,
        logger=None,
    ):
        self.blade_definition = blade_definition
        self.section_data = list(section_data)
        self.spacing = float(spacing)
        self.stagger_a = stagger_a
        self.stagger_b = stagger_b
        self.handedness = str(handedness).lower()
        self.axis_dist_a = float(axis_dist_a)
        self.section_sample_count = max(int(section_sample_count), 8)
        self.arc_sample_count = max(int(arc_sample_count), 6)
        self.surface_degree_span = max(int(surface_degree_span), 1)
        self.surface_degree_profile = max(int(surface_degree_profile), 1)
        self.exact_grid = bool(exact_grid)
        self.logger = logger

    @classmethod
    def from_blade3d(
        cls,
        blade: Blade3D,
        section_sample_count: int = 64,
        arc_sample_count: int = 18,
        surface_degree_span: int = 3,
        surface_degree_profile: int = 3,
        exact_grid: bool = False,
        transition_def: Optional[TransitionDef] = None,
        logger=None,
    ) -> "BladeSurfaceBuilder":
        return cls.from_legacy_input(
            section_data=blade.section_data,
            spacing=blade.spacing,
            stagger_a=blade.stagger_a,
            stagger_b=blade.stagger_b,
            handedness=blade.handedness,
            axis_dist_a=blade.axis_dist_a,
            section_sample_count=section_sample_count,
            arc_sample_count=arc_sample_count,
            surface_degree_span=surface_degree_span,
            surface_degree_profile=surface_degree_profile,
            exact_grid=exact_grid,
            transition_def=transition_def,
            logger=logger,
        )

    @classmethod
    def from_legacy_input(
        cls,
        section_data,
        spacing=1.0,
        stagger_a=(0, 0.0),
        stagger_b=(0, 0.0),
        handedness="right",
        axis_dist_a=0.0,
        section_sample_count: int = 64,
        arc_sample_count: int = 18,
        surface_degree_span: int = 3,
        surface_degree_profile: int = 3,
        exact_grid: bool = False,
        transition_def: Optional[TransitionDef] = None,
        logger=None,
        name: str = "blade_surface_model",
    ) -> "BladeSurfaceBuilder":
        section_data = list(section_data)
        stagger_angles = cls._interpolate_stagger_values(len(section_data), stagger_a, stagger_b)
        idx_a, _ = stagger_a
        stations = tuple((idx - idx_a) * float(spacing) + float(axis_dist_a) for idx in range(len(section_data)))
        if transition_def is None:
            transition_def = TransitionDef(base_offset=max(float(spacing) * 0.25, 1.0))
        section_defs = []
        for data in section_data:
            section_defs.append(
                BladeSectionDef.from_raw(
                    section_id=data.section_id,
                    geometry=data.geometry,
                    profile_points=data.points,
                    suction_points=data.suction_points,
                    pressure_points=data.pressure_points,
                    metadata={"source": "legacy_section_data"},
                )
            )
        blade_definition = BladeDefinition.from_iterables(
            name=name,
            sections=section_defs,
            span=make_span_def(
                stations=stations,
                stagger_angles_deg=stagger_angles,
                handedness=handedness,
                metadata={"source": "legacy_spacing"},
            ),
            transition=transition_def,
            metadata={"source": "BladeSurfaceBuilder.from_legacy_input"},
        )
        return cls(
            blade_definition=blade_definition,
            section_data=section_data,
            spacing=spacing,
            stagger_a=stagger_a,
            stagger_b=stagger_b,
            handedness=handedness,
            axis_dist_a=axis_dist_a,
            section_sample_count=section_sample_count,
            arc_sample_count=arc_sample_count,
            surface_degree_span=surface_degree_span,
            surface_degree_profile=surface_degree_profile,
            exact_grid=exact_grid,
            logger=logger,
        )

    @staticmethod
    def _interpolate_stagger_values(section_count: int, stagger_a, stagger_b) -> Tuple[float, ...]:
        if section_count <= 0:
            return tuple()
        idx_a, ang_a = stagger_a
        idx_b, ang_b = stagger_b
        if idx_a < 0 or idx_b < 0 or idx_a >= section_count or idx_b >= section_count:
            raise ValueError("Stagger reference indices are out of range.")
        if idx_a == idx_b:
            return tuple(np.full(section_count, float(ang_a), dtype=float))
        if idx_a > idx_b:
            idx_a, idx_b = idx_b, idx_a
            ang_a, ang_b = ang_b, ang_a
        return tuple(np.interp(np.arange(section_count, dtype=float), [idx_a, idx_b], [ang_a, ang_b]))

    def _log(self, message: str) -> None:
        if self.logger is None:
            return
        try:
            self.logger(message)
        except Exception:
            pass

    def _build_section_records(self) -> Tuple[StructuredSectionRecord, ...]:
        self.blade_definition.validate()
        stagger_angles = self._interpolate_stagger_values(len(self.section_data), self.stagger_a, self.stagger_b)
        records = []
        for idx, data in enumerate(self.section_data):
            section = BladeSection(
                data.section_id,
                data.geometry,
                data.points,
                suction_points=data.suction_points,
                pressure_points=data.pressure_points,
            )
            result = section.generate_profile(
                n_samples=self.section_sample_count,
                arc_samples=self.arc_sample_count,
            )
            if result is None:
                raise ValueError("Section '%s' profile generation failed." % data.section_id)
            stagger_deg = float(stagger_angles[idx])
            Blade3D._rotate_section(section, stagger_deg)
            if self.handedness == "left":
                Blade3D._mirror_section(section)
            z_value = float(self.blade_definition.span.stations[idx])
            full_profile = _points2d_to_3d(np.column_stack([section.x_coords, section.y_coords]), z_value)
            ss_points = _points2d_to_3d(section.segment_points["SS"], z_value)
            ps_points = _points2d_to_3d(section.segment_points["PS"], z_value)
            le_arc = _points2d_to_3d(section.segment_points["LE"], z_value)
            te_arc = _points2d_to_3d(section.segment_points["TE"], z_value)
            key_points = {
                key: (float(value[0]), float(value[1]), z_value)
                for key, value in section.transition_key_points.items()
                if isinstance(value, tuple) and len(value) == 2
            }
            records.append(
                StructuredSectionRecord(
                    section_id=data.section_id,
                    station_index=idx,
                    z=z_value,
                    stagger_deg=stagger_deg,
                    full_profile_3d=full_profile,
                    ss_points_3d=ss_points,
                    ps_points_3d=ps_points,
                    le_arc_points_3d=le_arc,
                    te_arc_points_3d=te_arc,
                    key_points=key_points,
                    metadata={"geometry": data.geometry},
                )
            )
        return tuple(records)

    @staticmethod
    def _make_surface(role: str, grids, degree_u: int, degree_v: int, exact_grid: bool) -> NurbsSurface:
        return make_surface_from_grid(
            grid_points=grids,
            degree_u=degree_u,
            degree_v=degree_v,
            exact_grid=exact_grid,
            metadata={"role": role},
        )

    @staticmethod
    def _curve_points_from_records(records: Sequence[StructuredSectionRecord], key: str) -> Tuple[Point3D, ...]:
        return tuple(record.key_points[key] for record in records)

    def _register_vertex(self, shell_model: ShellModel, vertex_id: str, point: Point3D) -> None:
        shell_model.add_vertex(TopoVertex(vertex_id=vertex_id, point=point, metadata={"generated_by": "BladeSurfaceBuilder"}))

    def _register_edge(
        self,
        shell_model: ShellModel,
        edge_id: str,
        points: Sequence[Point3D],
        start_vertex_id: str,
        end_vertex_id: str,
        semantic_role: str,
        exact_polyline: bool = False,
    ) -> NurbsCurve3D:
        curve = make_curve3d_from_points(
            points,
            degree=min(self.surface_degree_profile, len(points) - 1),
            exact_polyline=exact_polyline,
            metadata={"role": semantic_role, "edge_id": edge_id},
        )
        shell_model.add_edge(
            TopoEdge(
                edge_id=edge_id,
                curve3d=curve,
                start_vertex_id=start_vertex_id,
                end_vertex_id=end_vertex_id,
                semantic_role=semantic_role,
                metadata={"generated_by": "BladeSurfaceBuilder"},
            )
        )
        return curve

    def _build_structured_shell(
        self,
        records: Sequence[StructuredSectionRecord],
    ) -> Tuple[ShellModel, Dict[str, BladePatchModel], Dict[str, NurbsCurve3D]]:
        shell_model = ShellModel(
            shell_id="%s.blade_shell" % self.blade_definition.name,
            metadata={"generated_by": "BladeSurfaceBuilder"},
        )
        root = records[0]
        tip = records[-1]
        vertices = {
            "v.root.ss_le": root.key_points["ss_le"],
            "v.root.ss_te": root.key_points["ss_te"],
            "v.root.ps_te": root.key_points["ps_te"],
            "v.root.ps_le": root.key_points["ps_le"],
            "v.tip.ss_le": tip.key_points["ss_le"],
            "v.tip.ss_te": tip.key_points["ss_te"],
            "v.tip.ps_te": tip.key_points["ps_te"],
            "v.tip.ps_le": tip.key_points["ps_le"],
        }
        for vertex_id, point in vertices.items():
            self._register_vertex(shell_model, vertex_id, point)

        feature_curves = {}
        feature_curves["edge.root.ss"] = self._register_edge(
            shell_model, "edge.root.ss", root.ss_points_3d, "v.root.ss_le", "v.root.ss_te", "blade.ss.root", exact_polyline=True
        )
        feature_curves["edge.tip.ss"] = self._register_edge(
            shell_model, "edge.tip.ss", tip.ss_points_3d, "v.tip.ss_le", "v.tip.ss_te", "blade.ss.tip", exact_polyline=True
        )
        feature_curves["edge.root.ps"] = self._register_edge(
            shell_model, "edge.root.ps", root.ps_points_3d, "v.root.ps_te", "v.root.ps_le", "blade.ps.root", exact_polyline=True
        )
        feature_curves["edge.tip.ps"] = self._register_edge(
            shell_model, "edge.tip.ps", tip.ps_points_3d, "v.tip.ps_te", "v.tip.ps_le", "blade.ps.tip", exact_polyline=True
        )
        feature_curves["edge.root.le"] = self._register_edge(
            shell_model, "edge.root.le", root.le_arc_points_3d, "v.root.ps_le", "v.root.ss_le", "blade.le.root", exact_polyline=True
        )
        feature_curves["edge.tip.le"] = self._register_edge(
            shell_model, "edge.tip.le", tip.le_arc_points_3d, "v.tip.ps_le", "v.tip.ss_le", "blade.le.tip", exact_polyline=True
        )
        feature_curves["edge.root.te"] = self._register_edge(
            shell_model, "edge.root.te", root.te_arc_points_3d, "v.root.ss_te", "v.root.ps_te", "blade.te.root", exact_polyline=True
        )
        feature_curves["edge.tip.te"] = self._register_edge(
            shell_model, "edge.tip.te", tip.te_arc_points_3d, "v.tip.ss_te", "v.tip.ps_te", "blade.te.tip", exact_polyline=True
        )
        feature_curves["edge.span.ss_le"] = self._register_edge(
            shell_model,
            "edge.span.ss_le",
            self._curve_points_from_records(records, "ss_le"),
            "v.root.ss_le",
            "v.tip.ss_le",
            "blade.seam.ss_le",
        )
        feature_curves["edge.span.ss_te"] = self._register_edge(
            shell_model,
            "edge.span.ss_te",
            self._curve_points_from_records(records, "ss_te"),
            "v.root.ss_te",
            "v.tip.ss_te",
            "blade.seam.ss_te",
        )
        feature_curves["edge.span.ps_te"] = self._register_edge(
            shell_model,
            "edge.span.ps_te",
            self._curve_points_from_records(records, "ps_te"),
            "v.root.ps_te",
            "v.tip.ps_te",
            "blade.seam.ps_te",
        )
        feature_curves["edge.span.ps_le"] = self._register_edge(
            shell_model,
            "edge.span.ps_le",
            self._curve_points_from_records(records, "ps_le"),
            "v.root.ps_le",
            "v.tip.ps_le",
            "blade.seam.ps_le",
        )

        shell_model.add_loop(
            TrimLoop(
                loop_id="loop.face.ss",
                edges=[
                    LoopEdgeRef("edge.root.ss", False),
                    LoopEdgeRef("edge.span.ss_te", False),
                    LoopEdgeRef("edge.tip.ss", True),
                    LoopEdgeRef("edge.span.ss_le", True),
                ],
            )
        )
        shell_model.add_loop(
            TrimLoop(
                loop_id="loop.face.ps",
                edges=[
                    LoopEdgeRef("edge.root.ps", False),
                    LoopEdgeRef("edge.span.ps_le", False),
                    LoopEdgeRef("edge.tip.ps", True),
                    LoopEdgeRef("edge.span.ps_te", True),
                ],
            )
        )
        shell_model.add_loop(
            TrimLoop(
                loop_id="loop.face.le",
                edges=[
                    LoopEdgeRef("edge.root.le", False),
                    LoopEdgeRef("edge.span.ss_le", False),
                    LoopEdgeRef("edge.tip.le", True),
                    LoopEdgeRef("edge.span.ps_le", True),
                ],
            )
        )
        shell_model.add_loop(
            TrimLoop(
                loop_id="loop.face.te",
                edges=[
                    LoopEdgeRef("edge.root.te", False),
                    LoopEdgeRef("edge.span.ps_te", False),
                    LoopEdgeRef("edge.tip.te", True),
                    LoopEdgeRef("edge.span.ss_te", True),
                ],
            )
        )

        ss_surface = self._make_surface(
            "blade.ss",
            [record.ss_points_3d for record in records],
            degree_u=self.surface_degree_span,
            degree_v=self.surface_degree_profile,
            exact_grid=self.exact_grid,
        )
        ps_surface = self._make_surface(
            "blade.ps",
            [record.ps_points_3d for record in records],
            degree_u=self.surface_degree_span,
            degree_v=self.surface_degree_profile,
            exact_grid=self.exact_grid,
        )
        le_surface = self._make_surface(
            "blade.le",
            [record.le_arc_points_3d for record in records],
            degree_u=min(2, self.surface_degree_span),
            degree_v=min(2, self.surface_degree_profile),
            exact_grid=self.exact_grid,
        )
        te_surface = self._make_surface(
            "blade.te",
            [record.te_arc_points_3d for record in records],
            degree_u=min(2, self.surface_degree_span),
            degree_v=min(2, self.surface_degree_profile),
            exact_grid=self.exact_grid,
        )

        patches = {
            "SS": BladePatchModel(
                role="SS",
                face_id="face.blade.ss",
                boundary_edge_ids=("edge.root.ss", "edge.span.ss_te", "edge.tip.ss", "edge.span.ss_le"),
                surface=ss_surface,
            ),
            "PS": BladePatchModel(
                role="PS",
                face_id="face.blade.ps",
                boundary_edge_ids=("edge.root.ps", "edge.span.ps_le", "edge.tip.ps", "edge.span.ps_te"),
                surface=ps_surface,
            ),
            "LE": BladePatchModel(
                role="LE",
                face_id="face.blade.le",
                boundary_edge_ids=("edge.root.le", "edge.span.ss_le", "edge.tip.le", "edge.span.ps_le"),
                surface=le_surface,
            ),
            "TE": BladePatchModel(
                role="TE",
                face_id="face.blade.te",
                boundary_edge_ids=("edge.root.te", "edge.span.ps_te", "edge.tip.te", "edge.span.ss_te"),
                surface=te_surface,
            ),
        }

        shell_model.add_face(TopoFace(face_id="face.blade.ss", support_surface=ss_surface, outer_loop_id="loop.face.ss", semantic_role="blade.ss"))
        shell_model.add_face(TopoFace(face_id="face.blade.ps", support_surface=ps_surface, outer_loop_id="loop.face.ps", semantic_role="blade.ps"))
        shell_model.add_face(TopoFace(face_id="face.blade.le", support_surface=le_surface, outer_loop_id="loop.face.le", semantic_role="blade.le"))
        shell_model.add_face(TopoFace(face_id="face.blade.te", support_surface=te_surface, outer_loop_id="loop.face.te", semantic_role="blade.te"))

        return shell_model, patches, feature_curves

    def build(self) -> StructuredBladeModel:
        self._log("BladeSurfaceBuilder: building structured blade shell...")
        records = self._build_section_records()
        if len(records) < 2:
            raise ValueError("BladeSurfaceBuilder 至少需要 2 个截面。")
        shell_model, patches, feature_curves = self._build_structured_shell(records)
        self._log(
            "BladeSurfaceBuilder: created %d records, %d faces, %d edges."
            % (len(records), len(shell_model.faces), len(shell_model.edges))
        )
        return StructuredBladeModel(
            name=self.blade_definition.name,
            blade_definition=self.blade_definition,
            shell_model=shell_model,
            section_records=tuple(records),
            patches=patches,
            feature_curves=feature_curves,
            metadata={
                "source": "BladeSurfaceBuilder",
                "exact_grid": self.exact_grid,
                "section_sample_count": self.section_sample_count,
                "arc_sample_count": self.arc_sample_count,
            },
        )
