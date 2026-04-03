# -*- coding: utf-8 -*-
"""内部过渡建模器与规划器。

当前阶段分两层：
1. `TransitionPatchBuilder`：只负责把已经准备好的四分段边界编排成 patch plan。
2. `StructuredTransitionPlanner`：从 `StructuredAssemblyContext` 自动提取
   root/shroud 接口的 upper/lower/guide 种子边界，生成 `TransitionBuildPlan`。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Sequence, Tuple

import numpy as np

from core.algo.assembly_builder import StructuredAssemblyContext
from core.model.params import TransitionDef
from core.nurbs import NurbsCurve3D, NurbsSurface, make_curve3d_from_points, make_surface_from_grid, make_open_uniform_knots
from core.topology import LoopEdgeRef, ShellModel, TopoEdge, TopoFace, TopoVertex, TrimLoop


Point3D = Tuple[float, float, float]


@dataclass(frozen=True)
class TransitionPatchSpec:
    patch_id: str
    role: str
    upper_edge_id: str
    lower_edge_id: str
    guide_edge_ids: Sequence[str]
    continuity: Dict[str, str]


@dataclass
class TransitionBuildPlan:
    interface_name: str
    patch_specs: List[TransitionPatchSpec] = field(default_factory=list)
    metadata: Dict[str, object] = field(default_factory=dict)


@dataclass
class StructuredTransitionContext:
    assembly_id: str
    assembly_context: StructuredAssemblyContext
    seed_shell: ShellModel
    plans: Dict[str, TransitionBuildPlan] = field(default_factory=dict)
    patch_seed_shell: ShellModel | None = None
    assembled_shell: ShellModel | None = None
    metadata: Dict[str, object] = field(default_factory=dict)


class TransitionPatchBuilder:
    """过渡求解器的基础编排类。"""

    def __init__(self, transition_def: TransitionDef):
        self.transition_def = transition_def
        self.transition_def.validate()

    def build_plan(
        self,
        interface_name: str,
        upper_edge_ids: Sequence[str],
        lower_edge_ids: Sequence[str],
        guide_edge_ids: Sequence[str],
        metadata: Dict[str, object] | None = None,
    ) -> TransitionBuildPlan:
        if len(upper_edge_ids) != 4 or len(lower_edge_ids) != 4:
            raise ValueError("当前 TransitionPatchBuilder 约定上下边界都已经完成四分段。")
        if len(guide_edge_ids) != 8:
            raise ValueError("当前约定每个 patch 使用两条导线，4 个 patch 共 8 条导线。")
        patch_specs = []
        for idx, role in enumerate(self.transition_def.segment_labels):
            patch_specs.append(
                TransitionPatchSpec(
                    patch_id="%s.%s" % (interface_name, role.lower()),
                    role=role,
                    upper_edge_id=str(upper_edge_ids[idx]),
                    lower_edge_id=str(lower_edge_ids[idx]),
                    guide_edge_ids=(str(guide_edge_ids[idx * 2]), str(guide_edge_ids[idx * 2 + 1])),
                    continuity={
                        "upper": self.transition_def.blade_continuity,
                        "lower": self.transition_def.support_continuity,
                        "guide": self.transition_def.guide_continuity,
                    },
                )
            )
        return TransitionBuildPlan(
            interface_name=str(interface_name),
            patch_specs=patch_specs,
            metadata=dict(metadata or {}),
        )

    def validate_shell_inputs(self, blade_shell: ShellModel, support_shell: ShellModel) -> List[str]:
        issues = []
        issues.extend(blade_shell.validate_reference_integrity())
        issues.extend(support_shell.validate_reference_integrity())
        return issues


class StructuredTransitionPlanner:
    """把 structured assembly 自动转成 transition build plan。"""

    _ROLE_ORDER = ("PS", "LE", "SS", "TE")
    _UPPER_EDGE_BY_INTERFACE = {
        "root": {
            "PS": "edge.root.ps",
            "LE": "edge.root.le",
            "SS": "edge.root.ss",
            "TE": "edge.root.te",
        },
        "shroud": {
            "PS": "edge.tip.ps",
            "LE": "edge.tip.le",
            "SS": "edge.tip.ss",
            "TE": "edge.tip.te",
        },
    }
    _KEY_POINT_SEQUENCE = ("ps_te", "ps_le", "ss_le", "ss_te")
    _LOWER_SEGMENTS = {
        "PS": ("ps_te", "ps_le"),
        "LE": ("ps_le", "ss_le"),
        "SS": ("ss_le", "ss_te"),
        "TE": ("ss_te", "ps_te"),
    }

    def __init__(self, transition_def: TransitionDef):
        self.transition_def = transition_def
        self.transition_def.validate()
        self.patch_builder = TransitionPatchBuilder(transition_def)

    @staticmethod
    def _support_face_key(interface_name: str) -> str:
        if interface_name == "root":
            return "root.interface"
        if interface_name == "shroud":
            return "shroud.interface"
        raise ValueError("不支持的接口名: %s" % str(interface_name))

    @staticmethod
    def _section_record_for_interface(context: StructuredAssemblyContext, interface_name: str):
        if interface_name == "root":
            return context.blade_model.section_records[0]
        if interface_name == "shroud":
            return context.blade_model.section_records[-1]
        raise ValueError("不支持的接口名: %s" % str(interface_name))

    @staticmethod
    def _surface_plane_projection(surface, point: Point3D) -> Dict[str, object]:
        ctrl = np.asarray(surface.control_points, dtype=float)
        origin = ctrl[0, 0]
        vec_u = ctrl[-1, 0] - ctrl[0, 0]
        vec_v = ctrl[0, -1] - ctrl[0, 0]
        matrix = np.column_stack([vec_u, vec_v])
        rhs = np.asarray(point, dtype=float) - origin
        uv, _, _, _ = np.linalg.lstsq(matrix, rhs, rcond=None)
        u = float(np.clip(uv[0], 0.0, 1.0))
        v = float(np.clip(uv[1], 0.0, 1.0))
        projected = origin + u * vec_u + v * vec_v
        return {
            "u": u,
            "v": v,
            "point": (float(projected[0]), float(projected[1]), float(projected[2])),
            "distance": float(np.linalg.norm(projected - np.asarray(point, dtype=float))),
        }

    @staticmethod
    def _add_vertex(seed_shell: ShellModel, vertex_id: str, point: Point3D) -> None:
        seed_shell.add_vertex(TopoVertex(vertex_id=vertex_id, point=point, metadata={"generated_by": "StructuredTransitionPlanner"}))

    @staticmethod
    def _add_edge(
        seed_shell: ShellModel,
        edge_id: str,
        start_vertex_id: str,
        end_vertex_id: str,
        points: Sequence[Point3D],
        semantic_role: str,
    ) -> None:
        curve = make_curve3d_from_points(points, degree=1, exact_polyline=True, metadata={"role": semantic_role})
        seed_shell.add_edge(
            TopoEdge(
                edge_id=edge_id,
                curve3d=curve,
                start_vertex_id=start_vertex_id,
                end_vertex_id=end_vertex_id,
                semantic_role=semantic_role,
                metadata={"generated_by": "StructuredTransitionPlanner"},
            )
        )

    def _interface_seed_data(
        self,
        context: StructuredAssemblyContext,
        interface_name: str,
    ) -> Dict[str, object]:
        support_key = self._support_face_key(interface_name)
        if support_key not in context.root_model.support_faces:
            raise ValueError("接口 %s 缺少 support face %s。" % (interface_name, support_key))
        support_face = context.root_model.support_faces[support_key]
        section_record = self._section_record_for_interface(context, interface_name)
        upper_edge_map = self._UPPER_EDGE_BY_INTERFACE[interface_name]
        projected = {}
        for key in self._KEY_POINT_SEQUENCE:
            projected[key] = self._surface_plane_projection(support_face.surface, section_record.key_points[key])
        return {
            "support_face_key": support_key,
            "support_face_id": support_face.face_id,
            "support_surface": support_face.surface,
            "section_record": section_record,
            "upper_edge_map": upper_edge_map,
            "projected_points": projected,
        }

    def _build_interface_plan(
        self,
        context: StructuredAssemblyContext,
        seed_shell: ShellModel,
        interface_name: str,
    ) -> TransitionBuildPlan:
        seed = self._interface_seed_data(context, interface_name)
        projected = seed["projected_points"]
        section_record = seed["section_record"]
        support_face_id = seed["support_face_id"]

        for key in self._KEY_POINT_SEQUENCE:
            upper_vertex_id = "v.transition.%s.upper.%s" % (interface_name, key)
            lower_vertex_id = "v.transition.%s.lower.%s" % (interface_name, key)
            self._add_vertex(seed_shell, upper_vertex_id, section_record.key_points[key])
            self._add_vertex(seed_shell, lower_vertex_id, projected[key]["point"])

        lower_edge_ids = []
        guide_edge_ids = []
        guide_point_pairs = {
            "PS": ("ps_te", "ps_le"),
            "LE": ("ps_le", "ss_le"),
            "SS": ("ss_le", "ss_te"),
            "TE": ("ss_te", "ps_te"),
        }
        for role in self._ROLE_ORDER:
            start_key, end_key = self._LOWER_SEGMENTS[role]
            lower_edge_id = "edge.transition.%s.lower.%s" % (interface_name, role.lower())
            self._add_edge(
                seed_shell,
                lower_edge_id,
                "v.transition.%s.lower.%s" % (interface_name, start_key),
                "v.transition.%s.lower.%s" % (interface_name, end_key),
                [projected[start_key]["point"], projected[end_key]["point"]],
                "%s.lower.%s" % (interface_name, role.lower()),
            )
            lower_edge_ids.append(lower_edge_id)

            guide_start_key, guide_end_key = guide_point_pairs[role]
            guide_start_edge_id = "edge.transition.%s.guide.%s.start" % (interface_name, role.lower())
            guide_end_edge_id = "edge.transition.%s.guide.%s.end" % (interface_name, role.lower())
            self._add_edge(
                seed_shell,
                guide_start_edge_id,
                "v.transition.%s.upper.%s" % (interface_name, guide_start_key),
                "v.transition.%s.lower.%s" % (interface_name, guide_start_key),
                [section_record.key_points[guide_start_key], projected[guide_start_key]["point"]],
                "%s.guide.%s.start" % (interface_name, role.lower()),
            )
            self._add_edge(
                seed_shell,
                guide_end_edge_id,
                "v.transition.%s.upper.%s" % (interface_name, guide_end_key),
                "v.transition.%s.lower.%s" % (interface_name, guide_end_key),
                [section_record.key_points[guide_end_key], projected[guide_end_key]["point"]],
                "%s.guide.%s.end" % (interface_name, role.lower()),
            )
            guide_edge_ids.extend([guide_start_edge_id, guide_end_edge_id])

        upper_edge_ids = [seed["upper_edge_map"][role] for role in self._ROLE_ORDER]
        metadata = {
            "support_face_id": support_face_id,
            "support_face_key": seed["support_face_key"],
            "upper_edge_ids": tuple(upper_edge_ids),
            "lower_edge_ids": tuple(lower_edge_ids),
            "guide_edge_ids": tuple(guide_edge_ids),
            "projected_distances": {
                key: float(value["distance"])
                for key, value in projected.items()
            },
        }
        return self.patch_builder.build_plan(
            interface_name=interface_name,
            upper_edge_ids=upper_edge_ids,
            lower_edge_ids=lower_edge_ids,
            guide_edge_ids=guide_edge_ids,
            metadata=metadata,
        )

    def build_from_assembly_context(self, context: StructuredAssemblyContext) -> StructuredTransitionContext:
        seed_shell = ShellModel(
            shell_id="%s.transition_seed_shell" % context.assembly_id,
            metadata={"generated_by": "StructuredTransitionPlanner"},
        )
        plans = {}
        for interface_name in ("root", "shroud"):
            if interface_name not in context.interface_face_ids:
                continue
            plans[interface_name] = self._build_interface_plan(context, seed_shell, interface_name)
        context.assembly_model.transition_shell = seed_shell
        return StructuredTransitionContext(
            assembly_id=context.assembly_id,
            assembly_context=context,
            seed_shell=seed_shell,
            plans=plans,
            metadata={"interface_names": list(plans.keys())},
        )


class SeedTransitionSurfaceBuilder:
    """基于 transition plan 生成初始 ruled patch。

    这一步不是最终的 G2 filling，只是把 planning 结果推进成可见的 seed 面，
    便于后续接入真正的连续性约束求解器。
    """

    def __init__(self, samples_per_edge: int = 16, exact_grid: bool = True):
        self.samples_per_edge = max(int(samples_per_edge), 4)
        self.exact_grid = bool(exact_grid)

    @staticmethod
    def _lookup_edge_curve(transition_context: StructuredTransitionContext, edge_id: str):
        if edge_id in transition_context.seed_shell.edges:
            return transition_context.seed_shell.edges[edge_id].curve3d
        blade_edges = transition_context.assembly_context.blade_model.shell_model.edges
        if edge_id in blade_edges:
            return blade_edges[edge_id].curve3d
        root_edges = transition_context.assembly_context.root_model.shell_model.edges
        if edge_id in root_edges:
            return root_edges[edge_id].curve3d
        raise KeyError("未找到过渡边 %s。" % edge_id)

    def _build_patch_face(
        self,
        transition_context: StructuredTransitionContext,
        interface_name: str,
        patch_spec: TransitionPatchSpec,
        patch_shell: ShellModel,
    ) -> None:
        upper_curve = self._lookup_edge_curve(transition_context, patch_spec.upper_edge_id)
        lower_curve = self._lookup_edge_curve(transition_context, patch_spec.lower_edge_id)
        upper_points = upper_curve.sample(self.samples_per_edge)
        lower_points = lower_curve.sample(self.samples_per_edge)
        surface = make_surface_from_grid(
            [upper_points, lower_points],
            degree_u=1,
            degree_v=min(3, self.samples_per_edge - 1),
            exact_grid=self.exact_grid,
            metadata={
                "interface_name": interface_name,
                "patch_role": patch_spec.role,
                "seed_type": "ruled",
            },
        )
        face_id = "face.transition_seed.%s.%s" % (interface_name, patch_spec.role.lower())
        patch_shell.add_face(
            TopoFace(
                face_id=face_id,
                support_surface=surface,
                outer_loop_id=None,
                semantic_role="transition.seed.%s.%s" % (interface_name, patch_spec.role.lower()),
                metadata={
                    "upper_edge_id": patch_spec.upper_edge_id,
                    "lower_edge_id": patch_spec.lower_edge_id,
                    "guide_edge_ids": tuple(patch_spec.guide_edge_ids),
                },
            )
        )

    def build(self, transition_context: StructuredTransitionContext) -> ShellModel:
        patch_shell = ShellModel(
            shell_id="%s.transition_patch_seed_shell" % transition_context.assembly_id,
            metadata={"generated_by": "SeedTransitionSurfaceBuilder"},
        )
        for interface_name, plan in transition_context.plans.items():
            for patch_spec in plan.patch_specs:
                self._build_patch_face(transition_context, interface_name, patch_spec, patch_shell)
        transition_context.patch_seed_shell = patch_shell
        return patch_shell


class TangentTransitionSurfaceBuilder:
    """基于相邻支撑面切平面的 Hermite 过渡面生成器。

    当前目标是先把 ruled seed patch 升级到“具有上下两侧切向控制”的
    内部曲面对象，为后续显式 G1/G2 优化做准备。
    """

    _PATCH_TO_BLADE_FACE_ROLE = {
        "PS": "blade.ps",
        "LE": "blade.le",
        "SS": "blade.ss",
        "TE": "blade.te",
    }

    def __init__(self, tangent_scale: float = 0.35):
        self.tangent_scale = float(tangent_scale)

    @staticmethod
    def _normalize(vec) -> np.ndarray:
        arr = np.asarray(vec, dtype=float)
        norm = float(np.linalg.norm(arr))
        if norm < 1.0e-12:
            return np.zeros_like(arr)
        return arr / norm

    @staticmethod
    def _project_to_tangent_plane(direction, normal) -> np.ndarray:
        direction_arr = np.asarray(direction, dtype=float)
        normal_arr = TangentTransitionSurfaceBuilder._normalize(normal)
        if float(np.linalg.norm(normal_arr)) < 1.0e-12:
            return direction_arr
        return direction_arr - np.dot(direction_arr, normal_arr) * normal_arr

    def _upper_surface_for_patch(self, transition_context: StructuredTransitionContext, patch_spec: TransitionPatchSpec) -> NurbsSurface:
        face_role = self._PATCH_TO_BLADE_FACE_ROLE[patch_spec.role]
        for face in transition_context.assembly_context.blade_model.shell_model.faces.values():
            if face.semantic_role == face_role:
                return face.support_surface
        raise KeyError("未找到 patch role %s 对应的 blade support surface。" % patch_spec.role)

    @staticmethod
    def _support_surface_for_plan(
        transition_context: StructuredTransitionContext,
        plan: TransitionBuildPlan,
    ) -> NurbsSurface:
        support_face_key = plan.metadata["support_face_key"]
        return transition_context.assembly_context.root_model.support_faces[support_face_key].surface

    def _sample_upper_boundary(self, transition_context: StructuredTransitionContext, edge_id: str) -> List[Point3D]:
        edge = transition_context.assembly_context.blade_model.shell_model.edges[edge_id]
        return [tuple(float(v) for v in row) for row in edge.curve3d.control_points]

    @staticmethod
    def _sample_lower_boundary(lower_curve, sample_count: int) -> List[Point3D]:
        samples = lower_curve.sample(sample_count)
        return [tuple(float(v) for v in row) for row in samples]

    def _surface_normal(self, surface: NurbsSurface, point: Point3D) -> np.ndarray:
        projection = surface.project_point(point, samples_u=16, samples_v=16)
        deriv = surface.derivatives(projection["u"], projection["v"])
        return np.asarray(deriv["normal"], dtype=float)

    def _hermite_control_rows(
        self,
        upper_points: Sequence[Point3D],
        lower_points: Sequence[Point3D],
        upper_surface: NurbsSurface,
        lower_surface: NurbsSurface,
    ) -> List[List[Point3D]]:
        row0 = [tuple(float(v) for v in point) for point in upper_points]
        row3 = [tuple(float(v) for v in point) for point in lower_points]
        row1 = []
        row2 = []
        for upper_point, lower_point in zip(upper_points, lower_points):
            bridge_vec = np.asarray(lower_point, dtype=float) - np.asarray(upper_point, dtype=float)
            bridge_len = float(np.linalg.norm(bridge_vec))
            if bridge_len < 1.0e-9:
                row1.append(tuple(float(v) for v in upper_point))
                row2.append(tuple(float(v) for v in lower_point))
                continue

            upper_normal = self._surface_normal(upper_surface, upper_point)
            lower_normal = self._surface_normal(lower_surface, lower_point)

            upper_tangent = self._project_to_tangent_plane(bridge_vec, upper_normal)
            lower_tangent = self._project_to_tangent_plane(-bridge_vec, lower_normal)

            if float(np.linalg.norm(upper_tangent)) < 1.0e-9:
                upper_tangent = bridge_vec
            if float(np.linalg.norm(lower_tangent)) < 1.0e-9:
                lower_tangent = -bridge_vec

            upper_tangent = self._normalize(upper_tangent) * (bridge_len * self.tangent_scale)
            lower_tangent = self._normalize(lower_tangent) * (bridge_len * self.tangent_scale)

            ctrl1 = np.asarray(upper_point, dtype=float) + (upper_tangent / 3.0)
            ctrl2 = np.asarray(lower_point, dtype=float) + (lower_tangent / 3.0)
            row1.append((float(ctrl1[0]), float(ctrl1[1]), float(ctrl1[2])))
            row2.append((float(ctrl2[0]), float(ctrl2[1]), float(ctrl2[2])))
        return [row0, row1, row2, row3]

    def _make_surface_from_rows(self, rows: Sequence[Sequence[Point3D]], metadata: Dict[str, object]) -> NurbsSurface:
        column_count = len(rows[0])
        if column_count < 2:
            raise ValueError("Hermite 过渡面至少需要 2 个边界采样点。")
        knots_u = (0.0, 1.0)
        mults_u = (4, 4)
        degree_v = 1
        knots_v, mults_v = make_open_uniform_knots(column_count, degree_v)
        return NurbsSurface.from_lists(
            degree_u=3,
            degree_v=degree_v,
            control_points=rows,
            knots_u=knots_u,
            mults_u=mults_u,
            knots_v=knots_v,
            mults_v=mults_v,
            metadata=metadata,
        )

    def _build_patch_face(
        self,
        transition_context: StructuredTransitionContext,
        interface_name: str,
        plan: TransitionBuildPlan,
        patch_spec: TransitionPatchSpec,
        patch_shell: ShellModel,
    ) -> None:
        upper_curve = SeedTransitionSurfaceBuilder._lookup_edge_curve(transition_context, patch_spec.upper_edge_id)
        lower_curve = SeedTransitionSurfaceBuilder._lookup_edge_curve(transition_context, patch_spec.lower_edge_id)
        upper_points = self._sample_upper_boundary(transition_context, patch_spec.upper_edge_id)
        lower_points = self._sample_lower_boundary(lower_curve, len(upper_points))
        upper_surface = self._upper_surface_for_patch(transition_context, patch_spec)
        lower_surface = self._support_surface_for_plan(transition_context, plan)
        rows = self._hermite_control_rows(upper_points, lower_points, upper_surface, lower_surface)
        surface = self._make_surface_from_rows(
            rows,
            metadata={
                "interface_name": interface_name,
                "patch_role": patch_spec.role,
                "seed_type": "tangent_hermite",
                "tangent_scale": self.tangent_scale,
            },
        )
        face_id = "face.transition_tangent.%s.%s" % (interface_name, patch_spec.role.lower())
        patch_shell.add_face(
            TopoFace(
                face_id=face_id,
                support_surface=surface,
                outer_loop_id=None,
                semantic_role="transition.tangent.%s.%s" % (interface_name, patch_spec.role.lower()),
                metadata={
                    "upper_edge_id": patch_spec.upper_edge_id,
                    "lower_edge_id": patch_spec.lower_edge_id,
                    "guide_edge_ids": tuple(patch_spec.guide_edge_ids),
                    "continuity_target": dict(patch_spec.continuity),
                },
            )
        )

    def build(self, transition_context: StructuredTransitionContext) -> ShellModel:
        patch_shell = ShellModel(
            shell_id="%s.transition_tangent_shell" % transition_context.assembly_id,
            metadata={"generated_by": "TangentTransitionSurfaceBuilder"},
        )
        for interface_name, plan in transition_context.plans.items():
            for patch_spec in plan.patch_specs:
                self._build_patch_face(transition_context, interface_name, plan, patch_spec, patch_shell)
        return patch_shell


class CurvatureTransitionSurfaceBuilder(TangentTransitionSurfaceBuilder):
    """Approximate G2 transition builder with quintic cross-boundary rows."""

    _SHARED_GUIDE_FACE_SIDES = {
        "ps_te": (("PS", "start"), ("TE", "end")),
        "ps_le": (("PS", "end"), ("LE", "start")),
        "ss_le": (("LE", "end"), ("SS", "start")),
        "ss_te": (("SS", "end"), ("TE", "start")),
    }

    def __init__(
        self,
        tangent_scale: float = 0.35,
        curvature_scale: float = 1.0,
        curvature_limit_ratio: float = 1.0,
        projection_samples: int = 24,
    ):
        super().__init__(tangent_scale=tangent_scale)
        self.curvature_scale = float(curvature_scale)
        self.curvature_limit_ratio = float(curvature_limit_ratio)
        self.projection_samples = max(int(projection_samples), 8)

    @staticmethod
    def _clip_vector(vec, limit: float) -> np.ndarray:
        arr = np.asarray(vec, dtype=float)
        if limit <= 0.0:
            return arr
        norm = float(np.linalg.norm(arr))
        if norm < 1.0e-12 or norm <= limit:
            return arr
        return arr * (limit / norm)

    @staticmethod
    def _surface_state(surface: NurbsSurface, point: Point3D, projection_samples: int) -> Dict[str, object]:
        projection = surface.project_point(point, samples_u=projection_samples, samples_v=projection_samples)
        deriv = surface.derivatives(projection["u"], projection["v"])
        return {
            "projection": projection,
            "derivatives": deriv,
        }

    @staticmethod
    def _surface_directional_second(deriv: Dict[str, Point3D], direction) -> np.ndarray:
        direction_arr = np.asarray(direction, dtype=float)
        if float(np.linalg.norm(direction_arr)) < 1.0e-12:
            return np.zeros(3, dtype=float)
        basis = np.column_stack(
            [
                np.asarray(deriv["du"], dtype=float),
                np.asarray(deriv["dv"], dtype=float),
            ]
        )
        coeffs, _, _, _ = np.linalg.lstsq(basis, direction_arr, rcond=None)
        duu_vec = np.asarray(deriv["duu"], dtype=float)
        duv_vec = np.asarray(deriv["duv"], dtype=float)
        dvv_vec = np.asarray(deriv["dvv"], dtype=float)
        a = float(coeffs[0])
        b = float(coeffs[1])
        return (duu_vec * (a * a)) + (2.0 * duv_vec * a * b) + (dvv_vec * (b * b))

    def _quintic_control_rows(
        self,
        upper_points: Sequence[Point3D],
        lower_points: Sequence[Point3D],
        upper_surface: NurbsSurface,
        lower_surface: NurbsSurface,
    ) -> List[List[Point3D]]:
        row0 = [tuple(float(v) for v in point) for point in upper_points]
        row1 = []
        row2 = []
        row3 = []
        row4 = []
        row5 = [tuple(float(v) for v in point) for point in lower_points]
        for upper_point, lower_point in zip(upper_points, lower_points):
            upper_arr = np.asarray(upper_point, dtype=float)
            lower_arr = np.asarray(lower_point, dtype=float)
            bridge_vec = lower_arr - upper_arr
            bridge_len = float(np.linalg.norm(bridge_vec))
            if bridge_len < 1.0e-9:
                repeated = tuple(float(v) for v in upper_point)
                row1.append(repeated)
                row2.append(repeated)
                row3.append(repeated)
                row4.append(repeated)
                continue

            upper_normal = self._surface_normal(upper_surface, upper_point)
            lower_normal = self._surface_normal(lower_surface, lower_point)

            upper_tangent = self._project_to_tangent_plane(bridge_vec, upper_normal)
            lower_tangent = self._project_to_tangent_plane(-bridge_vec, lower_normal)

            if float(np.linalg.norm(upper_tangent)) < 1.0e-9:
                upper_tangent = bridge_vec
            if float(np.linalg.norm(lower_tangent)) < 1.0e-9:
                lower_tangent = -bridge_vec

            upper_tangent = self._normalize(upper_tangent) * (bridge_len * self.tangent_scale)
            lower_tangent = self._normalize(lower_tangent) * (bridge_len * self.tangent_scale)

            upper_state = self._surface_state(upper_surface, upper_point, self.projection_samples)
            lower_state = self._surface_state(lower_surface, lower_point, self.projection_samples)
            upper_second = self._surface_directional_second(upper_state["derivatives"], upper_tangent) * self.curvature_scale
            lower_second = self._surface_directional_second(lower_state["derivatives"], lower_tangent) * self.curvature_scale
            limit = bridge_len * self.curvature_limit_ratio
            upper_second = self._clip_vector(upper_second, limit)
            lower_second = self._clip_vector(lower_second, limit)

            ctrl1 = upper_arr + (upper_tangent / 5.0)
            ctrl2 = upper_arr + ((2.0 * upper_tangent) / 5.0) + (upper_second / 20.0)
            ctrl4 = lower_arr + (lower_tangent / 5.0)
            ctrl3 = lower_arr + ((2.0 * lower_tangent) / 5.0) + (lower_second / 20.0)

            row1.append((float(ctrl1[0]), float(ctrl1[1]), float(ctrl1[2])))
            row2.append((float(ctrl2[0]), float(ctrl2[1]), float(ctrl2[2])))
            row3.append((float(ctrl3[0]), float(ctrl3[1]), float(ctrl3[2])))
            row4.append((float(ctrl4[0]), float(ctrl4[1]), float(ctrl4[2])))
        return [row0, row1, row2, row3, row4, row5]

    @staticmethod
    def _make_quintic_surface_from_rows(rows: Sequence[Sequence[Point3D]], metadata: Dict[str, object]) -> NurbsSurface:
        column_count = len(rows[0])
        if column_count < 2:
            raise ValueError("Curvature transition surface needs at least 2 boundary samples.")
        knots_u = (0.0, 1.0)
        mults_u = (6, 6)
        degree_v = 1
        knots_v, mults_v = make_open_uniform_knots(column_count, degree_v)
        return NurbsSurface.from_lists(
            degree_u=5,
            degree_v=degree_v,
            control_points=rows,
            knots_u=knots_u,
            mults_u=mults_u,
            knots_v=knots_v,
            mults_v=mults_v,
            metadata=metadata,
        )

    def _build_patch_face(
        self,
        transition_context: StructuredTransitionContext,
        interface_name: str,
        plan: TransitionBuildPlan,
        patch_spec: TransitionPatchSpec,
        patch_shell: ShellModel,
    ) -> None:
        upper_curve = SeedTransitionSurfaceBuilder._lookup_edge_curve(transition_context, patch_spec.upper_edge_id)
        lower_curve = SeedTransitionSurfaceBuilder._lookup_edge_curve(transition_context, patch_spec.lower_edge_id)
        upper_points = self._sample_upper_boundary(transition_context, patch_spec.upper_edge_id)
        lower_points = self._sample_lower_boundary(lower_curve, len(upper_points))
        upper_surface = self._upper_surface_for_patch(transition_context, patch_spec)
        lower_surface = self._support_surface_for_plan(transition_context, plan)
        rows = self._quintic_control_rows(upper_points, lower_points, upper_surface, lower_surface)
        surface = self._make_quintic_surface_from_rows(
            rows,
            metadata={
                "interface_name": interface_name,
                "patch_role": patch_spec.role,
                "seed_type": "curvature_quintic",
                "tangent_scale": self.tangent_scale,
                "curvature_scale": self.curvature_scale,
                "curvature_limit_ratio": self.curvature_limit_ratio,
            },
        )
        face_id = "face.transition_curvature.%s.%s" % (interface_name, patch_spec.role.lower())
        patch_shell.add_face(
            TopoFace(
                face_id=face_id,
                support_surface=surface,
                outer_loop_id=None,
                semantic_role="transition.curvature.%s.%s" % (interface_name, patch_spec.role.lower()),
                metadata={
                    "upper_edge_id": patch_spec.upper_edge_id,
                    "lower_edge_id": patch_spec.lower_edge_id,
                    "guide_edge_ids": tuple(patch_spec.guide_edge_ids),
                    "continuity_target": dict(patch_spec.continuity),
                },
            )
        )

    @staticmethod
    def _boundary_column(surface: NurbsSurface, boundary_key: str) -> List[np.ndarray]:
        boundary = str(boundary_key).lower()
        if boundary == "start":
            return [np.asarray(row[0], dtype=float) for row in surface.control_points]
        if boundary == "end":
            return [np.asarray(row[-1], dtype=float) for row in surface.control_points]
        raise ValueError("Unsupported boundary key: %s" % str(boundary_key))

    @staticmethod
    def _replace_boundary_column(
        surface: NurbsSurface,
        boundary_key: str,
        points: Sequence[Sequence[float]],
        metadata: Dict[str, object] | None = None,
    ) -> NurbsSurface:
        rows = [[tuple(float(v) for v in point) for point in row] for row in surface.control_points]
        boundary = str(boundary_key).lower()
        for row_index, point in enumerate(points):
            point_tuple = tuple(float(v) for v in point)
            if boundary == "start":
                rows[row_index][0] = point_tuple
            elif boundary == "end":
                rows[row_index][-1] = point_tuple
            else:
                raise ValueError("Unsupported boundary key: %s" % str(boundary_key))
        merged_metadata = dict(surface.metadata)
        merged_metadata.update(metadata or {})
        return NurbsSurface.from_lists(
            degree_u=surface.degree_u,
            degree_v=surface.degree_v,
            control_points=rows,
            knots_u=surface.knots_u,
            mults_u=surface.mults_u,
            knots_v=surface.knots_v,
            mults_v=surface.mults_v,
            weights=surface.weights,
            metadata=merged_metadata,
        )

    def _harmonize_shared_guides(
        self,
        transition_context: StructuredTransitionContext,
        patch_shell: ShellModel,
    ) -> None:
        for interface_name in transition_context.plans.keys():
            for guide_key, ((role_a, side_a), (role_b, side_b)) in self._SHARED_GUIDE_FACE_SIDES.items():
                face_id_a = "face.transition_curvature.%s.%s" % (interface_name, role_a.lower())
                face_id_b = "face.transition_curvature.%s.%s" % (interface_name, role_b.lower())
                face_a = patch_shell.faces[face_id_a]
                face_b = patch_shell.faces[face_id_b]
                column_a = self._boundary_column(face_a.support_surface, side_a)
                column_b = self._boundary_column(face_b.support_surface, side_b)
                canonical_column = [
                    tuple(float(v) for v in ((point_a + point_b) * 0.5))
                    for point_a, point_b in zip(column_a, column_b)
                ]
                patch_shell.faces[face_id_a] = TopoFace(
                    face_id=face_a.face_id,
                    support_surface=self._replace_boundary_column(
                        face_a.support_surface,
                        side_a,
                        canonical_column,
                        metadata={
                            "shared_guide_harmonized": True,
                            "shared_guide_key": guide_key,
                        },
                    ),
                    outer_loop_id=face_a.outer_loop_id,
                    inner_loop_ids=list(face_a.inner_loop_ids),
                    semantic_role=face_a.semantic_role,
                    metadata=dict(face_a.metadata),
                )
                patch_shell.faces[face_id_b] = TopoFace(
                    face_id=face_b.face_id,
                    support_surface=self._replace_boundary_column(
                        face_b.support_surface,
                        side_b,
                        canonical_column,
                        metadata={
                            "shared_guide_harmonized": True,
                            "shared_guide_key": guide_key,
                        },
                    ),
                    outer_loop_id=face_b.outer_loop_id,
                    inner_loop_ids=list(face_b.inner_loop_ids),
                    semantic_role=face_b.semantic_role,
                    metadata=dict(face_b.metadata),
                )

    def build(self, transition_context: StructuredTransitionContext) -> ShellModel:
        patch_shell = ShellModel(
            shell_id="%s.transition_curvature_shell" % transition_context.assembly_id,
            metadata={"generated_by": "CurvatureTransitionSurfaceBuilder"},
        )
        for interface_name, plan in transition_context.plans.items():
            for patch_spec in plan.patch_specs:
                self._build_patch_face(transition_context, interface_name, plan, patch_spec, patch_shell)
        self._harmonize_shared_guides(transition_context, patch_shell)
        return patch_shell


class StructuredTransitionShellBuilder:
    """Assemble blade/support/transition topology into one explicit shell graph."""

    _GUIDE_KEYS_BY_ROLE = {
        "PS": ("ps_te", "ps_le"),
        "LE": ("ps_le", "ss_le"),
        "SS": ("ss_le", "ss_te"),
        "TE": ("ss_te", "ps_te"),
    }
    _SUPPORT_INNER_LOOP_ROLE_ORDER = ("TE", "SS", "LE", "PS")

    def __init__(self, shell_suffix: str = "transition_assembled_shell"):
        self.shell_suffix = str(shell_suffix)

    @staticmethod
    def _merge_shell(target: ShellModel, source: ShellModel, skip_face_ids: Sequence[str] | None = None) -> None:
        skipped_faces = set(skip_face_ids or ())
        for vertex in source.vertices.values():
            if vertex.vertex_id not in target.vertices:
                target.add_vertex(vertex)
        for edge in source.edges.values():
            if edge.edge_id not in target.edges:
                target.add_edge(edge)
        for loop in source.loops.values():
            if loop.loop_id not in target.loops:
                target.add_loop(loop)
        for face in source.faces.values():
            if face.face_id in skipped_faces:
                continue
            if face.face_id not in target.faces:
                target.add_face(face)

    @staticmethod
    def _copy_edge(
        target: ShellModel,
        source_edge: TopoEdge,
        edge_id: str | None = None,
        semantic_role: str | None = None,
        metadata: Dict[str, object] | None = None,
    ) -> str:
        resolved_edge_id = str(edge_id or source_edge.edge_id)
        if resolved_edge_id in target.edges:
            return resolved_edge_id
        merged_metadata = dict(source_edge.metadata)
        merged_metadata.update(metadata or {})
        target.add_edge(
            TopoEdge(
                edge_id=resolved_edge_id,
                curve3d=source_edge.curve3d,
                start_vertex_id=source_edge.start_vertex_id,
                end_vertex_id=source_edge.end_vertex_id,
                pcurves=dict(source_edge.pcurves),
                semantic_role=str(semantic_role or source_edge.semantic_role),
                metadata=merged_metadata,
            )
        )
        return resolved_edge_id

    @staticmethod
    def _patch_face_map(patch_shell: ShellModel) -> Dict[Tuple[str, str], TopoFace]:
        face_map = {}
        for face in patch_shell.faces.values():
            parts = face.face_id.split(".")
            if len(parts) < 4:
                continue
            face_map[(parts[-2], parts[-1].upper())] = face
        return face_map

    @staticmethod
    def _surface_boundary_curve(surface: NurbsSurface, boundary_key: str):
        boundary = str(boundary_key).lower()
        if boundary not in {"start", "end"}:
            raise ValueError("Unsupported patch boundary key: %s" % str(boundary_key))
        if boundary == "start":
            control_points = [row[0] for row in surface.control_points]
        else:
            control_points = [row[-1] for row in surface.control_points]
        return NurbsCurve3D.from_lists(
            degree=surface.degree_u,
            metadata={
                "generated_by": "StructuredTransitionShellBuilder",
                "boundary_key": boundary,
                "curve_kind": "patch_boundary_column",
            },
            control_points=control_points,
            knots=surface.knots_u,
            multiplicities=surface.mults_u,
        )

    def _canonical_guide_edges(
        self,
        target: ShellModel,
        transition_context: StructuredTransitionContext,
        plan: TransitionBuildPlan,
        patch_face_map: Dict[Tuple[str, str], TopoFace],
    ) -> Dict[str, str]:
        role_map = {patch.role.upper(): patch for patch in plan.patch_specs}
        source_shell = transition_context.seed_shell
        canonical_ids = {}
        for role, (start_key, end_key) in self._GUIDE_KEYS_BY_ROLE.items():
            patch_spec = role_map[role]
            patch_face = patch_face_map[(plan.interface_name, patch_spec.role.upper())]
            source_pairs = (
                (start_key, "start", patch_spec.guide_edge_ids[0]),
                (end_key, "end", patch_spec.guide_edge_ids[1]),
            )
            for guide_key, boundary_key, source_edge_id in source_pairs:
                if guide_key in canonical_ids:
                    continue
                source_edge = source_shell.edges[str(source_edge_id)]
                canonical_edge_id = "edge.transition.%s.guide_shared.%s" % (plan.interface_name, guide_key)
                exact_curve = self._surface_boundary_curve(patch_face.support_surface, boundary_key)
                canonical_ids[guide_key] = self._copy_edge(
                    target,
                    source_edge,
                    edge_id=canonical_edge_id,
                    semantic_role="%s.guide_shared.%s" % (plan.interface_name, guide_key),
                    metadata={
                        "assembled_by": "StructuredTransitionShellBuilder",
                        "source_edge_id": str(source_edge_id),
                        "guide_key": guide_key,
                        "boundary_key": boundary_key,
                    },
                )
                target.edges[canonical_edge_id] = TopoEdge(
                    edge_id=canonical_edge_id,
                    curve3d=exact_curve,
                    start_vertex_id=source_edge.start_vertex_id,
                    end_vertex_id=source_edge.end_vertex_id,
                    pcurves=dict(source_edge.pcurves),
                    semantic_role="%s.guide_shared.%s" % (plan.interface_name, guide_key),
                    metadata={
                        **target.edges[canonical_edge_id].metadata,
                        "curve_geometry": "patch_boundary_column",
                    },
                )
        return canonical_ids

    @classmethod
    def _support_inner_loop(cls, interface_name: str, plan: TransitionBuildPlan) -> TrimLoop:
        role_map = {patch.role.upper(): patch for patch in plan.patch_specs}
        return TrimLoop(
            loop_id="loop.transition.%s.support_inner" % interface_name,
            edges=[
                LoopEdgeRef(role_map[role].lower_edge_id, True)
                for role in cls._SUPPORT_INNER_LOOP_ROLE_ORDER
            ],
            is_outer=False,
            metadata={
                "generated_by": "StructuredTransitionShellBuilder",
                "interface_name": interface_name,
            },
        )

    @classmethod
    def _patch_outer_loop(
        cls,
        interface_name: str,
        patch_spec: TransitionPatchSpec,
        face_id: str,
        canonical_guides: Dict[str, str],
    ) -> TrimLoop:
        start_key, end_key = cls._GUIDE_KEYS_BY_ROLE[patch_spec.role.upper()]
        return TrimLoop(
            loop_id="loop.%s.outer" % face_id,
            edges=[
                LoopEdgeRef(patch_spec.upper_edge_id, False),
                LoopEdgeRef(canonical_guides[end_key], False),
                LoopEdgeRef(patch_spec.lower_edge_id, True),
                LoopEdgeRef(canonical_guides[start_key], True),
            ],
            metadata={
                "generated_by": "StructuredTransitionShellBuilder",
                "interface_name": interface_name,
                "patch_role": patch_spec.role,
            },
        )

    def _add_tip_cap_if_needed(
        self,
        assembled_shell: ShellModel,
        transition_context: StructuredTransitionContext,
    ) -> None:
        if "shroud" in transition_context.plans:
            return
        if "face.blade.tip_cap" in assembled_shell.faces:
            return
        tip_record = transition_context.assembly_context.blade_model.section_records[-1]
        tip_profile = np.asarray(tip_record.full_profile_3d, dtype=float)
        x_min = float(np.min(tip_profile[:, 0]))
        x_max = float(np.max(tip_profile[:, 0]))
        y_min = float(np.min(tip_profile[:, 1]))
        y_max = float(np.max(tip_profile[:, 1]))
        z_value = float(tip_record.z)
        tip_surface = make_surface_from_grid(
            (
                (
                    (x_min, y_min, z_value),
                    (x_min, y_max, z_value),
                ),
                (
                    (x_max, y_min, z_value),
                    (x_max, y_max, z_value),
                ),
            ),
            degree_u=1,
            degree_v=1,
            exact_grid=True,
            metadata={
                "generated_by": "StructuredTransitionShellBuilder",
                "surface_kind": "blade_tip_cap",
            },
        )
        tip_loop = TrimLoop(
            loop_id="loop.face.blade.tip_cap",
            edges=[
                LoopEdgeRef("edge.tip.ss", False),
                LoopEdgeRef("edge.tip.te", False),
                LoopEdgeRef("edge.tip.ps", False),
                LoopEdgeRef("edge.tip.le", False),
            ],
            metadata={
                "generated_by": "StructuredTransitionShellBuilder",
                "loop_kind": "blade_tip_cap_outer",
            },
        )
        assembled_shell.add_loop(tip_loop)
        assembled_shell.add_face(
            TopoFace(
                face_id="face.blade.tip_cap",
                support_surface=tip_surface,
                outer_loop_id=tip_loop.loop_id,
                semantic_role="blade.tip_cap",
                metadata={
                    "generated_by": "StructuredTransitionShellBuilder",
                    "assembled_by": "StructuredTransitionShellBuilder",
                    "occ_trim_mode": "outer_parametric",
                },
            )
        )

    def build(
        self,
        transition_context: StructuredTransitionContext,
        patch_shell: ShellModel,
    ) -> ShellModel:
        assembled_shell = ShellModel(
            shell_id="%s.%s" % (transition_context.assembly_id, self.shell_suffix),
            metadata={"generated_by": "StructuredTransitionShellBuilder"},
        )
        support_face_ids = [
            str(plan.metadata["support_face_id"])
            for plan in transition_context.plans.values()
        ]
        self._merge_shell(assembled_shell, transition_context.assembly_context.blade_model.shell_model)
        self._merge_shell(
            assembled_shell,
            transition_context.assembly_context.root_model.shell_model,
            skip_face_ids=support_face_ids,
        )
        for vertex in transition_context.seed_shell.vertices.values():
            if vertex.vertex_id not in assembled_shell.vertices:
                assembled_shell.add_vertex(vertex)

        patch_face_map = self._patch_face_map(patch_shell)
        transition_edge_ids = set()

        for interface_name, plan in transition_context.plans.items():
            for patch_spec in plan.patch_specs:
                lower_edge = transition_context.seed_shell.edges[patch_spec.lower_edge_id]
                self._copy_edge(
                    assembled_shell,
                    lower_edge,
                    metadata={"assembled_by": "StructuredTransitionShellBuilder"},
                )
                transition_edge_ids.add(str(patch_spec.upper_edge_id))
                transition_edge_ids.add(str(patch_spec.lower_edge_id))

            canonical_guides = self._canonical_guide_edges(assembled_shell, transition_context, plan, patch_face_map)
            transition_edge_ids.update(canonical_guides.values())

            inner_loop = self._support_inner_loop(interface_name, plan)
            assembled_shell.add_loop(inner_loop)

            support_face_id = str(plan.metadata["support_face_id"])
            source_support_face = transition_context.assembly_context.root_model.shell_model.faces[support_face_id]
            assembled_shell.add_face(
                TopoFace(
                    face_id=source_support_face.face_id,
                    support_surface=source_support_face.support_surface,
                    outer_loop_id=source_support_face.outer_loop_id,
                    inner_loop_ids=[inner_loop.loop_id],
                    semantic_role=source_support_face.semantic_role,
                    metadata={
                        **source_support_face.metadata,
                        "trimmed_by": "StructuredTransitionShellBuilder",
                        "transition_interface": interface_name,
                    },
                )
            )

            for patch_spec in plan.patch_specs:
                patch_face = patch_face_map[(interface_name, patch_spec.role.upper())]
                patch_loop = self._patch_outer_loop(interface_name, patch_spec, patch_face.face_id, canonical_guides)
                assembled_shell.add_loop(patch_loop)
                assembled_shell.add_face(
                    TopoFace(
                        face_id=patch_face.face_id,
                        support_surface=patch_face.support_surface,
                        outer_loop_id=patch_loop.loop_id,
                        semantic_role=patch_face.semantic_role,
                        metadata={
                            **patch_face.metadata,
                            "assembled_by": "StructuredTransitionShellBuilder",
                            "occ_trim_mode": "transition_patch_outer",
                        },
                    )
                )

        self._add_tip_cap_if_needed(assembled_shell, transition_context)
        usage_counts = assembled_shell.edge_usage_counts()
        assembled_shell.metadata["transition_edge_ids"] = sorted(transition_edge_ids)
        assembled_shell.metadata["transition_edge_usage_issues"] = {
            edge_id: usage_counts.get(edge_id, 0)
            for edge_id in sorted(transition_edge_ids)
            if usage_counts.get(edge_id, 0) != 2
        }
        transition_context.assembled_shell = assembled_shell
        transition_context.metadata["assembled_shell_id"] = assembled_shell.shell_id
        transition_context.metadata["transition_edge_usage_issues"] = dict(
            assembled_shell.metadata["transition_edge_usage_issues"]
        )
        return assembled_shell


@dataclass
class TransitionContinuitySummary:
    face_id: str
    interface_name: str
    role: str
    upper_angle_mean_deg: float
    upper_angle_max_deg: float
    lower_angle_mean_deg: float
    lower_angle_max_deg: float
    sample_count: int


class TransitionContinuityAnalyzer:
    """对当前 Hermite 过渡面的上下边界做近似 G1 体检。"""

    _PATCH_TO_BLADE_FACE_ROLE = TangentTransitionSurfaceBuilder._PATCH_TO_BLADE_FACE_ROLE

    @staticmethod
    def _normalize(vec) -> np.ndarray:
        arr = np.asarray(vec, dtype=float)
        norm = float(np.linalg.norm(arr))
        if norm < 1.0e-12:
            return np.zeros_like(arr)
        return arr / norm

    @staticmethod
    def _angle_deg(vec_a, vec_b) -> float:
        a = TransitionContinuityAnalyzer._normalize(vec_a)
        b = TransitionContinuityAnalyzer._normalize(vec_b)
        if float(np.linalg.norm(a)) < 1.0e-12 or float(np.linalg.norm(b)) < 1.0e-12:
            return 90.0
        cos_val = float(np.clip(np.dot(a, b), -1.0, 1.0))
        angle = float(np.degrees(np.arccos(cos_val)))
        return min(angle, abs(180.0 - angle))

    def _face_surface_by_role(self, transition_context: StructuredTransitionContext, interface_name: str, role: str):
        blade_face_role = self._PATCH_TO_BLADE_FACE_ROLE[role]
        blade_surface = None
        for face in transition_context.assembly_context.blade_model.shell_model.faces.values():
            if face.semantic_role == blade_face_role:
                blade_surface = face.support_surface
                break
        if blade_surface is None:
            raise KeyError("未找到 blade face role %s。" % blade_face_role)
        support_key = StructuredTransitionPlanner._support_face_key(interface_name)
        support_surface = transition_context.assembly_context.root_model.support_faces[support_key].surface
        return blade_surface, support_surface

    @staticmethod
    def _boundary_edge_tangents(points: Sequence[Point3D]) -> List[np.ndarray]:
        tangents = []
        count = len(points)
        for idx in range(count):
            if idx == 0:
                tangent = np.asarray(points[1], dtype=float) - np.asarray(points[0], dtype=float)
            elif idx == count - 1:
                tangent = np.asarray(points[-1], dtype=float) - np.asarray(points[-2], dtype=float)
            else:
                tangent = np.asarray(points[idx + 1], dtype=float) - np.asarray(points[idx - 1], dtype=float)
            tangents.append(tangent)
        return tangents

    def _boundary_normals(
        self,
        patch_face: TopoFace,
        upper_surface: NurbsSurface,
        lower_surface: NurbsSurface,
    ) -> Tuple[List[float], List[float]]:
        rows = patch_face.support_surface.control_points
        upper_points = rows[0]
        row1 = rows[1]
        row2 = rows[-2]
        lower_points = rows[-1]
        upper_edge_tangents = self._boundary_edge_tangents(upper_points)
        lower_edge_tangents = self._boundary_edge_tangents(lower_points)

        upper_angles = []
        lower_angles = []
        for idx, upper_point in enumerate(upper_points):
            patch_cross = np.asarray(row1[idx], dtype=float) - np.asarray(upper_point, dtype=float)
            patch_normal = np.cross(upper_edge_tangents[idx], patch_cross)
            upper_proj = upper_surface.project_point(upper_point, samples_u=16, samples_v=16)
            upper_ref = upper_surface.derivatives(upper_proj["u"], upper_proj["v"])["normal"]
            upper_angles.append(self._angle_deg(patch_normal, upper_ref))

        for idx, lower_point in enumerate(lower_points):
            patch_cross = np.asarray(lower_point, dtype=float) - np.asarray(row2[idx], dtype=float)
            patch_normal = np.cross(lower_edge_tangents[idx], patch_cross)
            lower_proj = lower_surface.project_point(lower_point, samples_u=16, samples_v=16)
            lower_ref = lower_surface.derivatives(lower_proj["u"], lower_proj["v"])["normal"]
            lower_angles.append(self._angle_deg(patch_normal, lower_ref))
        return upper_angles, lower_angles

    def analyze(
        self,
        transition_context: StructuredTransitionContext,
        patch_shell: ShellModel,
    ) -> List[TransitionContinuitySummary]:
        summaries = []
        for face in patch_shell.faces.values():
            parts = face.face_id.split(".")
            if len(parts) < 4:
                continue
            interface_name = parts[-2]
            role = parts[-1].upper()
            upper_surface, lower_surface = self._face_surface_by_role(transition_context, interface_name, role)
            upper_angles, lower_angles = self._boundary_normals(face, upper_surface, lower_surface)
            summaries.append(
                TransitionContinuitySummary(
                    face_id=face.face_id,
                    interface_name=interface_name,
                    role=role,
                    upper_angle_mean_deg=float(np.mean(upper_angles)),
                    upper_angle_max_deg=float(np.max(upper_angles)),
                    lower_angle_mean_deg=float(np.mean(lower_angles)),
                    lower_angle_max_deg=float(np.max(lower_angles)),
                    sample_count=len(upper_angles),
                )
            )
        return summaries


@dataclass
class TransitionCurvatureContinuitySummary:
    face_id: str
    interface_name: str
    role: str
    upper_normal_curvature_mean_abs: float
    upper_normal_curvature_max_abs: float
    lower_normal_curvature_mean_abs: float
    lower_normal_curvature_max_abs: float
    sample_count: int


class TransitionCurvatureContinuityAnalyzer(TransitionContinuityAnalyzer):
    """Approximate G2 check using boundary normal-curvature residuals."""

    def __init__(self, projection_samples: int = 24):
        self.projection_samples = max(int(projection_samples), 8)

    @staticmethod
    def _surface_directional_second(
        surface: NurbsSurface,
        point: Point3D,
        direction,
        projection_samples: int,
    ) -> Tuple[np.ndarray, np.ndarray]:
        projection = surface.project_point(point, samples_u=projection_samples, samples_v=projection_samples)
        deriv = surface.derivatives(projection["u"], projection["v"])
        normal = np.asarray(deriv["normal"], dtype=float)
        tangent = TangentTransitionSurfaceBuilder._project_to_tangent_plane(direction, normal)
        if float(np.linalg.norm(tangent)) < 1.0e-12:
            return np.zeros(3, dtype=float), normal
        basis = np.column_stack(
            [
                np.asarray(deriv["du"], dtype=float),
                np.asarray(deriv["dv"], dtype=float),
            ]
        )
        coeffs, _, _, _ = np.linalg.lstsq(basis, tangent, rcond=None)
        duu_vec = np.asarray(deriv["duu"], dtype=float)
        duv_vec = np.asarray(deriv["duv"], dtype=float)
        dvv_vec = np.asarray(deriv["dvv"], dtype=float)
        a = float(coeffs[0])
        b = float(coeffs[1])
        second = (duu_vec * (a * a)) + (2.0 * duv_vec * a * b) + (dvv_vec * (b * b))
        return second, normal

    @staticmethod
    def _boundary_cross_derivatives(patch_face: TopoFace) -> Tuple[List[np.ndarray], List[np.ndarray], List[np.ndarray], List[np.ndarray]]:
        surface = patch_face.support_surface
        if surface.degree_u < 2:
            raise ValueError("Curvature continuity analysis requires degree_u >= 2.")
        rows = surface.control_points
        degree = float(surface.degree_u)
        upper_first = []
        upper_second = []
        lower_first = []
        lower_second = []
        for idx in range(len(rows[0])):
            p0 = np.asarray(rows[0][idx], dtype=float)
            p1 = np.asarray(rows[1][idx], dtype=float)
            p2 = np.asarray(rows[2][idx], dtype=float)
            p_nm2 = np.asarray(rows[-3][idx], dtype=float)
            p_nm1 = np.asarray(rows[-2][idx], dtype=float)
            p_n = np.asarray(rows[-1][idx], dtype=float)
            upper_first.append(degree * (p1 - p0))
            upper_second.append(degree * (degree - 1.0) * (p0 - (2.0 * p1) + p2))
            lower_first.append(degree * (p_n - p_nm1))
            lower_second.append(degree * (degree - 1.0) * (p_n - (2.0 * p_nm1) + p_nm2))
        return upper_first, upper_second, lower_first, lower_second

    def analyze(
        self,
        transition_context: StructuredTransitionContext,
        patch_shell: ShellModel,
    ) -> List[TransitionCurvatureContinuitySummary]:
        summaries = []
        for face in patch_shell.faces.values():
            parts = face.face_id.split(".")
            if len(parts) < 4:
                continue
            interface_name = parts[-2]
            role = parts[-1].upper()
            upper_surface, lower_surface = self._face_surface_by_role(transition_context, interface_name, role)
            upper_first, upper_second, lower_first, lower_second = self._boundary_cross_derivatives(face)
            upper_points = face.support_surface.control_points[0]
            lower_points = face.support_surface.control_points[-1]
            upper_errors = []
            lower_errors = []
            for idx, upper_point in enumerate(upper_points):
                ref_second, ref_normal = self._surface_directional_second(
                    upper_surface,
                    upper_point,
                    upper_first[idx],
                    self.projection_samples,
                )
                patch_scalar = float(np.dot(upper_second[idx], ref_normal))
                ref_scalar = float(np.dot(ref_second, ref_normal))
                upper_errors.append(abs(patch_scalar - ref_scalar))
            for idx, lower_point in enumerate(lower_points):
                ref_second, ref_normal = self._surface_directional_second(
                    lower_surface,
                    lower_point,
                    lower_first[idx],
                    self.projection_samples,
                )
                patch_scalar = float(np.dot(lower_second[idx], ref_normal))
                ref_scalar = float(np.dot(ref_second, ref_normal))
                lower_errors.append(abs(patch_scalar - ref_scalar))
            summaries.append(
                TransitionCurvatureContinuitySummary(
                    face_id=face.face_id,
                    interface_name=interface_name,
                    role=role,
                    upper_normal_curvature_mean_abs=float(np.mean(upper_errors)),
                    upper_normal_curvature_max_abs=float(np.max(upper_errors)),
                    lower_normal_curvature_mean_abs=float(np.mean(lower_errors)),
                    lower_normal_curvature_max_abs=float(np.max(lower_errors)),
                    sample_count=len(upper_errors),
                )
            )
        return summaries
