# -*- coding: utf-8 -*-
"""Compile internal topology models into OCC shapes.

This module keeps OCC behind a narrow backend boundary:
- convert support surfaces into `TopoDS_Face`
- sew faces into shells
- optionally promote the shell into a solid

The current version first attempts trimmed-face compilation from 3D wires.
If that fails, it can still fall back to the legacy untrimmed support surface.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from core.nurbs import make_curve2d_from_points
from core.topology.face import TopoFace
from core.topology.shell import ShellModel

from .curve_compiler import OCC_AVAILABLE as OCC_CURVE_AVAILABLE, compile_curve2d, compile_curve3d
from .surface_compiler import OCC_AVAILABLE as OCC_SURFACE_AVAILABLE, compile_surface

try:
    from OCC.Core import BRepLib
    from OCC.Core.BRep import BRep_Builder
    from OCC.Core.BRepLib import breplib_BuildCurves3d
    from OCC.Core.BRepCheck import BRepCheck_Analyzer, BRepCheck_Shell
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    from OCC.Core.BRepBuilderAPI import (
        BRepBuilderAPI_MakeEdge,
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakeSolid,
        BRepBuilderAPI_MakeWire,
        BRepBuilderAPI_Sewing,
    )
    from OCC.Core.ShapeAnalysis import ShapeAnalysis_Shell
    from OCC.Core.ShapeFix import ShapeFix_Shell, ShapeFix_Solid
    from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_SHELL
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopLoc import TopLoc_Location
    from OCC.Core.TopoDS import TopoDS_Compound, topods
    from OCC.Core.gp import gp_Pnt2d

    OCC_TOPO_AVAILABLE = True
except Exception:
    OCC_TOPO_AVAILABLE = False


@dataclass
class OccCompileResult:
    shape: object
    warnings: List[str] = field(default_factory=list)


class OccShapeCompiler:
    """Backend OCC compiler for internal shell/face models."""

    def __init__(
        self,
        tolerance: float = 1.0e-4,
        allow_untrimmed_fallback: bool = True,
        attempt_trimmed_wires: bool = True,
    ):
        self.tolerance = float(tolerance)
        self.allow_untrimmed_fallback = bool(allow_untrimmed_fallback)
        self.attempt_trimmed_wires = bool(attempt_trimmed_wires)

    def _require_occ(self) -> None:
        if not (OCC_CURVE_AVAILABLE and OCC_SURFACE_AVAILABLE and OCC_TOPO_AVAILABLE):
            raise ImportError("pythonocc-core is not available; cannot compile the internal topology model.")

    @staticmethod
    def _is_valid_shape(shape) -> bool:
        try:
            return bool(BRepCheck_Analyzer(shape).IsValid())
        except Exception:
            return False

    @staticmethod
    def _count_subshapes(shape, shape_type) -> int:
        try:
            explorer = TopExp_Explorer(shape, shape_type)
        except Exception:
            return 0
        count = 0
        while explorer.More():
            count += 1
            explorer.Next()
        return count

    @staticmethod
    def _can_attempt_shared_topology_shell(shell_model: ShellModel) -> bool:
        if not shell_model.faces:
            return False
        for face in shell_model.faces.values():
            if not face.outer_loop_id:
                return False
            if face.inner_loop_ids:
                return False
        return True

    def compile_experimental_wire(self, shell_model: ShellModel, loop_id: str):
        """Compile a loop into a 3D OCC wire.

        This path is intentionally simple: it only uses the 3D curves stored on
        `TopoEdge`, which is enough for the current transition-shell experiments.
        """

        self._require_occ()
        loop = shell_model.loops[loop_id]
        wire_builder = BRepBuilderAPI_MakeWire()
        for edge_ref in loop.edges:
            edge_model = shell_model.edges[edge_ref.edge_id]
            geom_curve = compile_curve3d(edge_model.curve3d)
            occ_edge = BRepBuilderAPI_MakeEdge(geom_curve).Edge()
            if edge_ref.reversed:
                occ_edge.Reverse()
            wire_builder.Add(occ_edge)
        return wire_builder.Wire()

    @staticmethod
    def _surface_uv_from_point(face: TopoFace, point3d) -> tuple[float, float]:
        surface = face.support_surface
        if (
            surface.degree_u == 1
            and surface.degree_v == 1
            and len(surface.control_points) == 2
            and len(surface.control_points[0]) == 2
        ):
            ctrl = np.asarray(surface.control_points, dtype=float)
            origin = ctrl[0, 0]
            vec_u = ctrl[-1, 0] - ctrl[0, 0]
            vec_v = ctrl[0, -1] - ctrl[0, 0]
            matrix = np.column_stack([vec_u, vec_v])
            rhs = np.asarray(point3d, dtype=float) - origin
            uv, _, _, _ = np.linalg.lstsq(matrix, rhs, rcond=None)
            alpha_u = float(uv[0])
            alpha_v = float(uv[1])
            u0, u1 = surface.domain_u
            v0, v1 = surface.domain_v
            u = u0 + alpha_u * (u1 - u0)
            v = v0 + alpha_v * (v1 - v0)
            return float(np.clip(u, min(u0, u1), max(u0, u1))), float(np.clip(v, min(v0, v1), max(v0, v1)))
        projection = surface.project_point(point3d, samples_u=32, samples_v=32)
        return float(projection["u"]), float(projection["v"])

    def _compile_parametric_wire(self, face: TopoFace, shell_model: ShellModel, loop_id: str, occ_surface):
        loop = shell_model.loops[loop_id]
        edge_refs = list(loop.edges)
        reverse_loop = not bool(loop.is_outer)
        if reverse_loop:
            edge_refs = list(reversed(edge_refs))
        wire_builder = BRepBuilderAPI_MakeWire()
        for edge_ref in edge_refs:
            edge_model = shell_model.edges[edge_ref.edge_id]
            sample_count = max(2, min(16, len(edge_model.curve3d.control_points) * 4))
            curve_points = edge_model.curve3d.sample(sample_count)
            if edge_ref.reversed ^ reverse_loop:
                curve_points = list(reversed(curve_points))
            uv_points = [self._surface_uv_from_point(face, point) for point in curve_points]
            curve2d = make_curve2d_from_points(
                uv_points,
                degree=1,
                exact_polyline=True,
                metadata={
                    "face_id": face.face_id,
                    "loop_id": loop_id,
                    "edge_id": edge_ref.edge_id,
                },
            )
            occ_edge = BRepBuilderAPI_MakeEdge(compile_curve2d(curve2d), occ_surface).Edge()
            wire_builder.Add(occ_edge)
        return wire_builder.Wire()

    @staticmethod
    def _face_requires_outer_trim(face: TopoFace) -> bool:
        return str(face.metadata.get("occ_trim_mode", "")).strip().lower() == "transition_patch_outer"

    @staticmethod
    def _face_requires_parametric_outer_trim(face: TopoFace) -> bool:
        return str(face.metadata.get("occ_trim_mode", "")).strip().lower() in {
            "outer_parametric",
            "parametric_outer",
        }

    def _compile_transition_patch_wire(self, face: TopoFace, shell_model: ShellModel, loop_id: str, occ_surface):
        loop = shell_model.loops[loop_id]
        if not bool(loop.is_outer):
            raise ValueError("transition patch exact trimming only supports outer loops")
        if len(loop.edges) != 4:
            raise ValueError("transition patch exact trimming expects exactly 4 outer-loop edges")
        u0, u1 = face.support_surface.domain_u
        v0, v1 = face.support_surface.domain_v
        param_edges = (
            ((u0, v0), (u0, v1)),
            ((u0, v1), (u1, v1)),
            ((u1, v1), (u1, v0)),
            ((u1, v0), (u0, v0)),
        )
        wire_builder = BRepBuilderAPI_MakeWire()
        for edge_ref, (start_uv, end_uv) in zip(loop.edges, param_edges):
            curve2d = make_curve2d_from_points(
                [start_uv, end_uv],
                degree=1,
                exact_polyline=True,
                metadata={
                    "face_id": face.face_id,
                    "loop_id": loop_id,
                    "edge_id": edge_ref.edge_id,
                    "trim_mode": "transition_patch_outer",
                },
            )
            occ_edge = BRepBuilderAPI_MakeEdge(compile_curve2d(curve2d), occ_surface).Edge()
            wire_builder.Add(occ_edge)
        return wire_builder.Wire()

    def _compile_trimmed_face(self, face: TopoFace, shell_model: ShellModel):
        surface = compile_surface(face.support_surface)
        if self._face_requires_outer_trim(face):
            outer_wire = self._compile_transition_patch_wire(face, shell_model, face.outer_loop_id, surface)
        else:
            outer_wire = self._compile_parametric_wire(face, shell_model, face.outer_loop_id, surface)
        builder = BRepBuilderAPI_MakeFace(surface, outer_wire, True)
        for inner_loop_id in face.inner_loop_ids:
            inner_wire = self._compile_parametric_wire(face, shell_model, inner_loop_id, surface)
            builder.Add(inner_wire)
        builder.Build()
        if not builder.IsDone():
            raise RuntimeError("experimental trimmed face builder returned IsDone=False")
        trimmed_face = builder.Face()
        breplib_BuildCurves3d(trimmed_face)
        return trimmed_face

    @staticmethod
    def _edge_sample_count(edge_model) -> int:
        return max(4, min(6, len(edge_model.curve3d.control_points) * 2))

    def _compile_shared_edge_map(self, shell_model: ShellModel):
        shared_edges = {}
        for edge_id, edge_model in shell_model.edges.items():
            occ_edge = BRepBuilderAPI_MakeEdge(compile_curve3d(edge_model.curve3d)).Edge()
            shared_edges[str(edge_id)] = occ_edge
        return shared_edges

    def _update_edge_pcurve_on_surface(
        self,
        occ_edge,
        face: TopoFace,
        shell_model: ShellModel,
        edge_id: str,
        occ_surface,
    ) -> None:
        edge_model = shell_model.edges[edge_id]
        curve_points = edge_model.curve3d.sample(self._edge_sample_count(edge_model))
        uv_points = [self._surface_uv_from_point(face, point) for point in curve_points]
        curve2d = make_curve2d_from_points(
            uv_points,
            degree=1,
            exact_polyline=True,
            metadata={
                "face_id": face.face_id,
                "edge_id": edge_id,
                "trim_mode": "shared_topology_open_shell",
            },
        )
        BRep_Builder().UpdateEdge(
            occ_edge,
            compile_curve2d(curve2d),
            occ_surface,
            TopLoc_Location(),
            self.tolerance,
            gp_Pnt2d(*uv_points[0]),
            gp_Pnt2d(*uv_points[-1]),
        )

    def _compile_face_from_shared_topology(self, face: TopoFace, shell_model: ShellModel, shared_edges):
        occ_surface = compile_surface(face.support_surface)
        loop = shell_model.loops[face.outer_loop_id]
        wire_builder = BRepBuilderAPI_MakeWire()
        for edge_ref in loop.edges:
            occ_edge = shared_edges[str(edge_ref.edge_id)]
            self._update_edge_pcurve_on_surface(
                occ_edge,
                face,
                shell_model,
                str(edge_ref.edge_id),
                occ_surface,
            )
            wire_builder.Add(occ_edge.Reversed() if edge_ref.reversed else occ_edge)
        face_builder = BRepBuilderAPI_MakeFace(occ_surface, wire_builder.Wire(), True)
        face_builder.Build()
        if not face_builder.IsDone():
            raise RuntimeError("shared-topology face builder returned IsDone=False for %s" % face.face_id)
        occ_face = face_builder.Face()
        breplib_BuildCurves3d(occ_face)
        return occ_face

    def _compile_open_shell_from_shared_topology(self, shell_model: ShellModel):
        if not self._can_attempt_shared_topology_shell(shell_model):
            return None
        shared_edges = self._compile_shared_edge_map(shell_model)
        sewing = BRepBuilderAPI_Sewing(self.tolerance)
        for face in shell_model.faces.values():
            occ_face = self._compile_face_from_shared_topology(face, shell_model, shared_edges)
            sewing.Add(occ_face)
        sewing.Perform()
        sewed_shape = sewing.SewedShape()
        explorer = TopExp_Explorer(sewed_shape, TopAbs_SHELL)
        if not explorer.More():
            return None
        shell_shape = topods.Shell(explorer.Current())
        fix_shell = ShapeFix_Shell(shell_shape)
        fix_shell.Perform()
        fixed_shell = fix_shell.Shell()
        if self._is_valid_shape(fixed_shell):
            return fixed_shell
        if self._is_valid_shape(shell_shape):
            return shell_shape
        return None

    @staticmethod
    def _internal_edge_endpoints(shell_model: ShellModel):
        endpoint_map = {}
        for edge_id, edge_model in shell_model.edges.items():
            u0, u1 = edge_model.curve3d.domain
            p0 = np.asarray(edge_model.curve3d.point(u0), dtype=float)
            p1 = np.asarray(edge_model.curve3d.point(u1), dtype=float)
            endpoint_map[str(edge_id)] = (p0, p1)
        return endpoint_map

    @staticmethod
    def _endpoint_pair_distance(a0, a1, b0, b1) -> float:
        direct = float(np.linalg.norm(a0 - b0) + np.linalg.norm(a1 - b1))
        crossed = float(np.linalg.norm(a0 - b1) + np.linalg.norm(a1 - b0))
        return min(direct, crossed)

    def _approximate_free_edge_ids(self, sewing, shell_model: ShellModel, limit: int = 16) -> List[str]:
        internal_endpoints = self._internal_edge_endpoints(shell_model)
        resolved = []
        free_count = min(int(sewing.NbFreeEdges()), max(int(limit), 0))
        for index in range(1, free_count + 1):
            occ_edge = sewing.FreeEdge(index)
            curve = BRepAdaptor_Curve(occ_edge)
            first = curve.FirstParameter()
            last = curve.LastParameter()
            p0 = curve.Value(first)
            p1 = curve.Value(last)
            a0 = np.asarray((p0.X(), p0.Y(), p0.Z()), dtype=float)
            a1 = np.asarray((p1.X(), p1.Y(), p1.Z()), dtype=float)
            best_id = None
            best_distance = None
            for edge_id, (b0, b1) in internal_endpoints.items():
                distance = self._endpoint_pair_distance(a0, a1, b0, b1)
                if best_distance is None or distance < best_distance:
                    best_id = edge_id
                    best_distance = distance
            if best_id is not None:
                resolved.append(best_id)
        deduped = []
        for edge_id in resolved:
            if edge_id not in deduped:
                deduped.append(edge_id)
        return deduped

    def compile_face(self, face: TopoFace, shell_model: Optional[ShellModel] = None) -> OccCompileResult:
        self._require_occ()
        surface = compile_surface(face.support_surface)
        warnings: List[str] = []
        if not face.outer_loop_id:
            builder = BRepBuilderAPI_MakeFace(surface, self.tolerance)
            return OccCompileResult(shape=builder.Face(), warnings=warnings)
        requires_outer_trim = self._face_requires_outer_trim(face)
        requires_parametric_outer_trim = self._face_requires_parametric_outer_trim(face)
        if not face.inner_loop_ids and not requires_outer_trim and not requires_parametric_outer_trim:
            builder = BRepBuilderAPI_MakeFace(surface, self.tolerance)
            return OccCompileResult(shape=builder.Face(), warnings=warnings)
        if shell_model is None:
            raise ValueError("shell_model is required for trimmed face compilation.")
        if self.attempt_trimmed_wires:
            try:
                trimmed_face = self._compile_trimmed_face(face, shell_model)
                if self._is_valid_shape(trimmed_face):
                    return OccCompileResult(shape=trimmed_face, warnings=warnings)
                warnings.append("Face %s experimental trimmed build is invalid by BRepCheck." % face.face_id)
            except Exception as exc:
                warnings.append("Face %s experimental trimmed build failed: %s" % (face.face_id, str(exc)))
        if not self.allow_untrimmed_fallback:
            raise NotImplementedError("Trimmed face compilation failed and fallback is disabled.")
        warnings.append(
            "Face %s contains trim loop %s; falling back to an untrimmed support surface."
            % (face.face_id, face.outer_loop_id)
        )
        builder = BRepBuilderAPI_MakeFace(surface, self.tolerance)
        return OccCompileResult(shape=builder.Face(), warnings=warnings)

    def compile_shell(
        self,
        shell_model: ShellModel,
        allow_open_shell: bool = False,
        allow_multiple_shells: bool = False,
        allow_face_compound_as_open_shell: bool = False,
    ) -> OccCompileResult:
        self._require_occ()
        sewing = BRepBuilderAPI_Sewing(self.tolerance)
        warnings: List[str] = []
        allow_open_shell = bool(allow_open_shell)
        allow_multiple_shells = bool(allow_multiple_shells)
        allow_face_compound_as_open_shell = bool(allow_face_compound_as_open_shell)
        for face in shell_model.faces.values():
            result = self.compile_face(face, shell_model=shell_model)
            sewing.Add(result.shape)
            warnings.extend(result.warnings)
        sewing.Perform()
        sewed_shape = sewing.SewedShape()
        shell_is_valid = self._is_valid_shape(sewed_shape)
        face_count = self._count_subshapes(sewed_shape, TopAbs_FACE)
        if int(sewing.NbFreeEdges()) > 0 and not allow_open_shell:
            warnings.append("Sewing left %d free edge(s)." % int(sewing.NbFreeEdges()))
            approximate_ids = self._approximate_free_edge_ids(sewing, shell_model)
            if approximate_ids:
                warnings.append(
                    "Approximate internal free-edge ids: %s." % ", ".join(approximate_ids)
                )
        if int(sewing.NbMultipleEdges()) > 0:
            warnings.append("Sewing produced %d multiple-edge section(s)." % int(sewing.NbMultipleEdges()))
        explorer = TopExp_Explorer(sewed_shape, TopAbs_SHELL)
        shell_count = 0
        first_shell = None
        while explorer.More():
            shell_count += 1
            if first_shell is None:
                first_shell = topods.Shell(explorer.Current())
            explorer.Next()
        if shell_count == 0 and allow_open_shell:
            try:
                rebuilt_shell = self._compile_open_shell_from_shared_topology(shell_model)
            except Exception as exc:
                rebuilt_shell = None
                warnings.append("Open-shell shared-topology rebuild failed: %s" % str(exc))
            if rebuilt_shell is not None:
                sewed_shape = rebuilt_shell
                shell_is_valid = self._is_valid_shape(sewed_shape)
                shell_count = 1
                first_shell = rebuilt_shell
        if shell_count == 0:
            open_face_compound_ok = (
                allow_face_compound_as_open_shell
                and allow_open_shell
                and shell_is_valid
                and face_count > 0
            )
            if not open_face_compound_ok:
                warnings.append("Sewing produced no shell.")
        elif shell_count > 1 and not allow_multiple_shells:
            warnings.append("Sewing produced %d shell(s)." % shell_count)
        if first_shell is not None:
            closed_status = int(BRepCheck_Shell(first_shell).Closed())
            if closed_status != 0 and not allow_open_shell:
                warnings.append("Shell closed check returned status %d." % closed_status)
            shell_analysis = ShapeAnalysis_Shell()
            shell_analysis.LoadShells(first_shell)
            has_free_edges = bool(shell_analysis.HasFreeEdges())
            has_bad_edges = bool(shell_analysis.HasBadEdges())
            has_connected_edges = bool(shell_analysis.HasConnectedEdges())
            if has_free_edges and not allow_open_shell:
                warnings.append("Shell analysis detected free edges.")
            if has_bad_edges:
                warnings.append("Shell analysis detected bad edges.")
            if has_connected_edges:
                warnings.append("Shell analysis detected connected-edge conflicts.")
            oriented_ok = bool(shell_analysis.CheckOrientedShells(first_shell, True))
            if (not oriented_ok) and ((not shell_is_valid) or ((not allow_open_shell) and has_free_edges) or has_bad_edges or has_connected_edges):
                warnings.append("Shell orientation analysis failed.")
        return OccCompileResult(shape=sewed_shape, warnings=warnings)

    def _promote_shell_to_solid(self, shell_shape):
        solid_builder = BRepBuilderAPI_MakeSolid(shell_shape)
        solid_shape = solid_builder.Solid()
        warnings: List[str] = []
        if self._is_valid_shape(solid_shape):
            return solid_shape, warnings
        try:
            if BRepLib.breplib_OrientClosedSolid(solid_shape) and self._is_valid_shape(solid_shape):
                warnings.append("Solid required breplib_OrientClosedSolid after MakeSolid.")
                return solid_shape, warnings
        except Exception as exc:
            warnings.append("Solid orientation pass failed: %s" % str(exc))
        fix_solid = ShapeFix_Solid()
        fix_solid.Init(solid_shape)
        fix_solid.Perform()
        fixed_shape = fix_solid.Shape()
        if int(fixed_shape.ShapeType()) == 2 and self._is_valid_shape(fixed_shape):
            warnings.append("Solid required ShapeFix_Solid after MakeSolid.")
            return fixed_shape, warnings
        if int(fixed_shape.ShapeType()) != 2:
            warnings.append(
                "ShapeFix_Solid returned shape type %d instead of SOLID; keeping original solid."
                % int(fixed_shape.ShapeType())
            )
        elif self._is_valid_shape(fixed_shape):
            warnings.append("Solid required ShapeFix_Solid after MakeSolid.")
            return fixed_shape, warnings
        if not self._is_valid_shape(solid_shape):
            warnings.append("Solid remains invalid after orientation/fix attempts.")
        return solid_shape, warnings

    def compile_shells_to_solids(self, shell_model: ShellModel) -> OccCompileResult:
        self._require_occ()
        shell_result = self.compile_shell(
            shell_model,
            allow_open_shell=False,
            allow_multiple_shells=True,
        )
        warnings = list(shell_result.warnings)
        explorer = TopExp_Explorer(shell_result.shape, TopAbs_SHELL)
        shells = []
        while explorer.More():
            shells.append(topods.Shell(explorer.Current()))
            explorer.Next()
        if not shells:
            raise RuntimeError("No valid shell was produced after sewing.")

        solids = []
        for shell_index, shell_shape in enumerate(shells, 1):
            solid_shape, solid_warnings = self._promote_shell_to_solid(shell_shape)
            warnings.extend(
                "Shell %d: %s" % (shell_index, warning)
                for warning in solid_warnings
            )
            if not self._is_valid_shape(solid_shape):
                raise RuntimeError("Shell %d could not be promoted to a valid solid." % shell_index)
            solids.append(solid_shape)

        if len(solids) == 1:
            return OccCompileResult(shape=solids[0], warnings=warnings)

        builder = BRep_Builder()
        compound = TopoDS_Compound()
        builder.MakeCompound(compound)
        for solid_shape in solids:
            builder.Add(compound, solid_shape)
        if not self._is_valid_shape(compound):
            warnings.append("Multi-solid compound is invalid by BRepCheck.")
        return OccCompileResult(shape=compound, warnings=warnings)

    def compile_solid(self, shell_model: ShellModel) -> OccCompileResult:
        self._require_occ()
        shell_result = self.compile_shell(shell_model)
        explorer = TopExp_Explorer(shell_result.shape, TopAbs_SHELL)
        if not explorer.More():
            raise RuntimeError("No valid shell was produced after sewing.")
        shell_shape = topods.Shell(explorer.Current())
        warnings = list(shell_result.warnings)
        solid_shape, solid_warnings = self._promote_shell_to_solid(shell_shape)
        warnings.extend(solid_warnings)
        return OccCompileResult(shape=solid_shape, warnings=warnings)
