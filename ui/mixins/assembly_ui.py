# -*- coding: utf-8 -*-
"""
文件用途：
- 装配 UI 混入层，管理叶身/叶根围带导入、组合预览、缓存写回和过渡边界预览。

核心函数说明（按流程）：
- `init_assembly_state()`：初始化装配状态与缓存路径。
- `combine_blade_root_shroud()`：执行组合预览并缓存结果。
- `preview_fillet_edges()`：显示截线/蓝线/橙线/引导线。
- `_resolve_surface_blend_span_axis()`：解析过渡展向轴。
"""
import os
import json

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QMessageBox, QHBoxLayout, QLabel, QDoubleSpinBox, QPushButton, QCheckBox

from OCC.Core.Quantity import Quantity_Color, Quantity_NOC_GOLD, Quantity_TOC_RGB, Quantity_NOC_YELLOW
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax3, gp_Pln
from OCC.Core.AIS import AIS_Shape
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge


from core.assembly_algo import (
    get_default_brep_cache_paths,
    build_brep_cache_path,
    read_brep,
    write_brep,
    extract_solids,
    extract_shells,
    build_compound,
    fuse_shapes,
    remove_intersections,
)
from core.algo import (
    CurvatureTransitionSurfaceBuilder,
    StructuredAssemblyBuilder,
    StructuredTransitionPlanner,
    StructuredTransitionShellBuilder,
    TransitionContinuityAnalyzer,
    TransitionCurvatureContinuityAnalyzer,
    build_structured_root_shape,
)
from core.model import TransitionDef
from core.occ import OccShapeCompiler, compile_curve3d



# 组合功能混入：BREP 缓存、导入与去交集组合
class AssemblyMixin:
    """装配与过渡边界预览相关 UI 行为集合。"""

    # 初始化组合功能的状态与缓存路径
    def init_assembly_state(self):
        # 记录默认缓存路径
        self.assembly_cache_paths = get_default_brep_cache_paths()
        # 记录导入与组合的形体引用
        self.assembly_blade_shape = None
        self.assembly_root_shape = None
        self.assembly_root_solids = []
        self.assembly_result_shapes = []
        self.assembly_combined_shape = None
        self.assembly_structured_context = None
        self.assembly_transition_context = None
        self.assembly_transition_patch_shell = None
        self.assembly_transition_shell_model = None
        self.assembly_transition_meta = {}
        self.assembly_blade_structured_model = None
        self.assembly_root_structured_model = None

    # 同步缓存路径到界面输入框
    def _sync_assembly_path_edits(self):
        # 将默认路径写入只读输入框
        if hasattr(self, "blade_brep_path_edit"):
            self.blade_brep_path_edit.setText(self.assembly_cache_paths["blade_body"])
        if hasattr(self, "root_brep_path_edit"):
            self.root_brep_path_edit.setText(self.assembly_cache_paths["root_shroud"])
        if hasattr(self, "assembly_brep_path_edit"):
            self.assembly_brep_path_edit.setText(self.assembly_cache_paths["assembly"])

    def _reset_structured_pipeline_state(self):
        self.assembly_structured_context = None
        self.assembly_transition_context = None
        self.assembly_transition_patch_shell = None
        self.assembly_transition_shell_model = None
        self.assembly_transition_meta = {}
        self.assembly_blade_structured_model = None
        self.assembly_root_structured_model = None

    def _restore_assembly_blade_structured_model(self, params=None):
        if not hasattr(self, "_restore_structured_blade_semantics"):
            return None
        structured_model = self._restore_structured_blade_semantics(
            params=params,
            rebuild_compatibility=False,
            refresh_sections=False,
        )
        if structured_model is not None:
            self.assembly_blade_structured_model = structured_model
        return structured_model

    def _restore_assembly_root_structured_model(self, root_params):
        if not isinstance(root_params, dict):
            return None
        try:
            install_angle = float(root_params.get("install_angle", 26.0))
            blade_count = int(round(float(root_params.get("blade_count", 136.0))))
            root_radius = float(root_params.get("root_radius", 433.7))
            normalized = dict(root_params)
            for key in ("install_angle", "blade_count", "root_radius", "_pipeline", "_structured"):
                normalized.pop(key, None)
            _, structured_model, _ = build_structured_root_shape(
                root_params=normalized,
                install_angle=install_angle,
                blade_count=blade_count,
                root_radius=root_radius,
                tolerance=1.0e-4,
                logger=self.log,
            )
            self.current_root_structured_model = structured_model
            self.assembly_root_structured_model = structured_model
            return structured_model
        except Exception as exc:
            self.log(f"恢复 structured 叶根/围带语义失败: {exc}")
            return None

    def _collect_root_params_for_structured_pipeline(self):
        params = {}
        if hasattr(self, "root_inputs"):
            for key, widget in self.root_inputs.items():
                try:
                    if hasattr(widget, "value"):
                        params[key] = widget.value()
                    elif hasattr(widget, "isChecked"):
                        params[key] = widget.isChecked()
                except Exception:
                    continue
        if params:
            return params
        root_path = self.assembly_cache_paths.get("root_shroud", "") if hasattr(self, "assembly_cache_paths") else ""
        if root_path and hasattr(self, "_load_params_sidecar"):
            sidecar = self._load_params_sidecar(root_path)
            if isinstance(sidecar, dict):
                return dict(sidecar)
        return {}

    def _collect_blade_params_for_structured_pipeline(self):
        params = {}
        try:
            if hasattr(self, "get_3d_params"):
                params = dict(self.get_3d_params() or {})
        except Exception:
            params = {}
        blade_path = self.assembly_cache_paths.get("blade_body", "") if hasattr(self, "assembly_cache_paths") else ""
        sidecar = None
        if blade_path and hasattr(self, "_load_params_sidecar"):
            sidecar = self._load_params_sidecar(blade_path)
        if isinstance(sidecar, dict):
            excel_path = sidecar.get("excel_path")
            if excel_path and os.path.exists(excel_path):
                self.excel_path = excel_path
                if hasattr(self, "excel_path_edit"):
                    self.excel_path_edit.setText(excel_path)
            for key in ("spacing", "stagger_index_a", "stagger_angle_a", "stagger_index_b", "stagger_angle_b", "axis_dist_a", "handedness"):
                if key not in params and key in sidecar:
                    params[key] = sidecar[key]
        return params

    def _resolve_surface_blend_span_axis(self):
        """Resolve span axis for blue-footprint offset; fallback to global +Z."""
        import math

        def _normalize_axis(axis):
            if axis is None:
                return None
            try:
                if isinstance(axis, dict):
                    axis = [axis.get("x"), axis.get("y"), axis.get("z")]
                if hasattr(axis, "__iter__"):
                    values = [float(v) for v in axis]
                else:
                    return None
                if len(values) != 3:
                    return None
                norm = math.sqrt(values[0] * values[0] + values[1] * values[1] + values[2] * values[2])
                if norm <= 1.0e-12:
                    return None
                return (values[0] / norm, values[1] / norm, values[2] / norm)
            except Exception:
                return None

        explicit_axis = _normalize_axis(getattr(self, "assembly_surface_blend_span_axis", None))
        if explicit_axis is not None:
            return explicit_axis

        blade_path = self.assembly_cache_paths.get("blade_body", "") if hasattr(self, "assembly_cache_paths") else ""
        if blade_path and hasattr(self, "_load_params_sidecar"):
            sidecar = self._load_params_sidecar(blade_path)
            if isinstance(sidecar, dict):
                for key in ("span_axis", "stack_axis", "stacking_axis"):
                    axis = _normalize_axis(sidecar.get(key))
                    if axis is not None:
                        return axis
                assembly_info = sidecar.get("assembly_info")
                if isinstance(assembly_info, dict):
                    for key in ("span_axis", "stack_axis", "stacking_axis"):
                        axis = _normalize_axis(assembly_info.get(key))
                        if axis is not None:
                            return axis

        return (0.0, 0.0, 1.0)

    def _load_structured_section_data(self):
        params_3d = self._collect_blade_params_for_structured_pipeline()
        if not getattr(self, "excel_path", ""):
            raise RuntimeError("Structured assembly requires the original Excel blade source.")
        if not hasattr(self, "_load_section_data"):
            raise RuntimeError("Structured assembly requires _load_section_data().")
        section_data = self._load_section_data(refresh=False)
        if not section_data:
            raise RuntimeError("Failed to restore blade section data from Excel.")
        return section_data, params_3d

    def _build_structured_assembly_context(self, tolerance=1.0e-4):
        section_data, params_3d = self._load_structured_section_data()
        root_params = self._collect_root_params_for_structured_pipeline()
        if not root_params:
            raise RuntimeError("Structured assembly requires root/shroud parameters.")
        section_count = len(section_data)
        if section_count <= 0:
            raise RuntimeError("No blade sections are available for structured assembly.")
        if hasattr(self, "_resolve_stagger_indices"):
            idx_a, idx_b = self._resolve_stagger_indices(params_3d, section_count)
        else:
            idx_a, idx_b = 0, max(section_count - 1, 0)
        builder = StructuredAssemblyBuilder.from_legacy_inputs(
            section_data=section_data,
            root_params=root_params,
            spacing=float(params_3d.get("spacing", 1.0)),
            stagger_a=(idx_a, float(params_3d.get("stagger_angle_a", 0.0))),
            stagger_b=(idx_b, float(params_3d.get("stagger_angle_b", 0.0))),
            handedness=str(params_3d.get("handedness", "right")),
            axis_dist_a=float(params_3d.get("axis_dist_a", 0.0)),
            section_sample_count=16,
            arc_sample_count=6,
            exact_grid=True,
            assembly_id="ui_structured_assembly",
            blade_logger=getattr(self, "log", None),
            root_logger=getattr(self, "log", None),
        )
        context = builder.build()
        self.assembly_structured_context = context
        return context, params_3d, root_params

    @staticmethod
    def _structured_edge_curve(transition_context, edge_id):
        edge_id = str(edge_id)
        for shell in (
            transition_context.seed_shell,
            transition_context.assembly_context.blade_model.shell_model,
            transition_context.assembly_context.root_model.shell_model,
        ):
            if edge_id in shell.edges:
                return shell.edges[edge_id].curve3d, shell.edges[edge_id]
        raise KeyError("Structured preview edge not found: %s" % edge_id)

    @staticmethod
    def _curve_shape_for_preview(curve3d):
        return BRepBuilderAPI_MakeEdge(compile_curve3d(curve3d)).Edge()

    def _build_structured_transition_result(self, radius, tolerance):
        context, params_3d, root_params = self._build_structured_assembly_context(tolerance=tolerance)
        transition_def = TransitionDef(base_offset=float(radius), tolerance=float(tolerance))
        transition_context = StructuredTransitionPlanner(transition_def).build_from_assembly_context(context)
        patch_shell = CurvatureTransitionSurfaceBuilder(
            tangent_scale=0.35,
            curvature_scale=1.0,
            curvature_limit_ratio=0.75,
        ).build(transition_context)
        shell_model = StructuredTransitionShellBuilder().build(transition_context, patch_shell)
        continuity_rows = TransitionContinuityAnalyzer().analyze(transition_context, patch_shell)
        curvature_rows = TransitionCurvatureContinuityAnalyzer().analyze(transition_context, patch_shell)
        angle_map = {row.face_id: row for row in continuity_rows}
        curvature_map = {row.face_id: row for row in curvature_rows}
        compiler = OccShapeCompiler(tolerance=float(tolerance))
        shell_result = compiler.compile_shell(shell_model)
        compile_result = shell_result
        shape_kind = "shell"
        try:
            solid_result = compiler.compile_solid(shell_model)
            if int(solid_result.shape.ShapeType()) == 2 and not solid_result.warnings:
                compile_result = solid_result
                shape_kind = "solid"
        except Exception:
            solid_result = None

        self.assembly_transition_context = transition_context
        self.assembly_transition_patch_shell = patch_shell
        self.assembly_transition_shell_model = shell_model

        meta = {
            "pipeline": "structured_curvature_transition_%s" % shape_kind,
            "shape_kind": shape_kind,
            "interface_count": len(transition_context.plans),
            "shell_face_count": len(shell_model.faces),
            "shell_edge_count": len(shell_model.edges),
            "shell_loop_count": len(shell_model.loops),
            "edge_usage_issue_count": len(shell_model.edge_usage_issues()),
            "occ_warning_count": len(compile_result.warnings),
            "occ_warnings": list(compile_result.warnings),
            "shell_occ_warning_count": len(shell_result.warnings),
            "shell_occ_warnings": list(shell_result.warnings),
            "source": {
                "section_count": len(context.blade_model.section_records),
                "spacing": float(params_3d.get("spacing", 0.0)),
                "root_param_count": len(root_params),
            },
            "interfaces": [],
        }
        for interface_name, plan in transition_context.plans.items():
            interface_meta = {
                "interface_id": interface_name,
                "label": interface_name.upper(),
                "segments": [],
            }
            for patch_spec in plan.patch_specs:
                face_id = "face.transition_curvature.%s.%s" % (interface_name, patch_spec.role.lower())
                angle_row = angle_map.get(face_id)
                curvature_row = curvature_map.get(face_id)
                interface_meta["segments"].append(
                    {
                        "segment": patch_spec.role,
                        "blade_continuity": patch_spec.continuity.get("upper"),
                        "root_continuity": patch_spec.continuity.get("lower"),
                        "guide_continuity": patch_spec.continuity.get("guide"),
                        "upper_angle_max_deg": getattr(angle_row, "upper_angle_max_deg", None),
                        "lower_angle_max_deg": getattr(angle_row, "lower_angle_max_deg", None),
                        "upper_curvature_max_abs": getattr(curvature_row, "upper_normal_curvature_max_abs", None),
                        "lower_curvature_max_abs": getattr(curvature_row, "lower_normal_curvature_max_abs", None),
                    }
                )
            meta["interfaces"].append(interface_meta)
        self.assembly_transition_meta = meta
        return compile_result.shape, meta

    def _build_structured_transition_preview_items(self, radius, tolerance):
        context, _, _ = self._build_structured_assembly_context(tolerance=tolerance)
        transition_def = TransitionDef(base_offset=float(radius), tolerance=float(tolerance))
        transition_context = StructuredTransitionPlanner(transition_def).build_from_assembly_context(context)
        self.assembly_transition_context = transition_context

        preview_items = []
        edge_seen = set()
        guide_seen = set()
        for interface_name, plan in transition_context.plans.items():
            for patch_spec in plan.patch_specs:
                if patch_spec.upper_edge_id not in edge_seen:
                    curve, _ = self._structured_edge_curve(transition_context, patch_spec.upper_edge_id)
                    preview_items.append(
                        {
                            "shape": self._curve_shape_for_preview(curve),
                            "color": (0.95, 0.70, 0.20),
                            "width": 2.5,
                            "label": "%s %s upper" % (interface_name, patch_spec.role),
                        }
                    )
                    edge_seen.add(patch_spec.upper_edge_id)
                if patch_spec.lower_edge_id not in edge_seen:
                    curve, _ = self._structured_edge_curve(transition_context, patch_spec.lower_edge_id)
                    preview_items.append(
                        {
                            "shape": self._curve_shape_for_preview(curve),
                            "color": (0.15, 0.75, 0.95),
                            "width": 2.5,
                            "label": "%s %s lower" % (interface_name, patch_spec.role),
                        }
                    )
                    edge_seen.add(patch_spec.lower_edge_id)
                for guide_edge_id in patch_spec.guide_edge_ids:
                    curve, edge_model = self._structured_edge_curve(transition_context, guide_edge_id)
                    guide_key = tuple(sorted((edge_model.start_vertex_id, edge_model.end_vertex_id)))
                    if guide_key in guide_seen:
                        continue
                    preview_items.append(
                        {
                            "shape": self._curve_shape_for_preview(curve),
                            "color": (0.95, 0.25, 0.25),
                            "width": 2.0,
                            "label": "%s guide" % interface_name,
                        }
                    )
                    guide_seen.add(guide_key)
        return preview_items

    # 在组合装配界面创建倒圆角输入与按钮
    def build_assembly_fillet_controls(self, layout, child_font):
        # 过渡圆角输入
        fillet_row = QHBoxLayout()
        fillet_label = QLabel("过渡圆角 (mm):")
        fillet_label.setStyleSheet(self.styles["label"])
        fillet_label.setFont(child_font)
        self.assembly_fillet_spin = QDoubleSpinBox()
        self.assembly_fillet_spin.setRange(0.0, 1000.0)
        self.assembly_fillet_spin.setDecimals(3)
        self.assembly_fillet_spin.setSingleStep(0.1)
        self.assembly_fillet_spin.setValue(0.0)
        self.assembly_fillet_spin.setStyleSheet(self.styles["input"])
        self.assembly_fillet_spin.setFont(child_font)
        if hasattr(self, '_disable_spinbox_wheel'):
            self._disable_spinbox_wheel(self.assembly_fillet_spin)
        self.assembly_fillet_spin.setToolTip("叶根/围带与叶身连接处过渡圆角半径，0 表示不倒角。")
        fillet_row.addWidget(fillet_label)
        fillet_row.addWidget(self.assembly_fillet_spin)
        layout.addLayout(fillet_row)

        tol_row = QHBoxLayout()
        tol_label = QLabel("Blend 容差:")
        tol_label.setStyleSheet(self.styles["label"])
        tol_label.setFont(child_font)
        self.assembly_blend_tolerance_spin = QDoubleSpinBox()
        self.assembly_blend_tolerance_spin.setRange(0.000001, 1.0)
        self.assembly_blend_tolerance_spin.setDecimals(6)
        self.assembly_blend_tolerance_spin.setSingleStep(0.0001)
        self.assembly_blend_tolerance_spin.setValue(0.0001)
        self.assembly_blend_tolerance_spin.setStyleSheet(self.styles["input"])
        self.assembly_blend_tolerance_spin.setFont(child_font)
        if hasattr(self, '_disable_spinbox_wheel'):
            self._disable_spinbox_wheel(self.assembly_blend_tolerance_spin)
        self.assembly_blend_tolerance_spin.setToolTip("NURBS 裁剪、Filling 与 Sewing 的几何容差")
        tol_row.addWidget(tol_label)
        tol_row.addWidget(self.assembly_blend_tolerance_spin)
        layout.addLayout(tol_row)

        energy_row = QHBoxLayout()
        self.assembly_energy_patch_checkbox = QCheckBox("启用圆弧导引补面")
        self.assembly_energy_patch_checkbox.setChecked(True)
        self.assembly_energy_patch_checkbox.setStyleSheet(self.styles["label"])
        self.assembly_energy_patch_checkbox.setFont(child_font)
        self.assembly_energy_patch_checkbox.setToolTip(
            "默认启用圆弧导引补面流程；取消勾选可退回默认补面。"
        )
        energy_row.addWidget(self.assembly_energy_patch_checkbox)
        energy_row.addStretch(1)
        layout.addLayout(energy_row)

        # 手动选边按钮（已禁用 - OCC 选边 API 不稳定会导致崩溃）
        # self.pick_fillet_edge_btn = QPushButton("开始选边")
        # self.pick_fillet_edge_btn.setCursor(Qt.PointingHandCursor)
        # self.pick_fillet_edge_btn.setStyleSheet(self.styles["btn_std"])
        # self.pick_fillet_edge_btn.clicked.connect(self.start_manual_edge_pick)
        # layout.addWidget(self.pick_fillet_edge_btn)

        # 清空选择按钮（已禁用）
        # self.clear_fillet_edge_btn = QPushButton("清空边选择")
        # self.clear_fillet_edge_btn.setCursor(Qt.PointingHandCursor)
        # self.clear_fillet_edge_btn.setStyleSheet(self.styles["btn_std"])
        # self.clear_fillet_edge_btn.clicked.connect(self.clear_manual_edge_selection)
        # layout.addWidget(self.clear_fillet_edge_btn)

        # 淡蓝色按钮样式
        btn_light_blue = """
            QPushButton {
                background-color: #5dade2;
                color: white;
                border: none;
                border-radius: 4px;
                padding: 8px;
                font-weight: bold;
                font-size: 10pt;
            }
            QPushButton:hover { background-color: #85c1e9; }
            QPushButton:pressed { background-color: #3498db; }
        """
        
        # 预览过渡边界按钮
        self.preview_fillet_edges_btn = QPushButton("预览过渡边界")
        self.preview_fillet_edges_btn.setCursor(Qt.PointingHandCursor)
        self.preview_fillet_edges_btn.setMinimumHeight(38)
        self.preview_fillet_edges_btn.setStyleSheet(btn_light_blue)
        self.preview_fillet_edges_btn.clicked.connect(self.preview_fillet_edges)
        layout.addWidget(self.preview_fillet_edges_btn)

        # 曲面过渡操作按钮
        self.apply_fillet_btn = QPushButton("应用曲面过渡")
        self.apply_fillet_btn.setCursor(Qt.PointingHandCursor)
        self.apply_fillet_btn.setMinimumHeight(38)
        self.apply_fillet_btn.setStyleSheet(btn_light_blue)
        self.apply_fillet_btn.clicked.connect(self.apply_assembly_fillet)
        layout.addWidget(self.apply_fillet_btn)

        # 橙色按钮样式（用于实体化操作）
        btn_orange = """
            QPushButton {
                background-color: #e67e22;
                color: white;
                border: none;
                border-radius: 4px;
                padding: 8px;
                font-weight: bold;
                font-size: 10pt;
            }
            QPushButton:hover { background-color: #f0a04b; }
            QPushButton:pressed { background-color: #d35400; }
        """

        # 转为实体按钮
        self.make_solid_btn = QPushButton("转为实体 (Shell → Solid)")
        self.make_solid_btn.setCursor(Qt.PointingHandCursor)
        self.make_solid_btn.setMinimumHeight(38)
        self.make_solid_btn.setStyleSheet(btn_orange)
        self.make_solid_btn.setToolTip(
            "将当前曲面过渡结果（Shell）转换为实体（Solid），"
            "可在导出 STEP 之前预览实体化效果。"
        )
        self.make_solid_btn.clicked.connect(self._make_assembly_solid)
        layout.addWidget(self.make_solid_btn)

    # 生成下一次缓存路径并同步到状态
    def _next_cache_path(self, cache_key):
        if not hasattr(self, "assembly_cache_paths"):
            return None
        path = build_brep_cache_path(cache_key)
        self.assembly_cache_paths[cache_key] = path
        return path

    def _make_assembly_solid(self):
        """将当前 assembly_combined_shape 转换为真正的封闭实体（填充所有间隙）。

        流程：
        1. 提取所有面，多容差缝合
        2. 找到残留自由边环（LE/TE 等间隙）
        3. 对每个自由边环用 BRepFill_Filling 构建补面，物理封闭间隙
        4. 将补面加入面集后重新缝合
        5. 转为实体 (BRepBuilderAPI_MakeSolid)
        """
        shape = getattr(self, "assembly_combined_shape", None)
        if shape is None:
            QMessageBox.information(self, "提示", "请先执行曲面过渡，再转为实体。")
            return

        from OCC.Core.TopAbs import TopAbs_SOLID, TopAbs_SHELL, TopAbs_EDGE, TopAbs_FACE
        from OCC.Core.TopExp import TopExp_Explorer, topexp_MapShapesAndAncestors
        from OCC.Core.TopoDS import topods
        from OCC.Core.BRepBuilderAPI import (
            BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing,
            BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire,
        )
        from OCC.Core.BRepLib import breplib_OrientClosedSolid, breplib_SameParameter
        from OCC.Core.BRepTools import breptools_Clean
        from OCC.Core.BRepCheck import BRepCheck_Analyzer
        from OCC.Core.ShapeFix import ShapeFix_Shell, ShapeFix_Solid
        from OCC.Core.BRepMesh import BRepMesh_IncrementalMesh
        from OCC.Core.BRepGProp import brepgprop_SurfaceProperties, brepgprop_VolumeProperties
        from OCC.Core.GProp import GProp_GProps
        from OCC.Core.TopTools import (
            TopTools_IndexedDataMapOfShapeListOfShape,
            TopTools_ListIteratorOfListOfShape,
        )
        from OCC.Core.BRepFill import BRepFill_Filling
        from OCC.Core.GeomAbs import GeomAbs_C0
        from core.algo.fillet_algo import (
            _sb_extract_faces, _sb_is_null,
            _sb_count_topological_free_edges,
            _sb_chain_edges,
            _sb_indexed_map_extent,
        )

        # Already a strict closed solid -> no conversion needed.
        try:
            if int(shape.ShapeType()) == int(TopAbs_SOLID):
                current_free = int(_sb_count_topological_free_edges(shape))
                current_valid = bool(BRepCheck_Analyzer(shape).IsValid())
                if current_free == 0 and current_valid and False:
                    self.log("转为实体：当前模型已经是有效闭合 Solid（free_edges=0）。")
                    QMessageBox.information(self, "提示", "当前模型已经是有效闭合实体。")
                    return
        except Exception:
            pass

        # ── 辅助函数 ────────────────────────────────────────────────

        def _collect_free_edges(sewed_shape):
            """从缝合后的形体中收集自由边（只被1个面共享的边）。"""
            efm = TopTools_IndexedDataMapOfShapeListOfShape()
            topexp_MapShapesAndAncestors(sewed_shape, TopAbs_EDGE, TopAbs_FACE, efm)
            free_edges = []
            for idx in range(1, _sb_indexed_map_extent(efm) + 1):
                fc = 0
                it = TopTools_ListIteratorOfListOfShape(efm.FindFromIndex(idx))
                while it.More():
                    fc += 1
                    it.Next()
                if fc == 1:
                    try:
                        free_edges.append(topods.Edge(efm.FindKey(idx)))
                    except Exception:
                        pass
            return free_edges

        def _solid_quality(solid_shape):
            """Strict solid quality gate used by manual solidify/export path."""
            quality = {
                "shape_type": -1,
                "shell_count": 0,
                "free_edges": -1,
                "non_manifold_edges": -1,
                "valid": False,
                "strict": False,
            }
            try:
                quality["shape_type"] = int(solid_shape.ShapeType())
            except Exception:
                return quality
            if quality["shape_type"] != int(TopAbs_SOLID):
                return quality

            try:
                exp_shell = TopExp_Explorer(solid_shape, TopAbs_SHELL)
                while exp_shell.More():
                    quality["shell_count"] += 1
                    exp_shell.Next()
            except Exception:
                quality["shell_count"] = 0

            try:
                efm = TopTools_IndexedDataMapOfShapeListOfShape()
                topexp_MapShapesAndAncestors(solid_shape, TopAbs_EDGE, TopAbs_FACE, efm)
                free_cnt = 0
                non_manifold_cnt = 0
                for idx in range(1, _sb_indexed_map_extent(efm) + 1):
                    face_cnt = 0
                    it = TopTools_ListIteratorOfListOfShape(efm.FindFromIndex(idx))
                    while it.More():
                        face_cnt += 1
                        it.Next()
                    if face_cnt == 1:
                        free_cnt += 1
                    elif face_cnt > 2:
                        non_manifold_cnt += 1
                quality["free_edges"] = int(free_cnt)
                quality["non_manifold_edges"] = int(non_manifold_cnt)
            except Exception:
                quality["free_edges"] = -1
                quality["non_manifold_edges"] = -1

            try:
                quality["valid"] = bool(BRepCheck_Analyzer(solid_shape).IsValid())
            except Exception:
                quality["valid"] = False

            quality["strict"] = bool(
                quality["shape_type"] == int(TopAbs_SOLID)
                and quality["shell_count"] == 1
                and quality["free_edges"] == 0
                and quality["non_manifold_edges"] == 0
                and quality["valid"]
            )
            return quality

        def _solid_mass_and_min_face_area(solid_shape):
            """Return (volume_mass, min_face_area)."""
            vol_mass = -1.0
            min_face_area = -1.0
            try:
                vol_props = GProp_GProps()
                brepgprop_VolumeProperties(solid_shape, vol_props)
                vol_mass = float(vol_props.Mass())
            except Exception:
                vol_mass = -1.0

            try:
                min_area = None
                for face in _sb_extract_faces(solid_shape):
                    s_props = GProp_GProps()
                    brepgprop_SurfaceProperties(face, s_props)
                    area = float(abs(s_props.Mass()))
                    if min_area is None or area < min_area:
                        min_area = area
                if min_area is not None:
                    min_face_area = float(min_area)
            except Exception:
                min_face_area = -1.0
            return vol_mass, min_face_area

        def _postprocess_solid_visual(solid_shape):
            """
            Solid post-process for robust shading/export:
            - enforce orientation
            - enforce SameParameter
            - clean/rebuild triangulation
            """
            if solid_shape is None or _sb_is_null(solid_shape):
                return solid_shape
            try:
                breplib_OrientClosedSolid(solid_shape)
            except Exception:
                pass
            try:
                breplib_SameParameter(solid_shape, 1.0e-5, True)
            except Exception:
                pass
            try:
                breptools_Clean(solid_shape)
            except Exception:
                pass
            try:
                mesher = BRepMesh_IncrementalMesh(solid_shape, 0.15, False, 0.35, True)
                mesher.Perform()
            except Exception:
                pass
            return solid_shape

        def _fill_loop(loop_edges, fill_tol=1e-3):
            """用 BRepFill_Filling 对一组首尾相连的自由边构建补面。"""
            filler = BRepFill_Filling()
            for edge in loop_edges:
                try:
                    filler.Add(edge, GeomAbs_C0)
                except Exception:
                    pass
            try:
                filler.Build()
            except Exception:
                return None
            if not filler.IsDone():
                return None
            try:
                face = filler.Face()
                return face if not _sb_is_null(face) else None
            except Exception:
                return None

        def _sew_faces(faces, tol):
            """缝合一组面，返回 (sewed_shape, sewing_obj)。"""
            sewing = BRepBuilderAPI_Sewing(tol)
            if tol > 0.05:
                try:
                    sewing.SetMinTolerance(1e-4)
                except Exception:
                    pass
            for face in faces:
                sewing.Add(face)
            sewing.Perform()
            return sewing.SewedShape(), sewing

        def _extract_largest_shell(sewed_shape):
            """提取面数最多的 shell。"""
            shells = []
            exp = TopExp_Explorer(sewed_shape, TopAbs_SHELL)
            while exp.More():
                try:
                    shells.append(topods.Shell(exp.Current()))
                except Exception:
                    pass
                exp.Next()
            if not shells:
                return None
            return max(shells, key=lambda s: len(_sb_extract_faces(s)))

        def _shell_to_solid(shell):
            """Shell → Solid，尝试修复朝向和 ShapeFix。"""
            # 修复朝向
            try:
                fix = ShapeFix_Shell(shell)
                fix.FixFaceOrientation(shell, True, False)
                fix.Perform()
                fixed = fix.Shell()
                if not _sb_is_null(fixed):
                    shell = fixed
            except Exception:
                pass
            maker = BRepBuilderAPI_MakeSolid(shell)
            solid = maker.Solid() if hasattr(maker, "Solid") else maker.Shape()
            if _sb_is_null(solid) or int(solid.ShapeType()) != int(TopAbs_SOLID):
                return None
            try:
                breplib_OrientClosedSolid(solid)
            except Exception:
                pass
            # ShapeFix_Solid 再修复一轮
            try:
                sf = ShapeFix_Solid()
                sf.Init(solid)
                sf.Perform()
                fixed = sf.Solid()
                if not _sb_is_null(fixed) and int(fixed.ShapeType()) == int(TopAbs_SOLID):
                    try:
                        breplib_OrientClosedSolid(fixed)
                    except Exception:
                        pass
                    solid = fixed
            except Exception:
                pass
            return solid

        # ── 主流程 ───────────────────────────────────────────────────

        shape_type = int(shape.ShapeType())
        self.log(f"当前形体类型: {shape_type} (2=Solid, 3=Shell, 4=Face, 6=Compound)")

        self.log("开始实体化：提取所有面...")
        all_faces = _sb_extract_faces(shape)
        face_count = len(all_faces)
        self.log(f"提取到 {face_count} 个面")
        if face_count < 4:
            QMessageBox.warning(self, "错误", f"面数不足 ({face_count})，无法转为实体。")
            return

        # ── 阶段 1：逐级提高容差缝合，尝试无补面直接成实体 ─────────────
        best_solid = None
        best_free_count = 9999
        best_tol_used = None
        base_sewed = None      # 保存最佳缝合结果（自由边最少）供阶段2使用
        base_sew_tol = None

        for sew_tol in (1e-4, 1e-3, 0.01, 0.05, 0.1, 0.2, 0.5, 1.0):
            sewed, sewing = _sew_faces(all_faces, sew_tol)
            sew_free = int(sewing.NbFreeEdges()) if hasattr(sewing, "NbFreeEdges") else -1
            self.log(f"  [阶段1] 容差={sew_tol:.4g}: sewing_free_edges={sew_free}")
            if _sb_is_null(sewed):
                continue

            topo_free = _sb_count_topological_free_edges(sewed)
            # 保存自由边最少的缝合结果供阶段2使用
            if topo_free >= 0 and topo_free < best_free_count:
                best_free_count = topo_free
                base_sewed = sewed
                base_sew_tol = sew_tol

            if topo_free == 0:
                # 缝合后无自由边，直接尝试成实体
                shell = _extract_largest_shell(sewed)
                if shell is not None:
                    solid = _shell_to_solid(shell)
                    if solid is not None:
                        solid_q = _solid_quality(solid)
                        if solid_q.get("strict"):
                            best_solid = solid
                            best_tol_used = sew_tol
                            self.log(
                                f"  ✓ [阶段1] 严格实体化成功 (tol={sew_tol:.4g}, "
                                f"shells={solid_q['shell_count']}, free={solid_q['free_edges']}, "
                                f"non_manifold={solid_q['non_manifold_edges']})"
                            )
                            break
            # sew_free == 0 但 topo_free > 0 的情况下也继续

        if best_solid is not None:
            # 阶段1成功
            pass
        else:
            # ── 阶段 2：检测自由边环 → 构建补面 → 重新缝合 → 成实体 ──
            self.log(f"  [阶段2] 阶段1未能完全闭合，最优缝合自由边={best_free_count}，开始填补间隙...")

            if base_sewed is None:
                # 回退：重新以最大容差缝合
                base_sewed, _ = _sew_faces(all_faces, 1.0)
                if _sb_is_null(base_sewed):
                    QMessageBox.warning(self, "实体化失败", "缝合结果为空，无法继续。")
                    return

            # 收集自由边并按链分组
            free_edges = _collect_free_edges(base_sewed)
            self.log(f"  [阶段2] 自由边数量: {len(free_edges)}")

            cap_faces = []
            if free_edges:
                chain_tol = max(base_sew_tol * 5.0, 0.05) if base_sew_tol else 0.1
                loops = _sb_chain_edges(free_edges, chain_tol)
                self.log(f"  [阶段2] 检测到 {len(loops)} 个自由边环")

                for i, loop in enumerate(loops):
                    loop_len = len(loop)
                    # 跳过太短（<3条边）的退化环
                    if loop_len < 2:
                        self.log(f"    环 {i+1}: {loop_len} 条边，太短跳过")
                        continue
                    cap = _fill_loop(loop)
                    if cap is not None:
                        cap_faces.append(cap)
                        self.log(f"    环 {i+1}: {loop_len} 条边 → 补面构建成功")
                    else:
                        self.log(f"    环 {i+1}: {loop_len} 条边 → 补面构建失败，跳过")

            self.log(f"  [阶段2] 共构建 {len(cap_faces)} 个补面")

            # 将补面加入面集后重新缝合
            augmented_faces = all_faces + cap_faces
            self.log(f"  [阶段2] 增强面集: {len(augmented_faces)} 面（原 {face_count} + 补 {len(cap_faces)}）")

            for sew_tol in (0.01, 0.05, 0.1, 0.2, 0.5, 1.0):
                sewed2, sewing2 = _sew_faces(augmented_faces, sew_tol)
                sew_free2 = int(sewing2.NbFreeEdges()) if hasattr(sewing2, "NbFreeEdges") else -1
                if _sb_is_null(sewed2):
                    continue
                topo_free2 = _sb_count_topological_free_edges(sewed2)
                self.log(f"  [阶段2] 重缝容差={sew_tol:.4g}: sewing_free={sew_free2}, topo_free={topo_free2}")

                shell2 = _extract_largest_shell(sewed2)
                if shell2 is None:
                    continue
                solid2 = _shell_to_solid(shell2)
                if solid2 is None:
                    continue
                solid_q2 = _solid_quality(solid2)
                if solid_q2.get("strict"):
                    best_solid = solid2
                    best_tol_used = sew_tol
                    self.log(
                        f"  ✓ [阶段2] 严格实体化成功 (tol={sew_tol:.4g}, "
                        f"shells={solid_q2['shell_count']}, free={solid_q2['free_edges']}, "
                        f"non_manifold={solid_q2['non_manifold_edges']})"
                    )
                    break
                # 非严格候选仅作诊断保留
                if best_solid is None or int(solid_q2.get("free_edges", 9999)) < best_free_count:
                    best_solid = solid2
                    best_free_count = int(solid_q2.get("free_edges", 9999))
                    best_tol_used = sew_tol

        # ── 输出结果 ─────────────────────────────────────────────────

        if best_solid is not None:
            solid_faces = len(_sb_extract_faces(best_solid))
            best_solid = _postprocess_solid_visual(best_solid)
            best_q = _solid_quality(best_solid)
            vol_mass, min_face_area = _solid_mass_and_min_face_area(best_solid)
            self.log(
                f"实体化完成候选: tol={best_tol_used:.4g}, 面数={solid_faces}, "
                f"shells={best_q['shell_count']}, free={best_q['free_edges']}, "
                f"non_manifold={best_q['non_manifold_edges']}, valid={best_q['valid']}, "
                f"strict={best_q['strict']}, volume={vol_mass:.6f}, min_face_area={min_face_area:.6f}"
            )

            # 仅接受“严格实心体”，否则保持原模型不替换，便于用户直接判断是否成功。
            if not bool(best_q.get("strict")):
                self.log("转为实体失败：候选结果不是严格闭合有效 Solid，当前模型保持不变。")
                QMessageBox.warning(
                    self,
                    "实体化失败",
                    f"未得到可制造的实心体。\n"
                    f"shells={best_q['shell_count']}, free={best_q['free_edges']}, "
                    f"non_manifold={best_q['non_manifold_edges']}, valid={best_q['valid']}, "
                    f"tol={best_tol_used:.4g} mm\n"
                    "请先修复过渡补面/缝合质量后再重试。",
                )
                return

            self.assembly_combined_shape = best_solid
            if hasattr(self, "_refresh_assembly_display"):
                self._refresh_assembly_display(show_result=True)

            # 成功后回写 assembly 缓存，便于后续导出直接复用
            try:
                result_path = self._next_cache_path("assembly") if hasattr(self, "_next_cache_path") else None
                if result_path:
                    ok = write_brep(best_solid, result_path)
                    if ok:
                        self.log(f"实体化成功，已缓存: {result_path}")
                        if hasattr(self, "_sync_assembly_path_edits"):
                            self._sync_assembly_path_edits()
                    else:
                        self.log("实体化成功，但 assembly 缓存写入失败。")
            except Exception as cache_exc:
                self.log(f"实体化缓存异常: {cache_exc}")

            QMessageBox.information(
                self, "实体化成功",
                f"实体化完成，形体已完全封闭（无缝隙）。\n"
                f"面数: {solid_faces}\n容差: {best_tol_used:.4g} mm",
            )
        else:
            self.log("实体化失败：所有方法均无法生成有效实体。")
            QMessageBox.warning(
                self, "实体化失败",
                "无法生成有效实体。\n建议重新执行曲面过渡后再试。",
            )


    def _save_params_sidecar(self, brep_path, data_dict):
        """保存参数到同名 JSON 文件"""
        try:
            json_path = brep_path + ".json"
            with open(json_path, 'w', encoding='utf-8') as f:
                json.dump(data_dict, f, indent=2, ensure_ascii=False)
        except Exception as e:
            self.log(f"参数保存失败: {e}")

    def _load_params_sidecar(self, brep_path):
        """从同名 JSON 文件加载参数"""
        json_path = brep_path + ".json"
        if not os.path.exists(json_path):
            return None
        try:
            with open(json_path, 'r', encoding='utf-8') as f:
                return json.load(f)
        except Exception as e:
            self.log(f"参数加载失败: {e}")
            return None

    # 缓存叶身 BREP
    def cache_blade_brep(self, shape):
        # 防御性检查
        if shape is None or not hasattr(self, "assembly_cache_paths"):
            return
        brep_path = self._next_cache_path("blade_body")
        if not brep_path:
            return
        try:
            # 写出 BREP 文件
            ok = write_brep(shape, brep_path)
            if ok:
                self.log(f"叶身 BREP 已缓存: {brep_path}")
                # --- 保存设计参数 ---
                if hasattr(self, "get_3d_params"):
                    try:
                        params = self.get_3d_params() # 获取当前 UI 参数
                        params['excel_path'] = getattr(self, 'excel_path', '') # 保存 Excel 路径
                        params["_pipeline"] = getattr(self, "current_shape_pipeline", "")
                        structured_model = getattr(self, "current_structured_blade_model", None)
                        if structured_model is not None:
                            params["_structured"] = structured_model.to_semantic_snapshot()
                        self._save_params_sidecar(brep_path, params)
                    except Exception as e:
                        self.log(f"参数备份失败: {e}")
            else:
                self.log("叶身 BREP 缓存失败，请检查路径权限。")
        except Exception as exc:
            self.log(f"叶身 BREP 缓存失败: {exc}")
        # 更新 UI 路径显示
        self._sync_assembly_path_edits()

    # 缓存叶根/围带 BREP
    def cache_root_brep(self, shape):
        # 防御性检查
        if shape is None or not hasattr(self, "assembly_cache_paths"):
            return
        brep_path = self._next_cache_path("root_shroud")
        if not brep_path:
            return
        try:
            # 写出 BREP 文件
            ok = write_brep(shape, brep_path)
            if ok:
                self.log(f"叶根/围带 BREP 已缓存: {brep_path}")
                # --- 保存叶根参数 ---
                # 遍历 root_inputs 并保存值
                if hasattr(self, "root_inputs"):
                    try:
                        root_params = {}
                        for k, w in self.root_inputs.items():
                             if hasattr(w, "value"):
                                 root_params[k] = w.value()
                             elif hasattr(w, "isChecked"):
                                 root_params[k] = w.isChecked()
                        root_params["_pipeline"] = getattr(self, "current_root_pipeline", "")
                        structured_model = getattr(self, "current_root_structured_model", None)
                        if structured_model is not None:
                            root_params["_structured"] = structured_model.to_semantic_snapshot()
                        self._save_params_sidecar(brep_path, root_params)
                    except Exception as e:
                        self.log(f"叶根参数备份失败: {e}")
            else:
                self.log("叶根/围带 BREP 缓存失败，请检查路径权限。")
        except Exception as exc:
            self.log(f"叶根/围带 BREP 缓存失败: {exc}")
        # 更新 UI 路径显示
        self._sync_assembly_path_edits()

    # 导入叶身 BREP（来自自动缓存）
    def import_blade_brep(self):
        # 读取缓存路径
        brep_path = self.assembly_cache_paths["blade_body"]
        if not os.path.exists(brep_path):
            self.log("未找到叶身 BREP 缓存，请先生成叶身模型。")
            QMessageBox.information(self, "提示", "未找到叶身 BREP 缓存，请先生成叶身模型。")
            return
        try:
            # 读取叶身形体
            self.assembly_blade_shape = read_brep(brep_path)
            self.assembly_result_shapes = []
            self.assembly_combined_shape = None
            self.current_structured_blade_model = None
            self._reset_structured_pipeline_state()
            self.log(f"叶身 BREP 导入成功: {brep_path}")
            
            # --- 自动恢复参数 ---
            params = self._load_params_sidecar(brep_path)
            if params:
                self.current_shape_pipeline = params.get("_pipeline", "")
                # 1. 恢复 Excel 路径并重载数据
                if 'excel_path' in params and params['excel_path']:
                    ex_path = params['excel_path']
                    if os.path.exists(ex_path):
                        self.excel_path = ex_path
                        if hasattr(self, "excel_path_edit"):
                            self.excel_path_edit.setText(ex_path)
                        if hasattr(self, "_load_section_data"):
                            self._load_section_data(refresh=False)
                
                # 2. 恢复 UI 控件值 (spacing, angles, etc.)
                if hasattr(self, "inputs"):
                    for k, v in params.items():
                        if k in self.inputs and hasattr(self.inputs[k], "setValue"):
                             try:
                                 self.inputs[k].setValue(float(v))
                             except:
                                 pass
                self._restore_assembly_blade_structured_model(params=params)
            
        except Exception as exc:
            self.log(f"叶身 BREP 导入失败: {exc}")
            QMessageBox.critical(self, "错误", f"叶身 BREP 导入失败: {exc}")
            return
        # 刷新显示
        self._refresh_assembly_display(show_result=False)

    # 导入叶根/围带 BREP（来自自动缓存）
    def import_root_shroud_brep(self):
        # 读取缓存路径
        latest_paths = get_default_brep_cache_paths()
        latest_root_path = latest_paths.get("root_shroud", self.assembly_cache_paths.get("root_shroud", ""))
        current_root_path = self.assembly_cache_paths.get("root_shroud", "")
        if latest_root_path and latest_root_path != current_root_path:
            self.log(f"检测到更新的叶根/围带缓存，切换导入源: {latest_root_path}")
            self.assembly_cache_paths["root_shroud"] = latest_root_path
            if hasattr(self, "_sync_assembly_path_edits"):
                self._sync_assembly_path_edits()
        brep_path = self.assembly_cache_paths["root_shroud"]
        if not os.path.exists(brep_path):
            self.log("未找到叶根/围带 BREP 缓存，请先生成叶根模型。")
            QMessageBox.information(self, "提示", "未找到叶根/围带 BREP 缓存，请先生成叶根模型。")
            return
        try:
            # 读取叶根/围带形体
            raw_root_shape = read_brep(brep_path)
            shells = extract_shells(raw_root_shape)
            solids = extract_solids(raw_root_shape)
            self.assembly_root_shape = build_compound(shells) if shells else raw_root_shape
            self.assembly_root_solids = shells if shells else (solids if solids else [self.assembly_root_shape])
            self.assembly_result_shapes = []
            self.assembly_combined_shape = None
            self.current_root_structured_model = None
            self._reset_structured_pipeline_state()
            self.log(f"叶根/围带 BREP 导入成功: {brep_path}")

            # --- 自动恢复叶根参数 ---
            root_params = self._load_params_sidecar(brep_path)
            if root_params:
                self.current_root_pipeline = root_params.get("_pipeline", "")
            if root_params and hasattr(self, "root_inputs"):
                self.log("正在恢复叶根设计参数...")
                for k, v in root_params.items():
                    if k in self.root_inputs:
                        w = self.root_inputs[k]
                        try:
                            if hasattr(w, "setValue"):
                                w.setValue(float(v))
                            elif hasattr(w, "setChecked"):
                                w.setChecked(bool(v))
                        except:
                            pass
            if root_params:
                self._restore_assembly_root_structured_model(root_params)
        except Exception as exc:
            self.log(f"叶根/围带 BREP 导入失败: {exc}")
            QMessageBox.critical(self, "错误", f"叶根/围带 BREP 导入失败: {exc}")
            return
        # 刷新显示
        self._refresh_assembly_display(show_result=False)

    # 组合叶身 + 叶根 + 围带，并去除相交部分
    def _combine_blade_root_shroud_boolean_legacy(self):
        # 校验导入状态
        if self.assembly_blade_shape is None:
            QMessageBox.information(self, "提示", "请先导入叶身 BREP。")
            return
        if not self.assembly_root_solids:
            QMessageBox.information(self, "提示", "请先导入叶根/围带 BREP。")
            return

        tolerance = 1.0e-4
        if hasattr(self, "assembly_blend_tolerance_spin"):
            try:
                tolerance = float(self.assembly_blend_tolerance_spin.value())
            except Exception:
                tolerance = 1.0e-4

        try:
            self.log("开始构建 structured 装配预览，不再执行 Boolean Fuse/Cut。")
            context, params_3d, root_runtime_params = self._build_structured_assembly_context(tolerance=tolerance)
            compiler = OccShapeCompiler(tolerance=float(tolerance))
            blade_result = compiler.compile_shell(
                context.blade_model.shell_model,
                allow_open_shell=True,
                allow_multiple_shells=True,
            )
            root_result = compiler.compile_shell(
                context.root_model.shell_model,
                allow_open_shell=True,
                allow_multiple_shells=True,
            )
            self.assembly_result_shapes = [blade_result.shape, root_result.shape]
            combined_shape = build_compound(self.assembly_result_shapes)
            if combined_shape is None:
                raise RuntimeError("Structured assembly preview produced an empty compound.")
            # 先直接融合（更快，且便于形成单一零件）
            try:
                combined_shape = fuse_shapes(parts)
            except Exception as fuse_exc:
                self.log(f"融合失败，尝试先去交集再融合: {fuse_exc}")
                cleaned_parts = remove_intersections(parts)
                self.assembly_result_shapes = cleaned_parts
                combined_shape = fuse_shapes(cleaned_parts)
            if combined_shape is None:
                raise RuntimeError("融合结果为空，请检查输入形体。")

            solids = extract_solids(combined_shape)
            if solids and len(solids) > 1:
                self.log("融合后仍包含多个实体，请检查叶根/叶身/围带是否真正相交。")
            self.assembly_combined_shape = combined_shape
            result_path = self._next_cache_path("assembly")
            if not result_path:
                raise RuntimeError("Failed to build assembly cache path.")
            write_brep(combined_shape, result_path)
            
            # --- 合并并保存设计参数 (JSON) ---
            try:
                from datetime import datetime
                # 1. 加载参数
                blade_path = self.assembly_cache_paths.get("blade_body", "")
                blade_params = self._load_params_sidecar(blade_path) if blade_path else {}
                
                root_path = self.assembly_cache_paths.get("root_shroud", "")
                root_params = self._load_params_sidecar(root_path) if root_path else {}
                
                # 2. 构造合并数据
                merged_data = {
                    "generated_at": datetime.now().isoformat(),
                    "assembly_info": {
                         "blade_brep_source": blade_path,
                         "root_brep_source": root_path
                    },
                    "blade_design": blade_params if blade_params else {},
                    "root_design": root_params if root_params else {}
                }
                
                # 3. 保存
                self._save_params_sidecar(result_path, merged_data)
                self.log("设计参数已合并保存到 JSON")
            except Exception as e:
                self.log(f"参数合并保存失败: {e}")

            self.log(f"组合完成，已缓存: {result_path}")
            self._sync_assembly_path_edits()
        except Exception as exc:
            self.log(f"组合失败: {exc}")
            QMessageBox.critical(self, "错误", f"组合失败: {exc}")
            return

        # 刷新显示组合结果
        self._refresh_assembly_display(show_result=True)

    # 刷新组合模式下的显示内容
    def _refresh_assembly_display(self, show_result=False):
        # 校验显示器是否可用
        if not hasattr(self, "display"):
            return

        # 清空显示并刷新视图装饰
        try:
            self.display.EraseAll()
        except Exception:
            pass
        self._refresh_view_decorations()

        # 选择要显示的形体列表
        if show_result and self.assembly_combined_shape is not None:
            shapes = [self.assembly_combined_shape]
            result_color = Quantity_Color(Quantity_NOC_GOLD)
            colors = ["GOLD"]
        elif show_result and self.assembly_result_shapes:
            shapes = self.assembly_result_shapes
            colors = ["LIGHTGREEN", "PALEGREEN", "SEAGREEN"]
        else:
            shapes = []
            colors = []
            if self.assembly_blade_shape is not None:
                shapes.append(self.assembly_blade_shape)
                colors.append("CYAN")
            if self.assembly_root_solids:
                shapes.extend(self.assembly_root_solids)
                colors.extend(["GOLD", "ORANGE", "SANDYBROWN"])

        # 显示形体并设置边线
        result_opaque = bool(show_result and self.assembly_combined_shape is not None)
        for idx, shape in enumerate(shapes):
            color = colors[idx % len(colors)] if colors else "WHITE"
            transparency = 0.0 if result_opaque else 0.1
            ais_list = self.display.DisplayShape(shape, update=False, color=color, transparency=transparency)
            if not isinstance(ais_list, list):
                ais_list = [ais_list] if ais_list else []
            for ais in ais_list:
                if hasattr(self, "_apply_black_edges"):
                    self._apply_black_edges(ais)
                if show_result and self.assembly_combined_shape is not None:
                    try:
                        ais.SetColor(result_color)
                    except Exception:
                        pass

        # 自适应视图并刷新
        try:
            self.display.FitAll()
        except Exception:
            pass
        try:
            self.display.Repaint()
        except Exception:
            pass

    # 导入组合模型（手动选择或来自缓存）
    def import_assembly_brep(self):
        # 优先打开文件对话框让用户选择
        if not hasattr(self, "assembly_cache_paths"):
             self.log("缓存路径未初始化")
             return
             
        initial_dir = os.path.dirname(self.assembly_cache_paths["assembly"])
        if not os.path.exists(initial_dir):
            initial_dir = os.getcwd()
            
        from PyQt5.QtWidgets import QFileDialog
        path, _ = QFileDialog.getOpenFileName(
            self, "选择组合模型 BREP", 
            initial_dir, 
            "BREP Files (*.brep);;All Files (*)"
        )
        if not path:
            return
            
        try:
            # 读取
            self.assembly_combined_shape = read_brep(path)
            self.assembly_result_shapes = [] 
            
            # 由于是直接导入组合结果，叶身/叶根单独状态可能不匹配
            # 这里不强制清空它们，因为用户可能想对比
            
            self.log(f"已导入组合模型: {path}")
            
            # 更新路径显示（如果是从缓存目录选的，更新一下UI显示）
            if hasattr(self, "assembly_brep_path_edit"):
                self.assembly_brep_path_edit.setText(path)
            
            # 刷新显示
            self._refresh_assembly_display(show_result=True)
            
        except Exception as exc:
            self.log(f"组合模型导入失败: {exc}")
            QMessageBox.critical(self, "错误", f"导入失败: {exc}")

    def _display_surface_blend_preview_items(self, items, only_guides=False, clear_existing=True):
        """显示过渡预览图元；可选仅显示 Guide 曲线。"""
        from OCC.Core.AIS import AIS_Shape
        from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB

        preview_items = list(items or [])
        if only_guides:
            def _is_guide_or_lambda(item):
                kind = str(item.get("kind", "")).strip().lower()
                if kind in {"guide", "lambda_section"}:
                    return True
                label = str(item.get("label", "")).strip().lower()
                return ("guide" in label) or ("lambda" in label) or ("λ=" in label) or ("位=" in label)

            preview_items = [
                item
                for item in preview_items
                if _is_guide_or_lambda(item)
            ]

        if clear_existing and hasattr(self, "_preview_ais_list"):
            for ais in self._preview_ais_list:
                try:
                    self.display.Context.Remove(ais, False)
                except Exception:
                    pass

        if not hasattr(self, "_preview_ais_list"):
            self._preview_ais_list = []
        elif clear_existing:
            self._preview_ais_list = []

        shown = 0
        for item in preview_items:
            try:
                ais = AIS_Shape(item["shape"])
                r, g, b = item.get("color", (0.2, 1.0, 0.3))
                ais.SetColor(Quantity_Color(float(r), float(g), float(b), Quantity_TOC_RGB))
                if "width" in item:
                    ais.SetWidth(float(item["width"]))
                self.display.Context.Display(ais, False)
                self._preview_ais_list.append(ais)
                shown += 1
            except Exception as exc:
                self.log(f"预览图元显示失败: {str(exc)[:60]}")
        try:
            self.display.Repaint()
        except Exception:
            pass
        return shown

    def _preview_fillet_edges_surface_blend_legacy(self):
        """预览截线、双侧 footprint、LE/TE 特征点与引导线。"""
        if self.assembly_blade_shape is None or self.assembly_root_shape is None:
            self.log("请先导入叶身与叶根/围带")
            return

        preview_radius = 0.0
        tolerance = 1.0e-4
        if hasattr(self, "assembly_fillet_spin"):
            try:
                preview_radius = float(self.assembly_fillet_spin.value())
            except Exception:
                preview_radius = 0.0
        if hasattr(self, "assembly_blend_tolerance_spin"):
            try:
                tolerance = float(self.assembly_blend_tolerance_spin.value())
            except Exception:
                tolerance = 1.0e-4

        if preview_radius <= 0.0:
            self.log("过渡圆角必须大于 0，才能预览过渡边界")
            return

        self.log("正在预览过渡截线、偏移边界与引导线...")

        from core.algo.fillet_algo import preview_surface_blend_boundaries
        from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
        from OCC.Core.TopAbs import TopAbs_EDGE
        from OCC.Core.TopExp import TopExp_Explorer
        from OCC.Core.AIS import AIS_Shape
        from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB

        def _display_items(items):
            if hasattr(self, "_preview_ais_list"):
                for ais in self._preview_ais_list:
                    try:
                        self.display.Context.Remove(ais, False)
                    except Exception:
                        pass
            self._preview_ais_list = []

            for item in items:
                try:
                    ais = AIS_Shape(item["shape"])
                    r, g, b = item.get("color", (1.0, 0.0, 0.0))
                    ais.SetColor(Quantity_Color(r, g, b, Quantity_TOC_RGB))
                    if "width" in item:
                        ais.SetWidth(float(item["width"]))
                    self.display.Context.Display(ais, False)
                    self._preview_ais_list.append(ais)
                    if item.get("label"):
                        rounded = (round(float(r), 3), round(float(g), 3), round(float(b), 3))
                        color_name_map = {
                            (1.0, 0.2, 0.2): "红色",
                            (0.2, 0.7, 1.0): "蓝色",
                            (1.0, 0.7, 0.1): "橙黄色",
                            (0.2, 1.0, 0.3): "绿色",
                            (1.0, 0.0, 1.0): "品红色",
                            (1.0, 0.0, 0.0): "红色",
                        }
                        color_name = color_name_map.get(rounded, f"RGB{rounded}")
                        self.log(
                            f"预览: {color_name} -> {item['label']} "
                            f"({rounded[0]:.3f}, {rounded[1]:.3f}, {rounded[2]:.3f})"
                        )
                except Exception as exc:
                    self.log(f"预览图元显示失败: {str(exc)[:50]}")

            self.display.Repaint()

        try:
            span_axis = self._resolve_surface_blend_span_axis()
            self.log(
                f"过渡预览展向轴: ({span_axis[0]:.4f}, {span_axis[1]:.4f}, {span_axis[2]:.4f})"
            )
            preview_items = preview_surface_blend_boundaries(
                blade_shape=self.assembly_blade_shape,
                root_shape=self.assembly_root_shape,
                radius=preview_radius,
                tolerance=tolerance,
                logger=self.log,
                span_axis=span_axis,
            )
            if not preview_items:
                raise RuntimeError("preview_surface_blend_boundaries 未生成图元")
            _display_items(preview_items)
            self.log(f"已显示 {len(preview_items)} 个过渡预览图元")

        except Exception as e:
            self.log(f"精细过渡边界预览失败，退回真实截线预览: {str(e)[:80]}")
            raw_items = []
            colors = [(1.0, 0.2, 0.2), (1.0, 0.7, 0.1), (0.2, 0.7, 1.0)]
            for idx, root_solid in enumerate(self.assembly_root_solids or [self.assembly_root_shape]):
                try:
                    section = BRepAlgoAPI_Section(self.assembly_blade_shape, root_solid, False)
                    try:
                        section.ComputePCurveOn1(False)
                        section.ComputePCurveOn2(False)
                    except Exception:
                        pass
                    try:
                        section.SetFuzzyValue(float(tolerance))
                    except Exception:
                        pass
                    section.Build()
                    if not section.IsDone():
                        continue
                    section_shape = section.Shape()
                    edge_count = 0
                    exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
                    while exp.More():
                        edge_count += 1
                        exp.Next()
                    if edge_count <= 0:
                        continue
                    raw_items.append(
                        {
                            "shape": section_shape,
                            "label": f"Raw Section {idx + 1} ({edge_count} edges)",
                            "color": colors[idx % len(colors)],
                            "width": 4.0,
                        }
                    )
                except Exception:
                    continue
            if not raw_items:
                self.log("未生成任何真实截线预览图元")
                return
            _display_items(raw_items)
            self.log(f"已显示 {len(raw_items)} 组真实截线预览图元")


    
    def combine_blade_root_shroud_legacy(self):
        self.log("combine_blade_root_shroud_legacy delegates to the active non-overlap preview path.")
        return self.combine_blade_root_shroud()

    def combine_blade_root_shroud(self):
        if self.assembly_blade_shape is None:
            QMessageBox.information(self, "提示", "请先导入叶身 BREP。")
            return
        if not self.assembly_root_shape:
            QMessageBox.information(self, "提示", "请先导入叶根/围带 BREP。")
            return

        tolerance = 1.0e-4
        if hasattr(self, "assembly_blend_tolerance_spin"):
            try:
                tolerance = float(self.assembly_blend_tolerance_spin.value())
            except Exception:
                tolerance = 1.0e-4

        try:
            self._reset_structured_pipeline_state()
            self.log("开始构建真实装配预览，优先生成去相交后的非重叠组合体。")
            parts = [self.assembly_blade_shape] + list(self.assembly_root_solids or [])
            if not parts:
                raise RuntimeError("装配预览缺少有效输入形体。")

            cleaned_parts = list(parts)
            try:
                cleaned_parts = remove_intersections(parts)
                self.log("已完成 blade/root/shroud 相交区清理。")
            except Exception as cut_exc:
                self.log(f"去相交失败，退回原始形体预览: {cut_exc}")

            self.assembly_result_shapes = cleaned_parts

            try:
                self.assembly_combined_shape = fuse_shapes(cleaned_parts, fuzzy=max(float(tolerance), 1.0e-4))
                if self.assembly_combined_shape is not None:
                    solid_count = len(extract_solids(self.assembly_combined_shape))
                    if solid_count > 1:
                        self.log(f"融合后仍包含 {solid_count} 个实体，保留当前非重叠结果供预览。")
            except Exception as fuse_exc:
                self.log(f"融合失败，退回 compound 预览: {fuse_exc}")
                self.assembly_combined_shape = build_compound(cleaned_parts)

            if self.assembly_combined_shape is None:
                raise RuntimeError("装配预览未生成有效组合体。")

            result_path = self._next_cache_path("assembly")
            if not result_path:
                raise RuntimeError("Failed to build assembly cache path.")
            write_brep(self.assembly_combined_shape, result_path)

            try:
                from datetime import datetime

                blade_path = self.assembly_cache_paths.get("blade_body", "")
                blade_params = self._load_params_sidecar(blade_path) if blade_path else {}
                root_path = self.assembly_cache_paths.get("root_shroud", "")
                root_params = self._load_params_sidecar(root_path) if root_path else {}
                self._save_params_sidecar(
                    result_path,
                    {
                        "generated_at": datetime.now().isoformat(),
                        "assembly_info": {
                            "blade_brep_source": blade_path,
                            "root_brep_source": root_path,
                            "pipeline": "shell_first_compound_preview",
                            "preview_mode": "shell_first_compound_preview",
                            "tolerance": float(tolerance),
                            "part_count": len(cleaned_parts),
                            "combined_solid_count": len(extract_solids(self.assembly_combined_shape)),
                        },
                        "blade_design": blade_params if blade_params else {},
                        "root_design": root_params if root_params else {},
                    },
                )
            except Exception as sidecar_exc:
                self.log(f"装配参数 sidecar 保存失败: {sidecar_exc}")

            self.log(f"装配预览完成，已缓存: {result_path}")
            self._sync_assembly_path_edits()
        except Exception as exc:
            self.log(f"装配预览失败: {exc}")
            QMessageBox.critical(self, "错误", f"装配预览失败: {exc}")
            return

        self._refresh_assembly_display(show_result=True)

    def combine_blade_root_shroud(self):
        if self.assembly_blade_shape is None:
            QMessageBox.information(self, "提示", "请先导入叶身 BREP。")
            return
        if not self.assembly_root_shape:
            QMessageBox.information(self, "提示", "请先导入叶根/围带 BREP。")
            return

        tolerance = 1.0e-4
        if hasattr(self, "assembly_blend_tolerance_spin"):
            try:
                tolerance = float(self.assembly_blend_tolerance_spin.value())
            except Exception:
                tolerance = 1.0e-4

        def _shape_label(shape):
            if shape is None or (hasattr(shape, "IsNull") and shape.IsNull()):
                return "null"
            type_name_map = {
                0: "COMPOUND",
                1: "COMPSOLID",
                2: "SOLID",
                3: "SHELL",
                4: "FACE",
                5: "WIRE",
                6: "EDGE",
                7: "VERTEX",
            }
            shape_type = int(shape.ShapeType()) if hasattr(shape, "ShapeType") else -1
            solid_count = len(extract_solids(shape))
            return f"{type_name_map.get(shape_type, shape_type)} / solids={solid_count}"

        try:
            self._reset_structured_pipeline_state()
            self.log("开始构建真实装配预览。")
            parts = [self.assembly_blade_shape] + list(self.assembly_root_solids or [])
            if not parts:
                raise RuntimeError("装配预览缺少有效输入形体。")

            cleaned_parts = list(parts)
            preview_mode = "shell_first_compound_preview"
            boolean_ready = False

            if boolean_ready:
                self.log("输入均为实体，尝试生成去相交后的非重叠组合体。")
                try:
                    cleaned_parts = remove_intersections(parts)
                    self.log("已完成 blade/root/shroud 相交区清理。")
                except Exception as cut_exc:
                    self.log(f"去相交失败，退回原始形体预览: {cut_exc}")
            else:
                preview_mode = "shell_first_compound_preview"
                part_desc = ", ".join(_shape_label(shape) for shape in parts)
                self.log(
                    "当前装配输入包含开放壳体或非实体，OCCT Boolean Cut/Fuse 不适用，直接使用 compound 预览。"
                    f" 输入 = {part_desc}"
                )

            self.assembly_result_shapes = cleaned_parts

            if boolean_ready:
                try:
                    self.assembly_combined_shape = fuse_shapes(cleaned_parts, fuzzy=max(float(tolerance), 1.0e-4))
                    if self.assembly_combined_shape is not None:
                        solid_count = len(extract_solids(self.assembly_combined_shape))
                        if solid_count > 1:
                            self.log(f"融合后仍包含 {solid_count} 个实体，保留当前非重叠结果供预览。")
                except Exception as fuse_exc:
                    self.log(f"融合失败，退回 compound 预览: {fuse_exc}")
                    preview_mode = "compound_after_boolean_failure"
                    self.assembly_combined_shape = build_compound(cleaned_parts)
            else:
                self.assembly_combined_shape = build_compound(cleaned_parts)

            if self.assembly_combined_shape is None:
                raise RuntimeError("装配预览未生成有效组合体。")

            result_path = self._next_cache_path("assembly")
            if not result_path:
                raise RuntimeError("Failed to build assembly cache path.")
            write_brep(self.assembly_combined_shape, result_path)

            try:
                from datetime import datetime

                blade_path = self.assembly_cache_paths.get("blade_body", "")
                blade_params = self._load_params_sidecar(blade_path) if blade_path else {}
                root_path = self.assembly_cache_paths.get("root_shroud", "")
                root_params = self._load_params_sidecar(root_path) if root_path else {}
                self._save_params_sidecar(
                    result_path,
                    {
                        "generated_at": datetime.now().isoformat(),
                        "assembly_info": {
                            "blade_brep_source": blade_path,
                            "root_brep_source": root_path,
                            "pipeline": "shell_first_compound_preview",
                            "preview_mode": preview_mode,
                            "tolerance": float(tolerance),
                            "part_count": len(cleaned_parts),
                            "combined_solid_count": len(extract_solids(self.assembly_combined_shape)),
                        },
                        "blade_design": blade_params if blade_params else {},
                        "root_design": root_params if root_params else {},
                    },
                )
            except Exception as sidecar_exc:
                self.log(f"装配参数 sidecar 保存失败: {sidecar_exc}")

            self.log(f"装配预览完成，已缓存: {result_path}")
            self._sync_assembly_path_edits()
        except Exception as exc:
            self.log(f"装配预览失败: {exc}")
            QMessageBox.critical(self, "错误", f"装配预览失败: {exc}")
            return

        self._refresh_assembly_display(show_result=True)

    def preview_fillet_edges_legacy(self):
        self.log("preview_fillet_edges_legacy delegates to the active transition-edge preview.")
        return self.preview_fillet_edges()

    def _preview_fillet_edges_real_topology(self):
        """预览真实装配过渡边。"""
        if self.assembly_combined_shape is None:
            self.log("请先完成组合装配")
            return
        if self.assembly_blade_shape is None or not self.assembly_root_solids:
            self.log("请先导入叶身与叶根/围带")
            return

        self.log("正在查找过渡边...")

        from core.algo.fillet_algo import find_transition_edges_for_preview
        try:
            edges_info = find_transition_edges_for_preview(
                self.assembly_combined_shape,
                self.assembly_blade_shape,
                self.assembly_root_solids,
                logger=self.log,
            )

            if not edges_info:
                self.log("未找到可高亮的真实过渡边，退回截线/footprint 预览。")
                return self._preview_fillet_edges_surface_blend_legacy()

            if hasattr(self, "_preview_ais_list"):
                for ais in self._preview_ais_list:
                    try:
                        self.display.Context.Remove(ais, False)
                    except Exception:
                        pass
            self._preview_ais_list = []

            colors = [
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (0.0, 0.0, 1.0),
                (0.0, 0.0, 0.0),
                (1.0, 1.0, 0.0),
                (1.0, 0.0, 1.0),
            ]
            color_names = ["红色", "绿色", "蓝色", "黑色", "黄色", "紫色"]

            for idx, (edge, length) in enumerate(edges_info):
                try:
                    r, g, b = colors[idx % len(colors)]
                    ais = AIS_Shape(edge)
                    ais.SetColor(Quantity_Color(r, g, b, Quantity_TOC_RGB))
                    ais.SetWidth(5.0)
                    self.display.Context.Display(ais, False)
                    self._preview_ais_list.append(ais)
                    self.log(f"边 {idx + 1} ({color_names[idx % len(color_names)]}): 长度 {length:.1f}mm")
                except Exception as exc:
                    self.log(f"边 {idx + 1} 高亮失败: {str(exc)[:50]}")

            self.display.Repaint()
            self.log(f"共找到 {len(edges_info)} 条过渡边，已用不同颜色高亮显示")
        except Exception as exc:
            self.log(f"真实过渡边预览失败，退回截线/footprint 预览: {str(exc)[:80]}")
            return self._preview_fillet_edges_surface_blend_legacy()

    def preview_fillet_edges(self):
        """Shell-first 过渡边界预览：优先显示 section/footprint/guides。"""
        if self.assembly_combined_shape is None:
            self.log("请先完成组合装配")
            return
        if self.assembly_blade_shape is None or not self.assembly_root_solids:
            self.log("请先导入叶身与叶根/围带")
            return

        self.log("正在预览过渡边界...")
        try:
            return self._preview_fillet_edges_surface_blend_legacy()
        except Exception as exc:
            self.log(f"section/footprint 预览失败，退回真实过渡边高亮: {str(exc)[:80]}")

        from core.algo.fillet_algo import find_transition_edges_for_preview
        try:
            edges_info = find_transition_edges_for_preview(
                self.assembly_combined_shape,
                self.assembly_blade_shape,
                self.assembly_root_solids,
                logger=self.log,
            )
            if not edges_info:
                self.log("未找到可高亮的真实过渡边")
                return

            if hasattr(self, "_preview_ais_list"):
                for ais in self._preview_ais_list:
                    try:
                        self.display.Context.Remove(ais, False)
                    except Exception:
                        pass
            self._preview_ais_list = []

            colors = [
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (0.0, 0.0, 1.0),
                (0.0, 0.0, 0.0),
                (1.0, 1.0, 0.0),
                (1.0, 0.0, 1.0),
            ]
            color_names = ["红色", "绿色", "蓝色", "黑色", "黄色", "紫色"]
            for idx, (edge, length) in enumerate(edges_info):
                r, g, b = colors[idx % len(colors)]
                ais = AIS_Shape(edge)
                ais.SetColor(Quantity_Color(r, g, b, Quantity_TOC_RGB))
                ais.SetWidth(5.0)
                self.display.Context.Display(ais, False)
                self._preview_ais_list.append(ais)
                self.log(f"边 {idx + 1} ({color_names[idx % len(color_names)]}): 长度 {length:.1f}mm")

            self.display.Repaint()
            self.log(f"共找到 {len(edges_info)} 条过渡边，已高亮显示")
        except Exception as exc:
            self.log(f"真实过渡边高亮失败: {str(exc)[:80]}")

    def start_manual_edge_pick(self):
        """开始手动选边模式 - 使用 OCC 内置选择"""
        if not hasattr(self, "assembly_combined_shape") or self.assembly_combined_shape is None:
            self.log("请先完成组合装配")
            return
        
        # 初始化选边状态
        if not hasattr(self, "_manual_selected_edges"):
            self._manual_selected_edges = []
        if not hasattr(self, "_manual_edge_ais_list"):
            self._manual_edge_ais_list = []
        
        # 设置 OCC 选择模式为边选择
        try:
            # 使用 pythonocc display 的辅助方法
            if hasattr(self.display, "SetSelectionModeEdge"):
                self.display.SetSelectionModeEdge()
                self.log("边选择模式已激活（使用 SetSelectionModeEdge）")
            else:
                # 备用方法：直接设置选择模式
                from OCC.Core.TopAbs import TopAbs_EDGE
                ctx = self.display.Context
                # 清除当前选择
                ctx.ClearSelected(False)
                # 设置选择模式为边
                ctx.Deactivate()
                
                # 对当前显示的形体设置边选择模式
                from OCC.Core.AIS import AIS_ListOfInteractive
                ais_list = AIS_ListOfInteractive()
                ctx.DisplayedObjects(ais_list)
                
                it = ais_list.begin()
                while it != ais_list.end():
                    ais = it.Value()
                    ctx.Activate(ais, 2)  # 2 = Edge 选择模式
                    it.Next()
                
                self.log("边选择模式已激活")
        except Exception as e:
            self.log(f"激活边选择模式失败: {str(e)[:40]}")
        
        # 设置选边模式
        self.mode = "edge_pick"
        self.log("提示：**右键点击**边进行选择（左键可正常旋转视图）")
        self.log(f"当前已选择 {len(self._manual_selected_edges)} 条边")
        
        # 更新按钮状态
        if hasattr(self, "pick_fillet_edge_btn"):
            self.pick_fillet_edge_btn.setStyleSheet(
                "background-color: #4CAF50; color: white; font-weight: bold;"
            )
            self.pick_fillet_edge_btn.setText("选边模式已激活")
    
    def clear_manual_edge_selection(self):
        """清空手动选择的边"""
        # 移除高亮显示
        if hasattr(self, "_manual_edge_ais_list"):
            for ais in self._manual_edge_ais_list:
                try:
                    self.display.Context.Remove(ais, False)
                except Exception:
                    pass
            self._manual_edge_ais_list = []
        
        # 清空选择列表
        if hasattr(self, "_manual_selected_edges"):
            self._manual_selected_edges = []
        
        # 退出选边模式，恢复默认
        try:
            self.display.Context.Deactivate()
            self.display.Context.Activate(0, True)  # 恢复默认选择模式
        except Exception:
            pass
        
        self.mode = None
        
        # 恢复按钮状态
        if hasattr(self, "pick_fillet_edge_btn"):
            self.pick_fillet_edge_btn.setStyleSheet(self.styles["btn_std"])
            self.pick_fillet_edge_btn.setText("开始选边")
        
        self.log("已清空边选择")
        
        try:
            self.display.Repaint()
        except Exception:
            pass
    
    def handle_edge_selection(self, x, y):
        """处理边选择 - 尝试多种 API"""
        if not hasattr(self, "assembly_combined_shape") or self.assembly_combined_shape is None:
            self.log("没有组合形体")
            return
        
        edge = None
        
        # 方法1：使用 display.Select + GetSelectedShape
        try:
            from OCC.Core.TopoDS import topods
            from OCC.Core.TopAbs import TopAbs_EDGE
            
            # 先 MoveTo 再 Select
            self.display.MoveTo(int(x), int(y))
            
            # 尝试调用 Select
            if hasattr(self.display, 'Select'):
                self.display.Select(int(x), int(y))
            
            # 获取选中的形体
            ctx = self.display.Context
            if ctx.NbSelected() > 0:
                ctx.InitSelected()
                while ctx.MoreSelected():
                    try:
                        shape = ctx.SelectedShape()
                        if shape is not None and not shape.IsNull():
                            if shape.ShapeType() == TopAbs_EDGE:
                                edge = topods.Edge(shape)
                                break
                    except Exception:
                        pass
                    ctx.NextSelected()
                ctx.ClearSelected(False)
        except Exception as e:
            pass  # 静默失败，尝试下一种方法
        
        # 方法2：使用 DetectedShape
        if edge is None:
            try:
                from OCC.Core.TopoDS import topods
                from OCC.Core.TopAbs import TopAbs_EDGE
                
                ctx = self.display.Context
                self.display.MoveTo(int(x), int(y))
                
                if hasattr(ctx, 'DetectedShape'):
                    shape = ctx.DetectedShape()
                    if shape is not None and not shape.IsNull():
                        if shape.ShapeType() == TopAbs_EDGE:
                            edge = topods.Edge(shape)
            except Exception:
                pass
        
        # 方法3：射线投射备用
        if edge is None:
            try:
                from OCC.Core.TopExp import TopExp_Explorer
                from OCC.Core.TopAbs import TopAbs_EDGE
                from OCC.Core.TopoDS import topods
                from OCC.Core.gp import gp_Pnt, gp_Vec, gp_Dir
                from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
                
                view = self.display.View
                
                # 获取相机和屏幕点
                eye_x, eye_y, eye_z = view.Eye()
                px, py, pz = view.Convert(int(x), int(y))
                
                ray_origin = gp_Pnt(eye_x, eye_y, eye_z)
                screen_pt = gp_Pnt(px, py, pz)
                ray_vec = gp_Vec(ray_origin, screen_pt)
                if ray_vec.Magnitude() > 0.001:
                    ray_dir = gp_Dir(ray_vec)
                else:
                    ray_dir = gp_Dir(0, 0, -1)
                
                min_dist = float('inf')
                exp = TopExp_Explorer(self.assembly_combined_shape, TopAbs_EDGE)
                while exp.More():
                    test_edge = topods.Edge(exp.Current())
                    try:
                        # 采样边上多个点
                        adaptor = BRepAdaptor_Curve(test_edge)
                        first = adaptor.FirstParameter()
                        last = adaptor.LastParameter()
                        
                        for t in [0.0, 0.25, 0.5, 0.75, 1.0]:
                            param = first + t * (last - first)
                            pt = adaptor.Value(param)
                            
                            # 计算点到射线的距离
                            to_pt = gp_Vec(ray_origin, pt)
                            proj = to_pt.Dot(gp_Vec(ray_dir))
                            if proj > 0:
                                proj_pt = gp_Pnt(
                                    ray_origin.X() + ray_dir.X() * proj,
                                    ray_origin.Y() + ray_dir.Y() * proj,
                                    ray_origin.Z() + ray_dir.Z() * proj
                                )
                                dist = pt.Distance(proj_pt)
                                if dist < min_dist:
                                    min_dist = dist
                                    edge = test_edge
                    except Exception:
                        pass
                    exp.Next()
                
                if min_dist > 15.0:
                    edge = None  # 太远
                else:
                    self.log(f"射线选边，距离 {min_dist:.1f}mm")
                    
            except Exception as e:
                self.log(f"射线选边失败: {str(e)[:30]}")
        
        if edge is not None:
            self.add_edge_to_fillet_list(edge)
        else:
            self.log("未选中边，请更靠近边缘点击")
    
    def add_edge_to_fillet_list(self, edge):
        """添加边到倒圆角列表"""
        if edge is None:
            return
        
        if not hasattr(self, "_manual_selected_edges"):
            self._manual_selected_edges = []
        if not hasattr(self, "_manual_edge_ais_list"):
            self._manual_edge_ais_list = []
        
        # 获取边信息
        from OCC.Core.GProp import GProp_GProps
        from OCC.Core.BRepGProp import brepgprop_LinearProperties
        from OCC.Core.Bnd import Bnd_Box
        from OCC.Core.BRepBndLib import brepbndlib_Add
        
        edge_len = 0.0
        try:
            props = GProp_GProps()
            brepgprop_LinearProperties(edge, props)
            edge_len = props.Mass()
        except Exception:
            pass
        
        # 检查是否已选择（通过长度和位置判断）
        edge_box = Bnd_Box()
        try:
            brepbndlib_Add(edge, edge_box)
            ex1, ey1, ez1, ex2, ey2, ez2 = edge_box.Get()
            edge_center = ((ex1+ex2)/2, (ey1+ey2)/2, (ez1+ez2)/2)
        except Exception:
            edge_center = (0, 0, 0)
        
        for existing in self._manual_selected_edges:
            try:
                ex_box = Bnd_Box()
                brepbndlib_Add(existing, ex_box)
                x1, y1, z1, x2, y2, z2 = ex_box.Get()
                ex_center = ((x1+x2)/2, (y1+y2)/2, (z1+z2)/2)
                
                dist = ((edge_center[0]-ex_center[0])**2 + 
                       (edge_center[1]-ex_center[1])**2 + 
                       (edge_center[2]-ex_center[2])**2) ** 0.5
                       
                ex_props = GProp_GProps()
                brepgprop_LinearProperties(existing, ex_props)
                ex_len = ex_props.Mass()
                
                if dist < 2.0 and abs(edge_len - ex_len) < 2.0:
                    self.log("这条边已被选中")
                    return
            except Exception:
                continue
        
        # 添加到列表
        self._manual_selected_edges.append(edge)
        
        # 高亮显示 - 创建红色粗线
        try:
            from OCC.Core.AIS import AIS_Shape
            from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
            from OCC.Core.Prs3d import Prs3d_LineAspect
            from OCC.Core.Aspect import Aspect_TOL_SOLID
            
            ais = AIS_Shape(edge)
            red = Quantity_Color(1.0, 0.0, 0.0, Quantity_TOC_RGB)
            ais.SetColor(red)
            ais.SetWidth(5.0)  # 粗线
            
            # 显示
            self.display.Context.Display(ais, True)
            self._manual_edge_ais_list.append(ais)
            
        except Exception as e:
            self.log(f"高亮失败: {str(e)[:30]}")
        
        self.log(f"已选择 {len(self._manual_selected_edges)} 条边（当前边长 {edge_len:.1f}mm）")


        if not hasattr(self, "assembly_combined_shape") or self.assembly_combined_shape is None:
            return None
        
        try:
            from OCC.Core.TopExp import TopExp_Explorer
            from OCC.Core.TopAbs import TopAbs_EDGE
            from OCC.Core.TopoDS import topods
            from OCC.Core.gp import gp_Pnt, gp_Lin, gp_Dir, gp_Vec
            from OCC.Core.BRepIntCurveSurface import BRepIntCurveSurface_Inter
            from OCC.Core.GeomAdaptor import GeomAdaptor_Curve
            from OCC.Core.Geom import Geom_Line
            from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
            from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
            
            view = self.display.View
            
            # 使用 ConvertWithProj 获取射线起点和方向
            try:
                # 尝试新版 API
                px, py, pz, dx, dy, dz = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
                try:
                    result = view.ConvertWithProj(int(x), int(y))
                    px, py, pz = result[0], result[1], result[2]
                    dx, dy, dz = result[3], result[4], result[5]
                except Exception:
                    # 备用方法：使用 Eye 和 Proj
                    try:
                        eye = view.Eye()
                        at = view.At()
                        # 计算视线方向
                        dx = at[0] - eye[0]
                        dy = at[1] - eye[1]
                        dz = at[2] - eye[2]
                        px, py, pz = eye[0], eye[1], eye[2]
                    except Exception:
                        # 最后备用：使用 Convert
                        px, py, pz = view.Convert(int(x), int(y))
                        dx, dy, dz = 0, 0, -1  # 假设沿 -Z 方向
                
                ray_origin = gp_Pnt(px, py, pz)
                ray_dir = gp_Dir(dx, dy, dz)
                ray_line = gp_Lin(ray_origin, ray_dir)
                
            except Exception as e:
                self.log(f"获取射线失败: {str(e)[:30]}")
                return None
            
            # 创建一条很长的边代表射线，用于距离计算
            ray_end = gp_Pnt(
                px + dx * 10000,
                py + dy * 10000,
                pz + dz * 10000
            )
            try:
                ray_edge = BRepBuilderAPI_MakeEdge(ray_origin, ray_end).Edge()
            except Exception:
                return None
            
            # 遍历所有边，找到与射线最近的边
            min_dist = float('inf')
            nearest_edge = None
            
            exp = TopExp_Explorer(self.assembly_combined_shape, TopAbs_EDGE)
            while exp.More():
                edge = topods.Edge(exp.Current())
                try:
                    dist_calc = BRepExtrema_DistShapeShape(ray_edge, edge)
                    dist_calc.Perform()
                    if dist_calc.IsDone():
                        dist = dist_calc.Value()
                        if dist < min_dist:
                            min_dist = dist
                            nearest_edge = edge
                except Exception:
                    pass
                exp.Next()
            
            # 限制距离：只有在 5mm 以内才认为选中
            MAX_PICK_DISTANCE = 5.0
            if nearest_edge is not None and min_dist < MAX_PICK_DISTANCE:
                self.log(f"找到边，距离 {min_dist:.2f}mm")
                return nearest_edge
            elif nearest_edge is not None:
                self.log(f"最近边距离 {min_dist:.1f}mm 太远，请更靠近边缘点击")
                return None
            
        except Exception as e:
            self.log(f"拾取边失败: {str(e)[:50]}")
        
        return None
    
    def add_edge_to_selection(self, edge):
        """添加边到选择列表并高亮显示"""
        if edge is None:
            return
        
        if not hasattr(self, "_manual_selected_edges"):
            self._manual_selected_edges = []
        if not hasattr(self, "_manual_edge_ais_list"):
            self._manual_edge_ais_list = []
        
        # 获取边长度和边界框用于去重和日志
        from OCC.Core.GProp import GProp_GProps
        from OCC.Core.BRepGProp import brepgprop_LinearProperties
        from OCC.Core.Bnd import Bnd_Box
        from OCC.Core.BRepBndLib import brepbndlib_Add
        
        edge_len = 0.0
        try:
            props = GProp_GProps()
            brepgprop_LinearProperties(edge, props)
            edge_len = props.Mass()
        except Exception:
            pass
        
        # 获取边界框用于去重
        edge_box = Bnd_Box()
        try:
            brepbndlib_Add(edge, edge_box)
        except Exception:
            pass
        
        # 检查是否已经选择过类似的边
        for existing_edge in self._manual_selected_edges:
            try:
                existing_box = Bnd_Box()
                brepbndlib_Add(existing_edge, existing_box)
                # 简单检查：边界框是否重叠
                if not edge_box.IsOut(existing_box):
                    # 进一步检查长度是否相近
                    ex_props = GProp_GProps()
                    brepgprop_LinearProperties(existing_edge, ex_props)
                    ex_len = ex_props.Mass()
                    if abs(edge_len - ex_len) < 1.0:  # 长度差异小于1mm
                        self.log("这条边已经被选中")
                        return
            except Exception:
                continue
        
        # 复制边以避免引用问题
        from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Copy
        try:
            copier = BRepBuilderAPI_Copy(edge)
            copied_edge = copier.Shape()
            from OCC.Core.TopoDS import topods
            copied_edge = topods.Edge(copied_edge)
        except Exception:
            copied_edge = edge  # 复制失败则使用原边
        
        # 添加到选择列表
        self._manual_selected_edges.append(copied_edge)
        
        # 高亮显示 - 使用 AIS_Shape
        try:
            from OCC.Core.AIS import AIS_Shape
            from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
            
            ais_edge = AIS_Shape(copied_edge)
            red = Quantity_Color(1.0, 0.0, 0.0, Quantity_TOC_RGB)
            ais_edge.SetColor(red)
            ais_edge.SetWidth(4.0)  # 粗线
            
            self.display.Context.Display(ais_edge, True)
            self._manual_edge_ais_list.append(ais_edge)
            
            self.display.Repaint()
            self.log(f"已选择 {len(self._manual_selected_edges)} 条边（当前边长 {edge_len:.1f}mm）")
        except Exception as e:
            self.log(f"高亮显示失败: {str(e)[:30]}")
            self.log(f"已选择 {len(self._manual_selected_edges)} 条边（无高亮）")
