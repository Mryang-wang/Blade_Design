# -*- coding: utf-8 -*-
"""
倒圆角功能模块

职责说明：
1) 进入倒圆角选面模式，使用 OCC 原生选面选择两个相邻面。
2) 提取公共边并执行倒圆角，支持自动过渡倒圆角回退。
3) 负责倒圆角缓存写入与日志提示。
"""

import os

from PyQt5.QtWidgets import QMessageBox, QApplication

from OCC.Core.TopoDS import topods
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib_Add

from core.assembly_algo import write_brep

from core.algo.fillet_algo import find_common_edges_between_faces
from core.algo.fillet_runtime import apply_surface_blend_transition


class FilletMixin:
    """倒圆角混入：负责选面、公共边提取与倒圆角执行。"""

    def init_fillet_state(self):
        """初始化倒圆角相关状态。"""
        self.assembly_fillet_edges = []
        self.assembly_fillet_faces = []
        self.assembly_fillet_ais = []

    @staticmethod
    def _use_legacy_surface_blend_by_default():
        value = os.environ.get("BLADE_USE_LEGACY_SURFACE_BLEND", "").strip().lower()
        return value in {"1", "true", "yes", "on"}

    def _prefer_real_surface_blend_path(self):
        pipeline = str(getattr(self, "current_root_pipeline", "") or "").strip()
        if pipeline == "root_production_shell_with_structured_support":
            return True
        return self._use_legacy_surface_blend_by_default()

    @staticmethod
    def _surface_blend_trim_only_enabled():
        value = os.environ.get("BLADE_SURFACE_BLEND_TRIM_ONLY", "").strip().lower()
        if not value:
            return False
        return value in {"1", "true", "yes", "on"}

    def _apply_assembly_fillet_structured_default(self):
        pipeline = str(getattr(self, "current_root_pipeline", "") or "").strip()
        if pipeline == "root_production_shell_with_structured_support":
            raise RuntimeError(
                "Structured fallback currently rebuilds simplified support-shell root/shroud geometry and "
                "must not replace the imported production root shell."
            )
        if self.assembly_blade_shape is None or self.assembly_root_shape is None:
            QMessageBox.information(self, "提示", "请先导入叶身与叶根/围带。")
            return

        fillet_radius = 0.0
        tolerance = 1.0e-4
        if hasattr(self, "assembly_fillet_spin"):
            try:
                fillet_radius = float(self.assembly_fillet_spin.value())
            except Exception:
                fillet_radius = 0.0
        if hasattr(self, "assembly_blend_tolerance_spin"):
            try:
                tolerance = float(self.assembly_blend_tolerance_spin.value())
            except Exception:
                tolerance = 1.0e-4
        if fillet_radius <= 0.0:
            QMessageBox.information(self, "提示", "过渡圆角必须大于 0，未执行曲面过渡。")
            return

        self.log(
            f"开始执行 structured shell-first 曲面过渡，基础偏移距离={fillet_radius:.3f} mm，容差={tolerance:.6f}"
        )
        blended_shape, meta = self._build_structured_transition_result(
            radius=fillet_radius,
            tolerance=tolerance,
        )
        self.assembly_combined_shape = blended_shape
        self.assembly_result_shapes = []
        self.assembly_transition_meta = dict(meta or {})

        result_path = None
        if hasattr(self, "_next_cache_path"):
            result_path = self._next_cache_path("assembly")
        if result_path:
            write_brep(blended_shape, result_path)
            self.log(f"Structured 曲面过渡完成，已缓存: {result_path}")
            if hasattr(self, "_save_params_sidecar"):
                try:
                    self._save_params_sidecar(
                        result_path,
                        {
                            "transition_type": self.assembly_transition_meta.get(
                                "pipeline", "structured_curvature_transition_shell"
                            ),
                            "radius": fillet_radius,
                            "tolerance": tolerance,
                            "meta": self.assembly_transition_meta,
                        },
                    )
                except Exception as sidecar_exc:
                    self.log(f"过渡参数 sidecar 保存失败: {sidecar_exc}")
            if hasattr(self, "_sync_assembly_path_edits"):
                self._sync_assembly_path_edits()

        if self.assembly_fillet_edges:
            self.clear_assembly_fillet_edges()

        interface_count = int(self.assembly_transition_meta.get("interface_count", 0))
        self.log(f"已完成 {interface_count} 个接口的 structured 曲面过渡重构。")
        if self.assembly_transition_meta.get("occ_warning_count"):
            self.log(f"OCC 后端编译 warning: {self.assembly_transition_meta.get('occ_warning_count')}")
        for warning in self.assembly_transition_meta.get("occ_warnings", []):
            self.log(f"OCC warning: {warning}")
        for interface_meta in self.assembly_transition_meta.get("interfaces", []):
            label = interface_meta.get("label", interface_meta.get("interface_id", "Interface"))
            for segment in interface_meta.get("segments", []):
                self.log(
                    f"{label} / {segment.get('segment')}: "
                    f"blade={segment.get('blade_continuity')} "
                    f"root={segment.get('root_continuity')} "
                    f"guide={segment.get('guide_continuity')}"
                )

        if hasattr(self, "_refresh_assembly_display"):
            self._refresh_assembly_display(show_result=True)
        return True

    def start_manual_fillet_pick(self):
        """进入倒圆角选面模式，并启用 OCC 原生选面。"""
        if hasattr(self, "set_interaction_mode"):
            self.set_interaction_mode("fillet_pick")
        if hasattr(self, "_set_selection_mode"):
            self._set_selection_mode("face")
        self.assembly_fillet_faces = []
        self.log("倒圆角选面模式：请依次点击两个相邻面。")

    def pick_fillet_face_at(self, pos):
        """在指定坐标处拾取倒圆角面。
        
        由于 OCC 的交互选择机制可能导致崩溃，采用备选策略：
        1. 首先尝试射线投射
        2. 如果失败，使用面索引选择（循环遍历所有面）
        """
        self.log("正在尝试拾取面...")
        
        # 检查是否有组合形体
        target_shape = getattr(self, "assembly_combined_shape", None)
        if target_shape is None:
            target_shape = getattr(self, "current_shape", None)
        if target_shape is None:
            self.log("倒圆角选面：未找到可选择的形体。请先完成组合。")
            return False
        
        if not hasattr(self, "display"):
            self.log("倒圆角选面：display 未初始化。")
            return False
        
        # 获取视图
        view = getattr(self.display, "View", None)
        if view is None:
            self.log("倒圆角选面：视图未初始化。")
            return False
        
        x = int(pos.x())
        y = int(pos.y())
        
        try:
            # 首先尝试射线投射
            face = self._find_face_by_ray_cast(target_shape, x, y, view)
            
            # 如果射线投射失败，使用索引选择策略
            if face is None:
                face = self._select_next_available_face(target_shape)
            
            if face is not None:
                self.handle_fillet_pick([face])
                return True
            else:
                self.log("倒圆角选面：未找到可用的面。")
                return False
                
        except Exception as e:
            self.log(f"倒圆角选面失败：{e}")
            return False
    
    def _select_next_available_face(self, shape):
        """选择下一个可用的面（排除已选择的面）。
        
        维护一个面列表索引，每次点击选择下一个未被选中的面。
        """
        from OCC.Core.GProp import GProp_GProps
        from OCC.Core.BRepGProp import brepgprop_SurfaceProperties
        
        # 初始化面列表缓存
        if not hasattr(self, "_all_faces_cache") or self._all_faces_cache is None:
            self._all_faces_cache = []
            self._face_selection_index = 0
            
            # 收集所有面并按面积排序（从大到小）
            exp = TopExp_Explorer(shape, TopAbs_FACE)
            face_areas = []
            
            while exp.More():
                try:
                    face = topods.Face(exp.Current())
                    props = GProp_GProps()
                    brepgprop_SurfaceProperties(face, props)
                    area = props.Mass()
                    face_areas.append((face, area))
                except Exception:
                    pass
                exp.Next()
            
            # 按面积从大到小排序
            face_areas.sort(key=lambda x: x[1], reverse=True)
            self._all_faces_cache = [f[0] for f in face_areas]
            self.log(f"已缓存 {len(self._all_faces_cache)} 个面（按面积排序）")
        
        # 获取已选择的面
        selected_faces = getattr(self, "assembly_fillet_faces", [])
        
        # 查找下一个未被选中的面
        attempts = 0
        max_attempts = len(self._all_faces_cache)
        
        while attempts < max_attempts:
            idx = self._face_selection_index % len(self._all_faces_cache)
            candidate = self._all_faces_cache[idx]
            self._face_selection_index += 1
            attempts += 1
            
            # 检查是否已被选中
            is_selected = False
            for existing in selected_faces:
                try:
                    if existing.IsSame(candidate):
                        is_selected = True
                        break
                except Exception:
                    pass
            
            if not is_selected:
                self.log(f"选择第 {idx + 1} 个面（共 {len(self._all_faces_cache)} 个）")
                return candidate
        
        self.log("所有面都已被选中")
        return None
    
    def _find_face_by_ray_cast(self, shape, screen_x, screen_y, view):
        """通过射线投射找到屏幕坐标对应的面。
        
        完全不使用 OCC 的交互选择机制，只使用纯几何计算。
        兼容不同版本的 pythonocc View API。
        """
        from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Lin, gp_Vec
        from OCC.Core.BRepIntCurveSurface import BRepIntCurveSurface_Inter
        from OCC.Core.GeomAdaptor import GeomAdaptor_Curve
        from OCC.Core.Geom import Geom_Line
        from OCC.Core.Bnd import Bnd_Box
        from OCC.Core.BRepBndLib import brepbndlib_Add
        
        try:
            # 首先获取形体的边界框，用于估算射线参数
            shape_box = Bnd_Box()
            brepbndlib_Add(shape, shape_box)
            xmin, ymin, zmin, xmax, ymax, zmax = shape_box.Get()
            shape_center = gp_Pnt((xmin + xmax) / 2, (ymin + ymax) / 2, (zmin + zmax) / 2)
            shape_size = max(xmax - xmin, ymax - ymin, zmax - zmin)
            
            # 输出形体边界框，便于调试
            self.log(f"形体边界框: X[{xmin:.1f}, {xmax:.1f}] Y[{ymin:.1f}, {ymax:.1f}] Z[{zmin:.1f}, {zmax:.1f}]")
            
            # 尝试多种方式获取 3D 坐标
            x3d, y3d, z3d = None, None, None
            
            # 方式 1：调用返回元组的 Convert
            try:
                result = view.Convert(int(screen_x), int(screen_y))
                if isinstance(result, (tuple, list)) and len(result) >= 3:
                    x3d, y3d, z3d = float(result[0]), float(result[1]), float(result[2])
                    self.log(f"Convert 方式1成功: ({x3d:.2f}, {y3d:.2f}, {z3d:.2f})")
            except Exception as e1:
                self.log(f"Convert 方式1失败: {e1}")
            
            # 方式 2：尝试使用 ConvertToGrid（某些版本）
            if x3d is None:
                try:
                    result = view.ConvertToGrid(int(screen_x), int(screen_y))
                    if isinstance(result, (tuple, list)) and len(result) >= 3:
                        x3d, y3d, z3d = float(result[0]), float(result[1]), float(result[2])
                        self.log(f"ConvertToGrid 成功: ({x3d:.2f}, {y3d:.2f}, {z3d:.2f})")
                except Exception as e2:
                    pass
            
            # 方式 3：如果无法获取精确坐标，使用形体中心作为目标点
            if x3d is None:
                self.log("使用形体中心作为射线目标")
                x3d, y3d, z3d = shape_center.X(), shape_center.Y(), shape_center.Z()
            
            # 获取视图的眼点位置
            eye_x, eye_y, eye_z = None, None, None
            
            # 尝试获取眼点
            try:
                eye_result = view.Eye()
                if isinstance(eye_result, (tuple, list)) and len(eye_result) >= 3:
                    eye_x, eye_y, eye_z = float(eye_result[0]), float(eye_result[1]), float(eye_result[2])
                    self.log(f"Eye 方式1成功: ({eye_x:.2f}, {eye_y:.2f}, {eye_z:.2f})")
            except Exception:
                pass
            
            # 如果无法获取眼点，估算一个
            if eye_x is None:
                # 使用形体尺寸来估算眼点距离
                eye_distance = shape_size * 3
                # 假设从正前方观察（Z 轴负方向）
                eye_x = x3d
                eye_y = y3d
                eye_z = z3d + eye_distance
                self.log(f"估算眼点: ({eye_x:.2f}, {eye_y:.2f}, {eye_z:.2f})")
            
            # 构造射线
            ray_origin = gp_Pnt(eye_x, eye_y, eye_z)
            target_point = gp_Pnt(x3d, y3d, z3d)
            
            dir_vec = gp_Vec(ray_origin, target_point)
            if dir_vec.Magnitude() < 1e-6:
                self.log("射线方向无效")
                return None
            
            ray_dir = gp_Dir(dir_vec)
            ray_line = gp_Lin(ray_origin, ray_dir)
            
            # 使用 BRepIntCurveSurface_Inter 进行射线与形体的交点计算
            geom_line = Geom_Line(ray_line)
            curve = GeomAdaptor_Curve(geom_line)
            
            intersector = BRepIntCurveSurface_Inter()
            intersector.Init(shape, curve, 1e-6)
            
            closest_face = None
            min_dist = float("inf")
            intersection_count = 0
            
            while intersector.More():
                try:
                    pnt = intersector.Pnt()
                    face = intersector.Face()
                    dist = ray_origin.Distance(pnt)
                    intersection_count += 1
                    if dist < min_dist:
                        min_dist = dist
                        closest_face = face
                except Exception:
                    pass
                intersector.Next()
            
            self.log(f"找到 {intersection_count} 个交点")
            
            if closest_face is not None:
                self.log(f"射线投射成功，最近交点距离: {min_dist:.2f}")
                return closest_face
            
        except Exception as e:
            self.log(f"射线投射异常: {e}")
        
        # 射线投射失败，返回 None，让调用者使用备选方案
        return None
    
    def _find_face_by_bbox(self, shape, screen_x, screen_y, view):
        """通过边界框检测找到最接近的面（备选方案）。
        
        当射线投射失败时，返回形体中面积最大的面（通常是最"主要"的面）。
        """
        from OCC.Core.Bnd import Bnd_Box
        from OCC.Core.BRepBndLib import brepbndlib_Add
        from OCC.Core.GProp import GProp_GProps
        from OCC.Core.BRepGProp import brepgprop_SurfaceProperties
        
        # 遍历形体中的所有面，选择面积最大的面
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        largest_face = None
        max_area = 0.0
        face_count = 0
        
        while exp.More():
            try:
                face = topods.Face(exp.Current())
                face_count += 1
                
                # 计算面的面积
                props = GProp_GProps()
                brepgprop_SurfaceProperties(face, props)
                area = props.Mass()
                
                if area > max_area:
                    max_area = area
                    largest_face = face
                    
            except Exception:
                pass
            
            exp.Next()
        
        self.log(f"边界框检测：找到 {face_count} 个面，最大面积: {max_area:.2f}")
        
        if largest_face is not None:
            self.log("返回面积最大的面")
        
        return largest_face

    def clear_assembly_fillet_edges(self):
        """清空倒圆角选面/选边缓存。"""
        if hasattr(self, "display"):
            for ais in getattr(self, "assembly_fillet_ais", []):
                try:
                    self.display.Context.Remove(ais, False)
                except Exception:
                    pass
            try:
                self.display.Repaint()
            except Exception:
                pass
        self.assembly_fillet_edges = []
        self.assembly_fillet_faces = []
        self.assembly_fillet_ais = []
        # 清除面索引缓存，下次重新开始
        self._all_faces_cache = None
        self._face_selection_index = 0
        self.log("已清空倒圆角选择。")

    def _coerce_face(self, shape):
        """将选中对象尝试转换为 TopoDS_Face。"""
        if shape is None:
            return None
        if hasattr(shape, "Shape"):
            try:
                shape = shape.Shape()
            except Exception:
                return None
        try:
            if shape.ShapeType() != TopAbs_FACE:
                return None
        except Exception:
            return None
        try:
            return topods.Face(shape)
        except Exception:
            return shape

    def handle_fillet_pick(self, shapes):
        """处理 OCC 原生选面回调。"""
        if not shapes:
            return
        if not isinstance(shapes, (list, tuple)):
            shapes = [shapes]
        face = None
        for candidate in reversed(shapes):
            face = self._coerce_face(candidate)
            if face is not None:
                break
        if face is None:
            self.log("倒圆角选面：未识别到面，请直接点击面。")
            return
        self._add_fillet_face(face)

    def _add_fillet_face(self, face):
        """添加一张面到倒圆角选面缓存。"""
        if face is None:
            return
        if len(self.assembly_fillet_faces) >= 2:
            self.log("已选择两面，请先应用倒圆角或清空选择。")
            return
        for existing in self.assembly_fillet_faces:
            try:
                if existing.IsSame(face):
                    self.log("请选另一面。")
                    return
            except Exception:
                continue
        self.assembly_fillet_faces.append(face)
        self.log(f"已选择倒圆角面：{len(self.assembly_fillet_faces)}/2。")
        if len(self.assembly_fillet_faces) >= 2:
            self.log("已选择两面，点击“应用倒圆角”将提取公共边。")

    def _resolve_fillet_edges_from_faces(self):
        """由两相邻面提取公共边，并写入倒圆角边集合。"""
        if len(self.assembly_fillet_faces) < 2:
            return 0
        face_a, face_b = self.assembly_fillet_faces[:2]
        self.assembly_fillet_faces = []
        edges = find_common_edges_between_faces(face_a, face_b)
        if not edges:
            self.log("所选两面没有公共边，请重新选择相邻面。")
            return 0
        added = 0
        for edge in edges:
            before = len(self.assembly_fillet_edges)
            self._add_fillet_edge(edge)
            if len(self.assembly_fillet_edges) > before:
                added += 1
        if added:
            self.log(f"已从相邻面提取公共边：{added} 条。")
        return added

    def _add_fillet_edge(self, edge):
        """添加倒圆角边（去重）。"""
        if edge is None:
            return
        for existing in self.assembly_fillet_edges:
            try:
                if existing.IsSame(edge):
                    return
            except Exception:
                continue
        self.assembly_fillet_edges.append(edge)

    def _apply_assembly_fillet_surface_blend_legacy(self):
        """对组合装配应用真实双侧裁剪的曲面过渡算法。"""
        if self.assembly_blade_shape is None or self.assembly_root_shape is None:
            QMessageBox.information(self, "提示", "请先导入叶身与叶根/围带。")
            return

        fillet_radius = 0.0
        tolerance = 1.0e-4
        if hasattr(self, "assembly_fillet_spin"):
            try:
                fillet_radius = float(self.assembly_fillet_spin.value())
            except Exception:
                fillet_radius = 0.0
        if hasattr(self, "assembly_blend_tolerance_spin"):
            try:
                tolerance = float(self.assembly_blend_tolerance_spin.value())
            except Exception:
                tolerance = 1.0e-4
        if fillet_radius <= 0.0:
            QMessageBox.information(self, "提示", "过渡圆角为 0，未执行曲面过渡。")
            return

        try:
            self.log(
                f"开始执行 SurfaceBlendFillet，基础偏移距离={fillet_radius:.3f} mm，容差={tolerance:.6f}"
            )
            span_axis = (
                self._resolve_surface_blend_span_axis()
                if hasattr(self, "_resolve_surface_blend_span_axis")
                else (0.0, 0.0, 1.0)
            )
            self.log(
                f"SurfaceBlend 展向轴: ({span_axis[0]:.4f}, {span_axis[1]:.4f}, {span_axis[2]:.4f})"
            )
            trim_only = self._surface_blend_trim_only_enabled()
            use_energy_patch = False
            if hasattr(self, "assembly_energy_patch_checkbox"):
                try:
                    use_energy_patch = bool(self.assembly_energy_patch_checkbox.isChecked())
                except Exception:
                    use_energy_patch = False

            self.log(f"SurfaceBlend 模式: {'仅裁剪展示' if trim_only else '完整补面缝合'}")
            self.log(f"SurfaceBlend 补面模式: {'圆弧导引补面' if use_energy_patch else '默认补面'}")

            blended_shape = None
            meta = None
            guide_preview_items = []
            lambda_preview_items = []
            preview_curve_items = []

            # 圆弧导引补面开启时：先显示 guide/λ 截面，再执行完整补面与缝合。
            if use_energy_patch and not trim_only:
                try:
                    _, preview_meta = apply_surface_blend_transition(
                        blade_shape=self.assembly_blade_shape,
                        root_shape=self.assembly_root_shape,
                        radius=fillet_radius,
                        tolerance=tolerance,
                        logger=self.log,
                        trim_only=True,
                        span_axis=span_axis,
                        use_energy_patch=True,
                    )
                    guide_preview_items = list((preview_meta or {}).get("guide_preview_items") or [])
                    lambda_preview_items = list((preview_meta or {}).get("lambda_preview_items") or [])
                    preview_curve_items = list(guide_preview_items) + list(lambda_preview_items)
                    if hasattr(self, "_display_surface_blend_preview_items"):
                        shown_curves = int(
                            self._display_surface_blend_preview_items(
                                preview_curve_items,
                                only_guides=True,
                                clear_existing=True,
                            )
                        )
                    else:
                        shown_curves = 0
                    self.log(
                        "圆弧导引补面：已显示导引/λ截面网格，"
                        f"guide={len(guide_preview_items)}，λ={len(lambda_preview_items)}，显示={shown_curves}"
                    )
                    try:
                        QApplication.processEvents()
                    except Exception:
                        pass
                except Exception as preview_exc:
                    self.log(f"圆弧导引网格预显示失败，继续执行补面: {preview_exc}")

            if not trim_only:
                try:
                    blended_shape, meta = apply_surface_blend_transition(
                        blade_shape=self.assembly_blade_shape,
                        root_shape=self.assembly_root_shape,
                        radius=fillet_radius,
                        tolerance=tolerance,
                        logger=self.log,
                        trim_only=False,
                        span_axis=span_axis,
                        use_energy_patch=use_energy_patch,
                    )
                except Exception as blend_exc:
                    self.log(f"完整补面缝合失败，退回裁剪态展示: {blend_exc}")
                    trim_only = True
            if trim_only:
                blended_shape, meta = apply_surface_blend_transition(
                    blade_shape=self.assembly_blade_shape,
                    root_shape=self.assembly_root_shape,
                    radius=fillet_radius,
                    tolerance=tolerance,
                    logger=self.log,
                    trim_only=True,
                    span_axis=span_axis,
                    use_energy_patch=use_energy_patch,
                )
                if use_energy_patch:
                    guide_preview_items = list((meta or {}).get("guide_preview_items") or [])
                    lambda_preview_items = list((meta or {}).get("lambda_preview_items") or [])
                    preview_curve_items = list(guide_preview_items) + list(lambda_preview_items)
                    if guide_preview_items:
                        self.log(
                            f"圆弧导引补面曲线采用裁剪后拓扑上下文，"
                            f"guide={len(guide_preview_items)}，λ截面={len(lambda_preview_items)}"
                        )
                    else:
                        self.log("裁剪后导引线为空，退回旧预览提取路径")
                        try:
                            import os
                            from core.algo.fillet_algo import preview_surface_blend_boundaries

                            old_preview_guides = os.environ.get("BLADE_PREVIEW_GUIDES")
                            os.environ["BLADE_PREVIEW_GUIDES"] = "1"
                            try:
                                all_preview_items = preview_surface_blend_boundaries(
                                    blade_shape=self.assembly_blade_shape,
                                    root_shape=self.assembly_root_shape,
                                    radius=fillet_radius,
                                    tolerance=tolerance,
                                    logger=self.log,
                                    span_axis=span_axis,
                                )
                            finally:
                                if old_preview_guides is None:
                                    os.environ.pop("BLADE_PREVIEW_GUIDES", None)
                                else:
                                    os.environ["BLADE_PREVIEW_GUIDES"] = old_preview_guides
                            guide_preview_items = [
                                item
                                for item in list(all_preview_items or [])
                                if (
                                    ("guide" in str(item.get("label", "")).strip().lower())
                                    or ("lambda" in str(item.get("label", "")).strip().lower())
                                    or ("λ=" in str(item.get("label", "")).strip().lower())
                                    or ("位=" in str(item.get("label", "")).strip().lower())
                                )
                            ]
                            preview_curve_items = list(guide_preview_items)
                        except Exception as guide_exc:
                            self.log(f"导引曲线提取失败: {guide_exc}")
                    if not preview_curve_items:
                        preview_curve_items = list(guide_preview_items) + list(lambda_preview_items)
            self.assembly_combined_shape = blended_shape
            self.assembly_result_shapes = []
            self.assembly_transition_meta = {
                "pipeline": "surface_blend_transition",
                "shape_kind": "solid" if int(blended_shape.ShapeType()) == 2 else "shape",
                "radius": fillet_radius,
                "tolerance": tolerance,
                "use_energy_patch": bool(use_energy_patch),
                "energy_guides_only_mode": bool(use_energy_patch and bool(trim_only)),
                "arc_guide_patch_mode": bool(use_energy_patch),
                **dict(meta or {}),
            }

            result_path = None
            if hasattr(self, "_next_cache_path"):
                result_path = self._next_cache_path("assembly")
            if result_path:
                write_brep(blended_shape, result_path)
                self.log(f"曲面过渡完成，已缓存: {result_path}")
                if hasattr(self, "_save_params_sidecar"):
                    try:
                        def _sidecar_safe(value, depth=0):
                            if depth > 8:
                                return None
                            if value is None or isinstance(value, (str, int, float, bool)):
                                return value
                            if hasattr(value, "ShapeType"):
                                return None
                            if isinstance(value, dict):
                                out = {}
                                for key, val in value.items():
                                    if str(key) in {"guide_preview_items", "lambda_preview_items"}:
                                        continue
                                    safe_val = _sidecar_safe(val, depth + 1)
                                    if safe_val is not None:
                                        out[str(key)] = safe_val
                                return out
                            if isinstance(value, (list, tuple)):
                                out = []
                                for item in value:
                                    safe_item = _sidecar_safe(item, depth + 1)
                                    if safe_item is not None:
                                        out.append(safe_item)
                                return out
                            return None

                        safe_meta = _sidecar_safe(self.assembly_transition_meta, 0) or {}
                        self._save_params_sidecar(
                            result_path,
                            {
                                "transition_type": (
                                    "surface_blend_trim_only"
                                    if self.assembly_transition_meta.get("trim_only")
                                    else "surface_blend_transition"
                                ),
                                "radius": fillet_radius,
                                "tolerance": tolerance,
                                "meta": safe_meta,
                            },
                        )
                    except Exception as sidecar_exc:
                        self.log(f"过渡参数 sidecar 保存失败: {sidecar_exc}")
                if hasattr(self, "_sync_assembly_path_edits"):
                    self._sync_assembly_path_edits()

            if self.assembly_fillet_edges:
                self.clear_assembly_fillet_edges()

            interface_count = int(self.assembly_transition_meta.get("interface_count", 0))
            if self.assembly_transition_meta.get("trim_only"):
                self.log(f"已完成 {interface_count} 个接口的裁剪态展示（未补面/未缝合）。")
                if hasattr(self, "_refresh_assembly_display"):
                    self._refresh_assembly_display(show_result=True)
                if use_energy_patch:
                    shown_curves = 0
                    if hasattr(self, "_display_surface_blend_preview_items"):
                        try:
                            shown_curves = int(
                                self._display_surface_blend_preview_items(
                                    preview_curve_items,
                                    only_guides=True,
                                    clear_existing=True,
                                )
                            )
                        except Exception as disp_exc:
                            self.log(f"导引曲线显示失败: {disp_exc}")
                    self.log(
                        f"圆弧导引补面模式：已显示 {shown_curves} 条导引/λ截面曲线"
                        f"（guide={len(guide_preview_items)}, λ={len(lambda_preview_items)}，仅裁剪，不执行补面）。"
                    )
                return True
            self.log(f"已完成 {interface_count} 个接口的曲面过渡重构。")
            for interface_meta in self.assembly_transition_meta.get("interfaces", []):
                label = interface_meta.get("label", interface_meta.get("interface_id", "Interface"))
                for segment in interface_meta.get("segments", []):
                    self.log(
                        f"{label} / {segment.get('segment')}: "
                        f"blade={segment.get('blade_continuity')} "
                        f"root={segment.get('root_continuity')} "
                        f"guide={segment.get('guide_continuity')}"
                    )

            if hasattr(self, "_refresh_assembly_display"):
                self._refresh_assembly_display(show_result=True)
            if use_energy_patch and hasattr(self, "_display_surface_blend_preview_items"):
                try:
                    self._display_surface_blend_preview_items(
                        [],
                        only_guides=True,
                        clear_existing=True,
                    )
                    self.log("圆弧导引补面：补面缝合完成，已自动清除导引/λ截面网格显示。")
                except Exception as clear_exc:
                    self.log(f"导引网格清理失败: {clear_exc}")
            return True
        except Exception as exc:
            self.log(f"镜面过渡失败，已保留未过渡的组合结果: {exc}")
            raise

    def apply_assembly_fillet(self):
        """对组合装配应用真实曲面过渡，必要时退回 structured 兜底。"""
        try:
            return (
                self._apply_assembly_fillet_surface_blend_legacy()
                if self._prefer_real_surface_blend_path()
                else self._apply_assembly_fillet_structured_default()
            )
        except Exception as legacy_exc:
            if self._prefer_real_surface_blend_path():
                self.log(
                    "真实 shell-shell 曲面过渡失败，已保留当前正确装配预览，不再退回会重建错误叶根/围带的 structured support-shell 兜底。"
                )
                self.log(f"真实 shell-shell 过渡失败详情: {legacy_exc}")
                QMessageBox.critical(self, "曲面过渡失败", f"真实 shell-shell 曲面过渡失败:\n{legacy_exc}")
                return False
            if not self._use_legacy_surface_blend_by_default():
                raise
            self.log(f"真实接口曲面过渡失败，退回 structured 兜底: {legacy_exc}")

        if self.assembly_blade_shape is None or self.assembly_root_shape is None:
            QMessageBox.information(self, "提示", "请先导入叶身与叶根/围带。")
            return

        fillet_radius = 0.0
        tolerance = 1.0e-4
        if hasattr(self, "assembly_fillet_spin"):
            try:
                fillet_radius = float(self.assembly_fillet_spin.value())
            except Exception:
                fillet_radius = 0.0
        if hasattr(self, "assembly_blend_tolerance_spin"):
            try:
                tolerance = float(self.assembly_blend_tolerance_spin.value())
            except Exception:
                tolerance = 1.0e-4
        if fillet_radius <= 0.0:
            QMessageBox.information(self, "提示", "过渡圆角为 0，未执行曲面过渡。")
            return

        try:
            self.log(
                f"开始执行 structured 曲面过渡兜底，基础偏移距离={fillet_radius:.3f} mm，容差={tolerance:.6f}"
            )
            blended_shape, meta = self._build_structured_transition_result(
                radius=fillet_radius,
                tolerance=tolerance,
            )
            self.assembly_combined_shape = blended_shape
            self.assembly_result_shapes = []
            self.assembly_transition_meta = dict(meta or {})

            result_path = None
            if hasattr(self, "_next_cache_path"):
                result_path = self._next_cache_path("assembly")
            if result_path:
                write_brep(blended_shape, result_path)
                self.log(f"Structured 曲面过渡完成，已缓存: {result_path}")
                if hasattr(self, "_save_params_sidecar"):
                    try:
                        self._save_params_sidecar(
                            result_path,
                            {
                                "transition_type": "structured_curvature_transition_shell",
                                "radius": fillet_radius,
                                "tolerance": tolerance,
                                "meta": self.assembly_transition_meta,
                            },
                        )
                    except Exception as sidecar_exc:
                        self.log(f"过渡参数 sidecar 保存失败: {sidecar_exc}")
                if hasattr(self, "_sync_assembly_path_edits"):
                    self._sync_assembly_path_edits()

            if self.assembly_fillet_edges:
                self.clear_assembly_fillet_edges()

            interface_count = int(self.assembly_transition_meta.get("interface_count", 0))
            self.log(f"已完成 {interface_count} 个接口的 structured 曲面过渡重构。")
            if self.assembly_transition_meta.get("occ_warning_count"):
                self.log(f"OCC 后端编译 warning: {self.assembly_transition_meta.get('occ_warning_count')}")
            for warning in self.assembly_transition_meta.get("occ_warnings", []):
                self.log(f"OCC warning: {warning}")
            for interface_meta in self.assembly_transition_meta.get("interfaces", []):
                label = interface_meta.get("label", interface_meta.get("interface_id", "Interface"))
                for segment in interface_meta.get("segments", []):
                    self.log(
                        f"{label} / {segment.get('segment')}: "
                        f"blade={segment.get('blade_continuity')} "
                        f"root={segment.get('root_continuity')} "
                        f"guide={segment.get('guide_continuity')}"
                    )

            if hasattr(self, "_refresh_assembly_display"):
                self._refresh_assembly_display(show_result=True)
        except Exception as exc:
            self.log(f"Structured 曲面过渡失败，已保留未过渡的组合结果: {exc}")
