# -*- coding: utf-8 -*-
import math
from types import SimpleNamespace

import numpy as np

from OCC.Core.AIS import AIS_Shape
try:
    from OCC.Core.AIS import AIS_LengthDimension
except ImportError:
    from OCC.Core.PrsDim import PrsDim_LengthDimension as AIS_LengthDimension
try:
    from OCC.Core.AIS import AIS_AngleDimension
except ImportError:
    from OCC.Core.PrsDim import PrsDim_AngleDimension as AIS_AngleDimension

from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB, Quantity_NOC_YELLOW
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax3, gp_Pln, gp_Vec
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace
from OCC.Core.Prs3d import Prs3d_LineAspect
from OCC.Core.Aspect import Aspect_TOL_DASH, Aspect_TOL_SOLID, Aspect_TOL_DOTDASH

# 自动标注混入：生成尺寸标注与技术要求文本
# 自动标注混入：统一生成尺寸与技术要求
class AutoDimensionMixin:

    def _build_dimension_sections_from_structured_model(self):
        structured_model = getattr(self, "current_structured_blade_model", None)
        if structured_model is None:
            return []
        section_records = getattr(structured_model, "section_records", ()) or ()
        sections = []
        for record in section_records:
            profile = np.asarray(getattr(record, "full_profile_3d", ()), dtype=float)
            if profile.ndim != 2 or profile.shape[0] < 2:
                continue
            ps_points = np.asarray(getattr(record, "ps_points_3d", ()), dtype=float)
            ss_points = np.asarray(getattr(record, "ss_points_3d", ()), dtype=float)
            section = SimpleNamespace(
                section_id=str(getattr(record, "section_id", "")),
                x_coords=profile[:, 0].astype(float),
                y_coords=profile[:, 1].astype(float),
                pressure_side=(
                    ps_points[:, 0].astype(float),
                    ps_points[:, 1].astype(float),
                ) if ps_points.ndim == 2 and ps_points.shape[0] >= 2 else None,
                suction_side=(
                    ss_points[:, 0].astype(float),
                    ss_points[:, 1].astype(float),
                ) if ss_points.ndim == 2 and ss_points.shape[0] >= 2 else None,
                geometry=getattr(record, "metadata", {}).get("geometry"),
            )
            sections.append((float(getattr(record, "z", 0.0)), section))
        return sections

    def _resolve_blade_dimension_source(self):
        structured_sections = self._build_dimension_sections_from_structured_model()
        if structured_sections:
            return SimpleNamespace(source="structured", sections=structured_sections), structured_sections
        blade = getattr(self, "current_blade", None)
        sections = blade.sections if blade is not None and hasattr(blade, "sections") else []
        if sections:
            return blade, list(sections)
        return None, []

    # 执行自动标注流程
    def auto_dimension(self, clear_context=True):
        """
        自动标注：几何尺寸用 AIS 尺寸对象生成，非几何参数整理为技术要求文本。
        """
        blade, sections = self._resolve_blade_dimension_source()
        if blade is None:
            self.log("请先生成 3D 模型再进行自动标注。")
            return

        # 汇总参数与截面信息
        params_3d = self.get_3d_params()
        section_count = len(sections)
        height = sections[-1][0] - sections[0][0] if section_count > 1 else 0.0
        idx_a, idx_b = self._resolve_stagger_indices(params_3d, section_count)
        stagger_angles = self._interpolate_stagger_angles(
            section_count,
            idx_a,
            params_3d["stagger_angle_a"],
            idx_b,
            params_3d["stagger_angle_b"],
        )
        root_stagger = float(stagger_angles[0]) if section_count else params_3d["stagger_angle_a"]
        tip_stagger = float(stagger_angles[-1]) if section_count else params_3d["stagger_angle_b"]

        # 自动生成技术要求文本（非几何 PMI）
        a_label = "auto" if params_3d["stagger_index_a"] <= 0 else str(params_3d["stagger_index_a"])
        b_label = "auto" if params_3d["stagger_index_b"] <= 0 else str(params_3d["stagger_index_b"])
        
        rot_idx = params_3d.get("handedness", 0)
        rot_str = "Left (Lx)" if rot_idx == 1 else "Right (Rx)"
        
        tech_lines = [
            f"Sections: {section_count}",
            f"Rotation: {rot_str}",
            f"Spacing: {params_3d['spacing']:.3f} mm",
            f"Height: {height:.3f} mm",
            f"Ref A Radius: {params_3d.get('axis_dist_a', 0.0):.3f} mm",
            "Stagger: Linear Interpolation",
        ]
        tech_text = "\n".join(tech_lines)
        self.note_area.setPlainText(tech_text)
        self.last_tech_text = tech_text

        # 清理旧标注，保留当前形状
        try:
            if hasattr(self.display, "Context"):
                if clear_context:
                    self.display.Context.RemoveAll(False)
                if getattr(self, "current_shape", None) is not None and clear_context:
                    self.current_shape_ais = self._display_blade_shape(self.current_shape, update=False)
                self._refresh_view_decorations()
        except Exception as e:
            self.log(f"娓呯悊鏃ф爣娉ㄥけ璐? {e}")

        # 初始化标注缓存
        dimension_meta = []
        self.auto_dim_objects = []
        self.auto_dim_map = {}
        self.auto_plane_objects = []

        # 3D 注释文本（PMI 面板）由 apply_manual_note 统一处理

        # 统一颜色对象（PrsDim/AIS 都接受 Quantity_Color）
        yellow_color = Quantity_Color(Quantity_NOC_YELLOW)
        gray = Quantity_Color(0.65, 0.65, 0.65, Quantity_TOC_RGB)
        green = Quantity_Color(0.2, 0.9, 0.2, Quantity_TOC_RGB)

        # 截面基准平面
        if sections:
            try:
                all_x = np.concatenate([s.x_coords for _, s in sections])
                all_y = np.concatenate([s.y_coords for _, s in sections])
                x_min = float(np.min(all_x))
                x_max = float(np.max(all_x))
                y_min = float(np.min(all_y))
                y_max = float(np.max(all_y))
                span = max(x_max - x_min, y_max - y_min)
                margin = max(span * 0.1, 5.0)
                plane_xmin = x_min - margin
                plane_xmax = x_max + margin
                plane_ymin = y_min - margin
                plane_ymax = y_max + margin

                plane_color = Quantity_Color(0.3, 0.6, 0.9, Quantity_TOC_RGB)
                for z, _section in sections:
                    plane = gp_Pln(gp_Ax3(gp_Pnt(0.0, 0.0, float(z)), gp_Dir(0, 0, 1)))
                    face = BRepBuilderAPI_MakeFace(plane, plane_xmin, plane_xmax, plane_ymin, plane_ymax).Face()
                    ais_plane = AIS_Shape(face)
                    ais_plane.SetColor(plane_color)
                    if hasattr(ais_plane, "SetTransparency"):
                        ais_plane.SetTransparency(0.85)
                    self.display.Context.Display(ais_plane, True)
                    self._activate_selectable(ais_plane)
                    self.auto_plane_objects.append(ais_plane)
            except Exception as e:
                self.log(f"鎴潰鍩哄噯骞抽潰鐢熸垚澶辫触: {e}")

        # 获取截面包围盒，用于标注定位
        try:
            if sections:
                all_x = np.concatenate([s.x_coords for _, s in sections])
                all_y = np.concatenate([s.y_coords for _, s in sections])
                x_min, x_max = float(np.min(all_x)), float(np.max(all_x))
                y_min, y_max = float(np.min(all_y)), float(np.max(all_y))
            else:
                x_min, x_max, y_min, y_max = -50, 50, -50, 50
        except Exception:
             x_min, x_max, y_min, y_max = -50, 50, -50, 50

        # 几何标注：高度（带飞出距离与延伸线） & 半径标注
        try:
            if sections:
                z_start = float(sections[0][0])
                z_end = float(sections[-1][0])
                
                # 高度标注：尺寸线放在包围盒外侧，避免遮挡
                margin = max((x_max - x_min) * 0.2, 10.0)
                dim_x = x_min - margin
                dim_y = (y_min + y_max) / 2.0
                
                p1 = gp_Pnt(dim_x, dim_y, z_start)
                p2 = gp_Pnt(dim_x, dim_y, z_end)
                
                # 选择法向为 Y 的标注平面，使文字落在 XZ 平面附近便于阅读
                dim_plane = gp_Pln(gp_Ax3(gp_Pnt(dim_x, dim_y, 0), gp_Dir(0, 1, 0)))
                
                dim_height = AIS_LengthDimension(p1, p2, dim_plane)
                dim_height.SetFlyout(margin)  # 飞出距离：把尺寸线推离模型
                dim_height.SetColor(yellow_color)
                self.display.Context.Display(dim_height, True)
                
                dim_meta = {
                    "name": "Blade Height",
                    "value": abs(z_end - z_start),
                    "unit": "mm",
                    "dim_type": "linear",
                    "points": [(p1.X(), p1.Y(), p1.Z()), (p2.X(), p2.Y(), p2.Z())],
                }
                dimension_meta.append(dim_meta)
                self._register_auto_dim(dim_height, dim_meta)

                # 基准截面 A/B 的半径标注（Z=0 到 Z_ref 的距离）
                
                ref_indices = [
                    ("A", min(max(idx_a, 0), section_count - 1)), 
                    ("B", min(max(idx_b, 0), section_count - 1))
                ]
                
                # 将半径标注挪到另一侧（例如 x_max 外侧）
                dim_x_rad = x_max + margin
                
                for i, (label, r_idx) in enumerate(ref_indices):
                    z_ref = float(sections[r_idx][0])
                    p_origin = gp_Pnt(dim_x_rad, dim_y, 0.0)  # 铏氭嫙鍘熺偣鎶曞奖
                    p_ref = gp_Pnt(dim_x_rad, dim_y, z_ref)
                    
                    if abs(z_ref) < 1e-3:
                        continue  # Z 非 0 时不标注
                    
                    dim_rad = AIS_LengthDimension(p_origin, p_ref, dim_plane)
                    
                    # 交错飞出距离，避免 A/B 标注重叠
                    stagger_offset = margin + (i * 15.0) 
                    dim_rad.SetFlyout(stagger_offset)
                    dim_rad.SetColor(yellow_color)
                    # 自定义文本：标明半径符号 R
                    if hasattr(dim_rad, "SetCustomText"):
                        dim_rad.SetCustomText(f"R{label} {z_ref:.2f}")
                    elif hasattr(dim_rad, "SetText"):
                        dim_rad.SetText(f"R{label} {z_ref:.2f}")
                        
                    self.display.Context.Display(dim_rad, True)
                    
                    dim_meta_rad = {
                        "name": f"Radius Ref {label}",
                        "value": z_ref,
                        "unit": "mm",
                        "dim_type": "linear",
                        "points": [(p_origin.X(), p_origin.Y(), p_origin.Z()), (p_ref.X(), p_ref.Y(), p_ref.Z())],
                    }
                    dimension_meta.append(dim_meta_rad)
                    self._register_auto_dim(dim_rad, dim_meta_rad)

        except Exception as e:
            self.log(f"楂樺害/鍗婂緞鏍囨敞澶辫触: {e}")

        # 根部/尖部弦长标注（带飞出距离与延伸线）
        try:
            sections = blade.sections
            if len(sections) >= 2:
                # 根部 - 几何弦长（轮廓上任意两点的最大直线距离）
                z0, s0 = sections[0]
                root_pts = np.column_stack([s0.x_coords, s0.y_coords])
                max_dist = 0.0
                max_i, max_j = 0, 0
                n_pts = len(root_pts)
                for i in range(n_pts):
                    for j in range(i + 1, n_pts):
                        dist = np.linalg.norm(root_pts[j] - root_pts[i])
                        if dist > max_dist:
                            max_dist = dist
                            max_i, max_j = i, j
                p_le_root = gp_Pnt(float(root_pts[max_i, 0]), float(root_pts[max_i, 1]), float(z0))
                p_te_root = gp_Pnt(float(root_pts[max_j, 0]), float(root_pts[max_j, 1]), float(z0))
                plane_root = gp_Pln(gp_Ax3(gp_Pnt(0, 0, z0), gp_Dir(0, 0, 1)))  # ???? Z=z0
                dim_chord_root = AIS_LengthDimension(p_le_root, p_te_root, plane_root)
                flyout_root = max(abs(float(root_pts[max_j, 1])) * 0.5, 30.0)
                dim_chord_root.SetFlyout(flyout_root)
                dim_chord_root.SetColor(yellow_color)
                self.display.Context.Display(dim_chord_root, True)
                root_chord_len = float(max_dist)
                dim_meta = {
                    "name": "Root Chord",
                    "value": root_chord_len,
                    "unit": "mm",
                    "dim_type": "linear",
                    "points": [
                        (p_le_root.X(), p_le_root.Y(), p_le_root.Z()),
                        (p_te_root.X(), p_te_root.Y(), p_te_root.Z()),
                    ],
                }
                dimension_meta.append(dim_meta)
                self._register_auto_dim(dim_chord_root, dim_meta)

                # 尖部 - 几何弦长（轮廓上任意两点的最大直线距离）
                z1, s1 = sections[-1]
                tip_pts = np.column_stack([s1.x_coords, s1.y_coords])
                max_dist = 0.0
                max_i, max_j = 0, 0
                n_pts = len(tip_pts)
                for i in range(n_pts):
                    for j in range(i + 1, n_pts):
                        dist = np.linalg.norm(tip_pts[j] - tip_pts[i])
                        if dist > max_dist:
                            max_dist = dist
                            max_i, max_j = i, j
                p_le_tip = gp_Pnt(float(tip_pts[max_i, 0]), float(tip_pts[max_i, 1]), float(z1))
                p_te_tip = gp_Pnt(float(tip_pts[max_j, 0]), float(tip_pts[max_j, 1]), float(z1))
                plane_tip = gp_Pln(gp_Ax3(gp_Pnt(0, 0, z1), gp_Dir(0, 0, 1)))  # ???? Z=z1
                dim_chord_tip = AIS_LengthDimension(p_le_tip, p_te_tip, plane_tip)
                flyout_tip = max(abs(float(tip_pts[max_j, 1])) * 0.5, 30.0)
                dim_chord_tip.SetFlyout(flyout_tip)
                dim_chord_tip.SetColor(yellow_color)
                self.display.Context.Display(dim_chord_tip, True)
                tip_chord_len = float(max_dist)
                dim_meta = {
                    "name": "Tip Chord",
                    "value": tip_chord_len,
                    "unit": "mm",
                    "dim_type": "linear",
                    "points": [
                        (p_le_tip.X(), p_le_tip.Y(), p_le_tip.Z()),
                        (p_te_tip.X(), p_te_tip.Y(), p_te_tip.Z()),
                    ],
                }
                dimension_meta.append(dim_meta)
                self._register_auto_dim(dim_chord_tip, dim_meta)
        except Exception as e:
            self.log(f"寮﹂暱鏍囨敞澶辫触: {e}")

        # 截面到基准截面 A 的距离标注
        if sections:
            try:
                ref_idx, _ = self._resolve_stagger_indices(params_3d, section_count)
                ref_idx = min(max(ref_idx, 0), section_count - 1)
                z_ref = float(sections[ref_idx][0])

                all_x = np.concatenate([s.x_coords for _, s in sections])
                all_y = np.concatenate([s.y_coords for _, s in sections])
                x_min = float(np.min(all_x))
                x_max = float(np.max(all_x))
                y_min = float(np.min(all_y))
                y_max = float(np.max(all_y))
                span = max(x_max - x_min, y_max - y_min)
                margin = max(span * 0.1, 5.0)
                dim_x = x_max + margin * 1.5
                dim_y = y_max + margin * 1.5

                # 按 Z 排序（截面通常已按 Z 排好）
                # 鍩哄噯椋炲嚭璺濈
                base_flyout = 5.0
                flyout_step = 5.0  # 每个截面递增的飞出距离（mm）
                for idx, (z, section) in enumerate(sections):
                    if abs(float(z) - z_ref) < 1e-6:
                        continue
                    
                    p1 = gp_Pnt(dim_x, dim_y, z_ref)
                    p2 = gp_Pnt(dim_x, dim_y, float(z))
                    
                    dim_plane = gp_Pln(gp_Ax3(p1, gp_Dir(1, 0, 0)))
                    dim = AIS_LengthDimension(p1, p2, dim_plane)
                    
                    # 根据与基准截面的距离递增飞出距离，避免标注重叠
                    steps_away = abs(idx - ref_idx)
                    flyout = base_flyout + (steps_away * flyout_step)
                    
                    if hasattr(dim, "SetFlyout"):
                        dim.SetFlyout(flyout)
                    
                    dim.SetColor(yellow_color)
                    # 尺寸文本保持默认值即可
                    self.display.Context.Display(dim, True)
                    dim_meta = {
                        "name": f"Section {section.section_id} Offset",
                        "value": abs(float(z) - z_ref),
                        "unit": "mm",
                        "dim_type": "linear",
                        "points": [(p1.X(), p1.Y(), p1.Z()), (p2.X(), p2.Y(), p2.Z())],
                    }
                    dimension_meta.append(dim_meta)
                    self._register_auto_dim(dim, dim_meta)
            except Exception as e:
                self.log(f"鎴潰鍒板熀鍑嗘埅闈鏍囨敞澶辫触: {e}")

        # 重心积叠线（点划线）
        if sections:
            try:
                z_values = [float(z) for z, _ in sections]
                z_min = min(z_values)
                z_max = max(z_values)
                spacing = float(params_3d.get("spacing", 0.0))
                if spacing > 1e-6:
                    extend = max(spacing * 0.5, 2.0)
                else:
                    height = max(z_max - z_min, 0.0)
                    extend = max(height * 0.02, 2.0)
                p0 = gp_Pnt(0.0, 0.0, z_min - extend)
                p1 = gp_Pnt(0.0, 0.0, z_max + extend)
                edge = BRepBuilderAPI_MakeEdge(p0, p1).Edge()
                ais = AIS_Shape(edge)
                drawer = ais.Attributes()
                if drawer is not None:
                    drawer.SetLineAspect(Prs3d_LineAspect(gray, Aspect_TOL_DOTDASH, 2))
                ais.SetColor(gray)
                self.display.Context.Display(ais, True)
                if hasattr(self, "_activate_selectable"):
                    self._activate_selectable(ais)
            except Exception as e:
                self.log(f"閲嶅績绉彔绾挎樉绀哄け璐? {e}")

        # 安装角标注（基于参数的解析标注 + 可视辅助线）
        def create_visual_line(p_start, p_end, color, linetype, width=1.0):
            # 构造可视化线条并设置样式
            try:
                vec = gp_Vec(p_start, p_end)
                if vec.Magnitude() < 1e-6:
                    return None
                edge = BRepBuilderAPI_MakeEdge(p_start, p_end).Edge()
                ais = AIS_Shape(edge)
                drawer = ais.Attributes()
                if drawer is not None:
                    drawer.SetLineAspect(Prs3d_LineAspect(color, linetype, width))
                ais.SetColor(color)
                self.display.Context.Display(ais, True)
                if hasattr(self, "_activate_selectable"):
                    self._activate_selectable(ais)
                return edge
            except Exception:
                return None

        try:
            # 构建安装角计算函数
            def build_install_angle(section, z_pos):
                # 读取截面坐标并计算角度
                x_coords = section.x_coords
                y_coords = section.y_coords
                if x_coords is None or y_coords is None:
                    return None
                # 使用几何弦长方法：找到轮廓上距离最远的两点
                pts = np.column_stack([x_coords, y_coords])
                max_dist = 0.0
                max_i, max_j = 0, 0
                n_pts = len(pts)
                for i in range(n_pts):
                    for j in range(i + 1, n_pts):
                        dist = np.linalg.norm(pts[j] - pts[i])
                        if dist > max_dist:
                            max_dist = dist
                            max_i, max_j = i, j
                if max_dist < 1e-6:
                    return None
                # 确保弦长方向的 dx 分量为正（弦长向右），这样与 X 轴夹角必为锐角
                p1 = gp_Pnt(float(pts[max_i, 0]), float(pts[max_i, 1]), float(z_pos))
                p2 = gp_Pnt(float(pts[max_j, 0]), float(pts[max_j, 1]), float(z_pos))
                dx = p2.X() - p1.X()
                dy = p2.Y() - p1.Y()
                # 如果 dx 为负，交换两点使弦长向右
                if dx < 0:
                    p1, p2 = p2, p1
                    dx = -dx
                    dy = -dy
                # 计算与 X 轴的锐角
                angle_rad = math.atan2(abs(dy), abs(dx))
                angle_deg = math.degrees(angle_rad)
                chord_len = max_dist
                # 参考轴：从起点沿 X 正方向
                axis_len = max(chord_len * 1.2, 20.0)
                p_axis = gp_Pnt(p1.X() + axis_len, p1.Y(), p1.Z())
                return p1, p2, p_axis, angle_deg

            if sections and len(sections) >= 2:
                # 基准截面 A 的安装角
                ref_idx_a = min(max(idx_a, 0), section_count - 1)
                z_a, s_a = sections[ref_idx_a]
                ref_a_data = build_install_angle(s_a, z_a)
                if ref_a_data:
                    p_le_a, p_te_a, p_ax_a, angle_a = ref_a_data
                    edge_ax_a = create_visual_line(p_le_a, p_ax_a, gray, Aspect_TOL_DASH, 1.0)
                    edge_ch_a = create_visual_line(p_le_a, p_te_a, green, Aspect_TOL_SOLID, 1.5)
                    if edge_ax_a and edge_ch_a:
                        try:
                            ang_a = AIS_AngleDimension(edge_ax_a, edge_ch_a)
                            plane_a_ang = gp_Pln(gp_Ax3(p_le_a, gp_Dir(0, 0, 1)))
                            if hasattr(ang_a, "SetCustomPlane"):
                                ang_a.SetCustomPlane(plane_a_ang)
                            elif hasattr(ang_a, "SetPlane"):
                                ang_a.SetPlane(plane_a_ang)
                            if hasattr(ang_a, "SetFitIn"):
                                ang_a.SetFitIn(True)
                            if hasattr(ang_a, "SetFlyout"):
                                ang_a.SetFlyout(max(angle_a * 0.2, 20.0))
                            if hasattr(ang_a, "SetCustomText"):
                                ang_a.SetCustomText(f"{angle_a:.2f} deg")
                            elif hasattr(ang_a, "SetText"):
                                ang_a.SetText(f"{angle_a:.2f} deg")
                            ang_a.SetColor(yellow_color)
                            self.display.Context.Display(ang_a, True)
                            dim_meta = {
                                "name": f"Reference Section A (#{ref_idx_a + 1}) Installation Angle",
                                "value": angle_a,
                                "unit": "deg",
                                "dim_type": "angular",
                                "points": [
                                    (p_le_a.X(), p_le_a.Y(), p_le_a.Z()),
                                    (p_ax_a.X(), p_ax_a.Y(), p_ax_a.Z()),
                                    (p_te_a.X(), p_te_a.Y(), p_te_a.Z()),
                                ],
                            }
                            dimension_meta.append(dim_meta)
                            self._register_auto_dim(ang_a, dim_meta)
                        except Exception as e:
                            self.log(f"瀹夎瑙掓爣娉ㄥけ璐?鍩哄噯鎴潰A): {e}")

                # 基准截面 B 的安装角
                ref_idx_b = min(max(idx_b, 0), section_count - 1)
                z_b, s_b = sections[ref_idx_b]
                ref_b_data = build_install_angle(s_b, z_b)
                if ref_b_data:
                    p_le_b, p_te_b, p_ax_b, angle_b = ref_b_data
                    edge_ax_b = create_visual_line(p_le_b, p_ax_b, gray, Aspect_TOL_DASH, 1.0)
                    edge_ch_b = create_visual_line(p_le_b, p_te_b, green, Aspect_TOL_SOLID, 1.5)
                    if edge_ax_b and edge_ch_b:
                        try:
                            ang_b = AIS_AngleDimension(edge_ax_b, edge_ch_b)
                            plane_b_ang = gp_Pln(gp_Ax3(p_le_b, gp_Dir(0, 0, 1)))
                            if hasattr(ang_b, "SetCustomPlane"):
                                ang_b.SetCustomPlane(plane_b_ang)
                            elif hasattr(ang_b, "SetPlane"):
                                ang_b.SetPlane(plane_b_ang)
                            if hasattr(ang_b, "SetFitIn"):
                                ang_b.SetFitIn(True)
                            if hasattr(ang_b, "SetFlyout"):
                                ang_b.SetFlyout(max(angle_b * 0.2, 20.0))
                            if hasattr(ang_b, "SetCustomText"):
                                ang_b.SetCustomText(f"{angle_b:.2f} deg")
                            elif hasattr(ang_b, "SetText"):
                                ang_b.SetText(f"{angle_b:.2f} deg")
                            ang_b.SetColor(yellow_color)
                            self.display.Context.Display(ang_b, True)
                            dim_meta = {
                                "name": f"Reference Section B (#{ref_idx_b + 1}) Installation Angle",
                                "value": angle_b,
                                "unit": "deg",
                                "dim_type": "angular",
                                "points": [
                                    (p_le_b.X(), p_le_b.Y(), p_le_b.Z()),
                                    (p_ax_b.X(), p_ax_b.Y(), p_ax_b.Z()),
                                    (p_te_b.X(), p_te_b.Y(), p_te_b.Z()),
                                ],
                            }
                            dimension_meta.append(dim_meta)
                            self._register_auto_dim(ang_b, dim_meta)
                        except Exception as e:
                            self.log(f"瀹夎瑙掓爣娉ㄥけ璐?鍩哄噯鎴潰B): {e}")
        except Exception as e:
            self.log(f"瀹夎瑙掓爣娉ㄥけ璐?(Method 1): {e}")

        # 方法 2：压力面切线角（LE/TE 圆的公切线）
        # 压力面方向上，最大外切圆（LE Circle）与后缘外圆（TE Circle）的公切线
        # 方法 2：压力面切线角（LE/TE 圆的公切线）
        # 压力面方向上，最大外切圆（LE Circle）与后缘外圆（TE Circle）的公切线
        try:
            # 构建压力面基线切线角计算函数
            def build_ps_profile_baseline_angle(section, z_pos):
                """
                方法 2：压力面切线角（LE/TE 圆的公切线）
                1) 选取压力面可用点集并计算凸包
                2) 在候选边中选择更接近 X 方向的切线
                """
                # 收集可用点集，确保凸包包住轮廓
                # 优先级 2：压力面/吸力面分离点
                pts_list = []
                

                # 优先级 1：完整重建坐标
                if hasattr(section, 'x_coords') and section.x_coords is not None:
                    pts_list.append(np.column_stack([section.x_coords, section.y_coords]))
                
                # 优先级 2：压力面/吸力面分离点
                elif hasattr(section, 'pressure_side') and section.pressure_side is not None:
                    # 缺少全量坐标时，使用压力面点集
                    xs_ps, ys_ps = section.pressure_side
                    pts_list.append(np.column_stack([xs_ps, ys_ps]))
                    
                    if hasattr(section, 'geometry'):
                        # 预留：从前缘/后缘圆补采样（简化处理）
                        pass
                else:
                    return None
                    
                if not pts_list: 
                    return None
                    
                all_pts = np.vstack(pts_list)
                
                # 计算凸包
                try:
                    from scipy.spatial import ConvexHull
                    hull = ConvexHull(all_pts)
                    hull_pts = all_pts[hull.vertices]
                    
                    # 遍历边界，寻找最优压力面“基线”
                    num_v = len(hull_pts)
                    best_edge = None
                    max_score = -float('inf')
                    
                    # 以截面重心作为参考
                    gy = np.mean(all_pts[:, 1])
                    
                    for i in range(num_v):
                        p1 = hull_pts[i]
                        p2 = hull_pts[(i + 1) % num_v]
                        
                        # 统一方向：从左到右计算向量
                        if p1[0] > p2[0]:
                            start, end = p2, p1
                        else:
                            start, end = p1, p2
                            
                        dx = end[0] - start[0]
                        dy = end[1] - start[1]
                        length = math.hypot(dx, dy)
                        
                        if length < 1e-3: continue
                        
                        # 通过中点相对重心的位置判断是否位于下侧
                        mid_y = (start[1] + end[1]) / 2.0
                        
                        # 评分准则：位于下侧、X 向投影更大、边更长
                        
                        if mid_y < gy:  # 位于下侧
                            # 评分：长度 × X 分量占比（偏向水平且更长的边）
                            score = length * abs(dx / length)
                            
                            if score > max_score:
                                max_score = score
                                best_edge = (start, end)
                    
                    if best_edge:
                        p_start_2d, p_end_2d = best_edge
                    else:
                        # 兜底：取最左/最右两点连线
                        idx_L = np.argmin(all_pts[:, 0])
                        idx_R = np.argmax(all_pts[:, 0])
                        p_start_2d = all_pts[idx_L]
                        p_end_2d = all_pts[idx_R]

                except ImportError:
                    return None
                
                # 基线确定后生成 3D 点
                vertex_3d = gp_Pnt(float(p_start_2d[0]), float(p_start_2d[1]), z_pos)
                
                # 计算几何角度（-90 度）
                vec_x = float(p_end_2d[0] - p_start_2d[0])
                vec_y = float(p_end_2d[1] - p_start_2d[1])
                
                # 统一向量方向为 +X
                if vec_x < 0:
                    vec_x = -vec_x
                    vec_y = -vec_y
                
                angle_deg = math.degrees(math.atan2(vec_y, vec_x))
                acute_angle = abs(angle_deg)
                if acute_angle > 90.0:
                    acute_angle = 180.0 - acute_angle
                    
                # 可视化：基线切向（蓝色）
                vis_len = 50.0
                norm = math.hypot(vec_x, vec_y)
                ux, uy = vec_x/norm, vec_y/norm
                
                p_vis_end = gp_Pnt(vertex_3d.X() + ux * vis_len, 
                                   vertex_3d.Y() + uy * vis_len, 
                                   z_pos)
                
                # 参考水平线（灰色）
                p_ref_end = gp_Pnt(vertex_3d.X() + 50.0, vertex_3d.Y(), z_pos)

                return vertex_3d, p_vis_end, p_ref_end, acute_angle

            # 处理基准截面 A/B
            refs = [
                ("A", min(max(idx_a, 0), section_count - 1)),
                ("B", min(max(idx_b, 0), section_count - 1))
            ]
            
            blue = Quantity_Color(0.2, 0.2, 0.9, Quantity_TOC_RGB)
            
            for label, r_idx in refs:
                z_r, s_r = sections[r_idx]
                res = build_ps_profile_baseline_angle(s_r, z_r)
                if res:
                    p_vertex, p_vis_end, p_ref_end, ang_val = res
                    
                    # 绘制可视化线
                    edge_tan = create_visual_line(p_vertex, p_vis_end, blue, Aspect_TOL_DOTDASH, 1.5)
                    edge_ref = create_visual_line(p_vertex, p_ref_end, gray, Aspect_TOL_DASH, 1.0)
                    
                    if edge_tan and edge_ref:

                        dim_ang = AIS_AngleDimension(edge_ref, edge_tan)
                        
                        # 强制标注平面
                        pln = gp_Pln(gp_Ax3(p_vertex, gp_Dir(0, 0, 1)))
                        if hasattr(dim_ang, "SetCustomPlane"):
                            dim_ang.SetCustomPlane(pln)
                        elif hasattr(dim_ang, "SetPlane"):
                            dim_ang.SetPlane(pln)
                        
                        # 文本
                        txt = f"{ang_val:.2f} deg (Profile)"
                        if hasattr(dim_ang, "SetCustomText"):
                            dim_ang.SetCustomText(txt)
                        elif hasattr(dim_ang, "SetText"):
                            dim_ang.SetText(txt)
                            
                        dim_ang.SetFlyout(50.0) 
                        dim_ang.SetColor(yellow_color)
                        
                        self.display.Context.Display(dim_ang, True)
                        
                        dim_meta_ps = {
                            "name": f"Ref {label} Profile Baseline Angle",
                            "value": ang_val,
                            "unit": "deg",
                            "points": [
                                (p_vertex.X(), p_vertex.Y(), p_vertex.Z()),
                                (p_vis_end.X(), p_vis_end.Y(), p_vis_end.Z())
                            ],
                        }
                        dimension_meta.append(dim_meta_ps)
                        self._register_auto_dim(dim_ang, dim_meta_ps)

        except Exception as e:
            self.log(f"瀹夎瑙掓爣娉ㄥけ璐?(Method 2 Profile Baseline): {e}")

            # 处理基准截面 A/B
            refs = [
                ("A", min(max(idx_a, 0), section_count - 1)),
                ("B", min(max(idx_b, 0), section_count - 1))
            ]
            
            blue = Quantity_Color(0.2, 0.2, 0.9, Quantity_TOC_RGB)
            
            for label, r_idx in refs:
                z_r, s_r = sections[r_idx]
                res = build_ps_bitangent_angle(s_r, z_r)
                if res and s_r.geometry:
                    p_start, p_vis_start, p_vis_end, p_ref_end, ang_val = res
                    
                    # 绘制可视化线（切线）
                    edge_tan = create_visual_line(p_vis_start, p_vis_end, blue, Aspect_TOL_DOTDASH, 1.5)
                    # 参考 X 轴线
                    edge_ref = create_visual_line(p_start, p_ref_end, gray, Aspect_TOL_DASH, 1.0)
                    
                    if edge_tan and edge_ref:
                        # 创建角度标注

                        dim_ang = AIS_AngleDimension(edge_ref, edge_tan)
                        
                        pln = gp_Pln(gp_Ax3(p_start, gp_Dir(0, 0, 1)))
                        if hasattr(dim_ang, "SetCustomPlane"):
                            dim_ang.SetCustomPlane(pln)
                        elif hasattr(dim_ang, "SetPlane"):
                            dim_ang.SetPlane(pln)
                            
                        if hasattr(dim_ang, "SetCustomText"):
                            dim_ang.SetCustomText(f"{ang_val:.2f} deg (PS Tan)")
                        elif hasattr(dim_ang, "SetText"):
                            dim_ang.SetText(f"{ang_val:.2f} deg (PS Tan)")
                            
                        # 设置飞出距离
                        dim_ang.SetFlyout(45.0) 
                        dim_ang.SetColor(yellow_color)
                        self.display.Context.Display(dim_ang, True)
                        
                        dim_meta_ps = {
                            "name": f"Ref {label} PS Bitangent Angle",
                            "value": ang_val,
                            "unit": "deg",
                            "dim_type": "angular",
                            "points": [
                                (p_start.X(), p_start.Y(), p_start.Z()),
                                (p_vis_end.X(), p_vis_end.Y(), p_vis_end.Z())
                            ],
                        }
                        dimension_meta.append(dim_meta_ps)
                        self._register_auto_dim(dim_ang, dim_meta_ps)

        except Exception as e:
            self.log(f"瀹夎瑙掓爣娉ㄥけ璐?(Method 2 Bitangent): {e}")

        except Exception as e:
            self.log(f"瀹夎瑙掓爣娉ㄥけ璐?(Method 2): {e}")

        # 记录 PMI 元数据用于 STEP 导出
        self.last_dimension_meta = dimension_meta
        self.apply_manual_note()
        self._redisplay_manual_annotations()

        try:
            self.display.FitAll()
        except Exception:
            pass
