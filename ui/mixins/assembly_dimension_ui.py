# -*- coding: utf-8 -*-
import os
from types import SimpleNamespace

import numpy as np
from OCC.Core.Quantity import Quantity_Color, Quantity_NOC_YELLOW
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax3, gp_Pln

# 尝试兼容不同版本的 AIS/PrsDim 导入
try:
    from OCC.Core.AIS import AIS_LengthDimension
except ImportError:
    from OCC.Core.PrsDim import PrsDim_LengthDimension as AIS_LengthDimension

from core.blade_geometry import Blade3D


from PyQt5.QtWidgets import QFileDialog, QMessageBox

# 组合标注混入类：负责组合模式下的所有标注逻辑
class AssemblyDimensionMixin:

    def _build_assembly_dimension_sections_from_structured_model(self):
        structured_model = getattr(self, "assembly_blade_structured_model", None)
        if structured_model is None:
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

    def _resolve_assembly_blade_dimension_source(self):
        if hasattr(self, "_resolve_blade_dimension_source"):
            blade, sections = self._resolve_blade_dimension_source()
            if sections:
                return blade, sections
        structured_sections = self._build_assembly_dimension_sections_from_structured_model()
        if structured_sections:
            return SimpleNamespace(source="assembly_structured", sections=structured_sections), structured_sections
        blade = getattr(self, "current_blade", None)
        sections = blade.sections if blade is not None and hasattr(blade, "sections") else []
        return blade, list(sections) if sections else []

    def auto_dimension_assembly(self):
        """生成组合后的叶片标注（总控函数）"""
        # 依赖于 self.assembly_combined_shape (由 AssemblyMixin 提供)
        if not getattr(self, "assembly_combined_shape", None):
            self.log("请先生成组合并去除相交的模型。")
            return

        self.log("正在生成组合标注...")

        # 0. 尝试恢复叶身数据 (如果缺失)
        # 依赖于 self.current_blade (由 DataMixin 管理)
        blade, sections = self._resolve_assembly_blade_dimension_source()
        if not sections:
            # 检查是否有 Excel 路径，如果没有则提示用户
            if not getattr(self, "excel_path", ""):
                reply = QMessageBox.question(self, "需要数据源", 
                                           "自动标注需要原始 Excel 数据来计算弦长和安装角。\n是否现在导入 Excel 文件？",
                                           QMessageBox.Yes | QMessageBox.No)
                if reply == QMessageBox.Yes:
                    options = QFileDialog.Options()
                    file_path, _ = QFileDialog.getOpenFileName(
                        self, "选择原始 Excel 文件", "", "Excel Files (*.xlsx *.xls);;All Files (*)", options=options
                    )
                    if file_path:
                        self.excel_path = file_path
                        if hasattr(self, "excel_path_edit"):
                            self.excel_path_edit.setText(file_path)
                    else:
                        self.log("未选择文件，将跳过叶身标注。")
                else:
                    self.log("缺少数据源，将跳过叶身标注。")

            try:
                # 依赖于 DataMixin 的方法
                if hasattr(self, "_load_section_data") and hasattr(self, "get_3d_params"):
                    self.log("尝试重建叶身数据...")
                    section_data = self._load_section_data(refresh=False)
                    if section_data:
                        params_3d = self.get_3d_params()
                        
                        # --- 智能修正: 确保叶身位置与叶根匹配 ---
                        # 如果叶身基准半径为0，但叶根半径很大，自动对齐到叶根
                        if hasattr(self, "root_inputs") and "root_radius" in self.root_inputs:
                             try:
                                 root_r = float(self.root_inputs["root_radius"].value())
                                 if abs(params_3d.get("axis_dist_a", 0)) < 1.0 and root_r > 1.0:
                                      self.log(f"提示: 自动应用叶根半径({root_r})作为叶身基准高度")
                                      params_3d["axis_dist_a"] = root_r
                             except:
                                 pass
                        
                        # resolve indices
                        if hasattr(self, "_resolve_stagger_indices"):
                            idx_a, idx_b = self._resolve_stagger_indices(params_3d, len(section_data))
                        else:
                            idx_a, idx_b = 0, len(section_data)-1
                        
                        blade = Blade3D(
                            section_data,
                            spacing=params_3d["spacing"],
                            stagger_a=(idx_a, params_3d["stagger_angle_a"]),
                            stagger_b=(idx_b, params_3d["stagger_angle_b"]),
                            handedness=params_3d["handedness"],
                            axis_dist_a=params_3d["axis_dist_a"],
                        )
                        blade.stack_sections()
                        self.current_blade = blade
                        sections = list(blade.sections)
                        
                        z_start = blade.sections[0][0] if blade.sections else 0
                        z_end = blade.sections[-1][0] if blade.sections else 0
                        self.log(f"叶身数据重建: {len(blade.sections)} 截面, Z范围: {z_start:.1f}~{z_end:.1f}")
            except Exception as e:
                self.log(f"无法重建叶身数据: {e}")

        # 1. 智能清理显示
        try:
            # 移除旧的自动标注对象
            if hasattr(self, "auto_dim_objects"):
                for obj in self.auto_dim_objects:
                    try:
                        self.display.Context.Remove(obj, False)
                    except:
                        pass
                self.auto_dim_objects = [] # 清空列表
            
            # 隐藏单独的叶身模型 (如果存在)
            if hasattr(self, "current_shape_ais") and self.current_shape_ais:
                try:
                    self.display.Context.Remove(self.current_shape_ais, False)
                except:
                    pass

            # 显示/更新组合体 (保持黄色半透明)
            # 检查是否已经显示了 assembly_shape_ais 且在 Context 中
            need_display = True
            # assembly_shape_ais 由 AssemblyMixin 管理
            if hasattr(self, "assembly_shape_ais") and self.assembly_shape_ais:
                try:
                    # 尝试更新属性而不是重新显示
                    self.display.Context.SetColor(self.assembly_shape_ais, Quantity_Color(Quantity_NOC_YELLOW), False)
                    self.display.Context.SetTransparency(self.assembly_shape_ais, 0.6, False)
                    self.display.Context.Display(self.assembly_shape_ais, False)
                    need_display = False
                except:
                    pass
            
            if need_display:
                self.assembly_shape_ais = self.display.DisplayShape(
                    self.assembly_combined_shape, update=False, color="YELLOW", transparency=0.6
                )
                if hasattr(self, "_apply_black_edges"):
                    if isinstance(self.assembly_shape_ais, list):
                        for ais in self.assembly_shape_ais:
                            self._apply_black_edges(ais)
                    else:
                        self._apply_black_edges(self.assembly_shape_ais)

        except Exception as e:
            self.log(f"显示更新失败: {e}")


        # 2. 调用叶身自动标注 (不清除 Context)
        try:
            # 依赖 AutoDimensionMixin 的方法
            if hasattr(self, "auto_dimension"):
                self.auto_dimension(clear_context=False)
            else:
                self.log("未找到自动标注功能")
        except Exception as e:
            self.log(f"叶身标注失败: {e}")

        # 3. 添加叶根/围带标注
        try:
            self._add_root_annotations()
        except Exception as e:
            self.log(f"叶根标注失败: {e}")

        self.display.Repaint()
        self.log("组合标注完成")

    def _add_root_annotations(self):
        """添加叶根和围带的额外标注"""
        yellow = Quantity_Color(Quantity_NOC_YELLOW)
        
        def set_dim_text(dim, text):
            if hasattr(dim, "SetCustomText"):
                dim.SetCustomText(text)
            elif hasattr(dim, "SetText"):
                dim.SetText(text)
        
        def _restore_root_params_if_needed():
            """当关键参数为 0 时，尝试从缓存/几何恢复到 UI，避免标注尺寸为 0。"""
            if not hasattr(self, "root_inputs"):
                return False
            try:
                root_r_now = float(self.root_inputs["root_radius"].value())
                w_base_now = float(self.root_inputs["w_base"].value())
            except Exception:
                return False
            
            needs_restore = (root_r_now <= 1e-3) or (w_base_now <= 1e-3)
            if not needs_restore:
                return False

            restored = False
            # 1) 优先从叶根/围带 BREP 伴生的 JSON 恢复
            try:
                brep_path = None
                if hasattr(self, "assembly_cache_paths"):
                    brep_path = self.assembly_cache_paths.get("root_shroud")
                if brep_path and hasattr(self, "_load_params_sidecar"):
                    json_path = brep_path + ".json"
                    if os.path.exists(json_path):
                        params = self._load_params_sidecar(brep_path)
                        if params:
                            for k, v in params.items():
                                if k in self.root_inputs:
                                    w = self.root_inputs[k]
                                    try:
                                        if hasattr(w, "setValue"):
                                            w.setValue(float(v))
                                        elif hasattr(w, "setChecked"):
                                            w.setChecked(bool(v))
                                        restored = True
                                    except Exception:
                                        pass
                            if restored:
                                self.log("已从叶根缓存恢复参数供标注使用。")
            except Exception as e:
                self.log(f"读取叶根缓存参数失败: {e}")

            # 2) 仍缺失时，尝试基于已导入的叶根/围带几何推断关键尺寸
            if (not restored) and getattr(self, "assembly_root_solids", None):
                try:
                    from OCC.Core.Bnd import Bnd_Box
                    from OCC.Core.BRepBndLib import brepbndlib_Add
                    box = Bnd_Box()
                    for solid in self.assembly_root_solids:
                        brepbndlib_Add(solid, box)
                    if box.IsVoid():
                        return restored
                    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
                    if root_r_now <= 1e-3 and "root_radius" in self.root_inputs:
                        if hasattr(self.root_inputs["root_radius"], "setValue"):
                            self.root_inputs["root_radius"].setValue(max(zmin, 0.0))
                            restored = True
                    if w_base_now <= 1e-3 and "w_base" in self.root_inputs:
                        if hasattr(self.root_inputs["w_base"], "setValue"):
                            self.root_inputs["w_base"].setValue(abs(ymax - ymin))
                            restored = True
                    if restored:
                        self.log("已根据叶根几何补全缺失参数供标注使用。")
                except Exception as geo_e:
                    self.log(f"叶根参数几何恢复失败: {geo_e}")

            return restored

        try:
            if not hasattr(self, "root_inputs"):
                return
            
            # 1. 读取参数
            try:
                # 若关键尺寸缺失，先尝试自动恢复
                _restore_root_params_if_needed()
                
                root_radius = float(self.root_inputs["root_radius"].value())
                w_base = float(self.root_inputs["w_base"].value())
                h_base_top = float(self.root_inputs["h_base_top"].value())
                h_neck_len = float(self.root_inputs["h_neck_len"].value())
                w_neck = float(self.root_inputs["w_neck"].value())
                self.log(f"叶根标注参数调试: root_radius={root_radius}, w_base={w_base}")
                
                # 关键参数有效性校验
                if root_radius <= 1e-3 or w_base <= 1e-3:
                    self.log("警告: 叶根关键参数为 0，已跳过叶根/围带标注。请先生成叶根并恢复参数。")
                    return
                if h_base_top <= 0.0 or h_neck_len <= 0.0 or w_neck <= 0.0:
                    self.log("警告: 叶根截面参数无效（高度/宽度<=0），已跳过叶根标注。")
                    return
            except Exception as e:
                self.log(f"读取叶根参数失败: {e}")
                return

            # dim_x = w_base * 3.0 + 80.0  # 旧逻辑：太远了
            
            # --- 修正：标注平面经过几何中心 (X=0)，飞出距离控制偏移 ---
            px = 0.0  # 叶根拉伸方向中心
            annot_offset_x = max(w_base * 0.6 + 50.0, 100.0)
            self.log(f"叶根标注平面偏移 X (flyout): {annot_offset_x}")
            
            # 标注平面：通过几何点 (X=0)，法向 X，保证标注点与平面共面
            plane_ax3 = gp_Ax3(gp_Pnt(px, 0, 0), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0))
            dim_plane = gp_Pln(plane_ax3)
            
            # 动态 Flyout 距离，使用偏移量确保尺寸线远离模型但仍可见
            base_flyout = max(annot_offset_x, w_base * 0.25, 40.0)

            # 辅助：显示并追踪对象
            def display_dim(dim_obj):
                self.display.Context.Display(dim_obj, False)
                if hasattr(self, "auto_dim_objects"):
                    self.auto_dim_objects.append(dim_obj)

            # 2. 回转中心 (Z=0) 到各处的标注
            p0 = gp_Pnt(px, 0.0, 0.0) # 回转中心 (几何原点)
            
            # 2.1 到叶根底部 (R_root)
            p_root = gp_Pnt(px, 0.0, root_radius)
            dim_r = AIS_LengthDimension(p0, p_root, dim_plane)
            set_dim_text(dim_r, f"R_root {root_radius:.1f}")
            dim_r.SetColor(yellow)
            dim_r.SetFlyout(base_flyout)
            display_dim(dim_r)
            
            # 2.2 到基准截面 A/B (R_Ref)
            _blade, sections = self._resolve_assembly_blade_dimension_source()
            if sections:
                params = self.get_3d_params() if hasattr(self, "get_3d_params") else {}
                idx_a = int(params.get("stagger_index_a", 0)) if params else 0
                idx_b = int(params.get("stagger_index_b", -1)) if params else -1
                if idx_a < 0: idx_a = 0
                if idx_b < 0: idx_b = len(sections) - 1
                
                # Ref A
                if 0 <= idx_a < len(sections):
                    z_ref_a = float(sections[idx_a][0])
                    p_ref_a = gp_Pnt(px, -w_base, z_ref_a) 
                    p0_a = gp_Pnt(px, -w_base, 0.0)
                    dim_ra = AIS_LengthDimension(p0_a, p_ref_a, dim_plane)
                    set_dim_text(dim_ra, f"R_RefA")
                    dim_ra.SetColor(yellow)
                    dim_ra.SetFlyout(base_flyout * 0.8)
                    display_dim(dim_ra)

                # Ref B
                if 0 <= idx_b < len(sections):
                    z_ref_b = float(sections[idx_b][0])
                    p_ref_b = gp_Pnt(px, w_base, z_ref_b)
                    p0_b = gp_Pnt(px, w_base, 0.0)
                    dim_rb = AIS_LengthDimension(p0_b, p_ref_b, dim_plane)
                    set_dim_text(dim_rb, f"R_RefB")
                    dim_rb.SetColor(yellow)
                    dim_rb.SetFlyout(base_flyout * 0.8)
                    display_dim(dim_rb)

            # 3. T 型头尺寸标注
            
            # 3.1 高度标注 (h_base, h_neck)
            curr_z = root_radius
            
            # h_base
            p_bot = gp_Pnt(px, -w_base/2 - 10, curr_z)
            curr_z += h_base_top
            p_top = gp_Pnt(px, -w_base/2 - 10, curr_z)
            dim_h1 = AIS_LengthDimension(p_bot, p_top, dim_plane)
            set_dim_text(dim_h1, f"h_base {h_base_top}")
            dim_h1.SetColor(yellow)
            display_dim(dim_h1)
            
            # h_neck
            p_bot = gp_Pnt(px, -w_base/2 - 10, curr_z)
            curr_z += h_neck_len
            p_top = gp_Pnt(px, -w_base/2 - 10, curr_z)
            dim_h2 = AIS_LengthDimension(p_bot, p_top, dim_plane)
            set_dim_text(dim_h2, f"h_neck {h_neck_len}")
            dim_h2.SetColor(yellow)
            display_dim(dim_h2)

            # 3.2 宽度标注 (w_base, w_neck)
            # w_base
            p_l = gp_Pnt(px, -w_base/2, root_radius)
            p_r = gp_Pnt(px, w_base/2, root_radius)
            dim_w1 = AIS_LengthDimension(p_l, p_r, dim_plane)
            set_dim_text(dim_w1, f"w_base {w_base}")
            dim_w1.SetColor(yellow)
            dim_w1.SetFlyout(base_flyout * 0.5)
            display_dim(dim_w1)
            
            # w_neck
            z_neck_mid = root_radius + h_base_top + h_neck_len/2
            p_l = gp_Pnt(px, -w_neck/2, z_neck_mid)
            p_r = gp_Pnt(px, w_neck/2, z_neck_mid)
            dim_w2 = AIS_LengthDimension(p_l, p_r, dim_plane)
            set_dim_text(dim_w2, f"w_neck {w_neck}")
            dim_w2.SetColor(yellow)
            dim_w2.SetFlyout(base_flyout * 0.5)
            display_dim(dim_w2)

            # 4. 围带标注
            has_shroud = self.root_inputs["has_shroud"].isChecked()
            if has_shroud:
                shroud_top_h = float(self.root_inputs["shroud_top_height"].value())
                shroud_width = float(self.root_inputs["shroud_width"].value())
                if shroud_top_h <= 0.0 or shroud_width <= 0.0:
                    self.log("警告: 围带尺寸为 0，已跳过围带标注。")
                    return
                
                # Shroud Z
                z_shroud = root_radius + shroud_top_h
                
                # 围带宽度
                p_l = gp_Pnt(px, -shroud_width/2, z_shroud)
                p_r = gp_Pnt(px, shroud_width/2, z_shroud)
                dim_sw = AIS_LengthDimension(p_l, p_r, dim_plane)
                set_dim_text(dim_sw, f"W_shroud {shroud_width}")
                dim_sw.SetColor(yellow)
                dim_sw.SetFlyout(base_flyout * 0.6)
                display_dim(dim_sw)
                
                # 围带高度 (从叶根底部到围带顶部)
                p_base = gp_Pnt(px, w_base/2 + 20, root_radius)
                p_top = gp_Pnt(px, w_base/2 + 20, z_shroud)
                dim_sh = AIS_LengthDimension(p_base, p_top, dim_plane)
                set_dim_text(dim_sh, f"H_shroud {shroud_top_h}")
                dim_sh.SetColor(yellow)
                display_dim(dim_sh)

        except Exception as e:
            self.log(f"叶根参数标注错误: {e}")
