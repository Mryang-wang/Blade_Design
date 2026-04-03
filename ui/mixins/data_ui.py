# -*- coding: utf-8 -*-
import os
from datetime import datetime

import numpy as np
from PyQt5.QtWidgets import QFileDialog, QInputDialog

from core.blade_geometry import Blade3D, BladeSurfaceBuilder
from core.occ import OccShapeCompiler
from core.exporter import export_shape_to_step
from core.data_loader import load_section_data
from .core_ui import generate_display_shape
# 数据处理混入：加载截面数据、生成模型并导出结果

# 数据处理混入：处理数据加载、生成与导出
class DataMixin:

    # 选择 Excel 文件并触发数据加载
    def select_excel_file(self):
        # 弹出文件选择对话框并获取路径
        options = QFileDialog.Options()
        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择 Excel 文件", "", "Excel Files (*.xlsx *.xls);;All Files (*)", options=options
        )
        if not file_path:
            return
        self.excel_path = file_path
        self.excel_path_edit.setText(file_path)
        self._load_section_data(refresh=True)

    # 根据截面数量更新索引输入范围
    def _update_section_index_limits(self, count):
        # 同步 UI 输入范围与默认值
        max_index = max(0, count)
        for key in ("stagger_index_a", "stagger_index_b"):
            spin = self.inputs.get(key)
            if spin is not None:
                spin.setRange(0, max_index)
                if spin.value() > max_index:
                    spin.setValue(max_index)
        if "stagger_index_a" in self.defaults:
            self.defaults["stagger_index_a"] = min(self.defaults.get("stagger_index_a", max_index), max_index)
        if "stagger_index_b" in self.defaults:
            self.defaults["stagger_index_b"] = min(self.defaults.get("stagger_index_b", max_index), max_index)

    # 从 Excel 读取截面数据并进行缓存
    def _load_section_data(self, refresh=False):
        # 处理路径与缓存判断
        if not self.excel_path:
            self.log("请先导入 Excel 文件。")
            return None
        if not refresh and self.section_data is not None and self.section_data_path == self.excel_path:
            return self.section_data
        try:
            sections = load_section_data(self.excel_path)
        except Exception as e:
            self.log(f"Excel读取失败: {e}")
            return None
        if not sections:
            self.log("Excel中未找到有效截面数据。")
            return None
        self.section_data = sections
        self.section_data_path = self.excel_path
        self._update_section_index_limits(len(sections))
        self.log(f"Excel加载成功: {len(sections)}个截面。")
        return sections

    # 将用户输入的索引转换为 0 基索引
    def _resolve_stagger_indices(self, params_3d, section_count):
        # 根据输入计算基准截面索引
        if section_count <= 0:
            return 0, 0

        # 索引值解析工具函数
        def _to_index(value, default_idx):
            # 将输入转换为有效索引
            try:
                value = int(value)
            except Exception:
                value = 0
            if value <= 0:
                return default_idx
            return min(value - 1, section_count - 1)

        idx_a = _to_index(params_3d.get("stagger_index_a", 0), 0)
        idx_b = _to_index(params_3d.get("stagger_index_b", 0), section_count - 1)
        return idx_a, idx_b

    # 在两个基准截面之间插值安装角
    def _interpolate_stagger_angles(self, count, idx_a, ang_a, idx_b, ang_b):
        # 处理边界情况并执行插值
        if count <= 0:
            return []
        if idx_a == idx_b:
            return np.full(count, ang_a, dtype=float)
        if idx_a > idx_b:
            idx_a, idx_b = idx_b, idx_a
            ang_a, ang_b = ang_b, ang_a
        return np.interp(np.arange(count, dtype=float), [idx_a, idx_b], [ang_a, ang_b])

    # 重置界面参数到默认值
    def reset_defaults(self):
        # 遍历控件并恢复默认值
        for key, value in self.defaults.items():
            widget = self.inputs.get(key)
            if widget is None:
                continue
            if hasattr(widget, "setValue"):
                widget.setValue(value)
            elif hasattr(widget, "setCurrentIndex"):
                widget.setCurrentIndex(int(value))
        self.log("已重置为默认参数。")

    # 读取界面输入并构建 3D 参数
    def get_3d_params(self):
        # 解析参数与旋向
        handedness_text = self.inputs["handedness"].currentText()
        handedness = "left" if "左" in handedness_text else "right"
        return {
            "spacing": self.inputs["spacing"].value(),
            "stagger_index_a": self.inputs["stagger_index_a"].value(),
            "stagger_angle_a": self.inputs["stagger_angle_a"].value(),
            "stagger_index_b": self.inputs["stagger_index_b"].value(),
            "stagger_angle_b": self.inputs["stagger_angle_b"].value(),
            "axis_dist_a": self.inputs["axis_dist_a"].value(),
            "handedness": handedness,
        }


    def _log_spline_backend_status(self):
        if getattr(self, "_spline_backend_logged", False):
            return
        try:
            from core import blade_section
        except Exception:
            self._spline_backend_logged = True
            return
        backend, reason = blade_section.get_spline_backend_info()
        if backend != "scipy":
            self.log("Warning: SciPy spline disabled; using linear interpolation.")
            if reason:
                self.log(f"Reason: {reason}")
                self.log("Hint: install numpy<1.25 or upgrade scipy to avoid crashes.")
        self._spline_backend_logged = True

    # 生成 3D 模型并刷新显示
    def _clear_generated_model_annotations(self):
        self.last_dimension_meta = None
        self.last_tech_text = None
        if hasattr(self, "note_area"):
            self.note_area.clear()
        self.manual_note_label = None
        for dim in getattr(self, "manual_dim_objects", []):
            try:
                self.display.Context.Remove(dim, True)
            except Exception:
                pass
        for dim in getattr(self, "auto_dim_objects", []):
            try:
                self.display.Context.Remove(dim, True)
            except Exception:
                pass
        for plane in getattr(self, "auto_plane_objects", []):
            try:
                self.display.Context.Remove(plane, True)
            except Exception:
                pass
        self.manual_dim_objects = []
        self.manual_dim_map = {}
        self.manual_dim_meta = []
        self.auto_dim_objects = []
        self.auto_dim_map = {}
        self.auto_plane_objects = []
        self.dim_pick_points = []
        self.dim_pick_edges = []
        self.set_interaction_mode("select")

    def _build_compatibility_blade(self, section_data, params_3d):
        section_count = len(section_data)
        idx_a, idx_b = self._resolve_stagger_indices(params_3d, section_count)
        blade = Blade3D(
            section_data,
            spacing=params_3d["spacing"],
            stagger_a=(idx_a, params_3d["stagger_angle_a"]),
            stagger_b=(idx_b, params_3d["stagger_angle_b"]),
            handedness=params_3d["handedness"],
            axis_dist_a=params_3d["axis_dist_a"],
        )
        blade.stack_sections()
        return blade, idx_a, idx_b

    def _build_structured_blade_model(self, section_data, params_3d, idx_a, idx_b, name="ui_structured_blade"):
        return BladeSurfaceBuilder.from_legacy_input(
            section_data=section_data,
            spacing=params_3d["spacing"],
            stagger_a=(idx_a, params_3d["stagger_angle_a"]),
            stagger_b=(idx_b, params_3d["stagger_angle_b"]),
            handedness=params_3d["handedness"],
            axis_dist_a=params_3d["axis_dist_a"],
            section_sample_count=64,
            arc_sample_count=18,
            surface_degree_span=3,
            surface_degree_profile=3,
            exact_grid=False,
            logger=self.log,
            name=name,
        ).build()

    def _restore_structured_blade_semantics(self, params=None, rebuild_compatibility=False, refresh_sections=False):
        try:
            if isinstance(params, dict):
                excel_path = str(params.get("excel_path", "") or "")
                if excel_path and os.path.exists(excel_path):
                    self.excel_path = excel_path
                    if hasattr(self, "excel_path_edit"):
                        self.excel_path_edit.setText(excel_path)
            section_data = self._load_section_data(refresh=bool(refresh_sections))
            if not section_data:
                return None
            if not isinstance(params, dict):
                params = dict(self.get_3d_params() or {})
            else:
                merged = dict(self.get_3d_params() or {})
                merged.update(params)
                params = merged
            idx_a, idx_b = self._resolve_stagger_indices(params, len(section_data))
            structured_model = self._build_structured_blade_model(section_data, params, idx_a, idx_b)
            self.current_structured_blade_model = structured_model
            if rebuild_compatibility:
                blade, _, _ = self._build_compatibility_blade(section_data, params)
                self.current_blade = blade
            return structured_model
        except Exception as exc:
            self.log(f"恢复 structured 叶身语义失败: {exc}")
            return None

    def _build_structured_blade_shape(self, section_data, params_3d, idx_a, idx_b):
        self.log("[Structured][1/3] 生成叶身四区域曲面 (SS/PS/LE/TE)...")
        structured_model = self._build_structured_blade_model(section_data, params_3d, idx_a, idx_b)
        shell_model = structured_model.shell_model
        self.log(
            "[Structured][2/3] 编译 OCC 壳体 (faces=%d, edges=%d)..."
            % (len(shell_model.faces), len(shell_model.edges))
        )
        compile_result = OccShapeCompiler(tolerance=1.0e-4).compile_shell(
            shell_model,
            allow_open_shell=True,
            allow_multiple_shells=True,
            allow_face_compound_as_open_shell=True,
        )
        self.log("[Structured][3/3] 叶身结构化壳体编译完成。")
        return structured_model, compile_result

    def _generate_model_legacy(self):
        # 准备生成并清理当前状态
        self.log("Generating 3D Model...")
        self._log_spline_backend_status()
        self.current_shape = None
        # 加载截面数据
        section_data = self._load_section_data()
        if not section_data:
            return
        # 读取 3D 参数
        params_3d = self.get_3d_params()
        
        try:
            # 计算截面数量与总高
            section_count = len(section_data)
            height = params_3d["spacing"] * (section_count - 1) if section_count > 1 else 0.0
            self.log(f"Sections: {section_count}, Height: {height:.3f} mm")
            self.log(f"3D params: {params_3d}")
            
            # 1. 创建 Blade3D 对象并应用当前参数
            self.log("Building compatibility Blade3D section stack...")
            idx_a, idx_b = self._resolve_stagger_indices(params_3d, section_count)
            # 创建 Blade3D 实例
            blade = Blade3D(
                section_data,
                spacing=params_3d["spacing"],
                stagger_a=(idx_a, params_3d["stagger_angle_a"]),
                stagger_b=(idx_b, params_3d["stagger_angle_b"]),
                handedness=params_3d["handedness"],
                axis_dist_a=params_3d["axis_dist_a"],
            )
            
            self.log("Stacking sections...")
            # 执行截面堆叠
            blade.stack_sections()
            self.current_blade = blade
            self.log(f"Stacked {len(blade.sections)} sections")
            self.last_dimension_meta = None
            self.last_tech_text = None
            if hasattr(self, "note_area"):
                self.note_area.clear()
            self.manual_note_label = None
            for dim in getattr(self, "manual_dim_objects", []):
                try:
                    self.display.Context.Remove(dim, True)
                except Exception:
                    pass
            for dim in getattr(self, "auto_dim_objects", []):
                try:
                    self.display.Context.Remove(dim, True)
                except Exception:
                    pass
            self.manual_dim_objects = []
            self.manual_dim_map = {}
            # 清理标注与交互状态
            self.manual_dim_meta = []
            self.auto_dim_objects = []
            self.auto_dim_map = {}
            self.auto_plane_objects = []
            self.dim_pick_points = []
            self.set_interaction_mode("select")
            
            # 校验截面是否生成成功
            if not blade.sections:
                self.log("Error: No sections were generated.")
                return
            
            # 2. 生成 OCC 形体
            self.log("Generating OCC shape...")
            shape = generate_display_shape(blade, verbose=True)
            
            if shape:
                self.log("Shape generated successfully, displaying...")
                self.current_shape = shape
                try:
                    # 显示生成结果
                    self.display.EraseAll()
                    self._refresh_view_decorations()
                    self.current_shape_ais = self._display_blade_shape(shape, update=True)
                    self.display.FitAll()
                    self.log("3D Model Generated & Displayed.")
                    # 自动缓存叶身 BREP
                    if hasattr(self, "cache_blade_brep"):
                        self.cache_blade_brep(shape)
                except Exception as disp_e:
                    self.log(f"Error displaying shape: {disp_e}")
                    import traceback
                    traceback.print_exc()
            else:
                self.log("Error: Failed to generate valid shape.")
                
        except Exception as e:
            self.log(f"Error in visualization: {e}")
            import traceback
            error_msg = traceback.format_exc()
            self.log(f"Detailed error: {error_msg}")
            # 同时输出到终端便于排查
            print(f"ERROR: {e}")
            print(f"DETAILED ERROR: {error_msg}")
    # 导出当前模型为 STEP 文件
    def save_step_file(
        self,
        shape=None,
        default_name_prefix="STEP",
        include_pmi=True,
        force_single_part=False,
    ):
        # 校验模型并准备导出
        """
        保存当前 3D 模型到 STEP 文件。
        """
        if shape is None:
            shape = getattr(self, "current_shape", None)
        if shape is None:
            self.log("Error: No generated model is available for STEP export.")
            return
        # 先选择 STEP 协议版本，再选择文件名与保存路径

        # 选择 STEP 协议版本
        items = ["AP214", "AP203", "AP242"]
        schema, ok = QInputDialog.getItem(
            self,
            "选择 STEP 协议版本",
            "请选择STEP协议。",
            items,
            0,
            False
        )
        if not ok:
            self.log("已取消保存STEP文件。")
            return

        # 选择保存路径
        timestamp = datetime.now().strftime("%Y%m%d%H%M")
        default_dir = os.path.join(os.getcwd(), "Geometry")
        os.makedirs(default_dir, exist_ok=True)
        safe_prefix = default_name_prefix or "STEP"
        default_name = f"{safe_prefix}_{timestamp}.step"
        default_path = os.path.join(default_dir, default_name)
        options = QFileDialog.Options()
        # 打开保存对话框
        file_path, _ = QFileDialog.getSaveFileName(
            self,
            f"??STEP?? ({schema})",
            default_path,
            "STEP Files (*.step);;All Files (*)",
            options=options
        )
        
        # 执行导出与 PMI 参数组装
        if file_path:
            try:
                dim_meta = None
                tech_text = None
                if include_pmi:
                    auto_dims = getattr(self, "last_dimension_meta", None) or []
                    manual_dims = getattr(self, "manual_dim_meta", None) or []
                    dim_meta = auto_dims + manual_dims if (auto_dims or manual_dims) else None
                    note_text = self.note_area.toPlainText().strip() if hasattr(self, "note_area") else ""
                    tech_text = note_text if note_text else None
                has_pmi = bool(dim_meta) or bool(tech_text)
                enable_pmi = has_pmi and str(schema).upper() == "AP242"
                export_shape_to_step(
                    shape,
                    file_path,
                    schema=schema,
                    tech_text=tech_text if has_pmi else None,
                    dimensions=dim_meta if dim_meta else None,
                    enable_pmi=enable_pmi,
                    force_single_part=force_single_part,
                )
                if include_pmi and not has_pmi:
                    self.log("未生成自动标注，已仅导出几何STEP文件。")
                self.log(f"STEP文件保存成功 ({schema}): {file_path}")
            except Exception as e:
                self.log(f"保存STEP文件失败: {e}")
        else:
            self.log("未选择保存路径，已取消。")

    # 保存当前设计参数为文本文件
    def save_params_file(self):
        # 加载数据并准备写入
        """
        保存当前设计参数为 TXT 文件。
        """
        # 加载截面数据
        section_data = self._load_section_data()
        if not section_data:
            return
        # 读取 3D 参数
        params_3d = self.get_3d_params()
        # 计算截面数量与总高
        section_count = len(section_data)
        height = params_3d["spacing"] * (section_count - 1) if section_count > 1 else 0.0
        
        # 打开保存对话框
        file_path, _ = QFileDialog.getSaveFileName(
            self, "Save Parameters File", "blade_params.txt", "Text Files (*.txt);;All Files (*)", options=options
        )
        
        # 保存参数文件
        if file_path:
            try:
                # 写入参数文本
                with open(file_path, 'w') as f:
                    f.write("=== 叶片设计参数 ===\n\n")

                    f.write("1. 数据源\n")
                    f.write(f"   Excel 文件: {self.excel_path}\n")
                    f.write(f"   截面数量: {section_count}\n")

                    f.write("\n2. 积叠参数\n")
                    f.write(f"   截面间距 (mm): {params_3d['spacing']:.6f}\n")
                    f.write(f"   总高度(mm): {height:.6f}\n")

                    f.write("\n3. 安装角设置\n")
                    idx_a_text = "auto" if params_3d["stagger_index_a"] <= 0 else str(params_3d["stagger_index_a"])
                    idx_b_text = "auto" if params_3d["stagger_index_b"] <= 0 else str(params_3d["stagger_index_b"])
                    f.write(
                        f"   基准截面A: index {idx_a_text}, "
                        f"angle {params_3d['stagger_angle_a']:.6f} deg\n"
                    )
                    f.write(
                        f"   基准截面B: index {idx_b_text}, "
                        f"angle {params_3d['stagger_angle_b']:.6f} deg\n"
                    )
                    f.write("\n4. 回转轴参数\n")
                    f.write(f"   基准截面A轴心距(mm): {params_3d['axis_dist_a']:.6f}\n")

                self.log(f"Design parameters saved successfully: {file_path}")
            except Exception as e:
                self.log(f"Error saving parameters file: {e}")

    def generate_model(self):
        self.log("Generating 3D Model...")
        self._log_spline_backend_status()
        self.current_shape = None
        self.current_blade = None
        self.current_shape_ais = None
        self.current_structured_blade_model = None
        self.current_shape_pipeline = None
        section_data = self._load_section_data()
        if not section_data:
            return
        params_3d = self.get_3d_params()

        try:
            section_count = len(section_data)
            height = params_3d["spacing"] * (section_count - 1) if section_count > 1 else 0.0
            self.log(f"Sections: {section_count}, Height: {height:.3f} mm")
            self.log(f"3D params: {params_3d}")

            self.log("Building compatibility Blade3D section stack...")
            blade, idx_a, idx_b = self._build_compatibility_blade(section_data, params_3d)
            self.current_blade = blade
            self.log(f"Stacked {len(blade.sections)} sections")
            self._clear_generated_model_annotations()

            if not blade.sections:
                self.log("Error: No sections were generated.")
                return

            self.log("Building structured blade shell...")
            structured_model, compile_result = self._build_structured_blade_shape(
                section_data,
                params_3d,
                idx_a,
                idx_b,
            )
            self.current_structured_blade_model = structured_model
            self.current_shape_semantic = structured_model.to_semantic_snapshot()
            self.current_shape_pipeline = "structured_blade_shell"
            shape = compile_result.shape

            if compile_result.warnings:
                self.log(f"Structured blade compile warning: {len(compile_result.warnings)}")
                for warning in compile_result.warnings:
                    self.log(f"OCC warning: {warning}")

            if shape:
                self.log("Structured blade shape generated successfully, displaying...")
                self.current_shape = shape
                try:
                    self.display.EraseAll()
                    self._refresh_view_decorations()
                    self.current_shape_ais = self._display_blade_shape(shape, update=True)
                    self.display.FitAll()
                    self.log(
                        "叶身区域着色: SS=蓝色, PS=橙色, LE=绿色, TE=红色。"
                    )
                    self.log("Structured 3D Model Generated & Displayed.")
                    if hasattr(self, "cache_blade_brep"):
                        self.cache_blade_brep(shape)
                except Exception as disp_e:
                    self.log(f"Error displaying shape: {disp_e}")
                    import traceback
                    traceback.print_exc()
            else:
                self.log("Error: Failed to generate valid shape.")

        except Exception as e:
            self.log(f"Error in visualization: {e}")
            import traceback
            error_msg = traceback.format_exc()
            self.log(f"Detailed error: {error_msg}")
            print(f"ERROR: {e}")
            print(f"DETAILED ERROR: {error_msg}")
