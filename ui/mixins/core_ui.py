# -*- coding: utf-8 -*-
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QPalette, QColor

from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCC.Core.Prs3d import Prs3d_LineAspect
from OCC.Core.Aspect import Aspect_TOL_SOLID
from OCC.Core.gp import gp_Pnt
from OCC.Core.TColgp import TColgp_Array1OfPnt
from OCC.Core.GeomAPI import GeomAPI_PointsToBSpline
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.BRepOffsetAPI import BRepOffsetAPI_ThruSections

# 生成用于显示的叶片形体（与视图后端保持一致）
def generate_display_shape(blade, verbose=False):
    """
    使用与视图一致的后端生成可显示形体。
    """
    # 收集各截面的线框
    wires = []
    try:
        for z, section in blade.sections:
            # 构造截面点列表
            pts_list = [gp_Pnt(float(x), float(y), float(z)) for x, y in zip(section.x_coords, section.y_coords)]
            
            # 点数不足时跳过该截面
            if len(pts_list) < 2:
                if verbose:
                    print(f"Warning: Skipping section at z={z} due to insufficient points ({len(pts_list)})")
                continue

            # 将点列表转换为 OCC 点数组
            occ_points = TColgp_Array1OfPnt(1, len(pts_list))
            for i, p in enumerate(pts_list):
                occ_points.SetValue(i + 1, p)

            try:
                # 由散点拟合 B 样条曲线
                bspline_api = GeomAPI_PointsToBSpline(occ_points)
                if not bspline_api.IsDone():
                    continue
                bspline = bspline_api.Curve()
            except Exception as e:
                print(f"BSpline generation error at z={z}: {e}")
                continue
            # 由曲线生成线框
            edge = BRepBuilderAPI_MakeEdge(bspline).Edge()
            wire = BRepBuilderAPI_MakeWire(edge).Wire()
            wires.append(wire)
            if verbose:
                print(f"Created wire at z={z} with {len(pts_list)} points")
    except Exception as e:
        # 线框构建异常处理
        print(f"Error in wire generation loop: {e}")
        import traceback
        traceback.print_exc()
        return None

    # 线框数量不足时无法放样
    if len(wires) < 2:
        print(f"Error: Not enough wires generated. Only {len(wires)} wires available.")
        return None

    try:
        # 放样生成显示形体
        if verbose:
            print(f"Creating loft with {len(wires)} wires...")
        generator = BRepOffsetAPI_ThruSections(True, False, 1.0e-4)
        for wire in wires:
            generator.AddWire(wire)
        generator.Build()
        shape = generator.Shape()
        if verbose:
            print("Display shape generated successfully.")
        return shape
    except Exception as e:
        # 放样失败的兜底输出
        print(f"Error during shape generation: {e}")
        import traceback
        traceback.print_exc()
        return None

# GUI 核心辅助混入：主题、视图装饰、日志等通用能力
class CoreMixin:

    # 禁用数值类输入的滚轮增减，避免误操作
    def _disable_spinbox_wheel(self, spinbox):
        if spinbox is None:
            return
        try:
            spinbox.setFocusPolicy(Qt.StrongFocus)
        except Exception:
            pass

        def _ignore_wheel(event):
            event.ignore()

        try:
            spinbox.wheelEvent = _ignore_wheel
        except Exception:
            pass

    # 应用深色主题并设置统一控件样式
    def apply_dark_theme(self):
        # 构建调色板
        palette = QPalette()
        palette.setColor(QPalette.Window, QColor(43, 43, 43))
        palette.setColor(QPalette.WindowText, Qt.white)
        palette.setColor(QPalette.Base, QColor(30, 30, 30))
        palette.setColor(QPalette.AlternateBase, QColor(43, 43, 43))
        palette.setColor(QPalette.ToolTipBase, Qt.white)
        palette.setColor(QPalette.ToolTipText, Qt.white)
        palette.setColor(QPalette.Text, Qt.white)
        palette.setColor(QPalette.Button, QColor(53, 53, 53))
        palette.setColor(QPalette.ButtonText, Qt.white)
        palette.setColor(QPalette.BrightText, Qt.red)
        palette.setColor(QPalette.Link, QColor(42, 130, 218))
        palette.setColor(QPalette.Highlight, QColor(42, 130, 218))
        palette.setColor(QPalette.HighlightedText, Qt.black)
        app = QApplication.instance()
        if app:
            # 设置到应用级别
            app.setPalette(palette)
            app.setStyleSheet("""
                QLabel { color: #e0e0e0; font-size: 13px; }
                QGroupBox { 
                    border: 1px solid #555; 
                    margin-top: 20px; 
                    font-weight: bold; 
                    color: #ccc;
                }
                QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
                QInputDialog { background-color: #2b2b2b; color: white; }
                QComboBox { background-color: #3d3d3d; color: white; border: 1px solid #555; }
                QComboBox QAbstractItemView { background-color: #3d3d3d; color: white; selection-background-color: #007acc; }
            """)
        # 同时设置到自身，确保主题生效
        self.setPalette(palette)

    # 显示视图坐标三叉轴（优先用 display 自带接口）
    def _display_view_axes(self):
        if not hasattr(self, "display"):
            return
        if hasattr(self.display, "display_triedron"):
            try:
                # 使用 display 的 triedron
                self.display.display_triedron()
                return
            except Exception:
                pass
        try:
            # 回退到 View.TriedronDisplay
            view = getattr(self.display, "View", None)
            if view is not None and hasattr(view, "TriedronDisplay"):
                from OCC.Core.Aspect import Aspect_TOTP_LEFT_LOWER
                from OCC.Core.V3d import V3d_ZBUFFER
                from OCC.Core.Quantity import Quantity_NOC_WHITE
                view.TriedronDisplay(Aspect_TOTP_LEFT_LOWER, Quantity_NOC_WHITE, 0.12, V3d_ZBUFFER)
                return
        except Exception:
            pass

    # 显示自定义参考轴（三色箭头）
    def _display_reference_axes(self):
        if not hasattr(self, "display"):
            return
        axes = getattr(self, "_ref_axes", None)
        if axes:
            # 已创建过参考轴，直接显示
            for ais in axes:
                try:
                    self.display.Context.Display(ais, False)
                except Exception:
                    pass
            return
        try:
            # 仅在需要时导入 OCC 组件
            from OCC.Core.AIS import AIS_Shape
            from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeCone
            from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
            from OCC.Core.BRep import BRep_Builder
            from OCC.Core.TopoDS import TopoDS_Compound
            from OCC.Core.gp import gp_Trsf, gp_Vec, gp_Ax1, gp_Dir, gp_Pnt
            from OCC.Core.Quantity import Quantity_Color, Quantity_NOC_RED, Quantity_NOC_GREEN, Quantity_NOC_BLUE
        except Exception:
            return

        length = 5.0
        radius = 0.5
        head_length = max(length * 0.25, radius * 2.8)
        head_radius = radius * 2.2

        # 构造箭头（圆柱 + 圆锥）
        def make_arrow():
            shaft_len = max(length - head_length, length * 0.6)
            shaft = BRepPrimAPI_MakeCylinder(radius, shaft_len).Shape()
            head = BRepPrimAPI_MakeCone(head_radius, 0.0, head_length).Shape()
            move = gp_Trsf()
            move.SetTranslation(gp_Vec(0.0, 0.0, shaft_len))
            head = BRepBuilderAPI_Transform(head, move, True).Shape()
            comp = TopoDS_Compound()
            builder = BRep_Builder()
            builder.MakeCompound(comp)
            builder.Add(comp, shaft)
            builder.Add(comp, head)
            return comp

        # 根据坐标轴方向旋转箭头
        def orient(shape, axis):
            trsf = gp_Trsf()
            if axis == "x":
                trsf.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), 1.57079632679)
            elif axis == "y":
                trsf.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), -1.57079632679)
            return BRepBuilderAPI_Transform(shape, trsf, True).Shape()

        # 生成三轴箭头并设置颜色
        arrows = []
        colors = [
            ("x", Quantity_Color(Quantity_NOC_RED)),
            ("y", Quantity_Color(Quantity_NOC_GREEN)),
            ("z", Quantity_Color(Quantity_NOC_BLUE)),
        ]
        for axis, color in colors:
            shape = make_arrow()
            if axis != "z":
                shape = orient(shape, axis)
            ais = AIS_Shape(shape)
            try:
                ais.SetColor(color)
            except Exception:
                pass
            # 显示并注册可选择对象
            self.display.Context.Display(ais, False)
            if hasattr(self, "_activate_selectable"):
                try:
                    self._activate_selectable(ais)
                except Exception:
                    pass
            arrows.append(ais)
        # 缓存参考轴对象
        self._ref_axes = arrows

    # 刷新视图装饰与显示状态
    def _refresh_view_decorations(self):
        if not hasattr(self, "display"):
            return
        try:
            view = getattr(self.display, "View", None)
            if view is not None and hasattr(view, "MustBeResized"):
                view.MustBeResized()
        except Exception:
            pass
        try:
            # 显示渐变三坐标网格
            self.display.display_graduated_trihedron()
        except Exception:
            pass
        # 确保参考轴与视图坐标轴可见
        self._display_reference_axes()
        self._display_view_axes()
        if getattr(self, "current_shape", None) is None:
            try:
                # 无模型时自动适配视图
                self.display.FitAll()
            except Exception:
                pass
        try:
            view = getattr(self.display, "View", None)
            if view is not None and hasattr(view, "MustBeResized"):
                view.MustBeResized()
        except Exception:
            pass
        try:
            # 刷新绘制
            self.display.Repaint()
        except Exception:
            try:
                view = getattr(self.display, "View", None)
                if view is not None and hasattr(view, "Redraw"):
                    view.Redraw()
            except Exception:
                pass

    # 追加日志并滚动到底部
    def log(self, message):
        self.log_area.append(message)
        # 滚动到日志底部
        sb = self.log_area.verticalScrollBar()
        sb.setValue(sb.maximum())
        try:
            app = QApplication.instance()
            if app is not None:
                app.processEvents()
        except Exception:
            pass

    # 为显示对象设置黑色边线，增强轮廓可读性
    def _apply_black_edges(self, ais_shape):
        try:
            drawer = ais_shape.Attributes()
        except Exception:
            drawer = None
        if drawer is None:
            return
        # 构造黑色线样式
        black = Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_RGB)
        try:
            aspect = Prs3d_LineAspect(black, Aspect_TOL_SOLID, 0.0)
        except Exception:
            return
        try:
            # 开启面边界并设置线样式
            drawer.SetFaceBoundaryDraw(True)
        except Exception:
            pass
        try:
            drawer.SetFaceBoundaryAspect(aspect)
        except Exception:
            pass
        try:
            drawer.SetWireAspect(aspect)
        except Exception:
            pass

    def _display_structured_blade_regions(self, structured_model, update=True):
        from OCC.Core.AIS import AIS_Shape

        from core.occ import OccShapeCompiler

        compiler = OccShapeCompiler(tolerance=1.0e-4)
        shell_model = structured_model.shell_model
        role_colors = {
            "SS": Quantity_Color(0.18, 0.45, 0.88, Quantity_TOC_RGB),
            "PS": Quantity_Color(0.95, 0.62, 0.14, Quantity_TOC_RGB),
            "LE": Quantity_Color(0.20, 0.72, 0.36, Quantity_TOC_RGB),
            "TE": Quantity_Color(0.82, 0.28, 0.34, Quantity_TOC_RGB),
        }
        ais_list = []
        for role in ("SS", "PS", "LE", "TE"):
            patch = structured_model.patches.get(role)
            if patch is None:
                continue
            face_model = shell_model.faces.get(str(patch.face_id))
            if face_model is None:
                continue
            face_result = compiler.compile_face(face_model, shell_model=shell_model)
            ais = AIS_Shape(face_result.shape)
            color = role_colors.get(role)
            if color is not None:
                try:
                    ais.SetColor(color)
                except Exception:
                    pass
            try:
                if hasattr(ais, "SetTransparency"):
                    ais.SetTransparency(0.08)
            except Exception:
                pass
            self._apply_black_edges(ais)
            self.display.Context.Display(ais, False)
            ais_list.append(ais)
        if update:
            try:
                self.display.Repaint()
            except Exception:
                pass
        return ais_list

    # 显示叶片形体并应用线框增强显示
    def _display_blade_shape(self, shape, update=True):
        structured_model = getattr(self, "current_structured_blade_model", None)
        current_pipeline = str(getattr(self, "current_shape_pipeline", "") or "")
        if structured_model is not None and current_pipeline == "structured_blade_shell":
            try:
                ais_list = self._display_structured_blade_regions(structured_model, update=update)
                if ais_list:
                    return ais_list
            except Exception:
                pass

        # 显示形体，返回 AIS 列表
        ais_list = self.display.DisplayShape(shape, update=False, color="CYAN", transparency=0.1)
        if not isinstance(ais_list, list):
            ais_list = [ais_list] if ais_list else []
        # 设置黑色边线并刷新
        for ais in ais_list:
            self._apply_black_edges(ais)
            try:
                self.display.Context.Redisplay(ais, False)
            except Exception:
                pass
        if update:
            try:
                self.display.Repaint()
            except Exception:
                pass
        return ais_list
