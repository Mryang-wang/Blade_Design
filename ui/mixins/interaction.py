# -*- coding: utf-8 -*-
import math

from PyQt5.QtWidgets import QInputDialog

from OCC.Core.AIS import AIS_Shape
try:
    from OCC.Core.AIS import AIS_LengthDimension
except ImportError:
    from OCC.Core.PrsDim import PrsDim_LengthDimension as AIS_LengthDimension
try:
    from OCC.Core.AIS import AIS_AngleDimension
except ImportError:
    from OCC.Core.PrsDim import PrsDim_AngleDimension as AIS_AngleDimension

from OCC.Core.Quantity import Quantity_Color, Quantity_NOC_YELLOW
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax3, gp_Pln, gp_Vec, gp_Lin
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCC.Core.BRep import BRep_Tool
from OCC.Core.GeomAbs import (
    GeomAbs_Circle, GeomAbs_Line, GeomAbs_Plane, GeomAbs_Cylinder,
    GeomAbs_BSplineSurface, GeomAbs_BezierSurface
)
from OCC.Core.TopAbs import TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE
from OCC.Core.TopExp import topexp as TopExp
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.GProp import GProp_GProps
from OCC.Core.BRepGProp import brepgprop_SurfaceProperties

# 交互测量与选择处理

# 交互混入：负责选择、手工测量与标注编辑
class InteractionMixin:

    # 切换交互模式并同步界面提示
    def set_interaction_mode(self, mode):
        # 校验并归一化模式值
        if mode not in ("select", "dim_wait_p1", "dim_wait_p2", "fillet_pick"):
            mode = "select"
        self.current_interaction_mode = mode
        # 未生成模型时禁止标注模式
        # 检查是否有可用的 3D 模型（普通模式的 current_shape 或组合装配的 assembly_combined_shape）
        has_model = (
            getattr(self, "current_shape", None) is not None or
            getattr(self, "assembly_combined_shape", None) is not None
        )
        if mode == "dim_wait_p1" and not has_model:
            self.log("请先生成 3D 模型或执行组合并去除相交后再进行交互标注。")
            self.current_interaction_mode = "select"
            self._set_selection_mode("shape")
            self._update_tool_status("选择模式")
            self._sync_tool_buttons()
            return
        if mode == "select":
            self._set_selection_mode("neutral")
            self._update_tool_status("选择模式")
        elif mode == "dim_wait_p1":
            self.dim_pick_points = []
            self.dim_pick_edges = []
            self.selection_buffer = []  # 通用选择缓冲区
            self._set_selection_mode(self._measure_selection_mode())
            self._update_tool_status(self._measure_prompt(1))
        elif mode == "dim_wait_p2":
            self._set_selection_mode(self._measure_selection_mode())
            self._update_tool_status(self._measure_prompt(2))
        elif mode == "fillet_pick":
            self._set_selection_mode("face")
            self._update_tool_status("倒圆角选面：点击两个相邻面")
        # 同步按钮状态
        self._sync_tool_buttons()
        if hasattr(self, "canvas"):
            try:
                # 将焦点转移到 3D 画布
                self.canvas.setFocus()
            except Exception:
                pass

    # 更新工具栏的状态提示文本
    def _update_tool_status(self, text):
        # 同步状态栏文字
        if hasattr(self, "tool_status"):
            self.tool_status.setText(text)

    # 设置测量类型并重置测量流程
    def set_measure_type(self, measure_type):
        # 校验测量类型
        if measure_type not in ("length", "diameter", "radius", "angle"):
            measure_type = "length"
        self.measure_type = measure_type
        # 若正在标注流程中则回到第一步
        if self.current_interaction_mode.startswith("dim_wait"):
            self.set_interaction_mode("dim_wait_p1")

    # 生成测量步骤提示文案
    def _measure_prompt(self, step):
        # 根据测量类型返回提示文本
        if self.measure_type == "angle":
            return f"角度模式：请选择第{step}条边"
        if self.measure_type == "radius":
            return "半径模式：请选择圆边"
        if self.measure_type == "diameter":
            return "直径模式：请选择圆边"
        return f"长度模式：请选择第{step}个元素（边/顶点/面）"

    # 根据测量类型决定拾取模式
    def _measure_selection_mode(self):
        # 角度模式允许边和面选择，半径/直径仅允许边选择
        if self.measure_type in ("radius", "diameter"):
            return "edge"
        # 长度和角度模式支持边、顶点和面选择
        return "edge+vertex+face"

    # 同步工具按钮的选中状态
    def _sync_tool_buttons(self):
        # 根据当前模式勾选按钮
        if not hasattr(self, "select_tool_btn"):
            return
        self.select_tool_btn.setChecked(self.current_interaction_mode == "select")
        self.measure_tool_btn.setChecked(self.current_interaction_mode in ("dim_wait_p1", "dim_wait_p2"))

    # 设置交互拾取的选择模式
    def _set_selection_mode(self, mode):
        """设置交互拾取的选择模式。

        说明：避免直接调用 Context.Activate/Deactivate，以防崩溃；
        使用显示器自带的选择模式接口。
        
        注意：测量模式统一使用 neutral 模式以避免 OCC 崩溃，
        形体检测通过 MoveTo + DetectedShape 实现。
        """
        if not hasattr(self, "display"):
            return
        try:
            if mode == "edge+vertex":
                # 以边选择为主，顶点识别由代码手动处理
                try:
                    self.display.SetSelectionModeEdge()
                except Exception:
                    pass

            elif mode == "edge+vertex+face":
                # 测量模式：允许选择边、顶点和面
                try:
                    self.display.SetSelectionModeEdge()
                    # 额外激活面选择 (Mode 4)
                    context = self.display.Context
                    if hasattr(self, "current_shape_ais"):
                        ais_list = self.current_shape_ais if isinstance(self.current_shape_ais, list) else [self.current_shape_ais]
                        for ais in ais_list:
                            if ais:
                                context.Activate(ais, 4, False)
                    # 针对组合装配模型
                    if hasattr(self, "assembly_shape_ais") and self.assembly_shape_ais:
                         ais_list = self.assembly_shape_ais if isinstance(self.assembly_shape_ais, list) else [self.assembly_shape_ais]
                         for ais in ais_list:
                             if ais:
                                 context.Activate(ais, 4, False)
                except Exception:
                    pass
                    
            elif mode == "vertex":
                # 仅允许顶点选择
                try:
                    self.display.SetSelectionModeVertex()
                except Exception:
                    pass
                    
            elif mode == "edge":
                # 仅允许边选择
                try:
                    self.display.SetSelectionModeEdge()
                except Exception:
                    pass
                    
            elif mode == "face":
                # 面选择模式：禁用 OCC 交互选择，改用手动射线检测
                # 注意：SetSelectionModeFace() 在 pythonocc 7.8 中不稳定，可能导致崩溃
                try:
                    self.display.SetSelectionModeNeutral()
                except Exception:
                    pass

            elif mode == "shape":
                # 仅允许形体选择
                try:
                    self.display.SetSelectionModeShape()
                except Exception:
                    pass
                    
            elif mode == "neutral":
                # 关闭选择
                try:
                    self.display.SetSelectionModeNeutral()
                except Exception:
                    pass
            else:
                # 兜底：关闭选择
                try:
                    self.display.SetSelectionModeNeutral()
                except Exception:
                    pass
        except Exception:
            pass
        # 不调用 _reactivate_annotations，避免干扰选择

    # 禁用的标注重新激活接口（保留占位）
    def _reactivate_annotations(self):
        # 已禁用，避免影响选择
        pass

    # 禁用的形体选择激活接口（保留占位）
    def _activate_current_shape_selection(self, modes):
        # 已禁用，避免崩溃
        pass

    # 在屏幕位置拾取形体（安全路径）
    def _pick_shapes_at(self, pos):
        """在屏幕位置处拾取形体。

        使用 MoveTo 与 DetectedShape 的安全路径，避免 Select() 触发崩溃。
        增强了对 OCC 上下文状态的检查，确保在面选择模式下的稳健性。
        """
        if not hasattr(self, "display"):
            return []
        
        # 检查 Context 是否有效
        context = getattr(self.display, "Context", None)
        if context is None:
            return []
        
        # 将屏幕坐标转换为整数像素
        x = int(pos.x())
        y = int(pos.y())
        
        # 通过 MoveTo 探测位置，不执行选择
        try:
            self.display.MoveTo(x, y)
        except Exception:
            return []
        
        shapes = []
        
        # 检查是否有检测结果
        try:
            nb_detected = context.NbDetected()
            if nb_detected == 0:
                # 没有检测到任何对象，提前返回
                return []
        except Exception:
            pass
        
        # 方法 1：直接读取检测到的形体
        try:
            shape = context.DetectedShape()
            if shape is not None:
                try:
                    if not (hasattr(shape, "IsNull") and shape.IsNull()):
                        shapes.append(shape)
                except Exception:
                    pass
        except Exception:
            pass
        
        if shapes:
            return shapes
        
        # 方法 2：从检测到的交互对象中提取形体（迭代方式）
        try:
            context.InitDetected()
            while context.MoreDetected():
                try:
                    # 读取当前检测到的形体
                    shape = context.DetectedShape()
                    if shape is not None:
                        try:
                            if not (hasattr(shape, "IsNull") and shape.IsNull()):
                                shapes.append(shape)
                                break  # 只取第一个有效形体
                        except Exception:
                            pass
                except Exception:
                    pass
                try:
                    context.NextDetected()
                except Exception:
                    break
        except Exception:
            pass
        
        if shapes:
            return shapes
        
        # 方法 3：从 DetectedInteractive 获取形体
        try:
            interactive = context.DetectedInteractive()
            if interactive is not None:
                try:
                    # 判断是否为 AIS_Shape
                    if hasattr(interactive, "Shape"):
                        shape = interactive.Shape()
                        if shape is not None and not (hasattr(shape, "IsNull") and shape.IsNull()):
                            shapes.append(shape)
                except Exception:
                    pass
        except Exception:
            pass
        
        return shapes

    # 将形体对象转换为用于测量的点
    def _shape_to_point(self, shape):
        # 根据形体类型提取点或中点
        if shape is None:
            return None
        try:
            shape_type = shape.ShapeType()
        except Exception:
            return None
        try:
            if shape_type == TopAbs_VERTEX:
                if hasattr(BRep_Tool, "Pnt_s"):
                    return BRep_Tool.Pnt_s(shape)
                return BRep_Tool.Pnt(shape)
            if shape_type == TopAbs_EDGE:
                if hasattr(BRep_Tool, "Curve_s"):
                    curve_data = BRep_Tool.Curve_s(shape)
                else:
                    curve_data = BRep_Tool.Curve(shape)
                if not curve_data:
                    return None
                curve = curve_data[0]
                u1 = float(curve_data[1])
                u2 = float(curve_data[2])
                if curve is None:
                    return None
                mid = 0.5 * (u1 + u2)
                try:
                    return curve.Value(mid)
                except Exception:
                    pnt = gp_Pnt()
                    curve.D0(mid, pnt)
                    return pnt
        except Exception:
            return None
        return None

    # 根据两点构造标注平面
    def _make_dim_plane(self, p1, p2):
        v = gp_Vec(p1, p2)
        vmag = v.Magnitude()
        # 退化情况下使用默认平面
        if vmag < 1e-6:
            return gp_Pln(gp_Ax3(p1, gp_Dir(0, 0, 1)))
        dx = abs(v.X())
        dy = abs(v.Y())
        dz = abs(v.Z())
        if dz < 1e-6:
            normal = gp_Dir(0, 0, 1)
        elif dy < 1e-6:
            normal = gp_Dir(0, 1, 0)
        elif dx < 1e-6:
            normal = gp_Dir(1, 0, 0)
        else:
            if dz / vmag < 0.9:
                ref = gp_Vec(0, 0, 1)
            else:
                ref = gp_Vec(0, 1, 0)
            nvec = v.Crossed(ref)
            if nvec.Magnitude() < 1e-6:
                nvec = v.Crossed(gp_Vec(1, 0, 0))
            normal = gp_Dir(nvec)
        return gp_Pln(gp_Ax3(p1, normal))

    def check_confirm_dimension(self):
        """检查并确认临时的智能标注（背景点击触发）。"""
        if hasattr(self, "temp_dimension") and self.temp_dimension:
            self.log("长度标注已确认。")
            self.temp_dimension = None # 确认为永久
            self.selection_buffer = []
            self.set_interaction_mode("dim_wait_p1")
    
    # 创建长度标注（通用）
    def _create_length_dimension(self, p1, p2, kind="length"):
        try:
            # 计算中点用于放置文字
            mid = gp_Pnt(
                (p1.X() + p2.X()) / 2,
                (p1.Y() + p2.Y()) / 2,
                (p1.Z() + p2.Z()) / 2
            )
            
            dist = p1.Distance(p2)
            
            # 使用 AIS_LengthDimension
            # 注意：OCC 7.x 接口可能不同，这里假设标准构造
            # 构造函数通常是 (Face) 或者 (P1, P2)
            # Plane 是必须的，我们假设在 XY 平面或者自动平面
            # 这里简单起见，使用两点构造
            
            # 尝试推断一个合适的平面
            aPlane = gp_Pln(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))) # 默认 XY
            
            # 如果是垂直于 Z 的线，可能需要 XZ 或 YZ
            # 这里的平面逻辑可以优化，目前从简
            
            dim = AIS_LengthDimension(p1, p2, aPlane)
            
            if kind == "radius":
                # 半径需要特殊处理吗？AIS_RadiusDimension 是单独的类
                # 这里只处理 length/distance
                pass
            
            # 设置文字
            # standard implementation details...
            # 这里调用 display
            self.display.Context.Display(dim, True)
            
            # 记录到 managed list 以便删除
            if not hasattr(self, "dimensions"):
                self.dimensions = []
            self.dimensions.append(dim)
            
            return dim # 返回对象用于追踪
            
        except Exception as e:
            self.log(f"创建标注出错: {e}")
            return None
    
    # =========================================================================
    # 几何分析方法：识别形体类型并提取几何特征
    # =========================================================================
    
    def _analyze_shape_geometry(self, shape):
        """分析形体的几何类型并提取特征。
        
        参数:
            shape: TopoDS_Shape 对象（Vertex、Edge 或 Face）
        
        返回:
            dict: {
                'type': 'vertex' | 'line' | 'circle' | 'plane' | 'cylinder' | 'bspline' | 'unknown',
                'geometry': gp_Pnt | gp_Lin | gp_Circ | gp_Pln | None,
                'point': gp_Pnt,  # 代表点（顶点/边中点/面中心）
                'normal': gp_Dir | None,  # 法向量（仅对面有效）
                'direction': gp_Dir | None,  # 方向向量（仅对线有效）
                'shape': TopoDS_Shape  # 原始形体
            }
        """
        result = {
            'type': 'unknown',
            'geometry': None,
            'point': None,
            'normal': None,
            'direction': None,
            'shape': shape
        }
        
        if shape is None:
            return result
        
        try:
            shape_type = shape.ShapeType()
        except Exception:
            return result
        
        try:
            # ===== 处理顶点 =====
            if shape_type == TopAbs_VERTEX:
                if hasattr(BRep_Tool, "Pnt_s"):
                    pnt = BRep_Tool.Pnt_s(shape)
                else:
                    pnt = BRep_Tool.Pnt(shape)
                result['type'] = 'vertex'
                result['geometry'] = pnt
                result['point'] = pnt
                return result
            
            # ===== 处理边 =====
            if shape_type == TopAbs_EDGE:
                curve_adaptor = BRepAdaptor_Curve(shape)
                curve_type = curve_adaptor.GetType()
                
                # 获取边的中点参数
                u1 = curve_adaptor.FirstParameter()
                u2 = curve_adaptor.LastParameter()
                u_mid = 0.5 * (u1 + u2)
                
                # 获取中点位置
                try:
                    mid_pnt = curve_adaptor.Value(u_mid)
                except Exception:
                    mid_pnt = gp_Pnt()
                    curve_adaptor.D0(u_mid, mid_pnt)
                
                result['point'] = mid_pnt
                
                if curve_type == GeomAbs_Circle:
                    # 圆弧边
                    circ = curve_adaptor.Circle()
                    result['type'] = 'circle'
                    result['geometry'] = circ
                    result['point'] = circ.Location()  # 使用圆心作为代表点
                    result['normal'] = gp_Dir(circ.Axis().Direction())
                    
                elif curve_type == GeomAbs_Line:
                    # 直线边
                    line = curve_adaptor.Line()
                    result['type'] = 'line'
                    result['geometry'] = line
                    result['direction'] = line.Direction()
                    
                else:
                    # 其他曲线类型（B样条等），尝试获取切向量
                    result['type'] = 'curve'
                    try:
                        pnt = gp_Pnt()
                        vec = gp_Vec()
                        curve_adaptor.D1(u_mid, pnt, vec)
                        if vec.Magnitude() > 1e-9:
                            result['direction'] = gp_Dir(vec)
                    except Exception:
                        pass
                
                return result
            
            # ===== 处理面 =====
            if shape_type == TopAbs_FACE:
                surface_adaptor = BRepAdaptor_Surface(shape, True)
                surface_type = surface_adaptor.GetType()
                
                # 获取面的中心点
                u1 = surface_adaptor.FirstUParameter()
                u2 = surface_adaptor.LastUParameter()
                v1 = surface_adaptor.FirstVParameter()
                v2 = surface_adaptor.LastVParameter()
                u_mid = 0.5 * (u1 + u2)
                v_mid = 0.5 * (v1 + v2)
                
                try:
                    center_pnt = surface_adaptor.Value(u_mid, v_mid)
                except Exception:
                    center_pnt = gp_Pnt()
                    surface_adaptor.D0(u_mid, v_mid, center_pnt)
                
                # 也可以使用质心
                try:
                    props = GProp_GProps()
                    brepgprop_SurfaceProperties(shape, props)
                    center_pnt = props.CentreOfMass()
                except Exception:
                    pass
                
                result['point'] = center_pnt
                
                if surface_type == GeomAbs_Plane:
                    # 平面
                    pln = surface_adaptor.Plane()
                    result['type'] = 'plane'
                    result['geometry'] = pln
                    result['normal'] = pln.Axis().Direction()
                    
                elif surface_type == GeomAbs_Cylinder:
                    # 圆柱面
                    cyl = surface_adaptor.Cylinder()
                    result['type'] = 'cylinder'
                    result['geometry'] = cyl
                    result['direction'] = cyl.Axis().Direction()
                    
                else:
                    # 其他曲面类型（B样条等）
                    result['type'] = 'surface'
                    # 尝试获取中心点的法向量
                    try:
                        from OCC.Core.GeomLProp import GeomLProp_SLProps
                        props = GeomLProp_SLProps(surface_adaptor, u_mid, v_mid, 1, 1e-6)
                        if props.IsNormalDefined():
                            result['normal'] = props.Normal()
                    except Exception:
                        pass
                
                return result
                
        except Exception as e:
            self.log(f"几何分析失败: {e}")
        
        return result

    # =========================================================================
    # 核心几何计算方法：根据几何组合计算标注参数
    # =========================================================================
    
    def _calculate_dimension_params(self, geo1, geo2, mode):
        """根据两个几何对象计算标注参数。
        
        参数:
            geo1: 第一个几何信息字典（来自 _analyze_shape_geometry）
            geo2: 第二个几何信息字典
            mode: 'length' 或 'angle'
        
        返回:
            dict: {
                'success': bool,
                'type': 'length' | 'angle',
                'value': float,  # 距离(mm)或角度(degrees)
                'p1': gp_Pnt,  # 标注起点
                'p2': gp_Pnt,  # 标注终点
                'plane': gp_Pln,  # 标注平面（可选）
                'message': str  # 错误或提示信息
            }
        """
        result = {
            'success': False,
            'type': mode,
            'value': 0.0,
            'p1': None,
            'p2': None,
            'plane': None,
            'message': ''
        }
        
        type1 = geo1.get('type', 'unknown')
        type2 = geo2.get('type', 'unknown')
        
        # ===== 长度模式 =====
        if mode == "length":
            
            # ----- 点-点 距离 -----
            if type1 == 'vertex' and type2 == 'vertex':
                p1 = geo1['geometry']
                p2 = geo2['geometry']
                result['p1'] = p1
                result['p2'] = p2
                result['value'] = p1.Distance(p2)
                result['success'] = True
                return result
            
            # ----- 通用距离计算（使用 BRepExtrema） -----
            shape1 = geo1.get('shape')
            shape2 = geo2.get('shape')
            
            if shape1 is not None and shape2 is not None:
                try:
                    dist_calc = BRepExtrema_DistShapeShape(shape1, shape2)
                    if dist_calc.IsDone() and dist_calc.NbSolution() > 0:
                        result['value'] = dist_calc.Value()
                        result['p1'] = dist_calc.PointOnShape1(1)
                        result['p2'] = dist_calc.PointOnShape2(1)
                        result['success'] = True
                        return result
                except Exception as e:
                    result['message'] = f"距离计算失败: {e}"
            
            # 回退方案：使用代表点之间的距离
            p1 = geo1.get('point')
            p2 = geo2.get('point')
            if p1 is not None and p2 is not None:
                result['p1'] = p1
                result['p2'] = p2
                result['value'] = p1.Distance(p2)
                result['success'] = True
                result['message'] = "使用代表点计算距离"
                return result
            
            result['message'] = "无法计算距离"
            return result
        
        # ===== 角度模式 =====
        if mode == "angle":
            
            # ----- 线-线 角度 -----
            if type1 in ('line', 'curve') and type2 in ('line', 'curve'):
                dir1 = geo1.get('direction')
                dir2 = geo2.get('direction')
                
                if dir1 is None or dir2 is None:
                    result['message'] = "无法获取边方向"
                    return result
                
                # 计算夹角
                v1 = gp_Vec(dir1)
                v2 = gp_Vec(dir2)
                
                if v1.Magnitude() < 1e-9 or v2.Magnitude() < 1e-9:
                    result['message'] = "边方向退化"
                    return result
                
                dot = v1.Dot(v2) / (v1.Magnitude() * v2.Magnitude())
                dot = max(-1.0, min(1.0, dot))
                angle_rad = math.acos(abs(dot))  # 使用绝对值获取锐角
                angle_deg = math.degrees(angle_rad)
                
                # 检查是否平行
                if abs(angle_deg) < 0.01 or abs(angle_deg - 180.0) < 0.01:
                    result['message'] = "两条线平行，无法标注角度"
                    return result
                
                result['value'] = angle_deg
                result['p1'] = geo1.get('point')
                result['p2'] = geo2.get('point')
                result['success'] = True
                return result
            
            # ----- 面-面 角度（二面角） -----
            if type1 == 'plane' and type2 == 'plane':
                n1 = geo1.get('normal')
                n2 = geo2.get('normal')
                
                if n1 is None or n2 is None:
                    result['message'] = "无法获取面法向量"
                    return result
                
                v1 = gp_Vec(n1)
                v2 = gp_Vec(n2)
                
                dot = v1.Dot(v2) / (v1.Magnitude() * v2.Magnitude())
                dot = max(-1.0, min(1.0, dot))
                angle_rad = math.acos(abs(dot))
                angle_deg = math.degrees(angle_rad)
                
                # 检查是否平行
                if abs(angle_deg) < 0.01:
                    result['message'] = "两个面平行，无法标注角度"
                    return result
                
                result['value'] = angle_deg
                result['p1'] = geo1.get('point')
                result['p2'] = geo2.get('point')
                result['success'] = True
                return result
            
            # ----- 线-面 角度 -----
            if (type1 in ('line', 'curve') and type2 == 'plane') or \
               (type1 == 'plane' and type2 in ('line', 'curve')):
                
                if type1 == 'plane':
                    plane_geo = geo1
                    line_geo = geo2
                else:
                    plane_geo = geo2
                    line_geo = geo1
                
                normal = plane_geo.get('normal')
                direction = line_geo.get('direction')
                
                if normal is None or direction is None:
                    result['message'] = "无法获取几何方向"
                    return result
                
                v_normal = gp_Vec(normal)
                v_dir = gp_Vec(direction)
                
                dot = v_normal.Dot(v_dir) / (v_normal.Magnitude() * v_dir.Magnitude())
                dot = max(-1.0, min(1.0, dot))
                # 线与法向量的夹角，线与平面的夹角 = 90° - 法向量夹角
                angle_with_normal = math.degrees(math.acos(abs(dot)))
                angle_with_plane = 90.0 - angle_with_normal
                
                result['value'] = angle_with_plane
                result['p1'] = line_geo.get('point')
                result['p2'] = plane_geo.get('point')
                result['success'] = True
                return result
            
            result['message'] = f"不支持的角度组合: {type1} - {type2}"
            return result
        
        result['message'] = f"不支持的测量模式: {mode}"
        return result

    # 创建线性/半径/直径标注并记录元数据
    def _create_length_dimension(self, p1, p2, kind="length"):
        # 防御性初始化：确保标注存储属性存在
        if not hasattr(self, 'manual_dim_meta'):
            self.manual_dim_meta = []
        if not hasattr(self, 'manual_dim_objects'):
            self.manual_dim_objects = []
        if not hasattr(self, 'manual_dim_map'):
            self.manual_dim_map = {}
        
        # 生成标注平面与尺寸对象
        plane = self._make_dim_plane(p1, p2)
        dim = AIS_LengthDimension(p1, p2, plane)
        dist = p1.Distance(p2)
        value = float(dist)
        prefix = ""
        if kind == "diameter":
            prefix = "DIA "
        elif kind == "radius":
            prefix = "R "
        # 设置标注飞出距离与文本
        flyout = max(dist * 0.2, 20.0)
        if hasattr(dim, "SetFlyout"):
            dim.SetFlyout(flyout)
        if hasattr(dim, "SetCustomText"):
            dim.SetCustomText(f"{prefix}{value:.3f} mm")
        dim.SetColor(Quantity_Color(Quantity_NOC_YELLOW))
        # 显示并注册可选择对象
        self.display.Context.Display(dim, True)
        self._activate_selectable(dim)
        # 记录标注元数据
        dim_data = {
            "name": f"Manual Dim {len(self.manual_dim_meta) + 1}",
            "value": value,
            "unit": "mm",
            "dim_type": "linear",
            "kind": kind,
            "points": [(p1.X(), p1.Y(), p1.Z()), (p2.X(), p2.Y(), p2.Z())],
            "source": "manual",
        }
        self.manual_dim_meta.append(dim_data)
        self.manual_dim_objects.append(dim)
        self.manual_dim_map[id(dim)] = dim_data
        label = f"{prefix}{value:.3f} mm".strip()
        self.log(f"已添加尺寸: {label}")

    # 由角度三点构造标注平面
    def _make_angle_plane(self, p_vertex, p2, p3):
        # 通过两向量叉乘计算法向
        v1 = gp_Vec(p_vertex, p2)
        v2 = gp_Vec(p_vertex, p3)
        nvec = v1.Crossed(v2)
        if nvec.Magnitude() < 1e-6:
            normal = gp_Dir(0, 0, 1)
        else:
            normal = gp_Dir(nvec)
        return gp_Pln(gp_Ax3(p_vertex, normal))

    # 获取圆弧边的圆心与半径信息
    def _edge_circle_info(self, edge):
        # 仅支持圆弧类型的曲线
        try:
            curve = BRepAdaptor_Curve(edge)
            if curve.GetType() != GeomAbs_Circle:
                return None
            circ = curve.Circle()
            center = circ.Location()
            radius = circ.Radius()
            u1 = curve.FirstParameter()
            u2 = curve.LastParameter()
            umid = 0.5 * (u1 + u2)
            try:
                p_on = curve.Value(umid)
            except Exception:
                p_on = gp_Pnt()
                curve.D0(umid, p_on)
            return center, radius, p_on
        except Exception:
            return None

    # 获取边的切向量信息
    def _edge_tangent(self, edge):
        # 在边的中点处取切向量
        try:
            curve = BRepAdaptor_Curve(edge)
            u = 0.5 * (curve.FirstParameter() + curve.LastParameter())
            p = gp_Pnt()
            v = gp_Vec()
            try:
                curve.D1(u, p, v)
            except Exception:
                p = curve.Value(u)
                v = gp_Vec(1.0, 0.0, 0.0)
            return p, v
        except Exception:
            return None, None

    # 将向量缩放到指定长度
    def _scaled_vec(self, vec, length):
        # 归一化后按长度缩放
        mag = vec.Magnitude()
        if mag < 1e-6:
            return gp_Vec(length, 0.0, 0.0)
        return gp_Vec(vec.X() / mag * length, vec.Y() / mag * length, vec.Z() / mag * length)

    # 创建角度标注并记录元数据
    def _create_angle_dimension(self, edge1, edge2):
        # 防御性初始化：确保标注存储属性存在
        if not hasattr(self, 'manual_dim_meta'):
            self.manual_dim_meta = []
        if not hasattr(self, 'manual_dim_objects'):
            self.manual_dim_objects = []
        if not hasattr(self, 'manual_dim_map'):
            self.manual_dim_map = {}
        
        try:
            # 初始化角度标注对象
            dim = AIS_AngleDimension(edge1, edge2)
            # 获取两边切向量
            p1, v1 = self._edge_tangent(edge1)
            p2, v2 = self._edge_tangent(edge2)
            if p1 is None or v1 is None or p2 is None or v2 is None:
                self.log("角度标注失败：无法获取边方向。")
                return
            nvec = v1.Crossed(v2)
            if nvec.Magnitude() < 1e-6:
                normal = gp_Dir(0, 0, 1)
            else:
                normal = gp_Dir(nvec)
            plane = gp_Pln(gp_Ax3(p1, normal))
            # 设置标注平面
            if hasattr(dim, "SetCustomPlane"):
                dim.SetCustomPlane(plane)
            elif hasattr(dim, "SetPlane"):
                dim.SetPlane(plane)
            if hasattr(dim, "SetFlyout"):
                dim.SetFlyout(20.0)
            # 计算角度值
            angle = 0.0
            if v1.Magnitude() > 1e-9 and v2.Magnitude() > 1e-9:
                dot = (v1.X() * v2.X() + v1.Y() * v2.Y() + v1.Z() * v2.Z()) / (v1.Magnitude() * v2.Magnitude())
                dot = max(-1.0, min(1.0, dot))
                angle = math.degrees(math.acos(dot))
            if hasattr(dim, "SetCustomText"):
                dim.SetCustomText(f"{angle:.2f} deg")
            dim.SetColor(Quantity_Color(Quantity_NOC_YELLOW))
            # 显示标注并注册可选
            self.display.Context.Display(dim, True)
            self._activate_selectable(dim)
            # 构造角度标注的两条辅助臂
            arm_len = max(20.0, min(80.0, v1.Magnitude()))
            v1s = self._scaled_vec(v1, arm_len)
            v2s = self._scaled_vec(v2, arm_len)
            p2p = gp_Pnt(p1.X() + v1s.X(), p1.Y() + v1s.Y(), p1.Z() + v1s.Z())
            p3p = gp_Pnt(p1.X() + v2s.X(), p1.Y() + v2s.Y(), p1.Z() + v2s.Z())
            # 记录标注元数据
            dim_data = {
                "name": f"Manual Angle {len(self.manual_dim_meta) + 1}",
                "value": float(angle),
                "unit": "deg",
                "dim_type": "angular",
                "kind": "angle",
                "points": [
                    (p1.X(), p1.Y(), p1.Z()),
                    (p2p.X(), p2p.Y(), p2p.Z()),
                    (p3p.X(), p3p.Y(), p3p.Z()),
                ],
                "source": "manual",
            }
            self.manual_dim_meta.append(dim_data)
            self.manual_dim_objects.append(dim)
            self.manual_dim_map[id(dim)] = dim_data
            self.log(f"已添加角度: {angle:.2f} deg")
        except Exception as e:
            self.log(f"角度标注失败: {e}")

    # 处理选中对象的编辑逻辑（注释/尺寸文本）
    def _handle_select_edit(self, interactive=None):
        try:
            if interactive is None:
                interactive = self._get_selected_interactive()
            if interactive is None:
                return
            # 优先处理手动注释对象
            if self._is_same_interactive(interactive, getattr(self, "manual_note_label", None)):
                current = self.note_area.toPlainText().strip()
                text, ok = QInputDialog.getText(self, "编辑注释", "修改文本：", text=current)
                if ok:
                    text = text.strip()
                    if text:
                        interactive.SetText(text)
                        self.note_area.setPlainText(text)
                        self.last_tech_text = text
                    else:
                        self.remove_manual_note()
                return
            # 匹配手动/自动尺寸对象
            dim_obj = self._match_interactive(interactive, getattr(self, "manual_dim_objects", []))
            dim_map = self.manual_dim_map
            if dim_obj is None:
                dim_obj = self._match_interactive(interactive, getattr(self, "auto_dim_objects", []))
                dim_map = self.auto_dim_map
            if dim_obj is not None:
                # 编辑尺寸自定义文本
                meta = dim_map.get(id(dim_obj), {})
                current = meta.get("text_override", "")
                text, ok = QInputDialog.getText(self, "编辑尺寸文本", "输入自定义文本（留空清除）：", text=current)
                if ok:
                    text = text.strip()
                    if text:
                        if hasattr(dim_obj, "SetCustomText"):
                            dim_obj.SetCustomText(text)
                        elif hasattr(dim_obj, "SetText"):
                            dim_obj.SetText(text)
                        meta["text_override"] = text
                    else:
                        if hasattr(dim_obj, "SetCustomText"):
                            dim_obj.SetCustomText("")
                        meta.pop("text_override", None)
                return
            if hasattr(interactive, "SetCustomText"):
                # 通用标注对象文本设置
                text, ok = QInputDialog.getText(self, "编辑尺寸文本", "输入自定义文本（留空清除）：")
                if ok:
                    text = text.strip()
                    if text:
                        interactive.SetCustomText(text)
                    else:
                        interactive.SetCustomText("")
                return
            if hasattr(interactive, "SetText"):
                # 普通注释文本设置
                current_text = ""
                try:
                    if hasattr(interactive, "GetText"):
                        current_text = str(interactive.GetText())
                except Exception:
                    current_text = ""
                text, ok = QInputDialog.getText(self, "编辑注释", "修改文本：", text=current_text)
                if ok:
                    text = text.strip()
                    if text:
                        interactive.SetText(text)
        except Exception as e:
            self.log(f"标注编辑失败: {e}")

    # 处理拾取到的形体（测量或选择编辑）
    def on_pick_shapes(self, shapes):
        """处理拾取到的形体，支持多种几何组合的测量。
        
        支持的测量类型：
        - radius/diameter: 单步选择圆弧边
        - length: 两步选择，支持 Vertex/Edge/Face 的任意组合
        - angle: 两步选择，支持 Edge-Edge/Face-Face/Edge-Face 组合
        """
        try:
            # ===== 倒圆角模式 =====
            if self.current_interaction_mode == "fillet_pick":
                if hasattr(self, "handle_fillet_pick"):
                    self.handle_fillet_pick(shapes)
                return
            
            # ===== 标注模式 =====
            if self.current_interaction_mode in ("dim_wait_p1", "dim_wait_p2"):
                if not shapes:
                    return
                
                shape = shapes[-1]
                
                # 分析选中形体的几何特征
                geo_info = self._analyze_shape_geometry(shape)
                geo_type = geo_info.get('type', 'unknown')
                
                # ----- 半径/直径测量（单步） -----
                if self.measure_type in ("radius", "diameter"):
                    # 放宽圆形检测：支持 circle 或看起来像圆的 curve
                    is_circle = (geo_type == 'circle')
                    if not is_circle and geo_type == 'curve':
                         # 尝试作为圆处理
                         is_circle = True
                    
                    if not is_circle:
                        self.log(f"所选对象类型为 {geo_type}，请选择圆弧边。")
                        return
                    
                    circ = geo_info.get('geometry')
                    if circ is None:
                        # 尝试从 curve 适配器获取
                        try:
                             # 如果是 curve 类型但被我们视为圆，这里可能需要重新获取
                             pass
                        except:
                             pass
                    
                    if circ is None and geo_type == 'curve':
                         # 再次尝试提取圆
                         try:
                             curve_adaptor = BRepAdaptor_Curve(shape)
                             if curve_adaptor.GetType() == GeomAbs_Circle:
                                 circ = curve_adaptor.Circle()
                                 geo_info['geometry'] = circ
                         except:
                             pass

                    if circ is None:
                        self.log("无法识别圆弧几何信息，请重新选择。")
                        return
                    
                    try:
                        center = circ.Location()
                        radius = circ.Radius()
                    except Exception as e:
                        self.log(f"获取圆弧信息失败: {e}")
                        return
                    
                    # 获取圆弧上的一点
                    p_on = geo_info.get('point', center)
                    if p_on.Distance(center) < 1e-6:
                        # 回退：使用圆心偏移
                        p_on = gp_Pnt(center.X() + radius, center.Y(), center.Z())
                    
                    if self.measure_type == "radius":
                        self._create_length_dimension(center, p_on, kind="radius")
                    else:
                        # 直径：取对径点
                        vec = gp_Vec(center, p_on)
                        if vec.Magnitude() > 1e-6:
                            vec.Normalize()
                            vec.Scale(radius)
                        p_op = gp_Pnt(
                            center.X() - vec.X(),
                            center.Y() - vec.Y(),
                            center.Z() - vec.Z()
                        )
                        self._create_length_dimension(p_on, p_op, kind="diameter")
                    
                    self.set_interaction_mode("dim_wait_p1")
                    return
                
                
                # 标记选择已发生（通知 app.py 不要触发背景点击逻辑）
                self._selection_occurred = True
                
                # 确保 selection_buffer 存在
                if not hasattr(self, 'selection_buffer'):
                    self.selection_buffer = []
                
                if self.current_interaction_mode == "dim_wait_p1":
                    # Debug Info
                    # self.log(f"Debug: Selected type={geo_type}")

                    # 特殊处理：如果是长度测量且选中直线边（或者是曲线，暂且视为两点距离），启用智能标注
                    if self.measure_type == "length" and geo_type in ('line', 'curve'):
                        try:
                            # 1. 立即创建长度标注（作为预览）
                            v1 = TopExp.FirstVertex(shape)
                            v2 = TopExp.LastVertex(shape)
                            p1 = BRep_Tool.Pnt(v1)
                            p2 = BRep_Tool.Pnt(v2)
                            
                            # 创建并显示标注
                            dim = self._create_length_dimension(p1, p2, kind="length")
                            
                            # 2. 存储临时标注和状态
                            self.temp_dimension = dim  # 记录临时标注
                            self.selection_buffer = [geo_info] # 记录第一个选择
                            
                            # 3. 切换到第二步，等待用户决定（选第二个对象测距，或点击背景确认长度）
                            self.set_interaction_mode("dim_wait_p2")
                            
                            self.log("已预览长度。点击另一对象测量距离，或点击背景确认。")
                            return
                        except Exception as e:
                            self.log(f"边长预览失败: {e}")
                            # 失败则回退到普通逻辑
                    
                    # 普通逻辑（点、面等）
                    self.selection_buffer = [geo_info]
                    self.set_interaction_mode("dim_wait_p2")
                    
                    # 提示信息
                    if self.measure_type == "angle":
                         self.log("已选择第一个元素，请选择第二个元素以测量角度。")
                    else:
                         self.log("已选择第一个点/面，请选择第二个点/面以测量距离。")
                    return
                
                elif self.current_interaction_mode == "dim_wait_p2":
                    # 用户选择了第二个对象 -> 意为测量距离/角度
                    
                    # 1. 如果存在临时长度标注，说明用户改变主意要测距，删除临时的单边长度
                    if hasattr(self, "temp_dimension") and self.temp_dimension:
                        try:
                            context = self.display.Context
                            context.Remove(self.temp_dimension, True) # True = update viewer
                        except Exception:
                            pass
                        self.temp_dimension = None

                    # 2. 获取第一个选择
                    if not self.selection_buffer:
                        return
                    
                    geo1 = self.selection_buffer[0]
                    geo2 = geo_info
                    
                    # 根据测量类型计算结果
                    if self.measure_type == "angle":
                        # 角度测量
                        result = self._calculate_dimension_params(geo1, geo2, "angle")
                        
                        if result['success']:
                            # 对于边-边角度，使用原始的角度标注方法以获得更好的显示效果
                            shape1 = geo1.get('shape')
                            shape2 = geo2.get('shape')
                            type1 = geo1.get('type', 'unknown')
                            type2 = geo2.get('type', 'unknown')
                            
                            if type1 in ('line', 'curve') and type2 in ('line', 'curve'):
                                # 两条边：使用 AIS_AngleDimension
                                try:
                                    self._create_angle_dimension(shape1, shape2)
                                except Exception:
                                    # 回退：创建文本标注
                                    p1 = result['p1'] or geo1.get('point')
                                    p2 = result['p2'] or geo2.get('point')
                                    if p1 and p2:
                                        self._create_length_dimension(p1, p2, kind="length")
                                        self.log(f"角度: {result['value']:.2f}°（标注显示为距离）")
                            else:
                                # 面-面或线-面角度：创建距离标注并显示角度值
                                p1 = result['p1'] or geo1.get('point')
                                p2 = result['p2'] or geo2.get('point')
                                if p1 and p2:
                                    self._create_length_dimension(p1, p2, kind="length")
                                self.log(f"角度: {result['value']:.2f}°")
                        else:
                            self.log(f"角度标注失败: {result.get('message', '未知错误')}")
                    
                    else:
                        # 长度测量
                        result = self._calculate_dimension_params(geo1, geo2, "length")
                        
                        if result['success']:
                            p1 = result['p1']
                            p2 = result['p2']
                            if p1 and p2:
                                self._create_length_dimension(p1, p2, kind="length")
                            else:
                                self.log(f"距离: {result['value']:.3f} mm（无法创建标注）")
                        else:
                            self.log(f"距离测量失败: {result.get('message', '未知错误')}")
                    
                    # 重置状态
                    self.selection_buffer = []
                    self.set_interaction_mode("dim_wait_p1")
                    return
                
                return
            
            # ===== 选择模式 =====
            if self.current_interaction_mode == "select":
                self._handle_select_edit()
                
        except Exception as e:
            self.log(f"点选处理失败: {e}")

    # 判断两个交互对象是否指向同一实例
    def _is_same_interactive(self, a, b):
        # 先比较对象引用，再调用 IsSame
        if a is None or b is None:
            return False
        if a is b:
            return True
        try:
            return a.IsSame(b)
        except Exception:
            return False

    # 获取当前选中的交互对象
    def _get_selected_interactive(self):
        # 优先读取当前选中对象
        interactive = None
        try:
            interactive = self.display.Context.SelectedInteractive()
        except Exception:
            interactive = None
        if interactive is not None:
            return interactive
        try:
            owner = self.display.Context.SelectedOwner()
        except Exception:
            owner = None
        if owner is None:
            try:
                detected = self.display.Context.DetectedCurrentObject()
            except Exception:
                detected = None
            if detected is not None:
                return detected
            try:
                detected = self.display.Context.DetectedInteractive()
            except Exception:
                detected = None
            if detected is not None:
                return detected
            try:
                owner = self.display.Context.DetectedOwner()
            except Exception:
                owner = None
            if owner is None:
                return None
        try:
            if owner.HasSelectable():
                return owner.Selectable()
        except Exception:
                return None
        return None

    # 获取当前检测到的交互对象
    def _get_detected_interactive(self):
        # 依次尝试不同检测接口
        try:
            detected = self.display.Context.DetectedCurrentObject()
        except Exception:
            detected = None
        if detected is not None:
            return detected
        try:
            detected = self.display.Context.DetectedInteractive()
        except Exception:
            detected = None
        if detected is not None:
            return detected
        try:
            owner = self.display.Context.DetectedOwner()
        except Exception:
            owner = None
        if owner is None:
            return None
        try:
            if owner.HasSelectable():
                return owner.Selectable()
        except Exception:
                return None
        return None

    def _delete_selected_annotation(self):
        """删除当前选中的标注。"""
        # Debug Log to Terminal
        print("[DEBUG] Try delete annotation...")
        try:
            context = self.display.Context
            context.InitSelected()
            if not context.MoreSelected():
                print("[DEBUG] No selection found via InitSelected.")
                
                # Check if something is detected (Highlighted) but not selected
                if context.HasDetected():
                    print("[DEBUG] Has detected object but not selected.")
                    try:
                        det = context.DetectedInteractive()
                        if det:
                            print(f"[DEBUG] Detected object: {det.DynamicType().Name()}")
                            if hasattr(self, "dimensions") and det in self.dimensions:
                                print("[DEBUG] Detected object IS in dimensions list.")
                            else:
                                print("[DEBUG] Detected object NOT in dimensions list.")
                    except:
                        pass
                else:
                    print("[DEBUG] Nothing detected either.")
                    
                return False
            
            print("[DEBUG] Found selection. Iterating...")
            found_dim = None
            # 遍历寻找标注对象
            while context.MoreSelected():
                obj = context.SelectedInteractive()
                is_dim = False
                
                print(f"[DEBUG] Inspecting selected: {obj.DynamicType().Name()}")
                
                # Check 1: In our managed list (Robust comparison)
                if hasattr(self, "dimensions"):
                    for dim in self.dimensions:
                        # 比较底层指针地址
                        if obj.this == dim.this:
                            print("[DEBUG] Match via pointer address (this).")
                            is_dim = True
                            found_dim = dim # Use the stored wrapper to remove from list
                            break
                        # Fallback: Hash check
                        if obj == dim:
                            print("[DEBUG] Match via equality (==).")
                            is_dim = True
                            found_dim = dim
                            break
                
                # Check 2: Dynamic Type Name check
                if not is_dim and hasattr(obj, "DynamicType"):
                    try:
                        name = obj.DynamicType().Name()
                        # self.log(f"Debug: Selected Type: {name}")
                        # name is bytes
                        if b"AIS_LengthDimension" in name or b"AIS_AngleDimension" in name or \
                           b"AIS_RadiusDimension" in name or b"AIS_DiameterDimension" in name:
                            is_dim = True
                            found_dim = obj # New wrapper
                    except Exception as e:
                        # self.log(f"Debug Type Check Error: {e}")
                        pass
                
                if is_dim:
                    break
                
                context.NextSelected()
            
            if found_dim:
                context.Remove(found_dim, True)
                
                # 从列表中移除 (Matching pointer)
                if hasattr(self, "dimensions"):
                    to_remove = []
                    for dim in self.dimensions:
                        if dim.this == found_dim.this:
                            to_remove.append(dim)
                    for d in to_remove:
                        self.dimensions.remove(d)
                        
                self.log("已删除标注。")
                return True
            else:
                 pass
                 # self.log("选中对象不是标注。")

        except Exception as e:
            self.log(f"删除操作出错: {e}")
        
        return False

    # 将交互对象设置为选中状态
    def _select_interactive(self, interactive):
        # 清除后重新选中
        try:
            self.display.Context.ClearSelected(True)
        except Exception:
            pass
        try:
            self.display.Context.AddOrRemoveSelected(interactive, True)
        except Exception:
            pass

    # 在候选列表中匹配交互对象
    def _match_interactive(self, interactive, candidates):
        # 遍历候选对象进行匹配
        for obj in candidates:
            try:
                if interactive is obj:
                    return obj
                if hasattr(interactive, "IsSame") and interactive.IsSame(obj):
                    return obj
            except Exception:
                continue
        return None
