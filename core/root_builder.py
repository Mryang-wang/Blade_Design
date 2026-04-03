"""
BladeRoot3D.py

用于根据2D T型截面参数生成3D涡轮叶根实体的类。
技术栈: PythonOCC 7.7.0

坐标系说明：
- 截面绘制在YZ平面（Z = 高度/径向，Y = 宽度/切向，X = 0）
- 直线拉伸沿+X方向
- 修剪切除绕Y轴（轮毂轴线）旋转
"""

# 标准数学工具
import math
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple
# 核心几何基元和变换
from OCC.Core.gp import gp_Pnt, gp_Ax1, gp_Dir, gp_Trsf, gp_Vec
# 线框/面构造和变换
from OCC.Core.BRepBuilderAPI import (BRepBuilderAPI_MakeWire, 
                                     BRepBuilderAPI_MakeEdge,
                                     BRepBuilderAPI_MakeFace, 
                                     BRepBuilderAPI_Transform)
# 旋转/拉伸创建实体
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeRevol, BRepPrimAPI_MakePrism
# 布尔运算
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
# 倒圆角操作
from OCC.Core.BRepFilletAPI import BRepFilletAPI_MakeFillet
# 拓扑遍历
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
# 拓扑类型转换辅助
from OCC.Core.TopoDS import topods
# 边采样的曲线访问
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
# 线框修复工具
from OCC.Core.ShapeFix import ShapeFix_Wire

from .nurbs import NurbsCurve3D, NurbsSurface, make_curve3d_from_points, make_surface_from_grid
from .topology import LoopEdgeRef, ShellModel, TopoEdge, TopoFace, TopoVertex, TrimLoop



# 封装几何生成步骤的主生成器类
class BladeRoot3D:
    # 初始化叶根生成器参数
    def __init__(self, root_params, install_angle=26.0, blade_count=136, root_radius=433.7):
        """
        初始化叶根3D生成器。
        
        参数：
        - root_params: 包含截面尺寸参数的字典
        - install_angle: 安装角（度），默认26度
        - blade_count: 叶片数量，默认136片
        - root_radius: 叶根底面到轮毂轴心的距离（mm），默认433.7mm
        """
        # 将输入存储为统一的数值类型
        self.params = root_params
        self.install_angle = float(install_angle)
        self.blade_count = int(blade_count)
        self.root_radius = float(root_radius)

    # 构建 YZ 平面上的叶根截面草图
    def _build_2d_section(self):
        """
        生成YZ平面（X=0）上的2D截面。
        Z = 高度（径向），Y = 宽度（切向）。
        
        截面包含：
        1. 叶根T型截面，带2个圆角：
           - 右侧肩部与顶部过渡处: (Y=+w_top/2, Z=h_shoulder_top_r)
           - 左侧肩部与顶部过渡处: (Y=-w_top/2, Z=h_shoulder_top_l)
        
        2. 围带四边形截面（可选，由has_shroud参数控制）：
           - 右下: (Y=+shroud_width/2, Z=shroud_height_r)
           - 右上: (Y=+shroud_width/2, Z=shroud_height_r + shroud_height)
           - 左下: (Y=-shroud_width/2, Z=shroud_height_l)
           - 左上: (Y=-shroud_width/2, Z=shroud_height_l + shroud_height)
        
        返回：(叶根面, 围带面) 或 (叶根面, None)
        """
        # 参数字典别名
        p = self.params
        
        # 提取截面尺寸以提高可读性
        W_TOP = p['w_top']
        W_BASE = p['w_base']
        CHAMFER = p['chamfer_size']
        H_SHOULDER_TOP_R = p['h_shoulder_top_r']
        H_SHOULDER_TOP_L = p['h_shoulder_top_l']
        H_TOTAL_R = p['h_total_r']
        H_TOTAL_L = p['h_total_l']
        R_FILLET = p['r_fillet']  # 圆角半径
        
        # 围带参数
        # 围带是一个梯形，顶边水平，底边倾斜
        # - shroud_width: 围带宽度（左右对称）
        # - shroud_height_r: 围带右下角高度（右侧安装高度）
        # - shroud_height_l: 围带左下角高度（左侧安装高度）
        # - shroud_top_height: 围带顶边高度（左上和右上的高度一致）
        HAS_SHROUD = p.get('has_shroud', False)
        SHROUD_WIDTH = p.get('shroud_width', 0.0)
        SHROUD_TOP_HEIGHT = p.get('shroud_top_height', 0.0)   # 围带顶部高度（最高点）
        SHROUD_HEIGHT_R = p.get('shroud_height_r', 0.0)       # 围带右下角高度
        SHROUD_HEIGHT_L = p.get('shroud_height_l', 0.0)       # 围带左下角高度
        
        half_base = W_BASE / 2.0
        half_top = W_TOP / 2.0
        chamfer = min(max(CHAMFER, 0.0), half_base)
        half_bottom = half_base - chamfer
        
        # 线框构造器：按顺序收集边形成闭合环
        wire_maker = BRepBuilderAPI_MakeWire()
        
        # 辅助函数：在YZ平面（X=0）创建点
        def yz(y_val, z_val):
            return gp_Pnt(0, y_val, z_val)
        
        # 导入圆弧构造工具
        from OCC.Core.GC import GC_MakeArcOfCircle
        
        # ============================================================
        # 截面轮廓点（顺时针方向）：
        # 从底部右侧开始，绕一圈回到起点
        # 在肩部与顶部过渡处（2处）使用圆弧代替直角
        # ============================================================
        
        # 圆角半径（确保不超过可用空间）
        r = min(R_FILLET, (H_TOTAL_R - H_SHOULDER_TOP_R) / 2.0, (H_TOTAL_L - H_SHOULDER_TOP_L) / 2.0)
        
        # ============================================================
        # T型截面圆角说明：
        # 
        # 肩部与顶部过渡处是一个"台阶"：
        # - 肩部宽度 half_base = 16
        # - 顶部宽度 half_top = 14
        # - 台阶位置在 h_shoulder_top
        # 
        # 这个台阶的直角在 (half_top, h_shoulder_top) 处
        # 圆角应该"填充"这个内角，使台阶过渡更平滑
        # 
        # 正确的圆角几何：
        # - 圆弧起点：在水平边上，距离直角顶点 r（即 Y = half_top + r）
        # - 圆弧终点：在垂直边上，距离直角顶点 r（即 Z = h_shoulder_top + r）
        # - 圆心位置：在直角顶点向"外"偏移（即 Y = half_top + r, Z = h_shoulder_top + r）
        # ============================================================
        
        # 底部点
        p0 = yz(half_bottom, 0.0)
        p1 = yz(half_base, chamfer)
        p2 = yz(half_base, H_SHOULDER_TOP_R)
        
        # 右侧肩部过渡（圆角）
        # 直角顶点在 (half_top, H_SHOULDER_TOP_R)
        # 水平边从 half_base 向左到 half_top（Y减小方向）
        # 圆弧起点：水平边上，在直角顶点右侧 r 的位置
        # 圆弧终点：垂直边上，在直角顶点上方 r 的位置
        # 圆心：直角顶点向右上方偏移 r（实体的外侧）
        p3_arc_start = yz(half_top + r, H_SHOULDER_TOP_R)       # 水平边上
        p3_arc_end = yz(half_top, H_SHOULDER_TOP_R + r)         # 垂直边上
        p3_arc_center = yz(half_top + r, H_SHOULDER_TOP_R + r)  # 圆心在外侧
        
        p4 = yz(half_top, H_TOTAL_R)
        p5 = yz(-half_top, H_TOTAL_L)
        
        # 左侧肩部过渡（圆角）
        # 直角顶点在 (-half_top, H_SHOULDER_TOP_L)
        # 水平边向右到 -half_base（Y减小，即向更负的方向）
        # 圆弧起点：垂直边上，在直角顶点上方 r 的位置
        # 圆弧终点：水平边上，在直角顶点左侧 r 的位置
        # 圆心：直角顶点向左上方偏移 r
        p6_arc_start = yz(-half_top, H_SHOULDER_TOP_L + r)      # 垂直边上
        p6_arc_end = yz(-half_top - r, H_SHOULDER_TOP_L)        # 水平边上
        p6_arc_center = yz(-half_top - r, H_SHOULDER_TOP_L + r) # 圆心在外侧
        
        p7 = yz(-half_base, H_SHOULDER_TOP_L)
        p8 = yz(-half_base, chamfer)
        p9 = yz(-half_bottom, 0.0)
        
        # 添加直线边
        def add_line(pt1, pt2):
            if pt1.Distance(pt2) > 1e-6:
                wire_maker.Add(BRepBuilderAPI_MakeEdge(pt1, pt2).Edge())
        
        # 添加圆角圆弧（内凹圆角：圆弧向内凹入实体）
        def add_fillet_arc(start, end, center):
            import math
            # 计算圆弧中点：
            # 从圆心向弦中点方向，距离圆心为r
            chord_mid_y = (start.Y() + end.Y()) / 2.0
            chord_mid_z = (start.Z() + end.Z()) / 2.0
            
            # 从圆心指向弦中点的方向
            dy = chord_mid_y - center.Y()
            dz = chord_mid_z - center.Z()
            dist = math.sqrt(dy**2 + dz**2)
            
            if dist > 1e-6:
                # 圆弧中点在圆心向弦中点方向，距离为r
                arc_mid = yz(center.Y() + dy * r / dist, center.Z() + dz * r / dist)
            else:
                arc_mid = yz(chord_mid_y, chord_mid_z)
            
            arc_maker = GC_MakeArcOfCircle(start, arc_mid, end)
            if arc_maker.IsDone():
                wire_maker.Add(BRepBuilderAPI_MakeEdge(arc_maker.Value()).Edge())
            else:
                # 如果圆弧失败，回退到直线
                add_line(start, end)
        
        # 构建叶根轮廓（顺时针）
        # 底部和右侧
        add_line(p0, p1)
        add_line(p1, p2)
        add_line(p2, p3_arc_start)  # 到达右侧肩部圆角起点
        
        # 右侧肩部内圆角
        add_fillet_arc(p3_arc_start, p3_arc_end, p3_arc_center)
        
        # 顶部（从右侧圆角终点到左侧圆角起点）
        add_line(p3_arc_end, p4)
        add_line(p4, p5)
        add_line(p5, p6_arc_start)  # 到达左侧肩部圆角起点
        
        # 左侧肩部内圆角
        add_fillet_arc(p6_arc_start, p6_arc_end, p6_arc_center)
        
        # 左侧和底部
        add_line(p6_arc_end, p7)
        add_line(p7, p8)
        add_line(p8, p9)
        add_line(p9, p0)  # 闭合
        
        # 从构造器提取线框
        wire = wire_maker.Wire()
        
        # 应用ShapeFix修复线框：确保闭合、连接、有序
        sfw = ShapeFix_Wire()
        sfw.Load(wire)
        sfw.FixReorder()
        sfw.FixConnected()
        sfw.FixClosed()
        sfw.Perform()
        wire = sfw.Wire()
        
        # 从线框创建叶根平面面
        face_maker = BRepBuilderAPI_MakeFace(wire, True)
        if not face_maker.IsDone():
            raise RuntimeError(f"创建叶根截面失败。错误: {face_maker.Error()}")
        
        root_face = face_maker.Face()
        
        # ============================================================
        # 围带截面（可选）- 梯形
        # 围带是一个梯形：顶边水平，底边倾斜
        # - 右下: (Y=+shroud_width/2, Z=shroud_height_r)
        # - 右上: (Y=+shroud_width/2, Z=shroud_top_height)
        # - 左上: (Y=-shroud_width/2, Z=shroud_top_height)
        # - 左下: (Y=-shroud_width/2, Z=shroud_height_l)
        # ============================================================
        shroud_face = None
        if HAS_SHROUD and SHROUD_WIDTH > 0 and SHROUD_TOP_HEIGHT > 0:
            half_shroud = SHROUD_WIDTH / 2.0
            
            # 围带四个角点坐标（梯形）：
            # 顶边水平（左上和右上的Z坐标相同，都是SHROUD_TOP_HEIGHT）
            # 底边倾斜（左下和右下的Z坐标不同）
            s_rb = yz(half_shroud, SHROUD_HEIGHT_R)      # 右下: (+16, 198.93)
            s_rt = yz(half_shroud, SHROUD_TOP_HEIGHT)    # 右上: (+16, 207.3)
            s_lt = yz(-half_shroud, SHROUD_TOP_HEIGHT)   # 左上: (-16, 207.3)
            s_lb = yz(-half_shroud, SHROUD_HEIGHT_L)     # 左下: (-16, 193.66)
            
            # 构建围带线框（顺时针）
            shroud_wire_maker = BRepBuilderAPI_MakeWire()
            
            # 添加围带轮廓线段
            def add_shroud_line(pt1, pt2):
                if pt1.Distance(pt2) > 1e-6:
                    shroud_wire_maker.Add(BRepBuilderAPI_MakeEdge(pt1, pt2).Edge())
            
            add_shroud_line(s_rb, s_rt)  # 右边（垂直）
            add_shroud_line(s_rt, s_lt)  # 顶边（水平）
            add_shroud_line(s_lt, s_lb)  # 左边（垂直）
            add_shroud_line(s_lb, s_rb)  # 底边（斜边，闭合）
            
            shroud_wire = shroud_wire_maker.Wire()
            
            # 修复围带线框
            sfw_shroud = ShapeFix_Wire()
            sfw_shroud.Load(shroud_wire)
            sfw_shroud.FixReorder()
            sfw_shroud.FixConnected()
            sfw_shroud.FixClosed()
            sfw_shroud.Perform()
            shroud_wire = sfw_shroud.Wire()
            
            # 创建围带面
            shroud_face_maker = BRepBuilderAPI_MakeFace(shroud_wire, True)
            if shroud_face_maker.IsDone():
                shroud_face = shroud_face_maker.Face()
                print(f"    围带截面已创建（梯形）: 宽度={SHROUD_WIDTH}")
                print(f"    围带顶边高度: Z={SHROUD_TOP_HEIGHT}")
                print(f"    围带底边高度: 右侧Z={SHROUD_HEIGHT_R}, 左侧Z={SHROUD_HEIGHT_L}")
            else:
                print("    警告: 创建围带截面失败")
        
        return root_face, shroud_face

    # 在 YZ 平面创建矩形面（用于切除）
    def _make_rect_face_yz(self, y0, y1, z0, z1):
        """
        在YZ平面（X=0）创建矩形面。
        Y = 宽度，Z = 高度。
        """
        # 规范化边界范围
        y_min, y_max = (y0, y1) if y0 <= y1 else (y1, y0)
        z_min, z_max = (z0, z1) if z0 <= z1 else (z1, z0)

        # 构造矩形顶点序列（闭合）
        pts = [
            gp_Pnt(0, y_min, z_min),
            gp_Pnt(0, y_max, z_min),
            gp_Pnt(0, y_max, z_max),
            gp_Pnt(0, y_min, z_max),
            gp_Pnt(0, y_min, z_min),
        ]

        # 组装线框
        wire_maker = BRepBuilderAPI_MakeWire()
        for idx in range(len(pts) - 1):
            if pts[idx].Distance(pts[idx + 1]) > 1e-6:
                wire_maker.Add(BRepBuilderAPI_MakeEdge(pts[idx], pts[idx + 1]).Edge())

        # 生成面并校验
        face_maker = BRepBuilderAPI_MakeFace(wire_maker.Wire(), True)
        if not face_maker.IsDone():
            raise RuntimeError("创建颈部切除矩形面失败。")
        return face_maker.Face()

    # 生成带圆角的颈部切除草图（YZ 平面）
    def _make_neck_cutter_face_yz(self, y_inner, y_outer, z_bottom, z_top, fillet_radius, is_positive_side=True):
        """
        生成带圆角的颈部切除草图（YZ平面，X=0）。
        
        颈部凹槽的四个圆角圆心坐标（切除后在实体上形成圆角）：
        ============================================================
        正侧（Y > 0）的两个圆角：
        - 下角圆心：(w_neck/2 + r, h_base_top + r) = (9+2, 16+2) = (11, 18)
        - 上角圆心：(w_neck/2 + r, h_shoulder_bot - r) = (9+2, 35-2) = (11, 33)
        
        负侧（Y < 0）的两个圆角：
        - 下角圆心：(-w_neck/2 - r, h_base_top + r) = (-11, 18)
        - 上角圆心：(-w_neck/2 - r, h_shoulder_bot - r) = (-11, 33)
        
        圆弧向切除区域内部凹入，切除后实体上有正确的圆角过渡。
        ============================================================
        """
        from OCC.Core.GC import GC_MakeArcOfCircle
        import math
        
        # 基本参数与边界
        r = fillet_radius
        z_min = min(z_bottom, z_top)
        z_max = max(z_bottom, z_top)
        
        wire_maker = BRepBuilderAPI_MakeWire()
        
        # 构造 YZ 平面点
        def yz(y_val, z_val):
            return gp_Pnt(0, y_val, z_val)
        
        # 添加直线段
        def add_line(pt1, pt2):
            if pt1.Distance(pt2) > 1e-6:
                wire_maker.Add(BRepBuilderAPI_MakeEdge(pt1, pt2).Edge())
        
        # 添加圆角圆弧
        def add_fillet_arc(start, end, center_y, center_z):
            """添加圆角圆弧，圆心已知"""
            # 计算圆弧中点：从圆心向弦中点方向，距离为r
            chord_mid_y = (start.Y() + end.Y()) / 2.0
            chord_mid_z = (start.Z() + end.Z()) / 2.0
            
            dy = chord_mid_y - center_y
            dz = chord_mid_z - center_z
            dist = math.sqrt(dy**2 + dz**2)
            
            if dist > 1e-6:
                arc_mid = yz(center_y + dy * r / dist, center_z + dz * r / dist)
            else:
                arc_mid = yz(chord_mid_y, chord_mid_z)
            
            arc_maker = GC_MakeArcOfCircle(start, arc_mid, end)
            if arc_maker.IsDone():
                wire_maker.Add(BRepBuilderAPI_MakeEdge(arc_maker.Value()).Edge())
            else:
                add_line(start, end)
        
        # 正侧/负侧分别构造轮廓
        if is_positive_side:
            # 正侧矩形（Y > 0）
            # y_inner = w_neck/2 = 9, y_outer = w_base/2 = 16
            # 圆角在内侧（y_inner处）
            
            # 圆心坐标（在切除区域内部）
            # 下角圆心：(y_inner + r, z_min + r)
            # 上角圆心：(y_inner + r, z_max - r)
            center_bottom = (y_inner + r, z_min + r)
            center_top = (y_inner + r, z_max - r)
            
            # 圆弧起点和终点
            # 下角：从底边上的点到左边上的点
            lb_arc_start = yz(y_inner + r, z_min)      # 底边上
            lb_arc_end = yz(y_inner, z_min + r)        # 左边上
            
            # 上角：从左边上的点到顶边上的点
            lt_arc_start = yz(y_inner, z_max - r)      # 左边上
            lt_arc_end = yz(y_inner + r, z_max)        # 顶边上
            
            # 四个角点
            rb = yz(y_outer, z_min)   # 右下
            rt = yz(y_outer, z_max)   # 右上
            
            # 构建轮廓（从右下开始，逆时针）
            add_line(rb, lb_arc_start)                    # 底边
            add_fillet_arc(lb_arc_start, lb_arc_end, *center_bottom)  # 下角圆角
            add_line(lb_arc_end, lt_arc_start)            # 左边
            add_fillet_arc(lt_arc_start, lt_arc_end, *center_top)     # 上角圆角
            add_line(lt_arc_end, rt)                      # 顶边
            add_line(rt, rb)                              # 右边
            
        else:
            # 负侧矩形（Y < 0）
            # y_inner = -w_neck/2 = -9, y_outer = -w_base/2 = -16
            # 圆角在内侧（y_inner处，即Y值较大的一侧）
            
            # 圆心坐标（在切除区域内部）
            # 下角圆心：(y_inner - r, z_min + r) = (-9-2, 16+2) = (-11, 18)
            # 上角圆心：(y_inner - r, z_max - r) = (-9-2, 35-2) = (-11, 33)
            center_bottom = (y_inner - r, z_min + r)
            center_top = (y_inner - r, z_max - r)
            
            # 圆弧起点和终点
            # 下角：从右边上的点到底边上的点
            rb_arc_start = yz(y_inner, z_min + r)      # 右边上
            rb_arc_end = yz(y_inner - r, z_min)        # 底边上
            
            # 上角：从顶边上的点到右边上的点
            rt_arc_start = yz(y_inner - r, z_max)      # 顶边上
            rt_arc_end = yz(y_inner, z_max - r)        # 右边上
            
            # 四个角点
            lb = yz(y_outer, z_min)   # 左下
            lt = yz(y_outer, z_max)   # 左上
            
            # 构建轮廓（从左下开始，顺时针）
            add_line(lb, rb_arc_end)                      # 底边
            add_fillet_arc(rb_arc_end, rb_arc_start, *center_bottom)  # 下角圆角
            add_line(rb_arc_start, rt_arc_end)            # 右边
            add_fillet_arc(rt_arc_end, rt_arc_start, *center_top)     # 上角圆角
            add_line(rt_arc_start, lt)                    # 顶边
            add_line(lt, lb)                              # 左边
        
        # 修复线框：确保闭合、连接、有序
        sfw = ShapeFix_Wire()
        sfw.Load(wire_maker.Wire())
        sfw.FixReorder()
        sfw.FixConnected()
        sfw.FixClosed()
        sfw.Perform()
        wire = sfw.Wire()
        
        face_maker = BRepBuilderAPI_MakeFace(wire, True)
        if not face_maker.IsDone():
            raise RuntimeError("创建带圆角的颈部切除面失败。")
        return face_maker.Face()

    # 采样边的中点与端点
    def _edge_sample(self, edge):
        """
        采样边的中点和端点。
        返回：(中点, 起点, 终点)
        """
        # 计算参数范围并取中点
        curve = BRepAdaptor_Curve(edge)
        first = curve.FirstParameter()
        last = curve.LastParameter()
        mid = 0.5 * (first + last)
        return curve.Value(mid), curve.Value(first), curve.Value(last)

    # 收集需要倒圆角的边集合
    def _collect_fillet_edges(self, shape, w_neck, w_top, h_base_top, h_shoulder_bot,
                              h_shoulder_top_r, h_shoulder_top_l, root_radius, tol=0.5):
        """
        收集需要倒圆角的边。
        
        六个圆角位置（YZ平面坐标，Z相对于截面底部）：
        ============================================
        1. 颈部右下角: (Y=+w_neck/2, Z=h_base_top)        例: (+9, 16)
        2. 颈部左下角: (Y=-w_neck/2, Z=h_base_top)        例: (-9, 16)
        3. 颈部右上角: (Y=+w_neck/2, Z=h_shoulder_bot)    例: (+9, 35)
        4. 颈部左上角: (Y=-w_neck/2, Z=h_shoulder_bot)    例: (-9, 35)
        5. 右侧肩顶:   (Y=+w_top/2,  Z=h_shoulder_top_r)  例: (+14, 49.3)
        6. 左侧肩顶:   (Y=-w_top/2,  Z=h_shoulder_top_l)  例: (-14, 40)
        
        注意：实际几何体已平移到 Z = root_radius，因此实际边的Z坐标 = root_radius + 上述Z值
        """
        edges = []
        seen = set()

        # 去重收集边
        def add_edge(edge):
            key = edge.HashCode(1000000)
            if key in seen:
                return False
            seen.add(key)
            edges.append(edge)
            return True

        # 定义6个目标圆角位置（考虑root_radius偏移）
        # 格式: (Y坐标, Z坐标, 描述)
        fillet_targets = [
            (+w_neck / 2.0, root_radius + h_base_top,      "颈部右下角"),
            (-w_neck / 2.0, root_radius + h_base_top,      "颈部左下角"),
            (+w_neck / 2.0, root_radius + h_shoulder_bot,  "颈部右上角"),
            (-w_neck / 2.0, root_radius + h_shoulder_bot,  "颈部左上角"),
            (+w_top / 2.0,  root_radius + h_shoulder_top_r, "右侧肩顶"),
            (-w_top / 2.0,  root_radius + h_shoulder_top_l, "左侧肩顶"),
        ]
        
        print(f"    目标圆角位置 (Y, Z):")
        for y, z, desc in fillet_targets:
            print(f"      {desc}: ({y:.1f}, {z:.1f})")

        exp = TopExp_Explorer(shape, TopAbs_EDGE)
        edge_count = 0
        while exp.More():
            edge = topods.Edge(exp.Current())
            mid, p1, p2 = self._edge_sample(edge)
            edge_count += 1

            # 只选择沿X方向延伸的边（Y和Z坐标在两端点几乎相同）
            # 这些边是平行于X轴的直线边
            if abs(p1.Y() - p2.Y()) > tol or abs(p1.Z() - p2.Z()) > tol:
                exp.Next()
                continue

            y_val = mid.Y()
            z_val = mid.Z()

            # 检查边是否匹配任一目标圆角位置
            for target_y, target_z, desc in fillet_targets:
                if abs(y_val - target_y) <= tol and abs(z_val - target_z) <= tol:
                    if add_edge(edge):
                        print(f"      找到边: {desc} at Y={y_val:.2f}, Z={z_val:.2f}")
                    break

            exp.Next()

        print(f"    已扫描 {edge_count} 条边，找到 {len(edges)} 条需要倒圆角的边")
        return edges

    # 生成叶根 3D 实体（可选返回步骤）
    def generate(self, return_steps=False):
        """
        生成叶根3D实体。
        
        参数：
        - return_steps: 是否返回中间步骤形状（用于可视化）
        
        返回：
        - 如果return_steps=False，返回最终实体
        - 如果return_steps=True，返回(最终实体, 步骤列表)
        """
        # 协调从2D截面构建3D实体的过程
        print("  方法: X轴拉伸 + 圆周切除 + 颈部切除 + 圆角")
        steps = []

        # 提取常用参数
        p = self.params
        W_BASE = p['w_base']
        W_NECK = p['w_neck']
        W_TOP = p['w_top']  # 顶部宽度，用于肩部圆角位置计算
        H_BASE_TOP = p['h_base_top']
        H_NECK_LEN = p['h_neck_len']
        H_SHOULDER_BOT = H_BASE_TOP + H_NECK_LEN
        H_SHOULDER_TOP_R = p['h_shoulder_top_r']
        H_SHOULDER_TOP_L = p['h_shoulder_top_l']
        R_FILLET = p['r_fillet']
        
        # 围带参数
        HAS_SHROUD = p.get('has_shroud', False)

        # 步骤0：构建YZ平面截面（叶根 + 可选围带）
        root_face, shroud_face = self._build_2d_section()
        print("  步骤0: 构建2D截面...")
        if shroud_face is not None:
            print("    - 叶根截面 [OK]")
            print("    - 围带截面 [OK]")
        steps.append(("Step 0 - Section", root_face))

        # 步骤1：沿X轴拉伸（优化方案：平移后单次拉伸）
        # ============================================================
        # [逻辑优化说明] 为什么要平移后一次性拉伸？
        # ------------------------------------------------------------
        # 旧逻辑：从原点分别向 +X 和 -X 方向拉伸，然后进行 Fuse（融合）。
        # 弊端：虽然几何上是对接的，但在拓扑上，X=0 处会残留一条“接缝边 (Seam Edge)”。
        #       这条隐形的线会将叶根底面强制分割成两个面，并导致后续的
        #       UnifySameDomain 或倒圆角算法因处理奇点而崩溃。
        #
        # 新逻辑：
        # 1. 将 2D 截面沿 -X 方向平移 half_length（移动到起始端）。
        # 2. 从起始端向 +X 方向一次性拉伸 total_length。
        #
        # 优势：生成的实体在拓扑上是天然连续的单一实体，中间绝对没有接缝，
        #       从而彻底解决了“面被分割”和“程序崩溃”的问题。
        # ============================================================
        
        length = W_BASE * 5  # 总拉伸长度
        half_length = length / 2
        
        print(f"  步骤1: 沿X轴单次拉伸，总长度 = {length} (起点平移 -{half_length})...")
        
        # 1. 准备变换矩阵：将截面从原点平移到 -half_length 位置
        T_start = gp_Trsf()
        T_start.SetTranslation(gp_Vec(-half_length, 0, 0))
        
        # 2. 平移叶根截面
        moved_root_face = BRepBuilderAPI_Transform(root_face, T_start, True).Shape()
        
        # 3. 一次性拉伸叶根（全长）
        # 注意：这里只生成一个实体，没有任何缝隙
        prism = BRepPrimAPI_MakePrism(moved_root_face, gp_Vec(length, 0, 0), True).Shape()
        
        # 4. 如果有围带，同样处理
        if shroud_face is not None:
            print("    正在拉伸围带截面...")
            # 平移围带截面
            moved_shroud_face = BRepBuilderAPI_Transform(shroud_face, T_start, True).Shape()
            
            # 一次性拉伸围带（全长）
            shroud_prism = BRepPrimAPI_MakePrism(moved_shroud_face, gp_Vec(length, 0, 0), True).Shape()
            
            # 将围带与叶根融合（这是必要的融合，但不会在叶根表面产生分割线）
            combined_fuse = BRepAlgoAPI_Fuse(prism, shroud_prism)
            
            # 使用 Fuzzy Value 增强融合稳定性 (可选)
            # combined_fuse.SetFuzzyValue(0.01) 
            combined_fuse.Build()
            
            if not combined_fuse.IsDone():
                raise RuntimeError("叶根与围带融合失败。")
            prism = combined_fuse.Shape()
            print("    叶根与围带已融合")

        # 平移到径向工作高度（Z = root_radius）
        t_pos = gp_Trsf()
        t_pos.SetTranslation(gp_Vec(0, 0, self.root_radius))
        prism = BRepBuilderAPI_Transform(prism, t_pos, True).Shape()
        steps.append(("Step 1 - Extrude", prism))

        # 步骤1b：使用旋转基准面进行预倾斜切除
        # ============================================================
        # 不是旋转整个几何体，而是创建一个切除工具：
        # 1. 创建一个绕Z轴旋转了安装角的基准面
        # 2. 在这个新平面上绘制一个圆，直径 = 外接圆直径的2倍
        # 3. 将这个圆绕Y轴旋转切除拉伸体
        # 
        # 注意：如果有围带，需要计算同时包围叶根和围带的外接圆
        # ============================================================
        
        print(f"  步骤1b: 使用倾斜平面进行预倾斜切除（安装角 = {self.install_angle}°）...")
        
        # 计算外接圆半径（需要同时覆盖叶根和围带）
        # ============================================================
        # 叶根边界：Y从 -w_base/2 到 +w_base/2，Z从 0 到 max(h_total_r, h_total_l)
        # 围带边界（如果有）：Y从 -shroud_width/2 到 +shroud_width/2，
        #                    Z从 shroud_height_l 到 shroud_height_r + shroud_height
        # ============================================================
        half_base = W_BASE / 2.0
        root_max_height = max(p['h_total_r'], p['h_total_l'])
        
        # 如果有围带，计算围带的最大高度
        if HAS_SHROUD:
            shroud_width = p.get('shroud_width', 0.0)
            shroud_top_height = p.get('shroud_top_height', 0.0)  # 围带顶边高度（最高点）
            
            # 围带的最大高度 = 围带顶边高度（因为梯形顶边是最高的）
            shroud_max_height = shroud_top_height
            # 围带的最大宽度
            half_shroud = shroud_width / 2.0
            
            # 整体最大高度（叶根和围带中的较大者）
            max_height = max(root_max_height, shroud_max_height)
            # 整体最大半宽（叶根和围带中的较大者）
            max_half_width = max(half_base, half_shroud)
            
            print(f"    叶根最大高度: {root_max_height:.2f} mm")
            print(f"    围带最大高度: {shroud_max_height:.2f} mm")
        else:
            max_height = root_max_height
            max_half_width = half_base
        
        # 包围盒中心（使用整体高度的中心）
        center_y = 0.0
        center_z = max_height / 2.0
        
        # 外接圆半径（从中心到角点）
        circum_radius = math.sqrt(max_half_width**2 + (max_height / 2.0)**2)
        
        # 使用外接圆半径的2倍作为切除圆半径
        cut_circle_radius = circum_radius * 2.0
        
        print(f"    外接圆半径: {circum_radius:.2f} mm，切除圆半径: {cut_circle_radius:.2f} mm")
        
        # 在倾斜基准面上创建圆
        # 基准面是绕Z轴旋转了安装角的YZ平面
        # 圆心在截面中心位置（平移到root_radius高度后）
        from OCC.Core.GC import GC_MakeCircle
        from OCC.Core.gp import gp_Ax2, gp_Circ
        
        # 倾斜角度：绕Z轴旋转YZ平面，（输入的安装角取反）
        tilt_angle_rad = math.radians(-self.install_angle)
        
        # 倾斜平面的法向量（原本是X方向，现在绕Z轴旋转）
        tilted_normal = gp_Dir(math.cos(tilt_angle_rad), math.sin(tilt_angle_rad), 0)
        
        # 圆心在截面的几何中心（在root_radius高度处）
        circle_center = gp_Pnt(0, 0, self.root_radius + center_z)
        
        # 创建圆的坐标轴（法向量是倾斜方向）
        circle_axis = gp_Ax2(circle_center, tilted_normal)
        
        # 创建圆
        cut_circle = gp_Circ(circle_axis, cut_circle_radius)
        
        # 从圆创建边和线框
        from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
        circle_edge = BRepBuilderAPI_MakeEdge(cut_circle).Edge()
        circle_wire = BRepBuilderAPI_MakeWire(circle_edge).Wire()
        
        # 从线框创建面
        circle_face = BRepBuilderAPI_MakeFace(circle_wire, True).Face()
        
        # 旋转轴：Z=0处的Y轴（轮毂轴线）
        # 注意：拉伸体已经在root_radius高度，绕原点的Y轴旋转
        revolve_axis_pretilt = gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0))
        
        # 计算切除的旋转角度：360 - (360/叶片数)
        # 这保留了叶根扇区角度 (360/叶片数) 度
        sector_angle_deg = 360.0 / self.blade_count
        pretilt_cut_angle_deg = 360.0 - sector_angle_deg
        print(f"    预倾斜切除角度: {pretilt_cut_angle_deg:.4f}°（保留 {sector_angle_deg:.4f}° 扇区）")
        
        # 创建旋转实体 - 形成部分圆环形状
        pretilt_cutter_revol = BRepPrimAPI_MakeRevol(circle_face, revolve_axis_pretilt, math.radians(pretilt_cut_angle_deg), True)
        pretilt_cutter_revol.Build()
        if not pretilt_cutter_revol.IsDone():
            raise RuntimeError("预倾斜切除工具旋转失败。")
        pretilt_cutter = pretilt_cutter_revol.Shape()
        
        # 用旋转实体切除拉伸体
        pretilt_cut = BRepAlgoAPI_Cut(prism, pretilt_cutter)
        if not pretilt_cut.IsDone():
            raise RuntimeError("预倾斜切除操作失败。")
        prism = pretilt_cut.Shape()
        steps.append(("Step 1b - Pre-tilt", prism))


        # 步骤2：通过旋转切除颈部凹槽
        # ============================================================
        # 颈部切除使用带圆角的矩形草图：
        # - 正侧矩形（Y > 0）：在靠近颈部中心的两个角（Y = w_neck/2）添加圆角
        # - 负侧矩形（Y < 0）：在靠近颈部中心的两个角（Y = -w_neck/2）添加圆角
        # - 共4个圆角：(±9, 16) 和 (±9, 35)
        # ============================================================
        print("  步骤2: 旋转切除颈部凹槽（带圆角）...")
        z_outer = W_BASE  # 延伸到底座外侧以确保完全切除
        z_inner = W_NECK / 2.0

        # 定义颈部切除的平移和旋转轴
        t_cutter_pos = gp_Trsf()
        t_cutter_pos.SetTranslation(gp_Vec(0, 0, self.root_radius))
        revol_axis = gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0))

        # 使用带圆角的颈部切除草图
        # 正侧：y_inner = z_inner (w_neck/2), y_outer = z_outer (w_base)
        neck_face_pos = self._make_neck_cutter_face_yz(
            y_inner=z_inner,       # 靠近颈部中心
            y_outer=z_outer,       # 远离颈部
            z_bottom=H_BASE_TOP,   # 底部高度
            z_top=H_SHOULDER_BOT,  # 顶部高度
            fillet_radius=R_FILLET,
            is_positive_side=True
        )
        # 负侧：y_inner = -z_inner (-w_neck/2), y_outer = -z_outer (-w_base)
        neck_face_neg = self._make_neck_cutter_face_yz(
            y_inner=-z_inner,      # 靠近颈部中心
            y_outer=-z_outer,      # 远离颈部
            z_bottom=H_BASE_TOP,
            z_top=H_SHOULDER_BOT,
            fillet_radius=R_FILLET,
            is_positive_side=False
        )

        neck_face_pos = BRepBuilderAPI_Transform(neck_face_pos, t_cutter_pos, True).Shape()
        neck_face_neg = BRepBuilderAPI_Transform(neck_face_neg, t_cutter_pos, True).Shape()

        neck_revol_pos = BRepPrimAPI_MakeRevol(neck_face_pos, revol_axis, math.radians(360.0), True)
        neck_revol_pos.Build()
        if not neck_revol_pos.IsDone():
            raise RuntimeError("Neck cutter (positive) revolve failed.")
        neck_revol_neg = BRepPrimAPI_MakeRevol(neck_face_neg, revol_axis, math.radians(360.0), True)
        neck_revol_neg.Build()
        if not neck_revol_neg.IsDone():
            raise RuntimeError("Neck cutter (negative) revolve failed.")

        neck_fuse = BRepAlgoAPI_Fuse(neck_revol_pos.Shape(), neck_revol_neg.Shape())
        if not neck_fuse.IsDone():
            raise RuntimeError("颈部切除工具融合失败。")
        neck_cutter = neck_fuse.Shape()

        neck_cut = BRepAlgoAPI_Cut(prism, neck_cutter)
        if not neck_cut.IsDone():
            raise RuntimeError("颈部切除失败。")
        trimmed = neck_cut.Shape()
        steps.append(("Step 2 - Neck Cut", trimmed))

        # 步骤3：最终形状（圆角已在草图中完成）
        # ============================================================
        # 圆角现在在2D草图阶段就已经绘制好，无需后处理：
        # - 肩部2个圆角：在 _build_2d_section() 中绘制
        # - 颈部4个圆角：在 _make_neck_cutter_face_yz() 中绘制
        # ============================================================
        print("  步骤3: 最终形状（圆角已在2D草图中完成）...")
        solid = trimmed
        
        from OCC.Core.TopAbs import TopAbs_SOLID, TopAbs_COMPOUND
        from OCC.Core.TopExp import TopExp_Explorer
        
        # 检查形状类型（仅供信息，不进行合并）
        if solid.ShapeType() == TopAbs_SOLID:
            print("    结果是单一实体(SOLID)。")
        elif solid.ShapeType() == TopAbs_COMPOUND:
            # 统计compound中的实体数量
            solid_count = 0
            exp = TopExp_Explorer(solid, TopAbs_SOLID)
            while exp.More():
                solid_count += 1
                exp.Next()
            print(f"    结果是复合体(COMPOUND)，包含 {solid_count} 个实体。")
            if solid_count > 1:
                print("    注意: STEP文件将作为装配体导入CAD软件。")
        else:
            print(f"    结果类型: {solid.ShapeType()}。")
        
        steps.append(("Step 3 - Final", solid))

        # 步骤4：平移到重心位置
        # ============================================================
        CENTER_DISTANCE = p.get('center_distance', 0.0)
        
        if abs(CENTER_DISTANCE) > 1e-6:
            print(f"  步骤4: 平移到重心位置 (中心距离 = {CENTER_DISTANCE})...")
            
            # 计算偏移量
            # 距离 = center_distance - (w_base / 2) * tan(安装角)
            # 这里的安装角是输入的角度，直接使用
            half_base = W_BASE / 2.0
            tan_angle = math.tan(math.radians(self.install_angle))
            
            offset_value = CENTER_DISTANCE - (half_base * tan_angle)
            
            # 平移向量：沿X轴正方向平移 offset_value
            # T = (offset_value, 0, 0)
            
            print(f"    半底宽: {half_base}, tan({self.install_angle}°): {tan_angle:.4f}")
            print(f"    平移距离 = {CENTER_DISTANCE} - ({half_base} * {tan_angle:.4f}) = {offset_value:.4f}")
            print(f"    执行平移: X轴平移 {offset_value:.4f} mm (正方向)")
            
            trsf = gp_Trsf()
            trsf.SetTranslation(gp_Vec(offset_value, 0, 0))
            
            solid = BRepBuilderAPI_Transform(solid, trsf, True).Shape()
            steps.append(("Step 4 - Translation", solid))
        else:
            print("  步骤4: 无需平移 (中心距离为0)")
            steps.append(("Step 4 - No Translation", solid))

        if return_steps:
            return solid, steps
        return solid


Point3D = Tuple[float, float, float]


@dataclass(frozen=True)
class SupportFaceModel:
    role: str
    face_id: str
    boundary_edge_ids: Tuple[str, ...]
    surface: NurbsSurface
    metadata: Dict[str, object] = field(default_factory=dict)


@dataclass
class StructuredRootSupportModel:
    name: str
    shell_model: ShellModel
    support_faces: Dict[str, SupportFaceModel] = field(default_factory=dict)
    feature_curves: Dict[str, NurbsCurve3D] = field(default_factory=dict)
    metadata: Dict[str, object] = field(default_factory=dict)

    def to_semantic_snapshot(self) -> Dict[str, object]:
        """导出 structured root/shroud 语义摘要，供缓存 / UI 恢复使用。"""
        support_roles = sorted(str(role) for role in (self.support_faces or {}).keys())
        feature_ids = sorted(str(key) for key in (self.feature_curves or {}).keys())
        return {
            "name": str(self.name),
            "face_count": len(getattr(self.shell_model, "faces", {})),
            "edge_count": len(getattr(self.shell_model, "edges", {})),
            "support_face_roles": support_roles,
            "feature_curve_ids": feature_ids,
            "metadata": dict(self.metadata or {}),
        }


class RootSurfaceBuilder:
    """根部/围带支撑面构造器。

    第一版只生成对过渡建模最关键的 support faces：
    - `root.interface`：叶根顶面
    - `shroud.interface`：围带下表面（与叶身连接）
    - `shroud.cap`：围带顶表面（可选，便于后续扩展）
    """

    def __init__(
        self,
        root_params,
        install_angle=26.0,
        blade_count=136,
        root_radius=433.7,
        span_length=None,
        length_factor=5.0,
        exact_grid=True,
        logger=None,
    ):
        self.params = dict(root_params or {})
        self.install_angle = float(install_angle)
        self.blade_count = int(blade_count)
        self.root_radius = float(root_radius)
        self.span_length = None if span_length is None else float(span_length)
        self.length_factor = float(length_factor)
        self.exact_grid = bool(exact_grid)
        self.logger = logger

    @classmethod
    def from_root_generator(
        cls,
        generator: BladeRoot3D,
        span_length=None,
        exact_grid=True,
        logger=None,
    ) -> "RootSurfaceBuilder":
        return cls(
            root_params=generator.params,
            install_angle=generator.install_angle,
            blade_count=generator.blade_count,
            root_radius=generator.root_radius,
            span_length=span_length,
            exact_grid=exact_grid,
            logger=logger,
        )

    def _log(self, message: str) -> None:
        if self.logger is None:
            return
        try:
            self.logger(message)
        except Exception:
            pass

    def _resolved_length(self) -> float:
        if self.span_length is not None and self.span_length > 0:
            return self.span_length
        width = float(self.params.get("w_base", 0.0))
        if width <= 0:
            raise ValueError("root_params['w_base'] 必须为正值。")
        return width * self.length_factor

    def _translation_offset(self) -> float:
        center_distance = float(self.params.get("center_distance", 0.0))
        if abs(center_distance) <= 1.0e-9:
            return 0.0
        half_base = float(self.params["w_base"]) / 2.0
        return center_distance - (half_base * math.tan(math.radians(self.install_angle)))

    def _x_bounds(self) -> Tuple[float, float]:
        length = self._resolved_length()
        half_length = length / 2.0
        x_offset = self._translation_offset()
        return -half_length + x_offset, half_length + x_offset

    def _root_interface_line(self) -> Tuple[Point3D, Point3D]:
        half_top = float(self.params["w_top"]) / 2.0
        z_right = self.root_radius + float(self.params["h_total_r"])
        z_left = self.root_radius + float(self.params["h_total_l"])
        return (0.0, half_top, z_right), (0.0, -half_top, z_left)

    def _shroud_interface_line(self) -> Tuple[Point3D, Point3D]:
        if not self.params.get("has_shroud", False):
            raise ValueError("当前参数未启用围带。")
        half_width = float(self.params["shroud_width"]) / 2.0
        z_right = self.root_radius + float(self.params["shroud_height_r"])
        z_left = self.root_radius + float(self.params["shroud_height_l"])
        return (0.0, half_width, z_right), (0.0, -half_width, z_left)

    def _shroud_cap_line(self) -> Tuple[Point3D, Point3D]:
        if not self.params.get("has_shroud", False):
            raise ValueError("当前参数未启用围带。")
        half_width = float(self.params["shroud_width"]) / 2.0
        z_top = self.root_radius + float(self.params["shroud_top_height"])
        return (0.0, half_width, z_top), (0.0, -half_width, z_top)

    def _root_base_line(self) -> Tuple[Point3D, Point3D]:
        half_base = float(self.params["w_base"]) / 2.0
        chamfer = float(self.params.get("chamfer_size", 0.0))
        half_bottom = max(half_base - chamfer, half_base * 0.5)
        z_base = self.root_radius
        return (0.0, half_bottom, z_base), (0.0, -half_bottom, z_base)

    @staticmethod
    def _line_to_x_bounds(start_end, x_min: float, x_max: float) -> Tuple[Point3D, Point3D, Point3D, Point3D]:
        right, left = start_end
        return (
            (float(x_min), float(right[1]), float(right[2])),
            (float(x_min), float(left[1]), float(left[2])),
            (float(x_max), float(right[1]), float(right[2])),
            (float(x_max), float(left[1]), float(left[2])),
        )

    def _register_vertex(self, shell_model: ShellModel, vertex_id: str, point: Point3D) -> None:
        shell_model.add_vertex(TopoVertex(vertex_id=vertex_id, point=point, metadata={"generated_by": "RootSurfaceBuilder"}))

    def _register_edge(
        self,
        shell_model: ShellModel,
        edge_id: str,
        points,
        start_vertex_id: str,
        end_vertex_id: str,
        semantic_role: str,
    ) -> NurbsCurve3D:
        curve = make_curve3d_from_points(points, degree=1, exact_polyline=True, metadata={"role": semantic_role})
        shell_model.add_edge(
            TopoEdge(
                edge_id=edge_id,
                curve3d=curve,
                start_vertex_id=start_vertex_id,
                end_vertex_id=end_vertex_id,
                semantic_role=semantic_role,
                metadata={"generated_by": "RootSurfaceBuilder"},
            )
        )
        return curve

    def _register_support_face(
        self,
        shell_model: ShellModel,
        support_faces: Dict[str, SupportFaceModel],
        feature_curves: Dict[str, NurbsCurve3D],
        face_key: str,
        semantic_role: str,
        corners: Tuple[Point3D, Point3D, Point3D, Point3D],
    ) -> None:
        p_xmin_right, p_xmin_left, p_xmax_right, p_xmax_left = corners
        prefix = face_key.replace(".", "_")
        vertices = {
            "v.%s.xmin.right" % prefix: p_xmin_right,
            "v.%s.xmin.left" % prefix: p_xmin_left,
            "v.%s.xmax.right" % prefix: p_xmax_right,
            "v.%s.xmax.left" % prefix: p_xmax_left,
        }
        for vertex_id, point in vertices.items():
            self._register_vertex(shell_model, vertex_id, point)

        edge_ids = {
            "xmin": "edge.%s.xmin" % face_key,
            "xmax": "edge.%s.xmax" % face_key,
            "right": "edge.%s.right" % face_key,
            "left": "edge.%s.left" % face_key,
        }
        feature_curves[edge_ids["xmin"]] = self._register_edge(
            shell_model,
            edge_ids["xmin"],
            [p_xmin_right, p_xmin_left],
            "v.%s.xmin.right" % prefix,
            "v.%s.xmin.left" % prefix,
            "%s.xmin" % semantic_role,
        )
        feature_curves[edge_ids["xmax"]] = self._register_edge(
            shell_model,
            edge_ids["xmax"],
            [p_xmax_right, p_xmax_left],
            "v.%s.xmax.right" % prefix,
            "v.%s.xmax.left" % prefix,
            "%s.xmax" % semantic_role,
        )
        feature_curves[edge_ids["right"]] = self._register_edge(
            shell_model,
            edge_ids["right"],
            [p_xmin_right, p_xmax_right],
            "v.%s.xmin.right" % prefix,
            "v.%s.xmax.right" % prefix,
            "%s.right" % semantic_role,
        )
        feature_curves[edge_ids["left"]] = self._register_edge(
            shell_model,
            edge_ids["left"],
            [p_xmin_left, p_xmax_left],
            "v.%s.xmin.left" % prefix,
            "v.%s.xmax.left" % prefix,
            "%s.left" % semantic_role,
        )

        loop_id = "loop.%s" % face_key
        face_id = "face.%s" % face_key
        shell_model.add_loop(
            TrimLoop(
                loop_id=loop_id,
                edges=[
                    LoopEdgeRef(edge_ids["xmin"], False),
                    LoopEdgeRef(edge_ids["left"], False),
                    LoopEdgeRef(edge_ids["xmax"], True),
                    LoopEdgeRef(edge_ids["right"], True),
                ],
            )
        )
        surface = make_surface_from_grid(
            [
                [p_xmin_right, p_xmin_left],
                [p_xmax_right, p_xmax_left],
            ],
            degree_u=1,
            degree_v=1,
            exact_grid=self.exact_grid,
            metadata={"role": semantic_role},
        )
        shell_model.add_face(
            TopoFace(
                face_id=face_id,
                support_surface=surface,
                outer_loop_id=loop_id,
                semantic_role=semantic_role,
                metadata={"generated_by": "RootSurfaceBuilder"},
            )
        )
        support_faces[face_key] = SupportFaceModel(
            role=semantic_role,
            face_id=face_id,
            boundary_edge_ids=(edge_ids["xmin"], edge_ids["left"], edge_ids["xmax"], edge_ids["right"]),
            surface=surface,
        )

    @staticmethod
    def _face_prefix(face_key: str) -> str:
        return face_key.replace(".", "_")

    @classmethod
    def _vertex_id(cls, face_key: str, x_side: str, lateral_side: str) -> str:
        return "v.%s.%s.%s" % (cls._face_prefix(face_key), x_side, lateral_side)

    @staticmethod
    def _edge_id(face_key: str, edge_role: str) -> str:
        return "edge.%s.%s" % (face_key, edge_role)

    def _register_bridge_face(
        self,
        shell_model: ShellModel,
        face_key: str,
        semantic_role: str,
        corners: Tuple[Point3D, Point3D, Point3D, Point3D],
        edge_sequence,
    ) -> None:
        p_a, p_b, p_c, p_d = corners
        loop_id = "loop.%s" % face_key
        face_id = "face.%s" % face_key
        shell_model.add_loop(
            TrimLoop(
                loop_id=loop_id,
                edges=list(edge_sequence),
                metadata={"generated_by": "RootSurfaceBuilder"},
            )
        )
        surface = make_surface_from_grid(
            [
                [p_a, p_b],
                [p_d, p_c],
            ],
            degree_u=1,
            degree_v=1,
            exact_grid=self.exact_grid,
            metadata={"role": semantic_role},
        )
        shell_model.add_face(
            TopoFace(
                face_id=face_id,
                support_surface=surface,
                outer_loop_id=loop_id,
                semantic_role=semantic_role,
                metadata={"generated_by": "RootSurfaceBuilder"},
            )
        )

    def _register_parallel_face_bridge(
        self,
        shell_model: ShellModel,
        feature_curves: Dict[str, NurbsCurve3D],
        lower_face_key: str,
        upper_face_key: str,
        bridge_prefix: str,
        semantic_prefix: str,
    ) -> None:
        corner_pairs = {
            "xmin.right": (
                self._vertex_id(lower_face_key, "xmin", "right"),
                self._vertex_id(upper_face_key, "xmin", "right"),
            ),
            "xmin.left": (
                self._vertex_id(lower_face_key, "xmin", "left"),
                self._vertex_id(upper_face_key, "xmin", "left"),
            ),
            "xmax.right": (
                self._vertex_id(lower_face_key, "xmax", "right"),
                self._vertex_id(upper_face_key, "xmax", "right"),
            ),
            "xmax.left": (
                self._vertex_id(lower_face_key, "xmax", "left"),
                self._vertex_id(upper_face_key, "xmax", "left"),
            ),
        }
        bridge_edge_ids = {}
        for corner_key, (start_vertex_id, end_vertex_id) in corner_pairs.items():
            edge_id = "edge.%s.%s" % (bridge_prefix, corner_key)
            start_point = shell_model.vertices[start_vertex_id].point
            end_point = shell_model.vertices[end_vertex_id].point
            bridge_edge_ids[corner_key] = edge_id
            feature_curves[edge_id] = self._register_edge(
                shell_model,
                edge_id,
                [start_point, end_point],
                start_vertex_id,
                end_vertex_id,
                "%s.%s" % (semantic_prefix, corner_key),
            )

        lower_xmin = self._edge_id(lower_face_key, "xmin")
        lower_xmax = self._edge_id(lower_face_key, "xmax")
        lower_right = self._edge_id(lower_face_key, "right")
        lower_left = self._edge_id(lower_face_key, "left")
        upper_xmin = self._edge_id(upper_face_key, "xmin")
        upper_xmax = self._edge_id(upper_face_key, "xmax")
        upper_right = self._edge_id(upper_face_key, "right")
        upper_left = self._edge_id(upper_face_key, "left")

        p_lower_xmin_right = shell_model.vertices[corner_pairs["xmin.right"][0]].point
        p_lower_xmin_left = shell_model.vertices[corner_pairs["xmin.left"][0]].point
        p_lower_xmax_right = shell_model.vertices[corner_pairs["xmax.right"][0]].point
        p_lower_xmax_left = shell_model.vertices[corner_pairs["xmax.left"][0]].point
        p_upper_xmin_right = shell_model.vertices[corner_pairs["xmin.right"][1]].point
        p_upper_xmin_left = shell_model.vertices[corner_pairs["xmin.left"][1]].point
        p_upper_xmax_right = shell_model.vertices[corner_pairs["xmax.right"][1]].point
        p_upper_xmax_left = shell_model.vertices[corner_pairs["xmax.left"][1]].point

        self._register_bridge_face(
            shell_model=shell_model,
            face_key="%s.xmin" % bridge_prefix,
            semantic_role="%s.xmin" % semantic_prefix,
            corners=(p_lower_xmin_right, p_lower_xmin_left, p_upper_xmin_left, p_upper_xmin_right),
            edge_sequence=[
                LoopEdgeRef(lower_xmin, False),
                LoopEdgeRef(bridge_edge_ids["xmin.left"], False),
                LoopEdgeRef(upper_xmin, True),
                LoopEdgeRef(bridge_edge_ids["xmin.right"], True),
            ],
        )
        self._register_bridge_face(
            shell_model=shell_model,
            face_key="%s.xmax" % bridge_prefix,
            semantic_role="%s.xmax" % semantic_prefix,
            corners=(p_lower_xmax_right, p_lower_xmax_left, p_upper_xmax_left, p_upper_xmax_right),
            edge_sequence=[
                LoopEdgeRef(lower_xmax, False),
                LoopEdgeRef(bridge_edge_ids["xmax.left"], False),
                LoopEdgeRef(upper_xmax, True),
                LoopEdgeRef(bridge_edge_ids["xmax.right"], True),
            ],
        )
        self._register_bridge_face(
            shell_model=shell_model,
            face_key="%s.right" % bridge_prefix,
            semantic_role="%s.right" % semantic_prefix,
            corners=(p_lower_xmin_right, p_lower_xmax_right, p_upper_xmax_right, p_upper_xmin_right),
            edge_sequence=[
                LoopEdgeRef(lower_right, False),
                LoopEdgeRef(bridge_edge_ids["xmax.right"], False),
                LoopEdgeRef(upper_right, True),
                LoopEdgeRef(bridge_edge_ids["xmin.right"], True),
            ],
        )
        self._register_bridge_face(
            shell_model=shell_model,
            face_key="%s.left" % bridge_prefix,
            semantic_role="%s.left" % semantic_prefix,
            corners=(p_lower_xmin_left, p_lower_xmax_left, p_upper_xmax_left, p_upper_xmin_left),
            edge_sequence=[
                LoopEdgeRef(lower_left, False),
                LoopEdgeRef(bridge_edge_ids["xmax.left"], False),
                LoopEdgeRef(upper_left, True),
                LoopEdgeRef(bridge_edge_ids["xmin.left"], True),
            ],
        )

    def build(self) -> StructuredRootSupportModel:
        self._log("RootSurfaceBuilder: building support faces...")
        x_min, x_max = self._x_bounds()
        shell_model = ShellModel(
            shell_id="root_support.shell",
            metadata={
                "generated_by": "RootSurfaceBuilder",
                "x_min": x_min,
                "x_max": x_max,
            },
        )
        support_faces = {}
        feature_curves = {}

        root_corners = self._line_to_x_bounds(self._root_interface_line(), x_min, x_max)
        self._register_support_face(
            shell_model=shell_model,
            support_faces=support_faces,
            feature_curves=feature_curves,
            face_key="root.interface",
            semantic_role="root.interface",
            corners=root_corners,
        )
        root_base_corners = self._line_to_x_bounds(self._root_base_line(), x_min, x_max)
        self._register_support_face(
            shell_model=shell_model,
            support_faces=support_faces,
            feature_curves=feature_curves,
            face_key="root.base",
            semantic_role="root.base",
            corners=root_base_corners,
        )
        self._register_parallel_face_bridge(
            shell_model=shell_model,
            feature_curves=feature_curves,
            lower_face_key="root.base",
            upper_face_key="root.interface",
            bridge_prefix="root.skin",
            semantic_prefix="root.skin",
        )

        if self.params.get("has_shroud", False):
            shroud_interface_corners = self._line_to_x_bounds(self._shroud_interface_line(), x_min, x_max)
            self._register_support_face(
                shell_model=shell_model,
                support_faces=support_faces,
                feature_curves=feature_curves,
                face_key="shroud.interface",
                semantic_role="shroud.interface",
                corners=shroud_interface_corners,
            )
            shroud_cap_corners = self._line_to_x_bounds(self._shroud_cap_line(), x_min, x_max)
            self._register_support_face(
                shell_model=shell_model,
                support_faces=support_faces,
                feature_curves=feature_curves,
                face_key="shroud.cap",
                semantic_role="shroud.cap",
                corners=shroud_cap_corners,
            )
            self._register_parallel_face_bridge(
                shell_model=shell_model,
                feature_curves=feature_curves,
                lower_face_key="shroud.interface",
                upper_face_key="shroud.cap",
                bridge_prefix="shroud.skin",
                semantic_prefix="shroud.skin",
            )

        self._log(
            "RootSurfaceBuilder: created %d faces and %d edges."
            % (len(shell_model.faces), len(shell_model.edges))
        )
        return StructuredRootSupportModel(
            name="root_support_model",
            shell_model=shell_model,
            support_faces=support_faces,
            feature_curves=feature_curves,
            metadata={
                "install_angle": self.install_angle,
                "root_radius": self.root_radius,
                "translation_offset": self._translation_offset(),
                "x_bounds": (x_min, x_max),
            },
        )
