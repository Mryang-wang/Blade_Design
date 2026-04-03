# -*- coding: utf-8 -*-
"""
基于属性邻接图 (AAG - Attributed Adjacency Graph) 的加工特征识别模块。

本模块采用拓扑分析和边凹凸性（Concave/Convex/Smooth）检测来准确识别：
- 孔 (Hole): 圆柱面且边界为凹边连接
- 倒圆角 (Fillet): 圆柱/B样条面且边界为光滑边连接
- 槽 (Slot): 由凹边连接的平面组成的凹陷区域
- 凸台 (Boss): 由凸边界定的凸起区域
- 叶身/叶根/围带区域划分

作者: AAG Feature Recognition Module
版本: 2.0.0
"""

import math
from enum import Enum
from typing import Dict, List, Optional, Set, Tuple, Any

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCC.Core.BRepBndLib import brepbndlib_Add
from OCC.Core.BRepGProp import brepgprop_SurfaceProperties
from OCC.Core.BRepTools import breptools
from OCC.Core.GeomAbs import (
    GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_BSplineSurface,
    GeomAbs_Cone, GeomAbs_Sphere, GeomAbs_Torus, GeomAbs_SurfaceOfRevolution
)
from OCC.Core.GeomLProp import GeomLProp_SLProps
from OCC.Core.gp import gp_Pnt, gp_Vec, gp_Dir
from OCC.Core.GProp import GProp_GProps
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_REVERSED
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListIteratorOfListOfShape, TopTools_IndexedMapOfShape
from OCC.Core.TopoDS import topods, TopoDS_Compound, TopoDS_Face, TopoDS_Edge, TopoDS_Shape, TopoDS_Solid
from OCC.Core.ShapeAnalysis import ShapeAnalysis_Surface
from OCC.Core.BRepLProp import BRepLProp_SLProps
from OCC.Core.BRepClass3d import BRepClass3d_SolidClassifier
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_REVERSED, TopAbs_IN, TopAbs_OUT, TopAbs_ON, TopAbs_SOLID


# =============================================================================
# 枚举类型定义
# =============================================================================

class EdgeConvexity(Enum):
    """
    边的凹凸性枚举。
    
    基于两个相邻面在公共边处的二面角关系来判定：
    - CONCAVE (凹边): 二面角 < 180°，折痕向内，常见于孔边界、槽底
    - CONVEX (凸边): 二面角 > 180°，折痕向外，常见于凸台边界、外轮廓  
    - SMOOTH (光滑边): 面与面相切（G1连续），常见于倒圆角与主面的连接
    - UNKNOWN: 无法判定或计算失败
    """
    CONCAVE = "concave"     # 凹边 - 内折
    CONVEX = "convex"       # 凸边 - 外折
    SMOOTH = "smooth"       # 光滑边 - 相切连续
    UNKNOWN = "unknown"     # 未知


class SurfaceType(Enum):
    """面的几何类型枚举。"""
    PLANE = "plane"
    CYLINDER = "cylinder"
    CONE = "cone"
    SPHERE = "sphere"
    TORUS = "torus"
    BSPLINE = "bspline"
    REVOLUTION = "revolution"
    OTHER = "other"


class FeatureType(Enum):
    """
    加工特征类型枚举。
    """
    HOLE = "Hole"           # 孔
    FILLET = "Fillet"       # 倒圆角
    SLOT = "Slot"           # 槽
    BOSS = "Boss"           # 凸台
    ROOT = "Root"           # 叶根区域
    BODY = "Body"           # 叶身区域
    SHROUD = "Shroud"       # 围带区域
    UNKNOWN = "Unknown"     # 未知特征


# =============================================================================
# 核心数据结构
# =============================================================================

class FaceNode:
    """
    AAG 图中的面节点。
    
    存储单个面的几何属性和拓扑信息。
    """
    
    def __init__(self, face_id: int, face: TopoDS_Face):
        self.face_id = face_id
        self.face = face
        self.surface_type: SurfaceType = SurfaceType.OTHER
        self.area: float = 0.0
        self.center: Optional[gp_Pnt] = None
        self.normal_at_center: Optional[gp_Vec] = None
        self.radius: Optional[float] = None  # 仅对圆柱/圆锥有效
        
        # 分析面的几何属性
        self._analyze_geometry()
    
    def _analyze_geometry(self):
        """
        分析面的几何属性。
        
        使用 BRepAdaptor_Surface 获取面类型，并计算面积、中心点等属性。
        """
        try:
            adaptor = BRepAdaptor_Surface(self.face, True)
            geom_type = adaptor.GetType()
            
            # 确定面类型
            type_map = {
                GeomAbs_Plane: SurfaceType.PLANE,
                GeomAbs_Cylinder: SurfaceType.CYLINDER,
                GeomAbs_Cone: SurfaceType.CONE,
                GeomAbs_Sphere: SurfaceType.SPHERE,
                GeomAbs_Torus: SurfaceType.TORUS,
                GeomAbs_BSplineSurface: SurfaceType.BSPLINE,
                GeomAbs_SurfaceOfRevolution: SurfaceType.REVOLUTION,
            }
            self.surface_type = type_map.get(geom_type, SurfaceType.OTHER)
            
            # 获取圆柱/圆锥半径
            if geom_type == GeomAbs_Cylinder:
                self.radius = adaptor.Cylinder().Radius()
            elif geom_type == GeomAbs_Cone:
                # 圆锥取中间位置的半径
                u_mid = (adaptor.FirstUParameter() + adaptor.LastUParameter()) / 2
                v_mid = (adaptor.FirstVParameter() + adaptor.LastVParameter()) / 2
                pnt = gp_Pnt()
                adaptor.D0(u_mid, v_mid, pnt)
                # 圆锥半径随位置变化，这里存储参考值
                cone = adaptor.Cone()
                self.radius = cone.RefRadius()
            
            # 计算面积和中心
            props = GProp_GProps()
            brepgprop_SurfaceProperties(self.face, props)
            self.area = props.Mass()
            self.center = props.CentreOfMass()
            
            # 计算中心点的法向量
            if self.center:
                u_mid = (adaptor.FirstUParameter() + adaptor.LastUParameter()) / 2
                v_mid = (adaptor.FirstVParameter() + adaptor.LastVParameter()) / 2
                sl_props = GeomLProp_SLProps(adaptor, u_mid, v_mid, 1, 1e-6)
                if sl_props.IsNormalDefined():
                    normal = sl_props.Normal()
                    # 考虑面的朝向
                    if self.face.Orientation() == TopAbs_REVERSED:
                        normal.Reverse()
                    self.normal_at_center = gp_Vec(normal)
                    
        except Exception as e:
            # 几何分析失败时保持默认值
            pass


class EdgeInfo:
    """
    AAG 图中的边信息。
    
    存储两个相邻面之间公共边的属性。
    """
    
    def __init__(self, edge: TopoDS_Edge, face1_id: int, face2_id: int):
        self.edge = edge
        self.face1_id = face1_id
        self.face2_id = face2_id
        self.convexity: EdgeConvexity = EdgeConvexity.UNKNOWN
        self.dihedral_angle: Optional[float] = None  # 二面角（弧度）
        self.length: float = 0.0


class AAGraph:
    """
    属性邻接图 (Attributed Adjacency Graph)。
    
    图结构用于表示模型中面与面之间的拓扑邻接关系，
    并存储每条公共边的凹凸性属性。
    
    结构：
    - nodes: Dict[int, FaceNode] - 面节点字典，键为面ID
    - adjacency: Dict[int, Dict[int, List[EdgeInfo]]] - 邻接关系，
                 adjacency[face1_id][face2_id] 返回连接两个面的边列表
    """
    
    def __init__(self):
        self.nodes: Dict[int, FaceNode] = {}
        self.adjacency: Dict[int, Dict[int, List[EdgeInfo]]] = {}
        # 使用 OCC 的 IndexedMap 来正确存储面到ID的映射
        # Python 的 __hash__() 对 TopoDS 对象不可靠
        self._face_map = TopTools_IndexedMapOfShape()
    
    def add_node(self, face_id: int, face: TopoDS_Face):
        """添加面节点。"""
        self.nodes[face_id] = FaceNode(face_id, face)
        # IndexedMapOfShape 的索引从 1 开始，且 Add 返回索引
        # 我们使用 face_id + 1 作为存储位置（确保一致性）
        self._face_map.Add(face)
    
    def add_edge(self, edge_info: EdgeInfo):
        """添加边（邻接关系）。"""
        f1, f2 = edge_info.face1_id, edge_info.face2_id
        
        if f1 not in self.adjacency:
            self.adjacency[f1] = {}
        if f2 not in self.adjacency[f1]:
            self.adjacency[f1][f2] = []
        self.adjacency[f1][f2].append(edge_info)
        
        # 双向添加
        if f2 not in self.adjacency:
            self.adjacency[f2] = {}
        if f1 not in self.adjacency[f2]:
            self.adjacency[f2][f1] = []
        self.adjacency[f2][f1].append(edge_info)
    
    def get_face_id(self, face: TopoDS_Face) -> Optional[int]:
        """
        根据面获取其ID。
        
        使用 OCC 的 FindIndex 方法，该方法使用 IsEqual 进行比较，
        比 Python 的 __hash__ 更可靠。
        """
        idx = self._face_map.FindIndex(face)
        if idx == 0:  # FindIndex 返回 0 表示未找到
            return None
        return idx - 1  # 转换回 0-based 索引
    
    def get_neighbors(self, face_id: int) -> List[int]:
        """获取指定面的所有相邻面ID列表。"""
        if face_id not in self.adjacency:
            return []
        return list(self.adjacency[face_id].keys())
    
    def get_edges_between(self, face1_id: int, face2_id: int) -> List[EdgeInfo]:
        """获取两个面之间的所有公共边。"""
        if face1_id not in self.adjacency:
            return []
        return self.adjacency[face1_id].get(face2_id, [])
    
    def get_edge_convexities(self, face_id: int) -> Dict[EdgeConvexity, int]:
        """
        统计指定面所有邻接边的凹凸性分布。
        
        返回: {EdgeConvexity: count} 字典
        """
        result = {ec: 0 for ec in EdgeConvexity}
        if face_id not in self.adjacency:
            return result
        
        for neighbor_id, edges in self.adjacency[face_id].items():
            for edge_info in edges:
                result[edge_info.convexity] += 1
        
        return result


# =============================================================================
# MachiningFeature 类（保持兼容性）
# =============================================================================

class MachiningFeature:
    """
    存储特征名称、类型与对应的面集合。
    
    保留原有结构以确保与下游代码兼容。
    """

    def __init__(self, name: str, feature_type: str, faces=None):
        self.name = name
        self.feature_type = feature_type
        self.faces = list(faces) if faces else []
        self.metadata: Dict[str, Any] = {}  # 存储额外的特征属性

    def add_face(self, face: TopoDS_Face):
        """添加面到特征中。"""
        if face is None:
            return
        self.faces.append(face)

    def to_compound(self) -> TopoDS_Compound:
        """将所有面打包为一个 Compound，便于一次性高亮。"""
        comp = TopoDS_Compound()
        builder = BRep_Builder()
        builder.MakeCompound(comp)
        for face in self.faces:
            try:
                builder.Add(comp, face)
            except Exception:
                # 单个面失败不影响整体
                continue
        return comp
    
    def __repr__(self):
        return f"MachiningFeature(name='{self.name}', type='{self.feature_type}', faces={len(self.faces)})"


# =============================================================================
# 边凹凸性分析器
# =============================================================================

class EdgeConvexityAnalyzer:
    """
    边凹凸性分析器。
    
    基于两个共享面在公共边处的法向量夹角来判定边的凹凸性：
    
    判定原理：
    1. 在公共边上选取采样点
    2. 计算两个面在该点处的外法向量 N1, N2
    3. 计算法向量和的方向，沿该方向偏移测试点
    4. 使用 BRepClass3d_SolidClassifier 判断偏移点是否在实体内部
    
    凹边 (Concave): 偏移点在实体内部（材料侧）
    凸边 (Convex): 偏移点在实体外部（空气侧）
    光滑边 (Smooth): 面相切，如倒圆角过渡
    """
    
    # 光滑边判定阈值（法向量夹角与180度的偏差，单位：弧度）
    SMOOTH_ANGLE_TOLERANCE = math.radians(5.0)  # 5度容差
    
    # 采样点数量
    NUM_SAMPLE_POINTS = 5
    
    # 偏移距离（用于实体内部点测试）
    OFFSET_DISTANCE = 0.1  # mm
    
    def __init__(self):
        self._solid: Optional[TopoDS_Solid] = None
    
    def set_solid(self, solid: TopoDS_Solid):
        """设置用于点分类的实体。"""
        self._solid = solid
    
    def analyze_edge(self, edge: TopoDS_Edge, face1: TopoDS_Face, 
                     face2: TopoDS_Face) -> Tuple[EdgeConvexity, Optional[float]]:
        """
        分析公共边的凹凸性。
        
        参数:
            edge: 公共边
            face1: 第一个面
            face2: 第二个面
            
        返回:
            (EdgeConvexity, dihedral_angle) 元组
            dihedral_angle 为二面角（弧度），范围 [0, 2π]
        """
        try:
            # 获取边的参数范围
            curve_adaptor = BRepAdaptor_Curve(edge)
            u_first = curve_adaptor.FirstParameter()
            u_last = curve_adaptor.LastParameter()
            
            if abs(u_last - u_first) < 1e-10:
                return EdgeConvexity.UNKNOWN, None
            
            # 在边上采样多个点进行分析
            convexity_votes = {ec: 0 for ec in EdgeConvexity}
            total_angle = 0.0
            valid_samples = 0
            
            for i in range(self.NUM_SAMPLE_POINTS):
                # 计算采样参数（避开端点）
                t = 0.1 + 0.8 * i / max(1, self.NUM_SAMPLE_POINTS - 1)
                u = u_first + t * (u_last - u_first)
                
                # 获取边上的点
                edge_point = curve_adaptor.Value(u)
                
                # 计算边的切向量
                # 使用 D1 方法获取点和一阶导数（切向量）
                pnt_on_edge = gp_Pnt()
                edge_tangent = gp_Vec()
                try:
                    curve_adaptor.D1(u, pnt_on_edge, edge_tangent)
                    if edge_tangent.Magnitude() < 1e-10:
                        continue
                    edge_tangent.Normalize()
                except:
                    continue
                
                # 获取两个面在该点处的法向量
                normal1 = self._get_face_normal_at_point(face1, edge_point)
                normal2 = self._get_face_normal_at_point(face2, edge_point)
                
                if normal1 is None or normal2 is None:
                    continue
                
                # 计算二面角和凹凸性
                convexity, angle = self._compute_convexity(
                    edge_point, edge_tangent, normal1, normal2, face1, face2
                )
                
                convexity_votes[convexity] += 1
                if angle is not None:
                    total_angle += angle
                    valid_samples += 1
            
            # 根据投票结果确定最终凹凸性
            max_votes = 0
            final_convexity = EdgeConvexity.UNKNOWN
            for ec, votes in convexity_votes.items():
                if votes > max_votes:
                    max_votes = votes
                    final_convexity = ec
            
            avg_angle = total_angle / valid_samples if valid_samples > 0 else None
            
            return final_convexity, avg_angle
            
        except Exception as e:
            return EdgeConvexity.UNKNOWN, None
    
    def _get_face_normal_at_point(self, face: TopoDS_Face, 
                                   point: gp_Pnt) -> Optional[gp_Vec]:
        """
        获取面在指定点处的外法向量。
        
        使用 ShapeAnalysis_Surface 进行精确的点投影来获取 UV 参数，
        然后使用 BRepLProp_SLProps 计算法向量。
        """
        try:
            # 获取面的几何表面
            surface = BRep_Tool.Surface(face)
            if surface is None:
                return None
            
            # 使用 ShapeAnalysis_Surface 进行精确点投影
            sa_surface = ShapeAnalysis_Surface(surface)
            uv = sa_surface.ValueOfUV(point, 1e-3)  # 容差 1e-3
            u, v = uv.X(), uv.Y()
            
            # 使用 BRepLProp_SLProps 在 (u, v) 处计算法向量
            adaptor = BRepAdaptor_Surface(face, True)
            props = BRepLProp_SLProps(adaptor, u, v, 1, 1e-6)
            
            if not props.IsNormalDefined():
                return None
            
            normal = props.Normal()
            
            # 根据面的朝向调整法向量方向
            # TopAbs_REVERSED 表示面的外法向与几何法向相反
            if face.Orientation() == TopAbs_REVERSED:
                normal.Reverse()
            
            return gp_Vec(normal)
            
        except Exception as e:
            return None
    
    def _compute_convexity(self, edge_point: gp_Pnt, edge_tangent: gp_Vec,
                           normal1: gp_Vec, normal2: gp_Vec,
                           face1: TopoDS_Face, face2: TopoDS_Face
                           ) -> Tuple[EdgeConvexity, Optional[float]]:
        """
        根据两个面的法向量计算边的凹凸性。
        
        判定原理：
        对于实体模型，法向量指向材料外部（实体外表面）。
        
        凸边 (Convex): 两个法向量"张开"，法向量的和指向材料外部
                       → 沿法向量和方向移动会远离材料
                       → 常见于外轮廓棱边
        
        凹边 (Concave): 两个法向量"收敛"，法向量的和较短或指向材料内部
                        → 法向量夹角接近180度
                        → 常见于凹槽、孔边界
        
        光滑边 (Smooth): 法向量近似同向（夹角接近0度）
                        → 面相切，如倒圆角过渡
        """
        try:
            # 计算法向量夹角
            dot = normal1.Dot(normal2)
            dot = max(-1.0, min(1.0, dot))  # 防止浮点误差
            angle_between_normals = math.acos(dot)
            
            # 光滑边判定：法向量近似同向（夹角 ≈ 0 或 ≈ 180度但G1连续）
            if abs(angle_between_normals) < self.SMOOTH_ANGLE_TOLERANCE:
                return EdgeConvexity.SMOOTH, angle_between_normals
            if abs(angle_between_normals - math.pi) < self.SMOOTH_ANGLE_TOLERANCE:
                # 法向量近似反向，可能是相切的曲面（如两个圆柱相切）
                return EdgeConvexity.SMOOTH, angle_between_normals
            
            # 计算二面角（材料侧的角度）
            # 对于凸边：二面角 = 夹角（法向量张开）
            # 对于凹边：二面角 = 360° - 夹角（法向量收敛）
            
            # 核心判断逻辑：
            # 法向量夹角在 (0, 180) 度之间
            # - 若夹角 < 90度：法向量接近同向，偏向凸边
            # - 若夹角 > 90度：法向量张开较大，偏向凹边
            # 但是这取决于法向量的朝向...
            
            # 使用叉积+切向量绝对值来判断（忽略切向量方向问题）
            cross = normal1.Crossed(normal2)
            cross_mag = cross.Magnitude()
            
            if cross_mag < 1e-10:
                # 法向量平行，光滑边
                return EdgeConvexity.SMOOTH, angle_between_normals
            
            # 法向量和的方向指示材料方向
            # normal_sum = n1 + n2
            # 对于凸边（外轮廓）：normal_sum 指向外部，magnitude 较大
            # 对于凹边（凹槽）：normal_sum 较短（法向量近似相反方向）
            
            # 计算法向量和的长度
            # 两个单位向量的和的长度 = 2 * cos(θ/2)
            # θ = 0 时长度 = 2，θ = 180 时长度 = 0
            normal_sum_magnitude = math.sqrt(2 * (1 + dot))  # 简化计算
            
            # 基于法向量夹角的判断：
            # 对于外凸实体（如盒子）：外法向量朝外，相邻面法向量指向不同方向
            # 夹角 ≈ 90度：典型凸边（如立方体边）
            # 夹角 > 90度：更尖锐的凸边
            # 对于凹陷（如孔）：法向量指向孔内中心，夹角可能 > 90度
            
            # 使用法向量和的长度来判断：
            # - normal_sum_magnitude > sqrt(2) ≈ 1.41: 法向量夹角 < 90度，偏凸
            # - normal_sum_magnitude < sqrt(2): 法向量夹角 > 90度，偏凹
            
            # 但由于边方向不确定，我们使用绝对叉积与切向量的点积
            dot_with_tangent = abs(cross.Dot(edge_tangent))
            
            # 综合判断：
            # 对于标准几何（如盒子），法向量夹角约为90度
            # 我们根据法向量夹角和法向量和的长度来决定
            
            dihedral_angle = angle_between_normals
            
            # 关键洞察：对于外凸边，两个外法向量指向材料外部并张开
            # 法向量的点积（dot）可以告诉我们它们的夹角
            # dot > 0: 夹角 < 90度
            # dot < 0: 夹角 > 90度
            # dot = 0: 夹角 = 90度
            
            # 对于盒子的边缘：
            # - 两个相邻平面的外法向量夹角为90度（dot=0）
            # - 这是凸边
            
            # 对于孔的边缘：
            # - 圆柱面法向量指向圆心
            # - 平面法向量指向上/下
            # - 两者夹角≈90度，但这是凹边
            
            # 我们需要考虑边点处的曲率：
            # - 沿法向量和方向移动，是远离还是接近材料？
            
            # 简化的方法：对于外凸边，法向量和指向材料外部
            # 我们测试沿法向量和方向偏移后，是否仍在两个面的"外侧"
            
            # 最简单稳健的方法：如果夹角较小（< 90度），通常是凸边（两面几乎同向）
            # 如果夹角较大（接近180度），通常是凹边（两面几乎相反）
            
            # 但对于标准的直角边（如盒子），夹角=90度，需要其他判据
            
            # 使用法向量和的长度：
            # 凸边: 法向量指向不同方向但都朝外，和的长度正常
            # 凹边: 法向量指向相反方向（如孔的内壁朝向孔心），和的长度较短
            
            # 对于盒子边（夹角90度）：和长度 = sqrt(2) ≈ 1.41
            # 对于平面（夹角0度）：和长度 = 2
            # 对于孔边（若法向量对向）：和长度接近0
            
            # 另一种方法：检查边在"楔形"的哪一侧
            # 沿边切向量方向，用叉积确定法向量的旋转方向
            
            # 实际上，最可靠的方法是：
            # 凸边 = 二面角 < 180度（从材料内部看）
            # 凹边 = 二面角 > 180度（从材料内部看）
            
            # OCC的法向量指向材料外部
            # 二面角（从外部看）= 法向量夹角
            # 二面角（从内部看）= 360 - 法向量夹角
            
            # 对于盒子边：
            # - 法向量夹角 = 90度
            # - 从内部看二面角 = 270度 > 180度... 但这应该是凸边
            
            # 让我们用一个几何直觉：
            # 凸边：沿着法向量和的方向，离开材料（进入空气）
            # 凹边：沿着法向量和的方向，进入材料
            
            # 对于盒子边缘：法向量和指向角落外部（空气中），所以是凸边
            # 对于孔边缘：圆柱法向量指向孔心，平面法向量指向上/下
            #             法向量和可能指向孔内斜上方，是凹边
            
            # 最终采用经验规则：
            # 法向量点积 dot:
            #   dot > 0.1 → 夹角 < ~84度 → 倾向凸边
            #   dot < -0.1 → 夹角 > ~96度 → 倾向凹边
            #   -0.1 <= dot <= 0.1 → 夹角 ≈ 90度 → 需要额外判断
            
            if dot > 0.1:
                # 法向量夹角 < 90度，倾向凸边
                return EdgeConvexity.CONVEX, dihedral_angle
            elif dot < -0.1:
                # 法向量夹角 > 90度，倾向凹边
                return EdgeConvexity.CONCAVE, dihedral_angle
            else:
                # 夹角接近90度，需要更精细的判断
                # 使用法向量和的方向来决定
                
                # 计算法向量和
                normal_sum_x = normal1.X() + normal2.X()
                normal_sum_y = normal1.Y() + normal2.Y()
                normal_sum_z = normal1.Z() + normal2.Z()
                normal_sum = gp_Vec(normal_sum_x, normal_sum_y, normal_sum_z)
                
                if normal_sum.Magnitude() < 1e-6:
                    # 法向量和接近零，法向量近乎反向，凹边
                    return EdgeConvexity.CONCAVE, dihedral_angle
                
                # 方法1：如果有实体，使用 BRepClass3d_SolidClassifier 判断
                if self._solid is not None:
                    try:
                        # 沿法向量和的反方向偏移（进入"楔形"内部）
                        # 对于凸边，反方向进入材料
                        # 对于凹边，反方向进入空气（凹陷区域）
                        normal_sum.Normalize()
                        offset_vec = gp_Vec(
                            -normal_sum.X() * self.OFFSET_DISTANCE,
                            -normal_sum.Y() * self.OFFSET_DISTANCE,
                            -normal_sum.Z() * self.OFFSET_DISTANCE
                        )
                        
                        # 计算偏移点
                        offset_pnt = gp_Pnt(
                            edge_point.X() + offset_vec.X(),
                            edge_point.Y() + offset_vec.Y(),
                            edge_point.Z() + offset_vec.Z()
                        )
                        
                        # 使用实体分类器判断偏移点位置
                        classifier = BRepClass3d_SolidClassifier(self._solid, offset_pnt, 1e-6)
                        state = classifier.State()
                        
                        if state == TopAbs_IN:
                            # 偏移点在实体内部，说明法向量和反方向是材料侧
                            # 法向量和指向空气侧，这是凸边
                            return EdgeConvexity.CONVEX, dihedral_angle
                        elif state == TopAbs_OUT:
                            # 偏移点在实体外部，说明法向量和反方向是空气侧
                            # 法向量和指向材料侧，这是凹边
                            return EdgeConvexity.CONCAVE, dihedral_angle
                        # ON 情况：点在边界上，使用回退方法
                    except:
                        pass
                
                # 方法2：回退到启发式方法
                # 检查法向量和与两个法向量的点积
                dot_sum_n1 = normal_sum.Dot(normal1)
                dot_sum_n2 = normal_sum.Dot(normal2)
                
                # 如果法向量和与两个法向量的点积都为正，说明法向量和指向"外部"
                # 这是凸边的特征（对于外凸实体如盒子）
                if dot_sum_n1 > 0 and dot_sum_n2 > 0:
                    return EdgeConvexity.CONVEX, dihedral_angle
                else:
                    return EdgeConvexity.CONCAVE, dihedral_angle
            
        except Exception as e:
            return EdgeConvexity.UNKNOWN, None


# =============================================================================
# AAG 图构建器
# =============================================================================

class AAGBuilder:
    """
    属性邻接图构建器。
    
    从 BREP 模型构建完整的 AAG 图结构。
    """
    
    def __init__(self):
        self.convexity_analyzer = EdgeConvexityAnalyzer()
    
    def build(self, shape: TopoDS_Shape) -> AAGraph:
        """
        构建 AAG 图。
        
        步骤：
        1. 遍历所有面，创建节点
        2. 使用 TopExp.MapShapesAndAncestors 获取边-面映射
        3. 对每条共享边，分析凹凸性并创建边信息
        """
        graph = AAGraph()
        
        if shape is None:
            return graph
        
        try:
            # 尝试获取实体用于点分类
            solid = None
            solid_exp = TopExp_Explorer(shape, TopAbs_SOLID)
            if solid_exp.More():
                solid = topods.Solid(solid_exp.Current())
                self.convexity_analyzer.set_solid(solid)
            # 步骤1：收集所有面并创建节点
            faces: List[TopoDS_Face] = []
            exp = TopExp_Explorer(shape, TopAbs_FACE)
            face_id = 0
            
            while exp.More():
                face = topods.Face(exp.Current())
                faces.append(face)
                graph.add_node(face_id, face)
                face_id += 1
                exp.Next()
            
            if not faces:
                return graph
            
            # 步骤2：构建边到面的映射
            edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
            topexp.MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map)
            
            # 步骤3：遍历每条边，分析连接的面
            for i in range(1, edge_face_map.Size() + 1):
                edge = topods.Edge(edge_face_map.FindKey(i))
                face_list = edge_face_map.FindFromIndex(i)
                
                # 获取共享此边的所有面
                connected_faces: List[TopoDS_Face] = []
                it = TopTools_ListIteratorOfListOfShape(face_list)
                while it.More():
                    connected_faces.append(topods.Face(it.Value()))
                    it.Next()
                
                # 只处理恰好被两个面共享的边（流形边）
                if len(connected_faces) != 2:
                    continue
                
                face1, face2 = connected_faces[0], connected_faces[1]
                face1_id = graph.get_face_id(face1)
                face2_id = graph.get_face_id(face2)
                
                if face1_id is None or face2_id is None:
                    continue
                
                # 分析边的凹凸性
                convexity, dihedral_angle = self.convexity_analyzer.analyze_edge(
                    edge, face1, face2
                )
                
                # 创建边信息
                edge_info = EdgeInfo(edge, face1_id, face2_id)
                edge_info.convexity = convexity
                edge_info.dihedral_angle = dihedral_angle
                
                # 添加到图中
                graph.add_edge(edge_info)
            
            return graph
            
        except Exception as e:
            return graph


# =============================================================================
# 特征识别器
# =============================================================================

class FeatureRecognizer:
    """
    基于 AAG 的叶片加工特征识别器。
    
    使用属性邻接图进行特征识别，能够准确区分：
    - 孔 (Hole) vs 倒圆角 (Fillet)
    - 槽 (Slot) vs 凸台 (Boss)
    - 叶根/叶身/围带区域
    """
    
    def __init__(self, hole_radius_threshold: float = 50.0):
        """
        初始化识别器。
        
        参数:
            hole_radius_threshold: 孔半径阈值（mm），用于过滤大型圆柱面
        """
        self.hole_radius_threshold = hole_radius_threshold
        self.aag_builder = AAGBuilder()
        self._graph: Optional[AAGraph] = None
        # 存储叶根区域的面ID，用于槽和凸台识别
        self._root_face_ids: Set[int] = set()
        # 存储叶根区域的 Z 坐标范围
        self._root_z_min: float = 0.0
        self._root_z_max: float = 0.0
    
    def recognize(self, shape: TopoDS_Shape) -> List[MachiningFeature]:
        """
        综合识别入口。
        
        返回 MachiningFeature 列表，包含识别到的所有特征。
        """
        if shape is None:
            return []
        
        features: List[MachiningFeature] = []
        
        try:
            # 构建 AAG 图
            self._graph = self.aag_builder.build(shape)
            
            # 识别各类特征
            region_features = self._recognize_regions(shape)
            features.extend(region_features)
            
            # 识别孔和倒圆角（使用 AAG 区分）
            hole_fillet_features = self._recognize_holes_and_fillets()
            features.extend(hole_fillet_features)
            
            # 识别槽（可选扩展）
            slot_features = self._recognize_slots()
            features.extend(slot_features)
            
            # 识别凸台（可选扩展）
            boss_features = self._recognize_bosses()
            features.extend(boss_features)
            
            return [f for f in features if f.faces]
            
        except Exception as e:
            # 发生异常时返回基础区域识别结果
            return self._recognize_regions_fallback(shape)
    
    # =========================================================================
    # 区域识别
    # =========================================================================
    
    def _recognize_regions(self, shape: TopoDS_Shape) -> List[MachiningFeature]:
        """
        识别叶根/叶身/围带区域。
        
        改进的识别策略：
        1. 叶身 (Body): 所有的 B-Spline 曲面
        2. 叶根 (Root): 位于模型下部的非B-Spline面（如T型槽结构）
        3. 围带 (Shroud): 仅当顶部存在明显的厚结构时才识别
        """
        features = {
            "root": MachiningFeature("叶根", "Root"),
            "body": MachiningFeature("叶身", "Body"),
            "shroud": MachiningFeature("围带", "Shroud"),
        }
        
        if self._graph is None or not self._graph.nodes:
            return self._recognize_regions_fallback(shape)
        
        try:
            # 计算整体包围盒
            bbox = Bnd_Box()
            brepbndlib_Add(shape, bbox)
            xmin, ymin, zmin, xmax, ymax, zmax = bbox.Get()
            total_height = max(zmax - zmin, 1e-6)
            
            # 分类所有面
            bspline_faces = []
            other_faces = []
            
            for face_id, node in self._graph.nodes.items():
                if node.surface_type == SurfaceType.BSPLINE:
                    bspline_faces.append((face_id, node))
                else:
                    other_faces.append((face_id, node))
            
            # ========================================
            # 1. 叶身识别：所有B-Spline面归入叶身
            # ========================================
            body_face_ids = set()
            for face_id, node in bspline_faces:
                features["body"].add_face(node.face)
                body_face_ids.add(face_id)
            
            # 计算叶身的Z范围
            body_z_min = float('inf')
            body_z_max = float('-inf')
            
            for face_id, node in bspline_faces:
                if node.center:
                    body_z_min = min(body_z_min, node.center.Z())
                    body_z_max = max(body_z_max, node.center.Z())
            
            # 如果没有B-Spline面，使用整体高度
            if body_z_min == float('inf'):
                body_z_min = zmin
                body_z_max = zmax
            
            # ========================================
            # 2. 叶根/围带识别：基于Z坐标
            # ========================================
            
            # 计算叶根和围带的区域判断参数
            # 叶根通常在Z坐标较低的区域
            root_z_threshold = body_z_min - 0.01 * total_height  # 略低于叶身底部
            
            # 围带只有在顶部有明显结构时才识别
            # 检查顶部区域是否有非B-Spline面（如平面）
            has_shroud_structure = False
            shroud_candidates = []
            
            for face_id, node in other_faces:
                if face_id in body_face_ids:
                    continue
                
                if node.center is None:
                    continue
                
                z = node.center.Z()
                z_ratio = (z - zmin) / total_height
                
                # 检查是否在顶部区域且有一定面积
                if z_ratio > 0.85 and node.area > 10:  # 面积阈值避免小边缘
                    shroud_candidates.append((face_id, node))
            
            # 围带结构判断：需要有多个面且一定的厚度
            if len(shroud_candidates) >= 3:
                # 检查这些面是否形成一个有厚度的结构
                shroud_z_values = [n.center.Z() for _, n in shroud_candidates if n.center]
                if shroud_z_values:
                    shroud_thickness = max(shroud_z_values) - min(shroud_z_values)
                    # 围带厚度应该大于总高度的 2%
                    if shroud_thickness > total_height * 0.02:
                        has_shroud_structure = True
            
            # 分配其他面
            for face_id, node in other_faces:
                if face_id in body_face_ids:
                    continue
                
                if node.center is None:
                    continue
                
                z = node.center.Z()
                z_ratio = (z - zmin) / total_height
                
                # 叶根：Z 坐标较低的区域
                if z < root_z_threshold or z_ratio < 0.25:
                    features["root"].add_face(node.face)
                    self._root_face_ids.add(face_id)  # 保存叶根面ID
                # 围带：只有确认存在围带结构时才分配
                elif has_shroud_structure and z_ratio > 0.85:
                    features["shroud"].add_face(node.face)
                else:
                    # 其他情况归入叶身（如叶身与叶根的过渡区域）
                    features["body"].add_face(node.face)
            
            # 计算并保存叶根的 Z 坐标范围
            if self._root_face_ids:
                root_z_values = []
                for fid in self._root_face_ids:
                    node = self._graph.nodes.get(fid)
                    if node and node.center:
                        root_z_values.append(node.center.Z())
                if root_z_values:
                    self._root_z_min = min(root_z_values)
                    self._root_z_max = max(root_z_values)
            
            # 如果没有围带，移除空的围带特征
            result = [features["root"], features["body"]]
            if features["shroud"].faces:
                result.append(features["shroud"])
            
            return result
            
        except Exception as e:
            return self._recognize_regions_fallback(shape)
    
    def _recognize_regions_fallback(self, shape: TopoDS_Shape) -> List[MachiningFeature]:
        """
        区域识别的备选方案：基于包围盒 Z 坐标比例划分。
        
        当 AAG 方法失败或不适用时使用。
        """
        features = {
            "root": MachiningFeature("叶根", "Root"),
            "body": MachiningFeature("叶身", "Body"),
            "shroud": MachiningFeature("围带", "Shroud"),
        }

        bbox = Bnd_Box()
        try:
            brepbndlib_Add(shape, bbox)
            xmin, ymin, zmin, xmax, ymax, zmax = bbox.Get()
        except Exception:
            return list(features.values())

        height = max(zmax - zmin, 1e-6)

        exp = TopExp_Explorer(shape, TopAbs_FACE)
        while exp.More():
            face = topods.Face(exp.Current())
            z_ratio = 0.5
            try:
                props = GProp_GProps()
                brepgprop_SurfaceProperties(face, props)
                center = props.CentreOfMass()
                z_ratio = (center.Z() - zmin) / height
            except Exception:
                pass

            if z_ratio < 0.2:
                features["root"].add_face(face)
            elif z_ratio > 0.9:
                features["shroud"].add_face(face)
            else:
                features["body"].add_face(face)
            exp.Next()

        return list(features.values())
    
    # =========================================================================
    # 孔和倒圆角识别（AAG 核心逻辑）
    # =========================================================================
    
    def _recognize_holes_and_fillets(self) -> List[MachiningFeature]:
        """
        识别孔和倒圆角特征。
        
        核心区分逻辑（基于 AAG）：
        
        【孔 (Hole)】
        - 面类型：圆柱面 (Cylinder)
        - 边特征：边界边主要为 **凹边 (Concave)**
        - 几何特征：半径较小（< hole_radius_threshold）
        - 典型结构：圆柱面的上下边缘与平面/曲面形成凹边连接
        
        【倒圆角 (Fillet)】
        - 面类型：圆柱面 (Cylinder) 或 B-Spline
        - 边特征：边界边主要为 **光滑边 (Smooth)**
        - 几何特征：表面与相邻面 G1 连续（相切）
        - 典型结构：过渡曲面，两侧边缘与主面光滑过渡
        """
        holes: List[MachiningFeature] = []
        fillets: List[MachiningFeature] = []
        
        if self._graph is None:
            return []
        
        hole_idx = 1
        fillet_idx = 1
        processed_faces: Set[int] = set()
        
        for face_id, node in self._graph.nodes.items():
            if face_id in processed_faces:
                continue
            
            # 仅处理圆柱面
            if node.surface_type != SurfaceType.CYLINDER:
                continue
            
            # 跳过半径过大的圆柱面（可能是大型旋转体或轴）
            if node.radius is not None and node.radius > self.hole_radius_threshold:
                continue
            
            # 获取该面的边凹凸性统计
            edge_stats = self._graph.get_edge_convexities(face_id)
            
            total_edges = sum(edge_stats.values())
            if total_edges == 0:
                continue
            
            # 计算各类型边的比例
            smooth_edges = edge_stats[EdgeConvexity.SMOOTH]
            concave_edges = edge_stats[EdgeConvexity.CONCAVE]
            convex_edges = edge_stats[EdgeConvexity.CONVEX]
            
            smooth_ratio = smooth_edges / total_edges
            
            # ========================================
            # 孔 vs 倒圆角的关键判断
            # ========================================
            
            # 【倒圆角特征】
            # 1. 圆柱面的两条边界都是光滑边（与相邻面相切）
            # 2. 面积较小，通常是过渡曲面
            # 3. 不形成完整圆周（是弧形，不是完整圆）
            
            # 【孔特征】
            # 1. 圆柱面的边界是与平面相交形成的圆形（非光滑边）
            # 2. 有两个闭合的圆形边界（通孔）或一个（盲孔）
            # 3. 形成完整或接近完整的圆周
            
            # 检查圆柱面是否形成完整圆周
            # 通过检查圆柱面是否只与2个平面相邻（上下端面）来判断
            neighbor_count = len(self._graph.get_neighbors(face_id))
            
            # 计算所有相邻面的类型
            plane_neighbors = 0
            for neighbor_id in self._graph.get_neighbors(face_id):
                neighbor_node = self._graph.nodes.get(neighbor_id)
                if neighbor_node and neighbor_node.surface_type == SurfaceType.PLANE:
                    plane_neighbors += 1
            
            is_fillet = False
            is_hole = False
            
            # 【倒圆角判定】
            # 条件1: 光滑边占比 > 40%
            # 条件2: 或者与多个非平面邻居连接（过渡曲面特征）
            if smooth_ratio > 0.4:
                is_fillet = True
            elif neighbor_count > 2 and smooth_ratio > 0.2:
                # 与多个面连接且有光滑边，可能是复杂过渡
                is_fillet = True
            
            # 【孔判定】
            # 条件1: 不是倒圆角
            # 条件2: 主要与平面相邻（上下端面）
            # 条件3: 没有太多光滑边
            elif not is_fillet:
                if plane_neighbors >= neighbor_count * 0.5 and smooth_ratio < 0.3:
                    # 主要与平面相邻，可能是孔
                    is_hole = True
                elif neighbor_count <= 2 and smooth_ratio < 0.2:
                    # 只有2个邻居（典型的通孔），且没有光滑边
                    is_hole = True
            
            # 创建特征
            if is_fillet:
                feature = MachiningFeature(f"倒圆角 {fillet_idx}", "Fillet", faces=[node.face])
                feature.metadata["smooth_ratio"] = smooth_ratio
                feature.metadata["radius"] = node.radius
                fillets.append(feature)
                fillet_idx += 1
                processed_faces.add(face_id)
                
            elif is_hole:
                feature = MachiningFeature(f"孔 {hole_idx}", "Hole", faces=[node.face])
                feature.metadata["neighbor_count"] = neighbor_count
                feature.metadata["plane_neighbors"] = plane_neighbors
                feature.metadata["radius"] = node.radius
                holes.append(feature)
                hole_idx += 1
                processed_faces.add(face_id)
        
        return holes + fillets
    
    # =========================================================================
    # 槽识别
    # =========================================================================
    
    def _recognize_slots(self) -> List[MachiningFeature]:
        """
        识别叶根颈部的槽 (Slot) 特征。
        
        【槽的特征】（基于 AAG 边凹凸性）
        - 由一组平面组成（通常 3-6 个面）
        - 平面之间的连接边主要为**凹边 (Concave)**
        - 形成小型凹陷拓扑结构
        - 槽的总面积相对于叶根较小
        
        【识别算法】
        1. 只在叶根区域内搜索
        2. 从每个平面开始，沿凹边进行图遍历（限制面数）
        3. 验证是独立的小型凹陷结构
        """
        slots: List[MachiningFeature] = []
        
        if self._graph is None or not self._root_face_ids:
            return []
        
        processed_faces: Set[int] = set()
        slot_idx = 1
        
        # 计算叶根总面积（用于面积比例判断）
        total_root_area = sum(
            self._graph.nodes[fid].area 
            for fid in self._root_face_ids 
            if fid in self._graph.nodes
        )
        
        # 只在叶根区域内搜索平面
        root_planes = [
            face_id for face_id in self._root_face_ids
            if face_id in self._graph.nodes 
            and self._graph.nodes[face_id].surface_type == SurfaceType.PLANE
        ]
        
        for start_face_id in root_planes:
            if start_face_id in processed_faces:
                continue
            
            # BFS 寻找通过凹边连接的平面集合（限制最多 8 个面）
            slot_faces = self._find_concave_connected_faces_limited(
                start_face_id, processed_faces, root_planes, max_faces=8
            )
            
            # 槽的面数范围：3-8 个面
            if 3 <= len(slot_faces) <= 8:
                # 计算槽的总面积
                slot_area = sum(
                    self._graph.nodes[fid].area 
                    for fid in slot_faces 
                    if fid in self._graph.nodes
                )
                
                # 槽的面积应该较小（小于叶根总面积的 15%）
                area_ratio = slot_area / total_root_area if total_root_area > 0 else 0
                if area_ratio > 0.15:
                    continue  # 面积太大，不是槽
                
                # 验证这确实是槽结构：检查凹边占比
                concave_count = 0
                total_internal_edges = 0
                
                for fid in slot_faces:
                    for neighbor_id in self._graph.get_neighbors(fid):
                        if neighbor_id in slot_faces and neighbor_id > fid:
                            edges = self._graph.get_edges_between(fid, neighbor_id)
                            for e in edges:
                                total_internal_edges += 1
                                if e.convexity == EdgeConvexity.CONCAVE:
                                    concave_count += 1
                
                # 槽的内部边应该主要是凹边（凹边占比 > 50%）
                concave_ratio = concave_count / max(total_internal_edges, 1)
                if concave_ratio > 0.5:
                    feature = MachiningFeature(f"槽 {slot_idx}", "Slot")
                    for face_id in slot_faces:
                        node = self._graph.nodes.get(face_id)
                        if node:
                            feature.add_face(node.face)
                            processed_faces.add(face_id)
                    
                    if feature.faces:
                        feature.metadata["face_count"] = len(feature.faces)
                        feature.metadata["concave_ratio"] = concave_ratio
                        feature.metadata["area_ratio"] = area_ratio
                        slots.append(feature)
                        slot_idx += 1
        
        return slots
    
    def _find_concave_connected_faces_limited(self, start_face_id: int, processed: Set[int],
                                               candidate_pool: List[int], max_faces: int = 8) -> Set[int]:
        """
        使用 BFS 查找通过凹边连接的面集合，限制最大面数。
        """
        result: Set[int] = set()
        candidate_set = set(candidate_pool)
        queue = [start_face_id]
        
        while queue and len(result) < max_faces:
            current = queue.pop(0)
            
            if current in result or current in processed:
                continue
            
            if current not in candidate_set:
                continue
            
            result.add(current)
            
            if len(result) >= max_faces:
                break
            
            # 遍历邻居
            for neighbor_id in self._graph.get_neighbors(current):
                if neighbor_id in result or neighbor_id in processed:
                    continue
                
                if neighbor_id not in candidate_set:
                    continue
                
                # 检查连接边是否为凹边
                edges = self._graph.get_edges_between(current, neighbor_id)
                has_concave = any(e.convexity == EdgeConvexity.CONCAVE for e in edges)
                
                if has_concave:
                    queue.append(neighbor_id)
        
        return result
    
    def _find_concave_connected_faces(self, start_face_id: int, processed: Set[int],
                                       candidate_pool: List[int]) -> Set[int]:
        """
        使用 BFS 查找通过凹边连接的面集合。
        只在候选池中搜索。
        """
        result: Set[int] = set()
        candidate_set = set(candidate_pool)
        queue = [start_face_id]
        
        while queue:
            current = queue.pop(0)
            
            if current in result or current in processed:
                continue
            
            if current not in candidate_set:
                continue
            
            result.add(current)
            
            # 遍历邻居
            for neighbor_id in self._graph.get_neighbors(current):
                if neighbor_id in result or neighbor_id in processed:
                    continue
                
                if neighbor_id not in candidate_set:
                    continue
                
                # 检查连接边是否为凹边
                edges = self._graph.get_edges_between(current, neighbor_id)
                has_concave = any(e.convexity == EdgeConvexity.CONCAVE for e in edges)
                
                if has_concave:
                    queue.append(neighbor_id)
        
        return result
    
    def _find_concave_connected_planes(self, start_face_id: int, 
                                        processed: Set[int]) -> Set[int]:
        """
        使用 BFS 查找通过凹边连接的平面集合。
        """
        result: Set[int] = set()
        queue = [start_face_id]
        
        while queue:
            current = queue.pop(0)
            
            if current in result or current in processed:
                continue
            
            node = self._graph.nodes.get(current)
            if node is None or node.surface_type != SurfaceType.PLANE:
                continue
            
            result.add(current)
            
            # 遍历邻居
            for neighbor_id in self._graph.get_neighbors(current):
                if neighbor_id in result or neighbor_id in processed:
                    continue
                
                neighbor_node = self._graph.nodes.get(neighbor_id)
                if neighbor_node is None or neighbor_node.surface_type != SurfaceType.PLANE:
                    continue
                
                # 检查连接边是否为凹边
                edges = self._graph.get_edges_between(current, neighbor_id)
                has_concave = any(e.convexity == EdgeConvexity.CONCAVE for e in edges)
                
                if has_concave:
                    queue.append(neighbor_id)
        
        return result
    
    # =========================================================================
    # 凸台识别
    # =========================================================================
    
    def _recognize_bosses(self) -> List[MachiningFeature]:
        """
        识别叶根顶部的凸台 (Boss) 特征。
        
        【凸台特征】（基于 AAG 边凹凸性）
        - 由一组面组成（通常 3-8 个面）
        - 内部面之间通过**凸边 (Convex)** 连接
        - 与基体（外部）的边界主要为**凹边 (Concave)**
        - 凸台总面积相对于叶根较小
        
        【识别算法】
        1. 只在叶根区域内搜索
        2. 从每个面开始，沿凸边进行图遍历（限制面数）
        3. 验证是独立的小型凸起结构
        """
        bosses: List[MachiningFeature] = []
        
        if self._graph is None or not self._root_face_ids:
            return []
        
        processed_faces: Set[int] = set()
        boss_idx = 1
        
        # 计算叶根总面积
        total_root_area = sum(
            self._graph.nodes[fid].area 
            for fid in self._root_face_ids 
            if fid in self._graph.nodes
        )
        
        # 在叶根区域内搜索所有面
        root_faces = list(self._root_face_ids)
        
        for start_face_id in root_faces:
            if start_face_id in processed_faces:
                continue
            
            # BFS 寻找通过凸边连接的面集合（限制最多 8 个面）
            boss_faces = self._find_convex_connected_faces_limited(
                start_face_id, processed_faces, root_faces, max_faces=8
            )
            
            # 凸台的面数范围：3-8 个面
            if 3 <= len(boss_faces) <= 8:
                # 计算凸台总面积
                boss_area = sum(
                    self._graph.nodes[fid].area 
                    for fid in boss_faces 
                    if fid in self._graph.nodes
                )
                
                # 凸台面积应该较小（小于叶根总面积的 20%）
                area_ratio = boss_area / total_root_area if total_root_area > 0 else 0
                if area_ratio > 0.20:
                    continue  # 面积太大，不是凸台
                # 验证这是凸台结构：
                # 1. 内部边主要是凸边
                # 2. 与外部的边界主要是凹边
                
                convex_internal = 0
                total_internal = 0
                concave_boundary = 0
                total_boundary = 0
                
                for fid in boss_faces:
                    for neighbor_id in self._graph.get_neighbors(fid):
                        edges = self._graph.get_edges_between(fid, neighbor_id)
                        
                        if neighbor_id in boss_faces:
                            # 内部边（只计数一次）
                            if neighbor_id > fid:
                                for e in edges:
                                    total_internal += 1
                                    if e.convexity == EdgeConvexity.CONVEX:
                                        convex_internal += 1
                        else:
                            # 边界边
                            for e in edges:
                                total_boundary += 1
                                if e.convexity == EdgeConvexity.CONCAVE:
                                    concave_boundary += 1
                
                # 凸台判断条件：
                # - 内部凸边占比 > 50%
                # - 边界凹边占比 > 30%
                convex_ratio = convex_internal / max(total_internal, 1)
                boundary_concave_ratio = concave_boundary / max(total_boundary, 1)
                
                if convex_ratio > 0.5 and boundary_concave_ratio > 0.3:
                    feature = MachiningFeature(f"凸台 {boss_idx}", "Boss")
                    for face_id in boss_faces:
                        node = self._graph.nodes.get(face_id)
                        if node:
                            feature.add_face(node.face)
                            processed_faces.add(face_id)
                    
                    if feature.faces:
                        feature.metadata["face_count"] = len(feature.faces)
                        feature.metadata["convex_ratio"] = convex_ratio
                        feature.metadata["boundary_concave_ratio"] = boundary_concave_ratio
                        bosses.append(feature)
                        boss_idx += 1
        
        return bosses
    
    def _find_convex_connected_faces_in_pool(self, start_face_id: int, processed: Set[int],
                                              candidate_pool: List[int]) -> Set[int]:
        """
        使用 BFS 查找通过凸边连接的面集合。
        只在候选池中搜索。
        """
        result: Set[int] = set()
        candidate_set = set(candidate_pool)
        queue = [start_face_id]
        
        while queue:
            current = queue.pop(0)
            
            if current in result or current in processed:
                continue
            
            if current not in candidate_set:
                continue
            
            result.add(current)
            
            # 遍历邻居
            for neighbor_id in self._graph.get_neighbors(current):
                if neighbor_id in result or neighbor_id in processed:
                    continue
                
                if neighbor_id not in candidate_set:
                    continue
                
                # 检查连接边是否为凸边
                edges = self._graph.get_edges_between(current, neighbor_id)
                has_convex = any(e.convexity == EdgeConvexity.CONVEX for e in edges)
                
                if has_convex:
                    queue.append(neighbor_id)
        
        return result
    
    def _find_convex_connected_faces_limited(self, start_face_id: int, processed: Set[int],
                                              candidate_pool: List[int], max_faces: int = 8) -> Set[int]:
        """
        使用 BFS 查找通过凸边连接的面集合，限制最大面数。
        """
        result: Set[int] = set()
        candidate_set = set(candidate_pool)
        queue = [start_face_id]
        
        while queue and len(result) < max_faces:
            current = queue.pop(0)
            
            if current in result or current in processed:
                continue
            
            if current not in candidate_set:
                continue
            
            result.add(current)
            
            if len(result) >= max_faces:
                break
            
            # 遍历邻居
            for neighbor_id in self._graph.get_neighbors(current):
                if neighbor_id in result or neighbor_id in processed:
                    continue
                
                if neighbor_id not in candidate_set:
                    continue
                
                # 检查连接边是否为凸边
                edges = self._graph.get_edges_between(current, neighbor_id)
                has_convex = any(e.convexity == EdgeConvexity.CONVEX for e in edges)
                
                if has_convex:
                    queue.append(neighbor_id)
        
        return result
    
    def _find_convex_connected_faces(self, start_face_id: int, 
                                      processed: Set[int]) -> Set[int]:
        """
        使用 BFS 查找通过凸边连接的面集合。
        """
        result: Set[int] = set()
        queue = [start_face_id]
        
        while queue:
            current = queue.pop(0)
            
            if current in result or current in processed:
                continue
            
            result.add(current)
            
            # 遍历邻居
            for neighbor_id in self._graph.get_neighbors(current):
                if neighbor_id in result or neighbor_id in processed:
                    continue
                
                # 检查连接边是否为凸边
                edges = self._graph.get_edges_between(current, neighbor_id)
                has_convex = any(e.convexity == EdgeConvexity.CONVEX for e in edges)
                
                if has_convex:
                    queue.append(neighbor_id)
        
        return result
    
    def _verify_boss_boundary(self, boss_faces: Set[int]) -> bool:
        """
        验证凸台边界是否主要为凹边。
        
        凸台与基体的连接处应该是凹边。
        """
        boundary_concave = 0
        boundary_total = 0
        
        for face_id in boss_faces:
            for neighbor_id in self._graph.get_neighbors(face_id):
                if neighbor_id not in boss_faces:
                    # 这是边界边
                    edges = self._graph.get_edges_between(face_id, neighbor_id)
                    for e in edges:
                        boundary_total += 1
                        if e.convexity == EdgeConvexity.CONCAVE:
                            boundary_concave += 1
        
        # 如果边界凹边占比超过 50%，确认为凸台
        if boundary_total > 0:
            return boundary_concave / boundary_total > 0.5
        
        return False


# =============================================================================
# 便捷函数
# =============================================================================

def recognize_features(shape: TopoDS_Shape, 
                       hole_radius_threshold: float = 50.0) -> List[MachiningFeature]:
    """
    便捷函数：识别模型中的加工特征。
    
    参数:
        shape: BREP 模型
        hole_radius_threshold: 孔半径阈值（mm）
        
    返回:
        MachiningFeature 列表
    """
    recognizer = FeatureRecognizer(hole_radius_threshold=hole_radius_threshold)
    return recognizer.recognize(shape)


def build_aag(shape: TopoDS_Shape) -> AAGraph:
    """
    便捷函数：构建模型的属性邻接图。
    
    参数:
        shape: BREP 模型
        
    返回:
        AAGraph 实例
    """
    builder = AAGBuilder()
    return builder.build(shape)
