# -*- coding: utf-8 -*-
"""
文件用途：
- 叶身与叶根/围带过渡算法核心库。
- 兼容旧倒圆角路径，同时提供新的 shell-first 曲面过渡主链路。

主要入口函数：
- `find_transition_edges_for_preview()`：过渡边界预览数据提取。
- `preview_surface_blend_transition()`：预览截线/footprint/引导线。
- `apply_surface_blend_transition()`：执行过渡（裁切/补面/缝合）。

主要类：
- `SurfaceBlendFillet`：单接口过渡求解器，负责截线、偏移、分段、补面与局部拼接。

说明：
- 以下划线开头的函数均为内部几何工具函数，按“截线 -> footprint -> 分段 -> 补面 -> sewing”流水线组织。
"""
from OCC.Core.TopoDS import topods
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer, topexp_MapShapesAndAncestors
from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListIteratorOfListOfShape
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib_Add


def _list_extent(shapes):
    """兼容不同 OCC 版本的容器长度获取。"""
    for attr in ("Extent", "Size", "Length", "Nb", "Count"):
        if hasattr(shapes, attr):
            try:
                return int(getattr(shapes, attr)())
            except Exception:
                pass
    try:
        return len(list(shapes))
    except Exception:
        pass
    try:
        it = TopTools_ListIteratorOfListOfShape(shapes)
        count = 0
        while it.More():
            count += 1
            it.Next()
        return count
    except Exception:
        return 0


def min_distance(shape_a, shape_b):
    """计算两个形体之间的最小距离。"""
    if shape_a is None or shape_b is None:
        return None
    dist = BRepExtrema_DistShapeShape(shape_a, shape_b)
    dist.Perform()
    if not dist.IsDone():
        return None
    return dist.Value()


def _build_section_compound(shape_a, shapes_b):
    """构造截交线复合体，用于过渡边筛选。
    
    注意：使用简化配置以加速计算。
    """
    from OCC.Core.BRep import BRep_Builder
    from OCC.Core.TopoDS import TopoDS_Compound

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    has_section = False
    for shape_b in shapes_b:
        if shape_b is None or (hasattr(shape_b, "IsNull") and shape_b.IsNull()):
            continue
        try:
            # 使用简化配置加速计算
            section = BRepAlgoAPI_Section(shape_a, shape_b, False)
            # 不计算 PCurve，加速
            section.ComputePCurveOn1(False)
            section.ComputePCurveOn2(False)
            section.Approximation(False)
            section.Build()
            if not section.IsDone():
                continue
            sec_shape = section.Shape()
            if sec_shape is None or (hasattr(sec_shape, "IsNull") and sec_shape.IsNull()):
                continue
            builder.Add(compound, sec_shape)
            has_section = True
        except Exception:
            continue
    if not has_section:
        return None
    return compound


def _find_edges_near_shape(target_shape, ref_shape, tol):
    """在目标形体上搜索靠近参考形体的边。"""
    if ref_shape is None:
        return []
    ref_box = Bnd_Box()
    brepbndlib_Add(ref_shape, ref_box)
    edges = []
    exp = TopExp_Explorer(target_shape, TopAbs_EDGE)
    while exp.More():
        edge = topods.Edge(exp.Current())
        edge_box = Bnd_Box()
        brepbndlib_Add(edge, edge_box)
        if ref_box.IsOut(edge_box):
            exp.Next()
            continue
        dist = BRepExtrema_DistShapeShape(edge, ref_shape)
        dist.Perform()
        if dist.IsDone() and dist.Value() <= tol:
            edges.append(edge)
        exp.Next()
    return edges


def _filter_edges_by_face_count(shape, edges, min_faces=2, max_faces=2):
    """仅保留邻接面数符合要求的边，避免自由边/非流形边。"""
    if not edges:
        return []
    edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp_MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map)
    filtered = []
    for edge in edges:
        if not edge_face_map.Contains(edge):
            continue
        faces = edge_face_map.FindFromKey(edge)
        face_count = _list_extent(faces)
        if face_count < min_faces:
            continue
        if max_faces is not None and face_count > max_faces:
            continue
        filtered.append(edge)
    return filtered


def _filter_edges_near_shapes(edges, shapes, tol):
    """仅保留靠近指定形体集合的边。"""
    if not edges or not shapes:
        return edges
    filtered = []
    for edge in edges:
        for shape in shapes:
            if shape is None or (hasattr(shape, "IsNull") and shape.IsNull()):
                continue
            dist = BRepExtrema_DistShapeShape(edge, shape)
            dist.Perform()
            if dist.IsDone() and dist.Value() <= tol:
                filtered.append(edge)
                break
    return filtered


def create_fillet_by_sweep(shape, edge, radius, logger=None):
    """
    手动创建圆角：沿边扫掠四分之一圆弧截面生成圆角曲面。
    
    当 BRepFilletAPI_MakeFillet 失败时使用此方法。
    
    参数：
        shape: 原始形体
        edge: 需要倒圆角的边
        radius: 圆角半径
        logger: 日志函数
    
    返回：
        成功时返回带圆角的新形体，失败时返回 None
    """
    from OCC.Core.gp import gp_Pnt, gp_Vec, gp_Dir, gp_Ax2, gp_Circ
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    from OCC.Core.GC import GC_MakeArcOfCircle
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
    from OCC.Core.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCC.Core.TopoDS import TopoDS_Wire
    from OCC.Core.TopTools import TopTools_ListIteratorOfListOfShape
    from OCC.Core.GeomAbs import GeomAbs_Arc
    import math
    
    def log(msg):
        if logger:
            logger(msg)
    
    try:
        # 1. 获取边的曲线适配器
        edge_adaptor = BRepAdaptor_Curve(edge)
        first_param = edge_adaptor.FirstParameter()
        last_param = edge_adaptor.LastParameter()
        
        # 2. 获取边的起点和切向
        start_pt = edge_adaptor.Value(first_param)
        
        # 计算切向
        mid_param = (first_param + last_param) / 2
        delta = (last_param - first_param) * 0.01
        pt1 = edge_adaptor.Value(mid_param - delta)
        pt2 = edge_adaptor.Value(mid_param + delta)
        tangent = gp_Vec(pt1, pt2)
        if tangent.Magnitude() > 0.001:
            tangent.Normalize()
        else:
            log("无法计算边的切向")
            return None
        
        # 3. 获取边两侧的相邻面及其法向
        edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
        topexp_MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map)
        
        if not edge_face_map.Contains(edge):
            log("边不在形体中")
            return None
        
        faces_list = edge_face_map.FindFromKey(edge)
        face_count = _list_extent(faces_list)
        
        if face_count < 2:
            log(f"边只有 {face_count} 个相邻面，需要 2 个")
            return None
        
        # 获取两个相邻面
        from OCC.Core.BRepGProp import BRepGProp_Face
        from OCC.Core.TopoDS import topods as cast
        
        face_normals = []
        it = TopTools_ListIteratorOfListOfShape(faces_list)
        while it.More() and len(face_normals) < 2:
            face = topods.Face(it.Value())
            try:
                # 获取面法向（在边的中点处）
                gprops = BRepGProp_Face(face)
                mid_pt = edge_adaptor.Value(mid_param)
                
                # 找到面上最近的点和法向
                from OCC.Core.gp import gp_Pnt2d
                u, v = gprops.UVBounds()[0:2]
                u = (gprops.UVBounds()[0] + gprops.UVBounds()[1]) / 2
                v = (gprops.UVBounds()[2] + gprops.UVBounds()[3]) / 2
                
                normal = gp_Vec()
                pnt = gp_Pnt()
                gprops.Normal(u, v, pnt, normal)
                
                if normal.Magnitude() > 0.001:
                    normal.Normalize()
                    face_normals.append(normal)
            except Exception:
                pass
            it.Next()
        
        if len(face_normals) < 2:
            log("无法获取两个面的法向")
            return None
        
        # 4. 计算圆角截面的方向
        # 圆角应该位于两个面法向的"外侧"
        n1 = face_normals[0]
        n2 = face_normals[1]
        
        # 计算两个法向的平分线方向
        bisector = gp_Vec(n1.XYZ()).Added(gp_Vec(n2.XYZ()))
        if bisector.Magnitude() > 0.001:
            bisector.Normalize()
        else:
            # 法向平行，使用其中一个
            bisector = gp_Vec(n1.XYZ())
        
        # 圆角中心应该向内偏移
        center_offset = bisector.Multiplied(-radius)
        
        # 5. 创建四分之一圆弧截面
        # 在边的起点处创建截面
        center = gp_Pnt(
            start_pt.X() + center_offset.X(),
            start_pt.Y() + center_offset.Y(),
            start_pt.Z() + center_offset.Z()
        )
        
        # 圆弧起点和终点
        arc_start = gp_Pnt(
            center.X() + n1.X() * radius,
            center.Y() + n1.Y() * radius,
            center.Z() + n1.Z() * radius
        )
        arc_end = gp_Pnt(
            center.X() + n2.X() * radius,
            center.Y() + n2.Y() * radius,
            center.Z() + n2.Z() * radius
        )
        
        # 创建圆弧（通过三点）
        arc_mid = gp_Pnt(
            center.X() + bisector.X() * radius,
            center.Y() + bisector.Y() * radius,
            center.Z() + bisector.Z() * radius
        )
        
        try:
            arc = GC_MakeArcOfCircle(arc_start, arc_mid, arc_end)
            if not arc.IsDone():
                log("创建圆弧失败")
                return None
            
            arc_edge = BRepBuilderAPI_MakeEdge(arc.Value()).Edge()
            arc_wire = BRepBuilderAPI_MakeWire(arc_edge).Wire()
        except Exception as e:
            log(f"创建圆弧截面失败: {str(e)[:30]}")
            return None
        
        # 6. 沿边扫掠圆弧截面
        # 先将边转换为 Wire（作为扫掠路径）
        spine_wire = BRepBuilderAPI_MakeWire(edge).Wire()
        
        try:
            pipe = BRepOffsetAPI_MakePipeShell(spine_wire)
            pipe.Add(arc_wire)
            pipe.Build()
            
            if not pipe.IsDone():
                log("扫掠失败")
                return None
            
            fillet_shape = pipe.Shape()
        except Exception as e:
            log(f"扫掠失败: {str(e)[:30]}")
            return None
        
        # 7. 将圆角曲面与原形体融合
        try:
            fuse = BRepAlgoAPI_Fuse(shape, fillet_shape)
            fuse.Build()
            
            if fuse.IsDone():
                log("手动圆角成功")
                return fuse.Shape()
            else:
                log("融合失败")
                return None
        except Exception as e:
            log(f"融合失败: {str(e)[:30]}")
            return None
    
    except Exception as e:
        log(f"手动圆角异常: {str(e)[:50]}")
        return None


def _find_edge_by_center(shape, target_center, target_length, tol=5.0):
    """在形体中查找中心位置和长度匹配的边"""
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_LinearProperties
    
    best_edge = None
    best_dist = float('inf')
    
    exp = TopExp_Explorer(shape, TopAbs_EDGE)
    while exp.More():
        try:
            edge = topods.Edge(exp.Current())
            
            # 检查长度
            props = GProp_GProps()
            brepgprop_LinearProperties(edge, props)
            edge_len = props.Mass()
            
            if abs(edge_len - target_length) > tol:
                exp.Next()
                continue
            
            # 检查中心位置
            adaptor = BRepAdaptor_Curve(edge)
            mid_param = (adaptor.FirstParameter() + adaptor.LastParameter()) / 2
            mid_pt = adaptor.Value(mid_param)
            
            dist = ((mid_pt.X() - target_center[0])**2 +
                   (mid_pt.Y() - target_center[1])**2 +
                   (mid_pt.Z() - target_center[2])**2) ** 0.5
            
            if dist < best_dist and dist < tol:
                best_dist = dist
                best_edge = edge
        except Exception:
            pass
        exp.Next()
    
    return best_edge


def find_transition_edges_for_preview(fused_shape, blade_shape, root_solids, logger=None):
    """查找过渡边用于预览，返回边和长度的列表"""
    from OCC.Core.Bnd import Bnd_Box
    from OCC.Core.BRepBndLib import brepbndlib_Add
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_LinearProperties
    from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape
    from OCC.Core.TopExp import topexp_MapShapesAndAncestors
    
    def log(msg):
        if logger:
            logger(msg)
    
    if fused_shape is None or blade_shape is None or not root_solids:
        return []
    
    # 获取叶身边界框
    blade_box = Bnd_Box()
    brepbndlib_Add(blade_shape, blade_box)
    bxmin, bymin, bzmin, bxmax, bymax, bzmax = blade_box.Get()
    
    # 获取叶根/围带边界框
    root_boxes = []
    for i, root_solid in enumerate(root_solids):
        try:
            root_box = Bnd_Box()
            brepbndlib_Add(root_solid, root_box)
            root_boxes.append((i, root_box.Get()))
        except Exception:
            continue
    
    # 收集所有边
    all_edges = []
    exp = TopExp_Explorer(fused_shape, TopAbs_EDGE)
    while exp.More():
        try:
            all_edges.append(topods.Edge(exp.Current()))
        except Exception:
            pass
        exp.Next()
    
    # 查找过渡边
    transition_edges = []
    margin = 3.0
    
    for edge in all_edges:
        try:
            edge_box = Bnd_Box()
            brepbndlib_Add(edge, edge_box)
            exmin, eymin, ezmin, exmax, eymax, ezmax = edge_box.Get()
            
            # 检查边是否在叶身边界框内
            in_blade = (exmin >= bxmin - margin and exmax <= bxmax + margin and
                       eymin >= bymin - margin and eymax <= bymax + margin and
                       ezmin >= bzmin - margin and ezmax <= bzmax + margin)
            
            if not in_blade:
                continue
            
            # 检查边是否在叶根/围带边界框内
            for idx, (rxmin, rymin, rzmin, rxmax, rymax, rzmax) in root_boxes:
                if (exmin >= rxmin - margin and exmax <= rxmax + margin and
                    eymin >= rymin - margin and eymax <= rymax + margin and
                    ezmin >= rzmin - margin and ezmax <= rzmax + margin):
                    
                    props = GProp_GProps()
                    brepgprop_LinearProperties(edge, props)
                    edge_len = props.Mass()
                    
                    if edge_len > 10.0:
                        transition_edges.append((edge, edge_len, idx))
                    break
        except Exception:
            continue
    
    if not transition_edges:
        return []
    
    # 按长度排序
    transition_edges.sort(key=lambda x: x[1], reverse=True)
    
    # 构建边-面映射表
    edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp_MapShapesAndAncestors(fused_shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map)
    
    # 过滤两面共享的边
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    
    candidates = []
    for edge, length, idx in transition_edges[:10]:
        if edge_face_map.Contains(edge):
            faces = edge_face_map.FindFromKey(edge)
            face_count = _list_extent(faces)
            if face_count == 2:  # 两面共享
                # 计算边中点用于去重
                try:
                    adaptor = BRepAdaptor_Curve(edge)
                    mid_param = (adaptor.FirstParameter() + adaptor.LastParameter()) / 2
                    mid_pt = adaptor.Value(mid_param)
                    center = (mid_pt.X(), mid_pt.Y(), mid_pt.Z())
                    candidates.append((edge, length, center))
                except Exception:
                    candidates.append((edge, length, None))
    
    # 去重：检查边是否在几何上重合
    result = []
    for edge, length, center in candidates:
        is_duplicate = False
        if center is not None:
            for existing_edge, existing_length, existing_center in result:
                if existing_center is None:
                    continue
                # 检查长度差异
                if abs(length - existing_length) > 1.0:
                    continue
                # 检查中心距离
                dist = ((center[0] - existing_center[0])**2 +
                       (center[1] - existing_center[1])**2 +
                       (center[2] - existing_center[2])**2) ** 0.5
                if dist < 2.0:  # 中心距离小于 2mm 认为是重复
                    is_duplicate = True
                    log(f"检测到重复边（长度 {length:.1f}mm），已跳过")
                    break
        if not is_duplicate:
            result.append((edge, length, center))
    
    # 只返回边和长度
    return [(edge, length) for edge, length, center in result]


def _find_transition_edges_by_bbox(fused_shape, blade_shape, root_solids, radius, log):
    """使用边界框方法查找过渡边（备用方法）"""
    from OCC.Core.Bnd import Bnd_Box
    from OCC.Core.BRepBndLib import brepbndlib_Add
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_LinearProperties
    
    log("查找过渡边...")
    
    # 获取叶身边界框
    blade_box = Bnd_Box()
    brepbndlib_Add(blade_shape, blade_box)
    bxmin, bymin, bzmin, bxmax, bymax, bzmax = blade_box.Get()
    
    # 获取叶根/围带边界框
    root_boxes = []
    for i, root_solid in enumerate(root_solids):
        try:
            root_box = Bnd_Box()
            brepbndlib_Add(root_solid, root_box)
            root_boxes.append((i, root_box.Get()))
        except Exception:
            continue
    
    # 收集所有边（限制数量避免卡顿）
    all_edges = []
    exp = TopExp_Explorer(fused_shape, TopAbs_EDGE)
    edge_count = 0
    while exp.More() and edge_count < 500:  # 最多处理500条边
        try:
            all_edges.append(topods.Edge(exp.Current()))
            edge_count += 1
        except Exception:
            pass
        exp.Next()
    
    log(f"共 {edge_count} 条边参与过滤")
    
    # 查找过渡边
    transition_edges = []
    margin = 3.0
    
    for edge in all_edges:
        try:
            edge_box = Bnd_Box()
            brepbndlib_Add(edge, edge_box)
            exmin, eymin, ezmin, exmax, eymax, ezmax = edge_box.Get()
            
            # 检查边是否在叶身边界框内
            in_blade = (exmin >= bxmin - margin and exmax <= bxmax + margin and
                       eymin >= bymin - margin and eymax <= bymax + margin and
                       ezmin >= bzmin - margin and ezmax <= bzmax + margin)
            
            if not in_blade:
                continue
            
            # 检查边是否在叶根/围带边界框内
            for idx, (rxmin, rymin, rzmin, rxmax, rymax, rzmax) in root_boxes:
                if (exmin >= rxmin - margin and exmax <= rxmax + margin and
                    eymin >= rymin - margin and eymax <= rymax + margin and
                    ezmin >= rzmin - margin and ezmax <= rzmax + margin):
                    
                    props = GProp_GProps()
                    brepgprop_LinearProperties(edge, props)
                    edge_len = props.Mass()
                    
                    if edge_len > 10.0:
                        transition_edges.append((edge, edge_len, idx))
                    break
        except Exception:
            continue
    
    log(f"找到 {len(transition_edges)} 条候选边")
    
    if not transition_edges:
        return fused_shape, 0
    
    # 只取最长的几条边
    transition_edges.sort(key=lambda x: x[1], reverse=True)
    transition_edges = transition_edges[:6]  # 最多6条
    
    # 构建边-面映射表
    from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape
    from OCC.Core.TopExp import topexp_MapShapesAndAncestors
    
    edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp_MapShapesAndAncestors(fused_shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map)
    
    # 过滤两面共享的边，同时计算中点用于去重
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    
    candidates = []  # [(edge, length, center)]
    for edge, length, idx in transition_edges[:10]:
        if edge_face_map.Contains(edge):
            faces = edge_face_map.FindFromKey(edge)
            face_count = _list_extent(faces)
            if face_count == 2:  # 两面共享
                try:
                    adaptor = BRepAdaptor_Curve(edge)
                    mid_param = (adaptor.FirstParameter() + adaptor.LastParameter()) / 2
                    mid_pt = adaptor.Value(mid_param)
                    center = (mid_pt.X(), mid_pt.Y(), mid_pt.Z())
                    candidates.append((edge, length, center))
                except Exception:
                    candidates.append((edge, length, None))
    
    # 去重：检查边是否在几何上重合
    filtered_features = []
    for edge, length, center in candidates:
        is_duplicate = False
        if center is not None:
            for existing_edge, existing_length, existing_center in filtered_features:
                if existing_center is None:
                    continue
                if abs(length - existing_length) > 1.0:
                    continue
                dist = ((center[0] - existing_center[0])**2 +
                       (center[1] - existing_center[1])**2 +
                       (center[2] - existing_center[2])**2) ** 0.5
                if dist < 2.0:
                    is_duplicate = True
                    log(f"检测到重复边（长度 {length:.1f}mm），已跳过")
                    break
        if not is_duplicate:
            filtered_features.append((edge, length, center))
            log(f"  边长 {length:.1f}mm: 两面共享 ✓")
    
    if not filtered_features:
        log("没有找到两面共享的边")
        return fused_shape, 0
    
    log(f"共 {len(filtered_features)} 条边需要倒圆角（已去重）")
    
    # 尝试一次性对所有边倒圆角
    try:
        fillet = BRepFilletAPI_MakeFillet(fused_shape)
        for edge, length, center in filtered_features:
            fillet.Add(radius, edge)
        fillet.Build()
        if fillet.IsDone():
            log(f"倒圆角完成！一次性成功 {len(filtered_features)} 条边")
            return fillet.Shape(), len(filtered_features)
        else:
            log("一次性倒圆角失败，尝试逐边...")
    except Exception as e:
        log(f"一次性倒圆角异常: {str(e)[:30]}")
    
    # 逐边倒圆角
    current_shape = fused_shape
    success_count = 0
    log_messages = []
    failed_info = []
    
    for i, (edge, length, center) in enumerate(filtered_features):
        edge_info = f"边 {i+1} (长度 {length:.1f}mm)"
        edge_done = False
        
        # 第一次尝试：直接倒圆角
        try:
            fillet = BRepFilletAPI_MakeFillet(current_shape)
            fillet.Add(radius, edge)
            fillet.Build()
            if fillet.IsDone():
                current_shape = fillet.Shape()
                success_count += 1
                log_messages.append(f"  {edge_info}: 成功 ✓")
                edge_done = True
        except Exception as e:
            log_messages.append(f"  {edge_info}: 首次尝试失败 ({str(e)[:20]})")
        
        # 第二次尝试：修复形体后重试
        if not edge_done:
            try:
                from OCC.Core.ShapeFix import ShapeFix_Shape
                
                log_messages.append(f"  {edge_info}: 尝试修复形体...")
                fixer = ShapeFix_Shape(current_shape)
                fixer.Perform()
                fixed_shape = fixer.Shape()
                
                # 在修复后的形体中重新查找边
                from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
                matched_edge = None
                exp = TopExp_Explorer(fixed_shape, TopAbs_EDGE)
                while exp.More():
                    try:
                        test_edge = topods.Edge(exp.Current())
                        adaptor = BRepAdaptor_Curve(test_edge)
                        mid_param = (adaptor.FirstParameter() + adaptor.LastParameter()) / 2
                        mid_pt = adaptor.Value(mid_param)
                        
                        dist = ((mid_pt.X() - center[0])**2 +
                               (mid_pt.Y() - center[1])**2 +
                               (mid_pt.Z() - center[2])**2) ** 0.5
                        if dist < 2.0:
                            matched_edge = test_edge
                            break
                    except Exception:
                        pass
                    exp.Next()
                
                if matched_edge is not None:
                    fillet2 = BRepFilletAPI_MakeFillet(fixed_shape)
                    fillet2.Add(radius, matched_edge)
                    fillet2.Build()
                    if fillet2.IsDone():
                        current_shape = fillet2.Shape()
                        success_count += 1
                        log_messages.append(f"    修复后成功 ✓")
                        edge_done = True
                    else:
                        log_messages.append(f"    修复后仍失败")
                else:
                    log_messages.append(f"    修复后找不到对应边")
            except Exception as e2:
                log_messages.append(f"    修复异常: {str(e2)[:30]}")
        
        # 第三次尝试：使用手动扫掠方法创建圆角
        if not edge_done:
            log_messages.append(f"  {edge_info}: 尝试手动扫掠方法...")
            try:
                sweep_result = create_fillet_by_sweep(current_shape, edge, radius, logger=None)
                if sweep_result is not None:
                    current_shape = sweep_result
                    success_count += 1
                    log_messages.append(f"    手动扫掠成功 ✓")
                    edge_done = True
                else:
                    log_messages.append(f"    手动扫掠失败")
            except Exception as e3:
                log_messages.append(f"    手动扫掠异常: {str(e3)[:30]}")
        
        if not edge_done:
            failed_info.append((i+1, length, "所有方法都失败"))
    
    # 一次性输出所有日志
    for msg in log_messages:
        log(msg)
    
    if failed_info:
        log("=== 失败边分析 ===")
        for idx, length, reason in failed_info:
            log(f"  边 {idx}: {reason}")
    
    if success_count > 0:
        log(f"倒圆角完成！成功 {success_count}/{len(filtered_features)} 条边")
        return current_shape, success_count
    
    log("倒圆角失败：所有边都无法倒圆角")
    return fused_shape, 0


def apply_transition_fillet(fused_shape, blade_shape, root_solids, radius, tol=None, logger=None):
    """自动过渡倒圆角：找到叶身与叶根/围带的连接边并倒圆角。
    
    使用边界框方法查找过渡边（截交线方法可能导致崩溃，已禁用）。
    """
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_LinearProperties
    from OCC.Core.Bnd import Bnd_Box
    from OCC.Core.BRepBndLib import brepbndlib_Add
    
    def log(msg):
        if logger:
            logger(msg)
    
    if radius is None or radius <= 0:
        return fused_shape, 0
    if fused_shape is None or blade_shape is None or not root_solids:
        return fused_shape, 0
    
    log("正在查找过渡边...")
    
    # 直接使用边界框方法（更稳定）
    return _find_transition_edges_by_bbox(fused_shape, blade_shape, root_solids, radius, log)


def apply_manual_fillet(fused_shape, edges, radius, logger=None):
    """手动倒圆角：对指定边集合执行倒圆角。
    
    注意：由于选择的边可能是复制的或临时引用，
    我们需要在 fused_shape 中重新查找匹配的边。
    """
    def log(msg):
        if logger:
            logger(msg)
    
    if radius is None or radius <= 0:
        return fused_shape, 0
    if fused_shape is None or not edges:
        return fused_shape, 0
    
    # 在 fused_shape 中重新查找与选择边匹配的边
    from OCC.Core.Bnd import Bnd_Box
    from OCC.Core.BRepBndLib import brepbndlib_Add
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_LinearProperties
    
    log(f"开始手动倒圆角：{len(edges)} 条边，半径 {radius:.3f}mm")
    log("正在匹配边...")
    
    # 收集选择边的特征（边界框中心和长度）
    selected_features = []
    for edge in edges:
        try:
            box = Bnd_Box()
            brepbndlib_Add(edge, box)
            xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
            center = ((xmin+xmax)/2, (ymin+ymax)/2, (zmin+zmax)/2)
            
            props = GProp_GProps()
            brepgprop_LinearProperties(edge, props)
            length = props.Mass()
            
            selected_features.append({'center': center, 'length': length})
        except Exception:
            continue
    
    if not selected_features:
        log("无法获取选择边的特征")
        return fused_shape, 0
    
    # 在 fused_shape 中查找匹配的边
    matched_edges = []
    exp = TopExp_Explorer(fused_shape, TopAbs_EDGE)
    while exp.More():
        edge = topods.Edge(exp.Current())
        try:
            box = Bnd_Box()
            brepbndlib_Add(edge, box)
            xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
            center = ((xmin+xmax)/2, (ymin+ymax)/2, (zmin+zmax)/2)
            
            props = GProp_GProps()
            brepgprop_LinearProperties(edge, props)
            length = props.Mass()
            
            # 检查是否与某个选择边匹配
            for feat in selected_features:
                # 中心距离
                dist = ((center[0]-feat['center'][0])**2 + 
                       (center[1]-feat['center'][1])**2 + 
                       (center[2]-feat['center'][2])**2) ** 0.5
                # 长度差异
                len_diff = abs(length - feat['length'])
                
                if dist < 1.0 and len_diff < 1.0:  # 容差 1mm
                    matched_edges.append(edge)
                    break
        except Exception:
            pass
        exp.Next()
    
    log(f"在融合体中匹配到 {len(matched_edges)} 条边")
    
    if not matched_edges:
        log("未能匹配到边")
        return fused_shape, 0
    
    # 逐边倒圆角
    current_shape = fused_shape
    success_count = 0
    
    for i, edge in enumerate(matched_edges):
        edge_success = False
        for factor in [1.0, 0.5, 0.25]:
            try:
                single_fillet = BRepFilletAPI_MakeFillet(current_shape)
                single_fillet.Add(radius * factor, edge)
                single_fillet.Build()
                
                if single_fillet.IsDone():
                    current_shape = single_fillet.Shape()
                    success_count += 1
                    if factor == 1.0:
                        log(f"  边 {i+1}: 成功 ✓")
                    else:
                        log(f"  边 {i+1}: 用 {factor}x 半径成功 ✓")
                    edge_success = True
                    break
            except Exception:
                continue
        
        if not edge_success:
            log(f"  边 {i+1}: 跳过 ✗")
    
    if success_count > 0:
        log(f"倒圆角完成！成功 {success_count}/{len(matched_edges)} 条边")
        return current_shape, success_count
    
    log("所有边倒圆角均失败")
    return fused_shape, 0


def find_common_edges_between_faces(face_a, face_b):
    """提取两相邻面的公共边。"""
    if face_a is None or face_b is None:
        return []
    try:
        if hasattr(face_a, "IsNull") and face_a.IsNull():
            return []
        if hasattr(face_b, "IsNull") and face_b.IsNull():
            return []
    except Exception:
        pass
    edges_a = []
    exp = TopExp_Explorer(face_a, TopAbs_EDGE)
    while exp.More():
        try:
            edges_a.append(topods.Edge(exp.Current()))
        except Exception:
            pass
        exp.Next()
    if not edges_a:
        return []
    common = []
    exp = TopExp_Explorer(face_b, TopAbs_EDGE)
    while exp.More():
        edge_b = topods.Edge(exp.Current())
        same = False
        for edge_a in edges_a:
            try:
                if edge_b.IsSame(edge_a):
                    same = True
                    break
            except Exception:
                continue
        if same:
            common.append(edge_b)
        exp.Next()
    return common


def _sb_log(logger, message):
    """统一的日志分发。"""
    if logger:
        logger(message)


def _sb_is_null(shape):
    """兼容不同 OCC 版本的空形体判断。"""
    if shape is None:
        return True
    try:
        return bool(shape.IsNull())
    except Exception:
        return False


def _sb_brepcheck_status_names(status_list):
    """将 BRepCheck 状态列表转为可读名称。"""
    from OCC.Core import BRepCheck as _BRepCheckModule
    from OCC.Core.BRepCheck import BRepCheck_ListIteratorOfListOfStatus

    name_map = {}
    for name in dir(_BRepCheckModule):
        if not name.startswith("BRepCheck_"):
            continue
        try:
            value = getattr(_BRepCheckModule, name)
            name_map[int(value)] = name
        except Exception:
            continue

    names = []
    iterator = BRepCheck_ListIteratorOfListOfStatus(status_list)
    while iterator.More():
        value = int(iterator.Value())
        names.append(name_map.get(value, str(value)))
        iterator.Next()
    return names or ["BRepCheck_NoError"]


def _sb_collect_invalid_face_statuses(shape, max_items=6):
    """收集无效面上的 BRepCheck 状态，便于诊断闭壳失败。"""
    from OCC.Core.BRepCheck import BRepCheck_Analyzer
    from OCC.Core.TopAbs import TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods

    analyzer = BRepCheck_Analyzer(shape)
    items = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        try:
            face = topods.Face(explorer.Current())
            result = analyzer.Result(face)
            if result is None:
                explorer.Next()
                continue
            names = [name for name in _sb_brepcheck_status_names(result.Status()) if name != "BRepCheck_NoError"]
            if names:
                items.append(names)
                if len(items) >= max_items:
                    break
        except Exception:
            pass
        explorer.Next()
    return items


def _sb_fix_face(face, tolerance=1.0e-4):
    """Try to repair a face locally before global sewing."""
    from OCC.Core.ShapeFix import ShapeFix_Face

    try:
        fixer = ShapeFix_Face(face)
        try:
            fixer.SetPrecision(float(tolerance))
        except Exception:
            pass
        try:
            fixer.Perform()
        except Exception:
            return face
        fixed_face = fixer.Face()
        return fixed_face if not _sb_is_null(fixed_face) else face
    except Exception:
        return face


def _sb_shape_hash(shape):
    """为拓扑对象生成稳定哈希。"""
    if _sb_is_null(shape):
        return None
    try:
        return int(shape.HashCode(10000019))
    except Exception:
        return id(shape)


def _sb_point_to_tuple(pnt):
    """将 gp_Pnt 转为三元组。"""
    return (float(pnt.X()), float(pnt.Y()), float(pnt.Z()))


def _sb_tuple_distance(a, b):
    """三维点间距离。"""
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dz = a[2] - b[2]
    return (dx * dx + dy * dy + dz * dz) ** 0.5


def _sb_edge_length(edge):
    """计算边长。"""
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_LinearProperties

    props = GProp_GProps()
    brepgprop_LinearProperties(edge, props)
    return float(props.Mass())


def _sb_face_area(face):
    """计算面面积。"""
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_SurfaceProperties

    props = GProp_GProps()
    brepgprop_SurfaceProperties(face, props)
    return float(props.Mass())


def _sb_face_center(face):
    """计算面中心。"""
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_SurfaceProperties
    from OCC.Core.gp import gp_Pnt

    try:
        props = GProp_GProps()
        brepgprop_SurfaceProperties(face, props)
        center = props.CentreOfMass()
        return gp_Pnt(center.X(), center.Y(), center.Z())
    except Exception:
        box = Bnd_Box()
        brepbndlib_Add(face, box)
        xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
        return gp_Pnt(
            0.5 * (xmin + xmax),
            0.5 * (ymin + ymax),
            0.5 * (zmin + zmax),
        )


def _sb_edge_midpoint(edge):
    """获取边的中点。"""
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

    adaptor = BRepAdaptor_Curve(edge)
    first = adaptor.FirstParameter()
    last = adaptor.LastParameter()
    return adaptor.Value(0.5 * (first + last))


def _sb_extract_faces(shape):
    """提取形体中的全部面。"""
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopAbs import TopAbs_FACE

    faces = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        try:
            faces.append(topods.Face(exp.Current()))
        except Exception:
            pass
        exp.Next()
    return faces


def _sb_build_compound(shapes):
    """将一组形体组装为 compound。"""
    from OCC.Core.BRep import BRep_Builder
    from OCC.Core.TopoDS import TopoDS_Compound

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for shape in shapes:
        if _sb_is_null(shape):
            continue
        builder.Add(compound, shape)
    return compound


def _sb_extract_outer_shell(shape):
    """提取外壳；若为复合体先尝试合并所有壳，失败则取面积最大的壳。"""
    from OCC.Core.TopAbs import TopAbs_SHELL
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods as topo_cast

    if _sb_is_null(shape):
        raise ValueError("空形体无法提取外壳")

    try:
        if shape.ShapeType() == TopAbs_SHELL:
            return topo_cast.Shell(shape)
    except Exception:
        pass

    shells = []
    exp = TopExp_Explorer(shape, TopAbs_SHELL)
    while exp.More():
        try:
            shell = topo_cast.Shell(exp.Current())
            area = sum(_sb_face_area(face) for face in _sb_extract_faces(shell))
            shells.append((area, shell))
        except Exception:
            pass
        exp.Next()
    if not shells:
        raise RuntimeError("未能从输入形体中提取外壳")

    # 如果只有一个 shell，直接返回
    if len(shells) == 1:
        return shells[0][1]

    # 多个 shell: 尝试把所有 shell 的面再次缝合成一个 shell，
    # 避免 LE/TE 等窄 blend 面因初次缝合容差不足而分离到次要 shell。
    try:
        from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing
        all_faces = []
        for _, shell in shells:
            all_faces.extend(_sb_extract_faces(shell))
        if len(all_faces) > 1:
            resew = BRepBuilderAPI_Sewing(0.01)
            for face in all_faces:
                resew.Add(face)
            resew.Perform()
            resewed = resew.SewedShape()
            if not _sb_is_null(resewed):
                try:
                    if resewed.ShapeType() == TopAbs_SHELL:
                        return topo_cast.Shell(resewed)
                except Exception:
                    pass
                exp2 = TopExp_Explorer(resewed, TopAbs_SHELL)
                resewed_shells = []
                while exp2.More():
                    try:
                        resewed_shells.append(topo_cast.Shell(exp2.Current()))
                    except Exception:
                        pass
                    exp2.Next()
                if len(resewed_shells) == 1:
                    return resewed_shells[0]
                # 再缝合还是多 shell，取最大的
                if resewed_shells:
                    resewed_shells.sort(
                        key=lambda s: sum(_sb_face_area(f) for f in _sb_extract_faces(s)),
                        reverse=True,
                    )
                    return resewed_shells[0]
    except Exception:
        pass

    # 再缝合失败或不可行，取面积最大的壳
    shells.sort(key=lambda item: item[0], reverse=True)
    return shells[0][1]


def _sb_unify_same_domain(shape):
    """统一同域面，减少接口面碎片化。"""
    import os

    if _sb_is_null(shape):
        return shape
    # OCCT 7.7 / pythonocc 在部分 root/shroud 拓扑上会在 Build() 中直接访问违规。
    # 默认关闭此步骤，仅在明确开启环境变量时才尝试执行。
    if os.environ.get("BLADE_SURFACE_BLEND_UNIFY", "0") != "1":
        return shape
    try:
        from OCC.Core.ShapeUpgrade import ShapeUpgrade_UnifySameDomain

        tool = ShapeUpgrade_UnifySameDomain(shape, True, True, True)
        if hasattr(tool, "SetSafeInputMode"):
            tool.SetSafeInputMode(True)
        tool.Build()
        return tool.Shape()
    except Exception:
        return shape


def _sb_indexed_map_extent(data_map):
    """兼容不同 pythonocc 版本的 IndexedDataMap 长度获取。"""
    for attr in ("Extent", "Size", "Length", "Nb"):
        if hasattr(data_map, attr):
            try:
                return int(getattr(data_map, attr)())
            except Exception:
                pass
    raise AttributeError("无法获取 IndexedDataMap 的长度")


def _sb_edge_endpoints(edge):
    """提取边的起止点。"""
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

    adaptor = BRepAdaptor_Curve(edge)
    first = adaptor.FirstParameter()
    last = adaptor.LastParameter()
    return adaptor.Value(first), adaptor.Value(last)


def _sb_oriented_edge(edge, reverse=False):
    """按需要反转边方向。"""
    if not reverse:
        return edge
    try:
        return topods.Edge(edge.Reversed())
    except Exception:
        return edge


def _sb_chain_edges(edges, tolerance):
    """按端点连接关系将边组织为有序链。"""
    unused = []
    for edge in edges:
        if _sb_is_null(edge):
            continue
        try:
            start, end = _sb_edge_endpoints(edge)
            unused.append(
                {
                    "edge": topods.Edge(edge),
                    "start": _sb_point_to_tuple(start),
                    "end": _sb_point_to_tuple(end),
                }
            )
        except Exception:
            pass
    chains = []
    while unused:
        item = unused.pop(0)
        chain = [{"edge": item["edge"], "start": item["start"], "end": item["end"]}]
        changed = True
        while changed and unused:
            changed = False
            chain_start = chain[0]["start"]
            chain_end = chain[-1]["end"]
            for idx, candidate in enumerate(unused):
                c_start = candidate["start"]
                c_end = candidate["end"]
                if _sb_tuple_distance(chain_end, c_start) <= tolerance:
                    chain.append({"edge": candidate["edge"], "start": c_start, "end": c_end})
                    unused.pop(idx)
                    changed = True
                    break
                if _sb_tuple_distance(chain_end, c_end) <= tolerance:
                    chain.append(
                        {
                            "edge": _sb_oriented_edge(candidate["edge"], reverse=True),
                            "start": c_end,
                            "end": c_start,
                        }
                    )
                    unused.pop(idx)
                    changed = True
                    break
                if _sb_tuple_distance(chain_start, c_end) <= tolerance:
                    chain.insert(0, {"edge": candidate["edge"], "start": c_start, "end": c_end})
                    unused.pop(idx)
                    changed = True
                    break
                if _sb_tuple_distance(chain_start, c_start) <= tolerance:
                    chain.insert(
                        0,
                        {
                            "edge": _sb_oriented_edge(candidate["edge"], reverse=True),
                            "start": c_end,
                            "end": c_start,
                        },
                    )
                    unused.pop(idx)
                    changed = True
                    break
        chains.append([item["edge"] for item in chain])
    return chains


def _sb_make_wire_from_edges(edges):
    """由有序边构造 wire。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire

    maker = BRepBuilderAPI_MakeWire()
    for edge in edges:
        maker.Add(edge)
    return maker.Wire()


def _sb_make_open_wire(points):
    """由点序列创建开放折线 wire。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire

    maker = BRepBuilderAPI_MakeWire()
    for idx in range(len(points) - 1):
        if points[idx].Distance(points[idx + 1]) <= 1e-9:
            continue
        maker.Add(BRepBuilderAPI_MakeEdge(points[idx], points[idx + 1]).Edge())
    return maker.Wire()


def _sb_make_closed_wire(points):
    """由点序列创建闭合折线 wire。"""
    from OCC.Core.gp import gp_Pnt

    pts = [gp_Pnt(p.X(), p.Y(), p.Z()) for p in points]
    if pts and pts[0].Distance(pts[-1]) > 1e-9:
        pts.append(gp_Pnt(pts[0].X(), pts[0].Y(), pts[0].Z()))
    return _sb_make_open_wire(pts)


def _sb_wire_length(edges):
    """计算 wire 总长度。"""
    return sum(_sb_edge_length(edge) for edge in edges)


def _sb_make_section(shape_a, shape_b, tolerance):
    """构造精确求交线并输出最长闭合线。"""
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer

    section = BRepAlgoAPI_Section(shape_a, shape_b, False)
    try:
        section.ComputePCurveOn1(True)
    except Exception:
        pass
    try:
        section.ComputePCurveOn2(True)
    except Exception:
        pass
    try:
        section.Approximation(False)
    except Exception:
        pass
    try:
        section.SetFuzzyValue(float(tolerance))
    except Exception:
        pass
    try:
        section.SetRunParallel(True)
    except Exception:
        pass
    section.Build()
    if not section.IsDone():
        raise RuntimeError("BRepAlgoAPI_Section 求交失败")

    section_shape = section.Shape()
    if _sb_is_null(section_shape):
        raise RuntimeError("求交结果为空")

    edges = []
    exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
    while exp.More():
        try:
            edges.append(topods.Edge(exp.Current()))
        except Exception:
            pass
        exp.Next()
    if not edges:
        raise RuntimeError("未提取到有效交线")

    chains = _sb_chain_edges(edges, max(float(tolerance) * 20.0, 1.0e-3))
    if not chains:
        raise RuntimeError("交线排序失败")
    chains.sort(key=_sb_wire_length, reverse=True)
    longest_edges = chains[0]
    return {
        "shape": section_shape,
        "edges": longest_edges,
        "wire": _sb_make_wire_from_edges(longest_edges),
        "length": _sb_wire_length(longest_edges),
    }


def _sb_surface_project_point(face, point):
    """将点投影到目标面，返回最近点与 UV 参数。"""
    from OCC.Core.BRep import BRep_Tool
    from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnSurf
    from OCC.Core.gp import gp_Pnt

    if isinstance(point, gp_Pnt):
        probe = point
    else:
        probe = gp_Pnt(float(point[0]), float(point[1]), float(point[2]))
    surface = BRep_Tool.Surface(face)
    projector = GeomAPI_ProjectPointOnSurf(probe, surface)
    if projector.NbPoints() <= 0:
        raise RuntimeError("点投影到接口面失败")
    nearest = projector.NearestPoint()
    u_val, v_val = projector.LowerDistanceParameters()
    return nearest, float(u_val), float(v_val), surface


def _sb_sanitize_uv_points(uv_points, tolerance):
    """Sanitize UV polyline points to avoid degenerate pcurve fitting input."""
    import math

    eps = max(float(tolerance) * 10.0, 1.0e-9)
    filtered = []
    for item in list(uv_points or []):
        try:
            u_val = float(item[0])
            v_val = float(item[1])
        except Exception:
            continue
        if not (math.isfinite(u_val) and math.isfinite(v_val)):
            continue
        if filtered:
            du = u_val - filtered[-1][0]
            dv = v_val - filtered[-1][1]
            if (du * du + dv * dv) <= (eps * eps):
                continue
        filtered.append((u_val, v_val))
    if len(filtered) < 2:
        raise RuntimeError("pcurve UV points are degenerate")
    du = filtered[-1][0] - filtered[0][0]
    dv = filtered[-1][1] - filtered[0][1]
    if (du * du + dv * dv) <= (eps * eps):
        # Find a point far enough from the first point as a new endpoint.
        best_idx = -1
        best_dist2 = -1.0
        for idx in range(1, len(filtered)):
            dd_u = filtered[idx][0] - filtered[0][0]
            dd_v = filtered[idx][1] - filtered[0][1]
            dist2 = dd_u * dd_u + dd_v * dd_v
            if dist2 > best_dist2:
                best_dist2 = dist2
                best_idx = idx
        if best_idx <= 0 or best_dist2 <= (eps * eps):
            raise RuntimeError("pcurve UV points collapsed to a single point")
        filtered[-1] = filtered[best_idx]
    return filtered


def _sb_build_curve2d_from_uv_points(uv_points):
    """Build a robust 2D curve from UV points with line fallback."""
    from OCC.Core.Geom2dAPI import Geom2dAPI_PointsToBSpline
    from OCC.Core.TColgp import TColgp_Array1OfPnt2d
    from OCC.Core.gp import gp_Pnt2d
    from OCC.Core.GCE2d import GCE2d_MakeSegment

    points = list(uv_points or [])
    if len(points) < 2:
        raise RuntimeError("curve2d requires at least 2 UV points")

    # For very short/near-linear cases, use a segment directly.
    if len(points) <= 2:
        start = gp_Pnt2d(float(points[0][0]), float(points[0][1]))
        end = gp_Pnt2d(float(points[-1][0]), float(points[-1][1]))
        seg = GCE2d_MakeSegment(start, end)
        if not seg.IsDone():
            raise RuntimeError("GCE2d_MakeSegment failed")
        return seg.Value()

    array = TColgp_Array1OfPnt2d(1, len(points))
    for idx, (u_val, v_val) in enumerate(points, start=1):
        array.SetValue(idx, gp_Pnt2d(float(u_val), float(v_val)))
    try:
        return Geom2dAPI_PointsToBSpline(array).Curve()
    except Exception:
        # Fall back to a simple segment to avoid OCCT BSpline fit instability.
        start = gp_Pnt2d(float(points[0][0]), float(points[0][1]))
        end = gp_Pnt2d(float(points[-1][0]), float(points[-1][1]))
        seg = GCE2d_MakeSegment(start, end)
        if not seg.IsDone():
            raise RuntimeError("curve2d fallback segment failed")
        return seg.Value()


def _sb_add_endpoint_pcurve(edge, face, tolerance):
    """为边添加基于面约束 UV 投影的 PCurve。

    使用 ShapeAnalysis_Surface.ValueOfUV 保证 UV 坐标落在面参数域内，
    避免无界投影导致 PCurve 偏离面有效区域。
    """
    from OCC.Core.BRep import BRep_Builder, BRep_Tool
    from OCC.Core.TopLoc import TopLoc_Location
    from OCC.Core.gp import gp_Pnt2d
    from OCC.Core.ShapeAnalysis import ShapeAnalysis_Surface

    surface = BRep_Tool.Surface(face)
    sa_surf = ShapeAnalysis_Surface(surface)
    sample_count = 6
    sample_points = _sb_sample_wire([edge], samples_per_edge=sample_count)[0]
    if len(sample_points) < 2:
        sample_points = list(_sb_edge_endpoints(edge))
    uv_points = []
    for pt in sample_points:
        uv = sa_surf.ValueOfUV(pt, float(tolerance))
        uv_points.append((uv.X(), uv.Y()))
    uv_points = _sb_sanitize_uv_points(uv_points, tolerance)
    curve2d = _sb_build_curve2d_from_uv_points(uv_points)
    builder = BRep_Builder()
    builder.UpdateEdge(
        edge,
        curve2d,
        surface,
        TopLoc_Location(),
        float(tolerance),
        gp_Pnt2d(*uv_points[0]),
        gp_Pnt2d(*uv_points[-1]),
    )


def _sb_update_edge_pcurve_on_face(edge, face, tolerance):
    """Attach a 2D pcurve for an existing 3D edge onto the filling face surface."""
    from OCC.Core.BRep import BRep_Builder, BRep_Tool
    from OCC.Core.TopLoc import TopLoc_Location
    from OCC.Core.gp import gp_Pnt2d

    sample_points = _sb_sample_wire([edge], samples_per_edge=6)[0]
    if len(sample_points) < 2:
        sample_points = _sb_edge_endpoints(edge)
    uv_points = []
    for point in sample_points:
        _, u_val, v_val, _ = _sb_surface_project_point(face, point)
        uv_points.append((float(u_val), float(v_val)))
    uv_points = _sb_sanitize_uv_points(uv_points, tolerance)
    curve2d = _sb_build_curve2d_from_uv_points(uv_points)
    surface = BRep_Tool.Surface(face)
    builder = BRep_Builder()
    builder.UpdateEdge(
        edge,
        curve2d,
        surface,
        TopLoc_Location(),
        float(tolerance),
        gp_Pnt2d(*uv_points[0]),
        gp_Pnt2d(*uv_points[-1]),
    )


def _sb_build_fill_face_with_shared_edges(fill_face, outer_edges, tolerance):
    """Build a patch face from the filling surface while reusing the exact boundary edges."""
    from OCC.Core.BRep import BRep_Tool
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
    from OCC.Core.BRepLib import breplib_BuildCurves3d

    edges = [edge for edge in list(outer_edges or []) if not _sb_is_null(edge)]
    if not edges:
        raise RuntimeError("shared-edge fill face builder got empty outer_edges")

    surface = BRep_Tool.Surface(fill_face)

    def _build_with_order(ordered_edges):
        wire_builder = BRepBuilderAPI_MakeWire()
        for edge in ordered_edges:
            _sb_update_edge_pcurve_on_face(edge, fill_face, tolerance)
            wire_builder.Add(edge)
        outer_wire = wire_builder.Wire()
        face_builder = BRepBuilderAPI_MakeFace(surface, outer_wire, True)
        face_builder.Build()
        if not face_builder.IsDone():
            raise RuntimeError("shared-edge fill face builder returned IsDone=False")
        patch_face = face_builder.Face()
        breplib_BuildCurves3d(patch_face)
        return patch_face

    try:
        return _build_with_order(edges)
    except Exception:
        chains = _sb_chain_edges(edges, max(float(tolerance) * 10.0, 1.0e-4))
        if not chains:
            raise
        best_chain = max(chains, key=lambda chain: (len(chain), _sb_wire_length(chain)))
        if len(best_chain) < 2 or len(best_chain) != len(edges):
            raise RuntimeError("shared-edge reorder produced incomplete chain")
        return _build_with_order(best_chain)


def _sb_surface_normal_from_uv(face, u_val, v_val, step=1.0e-4):
    """在给定 UV 处估算面法向。"""
    import numpy as np
    from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
    from OCC.Core.gp import gp_Dir

    surface = BRepAdaptor_Surface(face, True)
    u0 = max(surface.FirstUParameter(), min(surface.LastUParameter(), float(u_val)))
    v0 = max(surface.FirstVParameter(), min(surface.LastVParameter(), float(v_val)))
    du = min(float(step), max(surface.LastUParameter() - surface.FirstUParameter(), float(step)) * 0.1)
    dv = min(float(step), max(surface.LastVParameter() - surface.FirstVParameter(), float(step)) * 0.1)
    pu1 = surface.Value(min(surface.LastUParameter(), u0 + du), v0)
    pu0 = surface.Value(max(surface.FirstUParameter(), u0 - du), v0)
    pv1 = surface.Value(u0, min(surface.LastVParameter(), v0 + dv))
    pv0 = surface.Value(u0, max(surface.FirstVParameter(), v0 - dv))
    vec_u = np.asarray((pu1.X() - pu0.X(), pu1.Y() - pu0.Y(), pu1.Z() - pu0.Z()), dtype=float)
    vec_v = np.asarray((pv1.X() - pv0.X(), pv1.Y() - pv0.Y(), pv1.Z() - pv0.Z()), dtype=float)
    normal = np.cross(vec_u, vec_v)
    norm_val = float(np.linalg.norm(normal))
    if norm_val <= 1.0e-12:
        normal = np.array([0.0, 0.0, 1.0], dtype=float)
        norm_val = 1.0
    normal = normal / norm_val
    return {
        "normal_xyz": normal,
        "normal": gp_Dir(float(normal[0]), float(normal[1]), float(normal[2])),
    }


def _sb_sample_edge(edge, sample_count=16):
    """均匀采样边上的点。"""
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

    adaptor = BRepAdaptor_Curve(edge)
    first = adaptor.FirstParameter()
    last = adaptor.LastParameter()
    count = max(2, int(sample_count))
    result = []
    for idx in range(count):
        t = first + (last - first) * float(idx) / float(count - 1)
        result.append(adaptor.Value(t))
    return result


def _sb_sample_wire(edges, samples_per_edge=12):
    """按边序列采样 wire。"""
    import numpy as np

    points = []
    s_values = []
    edge_spans = []
    total_length = 0.0
    for edge in edges:
        edge_points = _sb_sample_edge(edge, sample_count=samples_per_edge)
        edge_length = max(_sb_edge_length(edge), 1.0e-9)
        edge_start = total_length
        edge_end = total_length + edge_length
        edge_spans.append({"edge": edge, "s0": edge_start, "s1": edge_end})
        total_length = edge_end
        if points:
            edge_points = edge_points[1:]
        segment_s = np.linspace(edge_start, edge_end, num=len(edge_points), endpoint=True)
        points.extend(edge_points)
        s_values.extend(segment_s.tolist())
    if points and points[0].Distance(points[-1]) <= 1.0e-9:
        points = points[:-1]
        s_values = s_values[:-1]
    return points, s_values, edge_spans, total_length


def _sb_points_stats(points):
    """计算点列的长度/高度/平面展布统计量。"""
    import numpy as np

    if not points:
        return {
            "mean_z": 0.0,
            "z_span": 0.0,
            "x_span": 0.0,
            "y_span": 0.0,
        }
    xyz = np.asarray([[pt.X(), pt.Y(), pt.Z()] for pt in points], dtype=float)
    return {
        "mean_z": float(xyz[:, 2].mean()),
        "z_span": float(xyz[:, 2].max() - xyz[:, 2].min()),
        "x_span": float(xyz[:, 0].max() - xyz[:, 0].min()),
        "y_span": float(xyz[:, 1].max() - xyz[:, 1].min()),
    }


def _sb_symmetric_point_distance(points_a, points_b, xy_only=False):
    """计算两组采样点之间的双向平均最近邻距离。"""
    import numpy as np

    if not points_a or not points_b:
        return 1.0e12
    if xy_only:
        arr_a = np.asarray([[pt.X(), pt.Y()] for pt in points_a], dtype=float)
        arr_b = np.asarray([[pt.X(), pt.Y()] for pt in points_b], dtype=float)
    else:
        arr_a = np.asarray([[pt.X(), pt.Y(), pt.Z()] for pt in points_a], dtype=float)
        arr_b = np.asarray([[pt.X(), pt.Y(), pt.Z()] for pt in points_b], dtype=float)
    distances = np.linalg.norm(arr_a[:, None, :] - arr_b[None, :, :], axis=2)
    return float(distances.min(axis=1).mean() + distances.min(axis=0).mean())


def _sb_wire_chain_score(edges, reference_points, reference_length, xy_only=False):
    """基于整条链的整体相似度对候选边界评分，而不是只看最近一点。"""
    candidate_points, _, _, _ = _sb_sample_wire(edges, samples_per_edge=10)
    candidate_length = _sb_wire_length(edges)
    reference_stats = _sb_points_stats(reference_points)
    candidate_stats = _sb_points_stats(candidate_points)
    symmetric_distance = _sb_symmetric_point_distance(
        candidate_points,
        reference_points,
        xy_only=xy_only,
    )
    length_ratio_penalty = abs(candidate_length - float(reference_length)) / max(float(reference_length), 1.0e-6)
    mean_z_penalty = abs(candidate_stats["mean_z"] - reference_stats["mean_z"])
    z_span_penalty = abs(candidate_stats["z_span"] - reference_stats["z_span"])
    extent_penalty = (
        abs(candidate_stats["x_span"] - reference_stats["x_span"])
        + abs(candidate_stats["y_span"] - reference_stats["y_span"])
    )
    score = (
        symmetric_distance
        + 2.0 * float(length_ratio_penalty)
        + 0.2 * float(mean_z_penalty)
        + 0.1 * float(z_span_penalty)
        + 0.1 * float(extent_penalty)
    )
    return score, {
        "symmetric_distance": float(symmetric_distance),
        "length_ratio_penalty": float(length_ratio_penalty),
        "mean_z_penalty": float(mean_z_penalty),
        "z_span_penalty": float(z_span_penalty),
        "extent_penalty": float(extent_penalty),
        "candidate_length": float(candidate_length),
    }


def _sb_filter_chain_edges_by_reference_band(edges, reference_points, reference_length, tolerance):
    """Filter a candidate chain by the reference Z band to drop span-wise stray edges."""
    if not edges or not reference_points:
        return []

    reference_stats = _sb_points_stats(reference_points)
    reference_mean_z = float(reference_stats["mean_z"])
    reference_z_span = float(reference_stats["z_span"])
    z_window = max(reference_z_span * 4.0, 12.0)

    filtered = []
    for edge in edges:
        try:
            midpoint = _sb_edge_midpoint(edge)
        except Exception:
            continue
        if abs(float(midpoint.Z()) - reference_mean_z) <= z_window:
            filtered.append(edge)

    if len(filtered) < 2:
        return []

    chains = _sb_chain_edges(filtered, max(float(tolerance) * 20.0, 1.0e-3))
    if not chains:
        return []

    scored = []
    for candidate_edges in chains:
        score, metrics = _sb_wire_chain_score(
            candidate_edges,
            reference_points,
            reference_length,
            xy_only=False,
        )
        scored.append(
            (
                score,
                metrics["symmetric_distance"],
                metrics["mean_z_penalty"],
                -metrics["candidate_length"],
                candidate_edges,
            )
        )
    scored.sort(key=lambda item: (item[0], item[1], item[2], item[3]))
    return scored[0][4]


def _sb_plane_frame(root_face, section_points):
    """基于 root_face 建立局部二维坐标系，并以截线主轴作为弦向。支持非平面接口面。"""
    import numpy as np
    from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
    from OCC.Core.GeomAbs import GeomAbs_Plane
    from OCC.Core.gp import gp_Pnt

    adaptor = BRepAdaptor_Surface(root_face, True)
    xyz = np.asarray([[point.X(), point.Y(), point.Z()] for point in section_points], dtype=float)
    if len(xyz) < 2:
        raise RuntimeError("截线采样点数量不足，无法建立局部坐标系")

    if adaptor.GetType() == GeomAbs_Plane:
        plane = adaptor.Plane()
        ax3 = plane.Position()
        plane_origin = ax3.Location()
        u_dir = ax3.XDirection()
        v_dir = ax3.YDirection()
        uv = []
        for point in section_points:
            dx = point.X() - plane_origin.X()
            dy = point.Y() - plane_origin.Y()
            dz = point.Z() - plane_origin.Z()
            uv.append(
                [
                    dx * u_dir.X() + dy * u_dir.Y() + dz * u_dir.Z(),
                    dx * v_dir.X() + dy * v_dir.Y() + dz * v_dir.Z(),
                ]
            )
        uv = np.asarray(uv, dtype=float)
        center = uv.mean(axis=0)
        centered = uv - center
        if len(centered) < 2:
            raise RuntimeError("截线采样点数量不足，无法建立局部坐标系")
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        major = vh[0]
        minor = np.array([-major[1], major[0]], dtype=float)
        origin_xyz = np.asarray(
            (
                plane_origin.X() + center[0] * u_dir.X() + center[1] * v_dir.X(),
                plane_origin.Y() + center[0] * u_dir.Y() + center[1] * v_dir.Y(),
                plane_origin.Z() + center[0] * u_dir.Z() + center[1] * v_dir.Z(),
            ),
            dtype=float,
        )
        axis_x = np.asarray(
            (
                major[0] * u_dir.X() + major[1] * v_dir.X(),
                major[0] * u_dir.Y() + major[1] * v_dir.Y(),
                major[0] * u_dir.Z() + major[1] * v_dir.Z(),
            ),
            dtype=float,
        )
        axis_y = np.asarray(
            (
                minor[0] * u_dir.X() + minor[1] * v_dir.X(),
                minor[0] * u_dir.Y() + minor[1] * v_dir.Y(),
                minor[0] * u_dir.Z() + minor[1] * v_dir.Z(),
            ),
            dtype=float,
        )
        origin_point = gp_Pnt(float(origin_xyz[0]), float(origin_xyz[1]), float(origin_xyz[2]))
        normal = ax3.Direction()
        normal_xyz = np.asarray((normal.X(), normal.Y(), normal.Z()), dtype=float)
        return {
            "origin": origin_point,
            "origin_xyz": origin_xyz,
            "axis_x": axis_x / max(float(np.linalg.norm(axis_x)), 1.0e-12),
            "axis_y": axis_y / max(float(np.linalg.norm(axis_y)), 1.0e-12),
            "normal": normal,
            "normal_xyz": normal_xyz / max(float(np.linalg.norm(normal_xyz)), 1.0e-12),
            "root_face": root_face,
            "frame_mode": "plane",
        }

    center_point = xyz.mean(axis=0)
    origin_point, u_val, v_val, _ = _sb_surface_project_point(root_face, center_point)
    normal_info = _sb_surface_normal_from_uv(root_face, u_val, v_val)
    origin_xyz = np.asarray((origin_point.X(), origin_point.Y(), origin_point.Z()), dtype=float)
    centered = xyz - origin_xyz
    normal_xyz = normal_info["normal_xyz"]
    tangent_points = centered - np.outer(centered.dot(normal_xyz), normal_xyz)
    if len(centered) < 2:
        raise RuntimeError("截线采样点数量不足，无法建立局部坐标系")
    _, _, vh = np.linalg.svd(tangent_points, full_matrices=False)
    axis_x = np.asarray(vh[0], dtype=float)
    axis_x = axis_x - normal_xyz * float(np.dot(axis_x, normal_xyz))
    axis_x_norm = float(np.linalg.norm(axis_x))
    if axis_x_norm <= 1.0e-12:
        axis_x = tangent_points[0]
        axis_x = axis_x - normal_xyz * float(np.dot(axis_x, normal_xyz))
        axis_x_norm = max(float(np.linalg.norm(axis_x)), 1.0)
    axis_x = axis_x / axis_x_norm
    axis_y = np.cross(normal_xyz, axis_x)
    axis_y = axis_y / max(float(np.linalg.norm(axis_y)), 1.0e-12)
    return {
        "origin": origin_point,
        "origin_xyz": origin_xyz,
        "axis_x": axis_x,
        "axis_y": axis_y,
        "normal": normal_info["normal"],
        "normal_xyz": normal_xyz,
        "root_face": root_face,
        "surface_uv": (u_val, v_val),
        "frame_mode": "surface",
    }


def _sb_reframe_from_chord(frame, le_point, te_point):
    """Use the section LE->TE direction as the local chord axis."""
    import numpy as np

    chord_xyz = np.asarray(
        (
            float(te_point.X() - le_point.X()),
            float(te_point.Y() - le_point.Y()),
            float(te_point.Z() - le_point.Z()),
        ),
        dtype=float,
    )
    normal_xyz = np.asarray(frame["normal_xyz"], dtype=float)
    chord_xyz = chord_xyz - normal_xyz * float(np.dot(chord_xyz, normal_xyz))
    chord_norm = float(np.linalg.norm(chord_xyz))
    if chord_norm <= 1.0e-9:
        return frame
    axis_x = chord_xyz / chord_norm
    axis_y = np.cross(normal_xyz, axis_x)
    axis_y_norm = float(np.linalg.norm(axis_y))
    if axis_y_norm <= 1.0e-9:
        return frame
    reframed = dict(frame)
    reframed["axis_x"] = axis_x
    reframed["axis_y"] = axis_y / axis_y_norm
    reframed["frame_mode"] = f"{frame.get('frame_mode', 'surface')}_chord"
    return reframed


def _sb_section_segments(section_points, frame):
    """Detect LE/TE on the true section first, then refine the frame by chord axis."""
    initial_segments = _sb_segment_loop(section_points, frame)
    refined_frame = _sb_reframe_from_chord(
        frame,
        initial_segments["feature_points"]["LE"],
        initial_segments["feature_points"]["TE"],
    )
    if refined_frame is frame:
        return frame, initial_segments
    refined_segments = _sb_segment_loop(section_points, refined_frame)
    return refined_frame, refined_segments


def _sb_project_points_to_frame(points, frame):
    """将三维点投影到局部弦向平面。"""
    import numpy as np

    origin_xyz = np.asarray(frame["origin_xyz"], dtype=float)
    axis_x = np.asarray(frame["axis_x"], dtype=float)
    axis_y = np.asarray(frame["axis_y"], dtype=float)
    coords = []
    for point in points:
        vec = np.asarray((point.X(), point.Y(), point.Z()), dtype=float) - origin_xyz
        coords.append([float(np.dot(vec, axis_x)), float(np.dot(vec, axis_y))])
    return np.asarray(coords, dtype=float)


def _sb_discrete_curvature(points_2d):
    """离散曲率估计。"""
    import math
    import numpy as np

    count = len(points_2d)
    values = np.zeros(count, dtype=float)
    if count < 3:
        return values
    for idx in range(count):
        prev_pt = points_2d[(idx - 1) % count]
        curr_pt = points_2d[idx]
        next_pt = points_2d[(idx + 1) % count]
        v1 = prev_pt - curr_pt
        v2 = next_pt - curr_pt
        l1 = float(np.linalg.norm(v1))
        l2 = float(np.linalg.norm(v2))
        if l1 <= 1.0e-9 or l2 <= 1.0e-9:
            continue
        cos_theta = float(np.dot(v1, v2) / (l1 * l2))
        cos_theta = max(-1.0, min(1.0, cos_theta))
        angle = math.acos(cos_theta)
        values[idx] = angle / max(0.5 * (l1 + l2), 1.0e-9)
    return values


def _sb_peak_index(x_values, curvature, prefer_min=True, window=6):
    """在极值附近寻找曲率峰值。"""
    import numpy as np

    count = len(x_values)
    raw = int(np.argmin(x_values) if prefer_min else np.argmax(x_values))
    candidates = [((raw + delta) % count) for delta in range(-window, window + 1)]
    candidates.sort(key=lambda idx: curvature[idx], reverse=True)
    return candidates[0] if candidates else raw


def _sb_signed_area(points_2d):
    """计算闭合二维点列的有向面积。"""
    area = 0.0
    count = len(points_2d)
    for idx in range(count):
        p0 = points_2d[idx]
        p1 = points_2d[(idx + 1) % count]
        area += p0[0] * p1[1] - p1[0] * p0[1]
    return 0.5 * area


def _sb_cyclic_slice(items, start_idx, end_idx):
    """从闭合点列中按循环方式截取一段。"""
    if not items:
        return []
    count = len(items)
    start = start_idx % count
    end = end_idx % count
    if start <= end:
        return list(items[start : end + 1])
    return list(items[start:]) + list(items[: end + 1])


def _sb_segment_loop(points_3d, frame, orientation_sign=None, feature_points=None):
    """将闭合边界分割为 PS / SS / LE / TE 四段。"""
    import numpy as np

    min_points = 4 if feature_points else 12
    if len(points_3d) < min_points:
        raise RuntimeError("边界采样点数量不足，无法执行四分段")

    points = list(points_3d)
    points_2d = _sb_project_points_to_frame(points, frame)
    sign = 1.0 if _sb_signed_area(points_2d) >= 0.0 else -1.0
    if orientation_sign is not None and sign != orientation_sign:
        points = list(reversed(points))
        points_2d = _sb_project_points_to_frame(points, frame)
        sign = 1.0 if _sb_signed_area(points_2d) >= 0.0 else -1.0

    x_values = points_2d[:, 0]
    curvatures = _sb_discrete_curvature(points_2d)
    if feature_points and len(points) < 12:
        peak_window = max(1, len(points) // 6)
        band_window = max(1, len(points) // 6)
    else:
        peak_window = max(3, len(points) // 30)
        band_window = max(3, len(points) // 24)
    if feature_points:
        le_idx = min(range(len(points)), key=lambda idx: points[idx].Distance(feature_points["LE"]))
        te_idx = min(range(len(points)), key=lambda idx: points[idx].Distance(feature_points["TE"]))
    else:
        le_idx = _sb_peak_index(x_values, curvatures, prefer_min=True, window=peak_window)
        te_idx = _sb_peak_index(x_values, curvatures, prefer_min=False, window=peak_window)

    le_start = (le_idx - band_window) % len(points)
    le_end = (le_idx + band_window) % len(points)
    te_start = (te_idx - band_window) % len(points)
    te_end = (te_idx + band_window) % len(points)

    seg_le = _sb_cyclic_slice(points, le_start, le_end)
    seg_te = _sb_cyclic_slice(points, te_start, te_end)
    seg_a = _sb_cyclic_slice(points, le_end, te_start)
    seg_b = _sb_cyclic_slice(points, te_end, le_start)

    if len(seg_a) < 2 or len(seg_b) < 2:
        raise RuntimeError("PS/SS 分段失败，边界索引过于接近")

    seg_a_2d = _sb_project_points_to_frame(seg_a, frame)
    seg_b_2d = _sb_project_points_to_frame(seg_b, frame)
    if float(seg_a_2d[:, 1].mean()) >= float(seg_b_2d[:, 1].mean()):
        ss_points = seg_a
        ps_points = seg_b
    else:
        ss_points = seg_b
        ps_points = seg_a

    def _segment_payload(name, pts):
        array = np.asarray(
            [[pt.X(), pt.Y(), pt.Z()] for pt in pts],
            dtype=float,
        )
        edge = _sb_make_bspline_edge(pts)
        return {
            "name": name,
            "edges": [edge] if edge is not None else [],
            "edge_faces": {},
            "points": pts,
            "points_array": array,
        }

    return {
        "orientation_sign": sign,
        "segments": {
            "LE": _segment_payload("LE", seg_le),
            "SS": _segment_payload("SS", ss_points),
            "TE": _segment_payload("TE", seg_te),
            "PS": _segment_payload("PS", ps_points),
        },
        "feature_points": dict(feature_points) if feature_points else {
            "LE": points[le_idx],
            "TE": points[te_idx],
        },
    }


def _sb_reverse_edge_chain(edges):
    """反转有序边链，并保持端点连接方向一致。"""
    return [_sb_oriented_edge(edge, reverse=True) for edge in reversed(list(edges))]


def _sb_chain_points_from_edges(edges):
    """从有序边链重建顶点点列。"""
    if not edges:
        return []
    points = []
    for idx, edge in enumerate(edges):
        start_point, end_point = _sb_edge_endpoints(edge)
        if idx == 0:
            points.append(start_point)
            points.append(end_point)
            continue
        if points[-1].Distance(start_point) > 1.0e-6 and points[-1].Distance(end_point) < points[-1].Distance(start_point):
            start_point, end_point = end_point, start_point
        if points[-1].Distance(start_point) > 1.0e-6:
            points.append(start_point)
        if points[-1].Distance(end_point) > 1.0e-9:
            points.append(end_point)
    return points


def _sb_segment_boundary_edges(boundary_info, frame, feature_points=None, orientation_sign=None):
    """按实际裁剪边界上的真实 edge 链执行 PS / SS / LE / TE 四分段。"""
    import numpy as np

    edges = list(boundary_info.get("edges") or [])
    if len(edges) < 4:
        return _sb_segment_loop(
            boundary_info.get("points") or _sb_chain_points_from_edges(edges),
            frame,
            orientation_sign=orientation_sign,
            feature_points=feature_points,
        )

    edge_faces = dict(boundary_info.get("edge_faces") or {})

    def _edge_midpoints(payload_edges):
        return [_sb_edge_midpoint(edge) for edge in payload_edges]

    mid_points = _edge_midpoints(edges)
    points_2d = _sb_project_points_to_frame(mid_points, frame)
    sign = 1.0 if _sb_signed_area(points_2d) >= 0.0 else -1.0
    if orientation_sign is not None and sign != orientation_sign:
        edges = _sb_reverse_edge_chain(edges)
        mid_points = _edge_midpoints(edges)
        points_2d = _sb_project_points_to_frame(mid_points, frame)
        sign = 1.0 if _sb_signed_area(points_2d) >= 0.0 else -1.0

    if feature_points:
        le_idx = min(range(len(mid_points)), key=lambda idx: mid_points[idx].Distance(feature_points["LE"]))
        te_idx = min(range(len(mid_points)), key=lambda idx: mid_points[idx].Distance(feature_points["TE"]))
    else:
        x_values = points_2d[:, 0]
        curvatures = _sb_discrete_curvature(points_2d)
        peak_window = max(2, len(edges) // 24)
        le_idx = _sb_peak_index(x_values, curvatures, prefer_min=True, window=peak_window)
        te_idx = _sb_peak_index(x_values, curvatures, prefer_min=False, window=peak_window)

    band_window = max(1, len(edges) // 24) if len(edges) > 8 else 0
    le_start = (le_idx - band_window) % len(edges)
    le_end = (le_idx + band_window) % len(edges)
    te_start = (te_idx - band_window) % len(edges)
    te_end = (te_idx + band_window) % len(edges)

    seg_le_edges = _sb_cyclic_slice(edges, le_start, le_end)
    seg_te_edges = _sb_cyclic_slice(edges, te_start, te_end)
    # PS/SS 段：从 LE 段结束的下一条边到 TE 段开始的前一条边（不含 LE/TE 自身边）
    seg_a_start = (le_end + 1) % len(edges)
    seg_a_end = (te_start - 1) % len(edges)
    seg_b_start = (te_end + 1) % len(edges)
    seg_b_end = (le_start - 1) % len(edges)
    seg_a_edges = _sb_cyclic_slice(edges, seg_a_start, seg_a_end) if seg_a_start != te_start else []
    seg_b_edges = _sb_cyclic_slice(edges, seg_b_start, seg_b_end) if seg_b_start != le_start else []
    if len(seg_a_edges) < 1 or len(seg_b_edges) < 1:
        raise RuntimeError("真实边界四分段失败，PS/SS edge 数量不足")

    # ── 诊断日志 ──
    import warnings as _seg_warn
    _seg_warn.warn(
        f"[DIAG-SEGM] n_edges={len(edges)}, le_idx={le_idx}, te_idx={te_idx}, band_window={band_window}, "
        f"seg_le={len(seg_le_edges)}, seg_te={len(seg_te_edges)}, seg_a={len(seg_a_edges)}, seg_b={len(seg_b_edges)}, "
        f"le_mid=({mid_points[le_idx].X():.4f},{mid_points[le_idx].Y():.4f},{mid_points[le_idx].Z():.4f}), "
        f"te_mid=({mid_points[te_idx].X():.4f},{mid_points[te_idx].Y():.4f},{mid_points[te_idx].Z():.4f}), "
        f"orientation_sign={sign}"
    )

    seg_a_mid_2d = _sb_project_points_to_frame(_edge_midpoints(seg_a_edges), frame)
    seg_b_mid_2d = _sb_project_points_to_frame(_edge_midpoints(seg_b_edges), frame)
    if float(seg_a_mid_2d[:, 1].mean()) >= float(seg_b_mid_2d[:, 1].mean()):
        ss_edges = seg_a_edges
        ps_edges = seg_b_edges
    else:
        ss_edges = seg_b_edges
        ps_edges = seg_a_edges

    _seg_warn.warn(
        f"[DIAG-SEGM] PS/SS assigned: seg_a_y_mean={float(seg_a_mid_2d[:, 1].mean()):.4f}, "
        f"seg_b_y_mean={float(seg_b_mid_2d[:, 1].mean()):.4f}, "
        f"seg_a=SS seg_b=PS" if float(seg_a_mid_2d[:, 1].mean()) >= float(seg_b_mid_2d[:, 1].mean()) else
        f"[DIAG-SEGM] PS/SS assigned: seg_a_y_mean={float(seg_a_mid_2d[:, 1].mean()):.4f}, "
        f"seg_b_y_mean={float(seg_b_mid_2d[:, 1].mean()):.4f}, "
        f"seg_a=PS seg_b=SS"
    )

    def _payload(name, payload_edges):
        payload_points, _, _, _ = _sb_sample_wire(payload_edges, samples_per_edge=14)
        if len(payload_points) < 2:
            payload_points = _sb_chain_points_from_edges(payload_edges)
        return {
            "name": name,
            "edges": payload_edges,
            "edge_faces": {
                _sb_shape_hash(edge): edge_faces.get(_sb_shape_hash(edge))
                for edge in payload_edges
            },
            "points": payload_points,
            "points_array": np.asarray(
                [[pt.X(), pt.Y(), pt.Z()] for pt in payload_points],
                dtype=float,
            ),
        }

    feature_payload = {}
    if feature_points:
        feature_payload = dict(feature_points)
    else:
        feature_payload = {
            "LE": mid_points[le_idx],
            "TE": mid_points[te_idx],
        }

    return {
        "orientation_sign": sign,
        "segments": {
            "LE": _payload("LE", seg_le_edges),
            "SS": _payload("SS", ss_edges),
            "TE": _payload("TE", seg_te_edges),
            "PS": _payload("PS", ps_edges),
        },
        "feature_points": feature_payload,
    }


def _sb_variable_offset_distances(section_points, frame, base_radius):
    """基于局部曲率生成变距离偏移值。"""
    import numpy as np

    points_2d = _sb_project_points_to_frame(section_points, frame)
    curvature = _sb_discrete_curvature(points_2d)
    if float(curvature.max()) <= 1.0e-9:
        return [float(base_radius)] * len(section_points)

    curv_norm = curvature / max(float(curvature.max()), 1.0e-9)
    x_values = points_2d[:, 0]
    x_center = 0.5 * (float(x_values.min()) + float(x_values.max()))
    x_range = max(float(x_values.max()) - float(x_values.min()), 1.0e-9)
    chord_weight = np.abs(x_values - x_center) / (0.5 * x_range)
    shrink = 1.0 / (1.0 + 1.4 * curv_norm + 0.6 * chord_weight)
    distances = float(base_radius) * (0.55 + 0.45 * shrink)
    min_val = max(float(base_radius) * 0.25, 5.0e-4)
    max_val = max(float(base_radius) * 1.05, min_val)
    distances = np.clip(distances, min_val, max_val)
    return distances.tolist()


def _sb_offset_closed_polyline(points_2d, distances):
    """对闭合二维折线执行变距离偏移。"""
    import numpy as np

    count = len(points_2d)
    sign = 1.0 if _sb_signed_area(points_2d) >= 0.0 else -1.0
    result = []
    for idx in range(count):
        prev_pt = points_2d[(idx - 1) % count]
        curr_pt = points_2d[idx]
        next_pt = points_2d[(idx + 1) % count]
        v_prev = curr_pt - prev_pt
        v_next = next_pt - curr_pt
        if float(np.linalg.norm(v_prev)) <= 1.0e-9 or float(np.linalg.norm(v_next)) <= 1.0e-9:
            normal = np.array([0.0, 0.0], dtype=float)
        else:
            v_prev = v_prev / float(np.linalg.norm(v_prev))
            v_next = v_next / float(np.linalg.norm(v_next))
            if sign > 0:
                n_prev = np.array([v_prev[1], -v_prev[0]], dtype=float)
                n_next = np.array([v_next[1], -v_next[0]], dtype=float)
            else:
                n_prev = np.array([-v_prev[1], v_prev[0]], dtype=float)
                n_next = np.array([-v_next[1], v_next[0]], dtype=float)
            normal = n_prev + n_next
            norm_val = float(np.linalg.norm(normal))
            if norm_val <= 1.0e-9:
                normal = n_prev
            else:
                normal = normal / norm_val
        result.append(curr_pt + normal * float(distances[idx]))
    return np.asarray(result, dtype=float)


def _sb_local_uv_to_point(local_xy, frame):
    """局部弦向坐标转三维点。"""
    import numpy as np
    from OCC.Core.gp import gp_Pnt

    origin_xyz = frame["origin_xyz"]
    axis_x = frame["axis_x"]
    axis_y = frame["axis_y"]
    points = []
    for x_val, y_val in local_xy:
        point_xyz = (
            np.asarray(origin_xyz, dtype=float)
            + np.asarray(axis_x, dtype=float) * float(x_val)
            + np.asarray(axis_y, dtype=float) * float(y_val)
        )
        points.append(
            gp_Pnt(
                float(point_xyz[0]),
                float(point_xyz[1]),
                float(point_xyz[2]),
            )
        )
    return points


def _sb_project_wire_to_shell(wire, shell):
    """沿全局 -Z 将 wire 投影到 blade shell，并按整体相似度选择最合理的 footprint。"""
    from OCC.Core.BRepProj import BRepProj_Projection
    from OCC.Core.gp import gp_Dir

    projector = BRepProj_Projection(wire, shell, gp_Dir(0.0, 0.0, -1.0))
    wires = []
    while projector.More():
        try:
            wires.append(topods.Wire(projector.Current()))
        except Exception:
            pass
        projector.Next()
    if not wires:
        raise RuntimeError("沿展向投影 blade footprint 失败")
    reference_edges = _sb_wire_edges(wire)
    reference_points, _, _, _ = _sb_sample_wire(reference_edges, samples_per_edge=10)
    reference_length = _sb_wire_length(reference_edges)
    scored_wires = []
    for candidate in wires:
        candidate_edges = _sb_wire_edges(candidate)
        if not candidate_edges:
            continue
        score, metrics = _sb_wire_chain_score(
            candidate_edges,
            reference_points,
            reference_length,
            xy_only=True,
        )
        scored_wires.append((score, metrics["symmetric_distance"], metrics["mean_z_penalty"], -metrics["candidate_length"], candidate))
    if not scored_wires:
        raise RuntimeError("blade footprint 投影候选为空")
    scored_wires.sort(key=lambda item: (item[0], item[1], item[2], item[3]))
    return scored_wires[0][4]


def _sb_project_wire_to_face(wire, face, direction):
    """沿指定方向将 wire 投影到目标 face。"""
    from OCC.Core.BRepProj import BRepProj_Projection
    from OCC.Core.gp import gp_Dir

    if hasattr(direction, "X"):
        proj_dir = gp_Dir(float(direction.X()), float(direction.Y()), float(direction.Z()))
    else:
        proj_dir = gp_Dir(float(direction[0]), float(direction[1]), float(direction[2]))
    projector = BRepProj_Projection(wire, face, proj_dir)
    wires = []
    while projector.More():
        try:
            wires.append(topods.Wire(projector.Current()))
        except Exception:
            pass
        projector.Next()
    if not wires:
        raise RuntimeError("沿接口法向投影 root footprint 失败")
    wires.sort(key=lambda item: _sb_wire_length(_sb_wire_edges(item)), reverse=True)
    return wires[0]


def _sb_wire_edges(wire, keep_all_chains=False):
    """提取 wire 中的边。"""
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer

    edges = []
    exp = TopExp_Explorer(wire, TopAbs_EDGE)
    while exp.More():
        try:
            edges.append(topods.Edge(exp.Current()))
        except Exception:
            pass
        exp.Next()
    if not edges:
        return []
    chains = _sb_chain_edges(edges, 1.0e-5)
    if keep_all_chains:
        chains.sort(key=_sb_wire_length, reverse=True)
        merged = []
        for chain in chains:
            merged.extend(chain)
        return merged
    chains.sort(key=_sb_wire_length, reverse=True)
    return chains[0]


def _sb_find_nearest_face(point, faces):
    """根据点到面的距离匹配支撑面。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape

    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    best_face = None
    best_dist = None
    for face in faces:
        try:
            dist = BRepExtrema_DistShapeShape(vertex, face)
            dist.Perform()
            if not dist.IsDone():
                continue
            value = float(dist.Value())
            if best_dist is None or value < best_dist:
                best_dist = value
                best_face = face
        except Exception:
            continue
    return best_face


def _sb_match_edge_support_faces(edge, base_faces, tolerance=1.0e-4):
    """Match split edge to support faces; cross-face edges return both sides."""
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape

    if not base_faces:
        return []
    try:
        start_point, end_point = _sb_edge_endpoints(edge)
        mid_point = _sb_edge_midpoint(edge)
    except Exception:
        return []

    face_start = _sb_find_nearest_face(start_point, base_faces)
    face_end = _sb_find_nearest_face(end_point, base_faces)
    face_mid = _sb_find_nearest_face(mid_point, base_faces)

    candidates = []
    seen = set()
    for face in (face_start, face_end, face_mid):
        if face is None:
            continue
        h = _sb_shape_hash(face)
        if h in seen:
            continue
        seen.add(h)
        candidates.append(face)
    if not candidates:
        return []

    scored = []
    for face in candidates:
        dist_val = 1.0e12
        try:
            dist = BRepExtrema_DistShapeShape(edge, face)
            dist.Perform()
            if dist.IsDone():
                dist_val = float(dist.Value())
        except Exception:
            pass
        scored.append((dist_val, face))
    scored.sort(key=lambda item: item[0])

    min_dist = float(scored[0][0]) if scored else 1.0e12
    # Keep matching narrow to avoid adding one cutter edge onto unrelated blade faces.
    dist_band = max(float(tolerance) * 200.0, 2.0e-2)
    near_faces = [face for dist_val, face in scored if dist_val <= (min_dist + dist_band)]

    dist_gate = max(float(tolerance) * 20.0, 5.0e-4)
    if face_start is not None and face_end is not None and _sb_shape_hash(face_start) != _sb_shape_hash(face_end):
        result = [face_start, face_end]
        if face_mid is not None and all(_sb_shape_hash(face_mid) != _sb_shape_hash(face) for face in result):
            # Add midpoint face only when it is geometrically close enough.
            for dist_val, face in scored:
                if _sb_shape_hash(face) == _sb_shape_hash(face_mid):
                    if dist_val <= dist_gate * 2.0:
                        result.append(face_mid)
                    break
        return result

    # Non-cross case: prefer midpoint if available.
    if face_mid is not None:
        mid_dist = None
        for dist_val, face in scored:
            if _sb_shape_hash(face) == _sb_shape_hash(face_mid):
                mid_dist = float(dist_val)
                break
        if mid_dist is None or mid_dist <= dist_gate * 6.0:
            return [face_mid]
        return [scored[0][1]]

    strong_faces = [face for dist_val, face in scored if dist_val <= dist_gate]
    if strong_faces:
        return [strong_faces[0]]

    if face_start is not None and face_end is not None:
        if _sb_shape_hash(face_start) == _sb_shape_hash(face_end):
            return [face_start]
        # Cross-face fallback: use closest candidate only.
        return [scored[0][1]]
    if face_start is not None:
        return near_faces or [face_start]
    if face_end is not None:
        return near_faces or [face_end]
    return near_faces or ([scored[0][1]] if scored else [])


def _sb_match_edge_support_face_strict(edge, base_faces):
    """Strict matcher used by stable interfaces (e.g. Shroud): cross-face edges are rejected."""
    try:
        start_point, end_point = _sb_edge_endpoints(edge)
        face_start = _sb_find_nearest_face(start_point, base_faces)
        face_end = _sb_find_nearest_face(end_point, base_faces)
        if face_start is not None and face_end is not None:
            if _sb_shape_hash(face_start) == _sb_shape_hash(face_end):
                return face_start
            return None
        if face_start is not None and face_end is None:
            return face_start
        if face_end is not None and face_start is None:
            return face_end
    except Exception:
        pass
    return None


def _sb_match_edge_support_face(edge, base_faces, tolerance=1.0e-4):
    """Compatibility wrapper: return the first matched support face."""
    faces = _sb_match_edge_support_faces(edge, base_faces, tolerance=tolerance)
    return faces[0] if faces else None


def _sb_trim_root_faces(root_shape, preparations, tolerance):
    """将 root/shroud 接口面替换为带孔面片。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace

    shell_faces = _sb_extract_faces(root_shape)
    selected_faces = []
    new_face_by_interface = {}
    replaced = set()

    for prep in preparations:
        root_face = prep["root_face"]
        root_wire = prep["root_offset_wire"]
        maker = BRepBuilderAPI_MakeFace(root_face)
        maker.Add(topods.Wire(root_wire))
        new_face = maker.Face()
        new_face_by_interface[prep["interface_id"]] = new_face
        replaced.add(_sb_shape_hash(root_face))

    for face in shell_faces:
        if _sb_shape_hash(face) in replaced:
            continue
        selected_faces.append(face)
    selected_faces.extend(new_face_by_interface.values())

    compound = _sb_build_compound(selected_faces)
    boundary_infos = {}
    for prep in preparations:
        boundary_infos[prep["interface_id"]] = _sb_extract_primary_boundary(
            compound,
            prep["root_offset_wire"],
            tolerance,
        )
    return selected_faces, new_face_by_interface, boundary_infos


def _sb_collect_edge_face_map(shape):
    """收集 edge -> adjacent faces 映射。"""
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE

    data_map = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp_MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, data_map)
    result = {}
    for idx in range(1, _sb_indexed_map_extent(data_map) + 1):
        edge = topods.Edge(data_map.FindKey(idx))
        face_list = data_map.FindFromIndex(idx)
        faces = []
        it = TopTools_ListIteratorOfListOfShape(face_list)
        while it.More():
            try:
                faces.append(topods.Face(it.Value()))
            except Exception:
                pass
            it.Next()
        result[_sb_shape_hash(edge)] = {"edge": edge, "faces": faces}
    return result


def _sb_split_cross_face_edge(edge, face_start, face_end, base_faces, tolerance):
    """将跨面 footprint 边在两面共享边界处分拆为子边。

    返回 [(sub_edge, target_face), ...] 列表。
    如果无法分拆则回退为 [(edge, face_start), (edge, face_end)]。
    """
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer

    hash_start = _sb_shape_hash(face_start)
    hash_end = _sb_shape_hash(face_end)

    # 找到两面之间的共享边界边
    edges_a = {}
    exp = TopExp_Explorer(face_start, TopAbs_EDGE)
    while exp.More():
        e = topods.Edge(exp.Current())
        edges_a[_sb_shape_hash(e)] = e
        exp.Next()

    shared_edge = None
    exp = TopExp_Explorer(face_end, TopAbs_EDGE)
    while exp.More():
        e = topods.Edge(exp.Current())
        if _sb_shape_hash(e) in edges_a:
            shared_edge = edges_a[_sb_shape_hash(e)]
            break
        exp.Next()

    if shared_edge is None:
        return [(edge, face_start), (edge, face_end)]

    # 在共享边上找到距离跨面边最近的点
    try:
        dist = BRepExtrema_DistShapeShape(edge, shared_edge)
        dist.Perform()
        if not dist.IsDone() or dist.NbSolution() < 1:
            return [(edge, face_start), (edge, face_end)]
        split_point = dist.PointOnShape2(1)
    except Exception:
        return [(edge, face_start), (edge, face_end)]

    # 取 footprint 边的两个端点
    try:
        pt_a, pt_b = _sb_edge_endpoints(edge)
    except Exception:
        return [(edge, face_start), (edge, face_end)]

    # 判断哪端属于哪面
    dist_a_start = pt_a.Distance(split_point)
    dist_b_start = pt_b.Distance(split_point)
    if dist_a_start < max(tolerance * 10, 1e-6) or dist_b_start < max(tolerance * 10, 1e-6):
        # 一端已在边界上，不需分割
        return [(edge, face_start), (edge, face_end)]

    # 创建两条子边：pt_a→split_point, split_point→pt_b
    result = []
    try:
        sub_a = BRepBuilderAPI_MakeEdge(pt_a, split_point)
        if sub_a.IsDone():
            result.append((sub_a.Edge(), face_start))
    except Exception:
        pass
    try:
        sub_b = BRepBuilderAPI_MakeEdge(split_point, pt_b)
        if sub_b.IsDone():
            result.append((sub_b.Edge(), face_end))
    except Exception:
        pass

    if len(result) < 2:
        return [(edge, face_start), (edge, face_end)]
    return result


def _sb_extend_chain_to_boundary(face, chain_endpoints, base_faces, tolerance, shared_edge_map, logger=None):
    """为面上的 footprint 链端点生成延伸子边到面边界。

    chain_endpoints: [gp_Pnt, ...]  — chain 的首尾端点
    返回 [extension_edge, ...] 列表。
    """
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeVertex
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer

    # 收集该面所有边界边
    boundary_edges = []
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        boundary_edges.append(topods.Edge(exp.Current()))
        exp.Next()

    result = []
    for ep in chain_endpoints:
        # 找该端点最近的边界边，投影得到延伸终点
        best_dist = None
        best_point = None
        vertex = BRepBuilderAPI_MakeVertex(ep).Vertex()
        for be in boundary_edges:
            try:
                dist = BRepExtrema_DistShapeShape(vertex, be)
                dist.Perform()
                if dist.IsDone() and dist.NbSolution() >= 1:
                    d = float(dist.Value())
                    if best_dist is None or d < best_dist:
                        best_dist = d
                        best_point = dist.PointOnShape2(1)
            except Exception:
                continue
        if best_point is None:
            continue
        if ep.Distance(best_point) < max(tolerance * 5, 1e-6):
            continue  # 已经在边界上
        try:
            ext_edge = BRepBuilderAPI_MakeEdge(ep, best_point)
            if ext_edge.IsDone():
                result.append(ext_edge.Edge())
        except Exception:
            continue
    return result


def _sb_split_blade_faces(blade_shell, preparations, tolerance, logger=None):
    """用多个 blade footprint 同时分割 blade shell，并保留中间叶身片体。"""
    from OCC.Core.BRepFeat import BRepFeat_SplitShape
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape

    base_faces = _sb_extract_faces(blade_shell)
    splitter = BRepFeat_SplitShape(blade_shell)
    projected_edges = []
    skipped_edges = 0
    face_centers = {_sb_shape_hash(face): _sb_face_center(face) for face in base_faces}
    prep_face_edge_counts = {
        prep["interface_id"]: {_sb_shape_hash(face): 0 for face in base_faces}
        for prep in preparations
    }

    for prep in preparations:
        split_wire = prep.get("blade_split_wire") or prep["blade_projected_wire"]
        edges = _sb_wire_edges(split_wire, keep_all_chains=True)
        prep["blade_projected_edges"] = edges
        prep["blade_split_edges"] = edges
        projected_edges.extend(edges)
        for edge in edges:
            support_faces = _sb_match_edge_support_faces(edge, base_faces, tolerance=tolerance)
            if not support_faces:
                skipped_edges += 1
                continue
            # 如果检测到跨面边，只分配到中点所在的面（不分配到两个面）
            if len(support_faces) > 1:
                mid = _sb_edge_midpoint(edge)
                mid_face = _sb_find_nearest_face(mid, base_faces)
                if mid_face is not None:
                    support_faces = [mid_face]
            added = False
            face_hashes = set()
            for support_face in support_faces:
                face_hash = _sb_shape_hash(support_face)
                if face_hash in face_hashes:
                    continue
                face_hashes.add(face_hash)
                try:
                    splitter.Add(edge, support_face)
                    added = True
                    prep_face_edge_counts.setdefault(prep["interface_id"], {}).setdefault(face_hash, 0)
                    prep_face_edge_counts[prep["interface_id"]][face_hash] += 1
                except Exception:
                    continue
            if not added:
                skipped_edges += 1

    if logger and skipped_edges > 0:
        _sb_log(logger, f"blade split: skipped {skipped_edges} unmatched cutter edges")
    if logger:
        for prep in preparations:
            payload = prep_face_edge_counts.get(prep["interface_id"], {})
            items = []
            for face_hash, count in payload.items():
                center = face_centers.get(face_hash)
                z_text = f"{float(center.Z()):.3f}" if center is not None else "n/a"
                items.append(f"{count}@z{z_text}")
            _sb_log(
                logger,
                f"{prep.get('interface_label', prep['interface_id'])}: splitter edge assignment per base-face = "
                + ", ".join(items),
            )
    splitter.Build()
    if not splitter.IsDone():
        raise RuntimeError("blade shell SplitShape 失败")

    # -- 二次拆分：检测未被切开的面，用 PCurve 辅助重试 --
    _unsplit_face_hashes = set()
    from OCC.Core.TopTools import TopTools_ListIteratorOfListOfShape
    for bf in base_faces:
        _mod_count = 0
        try:
            it = TopTools_ListIteratorOfListOfShape(splitter.Modified(bf))
            while it.More():
                _mod_count += 1
                it.Next()
        except Exception:
            pass
        if _mod_count <= 1:
            _unsplit_face_hashes.add(_sb_shape_hash(bf))
    if _unsplit_face_hashes:
        _sb_log(logger, f"blade split: {len(_unsplit_face_hashes)} unsplit faces detected, "
                f"retrying with PCurve assistance")
        # 重建 splitter，仅在未拆开面的边上附加 PCurve
        splitter = BRepFeat_SplitShape(blade_shell)
        skipped_edges = 0
        for prep in preparations:
            edges = prep.get("blade_projected_edges") or []
            for edge in edges:
                support_faces = _sb_match_edge_support_faces(edge, base_faces, tolerance=tolerance)
                if not support_faces:
                    skipped_edges += 1
                    continue
                if len(support_faces) > 1:
                    mid = _sb_edge_midpoint(edge)
                    mid_face = _sb_find_nearest_face(mid, base_faces)
                    if mid_face is not None:
                        support_faces = [mid_face]
                added = False
                face_hashes = set()
                for support_face in support_faces:
                    face_hash = _sb_shape_hash(support_face)
                    if face_hash in face_hashes:
                        continue
                    face_hashes.add(face_hash)
                    try:
                        if face_hash in _unsplit_face_hashes:
                            try:
                                _sb_update_edge_pcurve_on_face(edge, support_face, tolerance)
                            except Exception:
                                pass
                        splitter.Add(edge, support_face)
                        added = True
                    except Exception:
                        continue
                if not added:
                    skipped_edges += 1
        splitter.Build()
        if not splitter.IsDone():
            raise RuntimeError("blade shell SplitShape (PCurve retry) 失败")

    split_shape = splitter.Shape()
    edge_face_map = _sb_collect_edge_face_map(split_shape)
    cut_edge_hashes = set()
    prep_cut_edge_hashes = {}
    prep_ref_compounds = {}
    for prep in preparations:
        interface_id = prep["interface_id"]
        prep_cut_edge_hashes[interface_id] = set()
        prep_edges = list(prep.get("blade_projected_edges") or [])
        prep_ref_compounds[interface_id] = _sb_build_compound(prep_edges) if prep_edges else None
    for payload in edge_face_map.values():
        edge = payload["edge"]
        faces = payload["faces"]
        # blade 主链现在是 shell-first。
        # 对开放壳体执行 SplitShape 后，真实 cut-edge 可能只挂在 1 个面上，
        # 不能再沿用实体布尔时代“必须有 2 个相邻面”的假设，否则 root 侧边界会被整批漏掉。
        if len(faces) < 1:
            continue
        edge_hash = _sb_shape_hash(edge)
        matched_any = False
        # ---- 中点预计算（一次性） -------------------------------------------
        try:
            _mid_pt = _sb_edge_midpoint(edge)
            from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex as _MkVtx
            _mid_vtx = _MkVtx(_mid_pt).Vertex()
        except Exception:
            _mid_vtx = None
        _cut_dist_gate = max(float(tolerance) * 10.0, 1.0e-3)
        # 中点距离阀值需远大于端点阀值——footprint 曲线弯曲时
        # 中点到参考 compound 的距离可达毫米量级。
        # 但被分割的共享边子边（仅端点与 footprint 重合）的中点通常
        # 远在数十毫米之外，阀值 2mm 即可有效区分两类边。
        _cut_mid_gate = max(float(tolerance) * 5000.0, 2.0)
        for prep in preparations:
            interface_id = prep["interface_id"]
            ref_compound = prep_ref_compounds.get(interface_id)
            if ref_compound is None:
                continue
            try:
                dist = BRepExtrema_DistShapeShape(edge, ref_compound)
                dist.Perform()
                if not dist.IsDone() or float(dist.Value()) > _cut_dist_gate:
                    continue
                # -------- 中点二次校验 ----------------------------------------
                # 仅当边中点也足够靠近 ref_compound 时才确认为 cut-edge。
                # 原始共享边被 SplitShape 分割后产生的子边仅端点与
                # footprint 重合、中点远离 footprint，不应标记为 cut-edge，
                # 否则会切断 BFS 邻接、导致某侧主面被整片丢弃。
                if _mid_vtx is not None:
                    mid_dist = BRepExtrema_DistShapeShape(_mid_vtx, ref_compound)
                    mid_dist.Perform()
                    if mid_dist.IsDone() and float(mid_dist.Value()) > _cut_mid_gate:
                        continue
                prep_cut_edge_hashes[interface_id].add(edge_hash)
                matched_any = True
            except Exception:
                continue
        if matched_any:
            cut_edge_hashes.add(edge_hash)
    if logger:
        _total_edges = len(edge_face_map)
        _sb_log(logger, f"blade split: cut-edge identification {len(cut_edge_hashes)}/{_total_edges} edges (midpoint-verified)")

    split_faces = _sb_extract_faces(split_shape)
    adjacency = {}
    for face in split_faces:
        adjacency[_sb_shape_hash(face)] = set()

    edge_face_full = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp_MapShapesAndAncestors(split_shape, TopAbs_EDGE, TopAbs_FACE, edge_face_full)
    for idx in range(1, _sb_indexed_map_extent(edge_face_full) + 1):
        edge = topods.Edge(edge_face_full.FindKey(idx))
        faces = []
        face_list = edge_face_full.FindFromIndex(idx)
        it = TopTools_ListIteratorOfListOfShape(face_list)
        while it.More():
            try:
                faces.append(topods.Face(it.Value()))
            except Exception:
                pass
            it.Next()
        if len(faces) != 2:
            continue
        if _sb_shape_hash(edge) in cut_edge_hashes:
            continue
        f0 = _sb_shape_hash(faces[0])
        f1 = _sb_shape_hash(faces[1])
        adjacency.setdefault(f0, set()).add(f1)
        adjacency.setdefault(f1, set()).add(f0)

    if len(preparations) == 1:
        trim_direction = str(preparations[0].get("trim_direction") or "").strip().lower()
        if trim_direction in {"z+", "plus", "+", "pos", "positive"}:
            # Trim towards +Z => keep the -Z side.
            seed_face = min(split_faces, key=lambda face: _sb_face_center(face).Z())
        else:
            # Trim towards -Z => keep the +Z side.
            seed_face = max(split_faces, key=lambda face: _sb_face_center(face).Z())
    else:
        target_z = sum(prep["section_center"].Z() for prep in preparations) / float(len(preparations))
        seed_face = min(
            split_faces,
            key=lambda face: abs(_sb_face_center(face).Z() - target_z),
        )

    keep = set()
    pending = [_sb_shape_hash(seed_face)]
    face_by_hash = {_sb_shape_hash(face): face for face in split_faces}
    while pending:
        current = pending.pop()
        if current in keep:
            continue
        keep.add(current)
        for neighbor in adjacency.get(current, set()):
            if neighbor not in keep:
                pending.append(neighbor)

    selected_faces = [face_by_hash[key] for key in keep if key in face_by_hash]
    if logger:
        _sb_log(logger, f"blade split: BFS selected {len(selected_faces)}/{len(split_faces)} faces (base={len(base_faces)})")

    # ---------- BFS 邻接恢复 -----------------------------------------------
    # 如果 BFS 结果面数不到 base_faces 的一半，说明 cut-edge 可能仍然
    # 将某些主体面从种子面切断了。按 trim 方向把被隔断的大面兜底纳入。
    if len(selected_faces) < max(2, len(base_faces)) and len(preparations) == 1:
        _p0 = preparations[0]
        _trim_dir = str(_p0.get("trim_direction") or "").strip().lower()
        _section_z = float(_p0["section_center"].Z())
        _keep_lower = _trim_dir in {"z+", "plus", "+", "pos", "positive"}
        # 使用 keep_reference_z（另一接口的 Z）来计算有效 span，
        # 阀值设为从 section_z 向主体方向偏移 span 的 5%，
        # 以确保只恢复主体面而非接口附近的窄条碎片。
        _ref_z = _p0.get("keep_reference_z")
        if _ref_z is not None:
            _span = abs(float(_ref_z) - _section_z)
            _z_margin = max(_span * 0.05, 1.0)
        else:
            # 无参考 Z 时，使用面极端 Z 估算 span
            _all_z = [float(_sb_face_center(f).Z()) for f in split_faces]
            _z_range = max(_all_z) - min(_all_z) if _all_z else 0.0
            _z_margin = max(_z_range * 0.08, 2.0)
        _min_area = 0.0
        if base_faces:
            _base_area_sum = sum(_sb_face_area(bf) for bf in base_faces)
            _min_area = _base_area_sum / float(len(base_faces)) * 0.01
        _recovered = list(selected_faces)
        _kept_hashes = set(keep)
        for _sf in split_faces:
            _sfh = _sb_shape_hash(_sf)
            if _sfh in _kept_hashes:
                continue
            _sz = float(_sb_face_center(_sf).Z())
            _sa = _sb_face_area(_sf)
            if _sa < _min_area:
                continue
            if _keep_lower:
                if _sz <= (_section_z - _z_margin):
                    _recovered.append(_sf)
                    _kept_hashes.add(_sfh)
            else:
                if _sz >= (_section_z + _z_margin):
                    _recovered.append(_sf)
                    _kept_hashes.add(_sfh)
        if len(_recovered) > len(selected_faces):
            if logger:
                _sb_log(logger, f"BFS adjacency recovery: {len(selected_faces)} -> {len(_recovered)} faces "
                              f"(z_margin={_z_margin:.2f})")
            selected_faces = _recovered
            keep = _kept_hashes

    # Single-interface deterministic selection:
    # pick one split patch per original blade face by trim direction to avoid local side flips.
    if len(preparations) == 1 and len(base_faces) >= 2:
        prep0 = preparations[0]
        trim_direction = str(prep0.get("trim_direction") or "").strip().lower()
        keep_reference_z = prep0.get("keep_reference_z")
        keep_reference_z = None if keep_reference_z is None else float(keep_reference_z)
        keep_lower_side = trim_direction in {"z+", "plus", "+", "pos", "positive"}
        section_z = float(prep0["section_center"].Z())
        z_tol = max(float(tolerance) * 200.0, 1.0)
        grouped_single = {}
        split_face_by_hash = {_sb_shape_hash(face): face for face in split_faces}
        missing_base_hashes = set()

        # Prefer exact ancestry from SplitShape over geometric nearest-center grouping.
        for base_face in base_faces:
            base_hash = _sb_shape_hash(base_face)
            local = []
            local_seen = set()
            try:
                modified = splitter.Modified(base_face)
                it_mod = TopTools_ListIteratorOfListOfShape(modified)
                while it_mod.More():
                    try:
                        mod_face = topods.Face(it_mod.Value())
                    except Exception:
                        it_mod.Next()
                        continue
                    mod_hash = _sb_shape_hash(mod_face)
                    if mod_hash in split_face_by_hash and mod_hash not in local_seen:
                        local.append(split_face_by_hash[mod_hash])
                        local_seen.add(mod_hash)
                    it_mod.Next()
            except Exception:
                local = []
            if local:
                grouped_single[base_hash] = local
            else:
                missing_base_hashes.add(base_hash)

        # Fallback only for base faces whose modified list is unavailable/empty.
        if missing_base_hashes:
            base_face_by_hash = {_sb_shape_hash(face): face for face in base_faces}
            missing_faces = [base_face_by_hash[h] for h in missing_base_hashes if h in base_face_by_hash]
            for face in split_faces:
                center = _sb_face_center(face)
                nearest_base = _sb_find_nearest_face(center, missing_faces)
                if nearest_base is None:
                    continue
                nearest_hash = _sb_shape_hash(nearest_base)
                grouped_single.setdefault(nearest_hash, []).append(face)

        for base_hash, group in list(grouped_single.items()):
            dedup = {}
            for face in group:
                dedup[_sb_shape_hash(face)] = face
            grouped_single[base_hash] = list(dedup.values())

        # 统计每个 base face 的 Modified 分布
        _mod_counts = []
        for _bf in base_faces:
            _bh = _sb_shape_hash(_bf)
            _grp = grouped_single.get(_bh, [])
            _mod_counts.append(len(_grp))
        _sb_log(logger, f"blade split: Modified per base = {_mod_counts} "
                f"(total split={len(split_faces)})")

        deterministic_faces = []
        label = str(prep0.get("interface_label") or prep0.get("interface_id") or "IF")
        root_dir_tol = max(float(tolerance) * 50.0, 5.0e-2)
        used_face_hashes = set()
        # 收集所有已通过 Modified() 分配的面，防止 expansion 抢占其他 base face 的面
        _owned_face_hashes = set()
        for _grp in grouped_single.values():
            for _gf in _grp:
                _owned_face_hashes.add(_sb_shape_hash(_gf))
        for base_face in base_faces:
            group = grouped_single.get(_sb_shape_hash(base_face)) or []
            if not group:
                _sb_log(logger, f"{label}: base-face deterministic split missing group")
                continue
            if (not keep_lower_side) and len(group) <= 1:
                lone_z = float(_sb_face_center(group[0]).Z()) if group else None
                if lone_z is not None and lone_z < (section_z - root_dir_tol):
                    scored_alt = []
                    _current_group_hashes = {_sb_shape_hash(gf) for gf in group}
                    for candidate_face in split_faces:
                        _ch = _sb_shape_hash(candidate_face)
                        # 不抢占已被其他 base face 通过 Modified() 拥有的面
                        if _ch in _owned_face_hashes and _ch not in _current_group_hashes:
                            continue
                        z_val = float(_sb_face_center(candidate_face).Z())
                        if z_val < (section_z - root_dir_tol):
                            continue
                        dist_val = 1.0e12
                        try:
                            dist = BRepExtrema_DistShapeShape(candidate_face, base_face)
                            dist.Perform()
                            if dist.IsDone():
                                dist_val = float(dist.Value())
                        except Exception:
                            pass
                        scored_alt.append((dist_val, candidate_face))
                    scored_alt.sort(key=lambda item: item[0])
                    if scored_alt:
                        best_dist = float(scored_alt[0][0])
                        dist_band = max(float(tolerance) * 500.0, 0.5)
                        expanded = []
                        seen_alt = set()
                        for dist_val, candidate_face in scored_alt:
                            if dist_val > (best_dist + dist_band):
                                continue
                            cand_hash = _sb_shape_hash(candidate_face)
                            if cand_hash in seen_alt:
                                continue
                            seen_alt.add(cand_hash)
                            expanded.append(candidate_face)
                        if expanded:
                            group = expanded
                            _sb_log(
                                logger,
                                f"{label}: base-face fallback expansion applied "
                                f"(orig_z={lone_z:.3f}, expanded={len(expanded)})",
                            )
            candidates = list(group)
            if keep_lower_side:
                if keep_reference_z is not None:
                    ordered = sorted(
                        candidates,
                        key=lambda candidate_face: abs(float(_sb_face_center(candidate_face).Z()) - keep_reference_z),
                    )
                else:
                    ordered = sorted(candidates, key=lambda candidate_face: float(_sb_face_center(candidate_face).Z()))
            else:
                directional_group = [
                    candidate_face
                    for candidate_face in group
                    if float(_sb_face_center(candidate_face).Z()) >= (section_z - root_dir_tol)
                ]
                candidates = directional_group
                if not candidates:
                    _current_group_hashes_fb = {_sb_shape_hash(gf) for gf in group}
                    scored_alt = []
                    for candidate_face in split_faces:
                        _ch_fb = _sb_shape_hash(candidate_face)
                        # 不抢占已被其他 base face 通过 Modified() 拥有的面
                        if _ch_fb in _owned_face_hashes and _ch_fb not in _current_group_hashes_fb:
                            continue
                        z_val = float(_sb_face_center(candidate_face).Z())
                        if z_val < (section_z - root_dir_tol):
                            continue
                        dist_val = 1.0e12
                        try:
                            dist = BRepExtrema_DistShapeShape(candidate_face, base_face)
                            dist.Perform()
                            if dist.IsDone():
                                dist_val = float(dist.Value())
                        except Exception:
                            pass
                        scored_alt.append((dist_val, candidate_face))
                    scored_alt.sort(key=lambda item: item[0])
                    if scored_alt:
                        best_dist = float(scored_alt[0][0])
                        dist_band = max(float(tolerance) * 500.0, 0.5)
                        seen_alt = set()
                        for dist_val, candidate_face in scored_alt:
                            if dist_val > (best_dist + dist_band):
                                continue
                            cand_hash = _sb_shape_hash(candidate_face)
                            if cand_hash in seen_alt:
                                continue
                            seen_alt.add(cand_hash)
                            candidates.append(candidate_face)
                        if candidates:
                            _sb_log(
                                logger,
                                f"{label}: base-face root-direction fallback used "
                                f"(candidates={len(candidates)})",
                            )
                if not candidates:
                    candidates = group
                if keep_reference_z is not None:
                    ordered = sorted(
                        candidates,
                        key=lambda candidate_face: abs(float(_sb_face_center(candidate_face).Z()) - keep_reference_z),
                    )
                else:
                    ordered = sorted(
                        candidates,
                        key=lambda candidate_face: float(_sb_face_center(candidate_face).Z()),
                        reverse=True,
                    )
            chosen = ordered[0]
            _min_det_area = 0.0
            if base_faces:
                _base_area_sum = sum(abs(_sb_face_area(bf)) for bf in base_faces)
                _min_det_area = _base_area_sum / float(len(base_faces)) * 0.005
            for candidate_face in ordered:
                cand_hash = _sb_shape_hash(candidate_face)
                if cand_hash in used_face_hashes:
                    continue
                # 跳过面积接近零的退化碎片
                if abs(_sb_face_area(candidate_face)) < _min_det_area:
                    continue
                chosen = candidate_face
                break
            # 如果 chosen 仍在裁剪错误侧，说明该 base face 没有主体面，跳过
            _chosen_z = float(_sb_face_center(chosen).Z())
            _wrong_side = False
            if not keep_lower_side and _chosen_z < (section_z - root_dir_tol):
                _wrong_side = True
            elif keep_lower_side and _chosen_z > (section_z + root_dir_tol):
                _wrong_side = True
            if _wrong_side:
                _sb_log(
                    logger,
                    f"{label}: base-face deterministic skip (chosen_z={_chosen_z:.3f} "
                    f"on wrong side of section_z={section_z:.3f})",
                )
                continue
            used_face_hashes.add(_sb_shape_hash(chosen))
            group_z = [float(_sb_face_center(candidate_face).Z()) for candidate_face in candidates]
            _sb_log(
                logger,
                f"{label}: base-face deterministic choose "
                f"(candidates={len(candidates)}, z={','.join(f'{val:.3f}' for val in group_z)}, "
                f"chosen={float(_sb_face_center(chosen).Z()):.3f}, "
                f"trim_dir={'z+' if keep_lower_side else 'z-'}, "
                f"ref_z={keep_reference_z if keep_reference_z is not None else 'none'})",
            )
            deterministic_faces.append(chosen)
        dedup_single = {}
        for face in deterministic_faces:
            dedup_single[_sb_shape_hash(face)] = face
        deterministic_faces = list(dedup_single.values())
        if len(deterministic_faces) >= max(2, len(selected_faces)):
            selected_faces = deterministic_faces

    # Fallback:
    # If cut-edge detection accidentally severs PS/SS/LE/TE mutual adjacency,
    # BFS may collapse to too few patches. Recover one split face per original blade face.
    if len(selected_faces) <= 1 and len(base_faces) >= 2:
        grouped = {}
        for face in split_faces:
            center = _sb_face_center(face)
            nearest_base = _sb_find_nearest_face(center, base_faces)
            if nearest_base is None:
                continue
            grouped.setdefault(_sb_shape_hash(nearest_base), []).append(face)

        rescued_faces = []
        if len(preparations) >= 2:
            z_values = [float(prep["section_center"].Z()) for prep in preparations]
            z_low = min(z_values)
            z_high = max(z_values)
            z_mid = 0.5 * (z_low + z_high)
            z_band = max((z_high - z_low) * 0.10, 0.5)
            for base_face in base_faces:
                group = grouped.get(_sb_shape_hash(base_face)) or []
                if not group:
                    continue
                in_band = []
                for candidate_face in group:
                    z_val = float(_sb_face_center(candidate_face).Z())
                    if (z_low - z_band) <= z_val <= (z_high + z_band):
                        in_band.append(candidate_face)
                candidates = in_band or group
                chosen = min(
                    candidates,
                    key=lambda candidate_face: abs(float(_sb_face_center(candidate_face).Z()) - z_mid),
                )
                rescued_faces.append(chosen)
        else:
            prep0 = preparations[0]
            section_z = float(prep0["section_center"].Z())
            keep_reference_z = prep0.get("keep_reference_z")
            keep_reference_z = None if keep_reference_z is None else float(keep_reference_z)
            trim_direction = str(prep0.get("trim_direction") or "").strip().lower()
            keep_lower_side = trim_direction in {"z+", "plus", "+", "pos", "positive"}
            z_tol = max(float(tolerance) * 200.0, 1.0)
            for base_face in base_faces:
                group = grouped.get(_sb_shape_hash(base_face)) or []
                if not group:
                    continue
                if keep_lower_side:
                    if keep_reference_z is not None:
                        chosen = min(
                            group,
                            key=lambda candidate_face: abs(float(_sb_face_center(candidate_face).Z()) - keep_reference_z),
                        )
                    else:
                        chosen = min(group, key=lambda candidate_face: float(_sb_face_center(candidate_face).Z()))
                else:
                    upper_group = [
                        candidate_face
                        for candidate_face in group
                        if float(_sb_face_center(candidate_face).Z()) >= (section_z - z_tol)
                    ]
                    candidates = upper_group or group
                    if keep_reference_z is not None:
                        chosen = min(
                            candidates,
                            key=lambda candidate_face: abs(float(_sb_face_center(candidate_face).Z()) - keep_reference_z),
                        )
                    else:
                        chosen = max(candidates, key=lambda candidate_face: float(_sb_face_center(candidate_face).Z()))
                rescued_faces.append(chosen)

        dedup = {}
        for face in rescued_faces:
            dedup[_sb_shape_hash(face)] = face
        rescued_faces = list(dedup.values())
        if len(rescued_faces) > len(selected_faces):
            selected_faces = rescued_faces

    compound = _sb_build_compound(selected_faces)
    boundary_infos = {}
    keep_face_hashes = {_sb_shape_hash(face) for face in selected_faces}
    for prep in preparations:
        prep_cut_hashes = prep_cut_edge_hashes.get(prep["interface_id"]) or set()
        try:
            boundary_infos[prep["interface_id"]] = _sb_extract_cut_boundary(
                edge_face_map,
                keep_face_hashes,
                prep_cut_hashes,
                prep["blade_projected_wire"],
                tolerance,
            )
        except Exception:
            # fallback: if interface-local cut hash is empty, try global cut-edge set once
            if not prep_cut_hashes:
                try:
                    boundary_infos[prep["interface_id"]] = _sb_extract_cut_boundary(
                        edge_face_map,
                        keep_face_hashes,
                        cut_edge_hashes,
                        prep["blade_projected_wire"],
                        tolerance,
                    )
                    continue
                except Exception:
                    pass
            boundary_infos[prep["interface_id"]] = _sb_extract_scored_free_boundary(
                compound,
                prep["blade_projected_wire"],
                tolerance,
            )
    return selected_faces, boundary_infos


def _sb_extract_primary_boundary(face_compound, reference_wire, tolerance):
    """从开壳中提取最接近参考 wire 的自由边界。"""
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE

    edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp_MapShapesAndAncestors(face_compound, TopAbs_EDGE, TopAbs_FACE, edge_face_map)

    boundary_edges = []
    single_face_map = {}
    for idx in range(1, _sb_indexed_map_extent(edge_face_map) + 1):
        edge = topods.Edge(edge_face_map.FindKey(idx))
        faces = edge_face_map.FindFromIndex(idx)
        face_items = []
        it = TopTools_ListIteratorOfListOfShape(faces)
        while it.More():
            try:
                face_items.append(topods.Face(it.Value()))
            except Exception:
                pass
            it.Next()
        if len(face_items) == 1:
            boundary_edges.append(edge)
            single_face_map[_sb_shape_hash(edge)] = face_items[0]

    if not boundary_edges:
        raise RuntimeError("未提取到开壳自由边界")

    chains = _sb_chain_edges(boundary_edges, max(float(tolerance) * 20.0, 1.0e-3))
    candidates = []
    for edges in chains:
        wire = _sb_make_wire_from_edges(edges)
        length = _sb_wire_length(edges)
        try:
            dist = BRepExtrema_DistShapeShape(wire, reference_wire)
            dist.Perform()
            distance = float(dist.Value()) if dist.IsDone() else 1.0e12
        except Exception:
            distance = 1.0e12
        candidates.append((distance, -length, wire, edges))
    candidates.sort(key=lambda item: (item[0], item[1]))
    _, _, wire, edges = candidates[0]
    points, _, _, _ = _sb_sample_wire(edges, samples_per_edge=14)
    edge_faces = {}
    for edge in edges:
        edge_faces[_sb_shape_hash(edge)] = single_face_map.get(_sb_shape_hash(edge))
    return {
        "wire": wire,
        "edges": edges,
        "edge_faces": edge_faces,
        "points": points,
    }


def _sb_extract_scored_free_boundary(face_compound, reference_wire, tolerance):
    """从开壳自由边中提取与 reference 最相似的主边界链。"""
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE

    edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp_MapShapesAndAncestors(face_compound, TopAbs_EDGE, TopAbs_FACE, edge_face_map)

    boundary_edges = []
    single_face_map = {}
    for idx in range(1, _sb_indexed_map_extent(edge_face_map) + 1):
        edge = topods.Edge(edge_face_map.FindKey(idx))
        faces = edge_face_map.FindFromIndex(idx)
        face_items = []
        it = TopTools_ListIteratorOfListOfShape(faces)
        while it.More():
            try:
                face_items.append(topods.Face(it.Value()))
            except Exception:
                pass
            it.Next()
        if len(face_items) == 1:
            boundary_edges.append(edge)
            single_face_map[_sb_shape_hash(edge)] = face_items[0]

    if not boundary_edges:
        raise RuntimeError("未提取到开壳自由边界")

    chains = _sb_chain_edges(boundary_edges, max(float(tolerance) * 20.0, 1.0e-3))
    if not chains:
        raise RuntimeError("开壳自由边链排序失败")

    reference_edges = _sb_wire_edges(reference_wire)
    reference_points, _, _, _ = _sb_sample_wire(reference_edges, samples_per_edge=10)
    reference_length = _sb_wire_length(reference_edges)
    candidates = []
    for edges in chains:
        variants = [edges]
        filtered_edges = _sb_filter_chain_edges_by_reference_band(
            edges,
            reference_points,
            reference_length,
            tolerance,
        )
        if filtered_edges:
            raw_hashes = [_sb_shape_hash(edge) for edge in edges]
            filtered_hashes = [_sb_shape_hash(edge) for edge in filtered_edges]
            if filtered_hashes != raw_hashes:
                variants.append(filtered_edges)
        for candidate_edges in variants:
            score, metrics = _sb_wire_chain_score(
                candidate_edges,
                reference_points,
                reference_length,
                xy_only=False,
            )
            candidates.append(
                (
                    score,
                    metrics["symmetric_distance"],
                    metrics["mean_z_penalty"],
                    -metrics["candidate_length"],
                    candidate_edges,
                )
            )
    candidates.sort(key=lambda item: (item[0], item[1], item[2], item[3]))
    _, _, _, _, edges = candidates[0]
    wire = _sb_make_wire_from_edges(edges)
    points, _, _, _ = _sb_sample_wire(edges, samples_per_edge=18)
    return {
        "wire": wire,
        "edges": edges,
        "edge_faces": {
            _sb_shape_hash(edge): single_face_map.get(_sb_shape_hash(edge))
            for edge in edges
        },
        "points": points,
    }


def _sb_extract_cut_boundary(edge_face_map, keep_face_hashes, cut_edge_hashes, reference_wire, tolerance):
    """直接从 SplitShape 的 cut-edge 链提取 blade 侧真实裁剪边界。"""
    candidate_edges = []
    edge_faces = {}
    for edge_hash, payload in edge_face_map.items():
        if edge_hash not in cut_edge_hashes:
            continue
        keep_faces = [face for face in payload["faces"] if _sb_shape_hash(face) in keep_face_hashes]
        if not keep_faces:
            continue
        candidate_edges.append(payload["edge"])
        edge_faces[edge_hash] = keep_faces[0]

    if not candidate_edges:
        raise RuntimeError("未提取到 blade 侧 cut-edge 边界")

    chains = _sb_chain_edges(candidate_edges, max(float(tolerance) * 20.0, 1.0e-3))
    if not chains:
        raise RuntimeError("blade 侧 cut-edge 链排序失败")

    reference_edges = _sb_wire_edges(reference_wire)
    reference_points, _, _, _ = _sb_sample_wire(reference_edges, samples_per_edge=10)
    reference_length = _sb_wire_length(reference_edges)
    candidates = []
    for edges in chains:
        variants = [edges]
        filtered_edges = _sb_filter_chain_edges_by_reference_band(
            edges,
            reference_points,
            reference_length,
            tolerance,
        )
        if filtered_edges:
            raw_hashes = [_sb_shape_hash(edge) for edge in edges]
            filtered_hashes = [_sb_shape_hash(edge) for edge in filtered_edges]
            if filtered_hashes != raw_hashes:
                variants.append(filtered_edges)
        for candidate_edges in variants:
            score, metrics = _sb_wire_chain_score(
                candidate_edges,
                reference_points,
                reference_length,
                xy_only=False,
            )
            candidates.append(
                (
                    score,
                    metrics["symmetric_distance"],
                    metrics["mean_z_penalty"],
                    -metrics["candidate_length"],
                    candidate_edges,
                )
            )
    candidates.sort(key=lambda item: (item[0], item[1], item[2], item[3]))
    _, _, _, _, edges = candidates[0]
    wire = _sb_make_wire_from_edges(edges)
    points, _, _, _ = _sb_sample_wire(edges, samples_per_edge=18)
    return {
        "wire": wire,
        "edges": edges,
        "edge_faces": {
            _sb_shape_hash(edge): edge_faces.get(_sb_shape_hash(edge))
            for edge in edges
        },
        "points": points,
    }


def _sb_segment_alignment(blade_segment, root_segment):
    """对齐上下边界的起止方向。"""
    blade_start = blade_segment["points"][0]
    blade_end = blade_segment["points"][-1]
    root_start = root_segment["points"][0]
    root_end = root_segment["points"][-1]
    direct = blade_start.Distance(root_start) + blade_end.Distance(root_end)
    reverse = blade_start.Distance(root_end) + blade_end.Distance(root_start)
    if reverse < direct:
        root_segment = dict(root_segment)
        root_segment["points"] = list(reversed(root_segment["points"]))
        points_array = root_segment.get("points_array")
        if points_array is not None:
            root_segment["points_array"] = points_array[::-1]
        if root_segment.get("edges"):
            reversed_edges = _sb_reverse_edge_chain(root_segment["edges"])
            root_segment["edges"] = reversed_edges
            edge_faces = dict(root_segment.get("edge_faces") or {})
            root_segment["edge_faces"] = {
                _sb_shape_hash(edge): edge_faces.get(_sb_shape_hash(edge))
                for edge in reversed_edges
            }
        exact_edges = list(root_segment.get("exact_edges") or [])
        if exact_edges:
            reversed_exact_edges = _sb_reverse_edge_chain(exact_edges)
            root_segment["exact_edges"] = reversed_exact_edges
            exact_edge_faces = dict(root_segment.get("exact_edge_faces") or {})
            if not exact_edge_faces:
                exact_edge_faces = dict(root_segment.get("edge_faces") or {})
            root_segment["exact_edge_faces"] = {
                _sb_shape_hash(edge): exact_edge_faces.get(_sb_shape_hash(edge))
                for edge in reversed_exact_edges
            }
    return blade_segment, root_segment


def _sb_make_polyline_edges(points):
    """由点列生成折线边集合。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge

    edges = []
    for idx in range(len(points) - 1):
        if points[idx].Distance(points[idx + 1]) <= 1.0e-9:
            continue
        edges.append(BRepBuilderAPI_MakeEdge(points[idx], points[idx + 1]).Edge())
    return edges


def _sb_make_bspline_edge(points):
    """由点列生成单条 BSpline 边，用于低 edge 数边界的 fallback 分段。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCC.Core.GeomAPI import GeomAPI_PointsToBSpline
    from OCC.Core.TColgp import TColgp_Array1OfPnt

    clean_points = []
    for point in points:
        if clean_points and clean_points[-1].Distance(point) <= 1.0e-9:
            continue
        clean_points.append(point)
    if len(clean_points) < 2:
        return None
    if len(clean_points) == 2:
        return BRepBuilderAPI_MakeEdge(clean_points[0], clean_points[1]).Edge()
    array = TColgp_Array1OfPnt(1, len(clean_points))
    for idx, point in enumerate(clean_points, start=1):
        array.SetValue(idx, point)
    curve = GeomAPI_PointsToBSpline(array).Curve()
    return BRepBuilderAPI_MakeEdge(curve).Edge()


def _sb_make_bridge_curve(start_point, end_point, normal, radius):
    """创建连接上下边界的引导线。"""
    from OCC.Core.gp import gp_Pnt
    from OCC.Core.TColgp import TColgp_Array1OfPnt
    from OCC.Core.GeomAPI import GeomAPI_PointsToBSpline
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge

    mid = gp_Pnt(
        0.5 * (start_point.X() + end_point.X()) + normal.X() * float(radius) * 0.20,
        0.5 * (start_point.Y() + end_point.Y()) + normal.Y() * float(radius) * 0.20,
        0.5 * (start_point.Z() + end_point.Z()) + normal.Z() * float(radius) * 0.20,
    )
    array = TColgp_Array1OfPnt(1, 3)
    array.SetValue(1, start_point)
    array.SetValue(2, mid)
    array.SetValue(3, end_point)
    curve = GeomAPI_PointsToBSpline(array).Curve()
    return BRepBuilderAPI_MakeEdge(curve).Edge()


def _sb_shared_guide_key(start_point, end_point, digits=6):
    """为导线建立与方向无关的缓存键。"""
    start_xyz = (
        round(float(start_point.X()), digits),
        round(float(start_point.Y()), digits),
        round(float(start_point.Z()), digits),
    )
    end_xyz = (
        round(float(end_point.X()), digits),
        round(float(end_point.Y()), digits),
        round(float(end_point.Z()), digits),
    )
    return tuple(sorted((start_xyz, end_xyz)))


def _sb_get_shared_guide_edge(cache, start_point, end_point, normal, radius):
    """复用相邻 patch 的共享 guide edge。"""
    key = _sb_shared_guide_key(start_point, end_point)
    edge = cache.get(key)
    if edge is None:
        edge = _sb_make_bridge_curve(start_point, end_point, normal, radius)
        cache[key] = edge
    edge_start, edge_end = _sb_edge_endpoints(edge)
    direct = edge_start.Distance(start_point) + edge_end.Distance(end_point)
    reverse = edge_start.Distance(end_point) + edge_end.Distance(start_point)
    return edge if direct <= reverse else _sb_oriented_edge(edge, reverse=True)


def _sb_extract_fill_face(filler):
    """从 BRepFill_Filling 中提取结果面。"""
    try:
        return filler.Face()
    except Exception:
        try:
            return topods.Face(filler.Shape())
        except Exception as exc:
            raise RuntimeError(f"无法从 Filling 算法中提取过渡面: {exc}")


def _sb_build_lofted_face(blade_segment, root_segment, tolerance=1.0e-4):
    """用 ThruSections 在 blade/support 两侧 wire 之间做 loft。

    相比 BRepFill_Filling，ThruSections 对输入边数和形状的容忍度极高，
    适合作为 Filling 失败时的稳定降级路径。返回 (face, label) 或抛异常。
    """
    from OCC.Core.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire
    from OCC.Core.TopAbs import TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer

    def _make_wire_from_segment(segment):
        # 优先尝试用现有边构建 wire
        edges = list(segment.get("edges") or [])
        if edges:
            wire_builder = BRepBuilderAPI_MakeWire()
            for edge in edges:
                wire_builder.Add(edge)
            if wire_builder.IsDone():
                return wire_builder.Wire()
        # 边不存在或不可链 → 用采样点构建折线 wire
        points = list(segment.get("points") or [])
        if len(points) < 2:
            raise RuntimeError("segment has no usable edges and < 2 points")
        poly_edges = _sb_make_polyline_edges(points)
        if not poly_edges:
            raise RuntimeError("polyline edge generation failed")
        wire_builder = BRepBuilderAPI_MakeWire()
        for edge in poly_edges:
            wire_builder.Add(edge)
        if not wire_builder.IsDone():
            raise RuntimeError("MakeWire from polyline failed")
        return wire_builder.Wire()

    blade_wire = _make_wire_from_segment(blade_segment)
    support_wire = _make_wire_from_segment(root_segment)

    loft = BRepOffsetAPI_ThruSections(False, False, float(tolerance))
    loft.AddWire(blade_wire)
    loft.AddWire(support_wire)
    loft.SetSmoothing(True)
    loft.Build()
    if not loft.IsDone():
        raise RuntimeError("ThruSections loft failed")

    loft_shape = loft.Shape()
    if _sb_is_null(loft_shape):
        raise RuntimeError("ThruSections produced null shape")

    # 提取第一张面
    exp = TopExp_Explorer(loft_shape, TopAbs_FACE)
    if not exp.More():
        raise RuntimeError("ThruSections produced no faces")
    face = topods.Face(exp.Current())
    return face, "loft_C0"


def _sb_points_to_bspline_curve(points):
    """从 gp_Pnt 列表构建 Geom_BSplineCurve（用于 Coons/ruled surface）。"""
    from OCC.Core.GeomAPI import GeomAPI_PointsToBSpline
    from OCC.Core.TColgp import TColgp_Array1OfPnt

    clean = []
    for pt in points:
        if clean and clean[-1].Distance(pt) < 1.0e-9:
            continue
        clean.append(pt)
    if len(clean) < 2:
        raise RuntimeError("too few unique points for BSpline curve")
    array = TColgp_Array1OfPnt(1, len(clean))
    for idx, pt in enumerate(clean, 1):
        array.SetValue(idx, pt)
    approx = GeomAPI_PointsToBSpline(array)
    if not approx.IsDone():
        raise RuntimeError("GeomAPI_PointsToBSpline failed")
    return approx.Curve()


def _sb_build_coons_face(blade_segment, root_segment, guide_start, guide_end, tolerance=1.0e-4):
    """用 GeomFill_BSplineCurves 4-curve Coons patch 构建过渡面。

    与 BRepFill_Filling 不同，此方法直接在几何层面构建 BSpline 曲面，
    不需要面支撑（support face），对输入容忍度极高。
    """
    from OCC.Core.GeomFill import GeomFill_BSplineCurves, GeomFill_CoonsStyle, GeomFill_StretchStyle
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace

    blade_curve = _sb_points_to_bspline_curve(blade_segment["points"])
    root_curve = _sb_points_to_bspline_curve(root_segment["points"])

    # 从 guide edge 提取 BSpline 曲线
    def _edge_to_bspline(edge):
        start_pt, end_pt = _sb_edge_endpoints(edge)
        return _sb_points_to_bspline_curve([start_pt, end_pt])

    guide_start_curve = _edge_to_bspline(guide_start)
    guide_end_curve = _edge_to_bspline(guide_end)

    # GeomFill_BSplineCurves 要求 4 条曲线按 C1→C2→C3→C4 首尾相接
    # 顺序: blade(左→右) → guide_end(右blade→右root) → root(右→左, reversed) → guide_start(左root→左blade)
    # root 需要反转方向：从反转的点列重建曲线
    root_pts_rev = list(reversed(root_segment["points"]))
    root_curve_rev = _sb_points_to_bspline_curve(root_pts_rev)

    for style in (GeomFill_CoonsStyle, GeomFill_StretchStyle):
        try:
            filler = GeomFill_BSplineCurves(
                blade_curve, guide_end_curve, root_curve_rev, guide_start_curve, style
            )
            surface = filler.Surface()
            if surface is None:
                continue
            face_maker = BRepBuilderAPI_MakeFace(surface, float(tolerance))
            if face_maker.IsDone():
                return face_maker.Face(), f"coons_4curve"
        except Exception:
            pass

    # 退回 2-curve (ruled) surface：忽略 guide，仅用 blade + root
    for style in (GeomFill_StretchStyle, GeomFill_CoonsStyle):
        try:
            filler = GeomFill_BSplineCurves(blade_curve, root_curve, style)
            surface = filler.Surface()
            if surface is None:
                continue
            face_maker = BRepBuilderAPI_MakeFace(surface, float(tolerance))
            if face_maker.IsDone():
                return face_maker.Face(), f"ruled_2curve"
        except Exception:
            pass

    raise RuntimeError("Coons/ruled surface construction failed")


def _sb_build_fill_face(
    blade_faces,
    root_face,
    blade_segment,
    root_segment,
    normal,
    radius,
    tolerance=1.0e-4,
    guide_start=None,
    guide_end=None,
):
    """基于单个孔洞构造过渡面。"""
    from OCC.Core.BRepFill import BRepFill_Filling
    from OCC.Core.GeomAbs import GeomAbs_C0, GeomAbs_G1, GeomAbs_G2
    from OCC.Core.gp import gp_Pnt

    blade_segment, root_segment = _sb_segment_alignment(blade_segment, root_segment)
    if guide_start is None:
        guide_start = _sb_make_bridge_curve(
            blade_segment["points"][0],
            root_segment["points"][0],
            normal,
            radius,
        )
    if guide_end is None:
        guide_end = _sb_make_bridge_curve(
            blade_segment["points"][-1],
            root_segment["points"][-1],
            normal,
            radius,
        )

    blade_edges = list(blade_segment.get("edges") or _sb_make_polyline_edges(blade_segment["points"]))
    root_edges = list(root_segment.get("edges") or _sb_make_polyline_edges(root_segment["points"]))
    exact_blade_edges = list(blade_segment.get("exact_edges") or blade_edges)
    exact_root_edges = list(root_segment.get("exact_edges") or root_edges)
    require_shared_edges = bool(blade_segment.get("exact_edges") or root_segment.get("exact_edges"))
    if not blade_edges or not root_edges:
        raise RuntimeError(f"{blade_segment['name']} 孔洞边界不足，无法填充")

    continuity_trials = (
        (GeomAbs_G1, "G1", GeomAbs_G1, "G1"),
        (GeomAbs_G1, "G1", GeomAbs_C0, "C0"),
        (GeomAbs_C0, "C0", GeomAbs_C0, "C0"),
    )
    for blade_continuity, blade_label, root_continuity, root_label in continuity_trials:
        filler = BRepFill_Filling()
        for edge in blade_edges:
            support_face = (blade_segment.get("edge_faces") or {}).get(_sb_shape_hash(edge))
            if support_face is None:
                support_face = _sb_find_nearest_face(_sb_edge_midpoint(edge), blade_faces)
            if support_face is not None:
                filler.Add(edge, support_face, blade_continuity)
            else:
                filler.Add(edge, blade_continuity)
        for edge in root_edges:
            support_face = (root_segment.get("edge_faces") or {}).get(_sb_shape_hash(edge))
            if support_face is not None:
                filler.Add(edge, support_face, root_continuity)
            else:
                # 当 edge-face 失配时，不要强行绑定到单一 root_face，
                # 否则会把不在该面上的边施加错误约束，导致 Filling 全失败。
                filler.Add(edge, root_continuity)
        filler.Add(guide_start, GeomAbs_C0)
        filler.Add(guide_end, GeomAbs_C0)
        try:
            filler.Build()
        except Exception:
            filler = None
        if filler is not None and filler.IsDone():
            fill_face = _sb_extract_fill_face(filler)
            # 尝试共边重建但不阻塞——失败则直接使用 fill_face
            try:
                exact_loop_edges = (
                    list(exact_blade_edges)
                    + [guide_end]
                    + _sb_reverse_edge_chain(exact_root_edges)
                    + [_sb_oriented_edge(guide_start, reverse=True)]
                )
                fill_face = _sb_build_fill_face_with_shared_edges(fill_face, exact_loop_edges, tolerance)
            except Exception as _shared_exc:
                import warnings
                warnings.warn(
                    f"[SurfaceBlend] {blade_segment.get('name','?')} 共边重建失败 "
                    f"(blade={blade_label},root={root_label}): {_shared_exc}",
                    stacklevel=2,
                )
            return fill_face, f"blade={blade_label}, root={root_label}"

    # --- 折线化重试：当原始边为 bspline 单边时，将两侧分拆为折线边再 Fill ---
    blade_poly_edges = _sb_make_polyline_edges(blade_segment["points"])
    root_poly_edges = _sb_make_polyline_edges(root_segment["points"])
    if blade_poly_edges and root_poly_edges:
        for poly_continuity in (GeomAbs_C0,):
            filler = BRepFill_Filling()
            for edge in blade_poly_edges:
                sf = _sb_find_nearest_face(_sb_edge_midpoint(edge), blade_faces)
                if sf is not None:
                    filler.Add(edge, sf, poly_continuity)
                else:
                    filler.Add(edge, poly_continuity)
            for edge in root_poly_edges:
                filler.Add(edge, poly_continuity)
            filler.Add(guide_start, GeomAbs_C0)
            filler.Add(guide_end, GeomAbs_C0)
            try:
                filler.Build()
            except Exception:
                filler = None
            if filler is not None and filler.IsDone():
                fill_face = _sb_extract_fill_face(filler)
                return fill_face, "blade=C0_poly, root=C0_poly"

    # --- Coons patch / ruled surface（几何层直接构面，不依赖 BRepFill_Filling） ---
    # 先验证 blade/root 段之间的距离一致性，避免方向错配或段匹配偏差导致的飞面
    def _validate_segment_distance_consistency(b_points, r_points, max_ratio=4.0):
        """检查上下边界采样点对之间的距离是否一致。
        如果最大距离超过平均距离的 max_ratio 倍则认为异常。"""
        import numpy as np
        n_check = min(len(b_points), len(r_points), 10)
        if n_check < 2:
            return True  # 点太少无法判断
        dists = []
        for i in range(n_check):
            bi = int(i * (len(b_points) - 1) / max(n_check - 1, 1))
            ri = int(i * (len(r_points) - 1) / max(n_check - 1, 1))
            dists.append(float(b_points[bi].Distance(r_points[ri])))
        mean_d = float(np.mean(dists))
        max_d = float(np.max(dists))
        if mean_d < 1e-6:
            return True
        return max_d <= mean_d * max_ratio

    _seg_dist_ok = _validate_segment_distance_consistency(
        blade_segment["points"], root_segment["points"]
    )
    if not _seg_dist_ok:
        import warnings
        warnings.warn(
            f"[SurfaceBlend] {blade_segment.get('name','?')} blade-root 距离分布异常，"
            f"Coons/loft fallback 可能产生飞面",
            stacklevel=2,
        )

    try:
        coons_face, coons_label = _sb_build_coons_face(
            blade_segment, root_segment, guide_start, guide_end, tolerance
        )
        # 与 Filling 成功分支保持一致：尽量用 exact loop 共边重建，
        # 否则 Coons 面与上下边界只几何接触不拓扑共边，sewing 会遗留大量自由边。
        try:
            exact_loop_edges = (
                list(exact_blade_edges)
                + [guide_end]
                + _sb_reverse_edge_chain(exact_root_edges)
                + [_sb_oriented_edge(guide_start, reverse=True)]
            )
            coons_face = _sb_build_fill_face_with_shared_edges(coons_face, exact_loop_edges, tolerance)
            coons_label = f"{coons_label}+shared"
        except Exception as _coons_shared_exc:
            import warnings

            warnings.warn(
                f"[SurfaceBlend] {blade_segment.get('name','?')} Coons 共边重建失败: {_coons_shared_exc}",
                stacklevel=2,
            )
        # ── 验证 Coons 面位置合理性：面中心到 blade/root 的距离不应过大 ──
        if not _seg_dist_ok:
            try:
                import numpy as np
                _b_center = blade_segment["points"][len(blade_segment["points"]) // 2]
                _r_center = root_segment["points"][len(root_segment["points"]) // 2]
                _expected_mid = gp_Pnt(
                    0.5 * (_b_center.X() + _r_center.X()),
                    0.5 * (_b_center.Y() + _r_center.Y()),
                    0.5 * (_b_center.Z() + _r_center.Z()),
                )
                _face_center = _sb_face_center(coons_face)
                _mid_dist = _expected_mid.Distance(_face_center)
                _span = _b_center.Distance(_r_center)
                if _mid_dist > _span * 3.0:
                    raise RuntimeError(
                        f"Coons 面中心偏离期望位置 {_mid_dist:.2f}mm (span={_span:.2f}mm)，可能是飞面"
                    )
            except RuntimeError:
                raise
            except Exception:
                pass  # 验证异常不阻塞
        return coons_face, coons_label
    except Exception:
        pass

    # --- 最终兜底：Filling C0 无 support face ---
    filler = BRepFill_Filling()
    for edge in blade_edges:
        filler.Add(edge, GeomAbs_C0)
    for edge in root_edges:
        filler.Add(edge, GeomAbs_C0)
    filler.Add(guide_start, GeomAbs_C0)
    filler.Add(guide_end, GeomAbs_C0)
    try:
        filler.Build()
    except Exception:
        filler = None
    if filler is not None and filler.IsDone():
        fill_face = _sb_extract_fill_face(filler)
        return fill_face, "blade=C0, root=C0, support=off"

    # --- 折线 C0 无 support 兜底 ---
    if blade_poly_edges and root_poly_edges:
        filler = BRepFill_Filling()
        for edge in blade_poly_edges:
            filler.Add(edge, GeomAbs_C0)
        for edge in root_poly_edges:
            filler.Add(edge, GeomAbs_C0)
        filler.Add(guide_start, GeomAbs_C0)
        filler.Add(guide_end, GeomAbs_C0)
        try:
            filler.Build()
        except Exception:
            filler = None
        if filler is not None and filler.IsDone():
            fill_face = _sb_extract_fill_face(filler)
            return fill_face, "blade=C0_poly, root=C0_poly, support=off"

    # --- 最终降级：ThruSections loft（C0，对输入容忍度极高但拓扑贴边能力较弱） ---
    # 如果距离分布异常，loft 也可能产生飞面，此时直接报错让上层合段处理
    if not _seg_dist_ok:
        raise RuntimeError(
            f"{blade_segment.get('name','?')} blade-root 距离分布异常，"
            f"拒绝使用 loft fallback（防止飞面）"
        )
    try:
        loft_face, loft_label = _sb_build_lofted_face(blade_segment, root_segment, tolerance)
        return loft_face, loft_label
    except Exception:
        pass

    raise RuntimeError(f"{blade_segment['name']} 孔洞过渡面构建失败，G1/C0/loft/poly/coons 均不可用")


def _sb_count_topological_free_edges(shape):
    """统计形体中仅被一个面共享的边（自由边/开放边），=0 表示完全闭合。"""
    from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListIteratorOfListOfShape
    from OCC.Core.TopExp import topexp_MapShapesAndAncestors
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
    try:
        efm = TopTools_IndexedDataMapOfShapeListOfShape()
        topexp_MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, efm)
        count = 0
        for idx in range(1, _sb_indexed_map_extent(efm) + 1):
            faces_list = efm.FindFromIndex(idx)
            fc = 0
            it = TopTools_ListIteratorOfListOfShape(faces_list)
            while it.More():
                fc += 1
                it.Next()
            if fc == 1:
                count += 1
        return count
    except Exception:
        return -1


def _sb_sew_and_make_solid(blade_faces, root_faces, blend_faces, tolerance, logger=None):
    """全局缝合并转为实体。"""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid
    from OCC.Core.BRepLib import breplib_OrientClosedSolid
    from OCC.Core.BRepCheck import BRepCheck_Analyzer
    from OCC.Core.ShapeFix import ShapeFix_Shell, ShapeFix_Solid
    from OCC.Core.TopAbs import TopAbs_SOLID

    attempted = []
    best_candidate = None  # (solid, free_edges) — 保存自由边数量最少的候选
    # 缝合容差升级策略：
    # - 前几级 (≤0.05) 严格保护叶身几何
    # - 后几级 (0.1~0.5) 用于 LE/TE blend 面的窄间隙缝合，
    #   在这些级别上 blade/root 原始面的几何可能有微小移动，
    #   但能确保 LE/TE 过渡面不遗留未缝合区域
    candidate_tolerances = [
        float(tolerance),
        max(float(tolerance) * 10.0, 1.0e-3),
        1.0e-2,
        5.0e-2,
        0.1,
        0.2,
        0.5,
    ]
    deduped = []
    for value in candidate_tolerances:
        value = float(value)
        if any(abs(value - existing) <= 1.0e-12 for existing in deduped):
            continue
        deduped.append(value)

    # 仅对补面（blend_faces）执行 fix_face，不修改 blade/root 原始面，
    # 避免 ShapeFix_Face 移动几何导致已有面变形。
    blend_faces = [_sb_fix_face(face, tolerance) for face in blend_faces]

    for sew_tol in deduped:
        sewing = BRepBuilderAPI_Sewing(sew_tol)
        # 对较大缝合容差，设置最小容差以保护已经匹配良好的边
        if sew_tol > 0.05:
            try:
                sewing.SetMinTolerance(float(tolerance))
            except Exception:
                pass
        all_input_faces = blade_faces + root_faces + blend_faces
        input_face_count = len(all_input_faces)
        for face in all_input_faces:
            sewing.Add(face)
        sewing.Perform()
        sewed_shape = sewing.SewedShape()
        free_edges = int(sewing.NbFreeEdges()) if hasattr(sewing, "NbFreeEdges") else -1
        attempted.append((sew_tol, free_edges))
        if _sb_is_null(sewed_shape):
            continue
        try:
            shell = _sb_extract_outer_shell(sewed_shape)
        except Exception:
            continue
        # 检查提取的 shell 是否丢失了面
        shell_face_count = len(_sb_extract_faces(shell))
        if logger and shell_face_count < input_face_count:
            _sb_log(
                logger,
                f"Sewing tol={sew_tol:.6g}: shell 含 {shell_face_count} 面 (输入 {input_face_count} 面，"
                f"丢失 {input_face_count - shell_face_count} 面)",
            )
        shell_analyzer = BRepCheck_Analyzer(shell)
        shell_valid = bool(shell_analyzer.IsValid())
        shell_candidates = [shell]
        try:
            shell_fix = ShapeFix_Shell(shell)
            shell_fix.Perform()
            fixed_shell = shell_fix.Shell()
            if not _sb_is_null(fixed_shell):
                shell_candidates.append(fixed_shell)
        except Exception:
            pass
        # Explicit face orientation fix — resolves BRepCheck_BadOrientationOfSubshape
        try:
            orient_fix = ShapeFix_Shell(shell)
            orient_fix.FixFaceOrientation(shell, True, False)
            orient_fix.Perform()
            orient_shell = orient_fix.Shell()
            if not _sb_is_null(orient_shell) and _sb_shape_hash(orient_shell) not in {_sb_shape_hash(s) for s in shell_candidates}:
                shell_candidates.append(orient_shell)
        except Exception:
            pass
        if logger and (free_edges <= 0 or sew_tol >= 0.2):
            _sb_log(
                logger,
                f"Sewing诊断 tol={sew_tol:.6g}: free_edges={free_edges}, shell_valid={shell_valid}, "
                f"invalid_faces={_sb_collect_invalid_face_statuses(shell)}",
            )
        seen_shells = set()
        for shell_candidate in shell_candidates:
            shell_hash = _sb_shape_hash(shell_candidate)
            if shell_hash in seen_shells:
                continue
            seen_shells.add(shell_hash)
            solid_maker = BRepBuilderAPI_MakeSolid(shell_candidate)
            solid = solid_maker.Solid() if hasattr(solid_maker, "Solid") else solid_maker.Shape()
            if _sb_is_null(solid):
                continue
            # 关键校验：BRepBuilderAPI_MakeSolid 在开放壳上可能返回 SHELL，
            # 不能将其当作“实体化成功”。
            if int(solid.ShapeType()) != int(TopAbs_SOLID):
                if logger:
                    _sb_log(
                        logger,
                        f"Sewing诊断 tol={sew_tol:.6g}: MakeSolid 返回非实体 type={int(solid.ShapeType())}，跳过该候选壳。",
                    )
                continue
            try:
                breplib_OrientClosedSolid(solid)
            except Exception:
                pass
            analyzer = BRepCheck_Analyzer(solid)
            if analyzer.IsValid():
                # 检查拓扑自由边：即使 BRepCheck 通过，开放壳生成的 Solid 也可能有物理间隙
                topo_free = _sb_count_topological_free_edges(solid)
                if topo_free == 0:
                    # 完全闭合，直接返回
                    if logger:
                        _sb_log(logger, f"Sewing tol={sew_tol:.6g}: 实体化成功，自由边=0 (完全闭合)")
                    return solid
                # 有自由边但 BRepCheck 通过，保存为候选并继续尝试更高容差
                if best_candidate is None or topo_free < best_candidate[1]:
                    best_candidate = (solid, topo_free)
                if logger:
                    _sb_log(logger, f"Sewing tol={sew_tol:.6g}: BRepCheck 通过但仍有 {topo_free} 条自由边，继续尝试更高容差")
                continue
            try:
                solid_fix = ShapeFix_Solid()
                solid_fix.Init(solid)
                solid_fix.Perform()
                fixed_solid = solid_fix.Solid()
                if not _sb_is_null(fixed_solid):
                    if int(fixed_solid.ShapeType()) != int(TopAbs_SOLID):
                        if logger:
                            _sb_log(
                                logger,
                                f"Sewing诊断 tol={sew_tol:.6g}: ShapeFix_Solid 返回非实体 type={int(fixed_solid.ShapeType())}，跳过。",
                            )
                        continue
                    try:
                        breplib_OrientClosedSolid(fixed_solid)
                    except Exception:
                        pass
                    fixed_analyzer = BRepCheck_Analyzer(fixed_solid)
                    if fixed_analyzer.IsValid():
                        topo_free = _sb_count_topological_free_edges(fixed_solid)
                        if topo_free == 0:
                            if logger:
                                _sb_log(logger, f"Sewing tol={sew_tol:.6g}: ShapeFix_Solid 修复后成功，自由边=0")
                            return fixed_solid
                        if best_candidate is None or topo_free < best_candidate[1]:
                            best_candidate = (fixed_solid, topo_free)
                        if logger:
                            _sb_log(logger, f"Sewing tol={sew_tol:.6g}: ShapeFix_Solid 修复后仍有 {topo_free} 条自由边，继续")
                        continue
                    if logger and (free_edges <= 0 or sew_tol >= 0.2):
                        _sb_log(
                            logger,
                            f"Solid诊断 tol={sew_tol:.6g}: solid_valid={analyzer.IsValid()}, "
                            f"fixed_solid_valid={fixed_analyzer.IsValid()}, "
                            f"invalid_faces={_sb_collect_invalid_face_statuses(fixed_solid)}",
                        )
            except Exception:
                pass

    # 所有容差都已尝试，返回自由边数量最少的候选（如有）
    if best_candidate is not None:
        best_solid, best_free = best_candidate
        if logger:
            _sb_log(logger, f"Sewing 完成（最优候选），剩余自由边={best_free}，几何间隙仍存在")
        return best_solid

    attempted_text = ", ".join(f"{tol:.6g}:{free}" for tol, free in attempted)
    raise RuntimeError(f"缝合后实体校验失败，尝试容差/自由边 = {attempted_text}")


def _sb_detect_interface_faces(blade_shell, root_shape, tolerance, logger=None):
    """自动检测 root / shroud 接口面。支持平面与真实 BSpline 接口面。"""
    from OCC.Core.BRepAdaptor import BRepAdaptor_Surface

    candidates = []
    for face in _sb_extract_faces(root_shape):
        try:
            surface = BRepAdaptor_Surface(face, True)
            section = _sb_make_section(blade_shell, face, tolerance)
            if float(section["length"]) <= max(float(tolerance) * 50.0, 1.0):
                continue
            center = _sb_face_center(face)
            candidates.append(
                {
                    "face": face,
                    "center": center,
                    "z": float(center.Z()),
                    "section_length": section["length"],
                    "surface_type": int(surface.GetType()),
                }
            )
        except Exception:
            continue
    if not candidates:
        raise RuntimeError("未检测到与 blade shell 相交的 root/shroud 平面接口")
    candidates.sort(key=lambda item: item["z"])
    if len(candidates) == 1:
        return [candidates[0]]
    selected = [candidates[0], candidates[-1]]
    if _sb_shape_hash(selected[0]["face"]) == _sb_shape_hash(selected[1]["face"]):
        return [selected[0]]
    return selected


def _sb_extract_component_for_face(shape, target_face):
    """Extract the enclosing solid/shell component that owns the target interface face."""
    from OCC.Core.TopAbs import TopAbs_SHELL, TopAbs_SOLID
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods as topo_cast

    target_hash = _sb_shape_hash(target_face)
    for shape_type, caster in ((TopAbs_SOLID, topo_cast.Solid), (TopAbs_SHELL, topo_cast.Shell)):
        exp = TopExp_Explorer(shape, shape_type)
        while exp.More():
            try:
                component = caster(exp.Current())
                if any(_sb_shape_hash(face) == target_hash for face in _sb_extract_faces(component)):
                    return component
            except Exception:
                pass
            exp.Next()
    raise RuntimeError("无法定位接口面所属的 root/shroud 组件")


def _sb_build_surface_blend_sequential(blade_shape, root_shape, candidates, radius, tolerance, logger=None):
    """Fallback path: process multiple interfaces one-by-one when simultaneous sewing fails."""
    current_shape = blade_shape
    interface_meta = []
    ordered_candidates = sorted(candidates, key=lambda item: float(item["z"]))
    for idx, candidate in enumerate(ordered_candidates, start=1):
        label = "Root" if len(ordered_candidates) == 1 or idx == 1 else "Shroud"
        component_shape = _sb_extract_component_for_face(root_shape, candidate["face"])
        current_shell = _sb_extract_outer_shell(current_shape)
        blender = SurfaceBlendFillet(current_shell, candidate["face"], radius, tolerance=tolerance)
        blender._prepare_geometry(
            interface_id=f"IF-{idx:02d}",
            interface_label=label,
            logger=logger,
        )
        _sb_log(logger, f"{label}: 同步缝合失败，切换为串行单接口过渡")
        current_shape, single_meta = blender.build(
            blade_context_shape=current_shape,
            root_context_shape=component_shape,
            logger=logger,
        )
        interface_meta.append(single_meta)
    return current_shape, {
        "interface_count": len(interface_meta),
        "interfaces": interface_meta,
        "tolerance": float(tolerance),
        "pipeline": "surface_blend_sequential_shell_first",
    }


def _sb_preview_items_from_preparation(prep):
    """将单接口准备结果转换为预览图元。

    默认只显示截线、blade/root footprint 和 LE/TE 特征点。
    设置环境变量 BLADE_PREVIEW_GUIDES=1 可额外显示 guide curves（调试用）。
    """
    import os

    items = []
    colors = {
        "section": (1.0, 0.2, 0.2),
        "blade": (0.2, 0.7, 1.0),
        "root": (1.0, 0.7, 0.1),
        "guide": (0.2, 1.0, 0.3),
        "feature": (1.0, 0.0, 1.0),
    }
    items.append(
        {
            "shape": prep["section_wire"],
            "label": f"{prep['interface_label']} 截线",
            "color": colors["section"],
            "width": 3.0,
        }
    )
    items.append(
        {
            "shape": prep.get("preview_blade_projected_wire", prep["blade_projected_wire"]),
            "label": f"{prep['interface_label']} blade footprint",
            "color": colors["blade"],
            "width": 3.5,
        }
    )
    items.append(
        {
            "shape": prep.get("preview_root_offset_wire", prep["root_offset_wire"]),
            "label": f"{prep['interface_label']} root footprint",
            "color": colors["root"],
            "width": 3.0,
        }
    )
    for name in ("LE", "TE"):
        items.append(
            {
                "shape": prep["feature_vertices"][name],
                "label": f"{prep['interface_label']} {name}",
                "color": colors["feature"],
                "width": 6.0,
            }
        )
    show_guides = os.environ.get("BLADE_PREVIEW_GUIDES", "").strip().lower() in {"1", "true", "yes", "on"}
    if show_guides:
        preview_guide_items = list(prep.get("preview_guide_items") or [])
        if preview_guide_items:
            for payload in preview_guide_items:
                if payload.get("shape") is None:
                    continue
                items.append(
                    {
                        "shape": payload["shape"],
                        "label": payload.get("label", f"{prep['interface_label']} Guide"),
                        "color": payload.get("color", colors["guide"]),
                        "width": payload.get("width", 2.5),
                        "kind": payload.get("kind", "guide"),
                    }
                )
        else:
            for idx, guide_edge in enumerate(prep.get("preview_guides") or [], start=1):
                items.append(
                    {
                        "shape": guide_edge,
                        "label": f"{prep['interface_label']} Guide {idx}",
                        "color": colors["guide"],
                        "width": 2.5,
                        "kind": "guide",
                    }
                )
        for payload in list(prep.get("preview_lambda_sections") or []):
            if payload.get("shape") is None:
                continue
            items.append(
                {
                    "shape": payload["shape"],
                    "label": payload.get("label", f"{prep['interface_label']} λ"),
                    "color": payload.get("color", (0.15, 0.95, 0.95)),
                    "width": payload.get("width", 1.4),
                    "kind": payload.get("kind", "lambda_section"),
                }
            )
    return items


def _sb_segment_intersect_2d(a0, a1, b0, b1):
    """判断两个 2D 线段是否在内部相交（排除端点重合）。"""
    import numpy as np

    def _cross(u, v):
        return float(u[0] * v[1] - u[1] * v[0])

    r = np.asarray(a1, dtype=float) - np.asarray(a0, dtype=float)
    s = np.asarray(b1, dtype=float) - np.asarray(b0, dtype=float)
    denom = _cross(r, s)
    if abs(denom) <= 1.0e-12:
        return False
    qp = np.asarray(b0, dtype=float) - np.asarray(a0, dtype=float)
    t_val = _cross(qp, s) / denom
    u_val = _cross(qp, r) / denom
    return (1.0e-8 < t_val < 1.0 - 1.0e-8) and (1.0e-8 < u_val < 1.0 - 1.0e-8)


def _sb_count_self_intersections_2d(points_2d):
    """统计闭合 2D 折线自交数量。"""
    import numpy as np

    if points_2d is None:
        return 0
    arr = np.asarray(points_2d, dtype=float)
    if len(arr) < 4:
        return 0
    if np.linalg.norm(arr[0] - arr[-1]) <= 1.0e-9:
        arr = arr[:-1]
    n = len(arr)
    if n < 4:
        return 0
    count = 0
    for i in range(n):
        a0 = arr[i]
        a1 = arr[(i + 1) % n]
        for j in range(i + 1, n):
            if abs(i - j) <= 1:
                continue
            if i == 0 and j == n - 1:
                continue
            b0 = arr[j]
            b1 = arr[(j + 1) % n]
            if _sb_segment_intersect_2d(a0, a1, b0, b1):
                count += 1
    return int(count)


def _sb_polyline_corner_metrics(points):
    """计算折线最小转角与尖角计数。"""
    import math
    import numpy as np

    if not points or len(points) < 3:
        return {
            "min_angle_deg": None,
            "min_angle_idx": None,
            "corner_lt170": 0,
        }
    arr = np.asarray([[pt.X(), pt.Y(), pt.Z()] for pt in points], dtype=float)
    if len(arr) >= 2 and np.linalg.norm(arr[0] - arr[-1]) <= 1.0e-9:
        arr = arr[:-1]
    n = len(arr)
    if n < 3:
        return {
            "min_angle_deg": None,
            "min_angle_idx": None,
            "corner_lt170": 0,
        }
    min_angle = None
    min_idx = None
    corner_lt170 = 0
    for idx in range(n):
        prev_pt = arr[(idx - 1) % n]
        curr_pt = arr[idx]
        next_pt = arr[(idx + 1) % n]
        v1 = prev_pt - curr_pt
        v2 = next_pt - curr_pt
        l1 = float(np.linalg.norm(v1))
        l2 = float(np.linalg.norm(v2))
        if l1 <= 1.0e-9 or l2 <= 1.0e-9:
            continue
        cos_theta = float(np.dot(v1, v2) / (l1 * l2))
        cos_theta = max(-1.0, min(1.0, cos_theta))
        angle_deg = float(math.degrees(math.acos(cos_theta)))
        if angle_deg < 170.0:
            corner_lt170 += 1
        if min_angle is None or angle_deg < min_angle:
            min_angle = angle_deg
            min_idx = idx
    return {
        "min_angle_deg": min_angle,
        "min_angle_idx": min_idx,
        "corner_lt170": corner_lt170,
    }


def _sb_planarity_deviation(points):
    """返回点列相对最佳拟合平面的偏差统计。"""
    import numpy as np

    if not points or len(points) < 3:
        return {"max_dev": 0.0, "mean_dev": 0.0}
    arr = np.asarray([[pt.X(), pt.Y(), pt.Z()] for pt in points], dtype=float)
    if len(arr) >= 2 and np.linalg.norm(arr[0] - arr[-1]) <= 1.0e-9:
        arr = arr[:-1]
    if len(arr) < 3:
        return {"max_dev": 0.0, "mean_dev": 0.0}
    center = arr.mean(axis=0)
    _, _, vh = np.linalg.svd(arr - center, full_matrices=False)
    normal = vh[-1]
    dev = np.abs((arr - center) @ normal)
    return {
        "max_dev": float(dev.max()),
        "mean_dev": float(dev.mean()),
    }


def _sb_wire_face_transitions(points, blade_faces):
    """统计蓝线沿 blade face 的切换位置。"""
    if not points or len(points) < 2:
        return []
    face_by_hash = {_sb_shape_hash(face): face for face in blade_faces}
    ids = []
    for point in points:
        face = _sb_find_nearest_face(point, blade_faces)
        ids.append(_sb_shape_hash(face) if face is not None else None)
    transitions = []
    for idx in range(len(ids)):
        nxt = (idx + 1) % len(ids)
        if ids[idx] == ids[nxt]:
            continue
        z0 = None
        z1 = None
        if ids[idx] in face_by_hash:
            z0 = float(_sb_face_center(face_by_hash[ids[idx]]).Z())
        if ids[nxt] in face_by_hash:
            z1 = float(_sb_face_center(face_by_hash[ids[nxt]]).Z())
        transitions.append(
            {
                "idx": int(idx),
                "from": ids[idx],
                "to": ids[nxt],
                "from_z": z0,
                "to_z": z1,
            }
        )
    return transitions


def _sb_log_preview_curve_diagnostics(prep, blade_shell, logger=None):
    """输出预览曲线诊断信息（不改变几何结果）。"""
    if logger is None:
        return
    try:
        blue_wire = prep.get("preview_blade_projected_wire", prep["blade_projected_wire"])
        orange_wire = prep.get("preview_root_offset_wire", prep["root_offset_wire"])
        blue_points, _, _, _ = _sb_sample_wire(_sb_wire_edges(blue_wire), samples_per_edge=14)
        orange_points, _, _, _ = _sb_sample_wire(_sb_wire_edges(orange_wire), samples_per_edge=14)
        frame = prep["frame"]
        blue_2d = _sb_project_points_to_frame(blue_points, frame)
        orange_2d = _sb_project_points_to_frame(orange_points, frame)

        blue_self = _sb_count_self_intersections_2d(blue_2d)
        orange_self = _sb_count_self_intersections_2d(orange_2d)
        blue_corner = _sb_polyline_corner_metrics(blue_points)
        orange_corner = _sb_polyline_corner_metrics(orange_points)
        blue_plane = _sb_planarity_deviation(blue_points)
        orange_plane = _sb_planarity_deviation(orange_points)

        blade_faces = _sb_extract_faces(blade_shell)
        transitions = _sb_wire_face_transitions(blue_points, blade_faces)
        offset_values = list(prep.get("offset_values") or [])

        offset_text = "n/a"
        if len(offset_values) >= 2:
            import numpy as np

            arr = np.asarray(offset_values, dtype=float)
            jumps = np.abs(np.roll(arr, -1) - arr)
            jump_threshold = max(0.2, float(prep.get("radius", 0.0)) * 0.08)
            jump_idx = int(np.argmax(jumps))
            offset_text = (
                f"min={float(arr.min()):.4f}, max={float(arr.max()):.4f}, "
                f"mean={float(arr.mean()):.4f}, max_jump={float(jumps[jump_idx]):.4f}@{jump_idx}, "
                f"jump>{jump_threshold:.3f}={int((jumps > jump_threshold).sum())}"
            )

        def _angle_text(payload):
            if payload["min_angle_deg"] is None:
                return "n/a"
            return f"{payload['min_angle_deg']:.3f}°@{payload['min_angle_idx']}"

        _sb_log(
            logger,
            f"{prep['interface_label']}: 预览诊断 蓝线 self_inter={blue_self}, "
            f"min_angle={_angle_text(blue_corner)}, corner<170={blue_corner['corner_lt170']}, "
            f"plane_dev(max/mean)={blue_plane['max_dev']:.4f}/{blue_plane['mean_dev']:.4f} mm",
        )
        _sb_log(
            logger,
            f"{prep['interface_label']}: 预览诊断 橙线 self_inter={orange_self}, "
            f"min_angle={_angle_text(orange_corner)}, corner<170={orange_corner['corner_lt170']}, "
            f"plane_dev(max/mean)={orange_plane['max_dev']:.4f}/{orange_plane['mean_dev']:.4f} mm",
        )
        _sb_log(
            logger,
            f"{prep['interface_label']}: 预览诊断 offset d(s): {offset_text}",
        )
        if transitions:
            preview = []
            for item in transitions[:8]:
                if item["from_z"] is None or item["to_z"] is None:
                    preview.append(f"{item['idx']}:{item['from']}->{item['to']}")
                else:
                    preview.append(f"{item['idx']}:z{item['from_z']:.3f}->z{item['to_z']:.3f}")
            tail = "" if len(transitions) <= 8 else f" ... +{len(transitions) - 8}"
            _sb_log(
                logger,
                f"{prep['interface_label']}: 预览诊断 蓝线面切换 {len(transitions)} 处: "
                + ", ".join(preview)
                + tail,
            )
    except Exception as exc:
        _sb_log(logger, f"{prep.get('interface_label', 'Interface')}: 预览诊断失败: {exc}")


class SurfaceBlendFillet:
    """基于 NURBS 曲面裁剪与多段桥接填充的单接口过渡算法。"""

    def __init__(self, blade_shell, root_face, radius, tolerance=1e-4, span_axis=None):
        """
        参数说明：
        - blade_shell: 叶身片体（TopoDS_Shell / TopoDS_Face / TopoDS_Shape）。
        - root_face: 叶根或围带顶面（TopoDS_Face）。
        - radius: 用户输入的传统圆角半径，在本算法中解释为基础偏移距离。
        - tolerance: 计算容差，默认 1e-4。
        """
        self.blade_shell = blade_shell
        self.root_face = root_face
        self.radius = float(radius)
        self.tolerance = float(tolerance)
        self.span_axis = span_axis
        self._prepared = None

    def _prepare_geometry(self, interface_id="IF-01", interface_label="Interface", logger=None):
        """生成截线、双侧 trimming footprint 以及预览分段信息。"""
        from core.algo.footprint_builder import build_dual_footprints
        from core.algo.section_solver import solve_interface_section
        from core.algo.segmenter import build_interface_segments

        if self.radius <= 0.0:
            raise ValueError("基础偏移距离必须大于 0")

        section_result = solve_interface_section(
            self.blade_shell,
            self.root_face,
            self.tolerance,
            span_axis=self.span_axis,
            interface_id=interface_id,
            interface_label=interface_label,
            logger=logger,
        )
        footprint_result = build_dual_footprints(
            self.blade_shell,
            section_result,
            self.radius,
            self.tolerance,
            logger=logger,
        )
        segment_result = build_interface_segments(
            section_result,
            footprint_result,
            self.radius,
            logger=logger,
        )

        # Use split footprint as cutter and a smoothed display wire for preview.
        blade_split_wire = footprint_result.preview_blade_wire
        blade_split_source = str(footprint_result.metadata.get("split_wire_source", "preview_direct"))
        if _sb_is_null(blade_split_wire):
            blade_split_wire = footprint_result.blade_wire
            blade_split_source = "legacy_projected"
        blade_display_wire = footprint_result.preview_blade_display_wire
        if _sb_is_null(blade_display_wire):
            blade_display_wire = blade_split_wire

        prepared = {
            "interface_id": interface_id,
            "interface_label": interface_label,
            "radius": self.radius,
            "section_wire": section_result.section_wire,
            "section_edges": section_result.section_edges,
            "section_points": section_result.section_points,
            "section_center": section_result.section_center,
            "section_segments": section_result.section_segments,
            "frame": section_result.frame,
            "root_face": self.root_face,
            # IMPORTANT:
            # Split uses strict cutter wire; preview uses smoothed display wire.
            "root_offset_wire": footprint_result.preview_support_wire,
            "blade_projected_wire": blade_split_wire,
            "blade_split_wire": blade_split_wire,
            "blade_split_source": blade_split_source,
            "preview_root_offset_wire": footprint_result.preview_support_wire,
            "preview_blade_projected_wire": blade_display_wire,
            "blade_display_wire_source": footprint_result.metadata.get("display_wire_source"),
            # Keep legacy wires for debugging/regression comparison.
            "legacy_root_offset_wire": footprint_result.support_wire,
            "legacy_blade_projected_wire": footprint_result.blade_wire,
            "blade_segments": segment_result.blade_segments,
            "root_segments": segment_result.support_segments,
            "feature_points": section_result.feature_points,
            "feature_vertices": segment_result.feature_vertices,
            "preview_guides": segment_result.preview_guides,
            "preview_guide_items": list(segment_result.preview_guide_items),
            "preview_lambda_sections": list(segment_result.preview_lambda_sections),
            "offset_values": footprint_result.offset_values,
            "footprint_source": "preview_pointwise_projected",
            "guide_mode": segment_result.metadata.get("guide_mode", "legacy_bridge"),
        }
        self._prepared = prepared
        _sb_log_preview_curve_diagnostics(prepared, self.blade_shell, logger=logger)
        _sb_log(
            logger,
            f"{interface_label}: section length {section_result.metadata['section_length']:.3f} mm, "
            f"blade/root footprints ready (split={blade_split_source}, display={prepared.get('blade_display_wire_source')})",
        )
        return prepared

        section_points_2d = _sb_project_points_to_frame(section_points, frame)
        root_offset_2d = _sb_offset_closed_polyline(section_points_2d, offset_values)
        root_offset_points = _sb_local_uv_to_point(root_offset_2d, frame)
        root_offset_wire = _sb_make_closed_wire(root_offset_points)
        if frame.get("frame_mode") != "plane":
            try:
                root_offset_wire = _sb_project_wire_to_face(
                    root_offset_wire,
                    self.root_face,
                    frame["normal"],
                )
            except Exception:
                # 对真实 BSpline 接口面，优先保证仍能看到/使用真实截线。
                root_offset_wire = section["wire"]

        elevated_points = []
        for point, distance in zip(section_points, offset_values):
            elevated_points.append(gp_Pnt(point.X(), point.Y(), point.Z() + float(distance)))
        elevated_wire = _sb_make_closed_wire(elevated_points)
        blade_projected_wire = _sb_project_wire_to_shell(elevated_wire, self.blade_shell)
        blade_projected_edges = _sb_wire_edges(blade_projected_wire)
        blade_points, _, _, _ = _sb_sample_wire(blade_projected_edges, samples_per_edge=14)
        root_points, _, _, _ = _sb_sample_wire(_sb_wire_edges(root_offset_wire), samples_per_edge=14)

        blade_segments = _sb_segment_loop(
            blade_points,
            frame,
            feature_points=section_feature_points,
        )
        root_segments = _sb_segment_loop(
            root_points,
            frame,
            orientation_sign=blade_segments["orientation_sign"],
            feature_points=section_feature_points,
        )
        preview_guides = []
        for name in ("LE", "SS", "TE", "PS"):
            blade_segment, root_segment = _sb_segment_alignment(
                blade_segments["segments"][name],
                root_segments["segments"][name],
            )
            preview_guides.append(
                _sb_make_bridge_curve(
                    blade_segment["points"][0],
                    root_segment["points"][0],
                    frame["normal"],
                    self.radius,
                )
            )

        feature_vertices = {}
        for name, point in section_feature_points.items():
            feature_vertices[name] = BRepBuilderAPI_MakeVertex(point).Vertex()

        prepared = {
            "interface_id": interface_id,
            "interface_label": interface_label,
            "radius": self.radius,
            "section_wire": section["wire"],
            "section_edges": section["edges"],
            "section_points": section_points,
            "section_center": _sb_face_center(self.root_face),
            "section_segments": section_segments,
            "frame": frame,
            "root_face": self.root_face,
            "root_offset_wire": root_offset_wire,
            "blade_projected_wire": blade_projected_wire,
            "blade_segments": blade_segments,
            "root_segments": root_segments,
            "feature_points": section_feature_points,
            "feature_vertices": feature_vertices,
            "preview_guides": preview_guides,
            "offset_values": offset_values,
        }
        self._prepared = prepared
        _sb_log(
            logger,
            f"{interface_label}: 截线长度 {section['length']:.3f} mm，已生成 blade/root 双侧 footprint",
        )
        return prepared

    def preview_items(self, interface_id="IF-01", interface_label="Interface", logger=None):
        """仅生成预览图元，不执行缝合。"""
        prepared = self._prepared or self._prepare_geometry(
            interface_id=interface_id,
            interface_label=interface_label,
            logger=logger,
        )
        return _sb_preview_items_from_preparation(prepared)

    def build(self, blade_context_shape=None, root_context_shape=None, logger=None):
        """执行单接口曲面裁剪、四分段填充与缝合。"""
        blade_context = blade_context_shape if blade_context_shape is not None else self.blade_shell
        if root_context_shape is None:
            raise ValueError("SurfaceBlendFillet.build() 需要传入 root_context_shape 以完成壳体回拼")
        root_context = root_context_shape
        solid, meta = _sb_build_surface_blend(
            blade_context,
            root_context,
            [self._prepared or self._prepare_geometry(logger=logger)],
            self.tolerance,
            logger=logger,
        )
        return solid, meta["interfaces"][0] if meta.get("interfaces") else meta


def _sb_build_surface_blend(blade_shape, root_shape, preparations, tolerance, logger=None):
    """对一个或多个接口统一执行裁剪、填充和缝合。"""
    blade_shell = _sb_extract_outer_shell(blade_shape)

    blade_faces, blade_boundaries = _sb_split_blade_faces(
        blade_shell,
        preparations,
        tolerance,
        logger=logger,
    )
    root_faces, trimmed_root_faces, root_boundaries = _sb_trim_root_faces(root_shape, preparations, tolerance)

    blend_faces = []
    interface_meta = []
    guide_edge_cache = {}
    for prep in preparations:
        interface_id = prep["interface_id"]
        blade_boundary = blade_boundaries[interface_id]
        root_boundary = root_boundaries[interface_id]
        blade_segments = _sb_segment_boundary_edges(
            blade_boundary,
            prep["frame"],
            feature_points=prep["feature_points"],
        )
        root_segments = _sb_segment_boundary_edges(
            root_boundary,
            prep["frame"],
            feature_points=prep["feature_points"],
            orientation_sign=blade_segments["orientation_sign"],
        )
        root_support_face = trimmed_root_faces[interface_id]
        segment_meta = []
        for name in ("PS", "LE", "SS", "TE"):
            blade_segment, root_segment = _sb_segment_alignment(
                blade_segments["segments"][name],
                root_segments["segments"][name],
            )
            # Use exact edge endpoints for guide edges to ensure
            # shared-edge wire loops close without vertex gaps.
            _be = list(blade_segment.get("edges") or [])
            _re = list(root_segment.get("edges") or [])
            _bs = _sb_edge_endpoints(_be[0])[0] if _be else blade_segment["points"][0]
            _bend = _sb_edge_endpoints(_be[-1])[1] if _be else blade_segment["points"][-1]
            _rs = _sb_edge_endpoints(_re[0])[0] if _re else root_segment["points"][0]
            _rend = _sb_edge_endpoints(_re[-1])[1] if _re else root_segment["points"][-1]
            guide_start = _sb_get_shared_guide_edge(
                guide_edge_cache,
                _bs,
                _rs,
                prep["frame"]["normal"],
                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
            )
            guide_end = _sb_get_shared_guide_edge(
                guide_edge_cache,
                _bend,
                _rend,
                prep["frame"]["normal"],
                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
            )
            face, root_continuity = _sb_build_fill_face(
                blade_faces,
                root_support_face,
                blade_segment,
                root_segment,
                prep["frame"]["normal"],
                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
                tolerance=tolerance,
                guide_start=guide_start,
                guide_end=guide_end,
            )
            blend_faces.append(face)
            segment_meta.append(
                {
                    "segment": name,
                    "root_continuity": root_continuity,
                    "blade_continuity": "G2",
                    "guide_continuity": "C0",
                }
            )
        interface_meta.append(
            {
                "interface_id": interface_id,
                "label": prep["interface_label"],
                "segment_count": len(segment_meta),
                "segments": segment_meta,
            }
        )
        _sb_log(logger, f"{prep['interface_label']}: 已生成 4 张过渡面")

    solid = _sb_sew_and_make_solid(blade_faces, root_faces, blend_faces, tolerance, logger=logger)
    return solid, {
        "interface_count": len(preparations),
        "interfaces": interface_meta,
        "tolerance": float(tolerance),
    }


def preview_surface_blend_boundaries(
    blade_shape,
    root_shape,
    radius,
    tolerance=1.0e-4,
    logger=None,
    span_axis=None,
):
    """预览截线、双侧 footprint、分段点和引导线。"""
    blade_shape = _sb_unify_same_domain(blade_shape)
    root_shape = _sb_unify_same_domain(root_shape)
    blade_shell = _sb_extract_outer_shell(blade_shape)
    candidates = _sb_detect_interface_faces(blade_shell, root_shape, tolerance, logger=logger)

    items = []
    for idx, candidate in enumerate(candidates, start=1):
        if len(candidates) == 1:
            label = "Root"
        else:
            label = "Root" if idx == 1 else "Shroud"
        blender = SurfaceBlendFillet(
            blade_shell,
            candidate["face"],
            radius,
            tolerance=tolerance,
            span_axis=span_axis,
        )
        items.extend(
            blender.preview_items(
                interface_id=f"IF-{idx:02d}",
                interface_label=label,
                logger=logger,
            )
        )
    return items


def apply_surface_blend_transition(
    blade_shape,
    root_shape,
    radius,
    tolerance=1.0e-4,
    logger=None,
    span_axis=None,
):
    """装配层入口：自动识别 root/shroud 接口并生成最终实体。"""
    if radius is None or float(radius) <= 0.0:
        return blade_shape, {"interface_count": 0, "interfaces": [], "tolerance": float(tolerance)}
    if _sb_is_null(blade_shape) or _sb_is_null(root_shape):
        raise ValueError("blade_shape / root_shape 不能为空")

    blade_shape = _sb_unify_same_domain(blade_shape)
    root_shape = _sb_unify_same_domain(root_shape)
    blade_shell = _sb_extract_outer_shell(blade_shape)

    candidates = _sb_detect_interface_faces(blade_shell, root_shape, tolerance, logger=logger)
    preparations = []
    for idx, candidate in enumerate(candidates, start=1):
        label = "Root" if len(candidates) == 1 or idx == 1 else "Shroud"
        blender = SurfaceBlendFillet(
            blade_shell,
            candidate["face"],
            radius,
            tolerance=tolerance,
            span_axis=span_axis,
        )
        preparations.append(
            blender._prepare_geometry(
                interface_id=f"IF-{idx:02d}",
                interface_label=label,
                logger=logger,
            )
        )
        _sb_log(logger, f"{label}: 已识别到有效接口面，准备进入曲面裁剪与缝合阶段")

    solid, meta = _sb_build_surface_blend(
        blade_shape,
        root_shape,
        preparations,
        tolerance,
        logger=logger,
    )
    _sb_log(logger, f"SurfaceBlendFillet: 完成 {meta['interface_count']} 个接口的 G2/G1 过渡重构")
    return solid, meta
