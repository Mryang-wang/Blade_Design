# -*- coding: utf-8 -*-
import os

try:
    from OCC.Core.gp import gp_Pnt, gp_Ax2, gp_Dir, gp_Vec
    from OCC.Core.TColgp import TColgp_Array1OfPnt
    from OCC.Core.GeomAPI import GeomAPI_PointsToBSpline
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
    from OCC.Core.BRep import BRep_Builder
    from OCC.Core.TopoDS import TopoDS_Compound
    from OCC.Core.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    from OCC.Core.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCC.Core.Interface import Interface_Static
    
    # XCAF / PMI 相关模块
    from OCC.Core.STEPCAFControl import STEPCAFControl_Writer
    from OCC.Core.XCAFApp import XCAFApp_Application
    from OCC.Core.TDocStd import TDocStd_Document
    from OCC.Core.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_Dimension
    from OCC.Core.XCAFDimTolObjects import (
        XCAFDimTolObjects_DimensionObject,
        XCAFDimTolObjects_DimensionType
    )
    from OCC.Core.TCollection import TCollection_ExtendedString, TCollection_HAsciiString
    from OCC.Core.TDataStd import TDataStd_Name, TDataStd_Comment
    
except Exception as e:
    raise ImportError("pythonocc-core is required. Please install pythonocc-core in your environment.") from e


# 安全包装文本，避免 OCC 对 Unicode 的兼容问题
def _safe_ext_string(text):
    """
    安全创建 TCollection_ExtendedString，兼容 pythonocc 7.8+。
    转为 ASCII 以避免 Unicode 相关崩溃。
    """
    try:
        # 转为 ASCII 安全字符串
        safe_text = str(text).encode('ascii', 'replace').decode('ascii')
        return TCollection_ExtendedString(safe_text)
    except Exception:
        # 兜底：使用空字符串
        return TCollection_ExtendedString("")


# 根据 Blade3D 生成 OCC 形体
def generate_occ_shape(blade, verbose=False):
    """
    从 Blade3D 对象生成 OpenCASCADE TopoDS_Shape。
    """
    # 收集截面线框
    wires = []
    try:
        for z, section in blade.sections:
            # 组装截面点列表
            pts_list = []
            for x, y in zip(section.x_coords, section.y_coords):
                pts_list.append(gp_Pnt(float(x), float(y), float(z)))

            # 构造 OCC 点数组
            occ_points = TColgp_Array1OfPnt(1, len(pts_list))
            for i, p in enumerate(pts_list):
                occ_points.SetValue(i+1, p)

            try:
                # 拟合样条并生成线框
                bspline = GeomAPI_PointsToBSpline(occ_points).Curve()
                edge = BRepBuilderAPI_MakeEdge(bspline).Edge()
                wire = BRepBuilderAPI_MakeWire(edge).Wire()
                wires.append(wire)
                if verbose:
                    print(f"Created wire at z={z} with {len(pts_list)} points")
            except Exception as e:
                print(f"Error creating wire at z={z}: {e}")
                return None

    except Exception as e:
        print(f"Error in wire generation loop: {e}")
        return None

    # 线框数量不足则无法放样
    if len(wires) < 2:
        print(f"Error: Not enough wires generated. Only {len(wires)} wires available.")
        return None

    try:
        # 放样生成实体
        if verbose:
            print(f"Creating loft with {len(wires)} wires...")
        generator = BRepOffsetAPI_ThruSections(True, False, 1.0e-4)
        for wire in wires:
            generator.AddWire(wire)

        if verbose:
            print("Building loft shape...")
        generator.Build()
        shape = generator.Shape()
        if verbose:
            print("Shape generated successfully.")
        return shape

    except Exception as e:
        print(f"Error during shape generation: {e}")
        return None


# 写出 PMI 伴随文本文件（技术要求与尺寸）
def _write_pmi_companion_file(step_path, tech_text, dimensions):
    if not tech_text and not dimensions:
        return None

    # 生成 PMI 文件路径
    step_dir = os.path.dirname(step_path)
    step_base = os.path.splitext(os.path.basename(step_path))[0]
    pmi_name = f"{step_base}_PMI.txt"
    
    if os.path.basename(step_dir).lower() == "geometry":
        pmi_dir = os.path.join(os.path.dirname(step_dir), "PMI")
    else:
        pmi_dir = os.path.join(step_dir, "PMI")
    os.makedirs(pmi_dir, exist_ok=True)
    pmi_path = os.path.join(pmi_dir, pmi_name)

    # 组织输出内容
    lines = []
    lines.append("=" * 60)
    lines.append("BLADE PMI DATA (Companion File)")
    lines.append("=" * 60)
    lines.append("")
    lines.append("-" * 60)
    lines.append("TECHNICAL REQUIREMENTS:")
    lines.append("-" * 60)
    if tech_text:
        for line in str(tech_text).splitlines():
            lines.append(line)
    else:
        lines.append("None")
    lines.append("")
    lines.append("-" * 60)
    lines.append("DIMENSIONS:")
    lines.append("-" * 60)

    if dimensions:
        for idx, dim_data in enumerate(dimensions, 1):
            name = str(dim_data.get("name", "Dimension"))
            value = float(dim_data.get("value", 0.0))
            unit = str(dim_data.get("unit", "")).strip()
            dim_type = str(dim_data.get("dim_type", "")).strip()
            lines.append(f"{idx}. {name}")
            lines.append(f"   Value: {value:.3f} {unit}")
            lines.append("")
    else:
        lines.append("None")

    lines.append("=" * 60)

    try:
        # 写入文件
        with open(pmi_path, "w", encoding="utf-8", newline="\n") as f:
            f.write("\n".join(lines))
        return pmi_path
    except Exception as e:
        print(f"Failed to write PMI companion file: {e}")
        return None


# PMI 辅助函数
# 解析线性/角度尺寸类型枚举
def _resolve_dim_types():
    try:
        dim_type_linear = XCAFDimTolObjects_DimensionType.XCAFDimTolObjects_DimensionType_Location_LinearDistance
        dim_type_angular = XCAFDimTolObjects_DimensionType.XCAFDimTolObjects_DimensionType_Location_Angular
        return dim_type_linear, dim_type_angular
    except AttributeError:
        # 兼容旧版本 pythonocc
        return (
            XCAFDimTolObjects_DimensionType.XCAFDimTolObjects_DimensionType_Location_LinearDistance,
            XCAFDimTolObjects_DimensionType.XCAFDimTolObjects_DimensionType_Location_Angular
        )

# 根据标注点构建参考平面
def _build_plane(points, is_angular):
    p1 = gp_Pnt(float(points[0][0]), float(points[0][1]), float(points[0][2]))
    p2 = gp_Pnt(float(points[1][0]), float(points[1][1]), float(points[1][2]))
    if is_angular and len(points) >= 3:
        # 角度尺寸：使用三点法向
        p3 = gp_Pnt(float(points[2][0]), float(points[2][1]), float(points[2][2]))
        v1 = gp_Vec(p1, p2)
        v2 = gp_Vec(p1, p3)
        v = v1.Crossed(v2)
        if v.Magnitude() > 1e-6:
            return gp_Ax2(p1, gp_Dir(v))
    
    # 线性尺寸：选择合适的标注平面
    dx = abs(p2.X() - p1.X())
    dy = abs(p2.Y() - p1.Y())
    dz = abs(p2.Z() - p1.Z())
    if dz >= max(dx, dy):
        return gp_Ax2(p1, gp_Dir(1, 0, 0))  # 近似 YZ 平面
    return gp_Ax2(p1, gp_Dir(0, 0, 1))  # XY 平面

# 构建标注展示形体（边/复合边）
def _build_presentation(points, is_angular, name):
    try:
        p1 = gp_Pnt(float(points[0][0]), float(points[0][1]), float(points[0][2]))
        p2 = gp_Pnt(float(points[1][0]), float(points[1][1]), float(points[1][2]))
        if not is_angular:
            # 线性尺寸：单条边
            return BRepBuilderAPI_MakeEdge(p1, p2).Edge()
        if len(points) < 3:
            return None
        # 角度尺寸：两条边构成复合体
        p3 = gp_Pnt(float(points[2][0]), float(points[2][1]), float(points[2][2]))
        edge1 = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
        edge2 = BRepBuilderAPI_MakeEdge(p1, p3).Edge()
        comp = TopoDS_Compound()
        builder = BRep_Builder()
        builder.MakeCompound(comp)
        builder.Add(comp, edge1)
        builder.Add(comp, edge2)
        return comp
    except Exception as e:
        print(f"Failed to build presentation for {name}: {e}")
        return None


# 控制 STEP 是否输出装配结构
def _apply_step_assembly_mode(force_single_part):
    value = 0 if force_single_part else 1
    try:
        Interface_Static.SetIVal("write.step.assembly", int(value))
        return
    except Exception:
        pass


def _count_shape_faces(shape):
    """统计 shape 中的面数，用于导出前后诊断。"""
    try:
        from OCC.Core.TopAbs import TopAbs_FACE
        from OCC.Core.TopExp import TopExp_Explorer
        count = 0
        explorer = TopExp_Explorer(shape, TopAbs_FACE)
        while explorer.More():
            count += 1
            explorer.Next()
        return count
    except Exception:
        return -1


def _validate_and_fix_shape_for_step(shape):
    """对要导出 STEP 的形体做 ShapeFix 修复，确保拓扑完整性。

    如果原始形体是无效实体（BRepCheck 不通过），尝试：
    1. ShapeFix_Shape 全局修复
    2. 提取内部 shell 直接导出（跳过实体化）
    3. 退回原始形体
    """
    try:
        from OCC.Core.TopAbs import TopAbs_SOLID, TopAbs_SHELL, TopAbs_FACE
        from OCC.Core.TopExp import TopExp_Explorer
        from OCC.Core.TopoDS import topods
        from OCC.Core.BRepCheck import BRepCheck_Analyzer
        from OCC.Core.ShapeFix import ShapeFix_Shape
    except Exception:
        return shape

    if shape is None or (hasattr(shape, "IsNull") and shape.IsNull()):
        return shape

    face_count = _count_shape_faces(shape)
    print(f"STEP export: input shape type={int(shape.ShapeType())}, face_count={face_count}")

    # 对 Solid 做 BRepCheck——如果通过，直接返回
    try:
        analyzer = BRepCheck_Analyzer(shape)
        if analyzer.IsValid():
            print("STEP export: shape passes BRepCheck, exporting as-is.")
            return shape
    except Exception:
        pass

    # 形体无效——尝试 ShapeFix_Shape 全局修复
    print("STEP export: shape FAILS BRepCheck, attempting ShapeFix_Shape ...")
    try:
        fixer = ShapeFix_Shape(shape)
        fixer.Perform()
        fixed = fixer.Shape()
        if fixed is not None and not fixed.IsNull():
            fixed_faces = _count_shape_faces(fixed)
            print(f"STEP export: ShapeFix_Shape result type={int(fixed.ShapeType())}, face_count={fixed_faces}")
            if fixed_faces >= face_count:
                try:
                    if BRepCheck_Analyzer(fixed).IsValid():
                        print("STEP export: ShapeFix_Shape produced valid shape.")
                        return fixed
                except Exception:
                    pass
                # 即使修复后仍无效，只要面数不减少就用修复后的版本
                print("STEP export: ShapeFix_Shape result still invalid but face count preserved, using it.")
                return fixed
    except Exception as fix_exc:
        print(f"STEP export: ShapeFix_Shape failed: {fix_exc}")

    # ShapeFix 失败或面数减少——如果原形体是 Solid，提取内部 shell 直接导出
    try:
        if int(shape.ShapeType()) == int(TopAbs_SOLID):
            explorer = TopExp_Explorer(shape, TopAbs_SHELL)
            shells = []
            while explorer.More():
                try:
                    shells.append(topods.Shell(explorer.Current()))
                except Exception:
                    pass
                explorer.Next()
            if shells:
                # 取面数最多的 shell
                best_shell = max(shells, key=lambda s: _count_shape_faces(s))
                shell_faces = _count_shape_faces(best_shell)
                print(f"STEP export: extracted shell with {shell_faces} faces from invalid solid, exporting shell.")
                return best_shell
    except Exception:
        pass

    print("STEP export: all fix attempts exhausted, exporting original shape as-is.")
    return shape


def _promote_shells_for_step(shape):
    """在 STEP 导出前尽量将闭合 shell 提升为 solid；失败时保留原 shape。"""
    try:
        from OCC.Core.TopAbs import TopAbs_SHELL, TopAbs_SOLID
        from OCC.Core.TopExp import TopExp_Explorer
        from OCC.Core.TopoDS import TopoDS_Compound, topods
        from OCC.Core.BRep import BRep_Builder
        from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
        from OCC.Core.BRepCheck import BRepCheck_Analyzer
        from OCC.Core.ShapeFix import ShapeFix_Solid
        from OCC.Core.BRepLib import breplib_OrientClosedSolid
    except Exception:
        return shape

    if shape is None or (hasattr(shape, "IsNull") and shape.IsNull()):
        return shape

    original_face_count = _count_shape_faces(shape)

    # 如果已经是有效 Solid，直接返回
    try:
        if int(shape.ShapeType()) == int(TopAbs_SOLID):
            try:
                if BRepCheck_Analyzer(shape).IsValid():
                    return shape
            except Exception:
                pass
            # Solid 但无效——不做 promote，交给 _validate_and_fix_shape_for_step 修复
            return shape
    except Exception:
        pass

    shells = []
    explorer = TopExp_Explorer(shape, TopAbs_SHELL)
    while explorer.More():
        try:
            shells.append(topods.Shell(explorer.Current()))
        except Exception:
            pass
        explorer.Next()
    if not shells:
        return shape

    solids = []
    for shell_shape in shells:
        try:
            solid_builder = BRepBuilderAPI_MakeSolid(shell_shape)
            solid_shape = solid_builder.Solid() if hasattr(solid_builder, "Solid") else solid_builder.Shape()
            try:
                breplib_OrientClosedSolid(solid_shape)
            except Exception:
                pass
            analyzer = BRepCheck_Analyzer(solid_shape)
            if not analyzer.IsValid():
                try:
                    fixer = ShapeFix_Solid(solid_shape)
                    fixer.Perform()
                    solid_shape = fixer.Solid()
                except Exception:
                    pass
                analyzer = BRepCheck_Analyzer(solid_shape)
            if not analyzer.IsValid():
                print("STEP export notice: shell promotion failed BRepCheck, keeping original shell export.")
                return shape
            # 验证面数未减少
            solid_face_count = _count_shape_faces(solid_shape)
            shell_face_count = _count_shape_faces(shell_shape)
            if solid_face_count < shell_face_count:
                print(
                    f"STEP export notice: solid promotion lost faces "
                    f"({shell_face_count} → {solid_face_count}), keeping original."
                )
                return shape
            solids.append(solid_shape)
        except Exception as exc:
            print(f"STEP export notice: shell promotion failed: {exc}")
            return shape

    if len(solids) == 1:
        return solids[0]
    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for solid_shape in solids:
        builder.Add(compound, solid_shape)
    return compound


# 导出 STEP 文件（支持 AP242 PMI）
def export_shape_to_step(
    shape,
    filename="blade.step",
    schema="AP214",
    tech_text=None,
    dimensions=None,
    enable_pmi=False,
    force_single_part=False,
):
    """
    使用 pythonocc-core 生成 STEP 文件。
    支持 AP214/AP203（仅几何）与 AP242（含 PMI）。
    """
    print(f"Generating STEP file: {filename} ...")
    if shape is None or (hasattr(shape, "IsNull") and shape.IsNull()):
        print("Error: Invalid shape.")
        return

    input_face_count = _count_shape_faces(shape)
    input_type = int(shape.ShapeType())
    print(f"STEP export input: type={input_type}, faces={input_face_count}")

    # 验证/修复形体拓扑 → 尝试 shell→solid 提升
    # 始终检查面数——如果处理后面数减少，退回原始形体
    export_shape = shape
    try:
        validated = _validate_and_fix_shape_for_step(shape)
        validated_faces = _count_shape_faces(validated)
        if validated_faces >= input_face_count:
            export_shape = validated
        else:
            print(f"STEP export: validation lost faces ({input_face_count}->{validated_faces}), keeping original.")
    except Exception as val_exc:
        print(f"STEP export: validation failed ({val_exc}), keeping original.")

    try:
        promoted = _promote_shells_for_step(export_shape)
        promoted_faces = _count_shape_faces(promoted)
        if promoted_faces >= input_face_count:
            export_shape = promoted
        else:
            print(f"STEP export: promotion lost faces ({input_face_count}->{promoted_faces}), keeping pre-promotion.")
    except Exception as promo_exc:
        print(f"STEP export: promotion failed ({promo_exc}), keeping pre-promotion shape.")

    final_faces = _count_shape_faces(export_shape)
    final_type = int(export_shape.ShapeType())
    print(f"STEP export final: type={final_type}, faces={final_faces}")

    _apply_step_assembly_mode(force_single_part)

    # 如果存在元数据，始终写出 PMI 伴随文件
    pmi_path = _write_pmi_companion_file(filename, tech_text, dimensions)
    if pmi_path:
        print(f"PMI companion file saved: {pmi_path}")

    # 规范化协议名称
    schema_upper = str(schema).upper()

    # 判断导出模式
    use_xcaf = enable_pmi and schema_upper == "AP242"

    if use_xcaf:
        _export_ap242_pmi(export_shape, filename, tech_text, dimensions, force_single_part=force_single_part)
    else:
        _export_basic_step(export_shape, filename, schema_upper, force_single_part=force_single_part)


# 导出 STEP 文件（支持 AP242 PMI）
def export_to_step(
    blade,
    filename="blade.step",
    schema="AP214",
    tech_text=None,
    dimensions=None,
    enable_pmi=False,
    force_single_part=False,
):
    """
    使用 pythonocc-core 生成 STEP 文件。
    支持 AP214/AP203（仅几何）与 AP242（含 PMI）。
    """
    # 先生成几何体
    shape = generate_occ_shape(blade)
    if not shape:
        print("Error: Failed to generate shape.")
        return
    export_shape_to_step(
        shape,
        filename,
        schema=schema,
        tech_text=tech_text,
        dimensions=dimensions,
        enable_pmi=enable_pmi,
        force_single_part=force_single_part,
    )


# 导出基础 STEP（无 PMI）
def _export_basic_step(shape, filename, schema_upper, force_single_part=False):
    from OCC.Core.TopAbs import TopAbs_SOLID, TopAbs_SHELL, TopAbs_COMPOUND, TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods

    schema_map = {
        "AP214": "AP214CD",
        "AP203": "AP203",
        "AP242": "AP242DIS",
    }
    occ_schema = schema_map.get(schema_upper, "AP214CD")

    face_count = _count_shape_faces(shape)
    shape_type = int(shape.ShapeType())
    print(f"STEP basic export: shape_type={shape_type}, face_count={face_count}, schema={occ_schema}")

    try:
        # 设置协议并写出几何
        Interface_Static.SetCVal("write.step.schema", occ_schema)
        _apply_step_assembly_mode(force_single_part)
        writer = STEPControl_Writer()

        # 对 Compound 逐子形体 Transfer，避免整体 Transfer 丢失子形体
        if shape_type == int(TopAbs_COMPOUND):
            from OCC.Core.TopoDS import TopoDS_Iterator
            iterator = TopoDS_Iterator(shape)
            child_count = 0
            all_ok = True
            while iterator.More():
                child = iterator.Value()
                child_type = int(child.ShapeType())
                child_faces = _count_shape_faces(child)
                status = writer.Transfer(child, STEPControl_AsIs)
                print(f"  STEP Transfer child #{child_count}: type={child_type}, faces={child_faces}, status={status}")
                if status != 1:
                    all_ok = False
                child_count += 1
                iterator.Next()
            if child_count == 0:
                # 空 Compound —— 退回整体 Transfer
                status = writer.Transfer(shape, STEPControl_AsIs)
                if status != 1:
                    print(f"STEP Transfer failed for empty compound (ErrorCode: {status})")
                    return
            elif not all_ok:
                print("STEP Transfer warning: some children failed to transfer")
        else:
            status = writer.Transfer(shape, STEPControl_AsIs)
            if status != 1:
                print(f"STEP Transfer failed (ErrorCode: {status})")
                return

        stat = writer.Write(filename)
        if stat == 1:
            import os
            file_size = os.path.getsize(filename) if os.path.exists(filename) else 0
            print(f"Successfully exported STEP to {filename} (size={file_size} bytes, input_faces={face_count})")
        else:
            print(f"Failed to write STEP file (ErrorCode: {stat})")
    except Exception as e:
        print(f"Basic STEP export failed: {e}")


# 导出 AP242 并嵌入 PMI 数据
def _export_ap242_pmi(shape, filename, tech_text, dimensions, force_single_part=False):
    try:
        print("[OCC] Starting AP242 PMI export...")
        
        # 1. 强制设置 Schema
        Interface_Static.SetCVal("write.step.schema", "AP242DIS")
        _apply_step_assembly_mode(force_single_part)
        
        # 2. 初始化 XCAF 文档
        app = XCAFApp_Application.GetApplication()
        doc = TDocStd_Document(_safe_ext_string("MDTV-XCAF"))
        app.NewDocument(_safe_ext_string("MDTV-XCAF"), doc)
        
        shape_tool = XCAFDoc_DocumentTool.ShapeTool(doc.Main())
        dim_tol_tool = XCAFDoc_DocumentTool.DimTolTool(doc.Main())
        notes_tool = XCAFDoc_DocumentTool.NotesTool(doc.Main())
        
        # 3. 添加形体
        shape_label = shape_tool.AddShape(shape)
        TDataStd_Name.Set(shape_label, _safe_ext_string("Blade"))
        
        # 4. 添加注释
        if tech_text:
            note_label = shape_label.NewChild()
            TDataStd_Comment.Set(note_label, _safe_ext_string(str(tech_text)))
            # 同步写入形体标签
            TDataStd_Comment.Set(shape_label, _safe_ext_string(str(tech_text)))
            
            if notes_tool:
                try:
                    notes_tool.AddNote(note_label, shape_label)
                except Exception as e:
                    print(f"[OCC] Note addition warning: {e}")

        # 5. 添加尺寸标注
        if dimensions:
            dim_type_linear, dim_type_angular = _resolve_dim_types()
            
            for dim_data in dimensions:
                try:
                    # 解析标注元数据
                    name = str(dim_data.get("name", "Dimension"))
                    value = float(dim_data.get("value", 0.0))
                    unit = str(dim_data.get("unit", "")).lower()
                    points = dim_data.get("points") or []
                    is_angular = ("deg" in unit) or (dim_data.get("dim_type") == "angular")
                    
                    if len(points) < 2:
                        continue

                    # 初始化标注对象并设置数值
                    dim_obj = XCAFDimTolObjects_DimensionObject()
                    dim_obj.SetSemanticName(TCollection_HAsciiString(name))
                    dim_obj.SetValue(value)
                    
                    # 设置尺寸类型
                    if is_angular:
                        dim_obj.SetType(dim_type_angular)
                    else:
                        dim_obj.SetType(dim_type_linear)

                    # 设置标注点
                    p1 = gp_Pnt(float(points[0][0]), float(points[0][1]), float(points[0][2]))
                    p2 = gp_Pnt(float(points[1][0]), float(points[1][1]), float(points[1][2]))
                    dim_obj.SetPoint(p1)
                    dim_obj.SetPoint2(p2)
                    
                    if is_angular and len(points) >= 3:
                        p3 = gp_Pnt(float(points[2][0]), float(points[2][1]), float(points[2][2]))
                        if hasattr(dim_obj, "SetPoint3"):
                            dim_obj.SetPoint3(p3)
                            
                    # 设置平面与展示形体
                    plane = _build_plane(points, is_angular)
                    dim_obj.SetPlane(plane)
                    
                    presentation = _build_presentation(points, is_angular, name)
                    if presentation:
                        dim_obj.SetPresentation(presentation, TCollection_HAsciiString(name))

                    # 设置文字附着点
                    dim_obj.SetPointTextAttach(gp_Pnt(
                        (p1.X() + p2.X()) * 0.5,
                        (p1.Y() + p2.Y()) * 0.5,
                        (p1.Z() + p2.Z()) * 0.5
                    ))

                    # 添加到公差/尺寸工具
                    dim_label = dim_tol_tool.AddDimension()
                    XCAFDoc_Dimension.Set(dim_label).SetObject(dim_obj)
                    dim_tol_tool.SetDimension(shape_label, dim_label)
                    
                    # 写入元数据
                    TDataStd_Name.Set(dim_label, _safe_ext_string(name))
                    TDataStd_Comment.Set(dim_label, _safe_ext_string(f"{value} {unit}"))
                    
                except Exception as e:
                    print(f"[OCC] Failed to add dimension {name}: {e}")

        # 6. 写出文件
        writer = STEPCAFControl_Writer()
        # 再次强制 Schema
        Interface_Static.SetCVal("write.step.schema", "AP242DIS")
        _apply_step_assembly_mode(force_single_part)
        
        # 启用导出选项
        writer.ChangeWriter().Model(True)
        writer.SetColorMode(True)
        writer.SetNameMode(True)
        writer.SetLayerMode(True)
        writer.SetPropsMode(True)
        
        if hasattr(writer, "SetDimTolMode"):
            writer.SetDimTolMode(True)
        if hasattr(writer, "SetMaterialMode"):
            writer.SetMaterialMode(True)

        print("[OCC] Transferring...")
        if not writer.Transfer(doc, STEPControl_AsIs):
            print("[OCC] Error: Transfer failed")
            return

        print(f"[OCC] Writing to {filename}...")
        status = writer.Write(filename)
        if status == 1:
            print(f"[OCC] Success: Exported to {filename}")
        else:
            print(f"[OCC] Error: Write failed with status {status}")

    except Exception as e:
        print(f"[OCC] Export Exception: {e}")
        import traceback
        traceback.print_exc()

