"""
文件用途：
- 作为 `fillet_algo` 的运行时编排层，负责多接口（Root/Shroud）裁切、补面尝试、失败回退与结果拼装。

函数分组说明：
- 面/边解析：`_resolve_face_in_shape`、`_resolve_face_in_faces`、`_count_boundary_edges`
- 补面降级：`_simplify_segment_for_fill`、`_build_minimal_fill_segment`、`_build_fill_face_with_fallbacks`
- 边界整理：`_extract_scored_free_boundary`、`_canonicalize_boundary_by_reference`
- 裁切执行：`_split_blade_faces_individually`、`_build_single_interface_trim_state`
- 多接口编排：`_apply_multi_interface_trim_plan`、`_sb_build_surface_blend_multi_trim_plan`
- 对外入口：`apply_surface_blend_transition`
"""

from core.algo.fillet_algo import (
    SurfaceBlendFillet,
    _sb_build_compound,
    _sb_build_fill_face_with_shared_edges,
    _sb_build_fill_face,
    _sb_build_surface_blend,
    _sb_chain_edges,
    _sb_detect_interface_faces,
    _sb_edge_endpoints,
    _sb_extract_primary_boundary,
    _sb_filter_chain_edges_by_reference_band,
    _sb_extract_faces,
    _sb_extract_outer_shell,
    _sb_extract_scored_free_boundary,
    _sb_find_nearest_face,
    _sb_match_edge_support_faces,
    _sb_get_shared_guide_edge,
    _sb_indexed_map_extent,
    _sb_is_null,
    _sb_log,
    _sb_make_bspline_edge,
    _sb_make_wire_from_edges,
    _sb_chain_points_from_edges,
    _sb_cyclic_slice,
    _sb_edge_midpoint,
    _sb_project_points_to_frame,
    _sb_reverse_edge_chain,
    _sb_oriented_edge,
    _sb_sample_wire,
    _sb_segment_alignment,
    _sb_segment_boundary_edges,
    _sb_segment_loop,
    _sb_discrete_curvature,
    _sb_sew_and_make_solid,
    _sb_shape_hash,
    _sb_signed_area,
    _sb_split_blade_faces,
    _sb_trim_root_faces,
    _sb_unify_same_domain,
    _sb_wire_chain_score,
    _sb_wire_edges,
    _sb_wire_length,
)
from core.algo.transition_correspondence import build_segment_correspondence
from core.algo.mid_guides import build_mid_guides
from core.algo.energy_patch_solver import build_energy_patch_face
from core.algo.arc_guides import build_interface_arc_guides, build_segment_arc_guides


def _resolve_face_in_shape(shape, target_face):
    """在指定 shape 中按 hash 找回目标面，避免跨阶段面对象失配。"""
    target_hash = _sb_shape_hash(target_face)
    for face in _sb_extract_faces(shape):
        if _sb_shape_hash(face) == target_hash:
            return face
    return target_face


def _resolve_face_in_faces(faces, target_face):
    """在候选面列表中按 hash 解析目标面。"""
    target_hash = _sb_shape_hash(target_face)
    for face in faces:
        if _sb_shape_hash(face) == target_hash:
            return face
    return target_face


def _count_boundary_edges(boundary_info):
    """统计边界信息中的 edge 数量。"""
    return len((boundary_info or {}).get("edges") or [])


def _build_stage_guide_preview_items(stage, tolerance, logger=None):
    """基于裁剪后的真实上下边界，重建圆弧导引线与 λ 截面预览图元。"""
    prep = dict((stage or {}).get("prep") or {})
    if not prep:
        return [], []
    interface_label = str(prep.get("interface_label") or "Interface")
    blade_boundary = dict((stage or {}).get("blade_boundary") or {})
    support_boundary = dict((stage or {}).get("support_boundary") or {})
    if _count_boundary_edges(blade_boundary) <= 0 or _count_boundary_edges(support_boundary) <= 0:
        return [], []

    blade_ref_wire = blade_boundary.get("wire") or prep.get("blade_projected_wire")
    support_ref_wire = support_boundary.get("wire") or prep.get("root_offset_wire")
    if blade_ref_wire is not None and support_ref_wire is not None:
        try:
            blade_boundary = _canonicalize_boundary_by_reference(
                blade_boundary,
                blade_ref_wire,
                tolerance,
                logger=logger,
                label=f"{interface_label}:blade(trim-preview)",
            )
            support_boundary = _canonicalize_boundary_by_reference(
                support_boundary,
                support_ref_wire,
                tolerance,
                logger=logger,
                label=f"{interface_label}:support(trim-preview)",
            )
        except Exception:
            pass

    if not blade_boundary.get("points"):
        blade_points, _, _, _ = _sb_sample_wire(list(blade_boundary.get("edges") or []), samples_per_edge=14)
        blade_boundary["points"] = blade_points
    if not support_boundary.get("points"):
        support_points, _, _, _ = _sb_sample_wire(list(support_boundary.get("edges") or []), samples_per_edge=14)
        support_boundary["points"] = support_points

    blade_segments = _sb_segment_boundary_edges(
        blade_boundary,
        prep["frame"],
        feature_points=prep.get("feature_points"),
    )
    support_segments = None
    if _count_boundary_edges(support_boundary) >= 4:
        try:
            support_segments = _resegment_exact_edges_by_blade_junctions(
                support_boundary,
                blade_segments,
                prep["frame"],
                logger=logger,
                label=interface_label,
            )
        except Exception:
            support_segments = None
    if support_segments is None:
        support_segments = _resegment_support_by_blade_junctions(
            support_boundary,
            blade_segments,
            prep["frame"],
            logger=logger,
            label=interface_label,
        )
    if support_segments is None:
        support_segments = _sb_segment_boundary_edges(
            support_boundary,
            prep["frame"],
            feature_points=prep.get("feature_points"),
            orientation_sign=blade_segments.get("orientation_sign"),
        )
    radius = float(prep.get("radius", (prep.get("offset_values") or [1.0])[0]))
    payload = build_interface_arc_guides(
        blade_segments.get("segments") or {},
        support_segments.get("segments") or {},
        frame=prep["frame"],
        radius=radius,
        interface_label=interface_label,
        support_plane_point=prep.get("section_center"),
        logger=logger,
    )
    return list(payload.get("guide_items") or []), list(payload.get("lambda_items") or [])


def _collect_stage_guide_preview_items(stage_states, tolerance, logger=None):
    """汇总多接口裁剪阶段的导引线/截面预览图元。"""
    all_guides = []
    all_lambda = []
    for stage in list(stage_states or []):
        try:
            guide_items, lambda_items = _build_stage_guide_preview_items(stage, tolerance, logger=logger)
            all_guides.extend(list(guide_items or []))
            all_lambda.extend(list(lambda_items or []))
        except Exception as exc:
            prep = dict((stage or {}).get("prep") or {})
            _sb_log(logger, f"{prep.get('interface_label', 'Interface')}: trim-preview guide build failed: {exc}")
    return all_guides, all_lambda


def _simplify_segment_for_fill(segment, preserve_exact_edges=True):
    """将当前 segment 简化成单条 BSpline 边，作为 Filling 失败时的局部兜底。"""
    simple_segment = dict(segment)
    edge = _sb_make_bspline_edge(list(segment.get("points") or []))
    if preserve_exact_edges:
        simple_segment["exact_edges"] = list(segment.get("exact_edges") or segment.get("edges") or [])
        simple_segment["exact_edge_faces"] = dict(segment.get("exact_edge_faces") or segment.get("edge_faces") or {})
    else:
        simple_segment["exact_edges"] = []
        simple_segment["exact_edge_faces"] = {}
    simple_segment["edges"] = [edge] if edge is not None else []
    simple_segment["edge_faces"] = {}
    return simple_segment


def _should_pre_simplify_fill_segments(blade_segment, support_segment):
    blade_edges = len(blade_segment.get("edges") or [])
    blade_pts = len(blade_segment.get("points") or [])
    support_edges = len(support_segment.get("edges") or [])
    support_pts = len(support_segment.get("points") or [])
    if blade_edges <= 1 or blade_pts <= 2:
        return True
    if support_edges >= 20 or support_pts >= 22:
        return True
    if support_edges >= 12 and blade_edges <= 2:
        return True
    return False


def _build_minimal_fill_segment(segment, preserve_exact_edges=False):
    import numpy as np

    payload = dict(segment)
    points = list(segment.get("points") or [])
    if len(points) < 2:
        payload["edges"] = []
        payload["edge_faces"] = {}
        payload["exact_edges"] = []
        payload["exact_edge_faces"] = {}
        payload["points"] = points
        payload["points_array"] = np.asarray(
            [[point.X(), point.Y(), point.Z()] for point in points],
            dtype=float,
        ) if points else np.zeros((0, 3), dtype=float)
        return payload

    middle_idx = len(points) // 2
    control = [points[0], points[middle_idx], points[-1]] if len(points) > 2 else [points[0], points[-1]]
    edge = _sb_make_bspline_edge(control)
    if edge is None:
        edge = _sb_make_bspline_edge([points[0], points[-1]])
    if edge is None:
        payload["edges"] = []
        payload["edge_faces"] = {}
        payload["exact_edges"] = []
        payload["exact_edge_faces"] = {}
        payload["points"] = [points[0], points[-1]]
        payload["points_array"] = np.asarray(
            [[points[0].X(), points[0].Y(), points[0].Z()], [points[-1].X(), points[-1].Y(), points[-1].Z()]],
            dtype=float,
        )
        return payload

    sampled_points, _, _, _ = _sb_sample_wire([edge], samples_per_edge=10)
    payload["edges"] = [edge]
    payload["edge_faces"] = {}
    payload["exact_edges"] = (
        list(segment.get("exact_edges") or segment.get("edges") or [])
        if preserve_exact_edges
        else []
    )
    payload["exact_edge_faces"] = (
        dict(segment.get("exact_edge_faces") or segment.get("edge_faces") or {})
        if preserve_exact_edges
        else {}
    )
    payload["points"] = list(sampled_points)
    payload["points_array"] = np.asarray(
        [[point.X(), point.Y(), point.Z()] for point in sampled_points],
        dtype=float,
    )
    return payload


def _edge_point_at_ratio(edge, ratio):
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

    adaptor = BRepAdaptor_Curve(edge)
    u0 = float(adaptor.FirstParameter())
    u1 = float(adaptor.LastParameter())
    t = max(0.0, min(1.0, float(ratio)))
    return adaptor.Value(u0 + (u1 - u0) * t)


def _sanitize_section_points(points, min_seg=1.0e-6):
    pts = list(points or [])
    if len(pts) < 2:
        return []
    out = [pts[0]]
    for pt in pts[1:]:
        try:
            if out[-1].Distance(pt) <= float(min_seg):
                continue
        except Exception:
            continue
        out.append(pt)
    if len(out) >= 2:
        try:
            if out[0].Distance(out[-1]) <= float(min_seg):
                out.pop(-1)
        except Exception:
            pass
    return out if len(out) >= 2 else []


def _wire_from_points_for_loft(points):
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeEdge

    pts = _sanitize_section_points(points, min_seg=1.0e-6)
    if len(pts) < 2:
        raise RuntimeError("loft section points insufficient")
    try:
        chord = float(pts[0].Distance(pts[-1]))
        if chord <= 1.0e-9:
            raise RuntimeError("loft section degenerate chord")
    except Exception:
        pass
    edge = _sb_make_bspline_edge(pts)
    if edge is not None and _sb_is_null(edge):
        edge = None
    if edge is None:
        edge = BRepBuilderAPI_MakeEdge(pts[0], pts[-1]).Edge()
    if edge is None or _sb_is_null(edge):
        raise RuntimeError("loft section edge invalid")
    wire_builder = BRepBuilderAPI_MakeWire()
    wire_builder.Add(edge)
    if not wire_builder.IsDone():
        raise RuntimeError("loft section wire build failed")
    wire = wire_builder.Wire()
    if _sb_is_null(wire):
        raise RuntimeError("loft section wire is null")
    return wire


def _extract_largest_face(shape):
    from OCC.Core.TopAbs import TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.BRepGProp import brepgprop_SurfaceProperties

    best_face = None
    best_area = -1.0
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        try:
            face = topods.Face(explorer.Current())
            props = GProp_GProps()
            brepgprop_SurfaceProperties(face, props)
            area = float(props.Mass())
            if area > best_area:
                best_area = area
                best_face = face
        except Exception:
            pass
        explorer.Next()
    if best_face is None:
        raise RuntimeError("no face extracted from loft shape")
    return best_face


def _build_arc_guided_patch_face(
    blade_segment,
    support_segment,
    *,
    frame,
    radius,
    segment_name,
    interface_label,
    support_plane_point,
    tolerance,
    logger=None,
):
    from OCC.Core.BRepOffsetAPI import BRepOffsetAPI_ThruSections

    payload = build_segment_arc_guides(
        blade_segment,
        support_segment,
        frame=frame,
        radius=float(radius),
        segment_name=str(segment_name),
        interface_label=str(interface_label),
        support_plane_point=support_plane_point,
        logger=logger,
    )
    guide_edges = list(payload.get("guide_edges") or [])
    if len(guide_edges) < 2:
        raise RuntimeError("arc-guided patch: insufficient guide edges")

    blade_points = list(payload.get("blade_points") or [])
    support_points = list(payload.get("support_points") or [])
    if len(blade_points) < 2 or len(support_points) < 2:
        raise RuntimeError("arc-guided patch: boundary points insufficient")

    lambda_items = sorted(
        list(payload.get("lambda_items") or []),
        key=lambda item: float(item.get("lambda", 0.0)),
    )
    section_points = [blade_points]
    for item in lambda_items:
        points = list(item.get("points") or [])
        lam = float(item.get("lambda", 0.0))
        if len(points) < 2:
            points = []
            for edge in guide_edges:
                try:
                    points.append(_edge_point_at_ratio(edge, lam))
                except Exception:
                    continue
        if len(points) >= 2:
            section_points.append(points)
    section_points.append(support_points)

    if len(section_points) < 3:
        raise RuntimeError("arc-guided patch: not enough sections")

    cleaned_sections = []
    for idx, pts in enumerate(section_points):
        cleaned = _sanitize_section_points(pts, min_seg=1.0e-6)
        if len(cleaned) < 2:
            _sb_log(
                logger,
                f"{interface_label}:{segment_name}: arc-guided section[{idx}] dropped (degenerate)",
            )
            continue
        cleaned_sections.append(cleaned)

    if len(cleaned_sections) < 3:
        raise RuntimeError("arc-guided patch: valid sections < 3 after sanitize")

    loft = BRepOffsetAPI_ThruSections(False, False, float(tolerance))
    try:
        loft.SetSmoothing(False)
    except Exception:
        pass
    try:
        loft.CheckCompatibility(False)
    except Exception:
        pass
    _sb_log(
        logger,
        f"{interface_label}:{segment_name}: arc-guided sections ready={len(cleaned_sections)} "
        f"(raw={len(section_points)}, lambda={len(lambda_items)})",
    )
    for idx, pts in enumerate(cleaned_sections):
        try:
            loft.AddWire(_wire_from_points_for_loft(pts))
        except Exception as add_exc:
            raise RuntimeError(f"arc-guided add wire failed at section[{idx}]: {add_exc}")
    _sb_log(logger, f"{interface_label}:{segment_name}: arc-guided thru-sections build start")
    loft.Build()
    if not loft.IsDone():
        raise RuntimeError("arc-guided patch: thru sections failed")
    _sb_log(logger, f"{interface_label}:{segment_name}: arc-guided thru-sections build done")
    shape = loft.Shape()
    if _sb_is_null(shape):
        raise RuntimeError("arc-guided patch: null loft shape")
    face = _extract_largest_face(shape)
    _sb_log(
        logger,
        f"{interface_label}:{segment_name}: arc-guided patch built by thru-sections "
        f"(guides={len(guide_edges)}, lambda={len(lambda_items)}, sections={len(section_points)})",
    )
    return face, "arc_guided_thru_sections"


def _build_fill_face_with_fallbacks(
    blade_faces,
    support_face,
    blade_segment,
    support_segment,
    normal,
    radius,
    tolerance,
    guide_start,
    guide_end,
    logger=None,
    interface_label="Interface",
    segment_name="SEG",
    force_energy_patch=None,
    frame=None,
    support_plane_point=None,
):
    exact_blade_edges = list(blade_segment.get("exact_edges") or blade_segment.get("edges") or [])
    exact_support_edges = list(support_segment.get("exact_edges") or support_segment.get("edges") or [])

    # 预尝试：基于中间导引曲线的低能量补面（默认关闭，避免 OCCT 版本差异导致不稳定）。
    import os

    if force_energy_patch is None:
        enable_energy = os.environ.get("BLADE_SURFACE_BLEND_ENABLE_ENERGY_PATCH", "0").strip().lower() in {
            "1",
            "true",
            "yes",
            "on",
        }
    else:
        enable_energy = bool(force_energy_patch)
    if enable_energy:
        try:
            if frame is None:
                raise RuntimeError("arc-guided patch requires frame")
            arc_face, arc_label = _build_arc_guided_patch_face(
                blade_segment,
                support_segment,
                frame=frame,
                radius=radius,
                segment_name=str(segment_name),
                interface_label=str(interface_label),
                support_plane_point=support_plane_point,
                tolerance=tolerance,
                logger=logger,
            )
            return arc_face, arc_label
        except Exception as arc_exc:
            _sb_log(logger, f"{interface_label}:{segment_name} fill fallback=arc-guided failed: {arc_exc}")
        try:
            target_samples = 48 if str(segment_name).upper() in {"LE", "TE"} else 36
            correspondence = build_segment_correspondence(
                blade_segment,
                support_segment,
                sample_count=target_samples,
                logger=logger,
                label=f"{interface_label}:{segment_name}",
            )
            guide_levels = (0.20, 0.45, 0.70, 0.85) if str(segment_name).upper() in {"LE", "TE"} else (0.25, 0.50, 0.75)
            mid_guides = build_mid_guides(
                correspondence.blade_points,
                correspondence.support_points,
                levels=guide_levels,
                smooth_iterations=8,
                logger=logger,
                label=f"{interface_label}:{segment_name}",
            )
            energy_face, energy_label = build_energy_patch_face(
                correspondence.blade_points,
                correspondence.support_points,
                mid_guides,
                tolerance=tolerance,
                logger=logger,
                label=f"{interface_label}:{segment_name}",
            )
            # 与主链一致：优先回写 exact 共边，提升 sewing 可缝合性。
            if exact_blade_edges and exact_support_edges:
                exact_loop_edges = (
                    list(exact_blade_edges)
                    + [guide_end]
                    + _sb_reverse_edge_chain(exact_support_edges)
                    + [_sb_oriented_edge(guide_start, reverse=True)]
                )
                energy_face = _sb_build_fill_face_with_shared_edges(energy_face, exact_loop_edges, tolerance)
                energy_label = f"{energy_label}+shared"
            return energy_face, energy_label
        except Exception as energy_exc:
            _sb_log(logger, f"{interface_label}:{segment_name} fill fallback=energy failed: {energy_exc}")

    attempts = [
        ("native", blade_segment, support_segment),
        (
            "simplified_exact",
            _simplify_segment_for_fill(blade_segment, preserve_exact_edges=True),
            _simplify_segment_for_fill(support_segment, preserve_exact_edges=True),
        ),
        (
            "minimal_exact",
            _build_minimal_fill_segment(blade_segment, preserve_exact_edges=True),
            _build_minimal_fill_segment(support_segment, preserve_exact_edges=True),
        ),
    ]
    last_exc = None
    for mode, try_blade, try_support in attempts:
        try:
            face, support_continuity = _sb_build_fill_face(
                blade_faces,
                support_face,
                try_blade,
                try_support,
                normal,
                radius,
                tolerance=tolerance,
                guide_start=guide_start,
                guide_end=guide_end,
            )
            if mode != "native":
                _sb_log(logger, f"{interface_label}:{segment_name} fill fallback={mode} succeeded")
            return face, support_continuity
        except Exception as exc:
            last_exc = exc
            _sb_log(logger, f"{interface_label}:{segment_name} fill fallback={mode} failed: {exc}")
    raise RuntimeError(f"{segment_name} 孔洞过渡面构建失败，fallback exhausted: {last_exc}")


def _extract_scored_free_boundary(face_compound, reference_wire, tolerance):
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
    from OCC.Core.TopExp import topexp_MapShapesAndAncestors
    from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListIteratorOfListOfShape
    from OCC.Core.TopoDS import topods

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
        raise RuntimeError("未提取到自由边边界")

    chains = _sb_chain_edges(boundary_edges, max(float(tolerance) * 20.0, 1.0e-3))
    if not chains:
        raise RuntimeError("自由边链排序失败")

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


def _canonicalize_boundary_by_reference(boundary_info, reference_wire, tolerance, logger=None, label="Boundary"):
    """Pick the best-connected single chain near reference wire for stable segmentation."""
    payload = dict(boundary_info or {})
    edges = list(payload.get("edges") or [])
    if not edges:
        return payload
    if reference_wire is None or _sb_is_null(reference_wire):
        return payload
    try:
        reference_edges = _sb_wire_edges(reference_wire)
        if not reference_edges:
            return payload
        reference_points, _, _, _ = _sb_sample_wire(reference_edges, samples_per_edge=10)
        reference_length = _sb_wire_length(reference_edges)
        chains = _sb_chain_edges(edges, max(float(tolerance) * 20.0, 1.0e-4))
        if not chains:
            return payload

        edge_faces = dict(payload.get("edge_faces") or {})
        candidates = []
        for chain in chains:
            variants = [chain]
            filtered_edges = _sb_filter_chain_edges_by_reference_band(
                chain,
                reference_points,
                reference_length,
                tolerance,
            )
            if filtered_edges:
                raw_hashes = [_sb_shape_hash(edge) for edge in chain]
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
        if not candidates:
            return payload
        candidates.sort(key=lambda item: (item[0], item[1], item[2], item[3]))
        _, _, _, _, selected_edges = candidates[0]
        if not selected_edges:
            return payload
        selected_points, _, _, _ = _sb_sample_wire(selected_edges, samples_per_edge=16)
        payload["edges"] = selected_edges
        payload["wire"] = _sb_make_wire_from_edges(selected_edges)
        payload["edge_faces"] = {
            _sb_shape_hash(edge): edge_faces.get(_sb_shape_hash(edge))
            for edge in selected_edges
        }
        payload["points"] = selected_points
        _sb_log(
            logger,
            f"{label}: boundary canonicalized (chains={len(chains)}, selected_edges={len(selected_edges)})",
        )
        return payload
    except Exception as exc:
        _sb_log(logger, f"{label}: boundary canonicalization skipped: {exc}")
        return payload


def _build_smoothed_boundary_for_segmentation(boundary_info, target_points=48):
    """Convert high-fragmentation boundary to a point-loop payload for stable segment split."""
    points = list((boundary_info or {}).get("points") or [])
    if len(points) < 8:
        return dict(boundary_info or {})

    # Remove duplicated loop endpoint if present.
    if points[0].Distance(points[-1]) <= 1.0e-7:
        points = points[:-1]
    if len(points) < 8:
        return dict(boundary_info or {})

    keep = max(12, int(target_points))
    if len(points) > keep:
        sampled = []
        count = len(points)
        for idx in range(keep):
            src = int(round(float(idx) * float(count - 1) / float(keep - 1)))
            sampled.append(points[min(max(src, 0), count - 1)])
        points = sampled

    return {
        "wire": None,
        "edges": [],
        "edge_faces": {},
        "points": points,
    }


def _make_open_shell_from_faces(faces, tolerance):
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing
    from OCC.Core.ShapeFix import ShapeFix_Shell
    from OCC.Core.TopAbs import TopAbs_SHELL
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods

    sewing = BRepBuilderAPI_Sewing(float(tolerance))
    for face in faces:
        sewing.Add(face)
    sewing.Perform()
    sewed_shape = sewing.SewedShape()
    explorer = TopExp_Explorer(sewed_shape, TopAbs_SHELL)
    if not explorer.More():
        raise RuntimeError("无法从当前 blade faces 重建 open shell")
    shell = topods.Shell(explorer.Current())
    fixer = ShapeFix_Shell(shell)
    fixer.Perform()
    fixed_shell = fixer.Shell()
    return fixed_shell if not _sb_is_null(fixed_shell) else shell


def _merge_boundary_candidates(boundary_candidates, reference_wire, tolerance):
    unique_edges = []
    edge_faces = {}
    seen = set()
    for boundary in boundary_candidates:
        for edge in boundary.get("edges") or []:
            edge_hash = _sb_shape_hash(edge)
            if edge_hash in seen:
                continue
            seen.add(edge_hash)
            unique_edges.append(edge)
            edge_faces[edge_hash] = (boundary.get("edge_faces") or {}).get(edge_hash)

    if not unique_edges:
        raise RuntimeError("逐面 split 未提取到 blade 侧 cut-edge 边界")

    chains = _sb_chain_edges(unique_edges, max(float(tolerance) * 20.0, 1.0e-3))
    if not chains:
        raise RuntimeError("逐面 split 的 blade cut-edge 链排序失败")

    reference_edges = _sb_wire_edges(reference_wire)
    reference_points, _, _, _ = _sb_sample_wire(reference_edges, samples_per_edge=10)
    reference_length = _sb_wire_length(reference_edges)
    candidates = []
    for edges in chains:
        score, metrics = _sb_wire_chain_score(
            edges,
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
                edges,
            )
        )
    candidates.sort(key=lambda item: (item[0], item[1], item[2], item[3]))
    _, _, _, _, edges = candidates[0]
    points, _, _, _ = _sb_sample_wire(edges, samples_per_edge=14)
    return {
        "wire": _sb_make_wire_from_edges(edges),
        "edges": edges,
        "edge_faces": { _sb_shape_hash(edge): edge_faces.get(_sb_shape_hash(edge)) for edge in edges },
        "points": points,
    }


def _split_blade_faces_individually(blade_faces, prep, tolerance, logger=None):
    selected_faces = []
    boundary_candidates = []
    split_face_count = 0
    cut_edge_count = 0

    projected_edges = _sb_wire_edges(prep.get("blade_split_wire") or prep["blade_projected_wire"], keep_all_chains=True)
    if not projected_edges:
        raise RuntimeError("blade footprint 缺少 projected edges")

    for face_idx, source_face in enumerate(blade_faces, start=1):
        candidate_edges = []
        for edge in projected_edges:
            support_faces = _sb_match_edge_support_faces(edge, blade_faces, tolerance=tolerance)
            if any(_sb_shape_hash(face) == _sb_shape_hash(source_face) for face in support_faces):
                candidate_edges.append(edge)
        if not candidate_edges:
            selected_faces.append(source_face)
            continue
        try:
            local_prep = dict(prep)
            chains = _sb_chain_edges(candidate_edges, max(float(tolerance) * 20.0, 1.0e-3))
            if not chains:
                selected_faces.append(source_face)
                continue
            chains.sort(key=_sb_wire_length, reverse=True)
            local_split_edges = list(chains[0])
            local_split_wire = _sb_make_wire_from_edges(local_split_edges)
            if local_split_wire is None or local_split_wire.IsNull():
                selected_faces.append(source_face)
                continue
            local_prep["blade_split_wire"] = local_split_wire
            local_prep["blade_projected_wire"] = local_split_wire
            local_prep["blade_projected_edges"] = list(local_split_edges)
            split_faces, boundary_infos = _sb_split_blade_faces(
                source_face,
                [local_prep],
                tolerance,
                logger=logger,
            )
            local_boundary = boundary_infos.get(prep["interface_id"])
            if local_boundary and local_boundary.get("edges"):
                boundary_candidates.append(local_boundary)
                cut_edge_count += _count_boundary_edges(local_boundary)
            selected_faces.extend(split_faces)
            split_face_count += len(split_faces)
        except Exception as face_exc:
            _sb_log(logger, f"{prep['interface_label']}: 第 {face_idx} 个 blade face 逐面 split 失败，保留原面: {face_exc}")
            selected_faces.append(source_face)

    merged_boundary = _merge_boundary_candidates(boundary_candidates, prep["blade_projected_wire"], tolerance)
    return selected_faces, {prep["interface_id"]: merged_boundary}, split_face_count, cut_edge_count


def _build_single_interface_trim_state(
    current_blade_shell,
    current_support_shape,
    candidate,
    radius,
    tolerance,
    span_axis=None,
    logger=None,
    fallback_blade_faces=None,
    prep_blade_shell=None,
):
    label = str(candidate.get("label") or "Interface")
    candidate_face = _resolve_face_in_shape(current_support_shape, candidate["face"])
    blender_input_shell = prep_blade_shell if prep_blade_shell is not None else current_blade_shell
    blender = SurfaceBlendFillet(
        blender_input_shell,
        candidate_face,
        radius,
        tolerance=tolerance,
        span_axis=span_axis,
    )
    prep = blender._prepare_geometry(
        interface_id=str(candidate["interface_id"]),
        interface_label=label,
        logger=logger,
    )
    prep["trim_direction"] = "z-" if label.lower().startswith("root") else "z+"
    if candidate.get("keep_reference_z") is not None:
        prep["keep_reference_z"] = float(candidate.get("keep_reference_z"))

    split_mode = "shell"
    split_face_count = 0
    cut_edge_count = 0
    import os

    force_per_face_value = os.environ.get("BLADE_SURFACE_BLEND_FORCE_PER_FACE_SPLIT", "").strip().lower()
    force_per_face = force_per_face_value in {"1", "true", "yes", "on"} if force_per_face_value else False

    if force_per_face:
        source_faces = list(fallback_blade_faces or _sb_extract_faces(current_blade_shell))
        blade_faces, blade_boundaries, split_face_count, cut_edge_count = _split_blade_faces_individually(
            source_faces,
            prep,
            tolerance,
            logger=logger,
        )
        split_mode = "per-face-forced"
    else:
        try:
            blade_faces, blade_boundaries = _sb_split_blade_faces(
                current_blade_shell,
                [prep],
                tolerance,
                logger=logger,
            )
            split_face_count = len(blade_faces)
            cut_edge_count = _count_boundary_edges(blade_boundaries.get(prep["interface_id"]))
        except Exception as exc:
            retry_faces = list(fallback_blade_faces or [])
            if not retry_faces:
                raise
            retry_shape = _sb_build_compound(retry_faces)
            try:
                _sb_log(logger, f"{label}: blade 工作壳 shell split 失败，退回 face compound 重试: {exc}")
                blade_faces, blade_boundaries = _sb_split_blade_faces(
                    retry_shape,
                    [prep],
                    tolerance,
                    logger=logger,
                )
                split_face_count = len(blade_faces)
                cut_edge_count = _count_boundary_edges(blade_boundaries.get(prep["interface_id"]))
                split_mode = "compound"
            except Exception as retry_exc:
                _sb_log(logger, f"{label}: face compound split 失败，开始逐面 split: {retry_exc}")
                blade_faces, blade_boundaries, split_face_count, cut_edge_count = _split_blade_faces_individually(
                    retry_faces,
                    prep,
                    tolerance,
                    logger=logger,
                )
                split_mode = "per-face"
    support_faces, trimmed_support_faces, support_boundaries = _sb_trim_root_faces(current_support_shape, [prep], tolerance)
    blade_boundary = blade_boundaries.get(prep["interface_id"]) or {}
    support_boundary = support_boundaries.get(prep["interface_id"]) or {}
    _sb_log(
        logger,
        f"{label}: 已完成工作壳裁剪 "
        f"(mode={split_mode}, blade_faces={len(blade_faces)}, blade_cut_edges={cut_edge_count}, "
        f"blade_boundary_edges={_count_boundary_edges(blade_boundary)}, support_faces={len(support_faces)}, "
        f"support_boundary_edges={_count_boundary_edges(support_boundary)})",
    )
    return {
        "prep": prep,
        "blade_faces": blade_faces,
        "blade_boundary": blade_boundary,
        "support_faces": support_faces,
        "support_boundary": support_boundary,
        "support_face": trimmed_support_faces[prep["interface_id"]],
        "split_face_count": split_face_count,
        "cut_edge_count": cut_edge_count,
        "split_mode": split_mode,
    }


def _merge_segment_into(segments_dict, source_name, target_name, prepend=True):
    """将 source 段的边/点合并到 target 段中（自适应合段用）。

    合并后从 merged points 重建 bspline 边，避免原始边因 cyclic_slice
    端点包含式切片而产生的重复/不连续问题。
    """
    import numpy as np
    source = segments_dict.get(source_name)
    target = segments_dict.get(target_name)
    if source is None or target is None:
        return
    src_points = list(source.get("points") or [])
    tgt_points = list(target.get("points") or [])
    if prepend:
        raw_points = src_points + tgt_points
    else:
        raw_points = tgt_points + src_points
    # 去除接合处的重复点
    merged_points = []
    for pt in raw_points:
        if merged_points and merged_points[-1].Distance(pt) < 1.0e-6:
            continue
        merged_points.append(pt)
    # 从合并后的点列重建一条干净的 bspline 边
    new_edge = _sb_make_bspline_edge(merged_points)
    target["edges"] = [new_edge] if new_edge is not None else []
    target["edge_faces"] = {}  # face 关联由 _sb_find_nearest_face 兜底
    target["points"] = merged_points
    target["points_array"] = np.asarray(
        [[pt.X(), pt.Y(), pt.Z()] for pt in merged_points], dtype=float,
    )
    # exact_edges 同样从合并点列重建
    new_exact_edge = new_edge  # 与 fill-edge 使用同一条
    target["exact_edges"] = [new_exact_edge] if new_exact_edge is not None else []
    target["exact_edge_faces"] = {}


def _detect_blade_segment_cycle(blade_segments):
    """自动检测叶身 4 段的端点连接循环顺序。

    Root(CCW) 可能是 PS→LE→SS→TE，Shroud(CW) 可能是 PS→TE→SS→LE。
    通过段首尾端点距离自动推断。
    """
    seg_names = ["PS", "LE", "SS", "TE"]
    segs = blade_segments["segments"]
    first_pt = {name: segs[name]["points"][0] for name in seg_names}
    last_pt = {name: segs[name]["points"][-1] for name in seg_names}

    cycle = ["PS"]
    remaining = ["LE", "SS", "TE"]
    for _ in range(3):
        cur_end = last_pt[cycle[-1]]
        best = min(remaining, key=lambda name: cur_end.Distance(first_pt[name]))
        if cur_end.Distance(first_pt[best]) > 5.0:
            return None
        cycle.append(best)
        remaining.remove(best)
    return cycle


def _cyclic_slice_open(items, start_idx, end_idx):
    """
    闭环序列切片（半开区间）：
    - 返回 [start, end)；
    - 与相邻片段拼接时不会产生重复元素。
    """
    if not items:
        return []
    count = len(items)
    start = int(start_idx) % count
    end = int(end_idx) % count
    if start == end:
        return list(items)
    if start < end:
        return list(items[start:end])
    return list(items[start:]) + list(items[:end])


def _cyclic_index_distance(a, b, count):
    """Circular distance between two indices on a ring."""
    if count <= 0:
        return 0
    da = (int(a) - int(b)) % int(count)
    db = (int(b) - int(a)) % int(count)
    return min(int(da), int(db))


def _segment_polyline_length(points):
    pts = list(points or [])
    if len(pts) < 2:
        return 0.0
    total = 0.0
    for idx in range(1, len(pts)):
        try:
            total += float(pts[idx].Distance(pts[idx - 1]))
        except Exception:
            pass
    return float(total)


def _segment_payload_length(segment):
    edges = list((segment or {}).get("edges") or [])
    if edges:
        try:
            return float(_sb_wire_length(edges))
        except Exception:
            pass
    return _segment_polyline_length((segment or {}).get("points") or [])


def _build_expected_gap_counts(cycle, blade_segments, count):
    """Build expected boundary gaps from blade segment length ratios."""
    if count <= 0:
        return [1, 1, 1, 1]
    segs = (blade_segments or {}).get("segments") or {}
    # gap i corresponds to segment cycle[(i+1)%4]
    seg_for_gap = [cycle[(i + 1) % 4] for i in range(4)]
    lengths = [max(_segment_payload_length(segs.get(name) or {}), 1.0e-6) for name in seg_for_gap]
    total_len = max(sum(lengths), 1.0e-6)

    gaps = []
    mins = []
    for name, seg_len in zip(seg_for_gap, lengths):
        ratio = float(seg_len / total_len)
        gap = int(round(ratio * float(count)))
        if str(name).upper() in {"LE", "TE"}:
            min_gap = max(2, int(round(0.05 * float(count))))
        else:
            min_gap = max(2, int(round(0.03 * float(count))))
        gaps.append(max(min_gap, gap))
        mins.append(min_gap)

    if sum(mins) > count:
        mins = [1, 1, 1, 1]
        gaps = [max(1, g) for g in gaps]

    # Normalize to exact ring count.
    while sum(gaps) < count:
        idx = max(range(4), key=lambda i: lengths[i])
        gaps[idx] += 1
    while sum(gaps) > count:
        candidates = [i for i in range(4) if gaps[i] > mins[i]]
        if not candidates:
            break
        idx = max(candidates, key=lambda i: gaps[i] - mins[i])
        gaps[idx] -= 1

    # Final hard guard.
    if sum(gaps) != count:
        # fallback to near-uniform with LE/TE slightly protected
        base = max(1, count // 4)
        gaps = [base, base, base, base]
        rem = int(count - sum(gaps))
        order = [0, 2, 1, 3]  # bias PS/SS first for residual
        oi = 0
        while rem > 0:
            gaps[order[oi % 4]] += 1
            oi += 1
            rem -= 1
        while rem < 0:
            idx = max(range(4), key=lambda i: gaps[i])
            if gaps[idx] > 1:
                gaps[idx] -= 1
                rem += 1
            else:
                break
    return [int(max(1, g)) for g in gaps]


def _resolve_junction_indices_by_ratio(raw_indices, cycle, blade_segments, count, logger=None, label="Interface"):
    """Resolve 4 boundary indices on support ring using ratio-constrained circular fitting."""
    if count <= 0:
        return list(raw_indices or [])
    raw = [int(idx) % int(count) for idx in list(raw_indices or [])[:4]]
    if len(raw) < 4:
        return raw

    gaps = _build_expected_gap_counts(cycle, blade_segments, count)
    prefixes = [0, gaps[0], gaps[0] + gaps[1], gaps[0] + gaps[1] + gaps[2]]

    best_start = 0
    best_score = None
    for start in range(int(count)):
        score = 0.0
        for i in range(4):
            pred = (int(start) + int(prefixes[i])) % int(count)
            score += float(_cyclic_index_distance(pred, raw[i], count))
        if best_score is None or score < best_score:
            best_score = score
            best_start = int(start)

    indices = [int((best_start + pref) % int(count)) for pref in prefixes]
    if len(set(indices)) < 4:
        # deterministic de-dup fallback
        for i in range(1, 4):
            while indices[i] in indices[:i]:
                indices[i] = (indices[i] + 1) % int(count)

    _sb_log(
        logger,
        f"{label}: support junction fit "
        f"(cycle={cycle}, raw={raw}, fitted={indices}, gaps={gaps}, fit_err={best_score:.3f})",
    )
    return indices


def _cyclic_forward_span_count(start_idx, end_idx, count):
    if count <= 0:
        return 0
    return int((int(end_idx) - int(start_idx)) % int(count))


def _cyclic_interval_indices(start_idx, end_idx, count):
    span = _cyclic_forward_span_count(start_idx, end_idx, count)
    return [int((int(start_idx) + step) % int(count)) for step in range(int(span))]


def _cyclic_mid_index(start_idx, end_idx, count):
    span = _cyclic_forward_span_count(start_idx, end_idx, count)
    if span <= 0:
        return int(start_idx) % int(count)
    return int((int(start_idx) + int(span // 2)) % int(count))


def _smooth_cyclic_signal(values, window):
    import numpy as np

    if values is None:
        arr = np.asarray([], dtype=float)
    else:
        arr = np.asarray(values, dtype=float)
    count = int(arr.shape[0])
    if count <= 0:
        return arr
    win = max(1, int(window))
    if (win % 2) == 0:
        win += 1
    if win <= 1 or count < 5:
        return arr
    pad = win // 2
    kernel = np.ones(win, dtype=float) / float(win)
    padded = np.pad(arr, (pad, pad), mode="wrap")
    smoothed = np.convolve(padded, kernel, mode="valid")
    if smoothed.shape[0] > count:
        smoothed = smoothed[:count]
    return smoothed


def _find_peak_near_index(curvature, predicted_idx, half_window, exclude_idx=None, exclude_dist=0):
    count = int(len(curvature))
    if count <= 0:
        return None
    pred = int(predicted_idx) % count
    half = max(1, int(half_window))
    best_idx = None
    best_val = float("-inf")
    for offset in range(-half, half + 1):
        idx = int((pred + offset) % count)
        if exclude_idx is not None and _cyclic_index_distance(idx, int(exclude_idx), count) <= int(exclude_dist):
            continue
        val = float(curvature[idx])
        if val > best_val:
            best_val = val
            best_idx = idx
    if best_idx is not None:
        return int(best_idx)
    return int(pred)


def _expand_span_from_peak(curvature, peak_idx, min_len, max_len, threshold_ratio=0.36):
    import numpy as np

    count = int(len(curvature))
    if count <= 0:
        return 0, 0
    peak = int(peak_idx) % count
    min_count = max(1, int(min_len))
    max_count = max(min_count, int(max_len))
    max_count = min(max_count, max(1, count - 1))
    min_count = min(min_count, max_count)

    peak_val = max(float(curvature[peak]), 1.0e-9)
    base_level = float(np.percentile(curvature, 60))
    threshold = max(peak_val * float(threshold_ratio), base_level * 1.05)

    left = peak
    right = peak
    while True:
        current_len = _cyclic_forward_span_count(left, (right + 1) % count, count)
        if current_len >= max_count:
            break
        left_candidate = int((left - 1) % count)
        right_candidate = int((right + 1) % count)
        left_val = float(curvature[left_candidate])
        right_val = float(curvature[right_candidate])
        can_left = left_val >= threshold
        can_right = right_val >= threshold
        if not can_left and not can_right:
            break
        if can_left and (not can_right or left_val >= right_val):
            left = left_candidate
        else:
            right = right_candidate

    while _cyclic_forward_span_count(left, (right + 1) % count, count) < min_count:
        current_len = _cyclic_forward_span_count(left, (right + 1) % count, count)
        if current_len >= max_count:
            break
        left_candidate = int((left - 1) % count)
        right_candidate = int((right + 1) % count)
        left_val = float(curvature[left_candidate])
        right_val = float(curvature[right_candidate])
        if left_val >= right_val:
            left = left_candidate
        else:
            right = right_candidate

    return int(left), int((right + 1) % count)


def _resolve_junction_indices_by_curvature(
    points_3d,
    frame,
    raw_indices,
    cycle,
    blade_segments,
    count,
    logger=None,
    label="Interface",
):
    import numpy as np

    if int(count) < 10:
        return None
    ring_points = list(points_3d or [])
    if len(ring_points) != int(count):
        return None
    raw = [int(idx) % int(count) for idx in list(raw_indices or [])[:4]]
    if len(raw) < 4:
        return None
    if "LE" not in cycle or "TE" not in cycle:
        return None

    try:
        points_2d = _sb_project_points_to_frame(ring_points, frame)
        curvature = np.asarray(_sb_discrete_curvature(points_2d), dtype=float)
    except Exception:
        return None

    if curvature.shape[0] != int(count):
        return None
    if float(np.max(curvature)) <= 1.0e-9:
        return None

    smooth_window = max(5, int(int(count) // 15))
    curvature_smooth = _smooth_cyclic_signal(curvature, window=smooth_window)
    if float(np.max(curvature_smooth)) <= 1.0e-9:
        return None

    pos_le = int(cycle.index("LE"))
    pos_te = int(cycle.index("TE"))

    feature_points = dict((blade_segments or {}).get("feature_points") or {})

    def _nearest_index_to_feature(feature_key, fallback_idx):
        feature_point = feature_points.get(str(feature_key))
        if feature_point is None:
            return int(fallback_idx) % int(count)
        best_idx = 0
        best_dist = None
        for idx, point in enumerate(ring_points):
            try:
                dist = float(point.Distance(feature_point))
            except Exception:
                continue
            if best_dist is None or dist < best_dist:
                best_dist = dist
                best_idx = int(idx)
        return int(best_idx) % int(count)

    le_fallback = _cyclic_mid_index(raw[(pos_le - 1) % 4], raw[pos_le], count)
    te_fallback = _cyclic_mid_index(raw[(pos_te - 1) % 4], raw[pos_te], count)
    le_pred = _nearest_index_to_feature("LE", le_fallback)
    te_pred = _nearest_index_to_feature("TE", te_fallback)

    search_window = max(3, int(round(0.18 * float(count))))
    min_peak_sep = max(2, int(round(0.14 * float(count))))
    le_peak = _find_peak_near_index(curvature_smooth, le_pred, search_window)
    te_peak = _find_peak_near_index(
        curvature_smooth,
        te_pred,
        search_window,
        exclude_idx=le_peak,
        exclude_dist=min_peak_sep,
    )
    if te_peak is None:
        return None
    if _cyclic_index_distance(le_peak, te_peak, count) < min_peak_sep:
        ranked = sorted(range(int(count)), key=lambda idx: float(curvature_smooth[idx]), reverse=True)
        replacement = None
        for candidate in ranked:
            if _cyclic_index_distance(candidate, le_peak, count) >= min_peak_sep:
                replacement = int(candidate)
                break
        if replacement is not None:
            te_peak = replacement

    min_le_len = max(2, int(round(0.10 * float(count))))
    max_le_len = max(min_le_len + 1, int(round(0.32 * float(count))))
    min_te_len = max(2, int(round(0.10 * float(count))))
    max_te_len = max(min_te_len + 1, int(round(0.30 * float(count))))

    le_start, le_end = _expand_span_from_peak(
        curvature_smooth,
        le_peak,
        min_len=min_le_len,
        max_len=max_le_len,
    )
    te_start, te_end = _expand_span_from_peak(
        curvature_smooth,
        te_peak,
        min_len=min_te_len,
        max_len=max_te_len,
    )

    le_span = set(_cyclic_interval_indices(le_start, le_end, count))
    te_span = set(_cyclic_interval_indices(te_start, te_end, count))
    if not le_span or not te_span:
        return None
    if le_span.intersection(te_span):
        _sb_log(logger, f"{label}: curvature junction overlap, fallback to ratio-fit")
        return None

    indices = [None, None, None, None]
    indices[(pos_le - 1) % 4] = int(le_start)
    indices[pos_le] = int(le_end)
    indices[(pos_te - 1) % 4] = int(te_start)
    indices[pos_te] = int(te_end)
    if any(idx is None for idx in indices):
        return None
    indices = [int(idx) % int(count) for idx in indices]
    if len(set(indices)) < 4:
        return None

    segment_lengths = {}
    for idx in range(4):
        seg_name = str(cycle[(idx + 1) % 4])
        seg_len = _cyclic_forward_span_count(indices[idx], indices[(idx + 1) % 4], count)
        segment_lengths[seg_name] = int(seg_len)
        if seg_len <= 0:
            return None

    min_side_len = max(2, int(round(0.08 * float(count))))
    min_edge_len = max(2, int(round(0.07 * float(count))))
    if int(segment_lengths.get("PS", 0)) < min_side_len:
        return None
    if int(segment_lengths.get("SS", 0)) < min_side_len:
        return None
    if int(segment_lengths.get("LE", 0)) < min_edge_len:
        return None
    if int(segment_lengths.get("TE", 0)) < min_edge_len:
        return None

    max_anchor_dev = max(6, int(round(0.60 * float(count))))
    max_dev = max(_cyclic_index_distance(indices[i], raw[i], count) for i in range(4))
    if max_dev > max_anchor_dev:
        _sb_log(
            logger,
            f"{label}: curvature junction drift warning (max_dev={max_dev}, limit={max_anchor_dev})",
        )

    _sb_log(
        logger,
        f"{label}: curvature junction fit "
        f"(cycle={cycle}, peaks=LE@{le_peak}/TE@{te_peak}, pred=LE@{le_pred}/TE@{te_pred}, "
        f"segments=PS:{segment_lengths.get('PS',0)},LE:{segment_lengths.get('LE',0)},"
        f"SS:{segment_lengths.get('SS',0)},TE:{segment_lengths.get('TE',0)})",
    )
    return indices


def _resegment_support_by_blade_junctions(support_boundary, blade_segments, frame, logger=None, label="Interface"):
    """用叶身 4 段接合点的 XY 投影切分 support 边界。

    自动检测段循环顺序，用 XY 距离（忽略 Z）把 4 个接合点映射到
    support 边界上，然后按循环顺序切分。当 LE/TE 过窄导致两个接合点
    映射到同一 index 时，自动向前推移以保证 4 段至少各含 2 个点。
    """
    import numpy as np

    points_raw = list(support_boundary.get("points") or [])
    if len(points_raw) < 8:
        return None

    support_2d = _sb_project_points_to_frame(points_raw, frame)
    sign = 1.0 if _sb_signed_area(support_2d) >= 0.0 else -1.0
    target_sign = blade_segments["orientation_sign"]
    if sign != target_sign:
        points_raw = list(reversed(points_raw))

    cycle = _detect_blade_segment_cycle(blade_segments)
    if cycle is None:
        return None

    segs = blade_segments["segments"]
    last_pt = {name: segs[name]["points"][-1] for name in ["PS", "LE", "SS", "TE"]}
    junction_pts = [last_pt[cycle[i]] for i in range(4)]

    support_xy = np.array([[pt.X(), pt.Y()] for pt in points_raw])
    junction_xy = np.array([[pt.X(), pt.Y()] for pt in junction_pts])

    n = len(points_raw)
    raw_indices = []
    for j_xy in junction_xy:
        dists = np.sqrt(((support_xy - j_xy) ** 2).sum(axis=1))
        raw_indices.append(int(np.argmin(dists)))

    # 保证 4 个索引唯一：后出现的重复索引沿循环方向 +1
    indices = _resolve_junction_indices_by_curvature(
        points_raw,
        frame,
        raw_indices,
        cycle,
        blade_segments,
        n,
        logger=logger,
        label=label,
    )
    if indices is None:
        indices = _resolve_junction_indices_by_ratio(
            raw_indices,
            cycle,
            blade_segments,
            n,
            logger=logger,
            label=label,
        )

    if len(set(indices)) < 4:
        return None

    # junction[i] 是 cycle[i] 和 cycle[(i+1)%4] 的分界
    # → cycle[(i+1)%4] 段从 indices[i] 到 indices[(i+1)%4]
    result_segments = {}
    for i in range(4):
        seg_name = cycle[(i + 1) % 4]
        seg_pts = _cyclic_slice_open(points_raw, indices[i], indices[(i + 1) % 4])
        if len(seg_pts) < 2:
            return None
        arr = np.asarray([[pt.X(), pt.Y(), pt.Z()] for pt in seg_pts], dtype=float)
        edge = _sb_make_bspline_edge(seg_pts) if len(seg_pts) >= 2 else None
        result_segments[seg_name] = {
            "name": seg_name,
            "edges": [edge] if edge is not None else [],
            "edge_faces": {},
            "points": seg_pts,
            "points_array": arr,
        }

    return {
        "orientation_sign": target_sign,
        "segments": result_segments,
        "feature_points": {},
    }


def _resegment_exact_edges_by_blade_junctions(boundary_info, blade_segments, frame, logger=None, label="Interface"):
    """用叶身接合点的 XY 投影切分 edge-based support 边界，并保证四段不重叠。"""
    import numpy as np

    edges = list(boundary_info.get("edges") or [])
    if len(edges) < 4:
        return None

    raw_edge_faces = dict(boundary_info.get("edge_faces") or {})
    # 方向无关的 edge->face 映射：避免反向后哈希失配导致 face 丢失
    edge_faces = {}
    for edge in edges:
        face = raw_edge_faces.get(_sb_shape_hash(edge))
        if face is None:
            continue
        edge_faces[_sb_shape_hash(edge)] = face
        try:
            edge_faces[_sb_shape_hash(_sb_oriented_edge(edge, reverse=True))] = face
        except Exception:
            pass
    mid_points = [_sb_edge_midpoint(edge) for edge in edges]
    points_2d = _sb_project_points_to_frame(mid_points, frame)
    sign = 1.0 if _sb_signed_area(points_2d) >= 0.0 else -1.0
    target_sign = blade_segments["orientation_sign"]
    if sign != target_sign:
        edges = _sb_reverse_edge_chain(edges)
        mid_points = [_sb_edge_midpoint(edge) for edge in edges]

    cycle = _detect_blade_segment_cycle(blade_segments)
    if cycle is None:
        return None

    segs = blade_segments["segments"]
    last_pt = {name: segs[name]["points"][-1] for name in ["PS", "LE", "SS", "TE"]}
    junction_pts = [last_pt[cycle[i]] for i in range(4)]

    mid_xy = np.array([[pt.X(), pt.Y()] for pt in mid_points])
    junction_xy = np.array([[pt.X(), pt.Y()] for pt in junction_pts])

    n = len(edges)
    raw_indices = []
    for j_xy in junction_xy:
        dists = np.sqrt(((mid_xy - j_xy) ** 2).sum(axis=1))
        raw_indices.append(int(np.argmin(dists)))

    indices = _resolve_junction_indices_by_curvature(
        mid_points,
        frame,
        raw_indices,
        cycle,
        blade_segments,
        n,
        logger=logger,
        label=label,
    )
    if indices is None:
        indices = _resolve_junction_indices_by_ratio(
            raw_indices,
            cycle,
            blade_segments,
            n,
            logger=logger,
            label=label,
        )

    if len(set(indices)) < 4:
        return None

    result_segments = {}
    edge_hash_counter = {}
    for i in range(4):
        seg_name = cycle[(i + 1) % 4]
        seg_edges = _cyclic_slice_open(edges, indices[i], indices[(i + 1) % 4])
        if not seg_edges:
            # 极端情况下（索引相邻且切片为空）回退到单边兜底，避免空段。
            seg_edges = [edges[indices[i] % n]]
        if len(seg_edges) < 1:
            return None
        for edge in seg_edges:
            edge_hash = _sb_shape_hash(edge)
            edge_hash_counter[edge_hash] = int(edge_hash_counter.get(edge_hash, 0)) + 1

        payload_points = _sb_chain_points_from_edges(seg_edges)
        if len(payload_points) < 2:
            payload_points, _, _, _ = _sb_sample_wire(seg_edges, samples_per_edge=10)
        if len(payload_points) < 2:
            return None
        result_segments[seg_name] = {
            "name": seg_name,
            "edges": seg_edges,
            "exact_edges": list(seg_edges),
            "edge_faces": {
                _sb_shape_hash(e): edge_faces.get(_sb_shape_hash(e))
                for e in seg_edges
            },
            "exact_edge_faces": {
                _sb_shape_hash(e): edge_faces.get(_sb_shape_hash(e))
                for e in seg_edges
            },
            "points": payload_points,
            "points_array": np.asarray(
                [[pt.X(), pt.Y(), pt.Z()] for pt in payload_points], dtype=float
            ),
        }

    # 严格覆盖校验：四段必须“无重叠 + 无遗漏”。
    unique_count = len(edge_hash_counter)
    duplicate_count = sum(1 for _, v in edge_hash_counter.items() if int(v) != 1)
    if unique_count != len(edges) or duplicate_count > 0:
        _sb_log(
            logger,
            f"{label}: support exact re-seg coverage mismatch "
            f"(boundary_edges={len(edges)}, unique={unique_count}, dup={duplicate_count})",
        )
        return None

    return {
        "orientation_sign": target_sign,
        "segments": result_segments,
        "feature_points": {},
    }


def _build_interface_blends_from_final_state(
    final_blade_faces,
    final_support_faces,
    stage_states,
    tolerance,
    logger=None,
    use_energy_patch=None,
):
    final_blade_compound = None
    final_support_compound = None
    guide_edge_cache = {}
    blend_faces = []
    interface_meta = []

    for stage in stage_states:
        prep = stage["prep"]
        support_face = _resolve_face_in_faces(final_support_faces, stage["support_face"])
        blade_reference_wire = (stage.get("blade_boundary") or {}).get("wire") or prep["blade_projected_wire"]
        support_reference_wire = (stage.get("support_boundary") or {}).get("wire") or prep["root_offset_wire"]

        blade_boundary = dict(stage.get("blade_boundary") or {})
        # In multi-interface sequential pipeline, earlier stages' blade boundary
        # edges become orphaned topology after the blade shell is reconstructed
        # via _make_open_shell_from_faces + subsequent SplitShape operations.
        # Force re-extraction from the final blade compound so that blend faces
        # share topologically valid edges with the final blade faces.
        _force_reextract = len(stage_states) > 1
        if _count_boundary_edges(blade_boundary) <= 0 or _force_reextract:
            if final_blade_compound is None:
                final_blade_compound = _sb_build_compound(final_blade_faces)
            blade_boundary = _sb_extract_primary_boundary(
                final_blade_compound,
                blade_reference_wire,
                tolerance,
            )
        if not blade_boundary.get("points"):
            blade_points, _, _, _ = _sb_sample_wire(list(blade_boundary.get("edges") or []), samples_per_edge=14)
            blade_boundary["points"] = blade_points
        blade_boundary = _canonicalize_boundary_by_reference(
            blade_boundary,
            blade_reference_wire,
            tolerance,
            logger=logger,
            label=f"{prep['interface_label']}:blade",
        )

        support_boundary = dict(stage.get("support_boundary") or {})
        if _count_boundary_edges(support_boundary) <= 0 or _force_reextract:
            if final_support_compound is None:
                final_support_compound = _sb_build_compound(final_support_faces)
            try:
                support_boundary = _sb_extract_scored_free_boundary(
                    final_support_compound,
                    support_reference_wire,
                    tolerance,
                )
            except Exception:
                support_edges = _sb_wire_edges(support_reference_wire)
                support_points, _, _, _ = _sb_sample_wire(support_edges, samples_per_edge=14)
                support_boundary = {
                    "wire": support_reference_wire,
                    "edges": support_edges,
                    "edge_faces": {_sb_shape_hash(edge): support_face for edge in support_edges},
                    "points": support_points,
                }
        if not support_boundary.get("points"):
            support_points, _, _, _ = _sb_sample_wire(list(support_boundary.get("edges") or []), samples_per_edge=14)
            support_boundary["points"] = support_points
        if not support_boundary.get("edge_faces"):
            support_boundary["edge_faces"] = {
                _sb_shape_hash(edge): support_face for edge in list(support_boundary.get("edges") or [])
            }
        support_boundary = _canonicalize_boundary_by_reference(
            support_boundary,
            support_reference_wire,
            tolerance,
            logger=logger,
            label=f"{prep['interface_label']}:support",
        )

        import os

        support_boundary_exact = support_boundary
        support_boundary_for_seg = support_boundary_exact
        _smooth_env = os.environ.get("BLADE_SURFACE_BLEND_SMOOTH_SUPPORT_SEGMENTS", "").strip().lower()
        smooth_support_segments = _smooth_env not in {"0", "false", "no", "off"}
        if smooth_support_segments and _count_boundary_edges(support_boundary_exact) >= 24:
            support_boundary_for_seg = _build_smoothed_boundary_for_segmentation(
                support_boundary_exact,
                target_points=56,
            )
            _sb_log(
                logger,
                f"{prep['interface_label']}: support boundary smoothing enabled "
                f"(raw_edges={_count_boundary_edges(support_boundary_exact)}, "
                f"seg_points={len(support_boundary_for_seg.get('points') or [])})",
            )

        blade_segments = _sb_segment_boundary_edges(
            blade_boundary,
            prep["frame"],
            feature_points=prep["feature_points"],
        )

        # ── 优先用真实边（含 face 关联）切分 support ──
        # 真实边位于 support face 上，BRepFill_Filling 才能施加 G1 约束。
        # 平滑 BSpline 近似边不在 face 上 → Filling 必然失败 → 降级 loft。
        support_segments = None
        if _count_boundary_edges(support_boundary_exact) >= 4:
            try:
                support_segments = _resegment_exact_edges_by_blade_junctions(
                    support_boundary_exact,
                    blade_segments,
                    prep["frame"],
                    logger=logger,
                    label=str(prep.get("interface_label") or "Interface"),
                )
            except Exception as exc:
                _sb_log(logger, f"{prep['interface_label']}: exact junction re-seg failed: {exc}")
        if support_segments is not None:
            _sb_log(logger, f"{prep['interface_label']}: support re-segmented (exact edges) by blade junctions")
        else:
            # 回退：用平滑点列切分（BSpline 近似，仅 C0/loft 可用）
            support_segments = _resegment_support_by_blade_junctions(
                support_boundary_for_seg,
                blade_segments,
                prep["frame"],
                logger=logger,
                label=str(prep.get("interface_label") or "Interface"),
            )
            if support_segments is not None:
                _sb_log(logger, f"{prep['interface_label']}: support re-segmented (smoothed) by blade junctions")
            else:
                support_segments = _sb_segment_boundary_edges(
                    support_boundary_for_seg,
                    prep["frame"],
                    feature_points=prep["feature_points"],
                    orientation_sign=blade_segments["orientation_sign"],
                )
                _sb_log(logger, f"{prep['interface_label']}: junction re-seg failed, using feature-point seg")

        # 确保 exact_edges 填充
        for name in ("PS", "LE", "SS", "TE"):
            segment = support_segments["segments"].get(name)
            if segment is None:
                continue
            if not segment.get("exact_edges"):
                segment["exact_edges"] = list(segment.get("edges") or [])
                segment["exact_edge_faces"] = dict(segment.get("edge_faces") or {})
        _sb_log(
            logger,
            f"{prep['interface_label']}: 最终工作壳边界 "
            f"(blade_edges={_count_boundary_edges(blade_boundary)}, support_edges={_count_boundary_edges(support_boundary)}, "
            f"blade_orientation={blade_segments.get('orientation_sign')})",
        )

        # ── 诊断日志：打印各段端点坐标用于排查飞面问题 ──
        def _pt_str(pt):
            return f"({pt.X():.4f}, {pt.Y():.4f}, {pt.Z():.4f})"

        for _diag_name in ("PS", "LE", "SS", "TE"):
            _b_seg = blade_segments["segments"][_diag_name]
            _s_seg = support_segments["segments"][_diag_name]
            _b_pts = list(_b_seg.get("points") or [])
            _s_pts = list(_s_seg.get("points") or [])
            _b_start_str = _pt_str(_b_pts[0]) if _b_pts else "N/A"
            _b_end_str = _pt_str(_b_pts[-1]) if _b_pts else "N/A"
            _s_start_str = _pt_str(_s_pts[0]) if _s_pts else "N/A"
            _s_end_str = _pt_str(_s_pts[-1]) if _s_pts else "N/A"
            _sb_log(
                logger,
                f"[DIAG-SEG] {prep['interface_label']}:{_diag_name} BEFORE alignment: "
                f"blade[{_b_start_str} → {_b_end_str}] ({len(_b_pts)} pts), "
                f"support[{_s_start_str} → {_s_end_str}] ({len(_s_pts)} pts)",
            )

        segment_meta = []
        # ── 第一轮：尝试所有 4 段补面，记录失败的段 ──
        segment_results = {}  # name -> (face, support_continuity) or None
        failed_segments = []
        for name in ("PS", "LE", "SS", "TE"):
            blade_segment, support_segment = _sb_segment_alignment(
                blade_segments["segments"][name],
                support_segments["segments"][name],
            )
            # ── 诊断日志：对齐后的端点 ──
            _b_pts_a = list(blade_segment.get("points") or [])
            _s_pts_a = list(support_segment.get("points") or [])
            _sb_log(
                logger,
                f"[DIAG-ALN] {prep['interface_label']}:{name} AFTER alignment: "
                f"blade[{_pt_str(_b_pts_a[0]) if _b_pts_a else 'N/A'} → {_pt_str(_b_pts_a[-1]) if _b_pts_a else 'N/A'}], "
                f"support[{_pt_str(_s_pts_a[0]) if _s_pts_a else 'N/A'} → {_pt_str(_s_pts_a[-1]) if _s_pts_a else 'N/A'}]",
            )
            _sb_log(
                logger,
                f"{prep['interface_label']}:{name} "
                f"(blade_edges={len(blade_segment.get('edges') or [])}, blade_pts={len(blade_segment.get('points') or [])}, "
                f"support_edges={len(support_segment.get('edges') or [])}, support_pts={len(support_segment.get('points') or [])})",
            )
            # Use exact edge endpoints for guide edges so that the
            # shared-edge wire loop in _sb_build_fill_face_with_shared_edges
            # can close without vertex gaps.  Fall back to sampled points
            # only when edges are unavailable.
            _blade_edges_for_guide = list(blade_segment.get("edges") or [])
            _support_edges_for_guide = list(support_segment.get("edges") or [])
            if _blade_edges_for_guide:
                _blade_guide_start = _sb_edge_endpoints(_blade_edges_for_guide[0])[0]
                _blade_guide_end = _sb_edge_endpoints(_blade_edges_for_guide[-1])[1]
            else:
                _blade_guide_start = blade_segment["points"][0]
                _blade_guide_end = blade_segment["points"][-1]
            if _support_edges_for_guide:
                _support_guide_start = _sb_edge_endpoints(_support_edges_for_guide[0])[0]
                _support_guide_end = _sb_edge_endpoints(_support_edges_for_guide[-1])[1]
            else:
                _support_guide_start = support_segment["points"][0]
                _support_guide_end = support_segment["points"][-1]
            # ── 诊断日志：guide 端点距离 ──
            _gs_dist = _blade_guide_start.Distance(_support_guide_start)
            _ge_dist = _blade_guide_end.Distance(_support_guide_end)
            _sb_log(
                logger,
                f"[DIAG-GUIDE] {prep['interface_label']}:{name} "
                f"guide_start blade{_pt_str(_blade_guide_start)}→support{_pt_str(_support_guide_start)} dist={_gs_dist:.4f}, "
                f"guide_end blade{_pt_str(_blade_guide_end)}→support{_pt_str(_support_guide_end)} dist={_ge_dist:.4f}",
            )
            guide_start = _sb_get_shared_guide_edge(
                guide_edge_cache,
                _blade_guide_start,
                _support_guide_start,
                prep["frame"]["normal"],
                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
            )
            guide_end = _sb_get_shared_guide_edge(
                guide_edge_cache,
                _blade_guide_end,
                _support_guide_end,
                prep["frame"]["normal"],
                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
            )

            # ── 补面前验证：检查 blade-support 距离一致性，防止飞面 ──
            _validated_ok = True
            if _b_pts_a and _s_pts_a:
                import numpy as np
                _pair_dists = []
                _sample_count = min(len(_b_pts_a), len(_s_pts_a), 8)
                for _si in range(_sample_count):
                    _bi = int(_si * (len(_b_pts_a) - 1) / max(_sample_count - 1, 1))
                    _sui = int(_si * (len(_s_pts_a) - 1) / max(_sample_count - 1, 1))
                    _pair_dists.append(_b_pts_a[_bi].Distance(_s_pts_a[_sui]))
                if _pair_dists:
                    _mean_d = float(np.mean(_pair_dists))
                    _max_d = float(np.max(_pair_dists))
                    # 如果最大距离是平均距离的 5 倍以上，说明段匹配有严重偏差
                    if _mean_d > 1e-6 and _max_d > _mean_d * 5.0:
                        _sb_log(
                            logger,
                            f"[WARN] {prep['interface_label']}:{name} blade-support distance anomaly: "
                            f"mean={_mean_d:.4f}, max={_max_d:.4f}, ratio={_max_d/_mean_d:.1f}",
                        )
                        _validated_ok = False

            fill_blade_segment = blade_segment
            fill_support_segment = support_segment
            if _should_pre_simplify_fill_segments(blade_segment, support_segment):
                fill_blade_segment = _simplify_segment_for_fill(blade_segment, preserve_exact_edges=True)
                fill_support_segment = _simplify_segment_for_fill(support_segment, preserve_exact_edges=True)
            try:
                face, support_continuity = _build_fill_face_with_fallbacks(
                    final_blade_faces,
                    support_face,
                    fill_blade_segment,
                    fill_support_segment,
                    prep["frame"]["normal"],
                    prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
                    tolerance=tolerance,
                    guide_start=guide_start,
                    guide_end=guide_end,
                    logger=logger,
                    interface_label=str(prep.get("interface_label") or "Interface"),
                    segment_name=str(name),
                    force_energy_patch=use_energy_patch,
                    frame=prep.get("frame"),
                    support_plane_point=prep.get("section_center"),
                )
                # ── 补面后验证：检查生成面的位置是否合理 ──
                if not _validated_ok:
                    # 距离异常但仍生成了面 —— 检查面中心是否在合理范围内
                    try:
                        _fill_center = _sb_edge_midpoint(list(_sb_wire_edges(
                            _sb_make_wire_from_edges(list(blade_segment.get("edges") or []))
                        ) or [])[0]) if blade_segment.get("edges") else _b_pts_a[len(_b_pts_a)//2]
                        from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape as _DistSS
                        _check_dist = _DistSS(face, _sb_build_compound(final_blade_faces))
                        _check_dist.Perform()
                        _face_blade_dist = float(_check_dist.Value()) if _check_dist.IsDone() else 999.0
                        _expected_max = prep.get("radius", 1.0) * 3.0
                        if _face_blade_dist > _expected_max:
                            _sb_log(
                                logger,
                                f"[WARN] {prep['interface_label']}:{name} 补面距离叶身 {_face_blade_dist:.2f}mm "
                                f"超过阈值 {_expected_max:.2f}mm，丢弃该飞面",
                            )
                            failed_segments.append(name)
                            segment_results[name] = None
                            continue
                    except Exception:
                        pass  # 验证失败不阻塞，保留补面
                segment_results[name] = (face, support_continuity)
            except Exception as seg_exc:
                _sb_log(
                    logger,
                    f"{prep['interface_label']}:{name} 补面失败: {seg_exc}",
                )
                failed_segments.append(name)
                segment_results[name] = None

        # ── 第二轮：对失败的段尝试合并到相邻段重新补面 ──
        if failed_segments:
            _sb_log(
                logger,
                f"{prep['interface_label']}: 以下段补面失败，尝试合段补救: {failed_segments}",
            )
            # 相邻关系: PS→LE→SS→TE→PS (循环)
            _cycle = ["PS", "LE", "SS", "TE"]
            for _failed_name in list(failed_segments):
                _fi = _cycle.index(_failed_name)
                _prev_name = _cycle[(_fi - 1) % 4]
                _next_name = _cycle[(_fi + 1) % 4]
                # 尝试将失败段合并到前一个已成功的段
                _merge_target = None
                if segment_results.get(_prev_name) is not None:
                    _merge_target = _prev_name
                elif segment_results.get(_next_name) is not None:
                    _merge_target = _next_name
                if _merge_target is not None:
                    try:
                        _merged_blade = dict(blade_segments["segments"][_merge_target])
                        _merged_support = dict(support_segments["segments"][_merge_target])
                        _failed_blade = blade_segments["segments"][_failed_name]
                        _failed_support = support_segments["segments"][_failed_name]
                        # 合并点列
                        _prepend = (_cycle.index(_failed_name) < _cycle.index(_merge_target)) or \
                                   (_failed_name == "TE" and _merge_target == "PS")
                        _merge_segment_into(
                            {"src": _failed_blade, "tgt": _merged_blade},
                            "src", "tgt", prepend=_prepend,
                        )
                        _merge_segment_into(
                            {"src": _failed_support, "tgt": _merged_support},
                            "src", "tgt", prepend=_prepend,
                        )
                        _merged_blade_a, _merged_support_a = _sb_segment_alignment(
                            _merged_blade, _merged_support,
                        )
                        _m_b_pts = list(_merged_blade_a.get("points") or [])
                        _m_s_pts = list(_merged_support_a.get("points") or [])
                        if _m_b_pts and _m_s_pts:
                            _m_b_guide_start = _m_b_pts[0]
                            _m_b_guide_end = _m_b_pts[-1]
                            _m_s_guide_start = _m_s_pts[0]
                            _m_s_guide_end = _m_s_pts[-1]
                            _m_guide_start = _sb_get_shared_guide_edge(
                                guide_edge_cache, _m_b_guide_start, _m_s_guide_start,
                                prep["frame"]["normal"],
                                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
                            )
                            _m_guide_end = _sb_get_shared_guide_edge(
                                guide_edge_cache, _m_b_guide_end, _m_s_guide_end,
                                prep["frame"]["normal"],
                                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
                            )
                            _m_fill_blade = _simplify_segment_for_fill(_merged_blade_a, preserve_exact_edges=True)
                            _m_fill_support = _simplify_segment_for_fill(_merged_support_a, preserve_exact_edges=True)
                            _m_face, _m_cont = _build_fill_face_with_fallbacks(
                                final_blade_faces, support_face,
                                _m_fill_blade, _m_fill_support,
                                prep["frame"]["normal"],
                                prep.get("radius", prep["offset_values"][0] if prep.get("offset_values") else 1.0),
                                tolerance=tolerance,
                                guide_start=_m_guide_start,
                                guide_end=_m_guide_end,
                                logger=logger,
                                interface_label=str(prep.get("interface_label") or "Interface"),
                                segment_name=f"{_merge_target}+{_failed_name}",
                                force_energy_patch=use_energy_patch,
                                frame=prep.get("frame"),
                                support_plane_point=prep.get("section_center"),
                            )
                            # 用合并面替代原来的成功面
                            segment_results[_merge_target] = (_m_face, _m_cont)
                            segment_results[_failed_name] = "merged"
                            failed_segments.remove(_failed_name)
                            _sb_log(
                                logger,
                                f"{prep['interface_label']}: 段 {_failed_name} 已合并到 {_merge_target} 补面成功",
                            )
                    except Exception as merge_exc:
                        _sb_log(
                            logger,
                            f"{prep['interface_label']}: 段 {_failed_name} 合并到 {_merge_target} 也失败: {merge_exc}",
                        )

        for name in ("PS", "LE", "SS", "TE"):
            result = segment_results.get(name)
            if result is None:
                _sb_log(logger, f"{prep['interface_label']}:{name} 最终未能生成补面，跳过")
                continue
            if result == "merged":
                continue  # 已合并到其他段
            face, support_continuity = result
            blend_faces.append(face)
            segment_meta.append(
                {
                    "segment": name,
                    "root_continuity": support_continuity,
                    "blade_continuity": "G2",
                    "guide_continuity": "C0",
                }
            )
        _sb_log(logger, f"{prep['interface_label']}: 已基于最终工作壳重建 {len(segment_meta)} 张过渡面")
        interface_meta.append(
            {
                "interface_id": prep["interface_id"],
                "label": prep["interface_label"],
                "segment_count": len(segment_meta),
                "segments": segment_meta,
            }
        )
    return blend_faces, interface_meta


def _apply_multi_interface_trim_plan(blade_shell, root_shape, preparations, tolerance, logger=None):
    final_blade_faces, blade_boundaries = _sb_split_blade_faces(
        blade_shell,
        preparations,
        tolerance,
        logger=logger,
    )
    final_support_faces, trimmed_support_faces, support_boundaries = _sb_trim_root_faces(
        root_shape,
        preparations,
        tolerance,
    )

    stage_states = []
    for prep in preparations:
        interface_id = prep["interface_id"]
        blade_boundary = blade_boundaries.get(interface_id) or {}
        support_boundary = support_boundaries.get(interface_id) or {}
        split_source = str(prep.get("blade_split_source") or "unknown")
        stage_states.append(
            {
                "prep": prep,
                "blade_faces": final_blade_faces,
                "blade_boundary": blade_boundary,
                "support_faces": final_support_faces,
                "support_boundary": support_boundary,
                "support_face": trimmed_support_faces[interface_id],
                "split_face_count": len(final_blade_faces),
                "cut_edge_count": _count_boundary_edges(blade_boundary),
                "split_mode": "multi-plan",
            }
        )
        _sb_log(
            logger,
            f"{prep['interface_label']}: 一次性 trim plan 已应用 "
            f"(blade_faces={len(final_blade_faces)}, "
            f"blade_boundary_edges={_count_boundary_edges(blade_boundary)}, "
            f"blade_split_source={split_source}, "
            f"support_faces={len(final_support_faces)}, "
            f"support_boundary_edges={_count_boundary_edges(support_boundary)})",
        )
    return final_blade_faces, final_support_faces, stage_states


def _sb_build_surface_blend_multi_trim_plan(
    blade_shape,
    root_shape,
    preparations,
    tolerance,
    logger=None,
    use_energy_patch=None,
):
    blade_shell = _sb_extract_outer_shell(blade_shape)
    final_blade_faces, final_support_faces, stage_states = _apply_multi_interface_trim_plan(
        blade_shell,
        root_shape,
        preparations,
        tolerance,
        logger=logger,
    )
    accumulated_blend_faces, interface_meta = _build_interface_blends_from_final_state(
        final_blade_faces,
        final_support_faces,
        stage_states,
        tolerance,
        logger=logger,
        use_energy_patch=use_energy_patch,
    )
    solid = _sb_sew_and_make_solid(
        final_blade_faces,
        final_support_faces,
        accumulated_blend_faces,
        tolerance,
        logger=logger,
    )
    return solid, {
        "interface_count": len(interface_meta),
        "interfaces": interface_meta,
        "tolerance": float(tolerance),
        "pipeline": "surface_blend_multi_interface_trim_plan",
    }


def _sb_sew_lenient(blade_faces, root_faces, blend_faces, tolerance, logger=None):
    """Lenient sewing fallback: accept non-closed shells / fix orientations aggressively."""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid
    from OCC.Core.BRepLib import breplib_OrientClosedSolid
    from OCC.Core.BRepCheck import BRepCheck_Analyzer
    from OCC.Core.ShapeFix import ShapeFix_Shell, ShapeFix_Solid, ShapeFix_Shape
    from OCC.Core.TopAbs import TopAbs_SHELL, TopAbs_SOLID
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods

    all_faces = list(blade_faces) + list(root_faces) + list(blend_faces)
    input_face_count = len(all_faces)
    # Stage 1: aggressive sewing with large tolerance
    # 限制最大容差为 0.5，避免过大容差导致原始面几何变形
    best_shell = None
    best_free = len(all_faces) * 10
    for sew_tol in (0.1, 0.3, 0.5):
        sewing = BRepBuilderAPI_Sewing(sew_tol)
        sewing.SetFaceMode(True)
        sewing.SetNonManifoldMode(False)
        for face in all_faces:
            sewing.Add(face)
        sewing.Perform()
        sewed = sewing.SewedShape()
        free = int(sewing.NbFreeEdges()) if hasattr(sewing, "NbFreeEdges") else -1
        _sb_log(logger, f"lenient sew tol={sew_tol}: free_edges={free}")
        if _sb_is_null(sewed):
            continue
        # Extract shells — 使用 _sb_extract_outer_shell 的合并逻辑（与 fillet_algo 一致）
        try:
            merged_shell = _sb_extract_outer_shell(sewed)
            shell_faces = len(_sb_extract_faces(merged_shell))
            _sb_log(logger, f"lenient sew tol={sew_tol}: merged shell faces={shell_faces}/{input_face_count}")
            if free < best_free:
                best_free = free
                best_shell = merged_shell
        except Exception:
            # _sb_extract_outer_shell 失败，退回按面数取最大 shell
            exp = TopExp_Explorer(sewed, TopAbs_SHELL)
            shells = []
            while exp.More():
                try:
                    shells.append(topods.Shell(exp.Current()))
                except Exception:
                    pass
                exp.Next()
            if shells:
                shell = max(shells, key=lambda s: len(_sb_extract_faces(s)))
                if free < best_free:
                    best_free = free
                    best_shell = shell

    if best_shell is None:
        raise RuntimeError("宽容缝合也无法产出壳体")

    # Stage 2: fix face orientation
    try:
        fixer = ShapeFix_Shell(best_shell)
        fixer.FixFaceOrientation(best_shell, True, False)
        fixer.Perform()
        fixed = fixer.Shell()
        if not _sb_is_null(fixed):
            best_shell = fixed
    except Exception:
        pass

    # Stage 3: make solid
    try:
        maker = BRepBuilderAPI_MakeSolid(best_shell)
        solid = maker.Solid() if hasattr(maker, "Solid") else maker.Shape()
        if _sb_is_null(solid) or int(solid.ShapeType()) != int(TopAbs_SOLID):
            raise RuntimeError(
                f"宽容缝合实体化得到非实体类型: {int(solid.ShapeType()) if not _sb_is_null(solid) else -1}"
            )
        try:
            breplib_OrientClosedSolid(solid)
        except Exception:
            pass
        analyzer = BRepCheck_Analyzer(solid)
        if analyzer.IsValid():
            return solid
        # Try ShapeFix_Solid
        sf = ShapeFix_Solid()
        sf.Init(solid)
        sf.Perform()
        fixed_solid = sf.Solid()
        if not _sb_is_null(fixed_solid):
            if int(fixed_solid.ShapeType()) != int(TopAbs_SOLID):
                raise RuntimeError(f"宽容缝合 ShapeFix_Solid 返回非实体类型: {int(fixed_solid.ShapeType())}")
            try:
                breplib_OrientClosedSolid(fixed_solid)
            except Exception:
                pass
            fa = BRepCheck_Analyzer(fixed_solid)
            if fa.IsValid():
                return fixed_solid
            # Accept even if not perfectly valid — return best effort
            _sb_log(logger, f"宽容缝合：实体校验未通过但返回最佳结果 (free_edges={best_free})")
            return fixed_solid
        _sb_log(logger, f"宽容缝合：返回未完全校验的实体 (free_edges={best_free})")
        return solid
    except Exception as exc:
        raise RuntimeError(f"宽容缝合实体化失败: {exc}") from exc


def _sb_build_surface_blend_sequential_state(
    blade_shape,
    root_shape,
    candidates,
    radius,
    tolerance,
    logger=None,
    span_axis=None,
    use_energy_patch=None,
):
    original_blade_shell = _sb_extract_outer_shell(blade_shape)
    current_blade_shell = original_blade_shell
    current_blade_faces = _sb_extract_faces(current_blade_shell)
    current_support_faces = _sb_extract_faces(root_shape)
    stage_states = []

    ordered_candidates = sorted(candidates, key=lambda item: float(item["z"]))
    for idx, candidate in enumerate(ordered_candidates, start=1):
        stage_candidate = dict(candidate)
        stage_candidate["label"] = "Root" if len(ordered_candidates) == 1 or idx == 1 else "Shroud"
        stage_candidate["interface_id"] = f"IF-{idx:02d}"
        if len(ordered_candidates) > 1:
            if idx == 1:
                stage_candidate["keep_reference_z"] = float(ordered_candidates[idx]["z"])
            else:
                stage_candidate["keep_reference_z"] = float(ordered_candidates[idx - 2]["z"])
        current_support_shape = _sb_build_compound(current_support_faces)
        try:
            state = _build_single_interface_trim_state(
                current_blade_shell,
                current_support_shape,
                stage_candidate,
                radius,
                tolerance,
                span_axis=span_axis,
                logger=logger,
                fallback_blade_faces=current_blade_faces,
                prep_blade_shell=original_blade_shell,
            )
        except Exception as stage_exc:
            raise RuntimeError(f"{stage_candidate['label']}: 顺序裁剪阶段失败: {stage_exc}") from stage_exc
        stage_states.append(state)
        current_blade_faces = state["blade_faces"]
        if idx < len(ordered_candidates):
            current_blade_shell = _make_open_shell_from_faces(current_blade_faces, tolerance)
        current_support_faces = state["support_faces"]
    try:
        accumulated_blend_faces, interface_meta = _build_interface_blends_from_final_state(
            current_blade_faces,
            current_support_faces,
            stage_states,
            tolerance,
            logger=logger,
            use_energy_patch=use_energy_patch,
        )
    except Exception as blend_exc:
        _sb_log(logger, f"sequential blend 面构建失败: {blend_exc}")
        raise

    _sb_log(
        logger,
        f"sequential sew input: blade={len(current_blade_faces)}, "
        f"support={len(current_support_faces)}, blend={len(accumulated_blend_faces)}",
    )

    try:
        solid = _sb_sew_and_make_solid(
            current_blade_faces,
            current_support_faces,
            accumulated_blend_faces,
            tolerance,
            logger=logger,
        )
    except Exception as sew_exc:
        _sb_log(logger, f"一次性缝合失败 ({sew_exc})，尝试分段缝合: blade+blend → shell → shell+support")
        # --- Staged sewing fallback ---
        # Stage 1: sew blade + blend into a partial shell
        try:
            solid = _sb_sew_and_make_solid(
                current_blade_faces,
                [],
                accumulated_blend_faces,
                tolerance,
                logger=logger,
            )
        except Exception:
            # Stage 1 also failed → try even more lenient: sew ALL, skip solid check
            _sb_log(logger, "分段缝合第一步也失败，退回宽容缝合")
            solid = _sb_sew_lenient(
                current_blade_faces,
                current_support_faces,
                accumulated_blend_faces,
                tolerance,
                logger=logger,
            )

    return solid, {
        "interface_count": len(interface_meta),
        "interfaces": interface_meta,
        "tolerance": float(tolerance),
        "pipeline": "surface_blend_sequential_blade_shell_state",
    }


def _sb_build_trimmed_state_only(blade_shape, root_shape, preparations, tolerance, logger=None):
    """Only run trimming and return open-shell compound for debug visualization."""
    blade_shell = _sb_extract_outer_shell(blade_shape)
    final_blade_faces, final_support_faces, stage_states = _apply_multi_interface_trim_plan(
        blade_shell,
        root_shape,
        preparations,
        tolerance,
        logger=logger,
    )
    trimmed_shape = _sb_build_compound(list(final_blade_faces) + list(final_support_faces))
    interface_meta = []
    for stage in stage_states:
        prep = stage.get("prep") or {}
        interface_meta.append(
            {
                "interface_id": prep.get("interface_id"),
                "label": prep.get("interface_label"),
                "segment_count": 0,
                "segments": [],
                "blade_boundary_edges": _count_boundary_edges(stage.get("blade_boundary") or {}),
                "support_boundary_edges": _count_boundary_edges(stage.get("support_boundary") or {}),
            }
        )
    guide_preview_items, lambda_preview_items = _collect_stage_guide_preview_items(
        stage_states,
        tolerance,
        logger=logger,
    )
    meta = {
        "interface_count": len(interface_meta),
        "interfaces": interface_meta,
        "tolerance": float(tolerance),
        "pipeline": "surface_blend_trim_only_multi_interface",
        "trim_only": True,
        "shape_kind": "open_shell_compound",
        "blade_face_count": len(final_blade_faces),
        "support_face_count": len(final_support_faces),
        "guide_preview_items": guide_preview_items,
        "lambda_preview_items": lambda_preview_items,
    }
    _sb_log(
        logger,
        f"trim-only: 输出裁剪态 blade_faces={len(final_blade_faces)}, support_faces={len(final_support_faces)}，"
        "已跳过补面/缝合/实体化。",
    )
    _sb_log(
        logger,
        f"trim-only: guide/lambda preview ready ({len(guide_preview_items)} guides, {len(lambda_preview_items)} λ-sections)",
    )
    return trimmed_shape, meta


def _sb_build_trimmed_state_only_sequential(
    blade_shape,
    root_shape,
    candidates,
    radius,
    tolerance,
    logger=None,
    span_axis=None,
):
    """Trim-only path with enforced directional trims per interface."""
    original_blade_shell = _sb_extract_outer_shell(blade_shape)
    current_blade_shell = original_blade_shell
    current_blade_faces = _sb_extract_faces(current_blade_shell)
    current_support_faces = _sb_extract_faces(root_shape)
    stage_states = []

    ordered_candidates = sorted(candidates, key=lambda item: float(item["z"]))
    for idx, candidate in enumerate(ordered_candidates, start=1):
        stage_candidate = dict(candidate)
        stage_candidate["label"] = "Root" if len(ordered_candidates) == 1 or idx == 1 else "Shroud"
        stage_candidate["interface_id"] = f"IF-{idx:02d}"
        if len(ordered_candidates) > 1:
            if idx == 1:
                stage_candidate["keep_reference_z"] = float(ordered_candidates[idx]["z"])
            else:
                stage_candidate["keep_reference_z"] = float(ordered_candidates[idx - 2]["z"])
        current_support_shape = _sb_build_compound(current_support_faces)
        state = _build_single_interface_trim_state(
            current_blade_shell,
            current_support_shape,
            stage_candidate,
            radius,
            tolerance,
            span_axis=span_axis,
            logger=logger,
            fallback_blade_faces=current_blade_faces,
            prep_blade_shell=original_blade_shell,
        )
        stage_states.append(state)
        current_blade_faces = state["blade_faces"]
        if idx < len(ordered_candidates):
            current_blade_shell = _make_open_shell_from_faces(current_blade_faces, tolerance)
        current_support_faces = state["support_faces"]

    trimmed_shape = _sb_build_compound(list(current_blade_faces) + list(current_support_faces))
    interface_meta = []
    for stage in stage_states:
        prep = stage.get("prep") or {}
        interface_meta.append(
            {
                "interface_id": prep.get("interface_id"),
                "label": prep.get("interface_label"),
                "segment_count": 0,
                "segments": [],
                "trim_direction": prep.get("trim_direction"),
                "blade_boundary_edges": _count_boundary_edges(stage.get("blade_boundary") or {}),
                "support_boundary_edges": _count_boundary_edges(stage.get("support_boundary") or {}),
            }
        )
    guide_preview_items, lambda_preview_items = _collect_stage_guide_preview_items(
        stage_states,
        tolerance,
        logger=logger,
    )
    meta = {
        "interface_count": len(interface_meta),
        "interfaces": interface_meta,
        "tolerance": float(tolerance),
        "pipeline": "surface_blend_trim_only_sequential",
        "trim_only": True,
        "shape_kind": "open_shell_compound",
        "blade_face_count": len(current_blade_faces),
        "support_face_count": len(current_support_faces),
        "guide_preview_items": guide_preview_items,
        "lambda_preview_items": lambda_preview_items,
    }
    _sb_log(
        logger,
        f"trim-only(sequential): blade_faces={len(current_blade_faces)}, support_faces={len(current_support_faces)}",
    )
    _sb_log(
        logger,
        f"trim-only(sequential): guide/lambda preview ready ({len(guide_preview_items)} guides, "
        f"{len(lambda_preview_items)} λ-sections)",
    )
    return trimmed_shape, meta


def apply_surface_blend_transition(
    blade_shape,
    root_shape,
    radius,
    tolerance=1.0e-4,
    logger=None,
    trim_only=False,
    span_axis=None,
    use_energy_patch=None,
):
    """Apply shell-first surface blend. Multi-interface uses one-shot trim plan by default."""
    import os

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
        prep = blender._prepare_geometry(
            interface_id=f"IF-{idx:02d}",
            interface_label=label,
            logger=logger,
        )
        prep["trim_direction"] = "z-" if label == "Root" else "z+"
        preparations.append(prep)
        _sb_log(logger, f"{label}: 已识别到有效接口面，准备进入曲面裁剪与缝合阶段")

    if bool(trim_only):
        _sb_log(logger, "SurfaceBlendFillet 进入 trim-only 模式：仅显示裁剪结果。")
        if len(candidates) > 1:
            return _sb_build_trimmed_state_only_sequential(
                blade_shape,
                root_shape,
                candidates,
                radius,
                tolerance,
                logger=logger,
                span_axis=span_axis,
            )
        return _sb_build_trimmed_state_only(
            blade_shape,
            root_shape,
            preparations,
            tolerance,
            logger=logger,
        )

    if len(candidates) > 1:
        use_multi_plan = os.environ.get("BLADE_SURFACE_BLEND_USE_MULTI_PLAN", "").strip().lower() in {
            "1",
            "true",
            "yes",
            "on",
        }
        if use_multi_plan:
            _sb_log(logger, "检测到多接口，按环境变量要求使用 multi-interface trim plan。")
            try:
                solid, meta = _sb_build_surface_blend_multi_trim_plan(
                    blade_shape,
                    root_shape,
                    preparations,
                    tolerance,
                    logger=logger,
                    use_energy_patch=use_energy_patch,
                )
            except Exception as plan_exc:
                allow_fallback = os.environ.get("BLADE_SURFACE_BLEND_FALLBACK_SEQUENTIAL", "").strip().lower() in {
                    "1",
                    "true",
                    "yes",
                    "on",
                }
                if not allow_fallback:
                    raise RuntimeError(
                        f"multi-interface trim plan 失败（已关闭顺序回退）: {plan_exc}"
                    ) from plan_exc
                _sb_log(logger, f"multi-interface trim plan 失败，退回 Root->Shroud 顺序裁剪路径: {plan_exc}")
                solid, meta = _sb_build_surface_blend_sequential_state(
                    blade_shape,
                    root_shape,
                    candidates,
                    radius,
                    tolerance,
                    logger=logger,
                    span_axis=span_axis,
                    use_energy_patch=use_energy_patch,
                )
        else:
            _sb_log(logger, "检测到多接口，默认使用 Root->Shroud 顺序裁剪（Root 向Z-，Shroud 向Z+）。")
            solid, meta = _sb_build_surface_blend_sequential_state(
                blade_shape,
                root_shape,
                candidates,
                radius,
                tolerance,
                logger=logger,
                span_axis=span_axis,
                use_energy_patch=use_energy_patch,
            )
    else:
        if use_energy_patch is None:
            solid, meta = _sb_build_surface_blend(
                blade_shape,
                root_shape,
                preparations,
                tolerance,
                logger=logger,
            )
            meta.setdefault("pipeline", "surface_blend_multi_interface")
        else:
            solid, meta = _sb_build_surface_blend_sequential_state(
                blade_shape,
                root_shape,
                candidates,
                radius,
                tolerance,
                logger=logger,
                span_axis=span_axis,
                use_energy_patch=use_energy_patch,
            )
            meta.setdefault("pipeline", "surface_blend_single_interface_sequential")
    _sb_log(logger, f"SurfaceBlendFillet: 完成 {meta['interface_count']} 个接口的 G2/G1 过渡重构")
    if use_energy_patch is not None:
        meta["use_energy_patch"] = bool(use_energy_patch)
    return solid, meta
