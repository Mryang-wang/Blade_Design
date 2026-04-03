# -*- coding: utf-8 -*-
"""
文件用途：
- 基于单接口截线生成双侧 footprint：
  1) 叶身侧蓝线（用于 split/裁切）
  2) 叶根/围带侧橙线（用于支撑侧裁切与补面约束）
- 同时提供预览显示线（可平滑）与真实分割线（用于几何运算）分离机制。

主要函数：
- `build_dual_footprints()`：本文件主入口。
- `_project_points_to_blade_shell()`：将偏移点投影回叶身壳体，形成蓝线。
- `_insert_boundary_crossings()`：在跨面处插入边界交点，降低 split 失败率。
- `_stabilize_blade_points()` / `_stabilize_support_points()`：对点链进行去噪和稳定化。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List


@dataclass
class InterfaceFootprints:
    """单接口 footprint 结果容器（蓝线、橙线、预览线及元信息）。"""
    interface_id: str
    interface_label: str
    blade_wire: Any
    support_wire: Any
    preview_blade_display_wire: Any
    preview_blade_wire: Any
    preview_support_wire: Any
    blade_points: List[Any]
    support_points: List[Any]
    offset_values: List[float]
    metadata: Dict[str, Any] = field(default_factory=dict)

def _clean_closed_points(points):
    """清理闭合点列中的重复点，保留不重复的闭环采样点。"""
    clean = []
    for point in points:
        if clean and clean[-1].Distance(point) <= 1.0e-7:
            continue
        clean.append(point)
    if len(clean) >= 2 and clean[0].Distance(clean[-1]) <= 1.0e-7:
        clean.pop()
    return clean


def _clean_closed_points_tol(points, tolerance):
    """按给定容差清理闭合点列中的重复点。"""
    clean = []
    tol = max(float(tolerance), 1.0e-9)
    for point in points:
        if clean and clean[-1].Distance(point) <= tol:
            continue
        clean.append(point)
    if len(clean) >= 2 and clean[0].Distance(clean[-1]) <= tol:
        clean.pop()
    return clean


def _remove_polyline_artifacts(
    points,
    min_segment=0.004,
    spike_short=0.28,
    spike_ratio=8.0,
    spike_angle=120.0,
    collinear_angle=179.0,
    blade_faces=None,
    protect_face_transitions=False,
):
    """去除折线中的微小锯齿点与退化短边。"""
    import math
    import numpy as np
    from OCC.Core.gp import gp_Pnt

    pts = [gp_Pnt(p.X(), p.Y(), p.Z()) for p in points]
    pts = _clean_closed_points_tol(pts, min_segment * 0.5)
    if len(pts) < 8:
        return pts

    changed = True
    loop_guard = 0
    while changed and len(pts) > 18 and loop_guard < 16:
        loop_guard += 1
        changed = False
        n = len(pts)
        remove_idx = set()
        protected_idx = set()
        if protect_face_transitions and blade_faces:
            from core.algo import fillet_algo as _fa

            face_ids = []
            for point in pts:
                face = _fa._sb_find_nearest_face(point, blade_faces)
                face_ids.append(_fa._sb_shape_hash(face) if face is not None else None)
            for idx in range(n):
                if face_ids[idx] != face_ids[(idx - 1) % n] or face_ids[idx] != face_ids[(idx + 1) % n]:
                    protected_idx.add(idx)
        for idx in range(n):
            if idx in protected_idx:
                continue
            p_prev = np.asarray((pts[(idx - 1) % n].X(), pts[(idx - 1) % n].Y(), pts[(idx - 1) % n].Z()), dtype=float)
            p_curr = np.asarray((pts[idx].X(), pts[idx].Y(), pts[idx].Z()), dtype=float)
            p_next = np.asarray((pts[(idx + 1) % n].X(), pts[(idx + 1) % n].Y(), pts[(idx + 1) % n].Z()), dtype=float)

            v1 = p_prev - p_curr
            v2 = p_next - p_curr
            l1 = float(np.linalg.norm(v1))
            l2 = float(np.linalg.norm(v2))
            if l1 <= min_segment or l2 <= min_segment:
                remove_idx.add(idx)
                continue

            cos_theta = float(np.dot(v1, v2) / max(l1 * l2, 1.0e-12))
            cos_theta = max(-1.0, min(1.0, cos_theta))
            angle = float(math.degrees(math.acos(cos_theta)))
            short_len = min(l1, l2)
            long_len = max(l1, l2)
            ratio = long_len / max(short_len, 1.0e-9)

            if angle < spike_angle and short_len < spike_short and ratio > spike_ratio:
                remove_idx.add(idx)
                continue
            if angle > collinear_angle and short_len < spike_short * 1.5:
                remove_idx.add(idx)
                continue

        if remove_idx:
            pts = [point for idx, point in enumerate(pts) if idx not in remove_idx]
            pts = _clean_closed_points_tol(pts, min_segment * 0.5)
            changed = True
    return pts


def _smooth_points_on_support_face(face, points, tolerance):
    """在 support face 的 UV 域进行受限平滑。"""
    import numpy as np
    from OCC.Core.BRep import BRep_Tool
    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    pts = _clean_closed_points_tol(points, max(float(tolerance) * 20.0, 1.0e-4))
    if len(pts) < 8:
        return pts

    projected = []
    uv_values = []
    for point in pts:
        try:
            nearest, u_val, v_val, _ = _fa._sb_surface_project_point(face, point)
            projected.append(nearest)
            uv_values.append((float(u_val), float(v_val)))
        except Exception:
            return pts

    uv = np.asarray(uv_values, dtype=float)
    uv_ref = uv.copy()
    edge_uv = np.linalg.norm(np.roll(uv, -1, axis=0) - uv, axis=1)
    base_step = max(float(np.median(edge_uv)) if len(edge_uv) > 0 else 0.0, 1.0e-8)
    max_step = max(base_step * 0.35, float(tolerance) * 60.0)
    max_dev = max(base_step * 0.90, float(tolerance) * 200.0)

    for _ in range(3):
        prev_uv = np.roll(uv, 1, axis=0)
        next_uv = np.roll(uv, -1, axis=0)
        delta = 0.35 * (0.5 * (prev_uv + next_uv) - uv)

        step_norm = np.linalg.norm(delta, axis=1)
        step_scale = np.ones_like(step_norm)
        over_step = step_norm > max_step
        step_scale[over_step] = max_step / step_norm[over_step]
        uv = uv + delta * step_scale[:, None]

        dev = uv - uv_ref
        dev_norm = np.linalg.norm(dev, axis=1)
        dev_scale = np.ones_like(dev_norm)
        over_dev = dev_norm > max_dev
        dev_scale[over_dev] = max_dev / dev_norm[over_dev]
        uv = uv_ref + dev * dev_scale[:, None]

    surface = BRep_Tool.Surface(face)
    spatial_cap = max(float(tolerance) * 700.0, 0.35)
    smoothed = []
    for idx, (u_val, v_val) in enumerate(uv):
        try:
            candidate = surface.Value(float(u_val), float(v_val))
        except Exception:
            candidate = projected[idx]
        ref = projected[idx]
        dist = float(candidate.Distance(ref))
        if dist > spatial_cap and dist > 1.0e-12:
            ratio = spatial_cap / dist
            candidate = gp_Pnt(
                float(ref.X() + (candidate.X() - ref.X()) * ratio),
                float(ref.Y() + (candidate.Y() - ref.Y()) * ratio),
                float(ref.Z() + (candidate.Z() - ref.Z()) * ratio),
            )
        smoothed.append(candidate)

    return _clean_closed_points_tol(smoothed, max(float(tolerance) * 20.0, 1.0e-4))


def _smooth_points_on_blade_shell(
    blade_shell,
    points,
    tolerance,
    iterations=3,
    alpha=0.32,
    max_move=None,
    protect_face_transitions=True,
):
    """在 blade shell 上对蓝线做受限平滑，保留跨面过渡点。"""
    import numpy as np
    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    pts = _clean_closed_points_tol(points, max(float(tolerance) * 20.0, 1.0e-4))
    if len(pts) < 8:
        return pts
    blade_faces = _fa._sb_extract_faces(blade_shell)
    if not blade_faces:
        return pts

    face_by_hash = {_fa._sb_shape_hash(face): face for face in blade_faces}
    face_ids = []
    for point in pts:
        face = _fa._sb_find_nearest_face(point, blade_faces)
        face_ids.append(_fa._sb_shape_hash(face) if face is not None else None)

    protected_idx = set()
    n = len(pts)
    if bool(protect_face_transitions):
        for idx in range(n):
            if face_ids[idx] != face_ids[(idx - 1) % n] or face_ids[idx] != face_ids[(idx + 1) % n]:
                protected_idx.add(idx)

    alpha = float(alpha)
    if max_move is None:
        max_move = max(float(tolerance) * 600.0, 0.12)
    else:
        max_move = float(max_move)
    curr = [gp_Pnt(point.X(), point.Y(), point.Z()) for point in pts]
    for _ in range(max(1, int(iterations))):
        nxt_points = []
        for idx, point in enumerate(curr):
            if idx in protected_idx:
                nxt_points.append(gp_Pnt(point.X(), point.Y(), point.Z()))
                continue
            prev_pt = curr[(idx - 1) % n]
            next_pt = curr[(idx + 1) % n]
            candidate = gp_Pnt(
                float((1.0 - alpha) * point.X() + alpha * 0.5 * (prev_pt.X() + next_pt.X())),
                float((1.0 - alpha) * point.Y() + alpha * 0.5 * (prev_pt.Y() + next_pt.Y())),
                float((1.0 - alpha) * point.Z() + alpha * 0.5 * (prev_pt.Z() + next_pt.Z())),
            )

            support_face = face_by_hash.get(face_ids[idx])
            if support_face is None:
                support_face = _fa._sb_find_nearest_face(candidate, blade_faces)
            if support_face is not None:
                try:
                    candidate, _, _, _ = _fa._sb_surface_project_point(support_face, candidate)
                except Exception:
                    pass

            move_len = float(point.Distance(candidate))
            if move_len > max_move and move_len > 1.0e-12:
                ratio = max_move / move_len
                candidate = gp_Pnt(
                    float(point.X() + (candidate.X() - point.X()) * ratio),
                    float(point.Y() + (candidate.Y() - point.Y()) * ratio),
                    float(point.Z() + (candidate.Z() - point.Z()) * ratio),
                )
            nxt_points.append(candidate)
        curr = nxt_points

    return _clean_closed_points_tol(curr, max(float(tolerance) * 20.0, 1.0e-4))


def _build_cyclic_face_runs(face_ids):
    """Build cyclic runs of identical face ids over a closed point loop."""
    count = len(face_ids)
    if count == 0:
        return []
    if count == 1:
        return [{"indices": [0], "face": face_ids[0], "length": 1}]

    start = 0
    found_boundary = False
    for idx in range(1, count):
        if face_ids[idx] != face_ids[idx - 1]:
            start = idx
            found_boundary = True
            break
    if not found_boundary and face_ids[0] != face_ids[-1]:
        start = 0

    ids_rot = face_ids[start:] + face_ids[:start]
    idx_rot = list(range(start, count)) + list(range(0, start))

    runs = []
    run_start = 0
    for idx in range(1, count):
        if ids_rot[idx] != ids_rot[idx - 1]:
            runs.append(
                {
                    "indices": idx_rot[run_start:idx],
                    "face": ids_rot[run_start],
                    "length": idx - run_start,
                }
            )
            run_start = idx
    runs.append(
        {
            "indices": idx_rot[run_start:count],
            "face": ids_rot[run_start],
            "length": count - run_start,
        }
    )

    if len(runs) > 1 and runs[0]["face"] == runs[-1]["face"]:
        merged = {
            "indices": runs[-1]["indices"] + runs[0]["indices"],
            "face": runs[0]["face"],
            "length": len(runs[-1]["indices"]) + len(runs[0]["indices"]),
        }
        runs = [merged] + runs[1:-1]
    return runs


def _collapse_short_alternating_face_runs(blade_shell, points, tolerance):
    """
    Remove short A-B-A / B-A-B alternating runs on blue footprint.

    These short runs are usually seam artifacts and produce visible "stair-step"
    transitions at LE/TE. We project the short run points back to the adjacent
    dominant face to keep a single smooth crossing.
    """
    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    pts = [gp_Pnt(point.X(), point.Y(), point.Z()) for point in points]
    if len(pts) < 32:
        return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))

    blade_faces = _fa._sb_extract_faces(blade_shell)
    if not blade_faces:
        return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))
    face_by_hash = {_fa._sb_shape_hash(face): face for face in blade_faces}

    min_run_len = max(16, int(len(pts) * 0.05))
    max_pass = 6
    for _ in range(max_pass):
        face_ids = []
        for point in pts:
            face = _fa._sb_find_nearest_face(point, blade_faces)
            face_ids.append(_fa._sb_shape_hash(face) if face is not None else None)
        runs = _build_cyclic_face_runs(face_ids)
        if len(runs) <= 4:
            break

        changed = False
        run_count = len(runs)
        for idx, run in enumerate(runs):
            if run["length"] > min_run_len:
                continue
            prev_run = runs[(idx - 1) % run_count]
            next_run = runs[(idx + 1) % run_count]
            if prev_run["face"] is None or next_run["face"] is None:
                continue
            if prev_run["face"] != next_run["face"]:
                continue
            target_face = face_by_hash.get(prev_run["face"])
            if target_face is None:
                continue
            for pidx in run["indices"]:
                point = pts[pidx]
                try:
                    projected, _, _, _ = _fa._sb_surface_project_point(target_face, point)
                    pts[pidx] = projected
                    changed = True
                except Exception:
                    continue
        if not changed:
            break

    return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))


def _remove_closure_kinks(points, tolerance):
    """Remove tiny closure spikes at index 0 / last index."""
    import math
    import numpy as np
    from OCC.Core.gp import gp_Pnt

    pts = [gp_Pnt(point.X(), point.Y(), point.Z()) for point in points]
    if len(pts) < 24:
        return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))

    short_gate = max(float(tolerance) * 120.0, 0.010)
    angle_gate = 25.0

    for _ in range(4):
        if len(pts) < 24:
            break
        count = len(pts)
        changed = False
        for idx in (0, count - 1):
            prev_pt = pts[(idx - 1) % count]
            curr_pt = pts[idx]
            next_pt = pts[(idx + 1) % count]

            v1 = np.asarray(
                (
                    prev_pt.X() - curr_pt.X(),
                    prev_pt.Y() - curr_pt.Y(),
                    prev_pt.Z() - curr_pt.Z(),
                ),
                dtype=float,
            )
            v2 = np.asarray(
                (
                    next_pt.X() - curr_pt.X(),
                    next_pt.Y() - curr_pt.Y(),
                    next_pt.Z() - curr_pt.Z(),
                ),
                dtype=float,
            )
            l1 = float(np.linalg.norm(v1))
            l2 = float(np.linalg.norm(v2))
            if l1 <= 1.0e-12 or l2 <= 1.0e-12:
                del pts[idx]
                changed = True
                break
            cos_theta = float(np.dot(v1, v2) / max(l1 * l2, 1.0e-12))
            cos_theta = max(-1.0, min(1.0, cos_theta))
            angle = float(math.degrees(math.acos(cos_theta)))
            if angle < angle_gate and (l1 < short_gate or l2 < short_gate):
                del pts[idx]
                changed = True
                break
        if not changed:
            break

    return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))


def _snap_face_transition_points(blade_shell, points, tolerance):
    """Snap transition endpoint pairs to their shared edge when offset is excessive."""
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    pts = [gp_Pnt(point.X(), point.Y(), point.Z()) for point in points]
    if len(pts) < 12:
        return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))

    blade_faces = _fa._sb_extract_faces(blade_shell)
    if len(blade_faces) < 2:
        return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))

    face_boundary_edges = {}
    for face in blade_faces:
        face_hash = _fa._sb_shape_hash(face)
        edge_items = []
        exp = TopExp_Explorer(face, TopAbs_EDGE)
        while exp.More():
            edge = _fa.topods.Edge(exp.Current())
            edge_items.append((_fa._sb_shape_hash(edge), edge))
            exp.Next()
        face_boundary_edges[face_hash] = edge_items

    shared_edge_map = {}
    for idx_a, face_a in enumerate(blade_faces):
        hash_a = _fa._sb_shape_hash(face_a)
        edge_hash_set = {edge_hash for edge_hash, _ in face_boundary_edges[hash_a]}
        for idx_b in range(idx_a + 1, len(blade_faces)):
            face_b = blade_faces[idx_b]
            hash_b = _fa._sb_shape_hash(face_b)
            for edge_hash, edge in face_boundary_edges[hash_b]:
                if edge_hash in edge_hash_set:
                    shared_edge_map[(hash_a, hash_b)] = edge
                    shared_edge_map[(hash_b, hash_a)] = edge
                    break

    face_ids = []
    for point in pts:
        face = _fa._sb_find_nearest_face(point, blade_faces)
        face_ids.append(_fa._sb_shape_hash(face) if face is not None else None)

    snap_gate = max(float(tolerance) * 1200.0, 0.35)
    min_effect = max(float(tolerance) * 80.0, 0.01)
    changed = False
    count = len(pts)

    for idx in range(count):
        nxt = (idx + 1) % count
        face_i = face_ids[idx]
        face_j = face_ids[nxt]
        if face_i is None or face_j is None or face_i == face_j:
            continue
        shared_edge = shared_edge_map.get((face_i, face_j))
        if shared_edge is None:
            continue
        for pidx in (idx, nxt):
            try:
                vertex = BRepBuilderAPI_MakeVertex(pts[pidx]).Vertex()
                dist = BRepExtrema_DistShapeShape(vertex, shared_edge)
                dist.Perform()
                if not dist.IsDone() or dist.NbSolution() < 1:
                    continue
                value = float(dist.Value())
                if value > snap_gate or value <= min_effect:
                    continue
                seam_point = dist.PointOnShape2(1)
                pts[pidx] = gp_Pnt(seam_point.X(), seam_point.Y(), seam_point.Z())
                changed = True
            except Exception:
                continue

    if not changed:
        return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))
    return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))


def _stabilize_blade_points(blade_shell, points, tolerance):
    """蓝线稳定化：去伪影 + 壳面受限平滑。"""
    from core.algo import fillet_algo as _fa

    blade_faces = _fa._sb_extract_faces(blade_shell)
    pts = _remove_polyline_artifacts(
        points,
        min_segment=max(float(tolerance) * 40.0, 0.006),
        spike_short=0.02,
        spike_ratio=20.0,
        spike_angle=20.0,
        collinear_angle=179.2,
        blade_faces=blade_faces,
        protect_face_transitions=True,
    )
    pts = _smooth_points_on_blade_shell(
        blade_shell,
        pts,
        tolerance,
        iterations=1,
        alpha=0.12,
        max_move=max(float(tolerance) * 300.0, 0.05),
    )
    pts = _remove_polyline_artifacts(
        pts,
        min_segment=max(float(tolerance) * 40.0, 0.006),
        spike_short=0.02,
        spike_ratio=20.0,
        spike_angle=20.0,
        collinear_angle=179.2,
        blade_faces=blade_faces,
        protect_face_transitions=True,
    )
    pts = _collapse_short_alternating_face_runs(
        blade_shell,
        pts,
        tolerance,
    )
    pts = _snap_face_transition_points(
        blade_shell,
        pts,
        tolerance,
    )
    pts = _smooth_points_on_blade_shell(
        blade_shell,
        pts,
        tolerance,
        iterations=1,
        alpha=0.08,
        max_move=max(float(tolerance) * 220.0, 0.035),
    )
    pts = _remove_closure_kinks(
        pts,
        tolerance,
    )
    return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))


def _stabilize_support_points(face, points, tolerance):
    """橙线稳定化：UV 受限平滑 + 轻量去伪影。"""
    pts = _smooth_points_on_support_face(face, points, tolerance)
    pts = _remove_polyline_artifacts(
        pts,
        min_segment=max(float(tolerance) * 20.0, 0.003),
        spike_short=0.20,
        spike_ratio=10.0,
        spike_angle=110.0,
        collinear_angle=179.2,
    )
    return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))


def _estimate_section_tangents(points):
    import numpy as np

    xyz = np.asarray([[point.X(), point.Y(), point.Z()] for point in points], dtype=float)
    count = len(xyz)
    tangents = []
    for idx in range(count):
        prev_pt = xyz[(idx - 1) % count]
        next_pt = xyz[(idx + 1) % count]
        tangent = next_pt - prev_pt
        norm_val = float(np.linalg.norm(tangent))
        if norm_val <= 1.0e-12:
            tangent = np.array([1.0, 0.0, 0.0], dtype=float)
            norm_val = 1.0
        tangents.append(tangent / norm_val)
    return tangents


def _project_points_to_support_face(section, target_points):
    from core.algo import fillet_algo as _fa

    projected = []
    for point in target_points:
        try:
            nearest, _, _, _ = _fa._sb_surface_project_point(section.support_face, point)
            projected.append(nearest)
        except Exception:
            projected.append(point)
    return _clean_closed_points(projected)


def _blade_span_sign(section) -> float:
    interface_id = str(getattr(section, "interface_id", "") or "").strip().lower()
    interface_label = str(getattr(section, "interface_label", "") or "").strip().lower()
    if "shroud" in interface_id or "shroud" in interface_label:
        return -1.0
    return 1.0


def _resolve_span_axis(section):
    """解析展向轴，优先使用 section/frame 元数据，失败时回退全局 Z 轴。"""
    import numpy as np

    axis = None
    frame = getattr(section, "frame", None)
    if isinstance(frame, dict):
        axis = frame.get("span_axis")
    if axis is None:
        metadata = getattr(section, "metadata", None)
        if isinstance(metadata, dict):
            axis = metadata.get("span_axis")

    if axis is None:
        arr = np.asarray([0.0, 0.0, 1.0], dtype=float)
    else:
        try:
            arr = np.asarray(axis, dtype=float).reshape(3)
        except Exception:
            arr = np.asarray([0.0, 0.0, 1.0], dtype=float)

    norm_val = float(np.linalg.norm(arr))
    if norm_val <= 1.0e-12:
        return np.asarray([0.0, 0.0, 1.0], dtype=float)
    return arr / norm_val


def _build_blade_display_points(blade_shell, split_points, tolerance):
    """生成仅用于显示的平滑蓝线，不改变真实 split 的蓝线几何。"""
    pts = _remove_polyline_artifacts(
        split_points,
        min_segment=max(float(tolerance) * 30.0, 0.004),
        spike_short=0.09,
        spike_ratio=6.0,
        spike_angle=145.0,
        collinear_angle=178.8,
        blade_faces=None,
        protect_face_transitions=False,
    )
    pts = _smooth_points_on_blade_shell(
        blade_shell,
        pts,
        tolerance,
        iterations=2,
        alpha=0.18,
        max_move=max(float(tolerance) * 500.0, 0.08),
        protect_face_transitions=False,
    )
    pts = _remove_closure_kinks(pts, tolerance)
    return _clean_closed_points_tol(pts, max(float(tolerance) * 20.0, 1.0e-4))


def _offset_points_on_support_face(section, target_points, offset_values):
    import numpy as np

    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    section_points = list(section.section_points)
    tangents = _estimate_section_tangents(section_points)
    projected = []
    face = section.support_face

    for point, target_point, tangent_xyz, distance in zip(
        section_points,
        target_points,
        tangents,
        offset_values,
    ):
        try:
            nearest_on_face, u_val, v_val, _ = _fa._sb_surface_project_point(face, point)
            normal_xyz = _fa._sb_surface_normal_from_uv(face, u_val, v_val)["normal_xyz"]
        except Exception:
            projected.append(target_point)
            continue

        offset_dir = np.cross(normal_xyz, tangent_xyz)
        norm_val = float(np.linalg.norm(offset_dir))
        target_hint = np.asarray(
            (
                target_point.X() - point.X(),
                target_point.Y() - point.Y(),
                target_point.Z() - point.Z(),
            ),
            dtype=float,
        )
        if norm_val <= 1.0e-12:
            offset_dir = target_hint - np.dot(target_hint, normal_xyz) * normal_xyz
            norm_val = float(np.linalg.norm(offset_dir))
        if norm_val <= 1.0e-12:
            projected.append(nearest_on_face)
            continue

        offset_dir = offset_dir / norm_val
        if float(np.dot(offset_dir, target_hint)) < 0.0:
            offset_dir = -offset_dir

        probe = gp_Pnt(
            float(point.X() + offset_dir[0] * float(distance)),
            float(point.Y() + offset_dir[1] * float(distance)),
            float(point.Z() + offset_dir[2] * float(distance)),
        )
        try:
            nearest, _, _, _ = _fa._sb_surface_project_point(face, probe)
            projected.append(nearest)
        except Exception:
            projected.append(probe)

    return _clean_closed_points(projected)


def _resample_closed_polyline_2d(points_2d, associated_values, target_count=200):
    """将闭合 2D 折线及其关联标量值按弧长均匀重采样至更高密度。"""
    import numpy as np

    pts = np.asarray(points_2d, dtype=float)
    vals = np.asarray(associated_values, dtype=float)
    n = len(pts)
    if n < 4 or target_count <= n:
        return pts.copy(), vals.tolist()

    # 闭合曲线：追加首点用于插值
    pts_closed = np.vstack([pts, pts[0:1]])
    vals_closed = np.concatenate([vals, vals[0:1]])

    # 累计弧长参数化
    diffs = np.diff(pts_closed, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    cum_len = np.concatenate([[0.0], np.cumsum(seg_lens)])
    total_len = cum_len[-1]

    if total_len < 1.0e-12:
        return pts.copy(), vals.tolist()

    # 均匀弧长采样（不重复闭合点）
    new_s = np.linspace(0.0, total_len, target_count, endpoint=False)

    # 分段线性插值
    new_x = np.interp(new_s, cum_len, pts_closed[:, 0])
    new_y = np.interp(new_s, cum_len, pts_closed[:, 1])
    new_v = np.interp(new_s, cum_len, vals_closed)

    return np.column_stack([new_x, new_y]), new_v.tolist()


def _compute_face_adjacency(blade_faces):
    """构建叶身面邻接关系表（共享边的面互为邻面）。"""
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer
    from core.algo import fillet_algo as _fa

    face_edge_sets = {}
    for face in blade_faces:
        fh = _fa._sb_shape_hash(face)
        edges = set()
        exp = TopExp_Explorer(face, TopAbs_EDGE)
        while exp.More():
            edges.add(_fa._sb_shape_hash(_fa.topods.Edge(exp.Current())))
            exp.Next()
        face_edge_sets[fh] = edges

    adj = {_fa._sb_shape_hash(f): set() for f in blade_faces}
    face_hashes = list(face_edge_sets.keys())
    for i, ha in enumerate(face_hashes):
        for j in range(i + 1, len(face_hashes)):
            hb = face_hashes[j]
            if face_edge_sets[ha] & face_edge_sets[hb]:
                adj[ha].add(hb)
                adj[hb].add(ha)
    return adj


def _project_points_to_blade_shell(blade_shell, section_points_3d, target_points,
                                    offset_values, span_sign, span_axis):
    """面连贯投影：将探针点投影到叶身壳体，保持跨面过渡的连续性。

    改进点（阶段一 v2）：
    1) 对全部叶身面做投影；
    2) 引入面内/面外判定：投影点不在面参数域内时加惩罚，
       避免 PS/SS 无界曲面"吞掉" LE/TE 区域的投影点；
    3) 轻度面连贯加权，仅抑制 A→B→A 抖动而非阻止合理面切换。
    """
    from OCC.Core.BRep import BRep_Tool
    from OCC.Core.BRepClass import BRepClass_FaceClassifier
    from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnSurf
    from OCC.Core.TopAbs import TopAbs_IN, TopAbs_ON
    from OCC.Core.gp import gp_Pnt, gp_Pnt2d
    from core.algo import fillet_algo as _fa

    blade_faces = _fa._sb_extract_faces(blade_shell)
    if not blade_faces:
        return _clean_closed_points(list(target_points) if target_points else [])

    # 预计算面信息
    face_info = []
    for face in blade_faces:
        fh = _fa._sb_shape_hash(face)
        surface = BRep_Tool.Surface(face)
        face_info.append((face, fh, surface))

    adjacency = _compute_face_adjacency(blade_faces)

    # 面连贯加权参数（减弱版，避免阻止合理面切换）
    SAME_FACE_WEIGHT = 0.92    # 同面轻微优先
    ADJ_FACE_WEIGHT = 0.96     # 邻面轻微优先
    OUT_OF_FACE_PENALTY = 3.0  # 投影点在面参数域外时距离放大倍数
    FACE_CLASSIFY_TOL = 0.01   # mm，面内/面外分类容差

    prev_face_hash = None
    projected = []

    for point, target_point, distance in zip(section_points_3d, target_points, offset_values):
        step = float(span_sign) * float(distance)
        probe = gp_Pnt(
            float(point.X() + span_axis[0] * step),
            float(point.Y() + span_axis[1] * step),
            float(point.Z() + span_axis[2] * step),
        )

        # 全面扫描：对全部叶身面做投影
        candidates = []
        for face, fh, surface in face_info:
            try:
                proj = GeomAPI_ProjectPointOnSurf(probe, surface)
                if proj.NbPoints() <= 0:
                    continue
                nearest = proj.NearestPoint()
                u_val, v_val = proj.LowerDistanceParameters()
            except Exception:
                continue
            dist = float(nearest.Distance(probe))

            # 面内/面外判定：投影点在面参数域外时加大惩罚
            try:
                classifier = BRepClass_FaceClassifier(
                    face, gp_Pnt2d(u_val, v_val), FACE_CLASSIFY_TOL,
                )
                state = classifier.State()
                in_face = (state == TopAbs_IN or state == TopAbs_ON)
            except Exception:
                in_face = True  # 分类失败时不惩罚

            eff_dist = dist
            if not in_face:
                eff_dist *= OUT_OF_FACE_PENALTY

            # 轻度连贯性加权
            if prev_face_hash is not None:
                if fh == prev_face_hash:
                    eff_dist *= SAME_FACE_WEIGHT
                elif fh in adjacency.get(prev_face_hash, set()):
                    eff_dist *= ADJ_FACE_WEIGHT

            candidates.append((eff_dist, dist, nearest, fh))

        if candidates:
            candidates.sort(key=lambda x: x[0])
            _, _, best_pt, best_hash = candidates[0]
            projected.append(best_pt)
            prev_face_hash = best_hash
        else:
            projected.append(target_point if target_point is not None else probe)

    return _clean_closed_points(projected)


def _insert_boundary_crossings(projected, blade_shell, frame=None, tolerance=1.0e-4):
    """在跨面的相邻投影点之间插入面边界交叉点。
    当连续两个投影点落在不同的叶身面上时，找到连线与共享边界的交点，
    将该交点插入点列表中。这样 footprint 折线的每条边段都严格属于一个面，
    BRepFeat_SplitShape 可以正确识别每条边的目标面。
    """
    import numpy as np
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeVertex
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    blade_faces = _fa._sb_extract_faces(blade_shell)
    if len(blade_faces) < 2 or len(projected) < 3:
        return projected

    # 预计算每个面的边界边集合和面-面共享边
    face_boundary_edges = {}
    for face in blade_faces:
        fh = _fa._sb_shape_hash(face)
        edges = []
        exp = TopExp_Explorer(face, TopAbs_EDGE)
        while exp.More():
            edges.append((_fa._sb_shape_hash(_fa.topods.Edge(exp.Current())), _fa.topods.Edge(exp.Current())))
            exp.Next()
        face_boundary_edges[fh] = edges

    shared_edge_map = {}  # (hash_a, hash_b) -> edge
    for i, fa in enumerate(blade_faces):
        ha = _fa._sb_shape_hash(fa)
        ea_set = {eh for eh, _ in face_boundary_edges[ha]}
        for j in range(i + 1, len(blade_faces)):
            fb = blade_faces[j]
            hb = _fa._sb_shape_hash(fb)
            for eh, e in face_boundary_edges[hb]:
                if eh in ea_set:
                    shared_edge_map[(ha, hb)] = e
                    shared_edge_map[(hb, ha)] = e
                    break

    # 为每个投影点确定所属面
    face_ids = []
    for pt in projected:
        f = _fa._sb_find_nearest_face(pt, blade_faces)
        face_ids.append(_fa._sb_shape_hash(f) if f else None)

    def _segment_intersection_2d(a0, a1, b0, b1):
        def _cross(u, v):
            return float(u[0] * v[1] - u[1] * v[0])

        r = np.asarray(a1, dtype=float) - np.asarray(a0, dtype=float)
        s = np.asarray(b1, dtype=float) - np.asarray(b0, dtype=float)
        denom = _cross(r, s)
        if abs(denom) <= 1.0e-12:
            return None
        qp = np.asarray(b0, dtype=float) - np.asarray(a0, dtype=float)
        t_val = _cross(qp, s) / denom
        u_val = _cross(qp, r) / denom
        if (1.0e-8 < t_val < 1.0 - 1.0e-8) and (1.0e-8 < u_val < 1.0 - 1.0e-8):
            point = np.asarray(a0, dtype=float) + t_val * r
            return float(t_val), float(u_val), point
        return None

    def _cross_on_shared_edge(pt_a, pt_b, shared_edge):
        """Try local 2D intersection first, then fall back to nearest 3D point."""
        if frame is not None:
            try:
                seg_2d = _fa._sb_project_points_to_frame([pt_a, pt_b], frame)
                if len(seg_2d) == 2:
                    edge_pts = _fa._sb_sample_edge(shared_edge, sample_count=48)
                    edge_2d = _fa._sb_project_points_to_frame(edge_pts, frame)
                    for idx in range(len(edge_2d) - 1):
                        hit = _segment_intersection_2d(seg_2d[0], seg_2d[1], edge_2d[idx], edge_2d[idx + 1])
                        if hit is None:
                            continue
                        _, u_edge, _ = hit
                        p0 = edge_pts[idx]
                        p1 = edge_pts[idx + 1]
                        return gp_Pnt(
                            float(p0.X() + (p1.X() - p0.X()) * u_edge),
                            float(p0.Y() + (p1.Y() - p0.Y()) * u_edge),
                            float(p0.Z() + (p1.Z() - p0.Z()) * u_edge),
                        )
            except Exception:
                pass

        try:
            line_edge = BRepBuilderAPI_MakeEdge(pt_a, pt_b)
            if not line_edge.IsDone():
                return None
            dist = BRepExtrema_DistShapeShape(line_edge.Edge(), shared_edge)
            dist.Perform()
            if not dist.IsDone() or dist.NbSolution() < 1:
                return None
            val = float(dist.Value())
            dist_gate = max(float(tolerance) * 80.0, 5.0e-3)
            if val > dist_gate:
                return None
            cross_pt = dist.PointOnShape2(1)
            return gp_Pnt(cross_pt.X(), cross_pt.Y(), cross_pt.Z())
        except Exception:
            return None

    # 遍历连续点对，检测跨面并插入交叉点
    # 策略：如果 cross_pt 与某端点很近（< merge_tol），用 cross_pt 替换该端点；
    #       否则在两端点之间插入 cross_pt
    merge_tol = 0.05  # mm — 低于此距离时合并而非插入
    result = []
    n = len(projected)
    replaced_next = set()  # 需要被替换的下一个点索引
    for i in range(n):
        j = (i + 1) % n
        # 如果这个点被标记为需要替换，跳过原始点（已由上一轮插入了 cross_pt）
        if i in replaced_next:
            pass  # 不添加原始 projected[i]，因为 cross_pt 已在 result 末尾
        else:
            result.append(projected[i])
        fh_i = face_ids[i]
        fh_j = face_ids[j]
        if fh_i is None or fh_j is None or fh_i == fh_j:
            continue
        shared = shared_edge_map.get((fh_i, fh_j))
        if shared is None:
            continue
        pt_a = projected[i]
        pt_b = projected[j]
        try:
            cross_pt = _cross_on_shared_edge(pt_a, pt_b, shared)
            if cross_pt is None:
                continue
            d_a = cross_pt.Distance(pt_a)
            d_b = cross_pt.Distance(pt_b)
            cp = gp_Pnt(cross_pt.X(), cross_pt.Y(), cross_pt.Z())
            if d_a < 1e-7 and d_b < 1e-7:
                continue  # 两端都重合，不处理
            if d_a < merge_tol:
                # cross_pt 接近 pt_a — 替换 result 中最后一个点（pt_a）
                if result:
                    result[-1] = cp
            elif d_b < merge_tol:
                # cross_pt 接近 pt_b — 标记 pt_b 待替换，先插入 cross_pt
                if j == 0:
                    if result:
                        result[0] = cp
                    else:
                        result.append(cp)
                else:
                    result.append(cp)
                    replaced_next.add(j)
            else:
                # 两端都较远 — 正常插入
                result.append(cp)
        except Exception:
            continue

    return _clean_closed_points(result)


def _compute_blade_footprint_by_section(blade_shell, section, base_radius, tolerance, logger=None):
    """基于偏移平面与叶身壳体截交计算蓝线。

    将截线所在平面沿展向偏移 base_radius，然后用 BRepAlgoAPI_Section
    求偏移平面与叶身壳体的截交线。截交线天然位于单一平面上且严格位于
    叶身曲面上，消除了逐点投影在 LE/TE 面缝处的台阶跳变。

    对平面接口面使用精确平面偏移；对非平面接口面回退返回 None。

    返回 (wire, points, source_tag) 或 None。
    """
    import numpy as np
    from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopExp import TopExp_Explorer
    from core.algo import fillet_algo as _fa

    frame = section.frame
    if frame.get("frame_mode") not in ("plane", "plane_chord"):
        return None

    span_sign = _blade_span_sign(section)
    span_axis = _resolve_span_axis(section)
    normal_xyz = np.asarray(frame["normal_xyz"], dtype=float)
    origin_xyz = np.asarray(frame["origin_xyz"], dtype=float)

    # 沿展向偏移截线平面
    offset_origin = origin_xyz + span_axis * float(span_sign) * float(base_radius)
    plane = gp_Pln(
        gp_Pnt(float(offset_origin[0]), float(offset_origin[1]), float(offset_origin[2])),
        gp_Dir(float(normal_xyz[0]), float(normal_xyz[1]), float(normal_xyz[2])),
    )

    try:
        sec = BRepAlgoAPI_Section(blade_shell, plane, False)
        try:
            sec.ComputePCurveOn1(True)
        except Exception:
            pass
        try:
            sec.Approximation(True)
        except Exception:
            pass
        try:
            sec.SetFuzzyValue(float(tolerance))
        except Exception:
            pass
        sec.Build()
        if not sec.IsDone():
            if logger:
                _fa._sb_log(logger, "plane-section footprint: Section failed")
            return None
    except Exception as exc:
        if logger:
            _fa._sb_log(logger, f"plane-section footprint: exception {str(exc)[:60]}")
        return None

    edges = []
    exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
    while exp.More():
        try:
            edges.append(_fa.topods.Edge(exp.Current()))
        except Exception:
            pass
        exp.Next()
    if not edges:
        if logger:
            _fa._sb_log(logger, "plane-section footprint: no edges from section")
        return None

    chain_tol = max(float(tolerance) * 20.0, 1.0e-3)
    chains = _fa._sb_chain_edges(edges, chain_tol)
    if not chains:
        if logger:
            _fa._sb_log(logger, "plane-section footprint: chain_edges returned nothing")
        return None

    # 按长度排序，取最长链；要求闭合或近似闭合
    chains.sort(key=_fa._sb_wire_length, reverse=True)
    best_chain = chains[0]

    # 闭合性检查：首尾端点距离 < 宽松容差
    try:
        first_pts = _fa._sb_edge_endpoints(best_chain[0])
        last_pts = _fa._sb_edge_endpoints(best_chain[-1])
        gap = min(
            first_pts[0].Distance(last_pts[1]),
            first_pts[1].Distance(last_pts[0]),
        )
        closure_gate = max(float(tolerance) * 200.0, 0.1)
        if gap > closure_gate:
            if logger:
                _fa._sb_log(logger, f"plane-section footprint: chain not closed (gap={gap:.4f})")
            return None
    except Exception:
        pass

    wire = _fa._sb_make_wire_from_edges(best_chain)
    if _fa._sb_is_null(wire):
        return None

    points, _, _, _ = _fa._sb_sample_wire(best_chain, samples_per_edge=14)
    if len(points) < 8:
        if logger:
            _fa._sb_log(logger, "plane-section footprint: too few sample points")
        return None

    # 验证截交线长度与原截线长度比例是否合理（应略小于截线）
    section_length = _fa._sb_wire_length(section.section_edges)
    section_foot_length = _fa._sb_wire_length(best_chain)
    if section_length > 1.0e-6:
        ratio = section_foot_length / section_length
        if ratio < 0.3 or ratio > 3.0:
            if logger:
                _fa._sb_log(logger, f"plane-section footprint: length ratio {ratio:.2f} out of range")
            return None

    if logger:
        _fa._sb_log(
            logger,
            f"plane-section footprint: OK, {len(best_chain)} edges, "
            f"length={section_foot_length:.3f} mm (ratio={section_foot_length / max(section_length, 1e-9):.2f})",
        )
    return wire, list(points), "plane_section_offset"


def build_dual_footprints(
    blade_shell,
    section,
    base_radius,
    tolerance,
    logger=None,
) -> InterfaceFootprints:
    """
    根据真实截线生成单接口双侧 footprint。

    输出包含：
    - `preview_blade_wire`：真实分割蓝线（参与裁切）
    - `preview_blade_display_wire`：显示用平滑蓝线
    - `preview_support_wire`：支撑侧橙线
    - `metadata`：偏移与线源说明
    """
    from OCC.Core.gp import gp_Pnt
    from core.algo import fillet_algo as _fa

    offset_values = _fa._sb_variable_offset_distances(
        section.section_points,
        section.frame,
        float(base_radius),
    )

    section_points_2d = _fa._sb_project_points_to_frame(section.section_points, section.frame)
    support_offset_2d = _fa._sb_offset_closed_polyline(section_points_2d, offset_values)
    support_target_points = _fa._sb_local_uv_to_point(support_offset_2d, section.frame)

    support_projected_points = _offset_points_on_support_face(
        section,
        support_target_points,
        offset_values,
    )
    if len(support_projected_points) < 3:
        support_projected_points = _project_points_to_support_face(section, support_target_points)
    support_projected_points = _stabilize_support_points(
        section.support_face,
        support_projected_points,
        tolerance,
    )
    preview_support_wire = _fa._sb_make_closed_wire(support_projected_points)

    # --- 优先尝试偏移平面截交法（消除 LE/TE 台阶） ---
    _plane_result = _compute_blade_footprint_by_section(
        blade_shell, section, base_radius, tolerance, logger=logger,
    )
    if _plane_result is not None:
        blade_split_wire, blade_split_points, split_source = _plane_result
        blade_display_points = list(blade_split_points)
        preview_blade_wire = blade_split_wire
        preview_blade_display_wire = blade_split_wire
    else:
        # --- 回退：面连贯投影（阶段一）：全面候选 + 连贯性加权 ---
        span_sign = _blade_span_sign(section)
        span_axis = _resolve_span_axis(section)
        blade_projected_points = _project_points_to_blade_shell(
            blade_shell,
            list(section.section_points),
            support_target_points,
            offset_values,
            span_sign,
            span_axis,
        )
        blade_projected_points = _insert_boundary_crossings(
            blade_projected_points,
            blade_shell,
            frame=section.frame,
            tolerance=tolerance,
        )
        blade_projected_points = _stabilize_blade_points(
            blade_shell,
            blade_projected_points,
            tolerance,
        )
        blade_split_points = list(blade_projected_points)
        blade_split_wire = _fa._sb_make_closed_wire(blade_split_points)
        split_source = "preview_blade_wire_polyline"

        blade_display_points = _build_blade_display_points(
            blade_shell,
            blade_split_points,
            tolerance,
        )
        preview_blade_wire = blade_split_wire
        preview_blade_display_wire = _fa._sb_make_closed_wire(blade_display_points)

    support_wire = _fa._sb_make_closed_wire(support_target_points)
    if section.frame.get("frame_mode") != "plane":
        try:
            support_wire = _fa._sb_project_wire_to_face(
                support_wire,
                section.support_face,
                section.frame["normal"],
            )
        except Exception:
            support_wire = section.section_wire

    elevated_points = []
    for point, distance in zip(section.section_points, offset_values):
        elevated_points.append(gp_Pnt(point.X(), point.Y(), point.Z() + float(distance)))
    elevated_wire = _fa._sb_make_closed_wire(elevated_points)
    blade_wire = _fa._sb_project_wire_to_shell(elevated_wire, blade_shell)

    blade_points, _, _, _ = _fa._sb_sample_wire(_fa._sb_wire_edges(preview_blade_wire), samples_per_edge=14)
    support_points, _, _, _ = _fa._sb_sample_wire(_fa._sb_wire_edges(preview_support_wire), samples_per_edge=14)

    return InterfaceFootprints(
        interface_id=section.interface_id,
        interface_label=section.interface_label,
        blade_wire=blade_wire,
        support_wire=support_wire,
        preview_blade_display_wire=preview_blade_display_wire,
        preview_blade_wire=preview_blade_wire,
        preview_support_wire=preview_support_wire,
        blade_points=list(blade_points),
        support_points=list(support_points),
        offset_values=[float(value) for value in offset_values],
        metadata={
            "base_radius": float(base_radius),
            "tolerance": float(tolerance),
            "mode": "preview_pointwise_apply_legacy_dual_footprints",
            "split_wire_source": split_source,
            "display_wire_source": "preview_blade_display_wire_smoothed",
        },
    )
