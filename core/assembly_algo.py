# -*- coding: utf-8 -*-
import os
from datetime import datetime

try:
    from OCC.Core.TopoDS import TopoDS_Shape, TopoDS_Compound
    from OCC.Core.BRep import BRep_Builder
    from OCC.Core.TopAbs import TopAbs_SOLID, TopAbs_SHELL
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
except Exception as e:
    raise ImportError("pythonocc-core is required for assembly operations.") from e


# 获取项目根目录（以当前文件路径为基准）
def _get_project_root():
    return os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))


_CACHE_SUBDIRS = {
    "blade_body": "blade_body",
    "root_shroud": "root_shroud",
    "assembly": "assembly",
}
_CACHE_PREFIXES = {
    "blade_body": "blade_body",
    "root_shroud": "blade_root_shroud",
    "assembly": "blade_assembly_non_overlap",
}
_LEGACY_FILENAMES = {
    "blade_body": "blade_body.brep",
    "root_shroud": "blade_root_shroud.brep",
    "assembly": "blade_assembly_non_overlap.brep",
}


def _get_brep_cache_root(base_dir=None):
    root_dir = base_dir or _get_project_root()
    return os.path.join(root_dir, "Geometry", "brep_cache")


def _get_brep_cache_dir(cache_key, base_dir=None):
    cache_root = _get_brep_cache_root(base_dir)
    subdir = _CACHE_SUBDIRS.get(cache_key, cache_key)
    return os.path.join(cache_root, subdir)


def _build_brep_cache_filename(cache_key, timestamp=None):
    stamp = timestamp or datetime.now().strftime("%Y%m%d_%H%M%S")
    prefix = _CACHE_PREFIXES.get(cache_key, cache_key)
    return f"{prefix}_{stamp}.brep"


def build_brep_cache_path(cache_key, base_dir=None, timestamp=None):
    cache_dir = _get_brep_cache_dir(cache_key, base_dir)
    filename = _build_brep_cache_filename(cache_key, timestamp=timestamp)
    return os.path.join(cache_dir, filename)


def _load_brep_sidecar_data(brep_path):
    sidecar_path = f"{brep_path}.json"
    if not os.path.exists(sidecar_path):
        return {}
    try:
        import json

        with open(sidecar_path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _root_shroud_candidate_rank(brep_path):
    sidecar = _load_brep_sidecar_data(brep_path)
    pipeline = str(sidecar.get("_pipeline", "")).strip()
    if pipeline == "root_production_shell_with_structured_support":
        return 3
    if pipeline == "structured_root_support_shells":
        return 1
    if pipeline:
        return 2
    return 0


def _find_latest_brep(cache_key, base_dir=None):
    cache_dir = _get_brep_cache_dir(cache_key, base_dir)
    if not os.path.isdir(cache_dir):
        return None
    prefix = f"{_CACHE_PREFIXES.get(cache_key, cache_key)}_"
    candidates = [
        os.path.join(cache_dir, name)
        for name in os.listdir(cache_dir)
        if name.lower().endswith(".brep") and name.startswith(prefix)
    ]
    if not candidates:
        return None
    if cache_key == "root_shroud":
        return max(
            candidates,
            key=lambda path: (_root_shroud_candidate_rank(path), os.path.getmtime(path)),
        )
    return max(candidates, key=os.path.getmtime)


# 生成默认的 BREP 缓存路径字典
def get_default_brep_cache_paths(base_dir=None):
    cache_root = _get_brep_cache_root(base_dir)
    paths = {"cache_dir": cache_root}
    for key in ("blade_body", "root_shroud", "assembly"):
        latest = _find_latest_brep(key, base_dir)
        if latest:
            paths[key] = latest
            continue
        legacy = os.path.join(cache_root, _LEGACY_FILENAMES[key])
        if os.path.exists(legacy):
            paths[key] = legacy
        else:
            paths[key] = build_brep_cache_path(key, base_dir)
    return paths


# 解析 BREP 写入函数（兼容不同 OCC 版本）
def _resolve_brep_writer():
    try:
        from OCC.Core.BRepTools import breptools_Write
        return breptools_Write
    except Exception:
        from OCC.Core.BRepTools import BRepTools
        return BRepTools.Write


# 解析 BREP 读取函数（兼容不同 OCC 版本）
def _resolve_brep_reader():
    try:
        from OCC.Core.BRepTools import breptools_Read
        return breptools_Read
    except Exception:
        from OCC.Core.BRepTools import BRepTools
        return BRepTools.Read


# 写入 BREP 文件（自动创建缓存目录）
def write_brep(shape, file_path):
    target_dir = os.path.dirname(file_path)
    os.makedirs(target_dir, exist_ok=True)
    writer = _resolve_brep_writer()
    writer(shape, file_path)
    return os.path.exists(file_path)


# 读取 BREP 文件为 TopoDS_Shape
def read_brep(file_path):
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"BREP file not found: {file_path}")
    shape = TopoDS_Shape()
    builder = BRep_Builder()
    reader = _resolve_brep_reader()
    status = reader(shape, file_path, builder)
    if status is False or shape.IsNull():
        raise RuntimeError("BREP 读取失败，请确认文件有效。")
    return shape


# 从形体中提取所有实体（SOLID）
def extract_solids(shape):
    solids = []
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        solids.append(exp.Current())
        exp.Next()
    return solids


def extract_shells(shape):
    shells = []
    exp = TopExp_Explorer(shape, TopAbs_SHELL)
    while exp.More():
        shells.append(exp.Current())
        exp.Next()
    return shells


# 逐一切除相交部分，仅保留各自的不相交区域
def remove_intersections(shapes):
    cleaned = []
    for idx, base_shape in enumerate(shapes):
        current = base_shape
        for jdx, other_shape in enumerate(shapes):
            if idx == jdx:
                continue
            cutter = BRepAlgoAPI_Cut(current, other_shape)
            cutter.Build()
            if not cutter.IsDone():
                raise RuntimeError("布尔切除失败，请检查模型是否有效。")
            current = cutter.Shape()
        cleaned.append(current)
    return cleaned


# 融合多个形体为单一几何零件
def fuse_shapes(shapes, fuzzy=None):
    if not shapes:
        return None
    fused = shapes[0]
    for shape in shapes[1:]:
        if shape is None or (hasattr(shape, "IsNull") and shape.IsNull()):
            continue
        fuse = BRepAlgoAPI_Fuse(fused, shape)
        if fuzzy is not None:
            try:
                fuse.SetFuzzyValue(float(fuzzy))
            except Exception:
                pass
        fuse.Build()
        if not fuse.IsDone():
            raise RuntimeError("布尔融合失败，请检查模型是否有效。")
        fused = fuse.Shape()
    return fused


# 将多个形体组装为 Compound
def build_compound(shapes):
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    for shape in shapes:
        if shape is None or shape.IsNull():
            continue
        builder.Add(compound, shape)
    return compound
