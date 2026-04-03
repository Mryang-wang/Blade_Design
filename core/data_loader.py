from dataclasses import dataclass
from typing import Optional
import re

import numpy as np
import pandas as pd

# Excel 数据解析与截面点位读取


# 截面几何参数
@dataclass
class SectionGeometry:
    section_id: str
    r_le: float
    x_cl: float
    y_cl: float
    r_te: float
    x_ct: float
    y_ct: float
    bc: float
    t: float


# 截面数据（几何参数 + 点云/分面点）
@dataclass
class SectionData:
    section_id: str
    geometry: SectionGeometry
    points: np.ndarray
    suction_points: Optional[np.ndarray] = None
    pressure_points: Optional[np.ndarray] = None


# 统一列名格式
def _normalize_key(name):
    return str(name).strip().upper()


# 生成列名映射表
def _column_map(df):
    return {_normalize_key(col): col for col in df.columns}


# 在候选列中查找匹配的列名
def _find_column(col_map, candidates):
    for cand in candidates:
        key = _normalize_key(cand)
        if key in col_map:
            return col_map[key]
    return None


# 缺失列时抛出明确错误
def _require_present(col_name, sheet_name, logical_name):
    if col_name is None:
        raise ValueError(f"Missing column in {sheet_name}: {logical_name}")


# 从一行数据中提取点对列表
def _extract_points(row, point_pairs):
    points = []
    for x_col, y_col in point_pairs:
        x_val = row.get(x_col)
        y_val = row.get(y_col)
        if pd.isna(x_val) or pd.isna(y_val):
            continue
        points.append((float(x_val), float(y_val)))
    return np.array(points, dtype=float)


# 将列名转换为序号
def _column_index(col):
    if isinstance(col, (int, np.integer)):
        return int(col)
    if isinstance(col, float) and col.is_integer():
        return int(col)
    try:
        return int(str(col).strip())
    except Exception:
        return None


# 解析坐标类型（X/Y）
def _coord_type(value):
    text = str(value).strip().upper().replace(" ", "")
    if not text:
        return None
    if text.startswith("X"):
        return "X"
    if text.startswith("Y"):
        return "Y"
    return None


# 统一截面编号格式
def _normalize_section_id(value):
    text = str(value).strip()
    if not text:
        return ""
    text = re.sub(r"\s+", "", text)
    text = text.replace("－", "-").replace("–", "-").replace("—", "-")
    return text


# 读取旧格式点位表（X1/Y1...Xn/Yn）
def _load_points_old_format(points_df, section_col):
    col_map = _column_map(points_df)
    point_pairs = []
    for idx in range(1, 45):
        x_col = _find_column(col_map, [f"X{idx}"])
        y_col = _find_column(col_map, [f"Y{idx}"])
        if x_col is not None and y_col is not None:
            point_pairs.append((x_col, y_col))
    if not point_pairs:
        return None

    # 逐行读取截面点云
    points_map = {}
    for _, row in points_df.iterrows():
        section_id = _normalize_section_id(row[section_col])
        if not section_id or section_id.lower() == "nan":
            continue
        points = _extract_points(row, point_pairs)
        if points.size == 0:
            continue
        points_map[section_id] = {
            "points": points,
            "suction": None,
            "pressure": None,
        }
    return points_map


# 读取分面格式点位表（X/Y 分行）
def _load_points_split_format(points_df, section_col, coord_col):
    numeric_cols = []
    for col in points_df.columns:
        if col == section_col or col == coord_col:
            continue
        idx = _column_index(col)
        if idx is not None:
            numeric_cols.append((idx, col))

    if not numeric_cols:
        return None

    # 按列序号排序，并估算分割位置
    numeric_cols.sort(key=lambda item: item[0])
    max_idx = max(idx for idx, _ in numeric_cols)
    if max_idx >= 44:
        split_at = 22
    else:
        split_at = max_idx // 2 if max_idx >= 2 else len(numeric_cols) // 2
    if split_at <= 0:
        split_at = len(numeric_cols) // 2

    # 填充截面编号，保证分组完整
    points_df = points_df.copy()
    points_df[section_col] = points_df[section_col].ffill()

    # 分组解析每个截面的 X/Y 行
    points_map = {}
    for section_id, group in points_df.groupby(section_col, dropna=False):
        section_name = _normalize_section_id(section_id)
        if not section_name or section_name.lower() == "nan":
            continue
        x_row = None
        y_row = None
        for _, row in group.iterrows():
            ctype = _coord_type(row[coord_col])
            if ctype == "X" and x_row is None:
                x_row = row
            elif ctype == "Y" and y_row is None:
                y_row = row
        if x_row is None or y_row is None:
            continue

        # 按列索引拆分为吸力面/压力面
        line1 = []
        line2 = []
        for idx, col in numeric_cols:
            x_val = x_row[col]
            y_val = y_row[col]
            if pd.isna(x_val) or pd.isna(y_val):
                continue
            if idx <= split_at:
                line1.append((float(x_val), float(y_val)))
            else:
                line2.append((float(x_val), float(y_val)))

        points = np.array(line1 + line2, dtype=float)
        if len(line1) < 2 or len(line2) < 2:
            continue
        points_map[section_name] = {
            "points": points,
            "suction": np.array(line1, dtype=float) if len(line1) >= 2 else None,
            "pressure": np.array(line2, dtype=float) if len(line2) >= 2 else None,
        }

    return points_map


# 从 Excel 中加载几何参数与点云数据
def load_section_data(excel_path):
    # 读取几何与点位工作表
    geom_df = pd.read_excel(excel_path, sheet_name=0, engine="openpyxl")
    points_df = pd.read_excel(excel_path, sheet_name=1, engine="openpyxl")

    # 构建列名映射
    geom_col_map = _column_map(geom_df)
    points_col_map = _column_map(points_df)

    # 解析截面编号列
    section_col = _find_column(geom_col_map, ["SectionID", "SECTION", "截面"])
    if section_col is None and not geom_df.empty:
        section_col = geom_df.columns[0]  # 回退到首列
    _require_present(section_col, "Sheet1(Geometry)", "SectionID/截面")

    geom_cols = {
        "r_le": _find_column(geom_col_map, ["RLE"]),
        "x_cl": _find_column(geom_col_map, ["XCL"]),
        "y_cl": _find_column(geom_col_map, ["YCL"]),
        "r_te": _find_column(geom_col_map, ["RTE"]),
        "x_ct": _find_column(geom_col_map, ["XCT"]),
        "y_ct": _find_column(geom_col_map, ["YCT"]),
        "bc": _find_column(geom_col_map, ["BC"]),
        "t": _find_column(geom_col_map, ["T"]),
    }
    # 核心几何列缺失时的回退策略
    for i, key in enumerate(["r_le", "x_cl", "y_cl", "r_te", "x_ct", "y_ct"]):
        if geom_cols[key] is None and len(geom_df.columns) > i + 1:
            geom_cols[key] = geom_df.columns[i+1]

    for key in ("r_le", "x_cl", "y_cl", "r_te", "x_ct", "y_ct"):
        _require_present(geom_cols[key], "Sheet1(Geometry)", key.upper())

    # 解析点位表的截面编号列
    points_section_col = _find_column(points_col_map, ["SectionID", "SECTION", "截面"])
    if points_section_col is None and not points_df.empty:
        points_section_col = points_df.columns[0]  # 回退到首列
        
    _require_present(points_section_col, "Sheet2(Points)", "SectionID/截面")
    
    # 解析坐标类型列
    coord_col = _find_column(points_col_map, ["坐标", "COORD", "COORDINATE", "TYPE"])
    if coord_col is None and len(points_df.columns) > 1:
        coord_col = points_df.columns[1]  # 回退到第二列

    # 规范化截面编号
    geom_df = geom_df.copy()
    geom_df[section_col] = geom_df[section_col].ffill().apply(_normalize_section_id)
    points_df = points_df.copy()
    points_df[points_section_col] = points_df[points_section_col].ffill().apply(_normalize_section_id)

    # 优先尝试旧格式点位表
    points_map = _load_points_old_format(points_df, points_section_col)
    if points_map is None:
        if coord_col is None:
            raise ValueError("Missing columns in Sheet2(Points): SectionID/截面 and 坐标.")
        points_map = _load_points_split_format(points_df, points_section_col, coord_col)
    if not points_map:
        raise ValueError("No valid coordinate points found in Sheet2(Points).")

    # 构建截面数据列表
    sections = []
    missing_sections = []
    for _, row in geom_df.iterrows():
        section_id = _normalize_section_id(row[section_col])
        if not section_id or section_id.lower() == "nan":
            continue
        if section_id not in points_map:
            missing_sections.append(section_id)
            continue
        point_entry = points_map[section_id]
        geometry = SectionGeometry(
            section_id=section_id,
            r_le=float(row[geom_cols["r_le"]]),
            x_cl=float(row[geom_cols["x_cl"]]),
            y_cl=float(row[geom_cols["y_cl"]]),
            r_te=float(row[geom_cols["r_te"]]),
            x_ct=float(row[geom_cols["x_ct"]]),
            y_ct=float(row[geom_cols["y_ct"]]),
            bc=float(row[geom_cols["bc"]]) if geom_cols["bc"] else 0.0,
            t=float(row[geom_cols["t"]]) if geom_cols["t"] else 0.0,
        )
        sections.append(
            SectionData(
                section_id=section_id,
                geometry=geometry,
                points=point_entry["points"],
                suction_points=point_entry["suction"],
                pressure_points=point_entry["pressure"],
            )
        )

    # 空结果处理
    if not sections:
        if missing_sections:
            raise ValueError(f"Missing points for SectionID(s): {', '.join(missing_sections)}")
        return []

    return sections
