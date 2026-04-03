import math
import os
import warnings

import numpy as np

try:
    import scipy
    from scipy.interpolate import make_interp_spline
except Exception:
    scipy = None
    make_interp_spline = None


_SPLINE_BACKEND = None
_SPLINE_BACKEND_REASON = None
_SPLINE_BACKEND_WARNED = False


def _parse_version(version_text):
    if not version_text:
        return None
    parts = []
    for chunk in str(version_text).split("."):
        digits = []
        for ch in chunk:
            if ch.isdigit():
                digits.append(ch)
            else:
                break
        if not digits:
            break
        parts.append(int("".join(digits)))
    if not parts:
        return None
    if len(parts) == 1:
        parts.append(0)
    return tuple(parts[:2])


def _can_use_scipy_spline():
    if os.environ.get("BLADE_FORCE_LINEAR_SPLINE") == "1":
        return False, "forced linear spline via BLADE_FORCE_LINEAR_SPLINE"
    if scipy is None or make_interp_spline is None:
        return False, "scipy not available"
    np_ver = _parse_version(np.__version__)
    sp_ver = _parse_version(getattr(scipy, "__version__", ""))
    if np_ver and sp_ver:
        if np_ver >= (1, 25) and sp_ver < (1, 11):
            return False, "numpy>=1.25 with scipy<1.11 is unstable"
        if np_ver >= (2, 0) and sp_ver < (1, 12):
            return False, "numpy>=2.0 requires newer scipy"
    return True, None


def _select_spline_backend():
    global _SPLINE_BACKEND, _SPLINE_BACKEND_REASON
    if _SPLINE_BACKEND is not None:
        return _SPLINE_BACKEND, _SPLINE_BACKEND_REASON
    ok, reason = _can_use_scipy_spline()
    if ok:
        _SPLINE_BACKEND = "scipy"
        _SPLINE_BACKEND_REASON = None
    else:
        _SPLINE_BACKEND = "linear"
        _SPLINE_BACKEND_REASON = reason
    return _SPLINE_BACKEND, _SPLINE_BACKEND_REASON


def get_spline_backend_info():
    return _select_spline_backend()


def _warn_spline_fallback(reason):
    global _SPLINE_BACKEND_WARNED
    if _SPLINE_BACKEND_WARNED:
        return
    _SPLINE_BACKEND_WARNED = True
    detail = f" ({reason})" if reason else ""
    warnings.warn(f"Using linear interpolation instead of SciPy spline{detail}.")


def _linear_resample(points, n_samples, t, ts):
    x_vals = np.interp(ts, t, points[:, 0])
    y_vals = np.interp(ts, t, points[:, 1])
    return x_vals, y_vals


# 叶片截面处理：点云清洗、分割、拟合与圆弧拼接
class BladeSection:
    """
    基于点云与前缘/尾缘圆进行截面轮廓重建。
    """

    # 初始化截面数据与几何参数
    def __init__(self, section_id, geometry, points, suction_points=None, pressure_points=None):
        # 基础信息与原始点云
        self.section_id = section_id
        self.geometry = geometry
        self.raw_points = np.asarray(points, dtype=float) if points is not None else None
        self.suction_points = np.asarray(suction_points, dtype=float) if suction_points is not None else None
        self.pressure_points = np.asarray(pressure_points, dtype=float) if pressure_points is not None else None

        # 结果缓存：坐标与分区
        self.x_coords = None
        self.y_coords = None
        self.suction_side = None
        self.pressure_side = None
        self.leading_edge_arc = None
        self.trailing_edge_arc = None
        self.segment_points = {}
        self.transition_key_points = {}

    # 清洗点集：去除 NaN 与重复点
    @staticmethod
    def _clean_points(points):
        pts = np.asarray(points, dtype=float)
        # 去除包含 NaN 的点
        pts = pts[~np.isnan(pts).any(axis=1)]
        if len(pts) > 1:
            # 去除相邻重复点
            diff = np.linalg.norm(np.diff(pts, axis=0), axis=1)
            keep = np.concatenate([[True], diff > 1e-9])
            pts = pts[keep]
        return pts

    # 将轮廓点分割为吸力面与压力面
    @staticmethod
    def _split_profile_points(points):
        # 先清洗点集
        pts = BladeSection._clean_points(points)
        if len(pts) < 4:
            raise ValueError("Not enough profile points to build a section.")

        # 前缘（最小 x）与尾缘（最大 x）索引
        le_idx = int(np.argmin(pts[:, 0]))
        te_idx = int(np.argmax(pts[:, 0]))

        # 沿点序列切分为两段
        if le_idx <= te_idx:
            le_to_te = pts[le_idx:te_idx + 1]
            te_to_le = np.vstack([pts[te_idx:], pts[:le_idx + 1]])
        else:
            le_to_te = np.vstack([pts[le_idx:], pts[:te_idx + 1]])
            te_to_le = pts[te_idx:le_idx + 1]

        # 通过平均 y 判断吸力面/压力面
        if np.mean(le_to_te[:, 1]) >= np.mean(te_to_le[:, 1]):
            suction = le_to_te
            pressure = te_to_le
        else:
            suction = te_to_le[::-1]
            pressure = le_to_te[::-1]

        return suction, pressure

    # 用 B 样条对点集进行重采样
    @staticmethod
    def _sample_bspline(points, n_samples):
        pts = BladeSection._clean_points(points)
        if len(pts) < 2:
            raise ValueError("Insufficient points for spline fit.")

        n_samples = max(int(n_samples), 2)

        # Parameterize by chord length.
        chord = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        s = np.insert(np.cumsum(chord), 0, 0.0)
        length = s[-1]
        if length < 1e-8:
            raise ValueError("Degenerate point set for spline fit.")
        t = s / length

        ts = np.linspace(0.0, 1.0, n_samples)
        backend, reason = _select_spline_backend()
        if backend == "scipy":
            try:
                k = min(3, len(pts) - 1)
                spline_x = make_interp_spline(t, pts[:, 0], k=k)
                spline_y = make_interp_spline(t, pts[:, 1], k=k)
                return spline_x(ts), spline_y(ts)
            except Exception:
                backend = "linear"
                reason = "scipy spline failed"

        _warn_spline_fallback(reason)
        return _linear_resample(pts, n_samples, t, ts)

    @staticmethod
    def _find_tangent_index(x_vals, y_vals, center, radius, prefer_start=True):
        cx, cy = center
        dist = np.hypot(x_vals - cx, y_vals - cy)
        err = np.abs(dist - radius)
        count = len(err)
        if count == 0:
            return 0
        # 只在起/终段窗口内搜索最小误差
        window = max(2, int(count * 0.2))
        if prefer_start:
            search = np.arange(window)
        else:
            search = np.arange(count - window, count)
        idx_local = int(np.argmin(err[search]))
        return int(search[idx_local])

    # 将点投影到给定圆上
    @staticmethod
    def _project_to_circle(point, center, radius):
        cx, cy = center
        vec = np.array([point[0] - cx, point[1] - cy], dtype=float)
        norm = np.hypot(vec[0], vec[1])
        if norm < 1e-9:
            vec = np.array([1.0, 0.0], dtype=float)
            norm = 1.0
        unit = vec / norm
        return np.array([cx, cy], dtype=float) + unit * float(radius)

    # 构造圆弧采样点
    @staticmethod
    def _make_circle_arc(center, radius, start_pt, end_pt, n_samples):
        if radius <= 0:
            return np.vstack([start_pt, end_pt])

        cx, cy = center
        # 将起止点投影到圆上
        start = BladeSection._project_to_circle(start_pt, center, radius)
        end = BladeSection._project_to_circle(end_pt, center, radius)
        theta_start = math.atan2(start[1] - cy, start[0] - cx)
        theta_end = math.atan2(end[1] - cy, end[0] - cx)

        # 选择最短角度差
        delta = theta_end - theta_start
        while delta <= -math.pi:
            delta += 2.0 * math.pi
        while delta > math.pi:
            delta -= 2.0 * math.pi

        # 采样圆弧
        angles = theta_start + np.linspace(0.0, delta, n_samples)
        arc_x = cx + radius * np.cos(angles)
        arc_y = cy + radius * np.sin(angles)
        return np.column_stack([arc_x, arc_y])

    # 生成完整截面轮廓坐标
    def generate_profile(self, n_samples=200, arc_samples=24):
        # 优先使用明确的吸力面/压力面点
        if self.suction_points is not None and self.pressure_points is not None:
            suction_pts = self._clean_points(self.suction_points)
            pressure_pts = self._clean_points(self.pressure_points)
        else:
            if self.raw_points is None:
                raise ValueError("Missing profile points for section reconstruction.")
            # 从原始点中拆分吸力/压力面
            suction_pts, pressure_pts = self._split_profile_points(self.raw_points)

        # 对吸力面与压力面进行样条采样
        su_x, su_y = self._sample_bspline(suction_pts, n_samples)
        pr_x, pr_y = self._sample_bspline(pressure_pts, n_samples)

        # 读取前缘/尾缘圆参数
        le_center = (self.geometry.x_cl, self.geometry.y_cl)
        te_center = (self.geometry.x_ct, self.geometry.y_ct)
        r_le = self.geometry.r_le
        r_te = self.geometry.r_te

        # 查找与圆相切的位置索引
        su_le_idx = self._find_tangent_index(su_x, su_y, le_center, r_le, prefer_start=True)
        su_te_idx = self._find_tangent_index(su_x, su_y, te_center, r_te, prefer_start=False)
        pr_te_idx = self._find_tangent_index(pr_x, pr_y, te_center, r_te, prefer_start=True)
        pr_le_idx = self._find_tangent_index(pr_x, pr_y, le_center, r_le, prefer_start=False)

        # 修正索引顺序
        if su_le_idx > su_te_idx:
            su_le_idx, su_te_idx = su_te_idx, su_le_idx
        if pr_te_idx > pr_le_idx:
            pr_te_idx, pr_le_idx = pr_le_idx, pr_te_idx

        # 截取吸力面/压力面主段
        suction_seg = np.column_stack([su_x, su_y])[su_le_idx:su_te_idx + 1]
        pressure_seg = np.column_stack([pr_x, pr_y])[pr_te_idx:pr_le_idx + 1]

        # 投影端点到前缘/尾缘圆上
        p_su_le = self._project_to_circle(suction_seg[0], le_center, r_le)
        p_su_te = self._project_to_circle(suction_seg[-1], te_center, r_te)
        p_pr_te = self._project_to_circle(pressure_seg[0], te_center, r_te)
        p_pr_le = self._project_to_circle(pressure_seg[-1], le_center, r_le)

        # 替换段端点以保证圆弧相切
        suction_seg = suction_seg.copy()
        pressure_seg = pressure_seg.copy()
        suction_seg[0] = p_su_le
        suction_seg[-1] = p_su_te
        pressure_seg[0] = p_pr_te
        pressure_seg[-1] = p_pr_le

        # 生成前缘与尾缘圆弧
        te_arc = self._make_circle_arc(te_center, r_te, p_su_te, p_pr_te, arc_samples)
        le_arc = self._make_circle_arc(le_center, r_le, p_pr_le, p_su_le, arc_samples)

        # 拼接完整轮廓（吸力面 -> 尾缘圆弧 -> 压力面 -> 前缘圆弧）
        coords = np.vstack([
            suction_seg,
            te_arc[1:-1],
            pressure_seg,
            le_arc[1:-1],
        ])
        coords = np.vstack([coords, coords[0]])

        # 输出坐标与分区缓存
        self.suction_side = (suction_seg[:, 0], suction_seg[:, 1])
        self.pressure_side = (pressure_seg[:, 0], pressure_seg[:, 1])
        self.leading_edge_arc = le_arc.copy()
        self.trailing_edge_arc = te_arc.copy()
        self.segment_points = {
            "SS": suction_seg.copy(),
            "PS": pressure_seg.copy(),
            "LE": le_arc.copy(),
            "TE": te_arc.copy(),
        }
        self.transition_key_points = {
            "ss_le": tuple(float(v) for v in p_su_le),
            "ss_te": tuple(float(v) for v in p_su_te),
            "ps_te": tuple(float(v) for v in p_pr_te),
            "ps_le": tuple(float(v) for v in p_pr_le),
            "le_center": (float(le_center[0]), float(le_center[1])),
            "te_center": (float(te_center[0]), float(te_center[1])),
        }
        self.x_coords = coords[:, 0]
        self.y_coords = coords[:, 1]

        # 有效性检查
        if (np.isnan(self.x_coords).any() or np.isinf(self.x_coords).any()
                or np.isnan(self.y_coords).any() or np.isinf(self.y_coords).any()):
            return None

        return self.x_coords, self.y_coords
