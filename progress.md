# Progress Log

## 2026-03-31 蓝线 LE/TE 台阶问题根治：偏移平面截交法

### 问题
蓝线（blade footprint）在前缘/尾缘面缝处出现阶梯状跳变，裁切后 LE/TE 面片与 PS/SS 不平齐。

### 方案
在 `footprint_builder.py` 中新增 `_compute_blade_footprint_by_section()`，将截线所在平面沿展向偏移 `base_radius`，用 `BRepAlgoAPI_Section(blade_shell, offset_plane)` 一次性求解截交线。截交线严格共面且天然横跨面缝，彻底消除台阶。`build_dual_footprints()` 优先使用此方法，失败时自动回退到原逐点投影链路。

### 详情
见 [doc/过渡边界预览与裁切功能修复进展.md](doc/过渡边界预览与裁切功能修复进展.md)

## 2026-03-28 橙色边界线平滑修复（已合入）

### 已完成
- 文件 [core/algo/footprint_builder.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/footprint_builder.py)
  - 新增 support 侧稳定化链路：`_stabilize_support_points(...)`
  - 新增 UV 受限平滑：`_smooth_points_on_support_face(...)`
  - 新增折线伪影清理：`_remove_polyline_artifacts(...)`
  - 在 `build_dual_footprints(...)` 中对 `support_projected_points` 接入稳定化后再生成 `preview_support_wire`（橙线）。

### 观测结果
- Root 橙线最小转角由约 `98.8°` 提升到约 `155.3°`。
- Shroud 橙线最小转角由约 `134.6°` 提升到约 `157.7°`。
- 橙线仍保持 `self_inter=0`，平面偏差接近 `0`（共面）。

### 验证
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\footprint_builder.py core\algo\fillet_algo.py`
- `D:\Anaconda\envs\Blade\python.exe -u tools\quick_trim_test.py`
- `D:\Anaconda\envs\Blade\python.exe -u tools\structured_ui_smoke.py`

## 2026-03-28 蓝色边界线跨面台阶修复（进行中，已稳定一版）

### 已完成
- 文件 [core/algo/footprint_builder.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/footprint_builder.py)
  - 新增蓝线跨面短段消除：`_collapse_short_alternating_face_runs(...)`
  - 新增蓝线跨面贴边修正：`_snap_face_transition_points(...)`
  - 新增闭环端点尖角清理：`_remove_closure_kinks(...)`
  - 修复 `_insert_boundary_crossings(...)` 闭环替换逻辑（`j == 0` 时首点就地替换）
  - `build_dual_footprints(...)` 蓝线稳定链路保持为：
    1. 投影到 blade shell
    2. 跨面插点
    3. 去伪影 + 受限平滑 + 短交替段合并 + 跨面贴边 + 收尾平滑

### 观测结果（quick_trim_test）
- Shroud 蓝线跨面“离 seam 偏移”从约 `0.20 mm` 降到约 `0.02 mm`。
- Shroud `blade split` 由 `BFS selected 6/8` 改善到 `4/9`（可正确回到 4 个基面各 1 片的选择）。
- Root 侧保持 4 面可选（`BFS selected 4/...`），未出现方向回退。

### 仍需继续关注
- Shroud 诊断中的 `min_angle@0` 仍偏小（采样闭环点位敏感），需要用 UI 实际预览做视觉确认。
- 目前是“蓝线台阶与错面”优先修复版，后续还需继续收敛到补面/缝合阶段的整体鲁棒性。

## 2026-03-28 蓝线主算法切换为“红线沿 ±Z 偏移 + 壳面投影”

### 已完成
- 文件 [core/algo/footprint_builder.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/footprint_builder.py)
  - 重写 `_project_points_to_blade_shell(...)`：
    - 蓝线不再使用法向/切向叉积方向；
    - 直接以 section 红线点为母线，按 `d(s)` 沿 span 轴偏移：
      - Root: `+Z`
      - Shroud: `-Z`
    - 偏移后逐点投影回 blade shell（候选面优先：section 点最近面 + probe 点最近面）。
  - 保留后续跨面插点/稳定化链路，保证预览与裁剪使用同一蓝线。

### 回归结果（quick_trim_test）
- Root:
  - 蓝线 `self_inter=0`，`min_angle≈25.9°`
  - `BFS selected 4/11`，最终 4 个基面均可稳定选片
- Shroud:
  - 蓝线 `self_inter=0`，`min_angle≈26.3°`
  - `BFS selected 4/10`，最终 4 个基面均可稳定选片

## 2026-03-28 蓝线分离显示/裁剪 + 展向轴贯通

### 已完成
- 文件 [core/algo/footprint_builder.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/footprint_builder.py)
  - `InterfaceFootprints` 增加 `preview_blade_display_wire`（显示线）；
  - `preview_blade_wire` 保持为 split cutter（裁剪线）；
  - 新增 `_resolve_span_axis(...)`：从 `section.frame/metadata` 读取显式展向轴，回退全局 `+Z`；
  - `_project_points_to_blade_shell(...)` 改为沿 `span_axis` 偏移（Root 正向、Shroud 反向）后投影；
  - 新增 `_build_blade_display_points(...)`：基于 cutter 点列生成更平滑的显示蓝线（不影响 split）。

- 文件 [core/algo/section_solver.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/section_solver.py)
  - `solve_interface_section(...)` 增加 `span_axis` 入参；
  - 归一化后写入 `frame["span_axis"]` 与 `metadata["span_axis"]`。

- 文件 [core/algo/fillet_algo.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_algo.py)
  - `SurfaceBlendFillet.__init__` 增加 `span_axis`；
  - `_prepare_geometry(...)` 使用 split/display 双线：
    - `blade_split_wire` = cutter
    - `preview_blade_projected_wire` = smoothed display wire
  - `preview_surface_blend_boundaries(...)` / `apply_surface_blend_transition(...)` 增加 `span_axis` 透传。

- 文件 [core/algo/fillet_runtime.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_runtime.py)
  - 运行时入口和顺序裁剪路径透传 `span_axis`；
  - 顺序路径内部 `SurfaceBlendFillet(...)` 统一使用同一展向轴。

- 文件 [ui/mixins/assembly_ui.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/assembly_ui.py)
  - 新增 `_resolve_surface_blend_span_axis()`；
  - 预览时记录并传入 `span_axis`。

- 文件 [ui/mixins/fillet_feature.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/fillet_feature.py)
  - 应用过渡时记录并传入 `span_axis`，确保预览/应用一致。

### 验证
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\footprint_builder.py core\algo\section_solver.py core\algo\fillet_algo.py core\algo\fillet_runtime.py ui\mixins\assembly_ui.py ui\mixins\fillet_feature.py`
- `D:\Anaconda\envs\Blade\python.exe -u tools\quick_trim_test.py`（Root/Shroud 均可保持 4 面裁剪选择）
- `D:\Anaconda\envs\Blade\python.exe -u tools\structured_ui_smoke.py`（预览+trim-only 路径通过）

## 2026-03-28 “空间蓝线切割面求交”尝试（已加质量门控）

### 已完成
- 文件 [core/algo/footprint_builder.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/footprint_builder.py)
  - 新增 `_build_blade_split_from_cutter_surface(...)`：
    - 用“空间偏移蓝线”扫掠生成 cutter surface；
    - 与 blade shell 求交，尝试直接得到 split wire。
  - 新增 `_validate_cutter_split_points(...)` 质量门控：
    - 点数范围；
    - 自交检测；
    - 面覆盖数与面切换次数约束。
  - 若不满足门控，自动回退 `projected_polyline_fallback`，保证裁剪稳定不变差。

### 观测结论
- 当前样例数据下：
  - Root: `quality_gate_failed: unique_face_count=1 too low`
  - Shroud: `quality_gate_failed: point_count=300 too high`
- 说明“切割面求交”在当前几何上会产生非期望交线，暂不适合作为默认主路径；已保留自动回退，避免影响现有可用链路。

## 2026-04-01 过渡补面链路增强（对应关系 + 中间导线 + 能量型补面）

### 已完成
- 文件 [core/algo/transition_correspondence.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/transition_correspondence.py)
  - 新增 `SegmentCorrespondence`；
  - 新增 `build_segment_correspondence(...)`，用于 blade/support 分段等弧长重采样与端点锚定。
- 文件 [core/algo/mid_guides.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/mid_guides.py)
  - 新增 `build_mid_guides(...)`，在 blade/support 对应点之间生成多条平滑中间导线。
- 文件 [core/algo/energy_patch_solver.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/energy_patch_solver.py)
  - 新增 `build_energy_patch_face(...)`，通过多截面 loft 生成能量型补面候选，再回写共享边增强缝合一致性。
- 文件 [core/algo/fillet_runtime.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_runtime.py)
  - 在 `_build_fill_face_with_fallbacks(...)` 中加入能量型补面预尝试，并保持失败自动回退；
  - 新增环境开关 `BLADE_SURFACE_BLEND_ENABLE_ENERGY_PATCH`（默认关闭）；
  - `_resegment_exact_edges_by_blade_junctions(...)` / `_resegment_support_by_blade_junctions(...)` 改为半开区间切片，避免分段重叠计数；
  - 支持 exact-edge 覆盖校验（全覆盖 + 无重复）后再进入补面。
- 文件 [core/algo/fillet_algo.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_algo.py)
  - `_sb_segment_boundary_edges(...)` 的分段点生成由“端点链”升级为 `_sb_sample_wire(..., samples_per_edge=14)`，修复 `blade_pts=2` 导致的引导线退化问题。

### 验证
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\transition_correspondence.py core\algo\mid_guides.py core\algo\energy_patch_solver.py core\algo\fillet_runtime.py core\algo\fillet_algo.py`
- 导入验证：`import core.algo.fillet_runtime as fr; import core.algo.fillet_algo as fa; print('ok')`

### 当前状态
- 默认主路径保持稳定回退链，不会因为新补面实验路径导致主流程崩溃；
- 能量型补面已接入但默认关闭，便于先稳定生产链路，再逐步放量验证；
- 分段/点密度问题已在代码层修复，后续可继续针对 LE/TE 局部质量做专项收敛。

## 2026-04-01 UI 接入“能量补面”开关

### 已完成
- 文件 [ui/mixins/assembly_ui.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/assembly_ui.py)
  - 在装配过渡控制区新增 `QCheckBox("启用能量补面")`，默认未勾选。
- 文件 [ui/mixins/fillet_feature.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/fillet_feature.py)
  - `apply_assembly_fillet()` 主路径读取勾选状态；
  - 调用 `apply_surface_blend_transition(...)` 时透传 `use_energy_patch`；
  - 日志新增“补面模式: 能量补面/默认补面”。
- 文件 [core/algo/fillet_runtime.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_runtime.py)
  - `apply_surface_blend_transition(...)` 新增参数 `use_energy_patch=None`；
  - `_build_fill_face_with_fallbacks(...)` 新增 `force_energy_patch`，优先使用显式参数，未传入时保持环境变量兼容；
  - 多接口与单接口路径均已透传该开关，单接口在显式指定时走顺序状态路径以保证开关生效。

### 验证
- `D:\Anaconda\envs\Blade\python.exe -m py_compile ui\mixins\assembly_ui.py ui\mixins\fillet_feature.py core\algo\fillet_runtime.py`
- 运行时签名确认：
  - `apply_surface_blend_transition(blade_shape, root_shape, radius, tolerance=..., logger=..., trim_only=..., span_axis=..., use_energy_patch=None)`

## 2026-04-02 能量补面崩溃定位与防崩修复

### 问题定位
- 复现条件：`use_energy_patch=True` 后进入补面阶段，进程直接退出，Windows 退出码 `-1073740940`（堆损坏）。
- 根因链路：
  - 能量补面 `ThruSections` 成功；
  - 在 shared-edge 回写阶段，`_sb_update_edge_pcurve_on_face(...)` 对某些短边/退化边拟合 UV B-spline 时触发 `Geom2dAPI_PointsToBSpline` 的 `Standard_RangeError`；
  - 该异常在 OCCT 层伴随内存状态损坏，导致随后进程崩溃。
- 说明：`[DIAG-SEGM]` 的 `UserWarning` 只是分段诊断日志，不是崩溃根因。

### 已完成修复
- 文件 [core/algo/fillet_algo.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_algo.py)
  - 新增 `_sb_sanitize_uv_points(...)`：清理非有限值、重复点、端点塌缩。
  - 新增 `_sb_build_curve2d_from_uv_points(...)`：2D 曲线构造增加稳健降级，优先 BSpline，失败时退化为 2D 线段。
  - `_sb_add_endpoint_pcurve(...)` 与 `_sb_update_edge_pcurve_on_face(...)` 改为使用上述稳健链路，避免把退化 UV 点直接送入 `Geom2dAPI_PointsToBSpline`。

### 回归结果
- 同一组 `blade/root` 缓存模型下，`use_energy_patch=True` 可稳定跑完，不再出现进程崩溃。
- 当能量补面某段 shared-edge 回写条件不满足时，会安全记录 `fill fallback=energy failed: pcurve UV points are degenerate` 并回退默认补面，不再触发崩溃。

## 2026-04-02 能量补面模式改为“仅裁剪 + 导引线显示”

### 已完成
- 文件 [ui/mixins/fillet_feature.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/fillet_feature.py)
  - 勾选“启用能量补面”后，`apply_assembly_fillet()` 强制进入 `trim_only=True`；
  - 执行完裁剪后，不再执行补面/缝合流程；
  - 自动调用 `preview_surface_blend_boundaries(...)`（临时开启 `BLADE_PREVIEW_GUIDES=1`）提取所有 Guide 图元；
  - 仅显示 Guide 曲线，并写入日志“仅裁剪，不执行补面”。
- 文件 [ui/mixins/assembly_ui.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/assembly_ui.py)
  - 新增 `_display_surface_blend_preview_items(...)`，支持只显示 Guide 曲线（`only_guides=True`）。

### 说明
- 默认模式（未勾选能量补面）行为不变，仍走原补面流程。

## 2026-04-02 圆弧导引线重构（等弧长点对应 + λ截面）

### 已完成
- 新增文件 [core/algo/arc_guides.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/arc_guides.py)
  - 新增 `build_segment_arc_guides(...)`：
    - 先用 `build_segment_correspondence(...)` 做 blade/support 等弧长一一对应；
    - 每对点生成一条圆弧导引线（用户半径作为下限，自动提升到局部可解半径）；
    - 按 `λ` 采样导引线生成中间截面曲线。
  - 新增 `build_interface_arc_guides(...)`：汇总 PS/LE/SS/TE 四段导引线与 λ 截面图元。
- 文件 [core/algo/segmenter.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/segmenter.py)
  - `build_interface_segments(...)` 接入 `arc_guides` 新链路；
  - 输出新增：
    - `preview_guide_items`
    - `preview_lambda_sections`
    - `metadata.guide_mode`（`arc_pointwise` / `legacy_bridge`）。
  - 保留旧 `_sb_make_bridge_curve(...)` 兜底，避免新链路异常时影响主流程。
- 文件 [core/algo/fillet_algo.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_algo.py)
  - `SurfaceBlendFillet._prepare_geometry(...)` 透传并缓存新的预览图元；
  - `_sb_preview_items_from_preparation(...)` 优先显示 `preview_guide_items`，并支持追加 `preview_lambda_sections`。
- 文件 [core/algo/fillet_runtime.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/fillet_runtime.py)
  - 新增 `_build_stage_guide_preview_items(...)` / `_collect_stage_guide_preview_items(...)`：
    - 基于“裁剪后真实 blade/support 边界”重建导引线，不再回原始形体重算；
  - trim-only 两条路径（multi/sequential）在 `meta` 中回传：
    - `guide_preview_items`
    - `lambda_preview_items`。
- 文件 [ui/mixins/fillet_feature.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/fillet_feature.py)
  - 能量模式（勾选后 trim-only）优先使用运行时返回的 `meta.guide_preview_items` 显示导引线；
  - 仅在该列表为空时，才退回旧 `preview_surface_blend_boundaries(...)` 兜底路径。

### 验证
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\arc_guides.py core\algo\segmenter.py core\algo\fillet_algo.py core\algo\fillet_runtime.py ui\mixins\fillet_feature.py`
- 最小导引生成检查：
  - `build_segment_arc_guides(...)` 返回 `guides=36, lambda=3`（PS 段示例）。

## 2026-04-02 圆弧导引方向与 λ 显示修复

### 已完成
- 文件 [core/algo/arc_guides.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/arc_guides.py)
  - 将圆弧鼓包方向反向为“向叶片内凹”；
  - 导引线与 λ 截面图元增加 `kind` 字段（`guide` / `lambda_section`）。
- 文件 [ui/mixins/assembly_ui.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/assembly_ui.py)
  - `_display_surface_blend_preview_items(..., only_guides=True)` 的过滤逻辑改为同时包含导引线与 λ 截面。
- 文件 [ui/mixins/fillet_feature.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/fillet_feature.py)
  - 能量模式 trim-only 下，显示曲线来源改为：
    - `meta.guide_preview_items`
    - `meta.lambda_preview_items`
  - 两类图元合并显示，并输出 guide/λ 数量日志。

### 验证
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\arc_guides.py core\algo\fillet_algo.py ui\mixins\assembly_ui.py ui\mixins\fillet_feature.py`

## 2026-04-02 Root/Shroud 导引方向与命名调整

### 已完成
- 文件 [core/algo/arc_guides.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/core/algo/arc_guides.py)
  - 圆弧导引线鼓包方向改为按接口类型区分：
    - `Root` 取反向（向内凹）；
    - `Shroud` 取正向（向内凹）。
- 文件 [ui/mixins/assembly_ui.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/assembly_ui.py)
  - 勾选项文案由“启用能量补面”改为“启用圆弧导引补面”；
  - Tooltip 同步更新为“裁剪 + 导引/λ截面”语义。
- 文件 [ui/mixins/fillet_feature.py](/C:/Users/FJC/Desktop/Blade_Design%202026032402/ui/mixins/fillet_feature.py)
  - 日志文案统一改为“圆弧导引补面”；
  - 过渡 meta 新增 `arc_guide_patch_mode`（保持原 `use_energy_patch` 兼容）。

### 验证
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\arc_guides.py ui\mixins\assembly_ui.py ui\mixins\fillet_feature.py`

## 2026-04-02 技术文档与术语映射表更新（当前主链）
### 已完成
- 更新文档 [doc/技术文档.md](/C:/Users/FJC/Desktop/Blade_Design%202026032402/doc/技术文档.md)
  - 按当前软件主链重写：UI -> runtime -> algo -> sewing/solidify。
  - 增补 Mermaid 流程图（总流程、应用过渡分支、补面回退链）。
  - 增补“关键函数索引表”（函数/文件/职责/调用关系）。
- 更新文档 [doc/过渡建模术语映射表.md](/C:/Users/FJC/Desktop/Blade_Design%202026032402/doc/过渡建模术语映射表.md)
  - 按当前实现更新术语定义与日志诊断口径。
  - 增补“术语到函数映射速查”与最小排查调用链图。

## 2026-04-02 过渡曲面补面缝合文档补齐
### 已完成
- 新增文档 [doc/过渡曲面补面缝合进展.md](/C:/Users/FJC/Desktop/Blade_Design%202026032402/doc/过渡曲面补面缝合进展.md)
  - 详细说明了默认补面模式与圆弧导引补面模式的运行逻辑、执行步骤与算法细节。
  - 梳理了 UI -> runtime -> 几何内核的调用链与关键函数。
  - 补充了导引线/λ截面“先显示、补面完成后清理”的展示策略。
  - 记录了圆弧导引补面的当前稳定性措施与回退机制。
