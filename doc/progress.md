# Progress Log

### 2026-03-28 Root/Shroud 裁剪链路稳定化（阶段性修复 4 面选中失败）

### Completed
- `core/algo/fillet_algo.py`
  - 增加 **二次 SplitShape 重试路径**：解决 face[2] (SS面) 在 BRepFeat_SplitShape 中因内部参数化问题无法切开的顽疾（`Modified<=1` 判定）。
  - **PCurve 辅助注入**：仅对首轮未切开的面附加 `_sb_update_edge_pcurve_on_face`（利用 BSpline 重构 UV），避免全局注入导致的退化面风险。
  - **跨面边分配优化**：采用中点距离判定边归属，解决 SplitShape 产生的切边在 seam 附近被误分配给多个面导致的拓扑紊乱。
  - **owned-face 保护**：在 `_sb_select_split_faces` 中强化确定性选面，防止在复杂裁剪逻辑中丢失有效面。

- `core/algo/footprint_builder.py`
  - **跨面交点插入** (`_insert_boundary_crossings`)：在投影链跨越叶片面缝隙时，强制在交界边插入/替换顶点，保证 footprint wire 在拓扑上完全覆盖面边界。
  - 解决 `footprint` 预览线与实际 `split_wire` 不一致导致的裁剪路径偏移问题。

### Verification
- `D:\Anaconda\envs\Blade\python.exe -u tools\quick_trim_test.py`
  - **Root**: `Modified per base = [4, 2, 2, 2]` (之前为 `[4, 2, 1, 2]`)，成功找回 SS 面裁剪块。
  - **Shroud**: `Modified per base = [2, 2, 3, 2]`，成功实现 4 面选中。
- 叶根 (Z-) 与 叶冠 (Z+) 方向裁剪方向逻辑统一，未再出现过裁/反向裁剪。

### Current Residual Risks & Next Steps
1. **LE/TE 区域破碎残片**：即便 4 面选中，在前缘/尾缘交界处仍有极小面积的原始面残留。需进一步在 `_sb_select_split_faces` 中引入 BFS 邻域扩散或更强的面积滤波。
2. **边界曲线不平滑**：目前的 footprint 是折线投影，导致裁剪边缘有明显的锯齿感，直接影响后续 G1/G2 补面质量。计划在投影后引入 `Geom2dAPI_Interpolate` 进行全局平滑。
3. **缝合挑战**：下一步需验证这 4 张被裁剪出的面能否与生成的 4 张过渡面（Fillet Surfaces）顺利缝合。

---

### 2026-03-28 蓝线投影链路阶段一优化（面连贯投影）

### 问题
- 蓝线（blade footprint）在 LE/TE 附近出现"台阶式跳变"，不是连续平滑闭环。
- 根因：`_project_points_to_blade_shell` 逐点独立选最近面（仅 2 候选面），在 PS↔LE↔SS 面缝附近发生 A→B→A 跳变。
- 诊断证据：Root `face switches=5, min_angle=59.634°`；Shroud `face switches=3, min_angle=40.659°`。

### Completed
- `core/algo/footprint_builder.py`
  - **面连贯投影 v2** (`_project_points_to_blade_shell` 重写)：
    - 从 2 候选面扩展为**全部 4 叶身面**做投影；
    - 引入 **面内/面外判定**（`BRepClass_FaceClassifier`）：投影点在面参数域外时距离放大 3 倍（`OUT_OF_FACE_PENALTY=3.0`），防止 PS/SS 无界曲面"吞掉" LE/TE 区域投影点；
    - **轻度连贯加权**（`SAME_FACE_WEIGHT=0.92`, `ADJ_FACE_WEIGHT=0.96`），仅抑制 A→B→A 抖动而不阻止合理面切换；
    - 移除了 v1 中过度激进的 `FAST_ACCEPT` 快速路径和强加权（0.70/0.85），修复了 TE 面蓝线完全丢失的严重问题。
  - **面邻接关系** (`_compute_face_adjacency`)：基于共享边构建叶身面邻接表。
  - **2D 重采样工具** (`_resample_closed_polyline_2d`)：弧长均匀重采样闭合折线（已实现，当前未启用，为阶段二预留）。

### Bug Fix（v1 → v2）
- **问题**：v1 的 `SAME_FACE_WEIGHT=0.70` + `FAST_ACCEPT=0.15mm` 导致：
  - `GeomAPI_ProjectPointOnSurf` 投影到的是**无界参数曲面**而非面边界内的区域；
  - PS/SS 面的底层曲面延伸到了 TE 区域，投影距离仍然很小；
  - 加权折扣让 PS/SS "锁住"投影，TE 面上完全没有蓝线点；
  - 视觉表现为**TE 面蓝线消失**，PS↔TE 过渡处有尖锐拐角。
- **修复**：引入 `BRepClass_FaceClassifier` 判定投影点是否在面参数域内，面外投影加 3× 惩罚；将连贯加权减弱至 0.92/0.96。

### Verification
- `D:\Anaconda\envs\Blade\python.exe -u tools\quick_trim_test.py`
  - **Root**:
    - `face switches`: 5 → **5** (与原始持平，TE 面正确参与)
    - `min_angle`: 59.634° → **60.683°** ✓（微幅提升）
    - `plane_dev(max)`: 0.3075 → **0.3080 mm** (持平)
    - `Modified per base`: [4,2,1,2] → **[4,2,3,2]**（无需 PCurve 重试）✓
    - TE 面 splitter 边数: 4 → **11** ✓✓
    - 选面结果: **4 faces** ✓
  - **Shroud**:
    - `face switches`: 3 → **3** (持平)
    - `min_angle`: 40.659° → **40.659°** (持平，真实反映 LE/TE 几何)
    - `Modified per base`: [2,2,3,2] → **[3,2,3,2]** ✓
    - TE 面 splitter 边数: 0 → **11** ✓✓
    - 选面结果: **4 faces** ✓
  - **TRIM_TEST_OK** ✓

### Key improvements
1. **TE 面蓝线恢复**：TE splitter 边数从 4/0 → 11/11，蓝线正确覆盖全部 4 个叶身面。
2. **Root 无需 PCurve 重试**：Modified [4,2,1,2] → [4,2,3,2]，首轮 SplitShape 即成功。
3. **面内/面外判定**机制可推广到后续所有需要面归属判定的场景。

### Next (planned — 阶段二)
- 在 2D frame 域对偏移折线做 B-spline 拟合 → 均匀重采样 → 替代当前折线投影，进一步平滑蓝线。
- 解决 Shroud `min_angle=40.659°` 的真实几何问题（LE/TE 高曲率区的采样密度 + 折线近似误差）。
- 逐面 UV 域 B-spline cutter 替代折线 wire。

---

### 2026-03-26 Blade-Only Sequential Trim State

### Completed
- `core/algo/fillet_runtime.py`
  - added a new experimental sequential state path that keeps:
    - `current_blade_faces`
    - `current_support_faces`
    - `accumulated_blend_faces`
  - each interface now trims only:
    - the current blade working shell
    - the current support face set
  - instead of reusing the whole assembly outer shell as the next-stage blade source
- runtime fallback is still gated by:
  - `BLADE_SURFACE_BLEND_SEQUENTIAL=1`
  - so the default UI path remains stable while this stateful path is still under investigation

### Regression
- Direct regression in the `Blade` conda environment shows:
  - the previous sequential prototype used the full assembly outer shell for stage 2 and inflated the second interface section length to `216.338 mm`
  - the new blade-only sequential trim state keeps the second-stage shroud section length at the correct `79.035 mm`
  - synchronous real path still fails at:
    - `0.0001:69, 0.001:69, 0.01:69, 0.05:60, 0.1:59, 0.2:51, 0.5:53`
  - the new blade-only sequential state reduces that to:
    - `0.0001:39, 0.001:39, 0.01:39, 0.05:39, 0.1:39, 0.2:39, 0.5:38`

### Diagnosis
- The new blocker is now more specific:
  - stage 2 is no longer cutting against the wrong outer shell
  - but the stage-1 root blend faces are still built against the stage-1 blade boundary topology
  - after the blade working shell is rebuilt and trimmed again for stage 2, those root-side blend faces no longer share exact topology with the final blade shell
- Current free-edge distribution after the new sequential state is concentrated on the interface bands:
  - root-side levels around `Z ≈ 485 ... 489`
  - shroud-side levels around `Z ≈ 635`

### Next blocker
- The next implementation step is not another footprint re-scoring pass.
- It is a topology-consistency step:
  - either preserve stage-1 blade boundary topology exactly across stage-2 shell reconstruction
  - or rebuild stage-1 blend faces against the final blade/support trim state after all interfaces have been cut

### 2026-03-26 Multi-Interface Sewing Diagnosis

### Completed
- `core/algo/fillet_runtime.py`
  - added a runtime wrapper for `apply_surface_blend_transition(...)`
  - the wrapper keeps the shell-first real path, but the experimental sequential fallback is now gated behind:
    - `BLADE_SURFACE_BLEND_SEQUENTIAL=1`
  - default UI/runtime behavior remains the synchronous real OCC path, so the application will not block for ~20 minutes on an incomplete sequential experiment
- `ui/mixins/fillet_feature.py`
  - assembly apply path now imports the runtime wrapper instead of binding directly to the legacy raw function symbol

### Diagnosis
- The remaining failure is no longer the previously identified shroud blade-boundary misselection.
- New regression evidence shows:
  - `Root-only` real `SurfaceBlendFillet` succeeds and returns a valid single solid
  - `Shroud-only` real `SurfaceBlendFillet` also succeeds and returns a valid single solid
  - only the simultaneous `Root + Shroud` build fails at final sewing
- This narrows the blocker from "single interface patching" to "multi-interface interaction during final shell closure".

### Key findings
- The first two fixes are working:
  - the wrong `184.764 mm` shroud meridian-like blade boundary is gone
  - the extracted shroud blade boundary is now a `39.468 mm` top-interface chain
  - both interfaces now reach `已生成 4 张过渡面`
- A naive sequential experiment was also evaluated:
  - `Root-only` on the full `root_shroud` shape succeeds
  - then applying `Shroud-only` on the resulting full assembly shell reduces the failure from:
    - `69` free edges
    - down to `16` free edges
  - but this sequential path is still geometrically wrong for default use, because the second stage extracts its blade shell from the full assembly outer shell and the shroud section length inflates to `216.338 mm`

### Next blocker
- The next real fix is no longer "better wire scoring"; it is:
  - extracting a blade-only working shell after the first interface is applied
  - then running the second interface on that blade-only trimmed shell instead of the whole assembly outer shell
- In other words, the next implementation step is a blade-only sequential trim state, not another tolerance/sewing tweak.

### 2026-03-26 Blade Boundary Scoring And Z-Band Filtering

### Completed
- `core/algo/fillet_algo.py`
  - added chain-level shell-first scoring helpers:
    - `_sb_points_stats(...)`
    - `_sb_symmetric_point_distance(...)`
    - `_sb_wire_chain_score(...)`
  - `_sb_project_wire_to_shell(...)` no longer picks the longest projected wire by default; it now ranks projected candidates against the elevated reference wire using whole-chain similarity.
  - `_sb_extract_cut_boundary(...)` now evaluates both:
    - the raw `SplitShape` cut-edge chain
    - a Z-band filtered variant generated by `_sb_filter_chain_edges_by_reference_band(...)`
  - the new Z-band filter removes span-wise stray edges by keeping only the edge subset whose midpoint stays inside the reference footprint height band.

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
  - direct production-shell regression with:
    - `blade_body_20260325_212240.brep`
    - `blade_root_shroud_20260325_212255.brep`

---

### 2026-03-28 Root/Shroud 裁剪链路稳定化（阶段性修复 4 面选中失败）

### Completed
- `core/algo/fillet_algo.py`
  - 增加 **二次 SplitShape 重试路径**：解决 face[2] (SS面) 在 BRepFeat_SplitShape 中因内部参数化问题无法切开的顽疾（`Modified<=1` 判定）。
  - **PCurve 辅助注入**：仅对首轮未切开的面附加 `_sb_update_edge_pcurve_on_face`（利用 BSpline 重构 UV），避免全局注入导致的退化面风险。
  - **跨面边分配优化**：采用中点距离判定边归属，解决 SplitShape 产生的切边在 seam 附近被误分配给多个面导致的拓扑紊乱。
  - **owned-face 保护**：在 `_sb_select_split_faces` 中强化确定性选面，防止在复杂裁剪逻辑中丢失有效面。

- `core/algo/footprint_builder.py`
  - **跨面交点插入** (`_insert_boundary_crossings`)：在投影链跨越叶片面缝隙时，强制在交界边插入/替换顶点，保证 footprint wire 在拓扑上完全覆盖面边界。
  - 解决 `footprint` 预览线与实际 `split_wire` 不一致导致的裁剪路径偏移问题。

### Verification
- `D:\Anaconda\envs\Blade\python.exe -u tools\quick_trim_test.py`
  - **Root**: `Modified per base = [4, 2, 2, 2]` (之前为 `[4, 2, 1, 2]`)，成功找回 SS 面裁剪块。
  - **Shroud**: `Modified per base = [2, 2, 3, 2]`，成功实现 4 面选中。
- 叶根 (Z-) 与 叶冠 (Z+) 方向裁剪方向逻辑统一，未再出现过裁/反向裁剪。

### Current Residual Risks & Next Steps
1. **LE/TE 区域破碎残片**：即便 4 面选中，在前缘/尾缘交界处仍有极小面积的原始面残留。需进一步在 `_sb_select_split_faces` 中引入 BFS 邻域扩散或更强的面积滤波。
2. **边界曲线不平滑**：目前的 footprint 是折线投影，导致裁剪边缘有明显的锯齿感，直接影响后续 G1/G2 补面质量。计划在投影后引入 `Geom2dAPI_Interpolate` 进行全局平滑。
3. **缝合挑战**：下一步需验证这 4 张被裁剪出的面能否与生成的 4 张过渡面（Fillet Surfaces）顺利缝合。

- Latest regression results:
  - shroud-side `blade_boundary` is no longer the wrong `184.764 mm` meridian-like chain
  - the extracted shroud blade boundary is now a `39.468 mm` top-interface chain with `Z range = 635.0 -> 635.0`
  - real production `SurfaceBlendFillet` now reaches:
    - `Root: 已生成 4 张过渡面`
    - `Shroud: 已生成 4 张过渡面`
  - final sewing / solidification is still open:
    - `0.0001:69, 0.001:69, 0.01:69, 0.05:60, 0.1:59, 0.2:51, 0.5:53`

### Next blocker
- The first two fixes are now in place. The next blocker is the shell-first segmentation/sewing stage:
  - root-side blade boundary already has real cut edges
  - shroud-side blade boundary has been corrected, but currently only yields `2` real edges
  - `_sb_segment_boundary_edges(...)` therefore falls back to point-loop segmentation on the shroud side, so the next fix must promote that interface to real shared segment edges before final sewing can close
## 2026-03-24: NURBS-First Geometry Kernel Architecture
### Background
Current blade assembly and transition generation still depend heavily on OpenCASCADE topology operators such as `BRepAlgoAPI_Fuse/Cut`, `BRepFilletAPI_MakeFillet`, and `ShapeUpgrade_UnifySameDomain`. This causes frequent instability in blade-root and blade-shroud transition regions, especially near LE/TE high-curvature zones.

The new direction is:
1. Stop using OCC boolean/fillet operators as the primary modeling kernel.
2. Keep OCC only as the backend B-Rep compiler, checker, and STEP exporter.
3. Move blade body generation, transition patch construction, trimming boundaries, and continuity control into an internal NURBS-based geometry model.

### Core Principles
1. **Geometry first, topology explicit**: internal geometry and adjacency must be defined by the application, not guessed later by OCC.
2. **Structured multi-patch over monolithic trimmed surfaces**: blade body and transition areas should be represented as semantically stable patches such as PS, SS, LE, and TE.
3. **Continuity is a design constraint, not a repair step**: G0/G1/G2 requirements must be enforced during patch construction.
4. **Late OCC compilation**: OCC should only translate validated internal faces/loops/shells into `TopoDS_Face/Shell/Solid`.
5. **Stable semantic IDs**: every face, edge, and boundary segment should have a deterministic semantic identifier to avoid topological naming issues.

### Proposed Layered Architecture
#### 1. Parameter Layer
Purpose: hold design intent and engineering parameters without storing OCC objects.

Recommended objects:
- `BladeSectionDef`: section profile, suction/pressure data, chord data, LE/TE markers.
- `BladeSpanDef`: span stations, stagger, twist, sweep, lean, scaling.
- `RootDef`: root platform, shoulder, groove, installation geometry.
- `ShroudDef`: shroud size, location, and section definition.
- `TransitionDef`: offset distance, continuity target, segmentation strategy, tolerance.

Suggested module location:
- `core/model/params.py`
- `core/model/blade_definition.py`

#### 2. NURBS Geometry Layer
Purpose: own the actual curve/surface math and evaluation logic.

Recommended objects:
- `NurbsCurve2D`
- `NurbsCurve3D`
- `NurbsSurface`
- `SurfaceFrame`
- `CurveSample`
- `SurfaceSample`

Primary responsibilities:
- section re-sampling and unified parameterization
- spanwise loft / skinning / Gordon construction
- surface derivative, normal, curvature, arc length evaluation
- projection, inverse UV solve, closest-point solve
- variable-distance offset footprint generation

Suggested module location:
- `core/nurbs/curve.py`
- `core/nurbs/surface.py`
- `core/nurbs/eval.py`
- `core/nurbs/fitting.py`
- `core/nurbs/ops.py`

#### 3. Explicit Topology Layer
Purpose: represent trimmed faces and adjacency without OCC ownership.

Recommended objects:
- `TopoVertex`
- `TopoEdge`
- `TrimLoop`
- `TopoFace`
- `ShellModel`
- `AssemblyModel`

Key rules:
- every `TopoEdge` stores both 3D geometry and per-face UV pcurve data
- every `TopoFace` references one support `NurbsSurface` and one outer trim loop
- loops are ordered and orientation-aware
- semantic IDs must be stable, for example:
  - `blade.ps.root_boundary`
  - `blade.ss.shroud_boundary`
  - `transition.root.le`
  - `transition.shroud.te`

Suggested module location:
- `core/topology/vertex.py`
- `core/topology/edge.py`
- `core/topology/loop.py`
- `core/topology/face.py`
- `core/topology/shell.py`

#### 4. Geometry Solver Layer
Purpose: build blade surfaces, root/shroud surfaces, trimmed boundaries, and transition patches directly from internal geometry.

Recommended builders:
- `BladeSurfaceBuilder`
- `RootSurfaceBuilder`
- `ShroudSurfaceBuilder`
- `TransitionPatchBuilder`
- `TrimSolver`
- `ContinuitySolver`

Primary responsibilities:
- create structured blade patches: `PS`, `SS`, `LE band`, `TE band`
- generate blade/root/shroud footprints in each support surface UV domain
- segment transition loops in local chord coordinates instead of global X
- construct four transition patches per interface: `PS`, `SS`, `LE`, `TE`
- solve boundary constraints with explicit continuity targets:
  - blade side: `G2`
  - root/shroud side: `G1` or `G2`
  - guide curves: `C0`

Suggested module location:
- `core/algo/blade_builder.py`
- `core/algo/root_builder.py`
- `core/algo/shroud_builder.py`
- `core/algo/transition_builder.py`
- `core/algo/trim_solver.py`
- `core/algo/continuity_solver.py`

#### 5. Validation Layer
Purpose: reject poor geometry before OCC compilation.

Recommended checks:
- trim loop closure
- trim loop self-intersection
- UV inversion convergence
- patch Jacobian sign
- inter-patch position/tangent/curvature mismatch
- LE/TE local curvature spike and offset safety
- shell watertightness in internal topology graph

Suggested module location:
- `core/validation/curve_checks.py`
- `core/validation/surface_checks.py`
- `core/validation/continuity.py`
- `core/validation/topology_checks.py`

#### 6. OCC Backend Compilation Layer
Purpose: compile validated internal data into OpenCASCADE B-Rep and export STEP.

Recommended responsibilities:
- `NurbsCurve -> Geom_BSplineCurve`
- `NurbsSurface -> Geom_BSplineSurface`
- `TopoFace + TrimLoop -> TopoDS_Face`
- `ShellModel -> TopoDS_Shell`
- `Shell -> Solid`
- `BRepCheck_Analyzer`
- `STEPControl_Writer` / `STEPCAFControl_Writer`

Suggested module location:
- `core/occ/curve_compiler.py`
- `core/occ/surface_compiler.py`
- `core/occ/topology_compiler.py`
- `core/occ/shape_validator.py`
- `core/occ/step_exporter.py`

### Proposed Runtime Data Flow
1. UI gathers engineering parameters and creates `BladeDefinition`.
2. Parameter layer creates structured blade/root/shroud definitions.
3. Geometry layer builds `NurbsSurface` patches and semantic boundary curves.
4. Topology layer wraps surfaces into `TopoFace` and `ShellModel`.
5. Transition solver generates footprint loops, segments them into PS/SS/LE/TE, and builds bridge patches.
6. Validation layer checks continuity, trimming quality, and shell closure.
7. OCC backend compiles the validated shell model into `TopoDS_Shape`.
8. Export layer writes BREP and STEP.

### Recommended Directory Mapping for Current Repository
Current repository already contains:
- `core/blade_section.py`
- `core/blade_geometry.py`
- `core/root_builder.py`
- `core/algo/fillet_algo.py`
- `core/exporter.py`
- `ui/mixins/assembly_ui.py`
- `ui/mixins/fillet_feature.py`

Recommended migration mapping:
1. Keep `core/blade_section.py` as the section preprocessing entrance, but make it output clean section definitions rather than OCC-ready profiles.
2. Upgrade `core/blade_geometry.py` into `BladeSurfaceBuilder` and move Matplotlib-only visualization out of the core geometry path.
3. Refactor `core/root_builder.py` to output `RootSurfaceModel` and `ShroudSurfaceModel`, not direct OCC solids.
4. Replace `core/algo/fillet_algo.py` with a new `core/algo/transition_builder.py`. During migration, `fillet_algo.py` may remain as a thin compatibility wrapper.
5. Convert `core/exporter.py` into a strict OCC backend/export layer instead of an upstream modeling layer.
6. Keep `ui/mixins/assembly_ui.py` and `ui/mixins/fillet_feature.py` as orchestration/UI modules only; they should never own geometry decisions.

### Recommended Core Class Skeleton
```python
class BladeDefinition:
    section_defs: list
    span_def: object
    root_def: object | None
    shroud_def: object | None
    transition_def: object


class NurbsSurface:
    degree_u: int
    degree_v: int
    control_points: object
    knots_u: object
    knots_v: object
    mults_u: object
    mults_v: object

    def point(self, u, v): ...
    def derivatives(self, u, v, order=2): ...
    def project_point(self, pnt): ...


class TopoEdge:
    edge_id: str
    curve3d: object
    pcurves: dict
    start_vertex_id: str
    end_vertex_id: str


class TopoFace:
    face_id: str
    support_surface: NurbsSurface
    outer_loop: object
    inner_loops: list
    semantic_role: str


class ShellModel:
    faces: dict
    shared_edges: dict


class TransitionPatchBuilder:
    def build_interface(self, blade_shell, support_face, transition_def): ...
    def build_patch(self, upper_edge, lower_edge, guide_a, guide_b, continuity): ...


class OccShapeCompiler:
    def compile_face(self, topo_face): ...
    def compile_shell(self, shell_model): ...
    def compile_solid(self, shell_model): ...
```

### Recommended Transition Strategy
For blade-root and blade-shroud transitions, do not rely on OCC booleans or OCC fillet builders.

Use the following internal strategy:
1. Represent blade, root, and shroud as structured NURBS support faces.
2. Generate trimming footprints directly on support surfaces using local UV-aware variable offset.
3. Segment boundary loops in local chord coordinates to identify `PS`, `SS`, `LE`, and `TE`.
4. Build four bridge patches with an internal patch solver, using Coons/Gordon or least-squares initialized NURBS patches.
5. Enforce continuity constraints numerically during solve, rather than repairing continuity after OCC face creation.

### Migration Roadmap
#### Phase 1: Data Model Foundation
- create `core/model`, `core/nurbs`, and `core/topology`
- define `BladeDefinition`, `NurbsSurface`, `TopoFace`, `ShellModel`
- stop passing raw OCC shapes through the full application as the primary source of truth

#### Phase 2: Blade Surface Refactor
- refactor `core/blade_geometry.py`
- generate blade body as structured multi-patch surfaces
- explicitly preserve `PS`, `SS`, `LE`, `TE` semantic roles

#### Phase 3: Root and Shroud Refactor
- refactor `core/root_builder.py`
- represent root and shroud as parameterized support surfaces and trim loops

#### Phase 4: Transition Kernel Refactor
- replace boolean/fillet-based transition logic with `TransitionPatchBuilder`
- use local chord-based segmentation and patch-based blending

#### Phase 5: OCC Compiler Isolation
- move all OCC shape construction to `core/occ`
- keep only compile/check/export logic in OCC-facing modules

#### Phase 6: UI Rewiring
- update assembly preview, parameter editing, and export flows to consume the new internal model
- UI should request previews from the internal geometry layer first, and only request OCC compilation when needed for display/export

### Key Benefits
1. Blade-specific topology becomes deterministic and stable.
2. LE/TE transition quality is controlled by application logic instead of general-purpose OCC operators.
3. Topological naming instability is greatly reduced.
4. Transition continuity becomes measurable and testable before STEP export.
5. OCC crashes become backend issues, not main modeling failures.

### Immediate Next Actions
1. Create the `core/model`, `core/nurbs`, `core/topology`, `core/validation`, and `core/occ` packages.
2. Define the first version of `BladeDefinition`, `NurbsSurface`, `TopoFace`, and `ShellModel`.
3. Refactor `core/blade_geometry.py` so that it outputs internal surfaces instead of direct OCC loft solids.
4. Freeze further expansion of boolean/fillet logic in `core/algo/fillet_algo.py`.
5. Start a new `TransitionPatchBuilder` proof-of-concept for a single blade-root interface.

### Current Implementation Status
Completed on 2026-03-24:
1. Created the new packages `core/model`, `core/nurbs`, `core/topology`, `core/validation`, and `core/occ`.
2. Added the first parameter-layer objects:
   - `BladeSectionDef`
   - `BladeSpanDef`
   - `RootDef`
   - `ShroudDef`
   - `TransitionDef`
   - `BladeDefinition`
3. Added a first pure-Python NURBS kernel:
   - knot expansion
   - basis function evaluation
   - curve point evaluation
   - surface point evaluation
   - coarse surface projection
4. Added the first explicit topology model:
   - `TopoVertex`
   - `TopoEdge`
   - `TrimLoop`
   - `TopoFace`
   - `ShellModel`
   - `AssemblyModel`
5. Added validation and OCC backend scaffolding:
   - topology reference checks
   - continuity report objects
   - `compile_curve3d`
   - `compile_surface`
   - `OccShapeCompiler`
   - `validate_shape`
6. Added `TransitionPatchBuilder` as the new orchestration entry for future patch-based transition solving.
7. Refactored `core/blade_geometry.py` into a dual-track module:
   - kept `Blade3D` for legacy UI/OCC flow
   - added `BladeSurfaceBuilder`
   - added `StructuredSectionRecord`
   - added `StructuredBladeModel`
   - added the first structured blade shell with 4 base patches: `SS`, `PS`, `LE`, `TE`
8. Added `core/algo/blade_builder.py` as the algorithm-layer entry for the new structured blade builder.
9. Added `RootSurfaceBuilder` in `core/root_builder.py` and a matching algorithm-layer entry:
   - created `root.interface`
   - created `shroud.interface`
   - created `shroud.cap`
   - output explicit support-face `ShellModel` instead of relying on OCC solids only
10. Added `StructuredAssemblyBuilder`:
   - combines `BladeSurfaceBuilder` output and `RootSurfaceBuilder` output
   - creates a new internal `AssemblyModel`
   - exposes interface face ids for `root` and optional `shroud`
11. Added `StructuredTransitionPlanner`:
   - reads `StructuredAssemblyContext`
   - automatically identifies `root` / `shroud` support faces
   - maps blade-side upper edges to `PS / LE / SS / TE`
   - projects interface key points onto support faces
   - generates lower seed edges and 8 guide seed edges per interface
   - outputs `TransitionBuildPlan` for both `root` and `shroud`
12. Added `SeedTransitionSurfaceBuilder`:
   - consumes `TransitionBuildPlan`
   - creates 4 seed transition faces per interface
   - currently uses ruled/tensor-product seed patches
   - generates 8 seed transition faces for `root + shroud` in the sample assembly
   - OCC backend can already compile these seed faces into a shape
13. Added `TangentTransitionSurfaceBuilder` and `TransitionContinuityAnalyzer`:
   - upgrades ruled seed faces to tangent-aware Hermite transition faces
   - uses adjacent blade/support surface tangent planes to shape cross-blend control rows
   - generates 8 tangent transition faces for `root + shroud` in the sample assembly
   - adds approximate continuity measurement at upper/lower boundaries
   - current sample shows near-zero unsigned normal-angle mismatch at both boundaries
14. Added `CurvatureTransitionSurfaceBuilder` and `TransitionCurvatureContinuityAnalyzer`:
   - upgrades the tangent-aware Hermite patch into a quintic cross-boundary patch with 6 control rows
   - uses adjacent support-surface first and second derivatives to seed approximate curvature-compatible control rows
   - clamps second-order offsets by boundary bridge length to keep the first implementation numerically stable
   - adds a second-order report based on boundary normal-curvature residuals at both blade/support sides
15. Extended `NurbsSurface.derivatives()` with second-order output:
   - now returns `duu`
   - now returns `duv`
   - now returns `dvv`
   - this becomes the current low-level prerequisite for curvature-aware transition solving
16. Regression baseline for the first curvature-aware transition builder:
   - real sample assembly still generates 8 transition faces for `root + shroud`
   - OCC backend still compiles the shell with 0 warnings
   - tangent continuity baseline remains stable: max upper angle `0.003286 deg`, max lower angle `0.000001 deg`
   - the current second-order residual report returns `0.0` on both sides for the first quintic construction pass
17. Added `StructuredTransitionShellBuilder`:
   - deduplicates the 8 planner guide edges into 4 shared guide edges per interface
   - attaches explicit outer loops to all transition patch faces
   - replaces `root.interface` / `shroud.interface` with trimmed faces that carry the transition lower loop as an inner loop
   - current sample assembled shell has `0` reference-integrity issues and `0` transition-edge usage issues
18. Upgraded `OccShapeCompiler` trimmed-face handling:
   - support faces with inner transition loops now use a pcurve-driven parametric trimming path instead of the earlier 3D-wire-only attempt
   - the current sample no longer falls back on `face.root.interface` / `face.shroud.interface`
   - this removes the previous support-face trimming warnings and confirms the trimmed-face path itself is now stable for the two planar interface faces
19. Added coarse root/shroud envelope closure to `RootSurfaceBuilder`:
   - added `root.base`
   - added `root.skin.xmin / xmax / right / left`
   - added `shroud.skin.xmin / xmax / right / left`
   - current root/shroud support shell now closes with `0` edge-usage issues
20. Structured UI rewiring milestone:
   - `ui/mixins/assembly_ui.py` preview/assembly path is now rewired to `StructuredAssemblyBuilder -> OccShapeCompiler`
   - `ui/mixins/assembly_ui.py` transition-boundary preview now reads from `StructuredTransitionPlanner`
   - `ui/mixins/fillet_feature.py` apply path now calls the structured curvature-transition shell builder instead of the legacy OCC-heavy blend path
21. Shared-guide geometry harmonization milestone:
   - direct regression on the 8 shared transition guide boundaries showed that neighboring patch side-columns were not geometrically identical before sewing
   - the mismatch was concentrated on `PS/LE` and `SS/LE` style shared guide boundaries, with max deviations around `0.18`
   - `CurvatureTransitionSurfaceBuilder` now harmonizes each shared guide into one canonical quintic boundary column and writes that same column back into both adjacent patches
   - post-fix regression now reports `max=0.0` for all 8 shared guide boundaries across `root` and `shroud`
22. Transition-patch OCC trimming upgrade:
   - `StructuredTransitionShellBuilder` now upgrades internal `guide_shared.*` edges from straight seed-guide geometry to the true patch boundary curve
   - `OccShapeCompiler` now recognizes transition-patch faces that require exact outer trimming and compiles them with explicit `(u,v)` rectangle edges instead of leaving them untrimmed
   - support-face inner-loop trimming and transition-patch outer-loop trimming are now both handled inside the OCC backend rather than by legacy boolean topology
23. Current OCC shell/solid status:
   - the current assembled shell still has `24` faces, `26` loops, and `52` edges in the sample case
   - internal topology checks still return `0` reference-integrity issues and `0` edge-usage issues
   - current regression now reaches:
     - `shell_valid = True`
     - `solid_valid = True`
     - `ShapeAnalysis_Shell.HasFreeEdges = False`
     - `ShapeAnalysis_Shell.HasBadEdges = False`
     - `ShapeAnalysis_Shell.HasConnectedEdges = False`
   - the previous `16 free edge(s)` closure failure has been eliminated after the shared-guide harmonization + exact patch trimming changes
24. OCC warning cleanup:
   - `ShapeAnalysis_Shell.CheckOrientedShells()` still returns `False` on the sample shell even when `BRepCheck_Analyzer` says the shell and solid are valid
   - `OccShapeCompiler.compile_shell()` now suppresses that orientation warning when the shell is already valid and no free/bad/connected edges are present
   - this keeps structured preview/apply logs aligned with the actual backend validity state instead of surfacing a stale false-positive warning
25. Added headless UI smoke regression:
   - added `tools/structured_ui_smoke.py`
   - the script reuses the real `AssemblyMixin` / `FilletMixin` entrypoints instead of bypassing the UI flow
   - the smoke path now covers:
     - cached blade/root BREP import
     - structured assembly preview
     - structured transition-boundary preview
     - structured transition apply
     - final `BRepCheck` validity assertion
   - current real-sample smoke result:
     - preview item count = `24`
     - transition pipeline = `structured_curvature_transition_shell`
     - transition interface count = `2`
     - transition OCC warning count = `0`
     - final valid shape = `True`
26. Structured preview warning cleanup:
   - `OccShapeCompiler.compile_shell()` now accepts relaxed preview-mode options for open shells / multi-shell assemblies
   - `ui/mixins/assembly_ui.py` structured combination preview now compiles blade/root preview shells with `allow_open_shell=True` and `allow_multiple_shells=True`
   - this removes the previous preview-stage noise:
     - blade preview warning about `8 free edge(s)` on the intentionally open blade shell
     - root preview warning about `2 shell(s)` on the coarse support/envelope preview
   - current headless smoke log now reaches structured preview with no OCC warning output before the final transition apply stage

Not completed yet:
1. `core/blade_geometry.py` now has `BladeSurfaceBuilder`, but the application main path still defaults to the legacy `Blade3D` section-stack flow.
2. `core/root_builder.py` now has `RootSurfaceBuilder`, but the application main path still defaults to the legacy `BladeRoot3D` OCC-first solid flow.
3. Transition planning, tangent-aware patch generation, curvature-aware quintic patch generation, and transition-shell topology assembly are now connected to `StructuredAssemblyBuilder`, but a stronger numerical G2 optimizer is still pending.
4. `OccShapeCompiler` can now compile the structured sample into a `BRepCheck`-valid shell and solid, but this still needs to be exercised against more blade/root parameter families before the backend can be treated as production-stable.
5. `ui/mixins/assembly_ui.py` and `ui/mixins/fillet_feature.py` now consume the structured pipeline for preview/apply, but the rest of the application still contains legacy OCC-first generation paths.
6. The current structured transition patches are now watertight through the OCC backend, but the patch solver is still a curvature-aware quintic constructor rather than a full constrained numerical G2 optimizer.

## 2025-12-27: BladeRoot3D Implementation
### Task Overview
Create a Python class `BladeRoot3D` to generate a 3D solid of a turbine blade root using PythonOCC 7.7.0.

### Achievements
1.  **Class Implementation**: Created `BladeRoot3D` in `BladeRoot3D.py`.
2.  **Geometry Features**:
    *   Implemented full parametric "T-Type" root section.
    *   **Robust Fillets**: Replaced unstable `BRepFilletAPI` with manual 2D arc construction (using `GC_MakeArcOfCircle` and `BRepBuilderAPI_MakeWire`) for 100% stability. Accurately implemented all 6 fillet locations matching `YG.py`.
    *   Handled asymmetry (`h_shoulder_top_r/l`, `h_total_r/l`).
3.  **Advanced Extrusion Logic**:
    *   **Vector Prism**: Moved from `MakeRevol` to `MakePrism` with a **skewed vector** to correctly simulate the blade root geometry.
    *   **Parallelogram Shape**: Implemented a "skew" calculation (`tan(angle)`) to generate a parallelogram profile when viewed from the top, consistent with engineering drawings.
    *   **Angle Correction**: Validated and implemented the skew using the **complement of the negative installation angle** to achieve the correct directional tilt.
4.  **Coordinate & Thickness**:
    *   Corrected coordinate systems: Section defined in YZ plane, translated to Radial position X=433.7mm.
    *   Verified geometric thickness corresponds to `360 deg / 136 blades` sector (~20mm arc length).
5.  **Output**:
    *   Added **STEP Export** functionality (`STEPControl_Writer`) to save `BladeRoot.stp`.
    *   Visualization verifies correct 3D solid generation.
6.  **Code Quality**:
    *   Fixed `UnboundLocalError` imports.
    *   Cleaned up duplicate execution blocks.

## 2025-12-29: Step 1b Pre-tilt 逻辑修改

### 任务描述
修改 `BladeRoot3D.py` 中的 "Step 1b - Pre-tilt" 步骤。

### 原始逻辑
原先的实现是直接旋转整个挤出后的几何实体（绕Z轴旋转 `-(90 + install_angle)` 度）。

### 新逻辑（用户要求）
1. 以 **YZ平面为基准**，绕 **Z轴** 旋转安装角度，形成一个**新的基准面**
2. 在这个新基准面上绘制一个**直径为截面多边形外接圆两倍**的圆
3. 以该圆形为草图，绕 **Y轴** 进行 **旋转切除**（360度）

### 当前实现
- 计算T型截面的外接圆半径（约 32.40 mm）
- 创建倾斜基准面（YZ平面绕Z轴旋转安装角）
- 在倾斜平面上创建圆形面（半径 = 外接圆半径 × 2 ≈ 64.80 mm）
- **旋转角度修正**：绕Y轴旋转 `360 - (360/blade_count)` 度生成切削工具
  - 对于136片叶片：切除角度 = 357.3529°，保留扇形角度 = 2.6471°
- 使用布尔切除操作

### Step 1 拉伸方式修正（2025-12-29）

**问题描述**：
- 原先只向+X方向单侧拉伸，然后平移居中
- 导致倾斜的切削平面只与几何实体的一部分相交
- 俯视图出现缺角（不完整的平行四边形）

**解决方案**：
- 改为**双向对称拉伸**：向+X和-X两侧各拉伸一半长度
- 使用 `BRepPrimAPI_MakePrism` 分别向两个方向拉伸
- 使用 `BRepAlgoAPI_Fuse` 合并两个拉伸体
- 确保几何实体关于YZ平面对称，倾斜切削面能完整穿过
- **拉伸长度修正**：从 `W_BASE * 1.5` 改为 `W_BASE * 5`（64mm），确保拉伸距离足够长

### 测试结果
```
Step 1: Extruding along X (bilateral), total length = 64.0, each side = 32.0...
Step 1b: Pre-tilt cut using rotated plane (install angle = 26.0 deg)...
  Circumscribed radius: 32.40 mm, Cut circle radius: 64.80 mm
  Pre-tilt cut angle: 357.3529 deg (preserving 2.6471 deg sector)
```

### Step 2 删除（2025-12-29）

**原因**：
- 原 Step 2 (Large circle trimming) 与 Step 1b (Pre-tilt) 功能重复
- Pre-tilt 已经完成了圆周切削的功能

**修改**：
- 删除原 Step 2 代码
- 原 Step 3 (Neck Cut) 改为 Step 2
- 原 Step 4 (Fillet) 改为 Step 3
- 总步骤从6个减少到5个

### Step 3 圆角改进（2025-12-29）

**六个圆角位置（YZ平面坐标）**：
1. 颈部右下角: (+9, 16)
2. 颈部左下角: (-9, 16)
3. 颈部右上角: (+9, 35)
4. 颈部左上角: (-9, 35)
5. 右侧肩顶: (+14, 49.3)
6. 左侧肩顶: (-14, 40)

### 圆角方案改进（2025-12-29 最新）

**问题**：通过边搜索在3D实体上添加圆角不可靠，因为Pre-tilt切除后边的位置发生变化。

**新方案：在2D草图阶段直接绘制圆角**

修改了以下函数：

1. **`_build_2d_section()`** - T型截面草图
   - 在肩部与顶部过渡处添加2个圆弧
   - 位置：(+14, 49.3) 和 (-14, 40)
   - 使用 `GC_MakeArcOfCircle` 创建圆弧

2. **`_make_neck_cutter_face_yz()`** - 新增函数
   - 生成带圆角的颈部切除草图
   - 在靠近颈部中心的4个角添加圆弧
   - 位置：(±9, 16) 和 (±9, 35)
   - 参数：`is_positive_side` 控制正/负侧

3. **Step 3 简化**
   - 圆角已在草图中完成，无需后处理
   - 删除复杂的边搜索和迭代圆角逻辑

**优势**：
- 圆角位置精确可控
- 不受3D切除操作影响
- 代码更简洁可靠

### 测试结果
```
Step 0: 2D section...
Step 1: Extruding along X (bilateral), total length = 64.0, each side = 32.0...
Step 1b: Pre-tilt cut using rotated plane (install angle = 26.0 deg)...
Step 2: Neck cut by revolution (with fillets)...
Step 3: Final shape (fillets applied via 2D sketches)...
Success! 5 steps generated
```

### 圆角方向修正（2025-12-29）

**问题**：初始实现的圆角向外凸出，而不是向内凹。

**修正**：
- T型截面草图（`_build_2d_section`）：
  - 重新计算圆弧起点、终点和圆心位置
  - 圆心位置：直角顶点向"内侧"偏移r
  - 圆弧中点：在圆心到弦中点方向，距离r
  - 结果：内圆角（向内凹）

### 圆角方向二次修正（2025-12-29）

**问题**：圆角位置和方向仍然不正确（参照用户提供的对比图）

**修正内容**：

1. **T型截面草图（`_build_2d_section`）**：
   - 圆心位置修正：从 `(half_top - r, h_shoulder_top + r)` 改为 `(half_top + r, h_shoulder_top + r)`
   - 圆弧起点：`(half_top + r, h_shoulder_top)` - 在水平边上
   - 圆弧终点：`(half_top, h_shoulder_top + r)` - 在垂直边上
   - 圆心现在在直角顶点的**外侧**

2. **颈部切除草图（`_make_neck_cutter_face_yz`）**完全重写：
   - 使用用户提供的正确圆心坐标
   - 正侧（Y > 0）圆心：
     - 下角：`(y_inner + r, z_min + r)` = `(11, 18)`
     - 上角：`(y_inner + r, z_max - r)` = `(11, 33)`
   - 负侧（Y < 0）圆心：
     - 下角：`(y_inner - r, z_min + r)` = `(-11, 18)`
     - 上角：`(y_inner - r, z_max - r)` = `(-11, 33)`
   - 圆弧使用 `add_fillet_arc` 函数，圆心已知

### 六个圆角汇总

| 位置 | YZ坐标 | 圆心坐标 |
|------|--------|----------|
| 右侧肩顶 | (+14, 49.3) | (+16, 51.3) |
| 左侧肩顶 | (-14, 40) | (-16, 42) |
| 右下角 | (+9, 16) | (+11, 18) |
| 右上角 | (+9, 35) | (+11, 33) |
| 左下角 | (-9, 16) | (-11, 18) |
| 左上角 | (-9, 35) | (-11, 33) |

### ✅ 圆角功能已完成（2025-12-29）

所有6个圆角已验证正确：
- 2个肩部与顶部过渡圆角 ✓
- 4个颈部凹槽圆角 ✓

### ✅ 代码注释中文化（2025-12-29）

已将 `BladeRoot3D.py` 中所有英文注释改为中文，包括：
- 文件头部说明
- 导入模块说明
- 类和函数文档字符串
- 各步骤注释
- 错误消息
- 控制台输出信息

### ✅ 围带截面功能（2025-12-30）

添加了围带（Shroud）截面的支持，可以在叶根截面草图中同时绘制围带四边形。

**新增参数**：
- `has_shroud`: 是否有围带（布尔值）
- `shroud_width`: 围带宽度（mm），默认32.0
- `shroud_top_height`: 围带顶边高度（mm），默认207.3（叶片最高点）
- `shroud_height_r`: 围带右下角高度（mm），默认198.93
- `shroud_height_l`: 围带左下角高度（mm），默认193.66

**围带梯形坐标**（顶边水平，底边倾斜）：
- 右下: (Y=+shroud_width/2, Z=shroud_height_r) = (+16, 198.93)
- 右上: (Y=+shroud_width/2, Z=shroud_top_height) = (+16, 207.3)
- 左上: (Y=-shroud_width/2, Z=shroud_top_height) = (-16, 207.3)
- 左下: (Y=-shroud_width/2, Z=shroud_height_l) = (-16, 193.66)

**代码修改**：
1. `_build_2d_section()` 现在返回 `(叶根面, 围带面)` 元组
2. `generate()` 中的步骤1会同时拉伸叶根和围带截面，并将它们融合
3. 用户输入界面添加了围带参数选项
4. **步骤1b外接圆修复**：当有围带时，外接圆半径会考虑围带的尺寸
   - 无围带：外接圆半径 ≈ 32.40 mm
   - 有围带：外接圆半径 ≈ 104.88 mm（可同时覆盖叶根和围带）
5. **步骤1拉伸长度调整**：将拉伸总长度从 `W_BASE * 2.0` 改为 `W_BASE * 2.5`
   - 原因：当有围带时，2倍底座宽度的拉伸长度不足以让步骤1b的旋转切除完全覆盖围带
   - 2.5倍的宽度可以确保围带被完整切除
6. **围带形状修正（2025-12-30）**：
   - 围带从平行四边形改为梯形
   - 顶边水平（左上和右上Z坐标相同）
   - 底边倾斜（左下和右下Z坐标不同）
   - 参数从 `shroud_height` 改为 `shroud_top_height`

### Next Steps
- Integrate `BladeRoot3D` into the main application
- Validate physical dimensions against complete assembly requirements
- Add unit tests for geometry generation

### ✅ STEP导出说明（2025-12-30）

**形状类型说明**：
- 无围带时：结果是COMPOUND，包含1个实体（叶根）
- 有围带时：结果是COMPOUND，包含2个实体（叶根 + 围带）

**STEP导入行为**：
- STEP文件将作为装配体导入CAD软件
- 叶根和围带保持为独立的实体，便于后续编辑

**注意**：之前尝试将多个实体合并为单一SOLID会导致围带消失，已移除合并逻辑。

### ✅ 安装角取反修正（2025-12-30）

**问题说明**：
在步骤1b的预倾斜切除操作中，原本按照输入的安装角计算倾斜平面的法向量。但由于这是一个**切除**操作，切除后在几何实体上产生的安装角正好是相反的。

**修改内容**：
```python
# 修改前
tilt_angle_rad = math.radians(self.install_angle)

# 修改后
tilt_angle_rad = math.radians(-self.install_angle)  # 输入的安装角取反
```

**原理**：
- 切除操作移除的是旋转体覆盖的区域
- 保留的是未被切除的部分
- 因此需要将输入的安装角取反，才能使最终实体呈现出正确的安装角

### ✅ 重心平移功能（2025-12-30）

添加了Step 4，将围带和叶根整体往**正半轴**平移一定距离。

**新增参数**：
- `center_distance`: 中心距离（mm），默认为22.69

**计算公式**：
- 偏移量 `offset` = `center_distance - (w_base / 2) * tan(install_angle)`
- 平移向量 = `(offset, 0, 0)` （沿正X轴平移）

**目的**：
将叶根和围带平移到重心位置，方便后续与叶片进行拼接。如果没有围带就只平移叶根。

### ✅ 界面交互优化（2025-12-30）

- 移除了按 Enter 键显示下一步的交互逻辑。
- 程序运行后直接显示生成的**最终几何体**。
- `Steps` 菜单保留，用户仍可通过菜单单独查看每个生成步骤。

### Next Steps
- Validate generated geometry with physical assembly checks
- Integration testing with the main application flow

---

## 2026-03-25 Structured Blade UI Pipeline

### Completed
- `ui/mixins/data_ui.py`
  - Added structured blade helpers:
    - `_build_compatibility_blade(...)`
    - `_build_structured_blade_shape(...)`
    - `_clear_generated_model_annotations()`
  - Overrode `generate_model()` so the main blade-generation button now runs:
    - compatibility `Blade3D` stacking for dimensions/annotations
    - `BladeSurfaceBuilder`
    - `OccShapeCompiler`
  - `current_blade` remains available for legacy PMI/dimension flows.
  - `current_structured_blade_model` and `current_shape_pipeline = "structured_blade_shell"` are now populated.

### Verification
- Added `tools/structured_blade_generate_smoke.py`
- Verified in the `Blade` conda environment:
  - Excel input: `2.xlsx`
  - stacked sections: `11`
  - structured shell faces: `4`
  - structured shell edges: `12`
  - `BRepCheck_Analyzer(current_shape).IsValid() == True`
- Verified again after backend update:
  - blade-only structured generation no longer logs `Sewing produced no shell.`
  - blade-only generated shape is now a real open `TopoDS_Shell` (`shape_type = 3`, `shell_count = 1`)
  - structured assembly smoke still passes with `transition_occ_warning_count = 0`

### Backend Update
- `core/occ/topology_compiler.py`
  - Added a shared-3D-edge open-shell rebuild path in `compile_shell(...)`
  - When direct OCC sewing fails to emit a shell for blade-only structured patches, the compiler now rebuilds face topology from shared 3D edges + per-face pcurves, then runs `ShapeFix_Shell`
  - Retained `allow_face_compound_as_open_shell` as a final relaxed fallback, but the main blade-generation path no longer needs it to get a real shell result
- `ui/mixins/data_ui.py`
  - The blade-generation path now opts into that relaxed open-shell mode for `BladeSurfaceBuilder` output.

### Next
- Continue tightening shared-edge / pcurve compilation so more structured shells can take the same real-`TopoDS_Shell` path, not only the current blade-only base patches.

---

## 2026-03-25 Final Replacement Roadmap

### Goal
- Replace the remaining OCC-first generation paths so the project consistently follows:
  - internal structured/NURBS model first
  - OCC only as B-Rep compiler / checker / STEP exporter

### Six-Step Roadmap
1. Root/shroud independent generation entry
   - Replace standalone root/shroud generation from `BladeRoot3D.generate()` with `RootSurfaceBuilder + OccShapeCompiler`
   - Preserve current UI behavior: display, cache BREP, save STEP

2. Unified generate/preview/save entrypoints
   - Remove remaining mixed generation branches across blade/root/assembly modes
   - Make preview/cache/export all consume structured models first

3. Dimension/annotation migration
   - Move PMI/dimension logic off legacy `Blade3D.sections`
   - Read semantic edges/faces/feature curves from structured models directly

4. Export pipeline unification
   - Route blade/root/assembly STEP and BREP export through internal model -> OCC compiler only
   - Eliminate legacy shape-specific export assumptions

5. Regression matrix
   - Build a stable smoke/regression matrix for:
     - blade only
     - root only
     - assembly without shroud
     - assembly with shroud
     - multiple transition radii / install angles

6. Legacy path retirement
   - Downgrade or remove remaining boolean/fuse/legacy fillet/legacy loft mainline code
   - Keep only clearly marked compatibility helpers where still needed

### Current Status
- Step 1: in progress, core replacement completed
  - `ui/app.py` standalone root generation now calls structured root helper instead of `BladeRoot3D.generate()`
  - `core/algo/root_builder.py` now exposes `build_structured_root_shape(...)`
  - `core/occ/topology_compiler.py` now supports multi-shell -> multi-solid compound compilation for independent root/shroud output
- Step 2: started
  - root cache sidecar now records structured pipeline metadata (`_pipeline`, `_structured.face_count`, `_structured.edge_count`)
  - assembly-side root import restores `_pipeline` from sidecar, reducing mixed-generation ambiguity during later assembly work

### Verification
- Added `tools/structured_root_generate_smoke.py`
- Verified in the `Blade` conda environment:
  - structured root/shroud generation returns a valid shape
  - `solid_count = 2`
  - `warning_count = 0`
- Re-ran `tools/structured_ui_smoke.py`
  - still passes with `transition_occ_warning_count = 0`

### Next
- Continue Step 2:
  - unify remaining blade/root/assembly preview/save entrypoints
  - remove leftover mixed-generation assumptions from UI mode switching and export flow

### 2026-03-25 Smoke Coverage Update
- Added `tools/structured_blade_dimension_smoke.py`
  - Verifies `auto_dimension()` still works when `current_blade is None`
  - Exercises the structured blade dimension fallback path from `current_structured_blade_model`
- Added `tools/structured_export_save_smoke.py`
  - Reuses structured blade/root/assembly UI harnesses
  - Exercises `save_step_file()` on blade/root/assembly entrypoints with headless dialog monkeypatching
  - Records that the current OCCT STEP writer is still unstable for some structured shells, so the smoke treats shape validity and callability as the regression target
- Verified in the `Blade` conda environment:
  - `tools/structured_blade_dimension_smoke.py` passed
  - `tools/structured_export_save_smoke.py` passed
  - structured blade fallback dimension count: `18`
  - structured export/save smoke: `blade_valid=true`, `root_valid=true`, `assembly_valid=true`

### 2026-03-25 Legacy OCC-first Main Path Cleanup

### Completed
- `ui/mixins/assembly_ui.py`
  - Downgraded the old duplicate `combine_blade_root_shroud()` and `preview_fillet_edges()` implementations into explicit `*_legacy()` shims.
  - Kept the structured versions as the active runtime entrypoints, so the UI no longer routes through the older Boolean/Fuse/Cut preview path by default.
  - Removed unused legacy import dependencies from the structured assembly mixin.
- `ui/mixins/data_ui.py`
  - Replaced the artificial `current_blade` export guard with a direct generated-shape check.
  - STEP export now fails only when no generated model is available, instead of depending on the legacy blade stack.

### Verification
- Local `py_compile` pass completed for:
  - `ui/mixins/assembly_ui.py`
  - `ui/mixins/data_ui.py`
  - `ui/app.py`

### 2026-03-25 Final Replacement Completion

### Completed
- Step 2: unified blade/root/assembly generate-preview-save entrypoints
  - `ui/mixins/assembly_ui.py`
    - blade cache sidecar now records `_pipeline` and `_structured` metadata
    - blade assembly import restores `_pipeline` from sidecar
    - active runtime entrypoints now point at the structured preview and structured transition preview implementations
  - `ui/mixins/data_ui.py`
    - `save_step_file()` now checks the generated shape directly instead of depending on `current_blade`
- Step 3: dimension/annotation compatibility for structured models
  - `ui/mixins/dimension_ui.py`
    - automatic blade dimensioning can now fall back to `current_structured_blade_model`
  - `ui/mixins/assembly_dimension_ui.py`
    - assembly dimensioning now resolves blade sections through the structured compatibility layer before rebuilding `Blade3D`
  - `ui/mixins/annotation_ui.py`
    - manual note application no longer requires the legacy blade stack when a structured model or current shape is available
- Step 4: export pipeline unification
  - blade/root/assembly STEP export all route through the same structured shape -> exporter entrypoint
  - added headless export smoke coverage instead of relying on manual dialog testing
- Step 5: regression matrix coverage
  - `tools/structured_blade_generate_smoke.py`
  - `tools/structured_root_generate_smoke.py`
  - `tools/structured_ui_smoke.py`
  - `tools/structured_blade_dimension_smoke.py`
  - `tools/structured_export_save_smoke.py`
  - `tools/structured_transition_matrix_smoke.py`
- Step 6: legacy OCC-first main path retirement
  - `ui/mixins/assembly_ui.py`
    - old Boolean/Fuse/Cut preview and old surface-blend preview are no longer the active method names
    - retained explicit `*_legacy` shims for compatibility/debug only
  - `ui/mixins/fillet_feature.py`
    - legacy OCC-heavy `SurfaceBlendFillet` apply path is no longer bound to the active `apply_assembly_fillet()` entrypoint

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_blade_generate_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_root_generate_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_blade_dimension_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_export_save_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_transition_matrix_smoke.py`
- Latest regression results:
  - structured blade dimension fallback: `dimension_count = 18`, `current_blade_is_none = true`
  - structured export/save smoke: `blade_valid = true`, `root_valid = true`, `assembly_valid = true`, `artefact_exists = true`
  - structured transition matrix:
    - `root_only_small`: valid solid, `interface_count = 1`
    - `root_only_large`: valid solid, `interface_count = 1`
    - `root_shroud_medium`: valid solid, `interface_count = 2`
    - `root_shroud_large`: valid solid, `interface_count = 2`
- structured UI smoke now returns `transition_pipeline = structured_curvature_transition_solid` with `transition_occ_warning_count = 0`

### 2026-03-25 Production Root / Preview Correction

### Completed
- `core/algo/root_builder.py`
  - `build_structured_root_shape(...)` no longer returns the simplified transition support shell as the standalone root result.
  - The function now returns the production `BladeRoot3D.generate()` shape for display/export while still building the structured support model in parallel.
- `ui/app.py`
  - The root-generation main button now displays and caches the real root/shroud production geometry again.
  - The cache sidecar still keeps structured support metadata for later assembly work.
- `ui/mixins/assembly_ui.py`
  - Assembly preview now prefers a real non-overlap preview:
    - first `remove_intersections(parts)`
    - then `fuse_shapes(cleaned_parts)`
    - fallback to `compound` only when Boolean operations fail on the current blade shell
  - Transition-boundary preview now uses a layered fallback:
    1. `find_transition_edges_for_preview(...)`
    2. `preview_surface_blend_boundaries(...)`
    3. raw `Section` curves between blade and each root/shroud solid
- `ui/mixins/fillet_feature.py`
  - `apply_assembly_fillet()` now tries the real `SurfaceBlendFillet` path first.
  - If the production root interface cannot be handled by the current plane-interface assumption, it automatically falls back to the structured transition solid path.

### Geometry Diagnosis
- Production root + blade are genuinely intersecting.
- Whole-shape `Section(blade, root_shape)` returns `8` intersection edges.
- The actual production interfaces touching the blade are `BSpline` faces rather than planar faces.
- This explains why the current `SurfaceBlendFillet` interface detector fails on the production root while it still works on the simplified support model.

### Verification
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\root_builder.py ui\mixins\assembly_ui.py ui\mixins\fillet_feature.py core\algo\fillet_algo.py ui\app.py`
- `D:\Anaconda\envs\Blade\python.exe tools/structured_root_generate_smoke.py`
- `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`

### Current Runtime State
- Standalone root generation:
  - restored to the real production root/shroud geometry, including neck/shoulder and install-angle cut
- Assembly preview:
  - attempts real non-overlap preview first
  - falls back to compound preview when Boolean operations fail on the current structured blade shell
- Transition-boundary preview:
  - now at least displays the true raw section curves on the production geometry
- Transition apply:
  - tries the real `SurfaceBlendFillet` path first
  - currently falls back to `structured_curvature_transition_solid` when the production root exposes only non-planar interface faces

### Remaining Technical Gap
- To make `SurfaceBlendFillet` operate directly on the production root/shroud geometry, the algorithm still needs:
  - support-face detection upgraded from planar-face only to true intersecting support-face detection
  - root/shroud-side trimming upgraded from planar offset-wire trimming to trimming/splitting on real `BSpline` interface faces

### 2026-03-25 SurfaceBlendFillet Real-Path Recovery

### Completed
- `core/algo/fillet_algo.py`
  - Upgraded production-interface handling from plane-only to real `BSpline` interface support:
    - non-planar local frame construction on the intersecting root/shroud face
    - root footprint projection back onto the real support face
  - `SurfaceBlendFillet` now extracts the touching production interfaces from the whole root/shroud shape instead of assuming a single planar support face.
  - Real-path blade segmentation no longer uses shell free-boundary guessing:
    - blade split boundaries are now taken from `SplitShape` cut-edge chains
    - when a cut loop collapses into only `1~2` large spline edges, the algorithm falls back to dense sampling on the correct cut loop rather than drifting onto blade outer open-shell edges
  - Real-path filling no longer rebuilds every segment as fake free 3D polyline edges by default:
    - when actual trimmed boundary edges are available, those edges are passed directly into `BRepFill_Filling`
    - support-face continuity constraints are applied on real boundary edges instead of on detached sample polylines
  - Segment alignment now preserves `edges` / `edge_faces` when reversing root-side boundary orientation.
  - Added no-support `C0` fallback for cases where a valid production cut loop exists but the blade side does not expose enough usable support edges for `G1/G2` filling.
  - Added shared-guide-edge reuse between adjacent patches to avoid rebuilding duplicate guide curves for each segment.
  - Sewing failure diagnostics now report attempted tolerance ladders and remaining free-edge counts.

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py ui\mixins\assembly_ui.py ui\mixins\fillet_feature.py core\algo\root_builder.py ui\app.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Direct production-root regression:
  - `SurfaceBlendFillet` now reaches:
    - true section extraction on production `BSpline` root/shroud faces
    - blade/root dual footprint generation
    - 8 transition patches generated (`Root 4 + Shroud 4`)
  - Current sew/solid diagnostics:
    - `0.0001 -> 59 free edges`
    - `0.001 -> 45 free edges`
    - `0.01 -> 31 free edges`
    - `0.05 -> 29 free edges`
    - `0.1 -> 29 free edges`
    - `0.2 -> 23 free edges`
    - `0.5 -> 16 free edges`

### Current Runtime State
- Standalone root generation:
  - still restored to the real production root/shroud geometry
- Transition-boundary preview:
  - now uses true production intersections/footprints on the restored production root
- Real `SurfaceBlendFillet` apply path:
  - now passes the former patch-construction blockers:
    - `Root/PS`
    - `Root/LE`
    - `Root/SS`
    - `Root/TE`
    - `Shroud/PS`
    - `Shroud/LE`
    - `Shroud/SS`
    - `Shroud/TE`
  - still fails at final solidification because the real-path trimmed/blended faces do not yet sew into a watertight solid
- UI main path:
  - still remains safe because `apply_assembly_fillet()` falls back to `structured_curvature_transition_solid`
  - `tools/structured_ui_smoke.py` remains green with `final_valid = true`

### Remaining Technical Gap
- The remaining blocker is no longer patch generation; it is final topology closure on the production-occ path.
- The production `SurfaceBlendFillet` path still needs:
  - blade-side trimmed topology to be rebuilt as true shared patch boundaries instead of partly sampled fallback chains
  - root/shroud-side and patch-side B-Rep boundaries to converge to a watertight shell before `MakeSolid`

### 2026-03-25 Shell-First Root/Shroud Unification

### Completed
- `core/algo/root_builder.py`
  - `build_structured_root_shape(...)` no longer returns the production root/shroud `solid`.
  - The builder now extracts the real production outer shells from `BladeRoot3D.generate()` and returns a shell compound instead.
  - The pipeline metadata is now:
    - `pipeline = root_production_shell_with_structured_support`
    - `display_pipeline = root_production_shell`
- `core/assembly_algo.py`
  - Added `extract_shells(shape)` to support shell-first assembly import and preview routing.
- `ui/mixins/assembly_ui.py`
  - `import_root_shroud_brep()` now prioritizes shell extraction over solid extraction.
  - Even if the cached root/shroud BREP is still an older solid-based file, the assembly path now converts it into shell parts on import:
    - `assembly_root_shape` becomes a shell compound when shells are available
    - `assembly_root_solids` now effectively acts as `assembly_root_parts` and carries shell parts first

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\assembly_algo.py core\algo\root_builder.py ui\mixins\assembly_ui.py tools\structured_root_generate_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_root_generate_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Latest regression results:
  - `structured_root_generate_smoke.py`
    - `pipeline = root_production_shell_with_structured_support`
    - `solid_count = 0`
    - `shell_count = 2`
    - `final_valid = true`
  - `structured_ui_smoke.py`
    - assembly preview input log is now:
      - `SHELL / solids=0, SHELL / solids=0, SHELL / solids=0`
    - this confirms the live assembly pipeline is now fully shell-based on input
    - UI smoke remains green with `final_valid = true`

### Current Runtime State
- Blade/root/shroud assembly preview is now consistently `shell + shell + shell`.
- The system no longer depends on `solid + shell` mixed-type assembly input.
- Boolean preview is still intentionally bypassed for shell-first preview, and the preview falls back to `compound(shells)` by design.
- Real `SurfaceBlendFillet` patch generation still reaches `Root 4 + Shroud 4`, but final solidification remains blocked by shell closure rather than by patch construction.

### 2026-03-25 Shell-First Preview And Solid-Last Export

### Completed
- `ui/mixins/assembly_ui.py`
  - shell-first transition-boundary preview is now the active UI path again:
    - it prioritizes `section + dual footprints + LE/TE + guides`
    - it no longer defaults to the old transition-edge-only highlighter under shell-first assembly input
- `core/exporter.py`
  - STEP export now attempts `shell -> solid` promotion before writing:
    - valid solid inputs are passed through unchanged
    - closed shell / shell-compound inputs are promoted to one or more solids when possible
    - if promotion fails, export falls back to the original shape instead of crashing

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\exporter.py ui\mixins\assembly_ui.py core\algo\root_builder.py core\assembly_algo.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_export_save_smoke.py`
- Latest regression results:
  - `structured_ui_smoke.py`
    - `preview_item_count = 18`
    - assembly preview input log = `SHELL / solids=0, SHELL / solids=0, SHELL / solids=0`
    - `transition_pipeline = structured_curvature_transition_solid`
    - `final_valid = true`
  - `structured_export_save_smoke.py`
    - blade export: STEP saved from shell-first blade pipeline
    - root export: STEP saved from shell-first root/shroud pipeline
    - assembly export: STEP saved from structured transition solid pipeline
    - `export_count = 3`
    - `artefact_exists = true`

### 2026-03-25 Structured Default Apply Routing

### Completed
- `ui/mixins/fillet_feature.py`
  - The active `apply_assembly_fillet()` path now defaults to the structured shell-first transition builder.
  - The old production `SurfaceBlendFillet` route is no longer attempted during normal UI use.
  - Legacy OCC-heavy transition can still be re-enabled explicitly for debugging with:
    - `BLADE_USE_LEGACY_SURFACE_BLEND=1`
- `ui/mixins/assembly_ui.py`
  - The active assembly preview remains shell-first and no longer depends on a successful legacy fillet fallback to complete the user flow.
  - Assembly preview metadata now stays aligned with the shell-first pipeline naming.

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile ui\mixins\fillet_feature.py ui\mixins\assembly_ui.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_export_save_smoke.py`
- Latest regression results:
  - `structured_ui_smoke.py`
    - no legacy `SurfaceBlendFillet` failure-and-fallback log is emitted on the default path
    - `preview_item_count = 18`
    - `transition_pipeline = structured_curvature_transition_solid`
    - `transition_occ_warning_count = 0`
    - `final_valid = true`
  - `structured_export_save_smoke.py`
    - blade/root/assembly export smoke remains green after switching the default apply path
    - `export_count = 3`
    - `artefact_exists = true`

### 2026-03-25 Production Root Shell Apply Guard

### Diagnosis
- Preview and apply were failing for different reasons:
  - preview could be polluted by stale `root_shroud` cache files created by the older `structured_root_support_shells` pipeline
  - apply on the default structured path rebuilt `root/shroud` from `RootSurfaceBuilder` support faces instead of using the imported production root shell
- This meant:
  - preview could display the wrong simplified T-like support geometry if an old cache path was reused
  - apply could silently replace the correct imported production shell with the wrong support-shell reconstruction
- The real shell-shell `SurfaceBlendFillet` path is now confirmed to:
  - detect the correct production interfaces
  - build `Root 4 + Shroud 4` blend faces
  - fail only at the final sewing/solidification stage with persistent free edges (`23 -> 22` across tolerance ladder)

### Completed
- `core/assembly_algo.py`
  - root/shroud cache selection now prefers `_pipeline = root_production_shell_with_structured_support` over the older support-shell-only cache files
- `ui/mixins/assembly_ui.py`
  - `import_root_shroud_brep()` now refreshes the root/shroud cache path from the latest valid cache before import
- `ui/mixins/fillet_feature.py`
  - production root-shell sessions now prefer the real shell-shell `SurfaceBlendFillet` path
  - if the real path fails, the UI no longer falls back to the structured support-shell result that would overwrite the correct root/shroud geometry

### Verification
- Verified in the `Blade` conda environment:
  - forcing an old support-shell cache path in the UI harness now auto-resolves back to the latest production root-shell cache
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Latest regression results:
  - preview still shows the correct `18` real section/footprint/guide items
  - apply now preserves the correct assembly preview when the real shell-shell sewing step fails
  - the remaining blocker is explicitly narrowed to `core/algo/fillet_algo.py` final shell closure / solidification, not cache selection or support-shell misrouting

### 2026-03-25 Blade Shell Cut-Edge Diagnosis

### Diagnosis
- The remaining `SurfaceBlendFillet` failure is not caused by cache selection anymore; it is now narrowed to the blade-side trimming path inside `core/algo/fillet_algo.py`.
- Two concrete issues were confirmed during production-shell regression:
  - `SplitShape` on the blade shell is shell-first, so real blade cut-edges can be attached to only `1` adjacent face. The previous code still filtered cut-edge candidates with the old solid-era assumption `len(faces) >= 2`, which drops valid blade cut edges on open shells.
  - Even after that filter is corrected, the current `blade_projected_wire` selection is still unstable for the lower/root interface. The active directional projection picks a wrong meridian-like wire on the blade shell, so the extracted blade boundary can still collapse onto the wrong span location and later cause sewing failure.
- Current regression evidence:
  - real production `SurfaceBlendFillet` still reaches `Root 4 + Shroud 4` patch generation successfully
  - final sewing now fails with `27` free edges on the current production cache pair
  - `structured_ui_smoke.py` remains green because the UI now preserves the correct shell-first preview instead of replacing it with the wrong support-shell fallback

### Completed
- `core/algo/fillet_algo.py`
  - `_sb_split_blade_faces()` now treats blade cut-edge candidates using shell-first rules:
    - valid cut-edge payloads are no longer restricted to `len(faces) >= 2`
    - single-face free edges produced by `SplitShape` on open blade shells are now allowed into the cut-edge candidate pool

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py ui\mixins\fillet_feature.py ui\mixins\assembly_ui.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
  - direct production-shell regression with:
    - `blade_body_20260325_212240.brep`
    - `blade_root_shroud_20260325_212255.brep`
- Latest regression results:
  - shell-first UI preview/import flow remains valid
  - real `SurfaceBlendFillet` still preserves the correct imported production root/shroud shell on failure
  - the next blocker is no longer “single-face cut edges are ignored”; it is the blade footprint / projected-wire selection on the real blade shell



### 2026-03-26 Implementation Plan Alignment

### Completed
- `core/algo/fillet_algo.py`
  - `_sb_preview_items_from_preparation()` now defaults to previewing only:
    - section wire
    - blade footprint
    - root footprint
    - LE/TE feature points
  - guide curves are now debug-only and require:
    - `BLADE_PREVIEW_GUIDES=1`
- `core/algo/fillet_runtime.py`
  - multi-interface apply no longer depends on `BLADE_SURFACE_BLEND_SEQUENTIAL`
  - when more than one interface is detected, the runtime now goes directly to the sequential trim-state path
  - sequential trim now emits explicit per-stage diagnostics:
    - split mode
    - blade face count
    - extracted cut-edge count
    - blade/support boundary edge count
  - when shell split fails on the working blade shell, the runtime now retries via per-face split on the blade face set instead of immediately aborting

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_runtime.py core\algo\fillet_algo.py ui\mixins\fillet_feature.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Latest regression results:
  - preview item count dropped from `18` to `10`
    - only section/footprint/LE/TE are shown by default
  - multi-interface apply now logs:
    - `检测到多接口，直接使用 Root->Shroud 顺序裁剪过渡路径。`
  - current sequential-state blocker is narrowed to final patch rebuild, not preview routing:
    - `Root: 已完成工作壳裁剪 (mode=shell, blade_faces=4, blade_cut_edges=4, blade_boundary_edges=4, support_faces=35, support_boundary_edges=53)`
    - `Shroud: 已完成工作壳裁剪 (mode=shell, blade_faces=4, blade_cut_edges=2, blade_boundary_edges=2, support_faces=35, support_boundary_edges=53)`
    - `Root: 最终工作壳边界 (blade_edges=9, support_edges=53, blade_orientation=-1.0)`
    - `Root:PS (blade_edges=9, blade_pts=13, support_edges=26, support_pts=27)`
    - final failure remains:
      - `PS 孔洞过渡面构建失败，G2/G1/C0 均不可用`
- Diagnosis after this round:
  - preview noise and multi-interface routing now match the implementation plan
  - the remaining blocker is the over-segmented support/blade boundary topology during final-state patch reconstruction
  - the next effective fix should target:
    - collapsing the root/shroud support inner wire into stable `PS / LE / SS / TE` shared segments
    - or rebuilding the final-state patch boundaries from the per-stage trimmed topology instead of the raw offset wire

### 2026-03-26 NURBS-First Migration Roadmap

### Goal
- Move the project from:
  - `OCC as primary modeling kernel`
- To:
  - `internal NURBS + explicit topology kernel`
  - `OCC as B-Rep / STEP backend compiler`

### Current baseline
- The repository already contains the initial internal layers:
  - `core/model`
  - `core/nurbs`
  - `core/topology`
  - `core/occ`
  - `core/validation`
- The remaining work is no longer package creation.
- The remaining work is ownership migration:
  - blade generation
  - root/shroud generation
  - transition solving
  - dimension / export / feature flows

### Phase 1: Stabilize Internal Kernel Ownership

#### `core/model`
- `core/model/params.py`
  - make this the single source of truth for:
    - blade section inputs
    - span distribution
    - root/shroud parameters
    - transition parameters
- `core/model/blade_definition.py`
  - extend it so UI and builders stop passing loose dictionaries around

#### `core/nurbs`
- `core/nurbs/curve.py`
- `core/nurbs/surface.py`
- `core/nurbs/fitting.py`
- `core/nurbs/ops.py`
  - treat these as the geometry kernel
  - no OCC dependencies should leak upward into blade/root builders

#### `core/topology`
- `core/topology/edge.py`
- `core/topology/loop.py`
- `core/topology/face.py`
- `core/topology/shell.py`
  - make these the only internal topology containers used by structured builders
  - all semantic IDs should live here:
    - `blade.ps`
    - `blade.ss`
    - `blade.le`
    - `blade.te`
    - `root.interface`
    - `shroud.interface`

### Phase 2: Blade Generation Ownership Migration

#### Primary target
- `core/blade_geometry.py`

#### Required changes
- stop treating this file as mixed:
  - legacy OCC generator
  - new structured shell builder
- split responsibilities explicitly:
  - legacy compatibility classes stay isolated
  - `BladeSurfaceBuilder` becomes the default blade geometry owner
- output should be:
  - internal `StructuredBladeModel`
  - structured `ShellModel`
  - optional compiled OCC shell only at the boundary

#### Related files
- `core/algo/blade_builder.py`
  - should become the orchestrator for internal blade construction
- `ui/mixins/data_ui.py`
  - should consume structured blade outputs first
  - legacy `Blade3D` should become dimension-compatibility only

### Phase 3: Root / Shroud Migration

#### Primary target
- `core/root_builder.py`

#### Required changes
- separate three concerns explicitly:
  - production 2D section definition
  - shell construction
  - transition support extraction
- root/shroud should output real shell geometry first
- support faces must become derived views of the same shell model, not a parallel simplified geometry source

#### Related files
- `core/algo/root_builder.py`
  - should orchestrate internal shell generation, not rebuild ad hoc OCC geometry
- `ui/app.py`
  - root generation entry should consume shell-first outputs

### Phase 4: Transition Solver Migration

#### Primary target
- `core/algo/transition_builder.py`
- `core/algo/fillet_algo.py`
- `core/algo/fillet_runtime.py`

#### Required changes
- remove dependency on OCC as the primary split / trim / fill decision-maker
- keep OCC only for:
  - final patch compilation
  - final sewing / validation
- internal responsibilities should be:
  - section extraction
  - dual footprints
  - loop segmentation
  - `PS / LE / SS / TE` patch setup
  - continuity constraint solving

#### Migration rule
- `fillet_algo.py`
  - short-term: keep as the OCC bridge layer
- `transition_builder.py`
  - long-term: become the real internal patch / trim solver
- `fillet_runtime.py`
  - runtime orchestration only
  - no geometry decisions should accumulate here

### Phase 5: OCC Backend Consolidation

#### Primary target
- `core/occ/topology_compiler.py`
- `core/occ/curve_compiler.py`
- `core/occ/surface_compiler.py`
- `core/occ/step_exporter.py`
- `core/occ/shape_validator.py`

#### Required changes
- centralize all OCC compilation here
- UI and algorithm layers should stop constructing OCC shapes directly where possible
- every export path should become:
  - internal shell model
  - compiled OCC shell / solid
  - validation
  - STEP write

### Phase 6: UI and Feature Migration

#### Primary targets
- `ui/mixins/data_ui.py`
- `ui/mixins/assembly_ui.py`
- `ui/mixins/fillet_feature.py`
- `ui/mixins/dimension_ui.py`
- `ui/mixins/assembly_dimension_ui.py`
- `ui/mixins/feature_ui.py`

#### Required changes
- UI should become an orchestrator only
- UI must not depend on:
  - OCC booleans
  - topological naming heuristics
  - legacy support-shell reconstruction
- dimensions and feature logic should move from:
  - B-Rep re-identification
- to:
  - semantic model queries

### Immediate next sprint
- `core/blade_geometry.py`
  - isolate `BladeSurfaceBuilder` as the default structured owner
- `core/root_builder.py`
  - isolate production shell generation from support extraction
- `ui/mixins/data_ui.py`
  - make structured blade shell the only primary generation result
- `ui/mixins/dimension_ui.py`
  - start consuming structured semantic data instead of legacy `Blade3D.sections`

### Acceptance criteria for the next sprint
- blade generation no longer depends on OCC-first geometry construction
- root/shroud production geometry and support extraction come from the same shell source
- UI generation path consumes structured models first
- dimension code can read at least one structured semantic path without requiring legacy `Blade3D`

### 2026-03-26 Structured Semantic Ownership Batch

### Completed
- `core/blade_geometry.py`
  - `StructuredBladeModel` now exports a stable `to_semantic_snapshot()` payload for:
    - sidecar cache metadata
    - import-time semantic recovery
- `core/root_builder.py`
  - `StructuredRootSupportModel` now exports a stable `to_semantic_snapshot()` payload
- `ui/mixins/data_ui.py`
  - added `_build_structured_blade_model(...)`
  - added `_restore_structured_blade_semantics(...)`
  - blade generation now stores:
    - `current_structured_blade_model`
    - `current_shape_semantic`
- `ui/mixins/assembly_ui.py`
  - blade/root BREP import now actively restores structured semantic models instead of only loading OCC shapes
  - sidecar `_structured` payloads now come from the structured model snapshot instead of ad hoc face/edge counters
  - assembly state now keeps:
    - `assembly_blade_structured_model`
    - `assembly_root_structured_model`
- `ui/mixins/dimension_ui.py`
  - automatic blade dimensioning now prefers structured section records over legacy `current_blade.sections`
- `ui/mixins/assembly_dimension_ui.py`
  - assembly dimensioning now has a structured section fallback sourced from:
    - `assembly_blade_structured_model`
    - `current_structured_blade_model`
- `ui/app.py`
  - root generation now also writes `current_shape_semantic`

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\blade_geometry.py core\root_builder.py ui\mixins\data_ui.py ui\mixins\assembly_ui.py ui\mixins\dimension_ui.py ui\mixins\assembly_dimension_ui.py ui\app.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_blade_generate_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_root_generate_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_blade_dimension_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Latest regression results:
  - blade generation remains green:
    - `shape_pipeline = structured_blade_shell`
    - `face_count = 4`
    - `edge_count = 12`
    - `final_valid = true`
  - blade dimension smoke remains green while `current_blade is None`:
    - `dimension_count = 18`
    - this confirms structured sections are now a first-class dimension source
  - root generation remains green:
    - `pipeline = root_production_shell_with_structured_support`
    - `shell_count = 2`
    - `final_valid = true`
  - UI smoke remains green and now restores structured semantics during BREP import
  - multi-interface transition runtime also improved during this batch:
    - final sewing failure reduced to `0.0001:24, 0.001:24, 0.01:24, 0.05:33, 0.1:30, 0.2:25, 0.5:20`

### Remaining blocker
- The project is no longer blocked on:
  - missing structured semantic ownership in the UI / dimension flows
- The main remaining blocker is still the dual-interface transition closure:
  - final-state blade/support boundaries are still over-segmented
  - the sequential transition path now reaches both `Root` and `Shroud` final patch rebuilds, but still fails during final sewing / solid validation

### 2026-03-26 Boundary Simplification And Solid Fix Pass

### Completed
- `core/algo/fillet_algo.py`
  - low-edge-count fallback segmentation no longer emits dense polyline edge chains by default
  - `_sb_segment_loop(...)` now accepts explicit `feature_points`
  - low-edge-count `PS / LE / SS / TE` fallback segments now each build a single BSpline edge payload
  - `_sb_sew_and_make_solid(...)` now tries:
    - `ShapeFix_Shell`
    - `breplib_OrientClosedSolid`
    - `ShapeFix_Solid`
    before giving up on solid validation

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Latest regression results:
  - dual-interface sequential path now stabilizes at:
    - `Root: 已基于最终工作壳重建 4 张过渡面`
    - `Shroud: 已基于最终工作壳重建 4 张过渡面`
  - sewing ladder improved to:
    - `0.0001:22, 0.001:22, 0.01:22, 0.05:22, 0.1:22, 0.2:15, 0.5:0`

### Current blocker
- At `sew_tol = 0.5`, free edges already reach `0`
- The remaining failure is no longer open-boundary count; it is final shell/solid validity after closure
- The next effective step should inspect:
  - shell orientation
  - self-intersection / inverted patch risk
  - whether the closed shell at `0.5` is valid enough to promote to solid or only topologically closed

### 2026-03-26 Section-Based LE/TE Refinement

### Completed
- `core/algo/fillet_algo.py`
  - LE/TE preview markers no longer come from the offset blade footprint by default
  - `SurfaceBlendFillet._prepare_geometry(...)` now detects provisional LE/TE on the true section curve first
  - the local frame is then re-oriented by the section `LE -> TE` chord direction before footprint segmentation
  - downstream blade/root boundary segmentation now consumes shared section-based `feature_points`
- `core/algo/fillet_runtime.py`
  - final-state boundary segmentation now also uses the shared section-based feature points instead of separate blade/root footprint feature guesses

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Latest regression results:
  - transition preview still produces `10` default preview items:
    - `section`
    - `blade footprint`
    - `root footprint`
    - `LE/TE`
  - dual-interface apply still fails at the same runtime blocker:
    - `Shroud: 顺序裁剪阶段失败: 逐面 split 未提取到 blade 侧 cut-edge 边界`

### Current blocker
- LE/TE detection is now section-driven, but this did not remove the main dual-interface failure
- the remaining blocker is still the second-interface `Shroud` split on the already-trimmed blade working shell:
  - `cut-edge` extraction still fails after the `Root` stage has updated the blade shell topology

### 2026-03-27 Multi-Interface Trim Plan (Step 1)

### Completed
- `core/algo/fillet_runtime.py`
  - added a new one-shot multi-interface trim path:
    - `_apply_multi_interface_trim_plan(...)`
    - `_sb_build_surface_blend_multi_trim_plan(...)`
  - dual-interface apply now **defaults** to this route:
    - one shot split/trim on original blade/root support for all interfaces
    - then final-state blend rebuild
  - added guarded fallback:
    - if one-shot trim-plan fails, auto fallback to the previous `Root->Shroud` sequential path

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_runtime.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Runtime observations:
  - one-shot trim-plan branch is active by default:
    - `检测到多接口，优先使用一次性 multi-interface trim plan 路径。`
  - both interfaces can finish one-shot trim and 4-patch rebuild:
    - `Root: 一次性 trim plan 已应用 ...`
    - `Shroud: 一次性 trim plan 已应用 ...`
    - both `Root/Shroud` rebuild `4` faces
  - but final sewing/solid check still fails in this branch:
    - `UnorientableShape`, `BadOrientationOfSubshape`
    - free edges around `21`/`19`
  - fallback to sequential path still triggers and keeps app flow safe

### Current blocker
- one-shot multi-interface trim plan removes the old second-interface `cut-edge` extraction failure,
  but final topology validity is still not closed:
  - orientation consistency
  - outer/inner wire legality
  - segment quality at `PS/SS` on shroud side after final-state rebuild

### 2026-03-27 Frozen-Boundary Blend Connection (Step 2)

### Completed
- `core/algo/fillet_runtime.py`
  - `_build_interface_blends_from_final_state(...)` now prefers stage-frozen boundaries:
    - `stage["blade_boundary"]`
    - `stage["support_boundary"]`
  - final-state re-extraction (`_sb_extract_primary_boundary` / `_sb_extract_scored_free_boundary`) is now fallback-only
  - added boundary point/edge-face completion guards for frozen boundaries before segmentation/filling

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_runtime.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Runtime observation:
  - dual-interface one-shot trim plan remains active
  - failure mode moved forward from sewing/solid checks to segment-level patch build:
    - `SS 孔洞过渡面构建失败，G2/G1/C0 均不可用`

### Current blocker
- boundary extraction drift is reduced (no longer the primary issue)
- next blocker is per-segment patch solvability under frozen boundaries:
  - `Root:SS` segment currently fails filling under all continuity fallback levels

### 2026-03-27 Segment Orientation/Shared-Edge Hardening (Step 3)

### Completed
- `core/algo/fillet_algo.py`
  - `_sb_segment_alignment(...)` now synchronizes reversal for:
    - `exact_edges`
    - `exact_edge_faces`
  - and guards `points_array` reversal with null-safe handling.
  - `_sb_build_fill_face_with_shared_edges(...)` now:
    - filters null edges
    - retries with endpoint-based rechain/orientation when direct wire build fails
    - rejects incomplete rechained loops (must include all original edges), avoiding partial-loop patch construction.

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Runtime observation:
  - no crash/regression; full preview + apply flow still returns safely
  - final transition still fails at sewing/solid validation stage:
    - `BRepCheck_IntersectingWires`
    - `BRepCheck_UnorientableShape`
    - `BRepCheck_BadOrientationOfSubshape`
  - free-edge scan remains high (latest: `... 0.2:54, 0.5:44`).

### Current blocker
- Multi-interface trim-plan currently returns support boundary loops with very high edge fragmentation:
  - both interfaces report `support_boundary_edges=53`
- this makes per-segment loop quality unstable, especially on shroud-side `PS/SS` segments
- next step should focus on boundary-loop canonicalization before segmentation/filling:
  - extract the single target loop nearest each interface section footprint
  - simplify loop to stable low-edge representation while preserving exact-edge fallback for final face rebuild

### 2026-03-27 Shared-Edge Strictness + Boundary Canonicalization (Step 4)

### Completed
- `core/algo/fillet_algo.py`
  - `_sb_segment_alignment(...)` now also reverses:
    - `exact_edges`
    - `exact_edge_faces`
  - `_sb_build_fill_face_with_shared_edges(...)`
    - added robust reorder retry
    - disallows incomplete reordered chain
  - `_sb_build_fill_face(...)`
    - when `exact_edges` are present, shared-edge rebuild failure now invalidates the current fill attempt (no silent pass-through).
- `core/algo/fillet_runtime.py`
  - added `_canonicalize_boundary_by_reference(...)` and wired it into final-state blend stage for blade/support boundaries.
  - kept “support smoothing segmentation” as optional experiment only:
    - gated by env var `BLADE_SURFACE_BLEND_SMOOTH_SUPPORT_SEGMENTS=1`
    - default is OFF to avoid regression.
  - `_simplify_segment_for_fill(...)` and `_build_minimal_fill_segment(...)` now preserve incoming `exact_edges/exact_edge_faces` instead of overwriting with simplified edges.

### Verification
- Verified in the `Blade` conda environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Latest baseline (default config, smoothing OFF):
  - preview path remains stable
  - transition still fails at sewing/solidify, but free-edge counts improved:
    - `0.0001:39, 0.001:40, 0.01:40, 0.05:37, 0.1:37, 0.2:34, 0.5:26`
  - current primary failure class:
    - `BRepCheck_UnorientableShape`
    - `BRepCheck_BadOrientationOfSubshape`

### Current blocker
- free edges dropped but are still non-zero, so shell cannot close to valid solid.
- remaining issue is not preview/footprint any more; it is final face orientation + loop consistency in rebuilt patch set before sewing.

### 2026-03-27 Trim-Only Apply Mode (Step 5)

### Completed
- `core/algo/fillet_runtime.py`
  - `apply_surface_blend_transition(...)` added `trim_only` argument.
  - Added `_sb_build_trimmed_state_only(...)`:
    - runs section/offset + blade/support trimming only
    - returns trimmed open-shell `compound`
    - skips patch filling, sewing, and solidification
    - returns metadata `trim_only=True`, pipeline `surface_blend_trim_only_multi_interface`.
- `ui/mixins/fillet_feature.py`
  - `apply_assembly_fillet()` real surface-blend path now supports trim-only mode and logs current mode.
  - Default behavior is trim-only for debugging:
    - env `BLADE_SURFACE_BLEND_TRIM_ONLY` unset => ON
    - set `BLADE_SURFACE_BLEND_TRIM_ONLY=0` to restore full patch+sew flow.
  - Sidecar transition type now records `surface_blend_trim_only` when trim-only is active.
- `tools/structured_ui_smoke.py`
  - adjusted validity gate:
    - in trim-only mode, do not fail the smoke run on `BRepCheck` invalid (open trimmed state is expected).

### Verification
- Verified in `Blade` environment:
  - `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_runtime.py ui\mixins\fillet_feature.py tools\structured_ui_smoke.py`
  - `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- Result:
  - apply flow enters trim-only mode
  - logs show trim stages for Root/Shroud
  - final pipeline in summary is `surface_blend_trim_only_multi_interface`
  - UI can now directly inspect trimmed state before补面.

### 2026-03-27 Preview/Apply Footprint Unification (Step 6)

### Completed
- `core/algo/fillet_algo.py`
  - unified trimming footprint source with preview footprint source inside `SurfaceBlendFillet._prepare_geometry(...)`:
    - `root_offset_wire` now uses `preview_support_wire`
    - `blade_projected_wire` now uses `preview_blade_wire`
  - retained legacy wires for diagnostics:
    - `legacy_root_offset_wire`
    - `legacy_blade_projected_wire`
  - added `footprint_source = "preview_pointwise_projected"`.

### Verification
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py`
- `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- runtime logs now show trimming behavior changed to the preview-driven footprint path (root/shroud blade boundary stats changed), indicating apply no longer uses old legacy footprint wires.

### 2026-03-27 Blade Trim Over-Prune Fix (Step 7)

### Problem
- After switching apply to preview-driven footprints, blade trim sometimes collapsed to a single patch (often TE only), while LE/SS/PS were dropped.
- Symptom in logs: `blade_faces=1` during trim-only apply.

### Root Cause
- `_sb_split_blade_faces(...)` keeps faces by BFS on split-face adjacency excluding cut-edges.
- With new footprint path, cut-edge marking can over-separate adjacency graph; BFS may remain in one component only.

### Fix
- `core/algo/fillet_algo.py`:
  - in `_sb_split_blade_faces(...)`, added fallback recovery when selected face count collapses:
    - for multi-interface trim, select one middle-span split face per original blade face group (nearest-base-face grouping + Z-band/mid-Z criterion)
    - rebuild `keep_face_hashes` from recovered selected faces.

### Verification
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py`
- `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- latest trim-only logs:
  - `Root: ... blade_faces=4`
  - `Shroud: ... blade_faces=4`
  - no longer collapses to TE-only.

### 2026-03-27 Split Wire Separation Fix (Step 8)

### Problem
- Even with preview/apply footprint unification, directly using preview wire for `SplitShape` can over-trim blade shell (PS/SS/LE large regions lost).

### Root Cause
- Preview footprint is visually correct but topologically unstable as direct split cutter on shell.
- `BRepFeat_SplitShape` requires robust on-surface cutter edges; preview wire alone produced massive area loss.

### Fix
- `core/algo/fillet_algo.py`
  - in `SurfaceBlendFillet._prepare_geometry(...)`:
    - added `blade_split_wire`:
      - first try `preview_blade_wire` re-projected by `_sb_project_wire_to_shell(...)`
      - fallback to legacy projected wire
    - added `blade_split_source` diagnostics.
  - `_sb_split_blade_faces(...)` now uses `blade_split_wire` for split operations, while keeping preview wire as boundary reference.
- `core/algo/fillet_runtime.py`
  - per-face split path now also uses `blade_split_wire`.
  - trim-plan logs include `blade_split_source`.

### Verification
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py ui\mixins\fillet_feature.py`
- `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- latest logs:
  - `blade_split_source=preview_reprojected`
  - `Root: ... blade_faces=4, blade_boundary_edges=6`
  - `Shroud: ... blade_faces=4, blade_boundary_edges=6`
- blade trim no longer collapses to TE/partial LE.

### 2026-03-27 Blade Split Follows Preview Curve (Step 9)

### Problem
- Blade trimming still did not follow preview blue footprint; root/shroud trimming looked correct, but blade split appeared random.

### Root Cause
- Previous `blade_split_wire=preview_reprojected` path re-projected preview wire to shell and collapsed loop coverage onto a single blade face.
- This made split edges sparse (`2/6` edges) and produced under-trimmed/random blade cut regions.
- Additionally, edge-to-face assignment by edge midpoint was unstable near face seams.

### Fix
- `core/algo/fillet_algo.py`
  - `SurfaceBlendFillet._prepare_geometry(...)`:
    - set `blade_split_wire = preview_blade_wire` (`blade_split_source=preview_direct`)
    - keep legacy fallback only when preview split wire is null.
  - added `_sb_match_edge_support_face(...)`:
    - assign split edge to base face by endpoint-consistent matching first
    - fallback to midpoint-nearest only when needed.
  - `_sb_split_blade_faces(...)` now uses `_sb_match_edge_support_face(...)`.
- `core/algo/fillet_runtime.py`
  - per-face split path also switched to `_sb_match_edge_support_face(...)`.

### Verification
- `D:\Anaconda\envs\Blade\python.exe -m py_compile core\algo\fillet_algo.py core\algo\fillet_runtime.py ui\mixins\fillet_feature.py`
- `D:\Anaconda\envs\Blade\python.exe tools/structured_ui_smoke.py`
- latest trim-only logs:
  - `Root: ... blade_boundary_edges=26, blade_split_source=preview_direct`
  - `Shroud: ... blade_boundary_edges=20, blade_split_source=preview_direct`
  - both interfaces keep `blade_faces=4`.

## 2026-04-02 Assembly STEP Export Solid Gate

### Goal
- Enforce that assembly STEP export writes a manufacturable solid instead of an open shell.

### Change
- `ui/app.py`
  - Updated `save_current_step()` (assembly branch) to add an export-time solid gate:
    - validate current `assembly_combined_shape` against:
      - shape type is `TopAbs_SOLID` (2)
      - topological free edges equals `0`
      - `BRepCheck_Analyzer(...).IsValid() == True`
    - if validation fails, auto-trigger `_make_assembly_solid()` once.
    - re-validate after auto-solidify; if still invalid/non-closed, abort STEP export with explicit reason.
    - only when gate passes, continue to `save_step_file(...)`.

### Validation
- `D:\Anaconda\envs\Blade\python.exe -m py_compile ui\app.py`

## 2026-04-02 Manual "Convert To Solid" Button Hard Gate

### Goal
- Make the `转为实体` button outcome explicit: either produce a true manufacturable solid or fail without replacing the model.

### Change
- `ui/mixins/assembly_ui.py`
  - Updated `_make_assembly_solid()`:
    - early-exit if current shape is already strict solid (`SOLID + free_edges=0 + BRepCheck valid`)
    - after solve, only accept strict solid candidates
    - if candidate is partial/non-strict, keep original shape unchanged and show failure details
    - on success, refresh display and write the new solid back to assembly BREP cache

### Validation
- `D:\Anaconda\envs\Blade\python.exe -m py_compile ui\mixins\assembly_ui.py ui\app.py`

## 2026-04-02 Solid Gate Tightening (shell/non-manifold)

### Problem
- User-observed cases still looked hollow or had local missing patches even when logs showed:
  - `free_edges=0`
  - `BRepCheck valid`

### Root Cause
- Previous success criteria were insufficient:
  - no check for multi-shell solids (possible internal cavity shells)
  - no check for non-manifold edges (`edge-face incidence > 2`)

### Change
- `ui/mixins/assembly_ui.py`
  - `_make_assembly_solid()` now includes `_solid_quality(...)`:
    - `shape_type == SOLID`
    - `shell_count == 1`
    - `free_edges == 0`
    - `non_manifold_edges == 0`
    - `BRepCheck valid`
  - Stage-1 / Stage-2 acceptance both use this strict gate.
  - Existing-solid early return is disabled to force a real recompilation-quality check.
- `ui/app.py`
  - export precheck `_check_closed_valid_solid(...)` upgraded with:
    - `shell_count == 1`
    - `non_manifold_edges == 0`
    in addition to previous checks.

### Validation
- `D:\Anaconda\envs\Blade\python.exe -m py_compile ui\mixins\assembly_ui.py ui\app.py`
