# 叶片设计应用：STEP AP242 PMI 嵌入问题与解决方案总结

## 1. 任务背景
在叶片设计软件中，用户需要将三维标注（重心积叠线、弦长、安装角等）以及技术要求文字（Notes）直接嵌入到导出的 STEP 文件中。这要求软件能够生成符合 **STEP AP242** 标准的文件，并包含完整的 **PMI（产品与制造信息）** 数据。

---

## 2. 遇到的主要问题

在开发和调试过程中，我们遇到了以下几类核心问题：

### A. API 命名规范冲突 (OCP vs pythonocc-core)
*   **现象**：程序频繁报错，提示 `AttributeError: type object 'xxx' has no attribute 'SetCVal'` 或 `ShapeTool` 等。
*   **原因**：环境里同时存在两种 OpenCASCADE 的 Python 绑定库。
    *   **OCP** (常见于 CadQuery 环境) 的静态方法通常带有 `_s` 后缀（如 `SetCVal_s`）。
    -   **pythonocc-core** (标准 OCC) 的方法则直接使用原始名称（如 `SetCVal`）。
    -   代码原本混用了这两种风格，导致在不同环境下运行时找不到方法。

### B. 对象类型不兼容造成的崩溃
*   **现象**：导出时报错 `IFSelect_ReturnStatus.IFSelect_RetError`。
*   **原因**：这是最致命的问题。模型几何（Shape）是由 `pythonocc-core` 生成的，而导出逻辑曾尝试使用 `OCP` 的 Writer。虽然它们底层都对应 OpenCASCADE 的 C++ 对象，但在 Python 层面上它们是完全不同的包装类，无法直接互通，导致转换（Transfer）失败。

### C. 数据类型不匹配
*   **现象**：`AIS_TextLabel_SetText` 报错，提示参数类型不匹配。
*   **原因**：OCC 的部分 API 不直接接受 Python 字符串（str），必须显式转换为 `TCollection_ExtendedString` 包装类。

### D. Schema 设置未生效
*   **现象**：导出的 STEP 文件头显示为 `AUTOMOTIVE_DESIGN` (AP214) 而非 AP242。
*   **原因**：`Interface_Static` 的全局设置在多线程或多个库共存的环境下可能失效。必须在 Writer 初始化和转换的关键节点强制重复设置 `AP242DIS` 模式。

---

## 3. 最终解决方案：统一架构与重构

为了彻底解决上述混乱，我们实施了**全量重构计划**，将导出逻辑从不稳定的混合模式迁移到了纯正的 `pythonocc-core` 环境。

### 核心步骤：
1.  **统一库引用**：彻底移除所有对 `OCP` 库的依赖，全部改用 `OCC.Core`。这消除了对象不兼容的根本隐患。
2.  **标准化 API**：移除所有带 `_s` 的冗余后缀，统一使用 `pythonocc-core` 的标准函数调用。
3.  **完善 XCAF 流程**：
    *   使用 `XCAFApp_Application` 创建标准 XCAF 文档。
    *   通过 `XCAFDoc_DocumentTool` 精确管理 Shape、Dimensions 和 Notes。
    *   严格执行 `SetSemanticName`、`SetPresentation` 等步骤，确保标注在 3D 软件（如 CATIA, NX）中可视化。
4.  **强制 Schema 锁死**：
    *   在执行 `Transfer` 之前和之后，分别显式调用 `Interface_Static.SetCVal("write.step.schema", "AP242DIS")`，确保文件格式强制为 AP242。
5.  **增强容错处理**：
    *   加入了对 `Transfer()` 和 `Write()` 返回状态的详细检查。
    *   在标注生成失败时提供详细的日志输出，但不中断整个导出流程，确保至少几何数据能成功导出。

---

## 4. 结论
通过将几何生成与 PMI 导出逻辑统一在 `pythonocc-core` 框架下，我们解决了跨库调用的不兼容问题，实现了稳定、合规的 STEP AP242 PMI 导出功能。现在的导出流程不仅符合行业标准，而且具有更强的可维护性和稳健性。

---

## 5. OCC 实现 PMI 的核心函数与操作流程

要在导出的 STEP 文件中正确嵌入 PMI（尺寸、公差、注释等），必须遵循以下特定的 OCC 操作序列：

### 5.1 环境初始化与文档创建
1.  **设置全局 Schema**：
    *   `Interface_Static.SetCVal("write.step.schema", "AP242DIS")`
    *   *要点*：必须使用 `AP242DIS` 字符串，这是启动 AP242 协议的关键。
2.  **获取 XCAF 应用**：
    *   `app = XCAFApp_Application.GetApplication()`
3.  **创建 XCAF 文档**：
    *   `doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))`
    *   `app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)`
    *   *要点*：必须使用 `MDTV-XCAF` 作为文档类型，否则无法存储标注信息。

### 5.2 获取 XCAF 工具集 (Tools)
通过 `XCAFDoc_DocumentTool` 获取用于管理不同数据的“工具句柄”：
*   **几何工具**：`shape_tool = XCAFDoc_DocumentTool.ShapeTool(doc.Main())`
*   **标注工具 (PMI)**：`dim_tol_tool = XCAFDoc_DocumentTool.DimTolTool(doc.Main())`
*   **注释工具**：`notes_tool = XCAFDoc_DocumentTool.NotesTool(doc.Main())`

### 5.3 几何与标注的关联操作
1.  **添加形状**：`shape_label = shape_tool.AddShape(shape)`。
2.  **创建标注对象**：`dim_obj = XCAFDimTolObjects_DimensionObject()`。
3.  **配置标注属性**：
    *   `dim_obj.SetValue(value)`：设置数值。
    *   `dim_obj.SetType(type)`：设置类型（线性、角度等）。
    *   `dim_obj.SetPlane(plane)`：设置标注所在的参考平面（确保文字不乱飞）。
    *   `dim_obj.SetPresentation(edge, label)`：设置 3D 线段展示。
4.  **存入文档并关联**：
    *   `dim_label = dim_tol_tool.AddDimension()`：在标签树中开设新位置。
    *   `XCAFDoc_Dimension.Set(dim_label).SetObject(dim_obj)`：将配置好的对象存入标签。
    *   `dim_tol_tool.SetDimension(shape_label, dim_label)`：**核心步骤**，将标注与具体的零件几何关联。如果缺失此步，CAD 软件将无法识别标注属于哪个零件。

### 5.4 写入设置 (Writer Configuration)
必须使用 `STEPCAFControl_Writer`（专门处理 XCAF 的 Writer），而非普通的 `STEPControl_Writer`：
1.  **启用 PMI 模式**：
    *   `writer.SetColorMode(True)`：导出颜色。
    *   `writer.SetDimTolMode(True)`：**关键**，启用尺寸与公差导出。
    *   `writer.SetLayerMode(True)`：保留图层信息。
2.  **执行传输**：
    *   `writer.Transfer(doc, STEPControl_AsIs)`：将整个文档树（包含几何和所有 PMI 标签）转换为 STEP 模型。
3.  **保存执行**：
    *   `writer.Write(filename)`：如果返回值为 1，则表示成功。

---

## 6. 开发经验与避坑指南

*   **字符串转换**：所有传入标签的文本必须用 `TCollection_ExtendedString("text")` 包装，防止底层 C++ 内存访问冲突。
*   **静态方法调用**：在 PythonOCC 中，静态方法直接通过类名调用（如 `XCAFDoc_Dimension.Set(...)`），**千万不要**带 OCP 风格的 `_s` 后缀。
*   **坐标系一致性**：PMI 的 `SetPoint` 和 `SetPlane` 使用的坐标系必须与生成叶片几何时的全局坐标系完全一致，否则标注会出现在模型外部。

---
*总结时间：2025年12月24日*
*相关文件：`blade_export.py`, `blade_gui_annotations.py`*
