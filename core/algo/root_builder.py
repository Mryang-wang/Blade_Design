# -*- coding: utf-8 -*-
"""RootSurfaceBuilder 的算法层入口。"""

from __future__ import annotations

from OCC.Core.BRep import BRep_Builder
from OCC.Core.TopAbs import TopAbs_SHELL
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import TopoDS_Compound, topods

from core.occ import OccShapeCompiler
from core.root_builder import BladeRoot3D, RootSurfaceBuilder, StructuredRootSupportModel, SupportFaceModel


def _extract_production_shell_compound(shape):
    if shape is None or (hasattr(shape, "IsNull") and shape.IsNull()):
        raise ValueError("root production shape is empty")

    shell_type = int(TopAbs_SHELL)
    if hasattr(shape, "ShapeType") and int(shape.ShapeType()) == shell_type:
        return shape

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    shell_count = 0
    explorer = TopExp_Explorer(shape, TopAbs_SHELL)
    while explorer.More():
        builder.Add(compound, topods.Shell(explorer.Current()))
        shell_count += 1
        explorer.Next()
    if shell_count <= 0:
        raise RuntimeError("No outer shell was extracted from the root production shape.")
    return compound


def build_structured_root_shape(
    root_params,
    install_angle=26.0,
    blade_count=136,
    root_radius=433.7,
    tolerance=1.0e-4,
    logger=None,
):
    generator = BladeRoot3D(
        root_params,
        install_angle=install_angle,
        blade_count=blade_count,
        root_radius=root_radius,
    )
    production_shape = generator.generate()
    production_shell_shape = _extract_production_shell_compound(production_shape)
    structured_model = RootSurfaceBuilder.from_root_generator(
        generator,
        logger=logger,
    ).build()
    support_warnings = []
    try:
        compile_result = OccShapeCompiler(tolerance=tolerance).compile_shells_to_solids(
            structured_model.shell_model
        )
        support_warnings = list(compile_result.warnings)
    except Exception as exc:
        support_warnings = ["support shell compile failed: %s" % str(exc)]
    meta = {
        "pipeline": "root_production_shell_with_structured_support",
        "display_pipeline": "root_production_shell",
        "support_pipeline": "structured_root_support_shells",
        "warning_count": len(support_warnings),
        "warnings": support_warnings,
        "face_count": len(structured_model.shell_model.faces),
        "edge_count": len(structured_model.shell_model.edges),
        "has_shroud": bool(root_params.get("has_shroud", False)),
    }
    return production_shell_shape, structured_model, meta

__all__ = [
    "BladeRoot3D",
    "RootSurfaceBuilder",
    "StructuredRootSupportModel",
    "SupportFaceModel",
    "build_structured_root_shape",
]
