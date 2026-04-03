# -*- coding: utf-8 -*-

from .assembly_builder import StructuredAssemblyBuilder, StructuredAssemblyContext
from .blade_builder import BladePatchModel, BladeSurfaceBuilder, StructuredBladeModel, StructuredSectionRecord
from .root_builder import RootSurfaceBuilder, StructuredRootSupportModel, SupportFaceModel, build_structured_root_shape
from .section_solver import InterfaceSection, solve_interface_section
from .footprint_builder import InterfaceFootprints, build_dual_footprints
from .segmenter import InterfaceSegments, build_interface_segments
from .transition_builder import (
    CurvatureTransitionSurfaceBuilder,
    TangentTransitionSurfaceBuilder,
    SeedTransitionSurfaceBuilder,
    StructuredTransitionShellBuilder,
    StructuredTransitionContext,
    StructuredTransitionPlanner,
    TransitionContinuityAnalyzer,
    TransitionContinuitySummary,
    TransitionCurvatureContinuityAnalyzer,
    TransitionCurvatureContinuitySummary,
    TransitionBuildPlan,
    TransitionPatchBuilder,
    TransitionPatchSpec,
)

__all__ = [
    "StructuredAssemblyBuilder",
    "StructuredAssemblyContext",
    "BladePatchModel",
    "BladeSurfaceBuilder",
    "RootSurfaceBuilder",
    "StructuredRootSupportModel",
    "SupportFaceModel",
    "build_structured_root_shape",
    "InterfaceSection",
    "solve_interface_section",
    "InterfaceFootprints",
    "build_dual_footprints",
    "InterfaceSegments",
    "build_interface_segments",
    "StructuredBladeModel",
    "StructuredSectionRecord",
    "CurvatureTransitionSurfaceBuilder",
    "SeedTransitionSurfaceBuilder",
    "StructuredTransitionShellBuilder",
    "StructuredTransitionContext",
    "StructuredTransitionPlanner",
    "TransitionContinuityAnalyzer",
    "TransitionContinuitySummary",
    "TransitionCurvatureContinuityAnalyzer",
    "TransitionCurvatureContinuitySummary",
    "TangentTransitionSurfaceBuilder",
    "TransitionBuildPlan",
    "TransitionPatchBuilder",
    "TransitionPatchSpec",
]
