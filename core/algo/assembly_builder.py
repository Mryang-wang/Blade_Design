# -*- coding: utf-8 -*-
"""结构化装配编排器。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional

from core.blade_geometry import BladeSurfaceBuilder, StructuredBladeModel
from core.root_builder import RootSurfaceBuilder, StructuredRootSupportModel
from core.topology import AssemblyModel


@dataclass
class StructuredAssemblyContext:
    assembly_id: str
    blade_model: StructuredBladeModel
    root_model: StructuredRootSupportModel
    assembly_model: AssemblyModel
    interface_face_ids: Dict[str, str] = field(default_factory=dict)
    metadata: Dict[str, object] = field(default_factory=dict)


class StructuredAssemblyBuilder:
    """把叶身与根部/围带的新内核模型编排到一起。"""

    def __init__(
        self,
        blade_builder: BladeSurfaceBuilder,
        root_builder: RootSurfaceBuilder,
        assembly_id: str = "structured_assembly",
    ):
        self.blade_builder = blade_builder
        self.root_builder = root_builder
        self.assembly_id = str(assembly_id)

    @classmethod
    def from_legacy_inputs(
        cls,
        section_data,
        root_params,
        spacing=1.0,
        stagger_a=(0, 0.0),
        stagger_b=(0, 0.0),
        handedness="right",
        axis_dist_a=0.0,
        section_sample_count: int = 64,
        arc_sample_count: int = 18,
        surface_degree_span: int = 3,
        surface_degree_profile: int = 3,
        exact_grid: bool = True,
        assembly_id: str = "structured_assembly",
        blade_logger=None,
        root_logger=None,
    ) -> "StructuredAssemblyBuilder":
        blade_builder = BladeSurfaceBuilder.from_legacy_input(
            section_data=section_data,
            spacing=spacing,
            stagger_a=stagger_a,
            stagger_b=stagger_b,
            handedness=handedness,
            axis_dist_a=axis_dist_a,
            section_sample_count=section_sample_count,
            arc_sample_count=arc_sample_count,
            surface_degree_span=surface_degree_span,
            surface_degree_profile=surface_degree_profile,
            exact_grid=exact_grid,
            logger=blade_logger,
            name="%s.blade" % assembly_id,
        )
        root_builder = RootSurfaceBuilder(
            root_params=root_params,
            install_angle=root_params.get("install_angle", 26.0),
            blade_count=int(root_params.get("blade_count", 136)),
            root_radius=root_params.get("root_radius", 433.7),
            exact_grid=exact_grid,
            logger=root_logger,
        )
        return cls(blade_builder=blade_builder, root_builder=root_builder, assembly_id=assembly_id)

    def build(self) -> StructuredAssemblyContext:
        blade_model = self.blade_builder.build()
        root_model = self.root_builder.build()
        assembly_model = AssemblyModel(
            assembly_id=self.assembly_id,
            blade_shell=blade_model.shell_model,
            root_shell=root_model.shell_model,
            metadata={"generated_by": "StructuredAssemblyBuilder"},
        )
        interface_face_ids = {"root": "face.root.interface"}
        if "shroud.interface" in root_model.support_faces:
            interface_face_ids["shroud"] = "face.shroud.interface"
        return StructuredAssemblyContext(
            assembly_id=self.assembly_id,
            blade_model=blade_model,
            root_model=root_model,
            assembly_model=assembly_model,
            interface_face_ids=interface_face_ids,
            metadata={
                "blade_faces": list(blade_model.shell_model.faces.keys()),
                "root_faces": list(root_model.shell_model.faces.keys()),
            },
        )
