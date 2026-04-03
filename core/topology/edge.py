# -*- coding: utf-8 -*-
"""拓扑边定义。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List

from core.nurbs.curve import NurbsCurve2D, NurbsCurve3D


@dataclass(frozen=True)
class TopoEdge:
    edge_id: str
    curve3d: NurbsCurve3D
    start_vertex_id: str
    end_vertex_id: str
    pcurves: Dict[str, NurbsCurve2D] = field(default_factory=dict)
    semantic_role: str = ""
    metadata: Dict[str, object] = field(default_factory=dict)

    def attached_face_ids(self) -> List[str]:
        return list(self.pcurves.keys())
