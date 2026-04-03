# -*- coding: utf-8 -*-
"""拓扑顶点定义。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Tuple


Point3D = Tuple[float, float, float]


@dataclass(frozen=True)
class TopoVertex:
    vertex_id: str
    point: Point3D
    metadata: Dict[str, object] = field(default_factory=dict)
