# -*- coding: utf-8 -*-
"""拓扑面定义。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

from core.nurbs.surface import NurbsSurface


@dataclass(frozen=True)
class TopoFace:
    face_id: str
    support_surface: NurbsSurface
    outer_loop_id: Optional[str] = None
    inner_loop_ids: List[str] = field(default_factory=list)
    semantic_role: str = ""
    metadata: Dict[str, object] = field(default_factory=dict)
