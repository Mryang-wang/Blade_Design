# -*- coding: utf-8 -*-
"""修剪环定义。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List


@dataclass(frozen=True)
class LoopEdgeRef:
    edge_id: str
    reversed: bool = False


@dataclass(frozen=True)
class TrimLoop:
    loop_id: str
    edges: List[LoopEdgeRef]
    is_outer: bool = True
    metadata: Dict[str, object] = field(default_factory=dict)

    def edge_ids(self) -> List[str]:
        return [item.edge_id for item in self.edges]
