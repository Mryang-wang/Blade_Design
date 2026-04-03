# -*- coding: utf-8 -*-
"""叶片产品级定义对象。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, Optional, Tuple

from .params import BladeSectionDef, BladeSpanDef, RootDef, ShroudDef, TransitionDef


@dataclass(frozen=True)
class BladeDefinition:
    """聚合叶身、叶根、围带和过渡参数的顶层定义。"""

    name: str
    sections: Tuple[BladeSectionDef, ...]
    span: BladeSpanDef
    transition: TransitionDef
    root: Optional[RootDef] = None
    shroud: Optional[ShroudDef] = None
    metadata: Dict[str, object] = field(default_factory=dict)

    @classmethod
    def from_iterables(
        cls,
        name: str,
        sections: Iterable[BladeSectionDef],
        span: BladeSpanDef,
        transition: TransitionDef,
        root: Optional[RootDef] = None,
        shroud: Optional[ShroudDef] = None,
        metadata: Optional[Dict[str, object]] = None,
    ) -> "BladeDefinition":
        return cls(
            name=str(name),
            sections=tuple(sections),
            span=span,
            transition=transition,
            root=root,
            shroud=shroud,
            metadata=dict(metadata or {}),
        )

    def validate(self) -> None:
        if not self.sections:
            raise ValueError("BladeDefinition.sections 不能为空。")
        for section in self.sections:
            section.validate()
        self.span.validate()
        self.transition.validate()

    def has_root(self) -> bool:
        return self.root is not None

    def has_shroud(self) -> bool:
        return self.shroud is not None
