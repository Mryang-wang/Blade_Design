# -*- coding: utf-8 -*-
"""拓扑引用完整性检查。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List

from core.topology.shell import ShellModel


@dataclass(frozen=True)
class TopologyIssue:
    level: str
    message: str


def check_shell_references(shell_model: ShellModel) -> List[TopologyIssue]:
    issues = []
    for message in shell_model.validate_reference_integrity():
        issues.append(TopologyIssue(level="error", message=message))
    return issues
