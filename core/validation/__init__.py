# -*- coding: utf-8 -*-
"""几何与拓扑校验层导出。"""

from .continuity import ContinuityReport, ContinuityTarget
from .topology_checks import TopologyIssue, check_shell_references

__all__ = [
    "ContinuityReport",
    "ContinuityTarget",
    "TopologyIssue",
    "check_shell_references",
]
