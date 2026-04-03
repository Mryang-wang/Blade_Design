# -*- coding: utf-8 -*-
"""壳体模型与装配模型。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

from .edge import TopoEdge
from .face import TopoFace
from .loop import TrimLoop
from .vertex import TopoVertex


@dataclass
class ShellModel:
    shell_id: str
    vertices: Dict[str, TopoVertex] = field(default_factory=dict)
    edges: Dict[str, TopoEdge] = field(default_factory=dict)
    loops: Dict[str, TrimLoop] = field(default_factory=dict)
    faces: Dict[str, TopoFace] = field(default_factory=dict)
    metadata: Dict[str, object] = field(default_factory=dict)

    def add_vertex(self, vertex: TopoVertex) -> None:
        self.vertices[vertex.vertex_id] = vertex

    def add_edge(self, edge: TopoEdge) -> None:
        self.edges[edge.edge_id] = edge

    def add_loop(self, loop: TrimLoop) -> None:
        self.loops[loop.loop_id] = loop

    def add_face(self, face: TopoFace) -> None:
        self.faces[face.face_id] = face

    def find_faces_by_role(self, semantic_role: str) -> List[TopoFace]:
        role = str(semantic_role)
        return [face for face in self.faces.values() if face.semantic_role == role]

    def validate_reference_integrity(self) -> List[str]:
        issues = []
        for edge in self.edges.values():
            if edge.start_vertex_id not in self.vertices:
                issues.append("边 %s 缺失起点顶点 %s。" % (edge.edge_id, edge.start_vertex_id))
            if edge.end_vertex_id not in self.vertices:
                issues.append("边 %s 缺失终点顶点 %s。" % (edge.edge_id, edge.end_vertex_id))
        for loop in self.loops.values():
            for edge_ref in loop.edges:
                if edge_ref.edge_id not in self.edges:
                    issues.append("环 %s 引用了不存在的边 %s。" % (loop.loop_id, edge_ref.edge_id))
        for face in self.faces.values():
            if face.outer_loop_id and face.outer_loop_id not in self.loops:
                issues.append("面 %s 缺失外环 %s。" % (face.face_id, face.outer_loop_id))
            for inner_loop_id in face.inner_loop_ids:
                if inner_loop_id not in self.loops:
                    issues.append("面 %s 缺失内环 %s。" % (face.face_id, inner_loop_id))
        return issues

    def edge_usage_counts(self) -> Dict[str, int]:
        counts = {edge_id: 0 for edge_id in self.edges.keys()}
        for face in self.faces.values():
            loop_ids = []
            if face.outer_loop_id:
                loop_ids.append(face.outer_loop_id)
            loop_ids.extend(face.inner_loop_ids)
            for loop_id in loop_ids:
                loop = self.loops.get(loop_id)
                if loop is None:
                    continue
                for edge_ref in loop.edges:
                    counts[edge_ref.edge_id] = counts.get(edge_ref.edge_id, 0) + 1
        return counts

    def edge_usage_issues(self, expected_usage: int = 2) -> List[str]:
        issues = []
        target = int(expected_usage)
        for edge_id, count in self.edge_usage_counts().items():
            if count != target:
                issues.append(
                    "Edge %s is referenced by %d loop(s); expected %d."
                    % (edge_id, count, target)
                )
        return issues


@dataclass
class AssemblyModel:
    assembly_id: str
    blade_shell: ShellModel
    root_shell: Optional[ShellModel] = None
    shroud_shell: Optional[ShellModel] = None
    transition_shell: Optional[ShellModel] = None
    metadata: Dict[str, object] = field(default_factory=dict)

    def all_shells(self) -> List[ShellModel]:
        return [
            shell
            for shell in (self.blade_shell, self.root_shell, self.shroud_shell, self.transition_shell)
            if shell is not None
        ]
