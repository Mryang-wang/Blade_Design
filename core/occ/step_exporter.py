# -*- coding: utf-8 -*-
"""STEP 导出封装。"""

from __future__ import annotations

try:
    from OCC.Core.STEPControl import STEPControl_AsIs, STEPControl_Writer
    from OCC.Core.IFSelect import IFSelect_RetDone

    OCC_AVAILABLE = True
except Exception:
    OCC_AVAILABLE = False


def export_step(shape, file_path: str) -> str:
    if not OCC_AVAILABLE:
        raise ImportError("pythonocc-core 不可用，无法导出 STEP。")
    writer = STEPControl_Writer()
    writer.Transfer(shape, STEPControl_AsIs)
    status = writer.Write(file_path)
    if status != IFSelect_RetDone:
        raise RuntimeError("STEP 导出失败: %s" % str(file_path))
    return file_path
