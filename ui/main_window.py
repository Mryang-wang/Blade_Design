# -*- coding: utf-8 -*-

# GUI 启动入口与模块导出
try:
    # 包内相对导入（推荐方式）
    from .app import BladeDesignerApp, run
    from .mixins.core_ui import generate_display_shape
except ImportError:
    import os
    import sys
    # 脚本方式运行时修正模块搜索路径
    # 允许从项目根目录直接以脚本方式运行
    _ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
    if _ROOT not in sys.path:
        sys.path.insert(0, _ROOT)
    from ui.app import BladeDesignerApp, run
    from ui.mixins.core_ui import generate_display_shape

# 对外暴露的符号
__all__ = ["BladeDesignerApp", "generate_display_shape", "run"]

# 脚本直接运行时启动 GUI
if __name__ == "__main__":
    run()
