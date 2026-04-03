# -*- coding: utf-8 -*-
import os
import sys

from PyQt5.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QLabel,
    QDoubleSpinBox,
    QPushButton,
    QTextEdit,
    QGroupBox,
    QFormLayout,
    QSplitter,
    QScrollArea,
    QFrame,
    QSizePolicy,
    QSpinBox,
    QLineEdit,
    QComboBox,
    QTabWidget,
    QMessageBox,
    QFileDialog,
    QCheckBox,
    QAction,
)
from PyQt5.QtCore import Qt, QEvent, QTimer
from PyQt5.QtGui import QFont

from .mixins.core_ui import CoreMixin
from .mixins.annotation_ui import AnnotationMixin
from .mixins.interaction import InteractionMixin
from .mixins.data_ui import DataMixin
from .mixins.dimension_ui import AutoDimensionMixin
from .mixins.assembly_dimension_ui import AssemblyDimensionMixin
from .mixins.assembly_ui import AssemblyMixin
from .mixins.fillet_feature import FilletMixin
from .mixins.feature_ui import FeatureUiMixin
from core.algo import build_structured_root_shape

from OCC.Display.backend import load_backend as _load_backend

# 自动识别后端格式（7.7.x 使用 qt-pyqt5，7.8.x 使用 pyqt5）
try:
    import OCC
    if str(OCC.VERSION).startswith('7.7'):
        _load_backend('qt-pyqt5')
    else:
        try:
            _load_backend('pyqt5')  # 优先尝试新格式（7.8.x）
        except Exception:
            _load_backend('qt-pyqt5')  # 回退到旧格式
except Exception as e:
    try:
        _load_backend('qt-pyqt5')
    except Exception:
        pass

from OCC.Display.qtDisplay import qtViewer3d

# 主窗口：整合 UI、交互、数据、标注与导出能力
class BladeDesignerApp(QMainWindow, CoreMixin, AnnotationMixin, InteractionMixin, DataMixin, AutoDimensionMixin, AssemblyDimensionMixin, AssemblyMixin, FilletMixin, FeatureUiMixin):

    # 初始化主窗口与所有界面控件
    def __init__(self):
        super().__init__()
        # 应用深色主题
        self.apply_dark_theme()

        # åˆå§‹åŒ–ç»„åˆåŠŸèƒ½ç¼“å­˜çŠ¶æ€?
        self.init_assembly_state()
        self.init_fillet_state()
        
        # --- 主题样式常量 ---
        # 初始化输入容器与状态
        self.inputs = {}
        self.defaults = {}
        self.root_inputs = {}
        self.root_defaults = {}
        self.section_data = None 
        self.excel_path = ""
        
        # 主题颜色配置
        self.theme = {
            "bg_dark": "#1e1e1e",
            "bg_panel": "#252526",
            "bg_input": "#3c3c3c",
            "fg_primary": "#cccccc",
            "fg_accent": "#007acc",  # 标题强调色（接近 VS Code 蓝）
            "border": "#3e3e42",
            "btn_default": "#3e3e42",
            "btn_hover": "#505050",
            "btn_primary": "#0e639c",  # 深蓝色按钮
            "btn_primary_hover": "#1177bb",
            "btn_success": "#2da042",  # 成功按钮绿色
            "btn_success_hover": "#3cba54",
        }

        # 主题样式模板
        self.styles = {
            "panel": f"background-color: {self.theme['bg_panel']};",
            "groupbox": f"""
                QGroupBox {{
                    border: 1px solid {self.theme['border']};
                    border-radius: 6px;
                    margin-top: 22px; 
                    font-weight: bold;
                    color: {self.theme['fg_primary']};
                }}
                QGroupBox::title {{
                    subcontrol-origin: margin;
                    subcontrol-position: top left;
                    padding: 0 5px;
                    left: 10px;
                    color: {self.theme['fg_accent']};
                }}
            """,
            "input": f"""
                QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QTextEdit {{
                    background-color: {self.theme['bg_input']};
                    color: white;
                    border: 1px solid {self.theme['border']};
                    border-radius: 4px;
                    padding: 4px;
                    selection-background-color: {self.theme['fg_accent']};
                }}
                QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QTextEdit:focus {{
                    border: 1px solid {self.theme['fg_accent']};
                }}
            """,
            "btn_std": f"""
                QPushButton {{
                    background-color: {self.theme['btn_default']};
                    color: white;
                    border: 1px solid {self.theme['border']};
                    border-radius: 4px;
                    padding: 6px 12px;
                }}
                QPushButton:hover {{ background-color: {self.theme['btn_hover']}; }}
                QPushButton:pressed {{ background-color: {self.theme['bg_input']}; }}
            """,
            "btn_h_primary": f"""
                QPushButton {{
                    background-color: {self.theme['btn_primary']};
                    color: white;
                    border: none;
                    border-radius: 4px;
                    padding: 10px;
                    font-weight: bold;
                    font-size: 14px;
                }}
                QPushButton:hover {{ background-color: {self.theme['btn_primary_hover']}; }}
            """,
            "btn_h_success": f"""
                QPushButton {{
                    background-color: {self.theme['btn_success']};
                    color: white;
                    border: none;
                    border-radius: 4px;
                    padding: 10px;
                    font-weight: bold;
                    font-size: 11pt;
                }}
                QPushButton:hover {{ background-color: {self.theme['btn_success_hover']}; }}
            """,
            "label": f"color: {self.theme['fg_primary']}; font-size: 10pt; font-family: 'Times New Roman', 'SimSun';",
            "label_title": f"color: #ccc; font-size: 24pt; font-family: 'Times New Roman', 'SimSun'; font-weight: bold; margin-bottom: 12px;"
        }

        # 主布局
        # 创建主容器与水平布局
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        # 左右面板分隔条（可拖动调整）
        # 设置可拖动分隔条
        splitter = QSplitter(Qt.Horizontal)
        splitter.setHandleWidth(2)
        splitter.setStyleSheet(f"QSplitter::handle {{ background-color: {self.theme['bg_dark']}; }}")
        main_layout.addWidget(splitter)

        # === 左侧面板：控制区 ===
        # 创建左侧控制面板
        left_panel = QFrame()
        left_panel.setStyleSheet(f"background-color: {self.theme['bg_panel']};")
        left_panel.setMinimumWidth(380)
        left_panel.setMaximumWidth(500)
        
        lp_container = QVBoxLayout(left_panel)
        lp_container.setContentsMargins(15, 15, 15, 15)
        lp_container.setSpacing(10)

        # 标题
        title = QLabel("叶片设计")
        title.setStyleSheet(self.styles['label_title'])
        lp_container.addWidget(title)

        # 模式切换
        self.mode_tabs = QTabWidget()
        self.mode_tabs.setStyleSheet(f"""
            QTabWidget::pane {{ border: 1px solid {self.theme['border']}; }}
            QTabBar::tab {{
                background-color: {self.theme['bg_panel']};
                color: {self.theme['fg_primary']};
                padding: 6px 10px;
                border: 1px solid {self.theme['border']};
                border-bottom: none;
                min-width: 110px;
            }}
            QTabBar::tab:selected {{
                background-color: {self.theme['bg_input']};
                color: white;
            }}
        """)
        lp_container.addWidget(self.mode_tabs, 1)
        
        # GroupBox 样式说明：QGroupBox::title 的字号在 Qt 中常不生效
        # 因此直接对每个 QGroupBox 设置字体
        from PyQt5.QtGui import QFont
        # 按需求设置为 14pt，字体使用 Times New Roman + 宋体
        gb_title_font = QFont("Times New Roman", 14, QFont.Bold)
        
        gb_style_large = f"""
            QGroupBox {{
                border: 1px solid {self.theme['border']};
                border-radius: 6px;
                margin-top: 25px; 
                font-weight: bold;
                color: {self.theme['fg_primary']};
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                subcontrol-position: top left;
                padding: 0 5px;
                left: 10px;
                color: #ccc; 
            }}
        """

        self.airfoil_tab = QWidget()
        airfoil_layout = QVBoxLayout(self.airfoil_tab)
        airfoil_layout.setContentsMargins(0, 15, 0, 0)  # 顶部增加15px间距
        airfoil_layout.setSpacing(10)

        # 1. 数据输入区
        data_group = QGroupBox("叶型数据")
        data_group.setStyleSheet(gb_style_large)
        data_group.setFont(gb_title_font)
        data_layout = QVBoxLayout()
        data_layout.setSpacing(8)
        
        self.excel_path_edit = QLineEdit()
        self.excel_path_edit.setReadOnly(True)
        self.excel_path_edit.setPlaceholderText("请选择 Excel 坐标文件...")
        self.excel_path_edit.setStyleSheet(self.styles['input'])
        
        self.excel_btn = QPushButton("导入 Excel")
        self.excel_btn.setCursor(Qt.PointingHandCursor)
        self.excel_btn.setStyleSheet(self.styles['btn_std'])
        self.excel_btn.clicked.connect(self.select_excel_file)
        
        row_file = QHBoxLayout()
        row_file.addWidget(self.excel_path_edit)
        row_file.addWidget(self.excel_btn)
        data_layout.addLayout(row_file)
        data_group.setLayout(data_layout)
        airfoil_layout.addWidget(data_group)

        # 2. 参数设置区（叠加 + 安装角）
        param_group = QGroupBox("几何参数定义")
        param_group.setStyleSheet(gb_style_large)
        param_group.setFont(gb_title_font)
        param_layout = QFormLayout()
        # 标签左对齐：QFormLayout 默认标签在左侧，这里显式设为左对齐
        param_layout.setLabelAlignment(Qt.AlignLeft)
        param_layout.setVerticalSpacing(8)
        
        # 标签辅助函数：子控件使用统一的标准字号
        child_font = QFont("Times New Roman", 10)
        # 构造统一样式的标签
        def mk_lbl(text, tooltip=""):
            # 设置标签字体与提示
            l = QLabel(text)
            l.setFont(child_font)
            l.setStyleSheet(f"color: {self.theme['fg_primary']}; font-family: 'Times New Roman', 'SimSun';")
            if tooltip: l.setToolTip(tooltip)
            return l

        # 叠加参数
        spacing_spin = QDoubleSpinBox()
        spacing_spin.setRange(0.1, 1000.0); spacing_spin.setValue(5.0); spacing_spin.setDecimals(3)
        spacing_spin.setStyleSheet(self.styles['input'])
        spacing_spin.setFont(child_font)
        self._disable_spinbox_wheel(spacing_spin)
        param_layout.addRow(mk_lbl("截面间距 (mm):"), spacing_spin)
        self.inputs["spacing"] = spacing_spin; self.defaults["spacing"] = 5.0

        axis_dist_spin = QDoubleSpinBox()
        axis_dist_spin.setRange(0.0, 10000.0); axis_dist_spin.setValue(0.0); axis_dist_spin.setDecimals(3)
        axis_dist_spin.setStyleSheet(self.styles['input'])
        axis_dist_spin.setFont(child_font)
        self._disable_spinbox_wheel(axis_dist_spin)
        param_layout.addRow(mk_lbl("A截面轴心距 (mm):"), axis_dist_spin)
        self.inputs["axis_dist_a"] = axis_dist_spin; self.defaults["axis_dist_a"] = 0.0

        handedness_combo = QComboBox()
        handedness_combo.addItems(["右旋 (Rx)", "左旋 (Lx)"])
        handedness_combo.setStyleSheet(self.styles['input'])
        handedness_combo.setFont(child_font)
        param_layout.addRow(mk_lbl("叶片旋向:"), handedness_combo)
        self.inputs["handedness"] = handedness_combo; self.defaults["handedness"] = 0

        # 分隔线
        line = QFrame(); line.setFrameShape(QFrame.HLine); line.setStyleSheet(f"color: {self.theme['border']};")
        param_layout.addRow(line)

        # 基准截面与安装角
        idx_a_spin = QSpinBox(); idx_a_spin.setRange(0, 999); idx_a_spin.setValue(1); idx_a_spin.setStyleSheet(self.styles['input'])
        idx_a_spin.setFont(child_font)
        self._disable_spinbox_wheel(idx_a_spin)
        param_layout.addRow(mk_lbl("基准截面 A:"), idx_a_spin)
        self.inputs["stagger_index_a"] = idx_a_spin; self.defaults["stagger_index_a"] = 1

        ang_a_spin = QDoubleSpinBox(); ang_a_spin.setRange(-90, 90); ang_a_spin.setValue(0); ang_a_spin.setStyleSheet(self.styles['input'])
        ang_a_spin.setFont(child_font)
        self._disable_spinbox_wheel(ang_a_spin)
        param_layout.addRow(mk_lbl("截面 A 安装角 (°):"), ang_a_spin)
        self.inputs["stagger_angle_a"] = ang_a_spin; self.defaults["stagger_angle_a"] = 0.0

        idx_b_spin = QSpinBox(); idx_b_spin.setRange(0, 999); idx_b_spin.setValue(2); idx_b_spin.setStyleSheet(self.styles['input'])
        idx_b_spin.setFont(child_font)
        self._disable_spinbox_wheel(idx_b_spin)
        param_layout.addRow(mk_lbl("基准截面 B:"), idx_b_spin)
        self.inputs["stagger_index_b"] = idx_b_spin; self.defaults["stagger_index_b"] = 2
        
        ang_b_spin = QDoubleSpinBox(); ang_b_spin.setRange(-90, 90); ang_b_spin.setValue(0); ang_b_spin.setStyleSheet(self.styles['input'])
        ang_b_spin.setFont(child_font)
        self._disable_spinbox_wheel(ang_b_spin)
        param_layout.addRow(mk_lbl("截面 B 安装角 (°):"), ang_b_spin)
        self.inputs["stagger_angle_b"] = ang_b_spin; self.defaults["stagger_angle_b"] = 0.0

        param_group.setLayout(param_layout)
        airfoil_layout.addWidget(param_group)

        # 伸缩占位
        airfoil_layout.addStretch()

        # --- 叶根设计页 ---
        self.root_tab = QWidget()
        root_outer_layout = QVBoxLayout(self.root_tab)
        root_outer_layout.setContentsMargins(0, 0, 0, 0)
        root_outer_layout.setSpacing(0)
        
        # 使用 QScrollArea 使参数可滚动
        root_scroll_area = QScrollArea()
        root_scroll_area.setWidgetResizable(True)
        root_scroll_area.setFrameShape(QFrame.NoFrame)
        root_scroll_area.setStyleSheet(f"""
            QScrollArea {{ background-color: transparent; border: none; }}
            QScrollBar:vertical {{ 
                background: {self.theme['bg_panel']}; 
                width: 12px; 
                margin: 0; 
            }}
            QScrollBar::handle:vertical {{ 
                background: {self.theme['btn_default']}; 
                border-radius: 6px; 
                min-height: 30px; 
            }}
            QScrollBar::handle:vertical:hover {{ background: {self.theme['btn_hover']}; }}
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
        """)
        
        root_scroll_content = QWidget()
        root_scroll_content.setStyleSheet(f"background-color: {self.theme['bg_panel']};")
        root_layout = QVBoxLayout(root_scroll_content)
        root_layout.setContentsMargins(0, 15, 0, 10)  # 顶部增加15px间距
        root_layout.setSpacing(10)

        root_type_group = QGroupBox("叶根类型")
        root_type_group.setStyleSheet(gb_style_large)
        root_type_group.setFont(gb_title_font)
        root_type_layout = QFormLayout()
        root_type_layout.setLabelAlignment(Qt.AlignLeft)
        root_type_layout.setVerticalSpacing(8)

        self.root_type_combo = QComboBox()
        self.root_type_combo.addItem("T 型", "t_type")
        self.root_type_combo.addItem("榫齿型（未实现）", "fir_tree")
        self.root_type_combo.addItem("方形（未实现）", "square")
        self.root_type_combo.setStyleSheet(self.styles['input'])
        self.root_type_combo.setFont(child_font)
        root_type_layout.addRow(mk_lbl("类型选择:"), self.root_type_combo)
        root_type_group.setLayout(root_type_layout)
        root_layout.addWidget(root_type_group)

        root_defaults = {
            "w_top": 28.0,
            "w_shoulder": 32.0,
            "w_neck": 18.0,
            "w_base": 32.0,
            "h_base_top": 16.0,
            "h_neck_len": 19.0,
            "h_shoulder_top_r": 49.3,
            "h_shoulder_top_l": 40.0,
            "h_total_r": 56.35,
            "h_total_l": 53.56,
            "chamfer_size": 6.3,
            "r_fillet": 2.0,
            "install_angle": 26.0,
            "blade_count": 136,
            "root_radius": 433.7,
            "center_distance": 22.69,
            "has_shroud": True,
            "shroud_width": 32.0,
            "shroud_top_height": 207.3,
            "shroud_height_r": 198.93,
            "shroud_height_l": 193.66,
        }
        self.root_section_keys = [
            "w_top",
            "w_shoulder",
            "w_neck",
            "w_base",
            "h_base_top",
            "h_neck_len",
            "h_shoulder_top_r",
            "h_shoulder_top_l",
            "h_total_r",
            "h_total_l",
            "chamfer_size",
            "r_fillet",
        ]
        self.root_extra_keys = ["center_distance"]
        self.root_shroud_keys = [
            "shroud_width",
            "shroud_top_height",
            "shroud_height_r",
            "shroud_height_l",
        ]
        self.root_bool_keys = ["has_shroud"]
        self.root_assembly_keys = ["install_angle", "root_radius", "blade_count", "center_distance"]

        # 添加叶根数值参数输入框
        def add_root_param(layout, key, label, min_val=0.0, max_val=10000.0, decimals=3, step=0.1):
            # 创建数值输入控件并注册到输入字典
            spin = QDoubleSpinBox()
            spin.setRange(min_val, max_val)
            spin.setDecimals(decimals)
            spin.setSingleStep(step)
            spin.setValue(root_defaults[key])
            spin.setStyleSheet(self.styles['input'])
            spin.setFont(child_font)
            self._disable_spinbox_wheel(spin)
            layout.addRow(mk_lbl(label), spin)
            self.root_inputs[key] = spin
            self.root_defaults[key] = root_defaults[key]
            return spin

        # 添加叶根布尔参数（复选框）
        def add_root_flag(layout, key, label):
            # 创建复选框并写入默认值
            checkbox = QCheckBox()
            checkbox.setChecked(bool(root_defaults[key]))
            checkbox.setFont(child_font)
            layout.addRow(mk_lbl(label), checkbox)
            self.root_inputs[key] = checkbox
            self.root_defaults[key] = bool(root_defaults[key])
            return checkbox

        root_section_group = QGroupBox("截面参数")
        root_section_group.setStyleSheet(gb_style_large)
        root_section_group.setFont(gb_title_font)
        root_section_layout = QFormLayout()
        root_section_layout.setLabelAlignment(Qt.AlignLeft)
        root_section_layout.setVerticalSpacing(8)

        add_root_param(root_section_layout, "w_top", "顶宽 w_top (mm):")
        add_root_param(root_section_layout, "w_shoulder", "肩宽 w_shoulder (mm):")
        add_root_param(root_section_layout, "w_neck", "颈宽 w_neck (mm):")
        add_root_param(root_section_layout, "w_base", "底宽 w_base (mm):")
        add_root_param(root_section_layout, "h_base_top", "底座高度 h_base_top (mm):")
        add_root_param(root_section_layout, "h_neck_len", "颈部长度 h_neck_len (mm):")
        add_root_param(root_section_layout, "h_shoulder_top_r", "右肩高度 h_shoulder_top_r (mm):")
        add_root_param(root_section_layout, "h_shoulder_top_l", "左肩高度 h_shoulder_top_l (mm):")
        add_root_param(root_section_layout, "h_total_r", "右侧总高 h_total_r (mm):")
        add_root_param(root_section_layout, "h_total_l", "左侧总高 h_total_l (mm):")
        add_root_param(root_section_layout, "chamfer_size", "倒角尺寸 chamfer_size (mm):")
        add_root_param(root_section_layout, "r_fillet", "圆角半径 r_fillet (mm):")

        root_section_group.setLayout(root_section_layout)
        root_layout.addWidget(root_section_group)

        root_assembly_group = QGroupBox("装配参数")
        root_assembly_group.setStyleSheet(gb_style_large)
        root_assembly_group.setFont(gb_title_font)
        root_assembly_layout = QFormLayout()
        root_assembly_layout.setLabelAlignment(Qt.AlignLeft)
        root_assembly_layout.setVerticalSpacing(8)

        add_root_param(root_assembly_layout, "install_angle", "安装角 install_angle (°):", min_val=-180.0, max_val=180.0)
        add_root_param(root_assembly_layout, "root_radius", "根半径 root_radius (mm):")
        add_root_param(root_assembly_layout, "blade_count", "叶片数量 blade_count:", min_val=1, max_val=10000, decimals=0, step=1.0)

        add_root_param(root_assembly_layout, "center_distance", "中心距离 center_distance (mm):", min_val=-10000.0, max_val=10000.0)
        root_assembly_group.setLayout(root_assembly_layout)
        root_layout.addWidget(root_assembly_group)

        root_shroud_group = QGroupBox("围带参数")
        root_shroud_group.setStyleSheet(gb_style_large)
        root_shroud_group.setFont(gb_title_font)
        root_shroud_layout = QFormLayout()
        root_shroud_layout.setLabelAlignment(Qt.AlignLeft)
        root_shroud_layout.setVerticalSpacing(8)

        add_root_flag(root_shroud_layout, "has_shroud", "是否包含围带:")
        add_root_param(root_shroud_layout, "shroud_width", "围带宽度 shroud_width (mm):")
        add_root_param(root_shroud_layout, "shroud_top_height", "围带顶边高度 shroud_top_height (mm):")
        add_root_param(root_shroud_layout, "shroud_height_r", "围带右下角高度 shroud_height_r (mm):")
        add_root_param(root_shroud_layout, "shroud_height_l", "围带左下角高度 shroud_height_l (mm):")

        root_shroud_group.setLayout(root_shroud_layout)
        root_layout.addWidget(root_shroud_group)

        # 根据围带开关同步围带参数输入可用性
        def sync_shroud_inputs():
            # 根据是否包含围带启用/禁用输入
            enabled = self.root_inputs["has_shroud"].isChecked()
            for key in self.root_shroud_keys:
                widget = self.root_inputs.get(key)
                if widget is not None:
                    widget.setEnabled(enabled)

        self.root_inputs["has_shroud"].toggled.connect(sync_shroud_inputs)
        sync_shroud_inputs()

        root_layout.addStretch()
        
        # 将内容widget设置到滚动区域
        root_scroll_area.setWidget(root_scroll_content)
        root_outer_layout.addWidget(root_scroll_area)

        self.root_param_groups = [root_section_group, root_assembly_group, root_shroud_group]

        # --- å¶æ ¹/å›´å¸¦ + å¶èº«ç»„åˆæ¨¡å¼ ---
        # åˆ›å»ºç»„åˆé€‰é¡¹å¡ä¸Žå¸ƒå±€
        self.assembly_tab = QWidget()
        assembly_layout = QVBoxLayout(self.assembly_tab)
        assembly_layout.setContentsMargins(0, 15, 0, 0)  # 顶部增加15px间距
        assembly_layout.setSpacing(10)

        # ç»„åˆå¯¼å…¥åŒº
        assembly_import_group = QGroupBox("组合导入（BREP缓存）")
        assembly_import_group.setStyleSheet(gb_style_large)
        assembly_import_group.setFont(gb_title_font)
        assembly_import_layout = QVBoxLayout()
        assembly_import_layout.setSpacing(8)

        self.blade_brep_path_edit = QLineEdit()
        self.blade_brep_path_edit.setReadOnly(True)
        self.blade_brep_path_edit.setPlaceholderText("叶身 BREP 缓存路径...")
        self.blade_brep_path_edit.setStyleSheet(self.styles['input'])

        self.import_blade_brep_btn = QPushButton("导入叶身")
        self.import_blade_brep_btn.setCursor(Qt.PointingHandCursor)
        self.import_blade_brep_btn.setStyleSheet(self.styles['btn_std'])
        self.import_blade_brep_btn.clicked.connect(self.import_blade_brep)

        row_blade_brep = QHBoxLayout()
        row_blade_brep.addWidget(self.blade_brep_path_edit)
        row_blade_brep.addWidget(self.import_blade_brep_btn)
        assembly_import_layout.addLayout(row_blade_brep)

        self.root_brep_path_edit = QLineEdit()
        self.root_brep_path_edit.setReadOnly(True)
        self.root_brep_path_edit.setPlaceholderText("叶根/围带 BREP 缓存路径...")
        self.root_brep_path_edit.setStyleSheet(self.styles['input'])

        self.import_root_brep_btn = QPushButton("导入叶根围带")
        self.import_root_brep_btn.setCursor(Qt.PointingHandCursor)
        self.import_root_brep_btn.setStyleSheet(self.styles['btn_std'])
        self.import_root_brep_btn.clicked.connect(self.import_root_shroud_brep)

        row_root_brep = QHBoxLayout()
        row_root_brep.addWidget(self.root_brep_path_edit)
        row_root_brep.addWidget(self.import_root_brep_btn)
        assembly_import_layout.addLayout(row_root_brep)

        self.assembly_brep_path_edit = QLineEdit()
        self.assembly_brep_path_edit.setReadOnly(True)
        self.assembly_brep_path_edit.setPlaceholderText("组合模型 BREP 路径...")
        self.assembly_brep_path_edit.setStyleSheet(self.styles['input'])

        self.import_assembly_brep_btn = QPushButton("导入组合模型")
        self.import_assembly_brep_btn.setCursor(Qt.PointingHandCursor)
        self.import_assembly_brep_btn.setStyleSheet(self.styles['btn_std'])
        self.import_assembly_brep_btn.clicked.connect(self.import_assembly_brep)

        row_assembly_brep = QHBoxLayout()
        row_assembly_brep.addWidget(self.assembly_brep_path_edit)
        row_assembly_brep.addWidget(self.import_assembly_brep_btn)
        assembly_import_layout.addLayout(row_assembly_brep)

        assembly_import_group.setLayout(assembly_import_layout)
        assembly_layout.addWidget(assembly_import_group)

        # ç»„åˆæ“ä½œåŒº
        assembly_action_group = QGroupBox("组合操作")
        assembly_action_group.setStyleSheet(gb_style_large)
        assembly_action_group.setFont(gb_title_font)
        assembly_action_layout = QVBoxLayout()
        assembly_action_layout.setSpacing(8)

        self.assembly_brep_path_edit = QLineEdit()
        self.assembly_brep_path_edit.setReadOnly(True)
        self.assembly_brep_path_edit.setPlaceholderText("组合结果 BREP 缓存路径...")
        self.assembly_brep_path_edit.setStyleSheet(self.styles['input'])
        assembly_action_layout.addWidget(self.assembly_brep_path_edit)

        self.combine_brep_btn = QPushButton("组合并去除相交")
        self.combine_brep_btn.setCursor(Qt.PointingHandCursor)
        self.combine_brep_btn.setStyleSheet(self.styles['btn_h_success'])
        self.combine_brep_btn.clicked.connect(self.combine_blade_root_shroud)
        assembly_action_layout.addWidget(self.combine_brep_btn)

        self.build_assembly_fillet_controls(assembly_action_layout, child_font)

        assembly_action_group.setLayout(assembly_action_layout)
        assembly_layout.addWidget(assembly_action_group)
        assembly_layout.addStretch()

        # åˆå§‹åŒ–ç¼“å­˜è·¯å¾„æ˜¾ç¤º
        self._sync_assembly_path_edits()

        # --- 通用操作区（叶身 + 叶根） ---
        action_group = QGroupBox("生成与操作")
        action_group.setStyleSheet(gb_style_large)
        action_group.setFont(gb_title_font)
        action_layout = QVBoxLayout()
        action_layout.setSpacing(10)

        # 主要生成按钮
        self.gen_btn = QPushButton("生成 3D 模型")
        self.gen_btn.setCursor(Qt.PointingHandCursor)
        self.gen_btn.setStyleSheet(self.styles['btn_h_success'])
        self.gen_btn.clicked.connect(self.generate_current_model)
        action_layout.addWidget(self.gen_btn)

        # 工具栏（自动标注/重置）
        row_tools = QHBoxLayout()
        row_tools.setSpacing(10)
        
        btn_magenta = """
            QPushButton {
                background-color: #c71585; 
                color: white;
                border: none;
                border-radius: 4px;
                padding: 8px;
                font-weight: bold;
                font-size: 10pt;
            }
            QPushButton:hover { background-color: #d02090; }
            QPushButton:pressed { background-color: #a01060; }
        """
        
        self.auto_dim_btn = QPushButton("自动标注 (PMI)")
        self.auto_dim_btn.setMinimumHeight(38)
        self.auto_dim_btn.setStyleSheet(btn_magenta)
        self.auto_dim_btn.clicked.connect(self.auto_dimension_current)
        
        self.reset_btn = QPushButton("重置参数")
        self.reset_btn.setMinimumHeight(38)
        self.reset_btn.setStyleSheet(btn_magenta)
        self.reset_btn.clicked.connect(self.reset_current_defaults)
        
        row_tools.addWidget(self.auto_dim_btn)
        row_tools.addWidget(self.reset_btn)
        action_layout.addLayout(row_tools)

        # 保存区（保存 STEP/保存参数）
        row_save = QHBoxLayout()
        row_save.setSpacing(10)
        
        btn_blue = """
            QPushButton {
                background-color: #007acc; 
                color: white; 
                border: none;
                border-radius: 4px;
                padding: 8px;
                font-weight: bold;
                font-size: 10pt;
            }
            QPushButton:hover { background-color: #008be0; }
            QPushButton:pressed { background-color: #005a9e; }
        """
        
        self.save_step_btn = QPushButton("保存 STEP")
        self.save_step_btn.setMinimumHeight(38)
        self.save_step_btn.setStyleSheet(btn_blue)
        self.save_step_btn.clicked.connect(self.save_current_step)
        
        self.save_params_btn = QPushButton("保存参数")
        self.save_params_btn.setMinimumHeight(38)
        self.save_params_btn.setStyleSheet(btn_blue)
        self.save_params_btn.clicked.connect(self.save_current_params)
        
        row_save.addWidget(self.save_step_btn)
        row_save.addWidget(self.save_params_btn)
        action_layout.addLayout(row_save)

        # 技术要求输入区
        note_group = QFrame()
        note_layout = QVBoxLayout(note_group)
        note_layout.setContentsMargins(0, 10, 0, 0)
        note_layout.setSpacing(5)
        
        lbl_req = QLabel("技术要求 / 注释:")
        lbl_req.setStyleSheet("color: #ccc; font-weight: bold;")
        note_layout.addWidget(lbl_req)
        
        self.note_area = QTextEdit()
        self.note_area.setPlaceholderText("在此输入技术要求或注释...")
        self.note_area.setMaximumHeight(80)
        self.note_area.setStyleSheet(self.styles['input'])
        note_layout.addWidget(self.note_area)
        
        # 警告按钮样式（深红 + 透明）
        warn_style = """
            QPushButton {
                background-color: rgba(139, 0, 0, 180); 
                color: #ffd0d0;
                border: 1px solid #a00000;
                border-radius: 4px;
                padding: 6px 10px;
                font-weight: bold;
            }
            QPushButton:hover { background-color: rgba(178, 34, 34, 200); }
            QPushButton:pressed { background-color: rgba(100, 0, 0, 200); }
        """

        self.apply_note_btn = QPushButton("更新注释")
        self.apply_note_btn.setStyleSheet(self.styles['btn_std'])
        self.apply_note_btn.clicked.connect(self.apply_note_current)
        
        self.clear_note_btn = QPushButton("清空注释")
        self.clear_note_btn.setStyleSheet(warn_style)
        self.clear_note_btn.clicked.connect(self.clear_note_current)
        
        row_note_ctrl = QHBoxLayout()
        row_note_ctrl.setSpacing(10)
        row_note_ctrl.addWidget(self.apply_note_btn, 1)
        row_note_ctrl.addWidget(self.clear_note_btn, 1)
        
        note_layout.addLayout(row_note_ctrl)
        
        action_layout.addWidget(note_group)

        action_group.setLayout(action_layout)
        lp_container.addWidget(action_group)
        lp_container.addStretch()

        # 初始化分析特征标签页
        self.setup_feature_ui()

        self.mode_tabs.addTab(self.airfoil_tab, "叶身设计")
        self.mode_tabs.addTab(self.root_tab, "叶根设计")
        self.mode_tabs.addTab(self.assembly_tab, "组合装配")
        self.mode_tabs.addTab(self.feature_tab, "分析识别")
        self.root_type_combo.currentTextChanged.connect(self._on_root_type_changed)
        self._on_root_type_changed(self.root_type_combo.currentText())

        # --- 右侧面板：3D 视图与叠加控件 ---
        right_panel = QFrame()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(0)
        
        # 顶部工具条
        tool_bar = QFrame()
        tool_bar.setStyleSheet(f"background-color: {self.theme['bg_panel']}; border-bottom: 1px solid {self.theme['border']};")
        tool_bar.setMaximumHeight(50)
        tool_layout = QHBoxLayout(tool_bar)
        tool_layout.setContentsMargins(10, 6, 10, 6)
        tool_layout.setSpacing(12)

        # 工具条按钮样式
        tb_style = """
            QPushButton {
                background-color: transparent;
                color: #ccc;
                border: 1px solid transparent;
                border-radius: 4px;
                padding: 5px 12px;
                font-weight: bold;
            }
            QPushButton:hover { background-color: #3e3e42; }
            QPushButton:checked { background-color: #007acc; color: white; border: 1px solid #005a9e; }
        """
        
        # 模式按钮组
        self.select_tool_btn = QPushButton("⬚ 选择模式")
        self.select_tool_btn.setCheckable(True)
        self.select_tool_btn.setChecked(True)  # 默认选中
        self.select_tool_btn.setStyleSheet(tb_style)
        self.select_tool_btn.clicked.connect(lambda: self.set_interaction_mode("select"))
        
        self.measure_tool_btn = QPushButton("📐 测量模式")
        self.measure_tool_btn.setCheckable(True)
        self.measure_tool_btn.setStyleSheet(tb_style)
        self.measure_tool_btn.clicked.connect(lambda: self.set_interaction_mode("dim_wait_p1"))
        
        tool_layout.addWidget(self.select_tool_btn)
        tool_layout.addWidget(self.measure_tool_btn)
        
        # 分隔线
        div = QFrame(); div.setFrameShape(QFrame.VLine); div.setStyleSheet("color: #444;")
        tool_layout.addWidget(div)

        # 测量子选项
        self.measure_len_btn = QPushButton("长度")
        self.measure_dia_btn = QPushButton("直径")
        self.measure_rad_btn = QPushButton("半径")
        self.measure_ang_btn = QPushButton("角度")
        
        sub_style = """
            QPushButton {
                background-color: #2d2d30; color: #aaa; border: 1px solid #3e3e42; border-radius: 3px; padding: 3px 8px; font-size: 9pt;
            }
            QPushButton:hover { background-color: #3e3e42; color: white; }
            QPushButton:checked { background-color: #0e639c; color: white; border-color: #007acc; }
        """
        
        for btn in (self.measure_len_btn, self.measure_dia_btn, self.measure_rad_btn, self.measure_ang_btn):
            btn.setCheckable(True)
            btn.setAutoExclusive(True)
            btn.setStyleSheet(sub_style)
            tool_layout.addWidget(btn)
            
        self.measure_len_btn.setChecked(True)
        self.measure_len_btn.clicked.connect(lambda: self.set_measure_type("length"))
        self.measure_dia_btn.clicked.connect(lambda: self.set_measure_type("diameter"))
        self.measure_rad_btn.clicked.connect(lambda: self.set_measure_type("radius"))
        self.measure_ang_btn.clicked.connect(lambda: self.set_measure_type("angle"))

        # 清空按钮（警告样式）
        self.clear_all_btn = QPushButton("清空所有标注")
        self.clear_all_btn.setStyleSheet(warn_style.replace("padding: 6px", "padding: 4px"))
        self.clear_all_btn.setToolTip("清除所有尺寸标注和技术要求")
        self.clear_all_btn.clicked.connect(self.clear_all_annotations)
        tool_layout.addWidget(self.clear_all_btn)

        tool_layout.addStretch()  # 将工具组推到左侧
        
        right_layout.addWidget(tool_bar)

        # 3D 视图画布
        self.canvas = qtViewer3d(right_panel)
        self.canvas.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        right_layout.addWidget(self.canvas)

        # 底部注释区域（保留以便扩展）
        # note_pane = QFrame()
        # note_pane.setMaximumHeight(90)
        # note_pane.setStyleSheet(f"background-color: {self.theme['bg_panel']}; border-top: 1px solid {self.theme['border']};")
        # np_layout = QHBoxLayout(note_pane)
        # np_layout.setContentsMargins(10, 10, 10, 10)
        
        # self.note_area = QTextEdit()
        # self.note_area.setPlaceholderText("在此处输入技术要求或注释，然后点击上方 '更新注释' ...")
        # self.note_area.setStyleSheet(self.styles['input'])
        # np_layout.addWidget(self.note_area)
        
        # right_layout.addWidget(note_pane)

        # 底部系统日志区（从左侧移入）
        log_pane = QFrame()
        log_pane.setMaximumHeight(120)
        log_pane.setStyleSheet(f"background-color: {self.theme['bg_panel']}; border-top: 1px solid {self.theme['border']};")
        log_layout = QVBoxLayout(log_pane)
        log_layout.setContentsMargins(10, 5, 10, 5)
        
        lbl_log = QLabel("系统日志")
        lbl_log.setStyleSheet("color: #888; font-size: 8pt; font-weight: bold; margin-bottom: 2px;")
        
        self.log_area = QTextEdit()
        self.log_area.setReadOnly(True)
        self.log_area.setStyleSheet("""
            background-color: #1e1e1e; 
            color: #ccc; 
            border: 1px solid #3e3e42; 
            font-family: Consolas; 
            font-size: 8pt;
        """)
        
        log_layout.addWidget(lbl_log)
        log_layout.addWidget(self.log_area)
        
        right_layout.addWidget(log_pane)

        # 将左右面板加入分隔条
        splitter.addWidget(left_panel)
        splitter.addWidget(right_panel)
        splitter.setSizes([420, 900])
        splitter.setCollapsible(0, False)
        splitter.setCollapsible(1, False)
        
        # 初始化三维视图
        self.canvas.InitDriver()
        self.display = self.canvas._display
        # 深色渐变背景（深灰到浅灰）
        self.display.set_bg_gradient_color([30, 30, 30], [80, 84, 90])
        self._refresh_view_decorations()
        QTimer.singleShot(0, self._refresh_view_decorations)
        # 初始化标注与交互状态
        self.manual_dim_meta = []
        self.manual_dim_objects = []
        self.manual_dim_map = {}
        self.auto_dim_objects = []
        self.auto_dim_map = {}
        self.auto_plane_objects = []
        self.dim_pick_points = []
        self.dim_pick_edges = []
        self.measure_type = "length"
        self.current_interaction_mode = "select"
        self.last_selected_interactive = None
        # 绑定交互事件
        self.canvas.installEventFilter(self)
        self.set_interaction_mode("select")
        if hasattr(self.canvas, "sig_topods_selected"):
            self.canvas.sig_topods_selected.connect(self.on_pick_shapes)

        # 初始提示信息
        self.log("Ready. Import Excel data and set spacing/stagger references.")

    # 判断当前是否处于叶根设计模式
    def _is_root_mode(self):
        return self.mode_tabs.currentWidget() is self.root_tab

    # åˆ¤æ–­å½“å‰æ˜¯å¦å¤„äºŽç»„åˆè£…é…æ¨¡å¼
    def _is_assembly_mode(self):
        return self.mode_tabs.currentWidget() is self.assembly_tab

    # 根据当前模式生成对应模型
    def generate_current_model(self):
        if self._is_assembly_mode():
            QMessageBox.information(self, "提示", "组合模式请使用“组合并去除相交”按钮。")
            return
        if self._is_root_mode():
            self.generate_root_model()
        else:
            self.generate_model()

    # 根据当前模式恢复默认参数
    def reset_current_defaults(self):
        if self._is_assembly_mode():
            QMessageBox.information(self, "提示", "组合模式无需重置参数。")
            return
        if self._is_root_mode():
            self.reset_root_defaults()
        else:
            self.reset_defaults()

    # 触发当前模式的自动标注
    def auto_dimension_current(self):
        if self._is_assembly_mode():
            if hasattr(self, "auto_dimension_assembly"):
                self.auto_dimension_assembly()
            else:
                QMessageBox.information(self, "提示", "未找到组合标注功能。")
            return
        if self._is_root_mode():
            QMessageBox.information(self, "提示", "叶根模式暂不支持自动标注。")
            return
        self.auto_dimension()

    # 保存当前模式的 STEP 文件
    def save_current_step(self):
        if self._is_assembly_mode():
            assembly_shape = getattr(self, "assembly_combined_shape", None)
            if assembly_shape is None:
                QMessageBox.information(self, "提示", "请先执行组合并去除相交。")
                return

            def _check_closed_valid_solid(shape):
                """返回 (is_ok, reason, free_edges, brep_valid)。"""
                if shape is None:
                    return False, "shape is None", -1, False
                try:
                    from OCC.Core.TopAbs import TopAbs_SOLID, TopAbs_SHELL, TopAbs_EDGE, TopAbs_FACE
                    from OCC.Core.TopExp import TopExp_Explorer, topexp_MapShapesAndAncestors
                    from OCC.Core.TopTools import (
                        TopTools_IndexedDataMapOfShapeListOfShape,
                        TopTools_ListIteratorOfListOfShape,
                    )
                    from OCC.Core.BRepCheck import BRepCheck_Analyzer
                    from OCC.Core.BRepGProp import brepgprop_VolumeProperties
                    from OCC.Core.GProp import GProp_GProps
                    from core.algo.fillet_algo import _sb_indexed_map_extent
                except Exception as exc:
                    return False, f"solid check import failed: {exc}", -1, False

                try:
                    shape_type = int(shape.ShapeType())
                except Exception:
                    return False, "invalid shape object", -1, False

                if shape_type != int(TopAbs_SOLID):
                    return False, f"shape_type={shape_type} (expected SOLID=2)", -1, False

                free_edges = -1
                non_manifold_edges = -1
                shell_count = 0
                try:
                    exp_shell = TopExp_Explorer(shape, TopAbs_SHELL)
                    while exp_shell.More():
                        shell_count += 1
                        exp_shell.Next()
                except Exception:
                    shell_count = 0

                try:
                    efm = TopTools_IndexedDataMapOfShapeListOfShape()
                    topexp_MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, efm)
                    free_cnt = 0
                    non_manifold_cnt = 0
                    for idx in range(1, _sb_indexed_map_extent(efm) + 1):
                        fc = 0
                        it = TopTools_ListIteratorOfListOfShape(efm.FindFromIndex(idx))
                        while it.More():
                            fc += 1
                            it.Next()
                        if fc == 1:
                            free_cnt += 1
                        elif fc > 2:
                            non_manifold_cnt += 1
                    free_edges = int(free_cnt)
                    non_manifold_edges = int(non_manifold_cnt)
                except Exception:
                    free_edges = -1
                    non_manifold_edges = -1

                try:
                    brep_valid = bool(BRepCheck_Analyzer(shape).IsValid())
                except Exception:
                    brep_valid = False

                volume_mass = -1.0
                try:
                    mass_props = GProp_GProps()
                    brepgprop_VolumeProperties(shape, mass_props)
                    volume_mass = float(mass_props.Mass())
                except Exception:
                    volume_mass = -1.0

                if (
                    free_edges == 0
                    and non_manifold_edges == 0
                    and shell_count == 1
                    and brep_valid
                    and volume_mass > 1.0e-6
                ):
                    return True, "ok", free_edges, brep_valid
                return (
                    False,
                    "shells={shells}, free_edges={free}, non_manifold={nm}, "
                    "brep_valid={valid}, volume={vol:.6f}".format(
                        shells=shell_count,
                        free=free_edges,
                        nm=non_manifold_edges,
                        valid=brep_valid,
                        vol=volume_mass,
                    ),
                    free_edges,
                    brep_valid,
                )

            def _normalize_closed_solid(shape):
                """
                Export-time normalization:
                - orient closed solid
                - enforce same-parameter edges
                - rebuild triangulation to avoid visual crack artifacts
                """
                if shape is None:
                    return shape
                try:
                    from OCC.Core.BRepLib import breplib_OrientClosedSolid, breplib_SameParameter
                    from OCC.Core.BRepTools import breptools_Clean
                    from OCC.Core.BRepMesh import BRepMesh_IncrementalMesh
                    from OCC.Core.ShapeFix import ShapeFix_Solid
                except Exception:
                    return shape

                candidate = shape
                try:
                    breplib_OrientClosedSolid(candidate)
                except Exception:
                    pass
                try:
                    breplib_SameParameter(candidate, 1.0e-5, True)
                except Exception:
                    pass
                try:
                    sf = ShapeFix_Solid()
                    sf.Init(candidate)
                    sf.Perform()
                    fixed = sf.Solid()
                    if fixed is not None:
                        candidate = fixed
                except Exception:
                    pass
                try:
                    breptools_Clean(candidate)
                except Exception:
                    pass
                try:
                    mesher = BRepMesh_IncrementalMesh(candidate, 0.15, False, 0.35, True)
                    mesher.Perform()
                except Exception:
                    pass
                return candidate

            # 导出前强制实心化：若当前不是闭合有效 Solid，则自动执行一次实体化流程。
            ok_solid, reason, free_edges, brep_valid = _check_closed_valid_solid(assembly_shape)
            if not ok_solid:
                self.log(
                    "组合 STEP 导出前自动实体化触发: "
                    f"{reason}，开始执行 _make_assembly_solid()"
                )
                if hasattr(self, "_make_assembly_solid"):
                    try:
                        self._make_assembly_solid()
                    except Exception as solidify_exc:
                        self.log(f"自动实体化异常: {solidify_exc}")
                else:
                    self.log("未找到 _make_assembly_solid()，无法自动实体化。")

                assembly_shape = getattr(self, "assembly_combined_shape", None)
                ok_solid, reason, free_edges, brep_valid = _check_closed_valid_solid(assembly_shape)
                if not ok_solid:
                    QMessageBox.warning(
                        self,
                        "导出中止",
                        "组合模型仍不是可制造实体，已中止 STEP 导出。\n"
                        f"原因: {reason}\n"
                        "请先修复过渡补面/缝合后再导出。",
                    )
                    self.log(
                        "组合 STEP 导出中止: 自动实体化后仍不满足闭合实体要求，"
                        f"free_edges={free_edges}, brep_valid={brep_valid}"
                    )
                    return

            normalized_shape = _normalize_closed_solid(assembly_shape)
            ok_norm, reason_norm, free_norm, valid_norm = _check_closed_valid_solid(normalized_shape)
            if ok_norm:
                assembly_shape = normalized_shape
                self.assembly_combined_shape = normalized_shape
                self.log("组合 STEP 导出前已执行实体几何归一化（orientation/same-parameter/mesh）。")
            else:
                self.log(
                    "组合 STEP 导出前几何归一化后检查未通过，保持原实体导出: "
                    f"{reason_norm}, free_edges={free_norm}, brep_valid={valid_norm}"
                )

            self.log("组合 STEP 导出检查通过: 已是闭合有效 Solid，开始写出 STEP。")
            self.save_step_file(
                shape=assembly_shape,
                default_name_prefix="BladeAssembly",
                include_pmi=False,
                force_single_part=True,
            )
            return
        if self._is_root_mode():
            self.save_root_step()
        else:
            self.save_step_file()

    # 保存当前模式的参数文件
    def save_current_params(self):
        if self._is_assembly_mode():
            QMessageBox.information(self, "提示", "组合模式暂无参数保存。")
            return
        if self._is_root_mode():
            self.save_root_params()
        else:
            self.save_params_file()

    # 应用当前模式的技术要求/注释
    def apply_note_current(self):
        if self._is_assembly_mode():
            QMessageBox.information(self, "提示", "组合模式不支持技术要求注释。")
            return
        if self._is_root_mode():
            QMessageBox.information(self, "提示", "叶根模式暂不支持注释。")
            return
        self.apply_manual_note()

    # 清空技术要求/注释文本
    def clear_note_current(self):
        self.clear_manual_note()

    # 重置叶根参数到默认值
    def reset_root_defaults(self):
        # 遍历叶根输入控件并恢复默认值
        for key, value in self.root_defaults.items():
            widget = self.root_inputs.get(key)
            if widget is None:
                continue
            if hasattr(widget, "setChecked"):
                widget.setChecked(bool(value))
            elif hasattr(widget, "setValue"):
                widget.setValue(value)
        self.log("已重置为叶根默认参数。")

    # 保存叶根设计参数到文本文件
    def save_root_params(self):
        # 汇总当前叶根参数
        root_params = {}
        for key in self.root_section_keys + self.root_extra_keys + self.root_shroud_keys:
            root_params[key] = float(self.root_inputs[key].value())
        has_shroud = bool(self.root_inputs["has_shroud"].isChecked())
        root_params["has_shroud"] = has_shroud
        install_angle = float(self.root_inputs["install_angle"].value())
        blade_count = int(round(self.root_inputs["blade_count"].value()))
        root_radius = float(self.root_inputs["root_radius"].value())

        # 弹出保存对话框
        options = QFileDialog.Options()
        file_path, _ = QFileDialog.getSaveFileName(
            self,
            "保存叶根参数",
            "blade_root_params.txt",
            "Text Files (*.txt);;All Files (*)",
            options=options,
        )
        if not file_path:
            self.log("已取消保存叶根参数。")
            return

        try:
            # 写入参数内容
            with open(file_path, "w", encoding="utf-8") as f:
                f.write("=== 叶根设计参数 ===\n\n")
                f.write("1. 截面参数\n")
                f.write(f"   顶宽 w_top (mm): {root_params['w_top']:.6f}\n")
                f.write(f"   肩宽 w_shoulder (mm): {root_params['w_shoulder']:.6f}\n")
                f.write(f"   颈宽 w_neck (mm): {root_params['w_neck']:.6f}\n")
                f.write(f"   底宽 w_base (mm): {root_params['w_base']:.6f}\n")
                f.write(f"   底座高度 h_base_top (mm): {root_params['h_base_top']:.6f}\n")
                f.write(f"   颈部长度 h_neck_len (mm): {root_params['h_neck_len']:.6f}\n")
                f.write(f"   右肩高度 h_shoulder_top_r (mm): {root_params['h_shoulder_top_r']:.6f}\n")
                f.write(f"   左肩高度 h_shoulder_top_l (mm): {root_params['h_shoulder_top_l']:.6f}\n")
                f.write(f"   右侧总高 h_total_r (mm): {root_params['h_total_r']:.6f}\n")
                f.write(f"   左侧总高 h_total_l (mm): {root_params['h_total_l']:.6f}\n")
                f.write(f"   倒角尺寸 chamfer_size (mm): {root_params['chamfer_size']:.6f}\n")
                f.write(f"   圆角半径 r_fillet (mm): {root_params['r_fillet']:.6f}\n")

                f.write("\n2. 装配参数\n")
                f.write(f"   安装角 install_angle (°): {install_angle:.6f}\n")
                f.write(f"   叶片数量 blade_count: {blade_count}\n")
                f.write(f"   根半径 root_radius (mm): {root_radius:.6f}\n")
                f.write(f"   中心距离 center_distance (mm): {root_params['center_distance']:.6f}\n")

                f.write("\n3. 围带参数\n")
                f.write(f"   是否包含围带: {'是' if has_shroud else '否'}\n")
                if has_shroud:
                    f.write(f"   围带宽度 shroud_width (mm): {root_params['shroud_width']:.6f}\n")
                    f.write(f"   围带顶边高度 shroud_top_height (mm): {root_params['shroud_top_height']:.6f}\n")
                    f.write(f"   围带右下角高度 shroud_height_r (mm): {root_params['shroud_height_r']:.6f}\n")
                    f.write(f"   围带左下角高度 shroud_height_l (mm): {root_params['shroud_height_l']:.6f}\n")
            self.log(f"叶根参数保存成功: {file_path}")
        except Exception as exc:
            self.log(f"叶根参数保存失败: {exc}")

    # 保存叶根模型 STEP 文件
    def save_root_step(self):
        root_shape = getattr(self, "current_root_shape", None)
        if root_shape is None:
            self.log("请先生成叶根模型再保存 STEP。")
            return
        self.save_step_file(
            shape=root_shape,
            default_name_prefix="BladeRoot",
            include_pmi=False,
        )

    # 切换叶根类型时更新界面可用状态
    def _on_root_type_changed(self, _text):
        root_type = self.root_type_combo.currentData()
        label = self.root_type_combo.currentText()
        is_t_type = root_type == "t_type"
        # 仅 T 型支持完整参数输入
        for group in getattr(self, "root_param_groups", []):
            group.setEnabled(is_t_type)
        if not is_t_type:
            QMessageBox.information(self, "提示", f"{label}暂未实现。")

    # 生成叶根模型并显示
    def generate_root_model(self):
        root_type = self.root_type_combo.currentData()
        root_label = self.root_type_combo.currentText()
        if root_type != "t_type":
            QMessageBox.information(self, "提示", f"{root_label}暂未实现。")
            return

        self.log("正在生成叶根...")
        try:
            # 收集叶根参数
            root_params = {}
            for key in self.root_section_keys + self.root_extra_keys + self.root_shroud_keys:
                root_params[key] = float(self.root_inputs[key].value())
            has_shroud = bool(self.root_inputs["has_shroud"].isChecked())
            root_params["has_shroud"] = has_shroud
            install_angle = float(self.root_inputs["install_angle"].value())
            blade_count = int(round(self.root_inputs["blade_count"].value()))
            root_radius = float(self.root_inputs["root_radius"].value())
            root_shape, structured_model, root_meta = build_structured_root_shape(
                root_params=root_params,
                install_angle=install_angle,
                blade_count=blade_count,
                root_radius=root_radius,
                tolerance=1.0e-4,
                logger=self.log,
            )
            # 生成叶根形体
        except Exception as exc:
            self.log(f"叶根生成失败: {exc}")
            QMessageBox.critical(self, "叶根错误", f"叶根生成失败: {exc}")
            return

        try:
            # 清空并显示新的叶根模型
            self.display.EraseAll()
            self._refresh_view_decorations()
            ais_list = self.display.DisplayShape(root_shape, update=True, color="GOLD", transparency=0.1)
            if not isinstance(ais_list, list):
                ais_list = [ais_list] if ais_list else []
            for ais in ais_list:
                self._apply_black_edges(ais)
                try:
                    self.display.Context.Redisplay(ais, False)
                except Exception:
                    pass
            self.display.FitAll()
            try:
                self.display.Repaint()
            except Exception:
                pass
            # 更新当前状态
            self.current_shape = root_shape
            self.current_root_shape = root_shape
            self.current_shape_ais = ais_list
            self.current_root_shape_ais = ais_list
            self.current_root_structured_model = structured_model
            self.current_shape_semantic = structured_model.to_semantic_snapshot()
            self.current_root_pipeline = root_meta.get("pipeline")
            self.current_shape_pipeline = root_meta.get("pipeline")
            if root_meta.get("warning_count"):
                self.log(f"Structured 叶根/围带编译 warning: {root_meta['warning_count']}")
                for warning in root_meta.get("warnings", []):
                    self.log(f"OCC warning: {warning}")
            # 自动缓存叶根/围带 BREP
            if hasattr(self, "cache_root_brep"):
                self.cache_root_brep(root_shape)
            self.log("叶根生成完成。")
        except Exception as exc:
            self.log(f"叶根显示失败: {exc}")
            QMessageBox.critical(self, "显示错误", f"叶根显示失败: {exc}")

    # 事件过滤器：处理 3D 画布交互
    def eventFilter(self, obj, event):
        if obj is self.canvas:
            if event.type() == QEvent.MouseMove:
                pass
            elif event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
                if self.current_interaction_mode == "fillet_pick":
                    # 倒圆角选面时接管左键
                    return True
            elif event.type() == QEvent.MouseButtonRelease and event.button() == Qt.LeftButton:
                if self.current_interaction_mode == "fillet_pick":
                    try:
                        if hasattr(self, "pick_fillet_face_at"):
                            self.pick_fillet_face_at(event.pos())
                    except Exception as e:
                        self.log(f"面选择失败: {e}")
                    return True
                if self.current_interaction_mode == "select":
                    return True
                    try:
                        if hasattr(self, "pick_fillet_face_at"):
                            self.pick_fillet_face_at(event.pos())
                    except Exception as e:
                        self.log(f"面选择失败: {e}")
                    return True
                if self.current_interaction_mode == "select":
                    return True
            elif event.type() == QEvent.MouseButtonRelease and event.button() == Qt.RightButton:
                if hasattr(self, "mode") and self.mode == "edge_pick":
                    try:
                        if hasattr(self, "handle_edge_selection"):
                            self.handle_edge_selection(event.pos().x(), event.pos().y())
                    except Exception:
                        pass
                    return True
            elif event.type() == QEvent.KeyPress and (event.key() == Qt.Key_Delete or event.key() == 16777223):
                # Delete 键删除选中标注
                print("[DEBUG] Delete key caught in app.py")
                if self._delete_selected_annotation():
                    return True
                # 即使没有删除内容，也吞掉事件以防止 qtDisplay 报错 "not mapped"
                return True
        
        # 调用父类处理（触发 OCC 原生选择信号）
        res = super().eventFilter(obj, event)
        
        # 后处理：检查背景点击（智能标注确认）
        if event.type() == QEvent.MouseButtonRelease and event.button() == Qt.LeftButton:
            if getattr(self, "current_interaction_mode", "") == "dim_wait_p2":
                # 如果没有触发选择信号（_selection_occurred 为 False），说明点击了背景
                if not getattr(self, "_selection_occurred", False):
                    if hasattr(self, "check_confirm_dimension"):
                        self.check_confirm_dimension()
        
        return res

    # 窗口显示时刷新视图装饰
    def showEvent(self, event):
        super().showEvent(event)
        QTimer.singleShot(0, self._refresh_view_decorations)

    # 窗口尺寸变化时刷新 OCC 视图
    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "display"):
            try:
                view = getattr(self.display, "View", None)
                if view is not None and hasattr(view, "MustBeResized"):
                    view.MustBeResized()
            except Exception:
                pass
            try:
                self.display.Repaint()
            except Exception:
                pass

    # 键盘事件：Delete 删除标注
    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Delete:
            if self._delete_selected_annotation():
                return
        super().keyPressEvent(event)

# GUI 运行入口
def run():
    # 适配高分屏
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)

    # 创建应用与主窗口
    app = QApplication(sys.argv)
    app.setStyle('Fusion')

    window = BladeDesignerApp()
    window.show()

    # 强制一次 resize，确保 OCC 视窗刷新
    window.resize(1201, 801)
    window.resize(1200, 800)

    sys.exit(app.exec_())
