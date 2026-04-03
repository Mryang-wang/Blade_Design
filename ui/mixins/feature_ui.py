# -*- coding: utf-8 -*-
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QWidget, QVBoxLayout, QTreeWidget, QTreeWidgetItem, QMessageBox, QPushButton

from OCC.Core.AIS import AIS_Shape
from OCC.Core.Quantity import Quantity_Color, Quantity_NOC_RED

from core.feature_manager import FeatureRecognizer


class FeatureUiMixin:
    """加工特征识别 UI 扩展。"""

    def setup_feature_ui(self):
        """创建“分析”标签页的特征树与识别按钮。"""
        self.feature_tab = QWidget()
        layout = QVBoxLayout(self.feature_tab)
        layout.setContentsMargins(10, 15, 10, 10)
        layout.setSpacing(8)

        self.feature_recognize_btn = QPushButton("识别特征")
        self.feature_recognize_btn.setCursor(Qt.PointingHandCursor)
        if hasattr(self, "styles") and "btn_std" in self.styles:
            self.feature_recognize_btn.setStyleSheet(self.styles["btn_std"])
        self.feature_recognize_btn.clicked.connect(self.run_feature_recognition)
        layout.addWidget(self.feature_recognize_btn, 0)

        self.feature_tree = QTreeWidget(self.feature_tab)
        self.feature_tree.setColumnCount(2)
        self.feature_tree.setHeaderLabels(["特征名称", "类型"])
        self.feature_tree.header().setStretchLastSection(True)
        self.feature_tree.itemClicked.connect(self.on_feature_clicked)
        layout.addWidget(self.feature_tree, 1)

        self._feature_highlight_ais = None

    def _get_active_shape_for_feature(self):
        """获取当前用于识别/高亮的形体。"""
        for attr in (
            "assembly_combined_shape",
            "current_shape",
            "assembly_blade_shape",
            "assembly_root_shape",
            "current_root_shape",
        ):
            shape = getattr(self, attr, None)
            if shape is not None:
                return shape
        return None

    def run_feature_recognition(self):
        """执行特征识别并填充树状图。"""
        shape = self._get_active_shape_for_feature()
        if shape is None:
            if hasattr(self, "log"):
                self.log("未找到可识别的模型，请先生成或导入形体。")
            QMessageBox.information(self, "提示", "未找到可识别的模型，请先生成或导入。")
            return

        recognizer = FeatureRecognizer()
        features = recognizer.recognize(shape)

        self.feature_tree.clear()
        self._clear_feature_highlight()

        if not features:
            if hasattr(self, "log"):
                self.log("未识别到加工特征。")
            empty_item = QTreeWidgetItem(["未识别到特征", ""])
            self.feature_tree.addTopLevelItem(empty_item)
            return

        for feature in features:
            item = QTreeWidgetItem([feature.name, feature.feature_type])
            item.setData(0, Qt.UserRole, feature)
            self.feature_tree.addTopLevelItem(item)
        self.feature_tree.expandAll()
        if hasattr(self, "log"):
            self.log(f"识别完成：{len(features)} 个特征。")

    def _clear_feature_highlight(self):
        """移除上一次的高亮对象。"""
        context = getattr(self.display, "Context", None) if hasattr(self, "display") else None
        if context and getattr(self, "_feature_highlight_ais", None):
            try:
                context.Remove(self._feature_highlight_ais, True)
            except Exception:
                pass
        self._feature_highlight_ais = None

    def on_feature_clicked(self, item, _column):
        """点击特征时在 3D 视图中高亮。"""
        if item is None:
            return
        feature = item.data(0, Qt.UserRole)
        if feature is None or not hasattr(feature, "faces"):
            return

        self._clear_feature_highlight()

        try:
            compound = feature.to_compound()
            ais = AIS_Shape(compound)
            ais.SetColor(Quantity_Color(Quantity_NOC_RED))
            ais.SetWidth(3.0)
            context = getattr(self.display, "Context", None) if hasattr(self, "display") else None
            if context is None:
                return
            context.Display(ais, True)
            try:
                self.display.Repaint()
            except Exception:
                pass
            self._feature_highlight_ais = ais
        except Exception as exc:
            if hasattr(self, "log"):
                self.log(f"特征高亮失败: {exc}")
