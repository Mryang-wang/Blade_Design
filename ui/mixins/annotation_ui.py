# -*- coding: utf-8 -*-
from OCC.Core.AIS import AIS_TextLabel
from OCC.Core.gp import gp_Pnt
from OCC.Core.TCollection import TCollection_ExtendedString

# 注释与尺寸标注的混入实现：负责注释创建、清理与选择处理

# 注释/标注混入：管理手动注释与标注对象
class AnnotationMixin:

    # 移除当前手动注释对象
    def remove_manual_note(self):
        # 获取当前注释对象
        label = getattr(self, "manual_note_label", None)
        if label is None:
            return
        try:
            # 优先使用 Context.Remove
            if hasattr(self.display, "Context"):
                self.display.Context.Remove(label, True)
        except Exception:
            try:
                # 兜底使用 Erase
                self.display.Context.Erase(label, True)
            except Exception:
                pass
        # 清空引用
        self.manual_note_label = None

    # 应用手动注释文本到 3D 场景
    def apply_manual_note(self):
        # 读取文本内容
        text = self.note_area.toPlainText().strip()
        if not text:
            self.remove_manual_note()
            self.last_tech_text = None
            self.log("注释为空，已移除3D注释。")
            return
        # 确认已有模型
        if (
            getattr(self, "current_blade", None) is None
            and getattr(self, "current_structured_blade_model", None) is None
            and getattr(self, "current_shape", None) is None
        ):
            self.log("请先生成 3D 模型后再应用注释。")
            return
        # 先移除旧注释
        self.remove_manual_note()
        try:
            # 估算注释高度位置
            height = self.get_3d_params().get("blade_height", 0.0)
        except Exception:
            height = 0.0
        try:
            # 创建文本标签并显示
            note_label = AIS_TextLabel()
            note_label.SetText(TCollection_ExtendedString(text))
            note_label.SetPosition(gp_Pnt(100.0, 0.0, height * 0.5))
            self.display.Context.Display(note_label, True)
            self._activate_selectable(note_label)
            self.manual_note_label = note_label
            self.last_tech_text = text
            self.log("已更新3D注释。")
        except Exception as e:
            self.log(f"3D注释生成失败: {e}")

    # 清空注释文本与对象
    def clear_manual_note(self):
        # 清空文本框并移除对象
        self.note_area.clear()
        self.last_tech_text = None
        self.remove_manual_note()
        self.log("已清空注释。")

    # 清除所有手动/自动标注对象
    def clear_all_annotations(self):
        # 移除显示中的标注对象
        if hasattr(self, "display"):
            for dim in getattr(self, "manual_dim_objects", []):
                try:
                    self.display.Context.Remove(dim, True)
                except Exception:
                    pass
            for dim in getattr(self, "auto_dim_objects", []):
                try:
                    self.display.Context.Remove(dim, True)
                except Exception:
                    pass
            for plane in getattr(self, "auto_plane_objects", []):
                try:
                    self.display.Context.Remove(plane, True)
                except Exception:
                    pass
        # 重置标注缓存与文本
        self.manual_dim_objects = []
        self.manual_dim_map = {}
        self.manual_dim_meta = []
        self.auto_dim_objects = []
        self.auto_dim_map = {}
        self.auto_plane_objects = []
        self.last_dimension_meta = []
        self.note_area.clear()
        self.last_tech_text = None
        self.remove_manual_note()
        self.log("已清除所有标注。")

    # 激活可选择对象（此处保留占位）
    def _activate_selectable(self, obj):
        # 已禁用：Context.Deactivate 在部分 OCC 版本会触发崩溃
        # 这里直接跳过以避免选择相关问题
        pass

    # 注册自动标注对象及其元数据
    def _register_auto_dim(self, dim, meta):
        # 保存标注对象与元数据映射
        self.auto_dim_objects.append(dim)
        self.auto_dim_map[id(dim)] = meta
        self._activate_selectable(dim)

    # 重新显示手动标注对象
    def _redisplay_manual_annotations(self):
        # 遍历并重新 Display
        for dim in getattr(self, "manual_dim_objects", []):
            try:
                self.display.Context.Display(dim, True)
            except Exception:
                pass

    # 删除当前选中标注或注释
    def _delete_selected_annotation(self):
        # 获取当前选中对象
        interactive = self._get_selected_interactive()
        if interactive is None:
            interactive = getattr(self, "last_selected_interactive", None)
        if interactive is None:
            return False
        # 删除手动注释
        if self._is_same_interactive(interactive, getattr(self, "manual_note_label", None)):
            self.note_area.clear()
            self.last_tech_text = None
            self.remove_manual_note()
            self.log("已删除注释。")
            return True
        # 删除手动尺寸
        dim_obj = self._match_interactive(interactive, getattr(self, "manual_dim_objects", []))
        if dim_obj is not None:
            try:
                self.display.Context.Remove(dim_obj, True)
            except Exception:
                pass
            self.manual_dim_objects = [d for d in self.manual_dim_objects if d is not dim_obj]
            meta = self.manual_dim_map.pop(id(dim_obj), None)
            if meta and meta in self.manual_dim_meta:
                self.manual_dim_meta.remove(meta)
            self.log("已删除尺寸标注。")
            return True
        # 删除自动尺寸
        auto_obj = self._match_interactive(interactive, getattr(self, "auto_dim_objects", []))
        if auto_obj is not None:
            try:
                self.display.Context.Remove(auto_obj, True)
            except Exception:
                pass
            self.auto_dim_objects = [d for d in self.auto_dim_objects if d is not auto_obj]
            meta = self.auto_dim_map.pop(id(auto_obj), None)
            if meta and self.last_dimension_meta and meta in self.last_dimension_meta:
                self.last_dimension_meta.remove(meta)
            self.log("已删除自动标注。")
            return True
        return False
