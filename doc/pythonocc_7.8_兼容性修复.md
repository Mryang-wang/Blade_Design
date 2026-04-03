# pythonocc-core 7.8 兼容性修复

## 更新时间
2025-12-25 20:45

## 问题描述
更新 pythonocc-core 从 7.7.0 到 7.8.1.1 后，程序在点击"自动标注"时会卡死崩溃。所有的几何标注都能正常生成，但文字注释（AIS_TextLabel）生成时程序崩溃。

## 问题原因

### 1. 后端加载参数变化
pythonocc 7.8 版本中，后端字符串格式发生了变化：
- **旧格式**: `'qt-pyqt5'`
- **新格式**: `'pyqt5'`

### 2. AIS_TextLabel 兼容性问题
在 pythonocc 7.8.x 版本中，`AIS_TextLabel` 的使用存在稳定性问题，可能导致程序崩溃。

### 3. 降级失败
尝试将 pythonocc-core 从 7.8.1.1 降级回 7.7.0 失败，原因是依赖包 `qt6-main-6.4.2-h21ac547_5.conda` 下载后解压出错：
```
InvalidArchiveError: Error with archive D:\Anaconda\pkgs\qt6-main-6.4.2-h21ac547_5.conda
failed with error: seeking backwards is not allowed
```

## 临时解决方案

### 1. blade_gui_app.py (第33行)
```python
# 修改前
_load_backend('qt-pyqt5')

# 修改后
_load_backend('pyqt5')
```

### 2. blade_gui_annotations.py - 禁用 AIS_TextLabel
暂时禁用 3D 文字注释功能以避免崩溃：
```python
def apply_manual_note(self):
    # ... 验证代码 ...
    
    # pythonocc 7.8.x has known issues with AIS_TextLabel
    # Temporarily disable 3D text label functionality
    self.last_tech_text = text
    self.manual_note_label = None
    self.log("技术要求已保存（由于 OCC 兼容性问题，3D 注释显示已暂时禁用）。")
```

### 3. blade_export.py - 安全字符串处理
添加了 `_safe_ext_string()` 函数用于 STEP 导出中的字符串处理。

## 当前状态
- **pythonocc-core 版本**: 7.8.1.1 (无法降级)
- **自动标注功能**: 几何标注正常，文字注释显示禁用
- **技术要求文本**: 仍然保存并导出到 STEP 文件

## 后续建议

### 方法1：手动降级（推荐）
在另一台电脑或新环境中尝试：
```bash
conda create -n blade_new python=3.9
conda activate blade_new
conda install -c conda-forge pythonocc-core=7.7.0
```

### 方法2：等待官方修复
关注 pythonocc-core 的更新，等待 AIS_TextLabel 兼容性问题被修复。

### 方法3：使用 pip 安装
某些情况下 pip 可能绕过 conda 的包依赖问题：
```bash
pip install pythonocc-core==7.7.0
```

## 已修改文件列表
1. `blade_gui_app.py` - 后端加载参数
2. `blade_gui_annotations.py` - 禁用 AIS_TextLabel
3. `blade_export.py` - 安全字符串处理
4. `requirements.txt` - 版本说明
