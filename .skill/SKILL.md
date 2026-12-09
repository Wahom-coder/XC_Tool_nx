# Skill: NX CAM Auto Programming (NX 自动编程)

## 概述
从 STEP/PRT 零件 → 自动清理 → 优化 → 特征识别 → 装夹分析 → 创建工序 → 生成刀路 → 输出 NC

## 环境
- NX 2412: D:\software\UG2412
- 许可: C:\ProgramData\Siemens\siemens_SSQ.dat
- Python: NX 内置 3.11（通过 run_journal.exe 或 Alt+F8 调用）
- API: NXOpen.dll (.NET) + ctypes 调用 libufun.dll (C API)

## 关键 API 发现

### 必须用 GUI 的功能
| 操作 | 原因 |
|------|------|
| FBM FindFeatures() | headless 返回 0 |
| AutomaticHoleMachining | 需要 WORKPIECE 有几何 + GUI |
| Edge.GetVertices() | headless 返回空 |

### headless 可用（run_journal.exe 或 Alt+F8）
| API | 用途 |
|-----|------|
| UF_MODL_ask_face_data (ctypes) | 获取面法向/半径/位置 |
| part.CreateCamSetup(template) | 创建 CAM Setup |
| uf.Cam.InitSession() | 初始化 CAM |
| GeometryList.Append(body) | 分配几何到 WORKPIECE |
| CreateMillToolBuilder | 创建刀具 |
| OperationCollection.Create | 创建工序 |
| CAMSetup.GenerateToolPath | 生成刀路 |
| CAMSetup.Postprocess | 后处理 NC |
| OptimizeFaceBuilder | 面优化 |
| UF.Obj.DeleteObject | 删除对象 |

## Python API 注意事项

### 枚举值（Python 关键字冲突）
```python
# NCGroupCollection.UseDefaultName
# Python 中 False/True 是关键字，NX 用 FalseValue/TrueValue
NXOpen.CAM.NCGroupCollectionUseDefaultName.FalseValue  # = 0
NXOpen.CAM.OperationCollectionUseDefaultName.FalseValue  # = 0

# PartUnits
NXOpen.PartUnits.Millimeters  # 注意有 s
```

### 方法调用（positional args, 不支持 keyword args）
```python
# 正确
nc.CreateTool(tool_root, "mill_planar", "MILL", UDN_FALSE, "T01")
# 错误
nc.CreateTool(tool_root, "mill_planar", "MILL", 0, newToolName="T01")
```

### body tag 失效
```python
# WORKPIECE commit 后 body tag 失效，必须重新收集
bodies = [b for b in part.Bodies]  # 重新收集
```

### ctypes 调用 C API（获取面法向）
```python
libufun = ctypes.CDLL(r"D:\software\UG2412\NXBIN\libufun.dll")
ask_face_data = libufun.UF_MODL_ask_face_data
ask_face_data.argtypes = [
    ctypes.c_uint, ctypes.POINTER(ctypes.c_int),
    ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)
]
# 返回: (face_type, point[3], normal[3], box[6], radius, rad_data, normal_reversed)
```

## NX CAM 工序子类型（正确名称）

### mill_contour
CAVITY_MILL, ZLEVEL_PROFILE_STEEP, FIXED_AXIS_GUIDING_CURVES, AREA_MILL, STREAMLINE, 3D_ADAPTIVE_ROUGHING

### mill_planar
FACE_MILL_MIDPASS, FACE_MILL_ZIGZAG, PLANAR_MILL, POCKETING, WALL_PROFILING, FLOOR_FACING

### hole_making
DRILLING, HOLE_MAKING, SPOT_DRILLING, TAPPING, BORING

## 可达性合并规则

```
1. 平面侧壁 (法向⊥Z) → 从 Z 装夹用侧刃铣 → 合并到 Z 装夹
2. 角落缺口 → 合并到 Z 装夹
3. +Z 法向特征 → +Z 装夹直接加工
4. -Z 法向特征 → 翻面 → -Z 装夹
5. Y 向孔 → 立装 → -Y 装夹
6. +Y 向孔 → 翻转立装 → +Y 装夹
```

## 文件清单

| 文件 | 用途 |
|------|------|
| nx_cam_builder.py | 123 个函数底层 API 库 |
| feature_setup_analyzer.py | 通用特征识别+装夹分析 |
| auto_program.py | 一键自动编程框架 |
| one_click_full_pipeline.py | 完整管线 Phase 1 (GUI: 清理+优化+特征+JSON) |
| one_click_analysis.py | 一键分析入口 |

## 完整管线

```
Phase 1 (GUI, Alt+F8):
  STEP → 清理曲线 → 优化面 → CAM Setup → WORKPIECE → FBM 特征识别
  → ctypes 面法向 → 可达性合并 → JSON (feature_setup_mapping.json)
  
Phase 2 (headless):
  JSON → 创建刀具 → 创建工序 → 生成刀路 → 后处理 NC
```

## 使用方法

### 分析任意零件
```python
# 修改 one_click_full_pipeline.py 中:
PART_FILE = r"D:\path\to\part.step"
# 在 NX GUI 中按 Alt+F8 运行
```

### NX 正确操作步骤
1. 打开零件 STEP 文件
2. 应用模块 → 加工
3. Alt+F8 → 选择 one_click_full_pipeline.py → 运行
4. 查看输出 JSON

## 验证过的零件
- ALM350-DP04-J027-V1: 38 面→27 面(优化), 22 特征, 3 装夹
- P-MAX350D-J008-V1吸嘴分流排: 153 面, 8 特征, 1 装夹