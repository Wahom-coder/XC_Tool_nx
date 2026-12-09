# XC_Tool_nx — NX CAM 自动编程工具集

## 文件结构

```
D:\cwh\XC_Tool_nx\
├── nx_cam_builder.py           ← 123 个函数底层库（刀具/几何/工序/刀路/后处理）
├── feature_setup_analyzer.py   ← 通用特征识别 + 加工方位分析模块
├── auto_program.py             ← 一键自动编程框架
├── one_click_analysis.py       ← 一键分析入口（改 PART_FILE 即可分析任意零件）
├── webapp\                     ← Web 一键分析：上传 → NX 处理 → 3D 显示
│   ├── app.py                  ← Flask 后端
│   ├── src\nx_journal.py       ← NX：清理曲线→优化面→特征识别→优化后实体面片
│   ├── templates\index.html    ← 3D 显示与面点选
│   └── results\                ← 示例模型
├── README.md
└── output\                     ← JSON 分析结果 + NC 输出
```

## 使用

### 1. Web 一键分析（推荐）

```powershell
Set-Location D:\cwh\XC_Tool_nx\webapp
D:\software\miniconda3\python.exe app.py
# 浏览器打开 http://127.0.0.1:5000
```

上传任意 STEP/IGES/PRT，后端在 NX 中完成：

1. 删除冗余曲线/直线/圆弧/样条
2. 优化面（合并分裂面）
3. 逐面识别加工特征
4. 从**优化后的实体**直接提取面片，生成 3D 预览
5. 输出分析 JSON（面数、特征明细可下载）

3D 预览是可选步骤；取消“3D预览”后只做分析，不影响结果。
预览模型与分析数据来自同一份优化后拓扑，面数一致。

### 2. 一键分析零件（特征识别 + 加工方位 + 特征→装夹映射 → JSON）

```python
# 修改 one_click_analysis.py 中 PART_FILE 路径，然后:
run_journal.exe one_click_analysis.py
```

### 3. 一键自动编程（创建刀具/工序/刀路/NC）

```python
from auto_program import AutoProgram
ap = AutoProgram()
ap.run_one_click(part_file="...", blank={...}, tools=[...], output_nc="...")
```

### 4. 底层 API（123 个函数）

```python
from nx_cam_builder import NXCAMBuilder
cam = NXCAMBuilder()
cam.create_cam_setup("cam_general.opt")
tool = cam.create_mill_tool(name="T01", diameter=10.0)
```

## 依赖

- Siemens NX 2412（安装在 D:\software\UG2412）
- 许可文件: C:\ProgramData\Siemens\siemens_SSQ.dat
- Python: NX 内置 Python 3.11（通过 run_journal.exe 调用）
- Web 后端: D:\software\miniconda3\python.exe（Flask）
