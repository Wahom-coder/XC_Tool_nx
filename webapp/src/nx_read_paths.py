# -*- coding: utf-8 -*-
"""读取已保存 prt 内全部 CAM 工序刀轨（模圣/任何 NX 编程结果）。
env: NX_PART / NX_REPORT"""
import os, sys, json, time
import NXOpen
import NXOpen.CAM
import NXOpen.UF

PART = os.environ.get("NX_PART", "")
REPORT = os.environ.get("NX_REPORT", "")
out = {"file": os.path.basename(PART), "success": False, "operations": 0,
       "ops_data": [], "time_s": 0}
t0 = time.time()


for _p in (os.environ.get("NX_SRC_DIR", ""), r"D:\cwh\XC_Tool_nx\webapp\src"):
    if _p and _p not in sys.path:
        sys.path.insert(0, _p)
from nx_path_reader import read_path_points   # 1-based / SavePath 顺序 / 圆弧插值 / 绝对坐标

try:
    s = NXOpen.Session.GetSession()
    uf = NXOpen.UF.UFSession.GetUFSession()
    part = s.Parts.OpenBaseDisplay(PART)[0]
    s.Parts.SetDisplay(part, True, True)
    part = s.Parts.Work
    out["name"] = part.Name
    uf.Cam.InitSession()
    setup = part.CAMSetup
    if setup is None:
        raise RuntimeError("no CAM setup in part")
    ops = list(setup.CAMOperationCollection)
    out["op_total"] = len(ops)
    for op in ops:
        oname = getattr(op, "Name", "OP")
        try:
            if op.HasMasterPath():
                op.LoadMasterPath()
        except Exception:
            pass
        try:
            setup.GenerateToolPath([op])
        except Exception:
            pass
        pts, perr = read_path_points(op)
        try:
            st = str(op.GetStatus())
        except Exception:
            st = "?"
        out["ops_data"].append({
            "name": oname, "setup": "", "feature": "",
            "moves": len(pts), "path": pts,
            "points": [[p[0], p[1], p[2]] for p in pts],
            "path_error": perr or ("" if pts else "无已生成刀路(状态 %s)" % st),
            "tool": "", "synthetic": False})
    out["operations"] = sum(1 for o in out["ops_data"] if o["moves"] > 0)
    out["success"] = True
except Exception:
    import traceback
    out["error"] = traceback.format_exc()[-1500:]
finally:
    out["time_s"] = round(time.time() - t0, 1)
    if REPORT:
        with open(REPORT, "w", encoding="utf-8") as fh:
            json.dump(out, fh, ensure_ascii=False, indent=1)
