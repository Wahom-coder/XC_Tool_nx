# -*- coding: utf-8 -*-
"""XC 一键编程 - 通用入口（任意零件可直接调用）

用法:
    python xc_one_click.py <零件文件 STEP/PRT> [输出目录]
或:
    set NX_PART=<零件文件>
    python xc_one_click.py

流程（自动完成）:
    NX 清理曲线 -> 优化面 -> 特征识别 -> 最少装夹分析
    -> 包容体毛坯 -> 开粗+特征刀路 -> 过切/干涉校验 -> NC 输出
"""
import os, sys, json, subprocess

NX_JOURNAL = r"D:\software\UG2412\NXBIN\run_journal.exe"
SRC = r"D:\cwh\XC_Tool_nx\webapp\src"
LIB = r"D:\cwh\XC_Tool_nx"
OUTPUT_ROOT = r"D:\cwh\XC_Tool_nx\output"

part = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("NX_PART", "")
if not part or not os.path.exists(part):
    print("ERROR: 零件文件不存在: %s" % part)
    sys.exit(2)

outdir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(
    OUTPUT_ROOT, os.path.splitext(os.path.basename(part))[0])
os.makedirs(outdir, exist_ok=True)

env = os.environ.copy()
env.update({
    "UGII_BASE_DIR": r"D:\software\UG2412",
    "UGII_ROOT_DIR": r"D:\software\UG2412\UGII",
    "SPLM_LICENSE_SERVER": r"C:\ProgramData\Siemens\siemens_SSQ.dat",
    "UGII_LANG": "simpl_chinese",
    "NX_SRC_DIR": SRC,
    "NX_LIB_DIR": LIB,
})
env["PATH"] = r"D:\software\UG2412\UGII;D:\software\UG2412\NXBIN;" + env.get("PATH", "")


def run_journal(script, **kv):
    e = env.copy()
    for k, v in kv.items():
        e[k] = str(v)
    return subprocess.run([NX_JOURNAL, script], env=e, timeout=1800,
                          capture_output=True, text=True,
                          encoding="utf-8", errors="replace")


def load_json(p):
    if os.path.exists(p):
        with open(p, encoding="utf-8") as fh:
            return json.load(fh)
    return {}


# 1) 分析: 清线/优化面/特征/装夹/面片
print("[1/3] NX 分析: 清线 -> 优化面 -> 特征 -> 最少装夹 ...")
report_p = os.path.join(outdir, "report.json")
run_journal(os.path.join(SRC, "nx_journal.py"),
            NX_PART=part, NX_REPORT=report_p,
            NX_MESH_DIR=os.path.join(outdir, "mesh"))
report = load_json(report_p)

# 2) 开粗+特征刀路 (毛坯=包容体)
print("[2/3] NX 刀路: 开粗 + 特征工序 + 校验 + NC ...")
blank = report.get("blank")
rough_p = os.path.join(outdir, "rough.json")
nc_p = os.path.join(outdir, "toolpath.nc")
run_journal(os.path.join(SRC, "nx_rough.py"),
            NX_PART=part, NX_REPORT=rough_p, NX_NC=nc_p,
            NX_BLANK=json.dumps(blank) if blank else "")
rough = load_json(rough_p)

# 3) 汇总
summary = {
    "part": part,
    "outdir": outdir,
    "faces_before_opt": report.get("faces_before_opt"),
    "faces": report.get("faces"),
    "features": report.get("features"),
    "minimum_setups": report.get("minimum_setups"),
    "setups": [s.get("direction") for s in report.get("setups", [])],
    "blank": blank,
    "toolpath": {
        "operations": rough.get("operations"),
        "features": rough.get("features"),
        "gouge_check": rough.get("steps", {}).get("gouge_check"),
        "validation_summary": rough.get("validation_summary"),
        "nc": nc_p if os.path.exists(nc_p) else "",
    },
    "json": {
        "report": report_p,
        "rough": rough_p,
        "face_data": os.path.join(outdir, "mesh", "face_data.json"),
    },
}
summary_p = os.path.join(outdir, "summary.json")
with open(summary_p, "w", encoding="utf-8") as fh:
    json.dump(summary, fh, ensure_ascii=False, indent=2)

print(json.dumps(summary, ensure_ascii=False, indent=2))
print("DONE. summary:", summary_p)
