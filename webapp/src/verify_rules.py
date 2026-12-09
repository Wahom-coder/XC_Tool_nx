# -*- coding: utf-8 -*-
"""模圣规则可行性全面自检（纯 Python，无 NX）。
覆盖：规则模块加载、R1-R8 归类断言、孔/板类全尺寸段覆盖、外形链。
运行: python verify_rules.py  → verify_rules.json
"""
import os, json, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ms_rules
import ms_classify

TPL = os.environ.get("MS_TEMPLATE_DIR", r"D:\software\UG2412\MS_NXTOOLS\Template")
OUT = os.environ.get("VERIFY_OUT", r"D:\cwh\XC_Tool_nx\webapp\verify_rules.json")

results = []


def check(name, ok, detail=""):
    results.append({"name": name, "ok": bool(ok), "detail": detail})


pack = ms_rules.MSRulePack(TPL)

# ---------- 1. 规则模块加载 ----------
check("孔规则段=70", len(pack.hole_sections) == 70,
      "got %d" % len(pack.hole_sections))
check("板类模板段=33", len(pack.frame_sections) == 33,
      "got %d" % len(pack.frame_sections))
check("外形加工链>=3", len(pack.shape_ops) >= 3,
      "%d ops: %s" % (len(pack.shape_ops),
                      ",".join(o["name"] for o in pack.shape_ops)))
check("类别映射=24", len(pack.sys_type_map) == 24,
      "got %d" % len(pack.sys_type_map))
check("操作清单=15", len(pack.opt_opers) == 15, "got %d" % len(pack.opt_opers))
check("刀具清单=15", len(pack.opt_tools) == 15, "got %d" % len(pack.opt_tools))
check("选面颜色规则>=5", len(pack.face_select["colors"]) >= 5,
      str(pack.face_select["colors"]))
check("选面属性规则=2", len(pack.face_select["attrs"]) == 2,
      str(pack.face_select["attrs"]))
check("一键配置=8项", len(pack.config) >= 8, "got %d" % len(pack.config))
check("无加载错误", not pack.errors, str(pack.errors)[:200])

# ---------- 2. R1-R8 归类断言 ----------
def feat(**kw):
    base = {"type": "", "name": "", "is_hole": False, "dia": 0,
            "axis": "", "dom": "+Z", "opening": None,
            "ext3": (10, 10, 10), "part_ext3": (100, 80, 20)}
    base.update(kw)
    return base


c = ms_classify.classify(feat(type="STEP1HOLE", name="Through Hole 1",
                              is_hole=True, dia=5, axis="-Z",
                              ext3=(5, 5, 20)))
check("R1 垂直通孔→+Z", c["setup"] == "+Z" and c["rule"].startswith("R1"),
      "%s %s" % (c["setup"], c["rule"]))

c = ms_classify.classify(feat(type="STEP1HOLE", name="Through Hole 2",
                              is_hole=True, dia=6.5, axis="-Y", dom="-Y",
                              ext3=(6.5, 6.5, 80)))
check("R2+R8 横向通孔→+Y独立装夹",
      c["setup"] == "+Y" and "R2" in c["rule"] and "R8" in c["rule"],
      "%s %s" % (c["setup"], c["rule"]))

c = ms_classify.classify(feat(type="STEP1POCKET", name="Blind Hole 3",
                              is_hole=True, dia=5, axis="+Y", dom="+Y",
                              ext3=(5, 5, 12)))
check("R3+R8 横向盲孔→开口方向",
      c["setup"] == "+Y" and "R3" in c["rule"] and "R8" in c["rule"],
      "%s %s" % (c["setup"], c["rule"]))

c = ms_classify.classify(feat(type="SURFACE_PLANAR_RECTANGULAR",
                              name="Surface Planar 1", dom="+X",
                              ext3=(10, 20, 20)))
check("R4 侧面→+Z侧铣", c["setup"] == "+Z" and c["rule"] == "R4"
      and c["machining"], "%s %s" % (c["setup"], c["rule"]))

c = ms_classify.classify(feat(type="SURFACE_PLANAR_RECTANGULAR",
                              name="Surface Planar 2", dom="+Z"))
check("R5 顶面→+Z面铣", c["setup"] == "+Z" and c["rule"] == "R5",
      "%s %s" % (c["setup"], c["rule"]))

c = ms_classify.classify(feat(type="SURFACE_PLANAR_RECTANGULAR",
                              name="Surface Planar 3", dom="-Z"))
check("R6 底面→+Z不加工", c["setup"] == "+Z" and c["rule"] == "R6"
      and not c["machining"], "%s %s m=%s" % (c["setup"], c["rule"], c["machining"]))

c = ms_classify.classify(feat(type="CORNER_NOTCH_STRAIGHT",
                              name="Corner Notch 1", dom="-Y",
                              ext3=(30, 8, 20)))
check("R7 通槽缺口→+Z", c["setup"] == "+Z" and c["sys_type"] == 14
      and c["rule"] == "R7",
      "%s sys=%s %s" % (c["setup"], c["sys_type"], c["rule"]))

# ---------- 3. 孔规则全尺寸覆盖 ----------
miss = []
total = 0
for dia10 in range(5, 601, 5):
    dia = dia10 / 10.0
    for kw in ({"is_through": True}, {"is_through": False},
               {"is_through": False, "blind_flat": True}):
        total += 1
        sec, ops = ms_rules.match_hole(pack.hole_sections, dia, **kw)
        if sec is None or not ops:
            miss.append((dia, kw))
check("孔全尺寸(0.5-60mm)三段式覆盖", len(miss) <= 0,
      "共%d组合, 缺失%d: %s" % (total, len(miss), miss[:6]))

sec, ops = ms_rules.match_hole(pack.hole_sections, 3.3, is_through=True)
check("Ø3.3通孔链=打点→钻孔→倒角",
      sec is not None and len(ops) >= 2, ms_rules.plan_summary(ops))
sec, ops = ms_rules.match_hole(pack.hole_sections, 38, is_through=True)
check("Ø38通孔链含铣孔",
      sec is not None and any(o["mode"] in (13, 21, 22) for o in ops),
      ms_rules.plan_summary(ops))

# ---------- 4. 板类规则全宽度覆盖 ----------
miss2 = []
for w in range(5, 1001, 5):
    width = w / 10.0
    sec, ops = ms_rules.match_frame(pack.frame_sections, 13,
                                    width=width, subtype=0)
    if sec is None:
        miss2.append(width)
check("板类开放槽宽度(0.5-100mm)覆盖", len(miss2) == 0,
      "缺失%d个: %s" % (len(miss2), miss2[:6]))

# ---------- 5. 外形链 ----------
shape_names = [o["name"] for o in pack.shape_ops]
check("外形链含飞顶面/外形精光",
      any("飞顶面" in n for n in shape_names) and
      any("精" in n for n in shape_names),
      ",".join(shape_names))

ok_all = all(r["ok"] for r in results)
report = {"ok": ok_all, "passed": sum(1 for r in results if r["ok"]),
          "failed": sum(1 for r in results if not r["ok"]),
          "total": len(results), "results": results}
with open(OUT, "w", encoding="utf-8") as fh:
    json.dump(report, fh, ensure_ascii=False, indent=1)
print("passed %d/%d" % (report["passed"], report["total"]))
for r in results:
    if not r["ok"]:
        print("FAIL:", r["name"], r["detail"])
