# -*- coding: utf-8 -*-
"""NX journal: 清理冗余曲线 -> 优化面 -> 特征识别 -> 从优化后的实体提取面片
由 run_journal.exe 执行，参数通过环境变量传入:
  NX_PART      输入 STEP/PRT
  NX_REPORT    输出报告 JSON
  NX_MESH_DIR  可选，输出优化后模型的 model.stl + face_data.json
"""
import os, json, sys

import NXOpen
import NXOpen.UF

PART = os.environ.get("NX_PART", "")
REPORT = os.environ.get("NX_REPORT", "")
MESH_DIR = os.environ.get("NX_MESH_DIR", "")

_here = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else ""
_src = os.environ.get("NX_SRC_DIR", _here)
if _src and _src not in sys.path:
    sys.path.insert(0, _src)
from nx_facets import write_facet_mesh, FACE_TYPE_NAMES, face_type_id


def main():
    session = NXOpen.Session.GetSession()
    uf = NXOpen.UF.UFSession.GetUFSession()
    out = {"name": "", "bodies": 0, "faces": 0, "curves_deleted": 0,
           "faces_before_opt": 0, "optimize_ok": False, "features": 0}

    result = session.Parts.OpenBaseDisplay(PART)
    part = result[0]
    session.Parts.SetDisplay(part, True, True)
    part = session.Parts.Work
    out["name"] = part.Name

    bodies = [b for b in part.Bodies]
    faces_before = 0
    for b in bodies:
        faces_before += len(b.GetFaces())
    out["faces_before_opt"] = faces_before

    # 1) 删除冗余曲线/直线/圆弧/样条
    count_del = 0
    seen = set()
    for coll in (part.Curves, part.Lines, part.Arcs, part.Splines):
        for c in coll:
            t = str(c.Tag)
            if t in seen:
                continue
            seen.add(t)
            try:
                uf.Obj.DeleteObject(c.Tag)
                count_del += 1
            except Exception:
                pass
    out["curves_deleted"] = count_del

    # 2) 优化面（合并分裂面，CleanBody）
    faces_list = []
    seen_f = set()
    for b in bodies:
        for f in b.GetFaces():
            t = str(f.Tag)
            if t in seen_f:
                continue
            seen_f.add(t)
            faces_list.append(f)
    if faces_list:
        try:
            fb = part.Features.CreateOptimizeFaceBuilder()
            rule = part.ScRuleFactory.CreateRuleFaceDumb(faces_list)
            fb.FacesToOptimize.AddRules([rule])
            fb.CleanBody = True
            fb.DistanceTolerance = 0.01
            fb.Commit()
            fb.Destroy()
            out["optimize_ok"] = True
        except Exception as e:
            out["optimize_error"] = str(e)

    # 3) 重新收集（优化后原 tag 失效）
    bodies = [b for b in part.Bodies]
    faces = []
    for b in bodies:
        faces.extend(b.GetFaces())
    out["bodies"] = len(bodies)
    out["faces"] = len(faces)

    # 4) 进入加工 + 在优化后的模型上做特征识别（逐面）
    session.ApplicationSwitchImmediate("UG_APP_MANUFACTURING")
    uf.Cam.InitSession()
    try:
        setup = part.CAMSetup
    except Exception:
        part.CreateCamSetup("mill_contour")
        setup = part.CAMSetup

    from collections import Counter
    tc = Counter(FACE_TYPE_NAMES.get(face_type_id(f), str(f.SolidFaceType)) for f in faces)
    feats = []
    seen_names = set()
    feat_objs = []
    for f in faces:
        try:
            sug = setup.FindFeaturesForMachiningSuggestion([f])
            for sf in (list(sug) if sug else []):
                if sf.Name not in seen_names:
                    seen_names.add(sf.Name)
                    feats.append({"name": sf.Name, "type": sf.Type,
                                  "faces": len(sf.GetFaces())})
                    feat_objs.append(sf)
        except Exception:
            pass
    tc2 = Counter(x["type"] for x in feats)
    out["face_types"] = dict(tc)
    out["features"] = len(feats)
    out["feature_types"] = dict(tc2)
    out["feature_list"] = feats

    # 装夹方向分析：复用 feature_setup_analyzer 的面方向 + 可达性装夹逻辑
    try:
        lib = os.environ.get("NX_LIB_DIR", r"D:\cwh\XC_Tool_nx")
        if lib and lib not in sys.path:
            sys.path.insert(0, lib)
        from feature_setup_analyzer import (_analyze_face_directions,
                                            _analyze_reachability)
        direction_face_map, face_lookup, _faces_info = \
            _analyze_face_directions(uf, bodies)
        feats_full = []
        for sf in feat_objs:
            try:
                fcs = list(sf.GetFaces())
                dirs = [face_lookup.get(f.Tag, "+Z") for f in fcs]
                dom = Counter(dirs).most_common(1)[0][0] if dirs else "+Z"
                tags = [int(str(f.Tag)) for f in fcs]
            except Exception:
                fcs, dom, tags = [], "+Z", []
            feats_full.append({"name": sf.Name, "type": sf.Type,
                               "direction": dom, "face_count": len(fcs),
                               "face_tags": tags,
                               "estimated_holes": 0, "countersink_count": 0,
                               "operations": [], "recommended_tool": None,
                               "source": "FBM"})
        # 最少装夹：可达性分析合并可同次加工的方向（侧面平铣并入 Z 装夹、
        # 同轴侧向孔合并为一次立装、-Z 翻面单独装夹）
        reach = _analyze_reachability(direction_face_map)
        setup_map = {}
        for feat in feats_full:
            fd = feat["direction"]
            ax = "X" if "X" in fd else ("Y" if "Y" in fd else "Z")
            matched = None
            for rs in reach:
                rd = rs["direction"]
                if fd == rd or ("/" in rd and fd in rd.split("/")):
                    matched = rs
                    break
                if ax == "Z" and "Z" in rd:
                    matched = rs
                    break
                if ax != "Z" and ax in rd:
                    matched = rs
                    break
            if matched is None and reach:
                matched = reach[0]
            if matched is None:
                continue
            ent = setup_map.setdefault(matched["direction"], {
                "features": [], "feature_types": Counter(),
                "estimated_holes": 0, "has_countersinks": False})
            ent["features"].append({"name": feat["name"], "type": feat["type"],
                                    "face_count": feat["face_count"],
                                    "face_tags": feat.get("face_tags", []),
                                    "operations": [], "recommended_tool": None,
                                    "source": "FBM"})
            ent["feature_types"][feat["type"]] += 1
        setups = []
        for rs in reach:
            info = setup_map.get(rs["direction"], {})
            if not info.get("features"):
                continue  # 只显示有加工特征的装夹
            faces_in_d = []
            for d in rs.get("merged_directions", [rs["direction"]]):
                faces_in_d.extend(direction_face_map.get(d, []))
            all_ops = []
            if rs.get("side_milled_faces"):
                all_ops.extend(["Face Mill (side)", "Planar Mill (side)"])
            if rs.get("hole_faces"):
                all_ops.append("Drill")
            for f in info["features"]:
                for op in f.get("operations", []):
                    if op not in all_ops:
                        all_ops.append(op)
            setups.append({
                "setup_number": len(setups) + 1,
                "direction": rs["direction"],
                "name": rs["name"],
                "fixturing": rs.get("fixturing", ""),
                "merged": rs.get("merged_directions", []),
                "face_count": rs.get("total_faces", len(faces_in_d)),
                "feature_types": dict(info.get("feature_types", {})),
                "operations": all_ops,
                "features": info["features"],
                "source": "最少装夹可达性分析",
            })
        out["setups"] = setups
        out["minimum_setups"] = len(setups)
        fmap = {x["name"]: x["direction"] for x in feats_full}
        tmap = {x["name"]: x.get("face_tags", []) for x in feats_full}
        for x in feats:
            x["direction"] = fmap.get(x["name"], "+Z")
            x["face_tags"] = tmap.get(x["name"], [])
    except Exception as e:
        out["setups_error"] = str(e)

    # 5) 从优化后的实体直接提取面片，保证显示与分析是同一份拓扑
    if MESH_DIR:
        try:
            info = write_facet_mesh(bodies, MESH_DIR,
                                    part_name=os.path.basename(PART),
                                    source="NX optimized body")
            out["mesh_faces"] = info["faces"]
            out["mesh_triangles"] = info["triangles"]
            out["mesh_source"] = "NX optimized body"
            out["blank"] = info.get("blank")
        except Exception as e:
            out["mesh_error"] = str(e)

    with open(REPORT, "w", encoding="utf-8") as fp:
        json.dump(out, fp, ensure_ascii=False)


main()
