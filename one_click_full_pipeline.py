# -*- coding: utf-8 -*-
"""
one_click_full_pipeline.py — 一键自动编程完整管线（Phase 1: GUI）
在 NX GUI 中运行 (Alt+F8)

流程:
  1. 清理曲线
  2. 优化面
  3. 创建 CAM Setup
  4. 分配 WORKPIECE 几何
  5. FBM 特征识别
  6. 面法向分析
  7. 可达性合并 → 最少装夹
  8. 输出 JSON (特征→装夹映射)
  
输出: feature_setup_mapping.json (供 Phase 2 创建工序/刀路使用)
"""
import os, json, ctypes, math
from collections import Counter, defaultdict
from datetime import datetime

# ═══ 配置 ═══
PART_FILE = r"D:\cwh\XC_Tool_nx\ALM350-DP04-J027-V1.STEP"
OUTPUT_DIR = r"D:\cwh\XC_Tool_nx\output"
JSON_OUTPUT = os.path.join(OUTPUT_DIR, "feature_setup_mapping.json")
PRT_OUTPUT = os.path.join(OUTPUT_DIR, "auto_cam_part.prt")

LOG = os.path.join(OUTPUT_DIR, "pipeline_phase1_log.txt")

def log(msg):
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(msg + "\n")
    try:
        print(msg)
    except:
        pass

def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    with open(LOG, "w", encoding="utf-8") as f:
        f.write("")

    import NXOpen
    import NXOpen.CAM
    import NXOpen.UF

    log("=" * 60)
    log("  ONE-CLICK AUTO PROGRAMMING PIPELINE (Phase 1: GUI)")
    log("  Part: " + os.path.basename(PART_FILE))
    log("=" * 60)

    session = NXOpen.Session.GetSession()
    uf = NXOpen.UF.UFSession.GetUFSession()

    # ─── STEP 1: Open Part ───
    log("\n[1/8] Opening part...")
    if os.path.exists(PRT_OUTPUT):
        result = session.Parts.OpenBaseDisplay(PRT_OUTPUT)
    else:
        result = session.Parts.OpenBaseDisplay(PART_FILE)
    part = result[0]
    session.Parts.SetDisplay(part, True, True)
    part = session.Parts.Work
    log("  OK: " + part.Name)

    # ─── STEP 2: Clean Curves ───
    log("[2/8] Cleaning curves...")
    curves = []
    seen = set()
    for coll in (part.Curves, part.Lines, part.Arcs, part.Splines):
        for c in coll:
            tag = str(c.Tag)
            if tag not in seen:
                seen.add(tag)
                curves.append(c)
    
    deleted = 0
    for c in curves:
        try:
            uf.Obj.DeleteObject(c.Tag)
            deleted += 1
        except:
            pass
    log("  Deleted %d/%d curves" % (deleted, len(curves)))

    # ─── STEP 3: Optimize Faces ───
    log("[3/8] Optimizing faces...")
    faces_before = sum(len(b.GetFaces()) for b in part.Bodies)
    faces_list = []
    seen_f = set()
    for b in part.Bodies:
        for f in b.GetFaces():
            tag = str(f.Tag)
            if tag not in seen_f:
                seen_f.add(tag)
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
            log("  OK: optimized")
        except Exception as e:
            log("  Face opt FAIL: " + str(e))
    
    faces_after = sum(len(b.GetFaces()) for b in part.Bodies)
    log("  Faces: %d -> %d" % (faces_before, faces_after))

    # ─── STEP 4: CAM Setup + WORKPIECE ───
    log("[4/8] Creating CAM Setup + WORKPIECE...")
    uf.Cam.InitSession()
    try:
        setup = part.CAMSetup
        log("  Existing setup")
    except:
        setup = part.CreateCamSetup("mill_contour")
        log("  Created: mill_contour")
    
    # Assign bodies to WORKPIECE
    bodies = [b for b in part.Bodies]
    gc = setup.CAMGroupCollection
    wp = None
    for g in gc:
        if "WORKPIECE" in g.Name.upper():
            wp = g
            break
    if wp:
        builder = gc.CreateMillGeomBuilder(wp)
        pg = builder.PartGeometry
        try:
            for body in bodies:
                pg.GeometryList.Append(body)
        except:
            try:
                gs = pg.CreateGeometrySet()
                pg.AppendGeometrySet(gs, bodies)
            except:
                pass
        try:
            bg = builder.BlankGeometry
            bg.BlankDefinitionType = NXOpen.CAM.GeometryGroupBlankDefinitionTypes.AutoBlock
        except:
            pass
        builder.Commit()
        builder.Destroy()
        log("  WORKPIECE committed")
    
    # Re-collect bodies
    bodies = [b for b in part.Bodies]
    all_faces = []
    for b in bodies:
        all_faces.extend(b.GetFaces())
    if len(bodies) == 0:
        log("  Bodies in component, collecting...")
        try:
            comp = part.ComponentAssembly.RootComponent
            if comp:
                for child in comp.GetChildren():
                    proto = child.Prototype
                    if proto and proto.OwningPart:
                        for b in proto.OwningPart.Bodies:
                            bodies.append(b)
                            all_faces.extend(b.GetFaces())
        except:
            pass
    log("  Bodies: %d, Faces: %d" % (len(bodies), len(all_faces)))

    # ─── STEP 5: FBM Feature Recognition ───
    log("[5/8] FBM Feature Recognition...")
    features = []
    try:
        frb = setup.CreateFeatureRecognitionBuilder(None)
        frb.RecognitionType = NXOpen.CAM.FeatureRecognitionBuilder.RecognitionEnum.Identify
        frb.GeometrySearchType = NXOpen.CAM.FeatureRecognitionBuilder.GeometrySearch.Workpiece
        if bodies:
            frb.SetSearchGeometry(bodies)
        feats = frb.FindFeatures()
        features = list(feats) if feats else []
        log("  FBM: %d features" % len(features))
    except Exception as e:
        log("  FBM FAIL: " + str(e))
    
    if not features:
        log("  Trying AllGeometry...")
        try:
            frb = setup.CreateFeatureRecognitionBuilder(None)
            frb.RecognitionType = NXOpen.CAM.FeatureRecognitionBuilder.RecognitionEnum.Identify
            frb.GeometrySearchType = NXOpen.CAM.FeatureRecognitionBuilder.GeometrySearch.AllGeometry
            feats = frb.FindFeatures()
            features = list(feats) if feats else []
            log("  AllGeometry: %d features" % len(features))
        except:
            pass
    
    # Read CAMFeatures (existing recognized features)
    cam_features = list(part.CAMFeatures)
    log("  CAMFeatures: %d" % len(cam_features))
    
    # Use CAMFeatures if FBM didn't find new ones
    if not features and cam_features:
        features = cam_features
        log("  Using existing CAMFeatures")

    # ─── STEP 6: Face Normal Analysis ───
    log("[6/8] Face normal analysis (ctypes)...")
    base_dir = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
    libufun = ctypes.CDLL(os.path.join(base_dir, "NXBIN", "libufun.dll"))
    ask_fd = libufun.UF_MODL_ask_face_data
    ask_fd.argtypes = [
        ctypes.c_uint, ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)
    ]
    ask_fd.restype = ctypes.c_int
    
    def get_direction(face):
        ft = ctypes.c_int(0)
        pt = (ctypes.c_double * 3)()
        nm = (ctypes.c_double * 3)()
        bx = (ctypes.c_double * 6)()
        rd = ctypes.c_double(0)
        rdd = ctypes.c_double(0)
        nr = ctypes.c_int(0)
        rc = ask_fd(face.Tag, ctypes.byref(ft), pt, nm, bx,
                   ctypes.byref(rd), ctypes.byref(rdd), ctypes.byref(nr))
        if rc == 0:
            nx, ny, nz = nm[0], nm[1], nm[2]
            ax, ay, az = abs(nx), abs(ny), abs(nz)
            if az >= ax and az >= ay:
                return "+Z" if nz > 0 else "-Z"
            elif ax >= ay and ax >= az:
                return "+X" if nx > 0 else "-X"
            else:
                return "+Y" if ny > 0 else "-Y"
        return "+Z"
    
    # ─── STEP 7: Feature Direction + Reachability Merge ───
    log("[7/8] Reachability merge...")
    
    feature_details = []
    direction_map = defaultdict(list)
    
    for i, feat in enumerate(features):
        feat_faces = feat.GetFaces()
        directions = []
        face_list = []
        diameters = set()
        
        for f in feat_faces:
            ftype = str(f.SolidFaceType)
            ftype_name = {"1": "Planar", "2": "Cylindrical", "3": "Conical"}.get(ftype, ftype)
            d = get_direction(f)
            directions.append(d)
            
            r = ctypes.c_double(0)
            pt = (ctypes.c_double * 3)()
            nm = (ctypes.c_double * 3)()
            bx = (ctypes.c_double * 6)()
            ft_out = ctypes.c_int(0)
            rdd = ctypes.c_double(0)
            nr = ctypes.c_int(0)
            ask_fd(f.Tag, ctypes.byref(ft_out), pt, nm, bx,
                  ctypes.byref(r), ctypes.byref(rdd), ctypes.byref(nr))
            if r.value > 0:
                diameters.add(round(r.value * 2, 1))
            
            face_list.append({"type": ftype_name, "direction": d, "tag": f.Tag})
        
        dir_counts = Counter(directions)
        dominant = dir_counts.most_common(1)[0][0] if dir_counts else "+Z"
        
        feat_info = {
            "index": i, "name": feat.Name, "type": feat.Type,
            "face_count": len(feat_faces),
            "face_types": dict(Counter(f["type"] for f in face_list)),
            "direction": dominant,
            "diameters": sorted(diameters),
            "faces": face_list,
        }
        feature_details.append(feat_info)
        direction_map[dominant].append(feat_info)
    
    # Reachability merge rules
    merged = {
        "+Z": {"features": [], "merged_from": [], "operations": set()},
        "-Z": {"features": [], "merged_from": [], "operations": set()},
        "-Y": {"features": [], "merged_from": [], "operations": set()},
    }
    
    def get_ops(ftype):
        ft = ftype.upper()
        if "POCKET" in ft:
            return {"Cavity Mill", "Planar Mill"}
        if "HOLE" in ft or "STEP1" in ft:
            return {"Spot Drill", "Drill"}
        if "NOTCH" in ft:
            return {"Profile Mill", "Planar Mill"}
        if "SURFACE" in ft or "PLANAR" in ft:
            return {"Face Mill"}
        if "CHAMFER" in ft:
            return {"Chamfer Mill"}
        return {"Planar Mill"}
    
    for feat in feature_details:
        d = feat["direction"]
        ops = get_ops(feat["type"])
        
        if d == "+Z":
            merged["+Z"]["features"].append(feat)
            merged["+Z"]["merged_from"].append("+Z")
            merged["+Z"]["operations"].update(ops)
        elif d == "-Z":
            merged["-Z"]["features"].append(feat)
            merged["-Z"]["merged_from"].append("-Z")
            merged["-Z"]["operations"].update(ops)
        elif d in ("+X", "-X"):
            merged["+Z"]["features"].append(feat)
            merged["+Z"]["merged_from"].append(d)
            merged["+Z"]["operations"].update(ops)
        elif d == "+Y":
            if feat["type"] in ("SURFACE_PLANAR_RECTANGULAR",):
                merged["+Z"]["features"].append(feat)
                merged["+Z"]["merged_from"].append("+Y")
                merged["+Z"]["operations"].update(ops)
            else:
                merged["-Y"]["features"].append(feat)
                merged["-Y"]["merged_from"].append("+Y")
                merged["-Y"]["operations"].update(ops)
        elif d == "-Y":
            if feat["type"] in ("SURFACE_PLANAR_RECTANGULAR",):
                merged["+Z"]["features"].append(feat)
                merged["+Z"]["merged_from"].append("-Y")
                merged["+Z"]["operations"].update(ops)
            else:
                merged["-Y"]["features"].append(feat)
                merged["-Y"]["merged_from"].append("-Y")
                merged["-Y"]["operations"].update(ops)
    
    active_setups = {k: v for k, v in merged.items() if v["features"]}
    
    # ─── STEP 8: Build JSON ───
    log("[8/8] Building JSON...")
    
    SETUP_DESC = {
        "+Z": {"name": "正面加工(顶面+侧刃铣侧壁)", "fixturing": "底面夹持",
               "description": "面铣顶面 + 侧刃铣±X端面/±Y侧壁 + 钻Z向孔"},
        "-Z": {"name": "反面加工(翻面)", "fixturing": "正面夹持(翻面)",
               "description": "面铣底面 + 铣盲孔 + 铣缺口"},
        "-Y": {"name": "侧面孔加工(立装)", "fixturing": "侧面立装",
               "description": "面铣前面 + 钻Y向孔 + 镗主孔"},
    }
    
    setups_list = []
    for i, (d, info) in enumerate(active_setups.items()):
        desc = SETUP_DESC.get(d, {"name": d, "fixturing": "", "description": d})
        feat_types = Counter(f["type"] for f in info["features"])
        total_faces = sum(f["face_count"] for f in info["features"])
        merged_dirs = list(set(info["merged_from"]))
        
        setups_list.append({
            "setup_number": i + 1,
            "direction": d,
            "name": desc["name"],
            "fixturing": desc["fixturing"],
            "description": desc["description"],
            "merged_from_directions": merged_dirs,
            "total_features": len(info["features"]),
            "total_faces": total_faces,
            "feature_types": dict(feat_types),
            "operations": sorted(info["operations"]),
            "features": info["features"],
        })
    
    feature_setup_mapping = {}
    for s in setups_list:
        feature_setup_mapping[s["direction"]] = {
            "direction": s["direction"],
            "setup_number": s["setup_number"],
            "setup_name": s["name"],
            "total_features": s["total_features"],
            "merged_from": s["merged_from_directions"],
            "features": s["features"],
        }
    
    report = {
        "part": {
            "name": part.Name,
            "file": PART_FILE,
            "bodies": len(bodies),
            "total_faces": len(all_faces),
            "cleanup": {"curves_deleted": deleted, "faces_before": faces_before, "faces_after": faces_after},
        },
        "analysis_timestamp": datetime.now().isoformat(),
        "analysis_method": "One-click pipeline (GUI): Clean + Optimize + FBM + Reachability",
        "setup_analysis": {
            "minimum_setups": len(setups_list),
            "setups": setups_list,
        },
        "feature_setup_mapping": feature_setup_mapping,
        "summary": {
            "minimum_setups": len(setups_list),
            "total_features": len(feature_details),
            "total_features_per_setup": {s["direction"]: s["feature_types"] for s in setups_list},
            "machining_sequence": [
                "Setup %d (%s %s): merged %s, %d features, %d faces. Ops: %s" % (
                    s["setup_number"], s["direction"], s["name"],
                    ",".join(s["merged_from_directions"]),
                    s["total_features"], s["total_faces"], ", ".join(s["operations"]))
                for s in setups_list
            ],
        },
    }
    
    with open(JSON_OUTPUT, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    log("  JSON: " + JSON_OUTPUT)
    
    # Save part
    part.SaveAs(PRT_OUTPUT)
    log("  Part: " + PRT_OUTPUT)
    
    log("\n" + "=" * 60)
    log("  PHASE 1 COMPLETE")
    log("  Setups: %d | Features: %d" % (len(setups_list), len(feature_details)))
    log("  JSON: " + JSON_OUTPUT)
    log("  Next: Phase 2 creates operations and toolpaths")
    log("=" * 60)

main()