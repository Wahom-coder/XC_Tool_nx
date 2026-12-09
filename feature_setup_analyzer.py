# -*- coding: utf-8 -*-
"""
feature_setup_analyzer.py — NX 通用特征识别 + 加工方位分析模块

一键编程流程中调用：
  1. 打开任意零件（STEP/PRT）
  2. FBM 特征识别 / 启发式面类型分析
  3. 面法向分析 → 确定加工方位
  4. 特征→装夹方位映射
  5. 输出 JSON（特征、方位、装夹方案、工序推荐、刀具推荐）

用法（NX Journal 内）:
    from feature_setup_analyzer import analyze_part
    result = analyze_part(part, output_json=r"D:\\output\\analysis.json")

用法（外部 Python + run_journal）:
    写一个 5 行 wrapper 调用 analyze_part(part, output_json=...)
"""

import os
import json
import math
import ctypes
from collections import Counter, defaultdict
from datetime import datetime

# =====================================================================
# 常量
# =====================================================================
FACE_TYPE_NAMES = {
    "1": "Planar",
    "2": "Cylindrical",
    "3": "Conical",
    "4": "Spherical",
    "5": "Toroidal",
    "6": "Spline",
    "7": "Blend",
}

# 加工方位描述
SETUP_DESCRIPTIONS = {
    "+Z": {
        "name": "正面加工",
        "english": "Top face machining",
        "description": "顶面朝上",
        "fixturing": "底面夹持（虎钳/吸盘/压板）",
        "priority": 1,
    },
    "-Z": {
        "name": "反面加工",
        "english": "Bottom face machining",
        "description": "底面朝上（翻面）",
        "fixturing": "正面夹持（翻面装夹）",
        "priority": 2,
    },
    "+X": {
        "name": "右侧面加工",
        "english": "Right side machining",
        "description": "右面朝上",
        "fixturing": "角度夹具 / V型块",
        "priority": 3,
    },
    "-X": {
        "name": "左侧面加工",
        "english": "Left side machining",
        "description": "左面朝上",
        "fixturing": "角度夹具 / V型块",
        "priority": 4,
    },
    "+Y": {
        "name": "前面加工",
        "english": "Front face machining",
        "description": "前面朝上",
        "fixturing": "角度夹具",
        "priority": 5,
    },
    "-Y": {
        "name": "后面加工",
        "english": "Back face machining",
        "description": "后面朝上",
        "fixturing": "角度夹具",
        "priority": 6,
    },
}

# 方向优先级排序
DIRECTION_PRIORITY = ["+Z", "-Z", "+X", "-X", "+Y", "-Y"]


# =====================================================================
# 面法向分析
# =====================================================================
# Global ctypes function (loaded lazily)
_ctypes_ask_face_data = None

def _load_ctypes_face_data():
    """Load UF_MODL_ask_face_data via ctypes."""
    global _ctypes_ask_face_data
    if _ctypes_ask_face_data is not None:
        return _ctypes_ask_face_data
    
    import ctypes
    base = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
    dll_path = os.path.join(base, "NXBIN", "libufun.dll")
    
    libufun = ctypes.CDLL(dll_path)
    func = libufun.UF_MODL_ask_face_data
    func.argtypes = [
        ctypes.c_uint,
        ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_int),
    ]
    func.restype = ctypes.c_int
    _ctypes_ask_face_data = func
    return func


def _get_face_direction(uf, face, face_type):
    """获取面法向方向（ctypes 调用 C API）。
    
    Returns:
        (direction_str, normal_vector_list, center_list)
    """
    func = _load_ctypes_face_data()
    if func is None:
        # Fallback heuristic
        if face_type == "1":
            return "+Z", [0.0, 0.0, 1.0], None
        return "+Z", [0.0, 0.0, 1.0], None
    
    face_type_out = ctypes.c_int(0)
    point = (ctypes.c_double * 3)(0.0, 0.0, 0.0)
    normal = (ctypes.c_double * 3)(0.0, 0.0, 0.0)
    box = (ctypes.c_double * 6)(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    radius = ctypes.c_double(0.0)
    rad_data = ctypes.c_double(0.0)
    normal_reversed = ctypes.c_int(0)
    
    rc = func(
        face.Tag,
        ctypes.byref(face_type_out),
        point,
        normal,
        box,
        ctypes.byref(radius),
        ctypes.byref(rad_data),
        ctypes.byref(normal_reversed),
    )
    
    if rc != 0:
        # Fallback
        if face_type == "1":
            return "+Z", [0.0, 0.0, 1.0], None
        return "+Z", [0.0, 0.0, 1.0], None
    
    nx, ny, nz = normal[0], normal[1], normal[2]
    normal_vec = [round(nx, 4), round(ny, 4), round(nz, 4)]
    center = [round(point[0], 2), round(point[1], 2), round(point[2], 2)]
    
    abs_x, abs_y, abs_z = abs(nx), abs(ny), abs(nz)
    if abs_z >= abs_x and abs_z >= abs_y:
        direction = "+Z" if nz > 0 else "-Z"
    elif abs_x >= abs_y and abs_x >= abs_z:
        direction = "+X" if nx > 0 else "-X"
    else:
        direction = "+Y" if ny > 0 else "-Y"
    
    return direction, normal_vec, center


# =====================================================================
# 面方向分类
# =====================================================================
def _analyze_face_directions(uf, bodies, log_fn=None):
    """分析所有面的法向方向。
    
    Returns:
        direction_face_map: {direction: [{"face_index", "face_type", ...}]}
        face_direction_lookup: {face_tag: direction}
    """
    if log_fn:
        log_fn("    Analyzing face normals...")
    
    direction_face_map = defaultdict(list)
    face_direction_lookup = {}
    all_faces = []
    
    body_index = 0
    for body in bodies:
        for face in body.GetFaces():
            face_index = len(all_faces)
            face_type = str(face.SolidFaceType)
            face_type_name = FACE_TYPE_NAMES.get(face_type, f"Type_{face_type}")
            face_tag = face.Tag
            face_id = face.JournalIdentifier if hasattr(face, 'JournalIdentifier') else f"body{body_index}_face{face_index}"
            
            direction, normal_vec, center = _get_face_direction(uf, face, face_type)
            if direction is None:
                direction = "+Z"
                normal_vec = [0.0, 0.0, 1.0]
            
            face_info = {
                "face_index": face_index,
                "body_index": body_index,
                "face_type": face_type,
                "face_type_name": face_type_name,
                "tag": face_tag,
                "journal_id": face_id,
                "normal": normal_vec,
                "center": center,
            }
            
            direction_face_map[direction].append(face_info)
            face_direction_lookup[face_tag] = direction
            all_faces.append(face_info)
        
        body_index += 1
    
    if log_fn:
        for d in sorted(direction_face_map.keys()):
            faces_in_d = direction_face_map[d]
            type_counts = Counter(f["face_type_name"] for f in faces_in_d)
            log_fn(f"      {d}: {len(faces_in_d)} faces ({dict(type_counts)})")
    
    return direction_face_map, face_direction_lookup, all_faces


# =====================================================================
# FBM 特征识别
# =====================================================================
def _run_fbm_recognition(cam_setup, bodies, face_direction_lookup, log_fn=None):
    """运行 FBM 特征识别。
    
    Returns:
        list of feature dicts (with direction assignment)
    """
    if log_fn:
        log_fn("    Running FBM FeatureRecognitionBuilder...")
    
    try:
        frb = cam_setup.CreateFeatureRecognitionBuilder(None)
        frb.RecognitionType = NXOpen.CAM.FeatureRecognitionBuilder.RecognitionEnum.Identify
        frb.GeometrySearchType = NXOpen.CAM.FeatureRecognitionBuilder.GeometrySearch.Workpiece
        frb.SetSearchGeometry(bodies)
        
        features_raw = frb.FindFeatures()
        features_raw = list(features_raw) if features_raw else []
    except Exception as e:
        if log_fn:
            log_fn(f"    FBM FAIL: {e}")
        features_raw = []
    
    if not features_raw:
        if log_fn:
            log_fn("    FBM returned 0 features")
        return []
    
    if log_fn:
        log_fn(f"    FBM found {len(features_raw)} features")
    
    # Analyze each FBM feature
    features = []
    for i, feat in enumerate(features_raw):
        try:
            feat_faces = feat.GetFaces()
            feat_face_details = []
            feat_directions = []
            
            for f in feat_faces:
                ftype = str(f.SolidFaceType)
                fdir = face_direction_lookup.get(f.Tag, "+Z")
                feat_directions.append(fdir)
                feat_face_details.append({
                    "face_type": FACE_TYPE_NAMES.get(ftype, ftype),
                    "direction": fdir,
                    "tag": f.Tag,
                })
            
            # Dominant direction
            dir_counts = Counter(feat_directions)
            dominant_dir = dir_counts.most_common(1)[0][0] if dir_counts else "+Z"
            
            feature = {
                "index": i,
                "name": feat.Name,
                "type": feat.Type,
                "type_display": feat.GetTypeDisplayName() if hasattr(feat, "GetTypeDisplayName") else feat.Type,
                "face_count": len(feat_faces),
                "direction": dominant_dir,
                "direction_distribution": dict(dir_counts),
                "faces": feat_face_details,
                "source": "FBM",
            }
            features.append(feature)
            
            if log_fn:
                log_fn(f"    [{i}] {feat.Name} ({feat.Type}) → {dominant_dir}")
        except Exception as e:
            if log_fn:
                log_fn(f"    [{i}] Feature analysis error: {e}")
    
    return features


# =====================================================================
# 启发式特征检测（FBM 返回 0 时）
# =====================================================================
def _run_heuristic_detection(direction_face_map, log_fn=None):
    """基于面类型统计的启发式特征检测。
    
    Returns:
        list of feature dicts
    """
    if log_fn:
        log_fn("    Using heuristic face-type analysis...")
    
    features = []
    
    for direction, faces_in_d in direction_face_map.items():
        type_counts = Counter(f["face_type_name"] for f in faces_in_d)
        planar_count = type_counts.get("Planar", 0)
        cyl_count = type_counts.get("Cylindrical", 0)
        cone_count = type_counts.get("Conical", 0)
        
        if cyl_count > 0:
            estimated_holes = max(1, cyl_count // 2) if cyl_count > 1 else 1
            operations = ["Spot Drill", "Drill"]
            if cone_count > 0:
                operations.append("Chamfer")
            
            features.append({
                "name": f"HOLE_GROUP_{direction}",
                "type": "HOLE",
                "direction": direction,
                "face_count": cyl_count,
                "estimated_holes": estimated_holes,
                "countersink_count": cone_count,
                "has_countersinks": cone_count > 0,
                "recommended_tool": "T04_DRILL_D8",
                "operations": operations,
                "faces": [f for f in faces_in_d if f["face_type_name"] == "Cylindrical"],
                "source": "Heuristic",
            })
            if log_fn:
                log_fn(f"    {direction}: HOLE ({estimated_holes} holes, {cone_count} countersinks)")
        
        if planar_count > 0:
            features.append({
                "name": f"FACE_GROUP_{direction}",
                "type": "FACE",
                "direction": direction,
                "face_count": planar_count,
                "recommended_tool": "T01_MILL_D12",
                "operations": ["Face Mill", "Planar Mill"],
                "faces": [f for f in faces_in_d if f["face_type_name"] == "Planar"],
                "source": "Heuristic",
            })
            if log_fn:
                log_fn(f"    {direction}: FACE ({planar_count} planar faces)")
        
        if cone_count > 0 and cyl_count == 0:
            features.append({
                "name": f"CHAMFER_GROUP_{direction}",
                "type": "CHAMFER",
                "direction": direction,
                "face_count": cone_count,
                "recommended_tool": "T02_MILL_D8",
                "operations": ["Chamfer Mill"],
                "faces": [f for f in faces_in_d if f["face_type_name"] == "Conical"],
                "source": "Heuristic",
            })
    
    return features


# =====================================================================
# 特征→装夹映射
# =====================================================================
def _map_features_to_setups(features, direction_face_map, log_fn=None):
    """将特征映射到装夹方位。
    
    Returns:
        active_directions: list of directions needing machining
        setup_map: {direction: {features, total_faces, ...}}
    """
    setup_map = defaultdict(lambda: {
        "direction": None,
        "features": [],
        "total_faces": 0,
        "feature_types": Counter(),
        "estimated_holes": 0,
        "has_countersinks": False,
    })
    
    for feat in features:
        d = feat.get("direction", feat.get("dominant_direction", "+Z"))
        setup_map[d]["direction"] = d
        setup_map[d]["features"].append({
            "name": feat["name"],
            "type": feat["type"],
            "face_count": feat.get("face_count", 0),
            "estimated_holes": feat.get("estimated_holes", 0),
            "countersink_count": feat.get("countersink_count", 0),
            "operations": feat.get("operations", []),
            "recommended_tool": feat.get("recommended_tool"),
            "source": feat.get("source", "Unknown"),
        })
        setup_map[d]["total_faces"] += feat.get("face_count", 0)
        setup_map[d]["feature_types"][feat["type"]] += 1
        setup_map[d]["estimated_holes"] += feat.get("estimated_holes", 0)
        if feat.get("has_countersinks", False):
            setup_map[d]["has_countersinks"] = True
    
    # Determine active directions
    active_directions = []
    for d in DIRECTION_PRIORITY:
        face_count = len(direction_face_map.get(d, []))
        feat_count = len(setup_map.get(d, {}).get("features", []))
        if face_count >= 2 or feat_count > 0:
            active_directions.append(d)
    
    return active_directions, setup_map


# =====================================================================
# 装夹方案构建
# =====================================================================
def _build_setups(active_directions, setup_map, direction_face_map):
    """构建每个装夹方位的详细信息。
    
    Returns:
        list of setup dicts
    """
    setups = []
    
    for i, d in enumerate(active_directions):
        info = setup_map.get(d, {})
        faces_in_d = direction_face_map.get(d, [])
        desc = SETUP_DESCRIPTIONS.get(d, {
            "name": d, "english": d, "description": d, "fixturing": "通用夹具"
        })
        
        # Operations
        all_operations = []
        seen_ops = set()
        for f in info.get("features", []):
            for op in f.get("operations", []):
                if op not in seen_ops:
                    all_operations.append(op)
                    seen_ops.add(op)
        
        # Default operations
        if not all_operations:
            type_counts = Counter(f["face_type_name"] for f in faces_in_d)
            if type_counts.get("Planar", 0) > 0:
                all_operations.append("Face Mill")
            if type_counts.get("Cylindrical", 0) > 0:
                all_operations.extend(["Spot Drill", "Drill"])
            if type_counts.get("Conical", 0) > 0:
                all_operations.append("Chamfer Mill")
        
        # Feature types
        feat_types = dict(info.get("feature_types", {}))
        if not feat_types:
            type_counts = Counter(f["face_type_name"] for f in faces_in_d)
            if type_counts.get("Cylindrical", 0) > 0:
                feat_types["HOLE"] = type_counts["Cylindrical"]
            if type_counts.get("Planar", 0) > 0:
                feat_types["FACE"] = type_counts["Planar"]
            if type_counts.get("Conical", 0) > 0:
                feat_types["CHAMFER"] = type_counts["Conical"]
        
        # Tool recommendations
        tools = {}
        if any(f.get("type") == "FACE" for f in info.get("features", [])) or type_counts.get("Planar", 0) > 0 if 'type_counts' in dir() else False:
            tools["face_mill"] = "T01_MILL_D12"
        if feat_types.get("HOLE", 0) > 0:
            tools["drill"] = "T04_DRILL_D8"
            tools["spot_drill"] = "T03_SPOT_D10"
        if feat_types.get("CHAMFER", 0) > 0 or info.get("has_countersinks", False):
            tools["chamfer"] = "T02_MILL_D8"
        
        setup = {
            "setup_number": i + 1,
            "direction": d,
            "name": desc["name"],
            "name_english": desc["english"],
            "description": desc["description"],
            "fixturing": desc["fixturing"],
            "face_count": len(faces_in_d),
            "face_type_distribution": dict(Counter(f["face_type_name"] for f in faces_in_d)),
            "feature_types": feat_types,
            "estimated_holes": info.get("estimated_holes", 0),
            "has_countersinks": info.get("has_countersinks", False),
            "operations": all_operations,
            "tools": tools,
            "features": info.get("features", []),
        }
        setups.append(setup)
    
    return setups


# =====================================================================
# 主分析函数
# =====================================================================
def analyze_part(part, cam_setup=None, uf_session=None, output_json=None, log_fn=None):
    """通用零件特征识别 + 加工方位分析。
    
    Args:
        part:       NXOpen.Part (已打开的零件)
        cam_setup:  NXOpen.CAM.CAMSetup (可选, 如 None 则自动创建)
        uf_session: NXOpen.UF.UFSession (可选, 如 None 则自动获取)
        output_json: 输出 JSON 文件路径 (可选)
        log_fn:     日志函数 (可选, 默认 print)
    
    Returns:
        dict: 完整分析结果 (与 JSON 内容相同)
    """
    if log_fn is None:
        log_fn = print
    
    import NXOpen
    import NXOpen.CAM
    import NXOpen.UF
    
    log_fn("═" * 60)
    log_fn("  FEATURE-SETUP ANALYZER (通用特征识别+装夹分析)")
    log_fn("═" * 60)
    
    if uf_session is None:
        uf_session = NXOpen.UF.UFSession.GetUFSession()
    
    # ── 1. 几何统计 ─────────────────────────────────────────
    bodies = [b for b in part.Bodies]
    all_face_count = sum(len(b.GetFaces()) for b in bodies)
    log_fn(f"  Part: {part.Name}")
    log_fn(f"  Bodies: {len(bodies)}, Faces: {all_face_count}")
    
    # ── 2. 面法向分析 ──────────────────────────────────────
    log_fn("  [1/5] Face direction analysis...")
    direction_face_map, face_direction_lookup, all_faces_info = \
        _analyze_face_directions(uf_session, bodies, log_fn)
    
    # ── 3. CAM Setup ──────────────────────────────────────
    log_fn("  [2/5] CAM Setup...")
    if cam_setup is None:
        try:
            cam_setup = part.CAMSetup
        except:
            uf_session.Cam.InitSession()
            for template in ("mill_contour", "mill_planar", "cam_general"):
                try:
                    cam_setup = part.CreateCamSetup(template)
                    log_fn(f"    Created: {template}")
                    break
                except:
                    continue
            if cam_setup is None:
                log_fn("    WARNING: No CAM setup available")
    
    # ── 4. 特征识别 ──────────────────────────────────────
    log_fn("  [3/5] Feature recognition...")
    if cam_setup:
        fbm_features = _run_fbm_recognition(cam_setup, bodies, face_direction_lookup, log_fn)
    else:
        fbm_features = []
    
    if fbm_features:
        all_features = fbm_features
        method = "FBM Identify"
    else:
        all_features = _run_heuristic_detection(direction_face_map, log_fn)
        method = "Heuristic (face type analysis)"
    log_fn(f"    Features: {len(all_features)} ({method})")
    
    # ── 5. 特征→装夹映射 (可达性分析) ────────────────────
    log_fn("  [4/5] Reachability analysis...")
    
    # Use reachability analysis to determine actual minimum setups
    reach_setups = _analyze_reachability(direction_face_map, log_fn)
    
    # Map features into each reachability setup
    setup_map = defaultdict(lambda: {"direction": None, "features": [], 
                                      "total_faces": 0, "feature_types": Counter(),
                                      "estimated_holes": 0, "has_countersinks": False})
    for feat in all_features:
        feat_dir = feat.get("direction", feat.get("dominant_direction", "+Z"))
        feat_type = feat.get("type", "UNKNOWN")
        feat_axis = "X" if "X" in feat_dir else ("Y" if "Y" in feat_dir else "Z")
        
        # Find matching setup
        matched_setup = None
        for rs in reach_setups:
            rs_dir = rs["direction"]
            if feat_dir == rs_dir:
                matched_setup = rs
                break
            elif "/" in rs_dir and feat_dir in rs_dir:
                matched_setup = rs
                break
            elif feat_axis == "Z" and "Z" in rs_dir:
                matched_setup = rs
                break
            elif feat_axis != "Z" and feat_axis in rs_dir:
                matched_setup = rs
                break
        
        if matched_setup is None:
            # Fallback to first setup
            matched_setup = reach_setups[0] if reach_setups else None
        
        if matched_setup:
            setup_key = matched_setup["direction"]
            setup_map[setup_key]["direction"] = setup_key
            setup_map[setup_key]["features"].append({
                "name": feat["name"],
                "type": feat_type,
                "face_count": feat.get("face_count", 0),
                "estimated_holes": feat.get("estimated_holes", 0),
                "countersink_count": feat.get("countersink_count", 0),
                "operations": feat.get("operations", []),
                "recommended_tool": feat.get("recommended_tool"),
                "source": feat.get("source", "Unknown"),
            })
            setup_map[setup_key]["total_faces"] += feat.get("face_count", 0)
            setup_map[setup_key]["feature_types"][feat_type] += 1
            setup_map[setup_key]["estimated_holes"] += feat.get("estimated_holes", 0)
    
    active_directions = [rs["direction"] for rs in reach_setups]
    setups = []
    
    for i, rs in enumerate(reach_setups):
        key = rs["direction"]
        info = setup_map.get(key, {})
        faces_in_d = []
        for d in rs.get("merged_directions", [key]):
            faces_in_d.extend(direction_face_map.get(d, []))
        
        # Get operations
        all_operations = []
        for f in info.get("features", []):
            for op in f.get("operations", []):
                if op not in all_operations:
                    all_operations.append(op)
        
        # Add operations based on face types
        if rs.get("side_milled_faces"):
            if "Face Mill" not in all_operations:
                all_operations.append("Face Mill (side)")
            if "Planar Mill" not in all_operations:
                all_operations.append("Planar Mill (side)")
        if rs.get("hole_faces"):
            if "Drill" not in all_operations:
                all_operations.append("Drill")
        
        setups.append({
            "setup_number": i + 1,
            "direction": rs["direction"],
            "name": rs["name"],
            "name_english": rs.get("name", ""),
            "fixturing": rs.get("fixturing", ""),
            "face_count": rs.get("total_faces", len(faces_in_d)),
            "face_type_distribution": dict(Counter(f["face_type_name"] for f in faces_in_d)),
            "feature_types": dict(info.get("feature_types", {})),
            "estimated_holes": info.get("estimated_holes", 0),
            "has_countersinks": info.get("has_countersinks", False),
            "operations": all_operations,
            "tools": {
                "direct_faces": len(rs.get("direct_faces", [])),
                "side_milled": len(rs.get("side_milled_faces", [])),
                "hole_faces": len(rs.get("hole_faces", [])),
            },
            "features": info.get("features", []),
        })
    
    log_fn(f"    Minimum setups: {len(setups)} (reachability optimized)")
    log_fn("    Setups: " + str([s['direction'] for s in setups]))
    
    # ── 7. 汇总 JSON ────────────────────────────────────
    face_type_counter = Counter(f["face_type_name"] for f in all_faces_info)
    
    report = {
        "part": {
            "name": part.Name,
            "file": part.FullPath if hasattr(part, "FullPath") else "",
            "bodies": len(bodies),
            "total_faces": all_face_count,
            "face_type_distribution": dict(face_type_counter),
        },
        "analysis_timestamp": datetime.now().isoformat(),
        "feature_recognition": {
            "method": method,
            "fbm_features_found": len(fbm_features),
            "total_features": len(all_features),
            "features": all_features,
        },
        "machining_directions": {
            "method": "Face normal vector analysis",
            "direction_distribution": {
                d: {
                    "face_count": len(faces_in_d),
                    "face_types": dict(Counter(f["face_type_name"] for f in faces_in_d)),
                    "face_details": faces_in_d,
                }
                for d, faces_in_d in sorted(direction_face_map.items())
            },
        },
        "setup_analysis": {
            "minimum_setups": len(setups),
            "analysis_method": "Reachability analysis (side milling merge)",
            "setups": setups,
        },
        "feature_setup_mapping": {
            s["direction"]: {
                "direction": s["direction"],
                "setup_number": s["setup_number"],
                "setup_name": s["name"],
                "total_features": len(s.get("features", [])),
                "features": s.get("features", []),
                "access_summary": s.get("tools", {}),
            }
            for s in setups
        },
        "summary": {
            "minimum_setups": len(setups),
            "analysis_method": "Reachability analysis",
            "total_features_identified": len(all_features),
            "total_holes_estimated": sum(s.get("estimated_holes", 0) for s in setups),
            "total_features_per_setup": {
                s["direction"]: s["feature_types"] for s in setups
            },
            "machining_sequence": [
                f"Setup {s['setup_number']} ({s['direction']} {s['name']}): {', '.join(s['operations'])}"
                for s in setups
            ],
            "face_access_summary": {
                s["direction"]: s.get("tools", {}) for s in setups
            },
        },
    }
    
    # ── 8. Save JSON ────────────────────────────────────
    if output_json:
        os.makedirs(os.path.dirname(output_json) or ".", exist_ok=True)
        with open(output_json, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        log_fn(f"\n  JSON saved: {output_json}")
    
    log_fn("\n" + "═" * 60)
    log_fn("  ANALYSIS COMPLETE")
    log_fn(f"  Features: {len(all_features)} | Setups: {len(active_directions)}")
    log_fn(f"  Directions: {active_directions}")
    for s in setups:
        log_fn(f"  Setup {s['setup_number']} ({s['direction']}): "
               f"{s['name']} → {', '.join(s['feature_types'].keys())}")
    log_fn("═" * 60)
    
    return report


# =====================================================================
# 一键编程调用入口
# =====================================================================
def run_analysis(part_path, output_json=None, create_cam_if_missing=True, log_fn=None):
    """从文件路径一键运行分析。
    
    Args:
        part_path:  零件文件路径 (.step / .prt)
        output_json: JSON 输出路径
        create_cam_if_missing: 如果没有 CAM Setup 则自动创建
        log_fn:     日志函数
    
    Returns:
        dict: 分析结果
    """
    import NXOpen
    import NXOpen.UF
    
    if log_fn is None:
        log_fn = print
    
    session = NXOpen.Session.GetSession()
    uf = NXOpen.UF.UFSession.GetUFSession()
    
    # Open part
    log_fn(f"Opening: {part_path}")
    result = session.Parts.OpenBaseDisplay(part_path)
    part = result[0]
    session.Parts.SetDisplay(part, True, True)
    part = session.Parts.Work
    
    # Init CAM
    uf.Cam.InitSession()
    
    # Get or create CAM setup
    cam_setup = None
    try:
        cam_setup = part.CAMSetup
        log_fn("Existing CAMSetup found")
    except:
        if create_cam_if_missing:
            for template in ("mill_contour", "mill_planar", "cam_general"):
                try:
                    cam_setup = part.CreateCamSetup(template)
                    log_fn(f"CAM Setup created: {template}")
                    break
                except:
                    continue
    
    # Run analysis
    return analyze_part(
        part=part,
        cam_setup=cam_setup,
        uf_session=uf,
        output_json=output_json,
        log_fn=log_fn,
    )

# =====================================================================
# 可达性分析
# =====================================================================
def _analyze_reachability(direction_face_map, log_fn=None):
    """分析各方向的加工可达性，确定最少装夹次数。

    规则:
      侧壁平面 (normal ⊥ Z) → 可从 Z 方向侧刃铣 → 合并到 Z 装夹
      Z 向孔 (圆柱轴 = Z) → 从 Z 方向钻孔 → 合并到 Z 装夹
      背面 (normal = -Z) → 翻面 → 单独装夹
      侧向孔 (圆柱轴 = X/Y) → 需立起来 → 单独装夹

    Returns:
        setups: [{direction, name, direct_faces, side_milled, hole_faces, ...}]
    """
    setups = []

    # ── Setup 1: +Z (top) ──
    z_pos = direction_face_map.get("+Z", [])
    if z_pos:
        direct = [f for f in z_pos]  # all +Z faces are directly machinable
        side_milled = []
        hole_faces = []
        merged = ["+Z"]

        # Side planar faces can be side-milled from Z
        for d in ["+X", "-X", "+Y", "-Y"]:
            for f in direction_face_map.get(d, []):
                if f["face_type_name"] == "Planar":
                    side_milled.append(f)
                    if d not in merged:
                        merged.append(d)

        setups.append({
            "direction": "+Z",
            "name": SETUP_DESCRIPTIONS["+Z"]["name"],
            "fixturing": SETUP_DESCRIPTIONS["+Z"]["fixturing"],
            "direct_faces": direct,
            "side_milled_faces": side_milled,
            "hole_faces": hole_faces,
            "merged_directions": merged,
            "total_faces": len(direct) + len(side_milled),
        })

    # ── Setup 2: -Z (bottom, flip) ──
    z_neg = direction_face_map.get("-Z", [])
    if z_neg:
        setups.append({
            "direction": "-Z",
            "name": SETUP_DESCRIPTIONS["-Z"]["name"],
            "fixturing": SETUP_DESCRIPTIONS["-Z"]["fixturing"],
            "direct_faces": list(z_neg),
            "side_milled_faces": [],
            "hole_faces": [],
            "merged_directions": ["-Z"],
            "total_faces": len(z_neg),
        })

    # ── Setup 3: Side holes (X/Y axis holes) ──
    side_holes_by_axis = {}
    for d in ["+X", "-X", "+Y", "-Y"]:
        faces = direction_face_map.get(d, [])
        holes = [f for f in faces if f["face_type_name"] in ("Cylindrical", "Conical")]
        planar = [f for f in faces if f["face_type_name"] == "Planar"]
        if holes:
            axis = "X" if "X" in d else "Y"
            if axis not in side_holes_by_axis:
                side_holes_by_axis[axis] = {"holes": [], "planar": [], "directions": []}
            side_holes_by_axis[axis]["holes"].extend(holes)
            side_holes_by_axis[axis]["planar"].extend(planar)
            side_holes_by_axis[axis]["directions"].append(d)

    for axis, data in side_holes_by_axis.items():
        all_dirs = data["directions"]
        dir_label = "/".join(all_dirs)
        setups.append({
            "direction": dir_label,
            "name": f"{axis} 向孔加工（立装）",
            "fixturing": "侧面立装夹具",
            "direct_faces": data["planar"],
            "side_milled_faces": [],
            "hole_faces": data["holes"],
            "merged_directions": all_dirs,
            "total_faces": len(data["holes"]) + len(data["planar"]),
        })

    if log_fn:
        log_fn(f"    Reachability: {len(setups)} setups (was {len([d for d in DIRECTION_PRIORITY if d in direction_face_map])} directions)")
        for i, s in enumerate(setups):
            log_fn(f"      Setup {i+1} ({s['direction']}): {s.get('total_faces', '?')} faces, {s['name']}")

    return setups
