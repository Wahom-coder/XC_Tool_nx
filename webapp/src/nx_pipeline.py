# -*- coding: utf-8 -*-
"""NX 一键编程 v3（模圣式）：
清线 -> 优化面 -> 真 FBM 特征识别(FeatureRecognitionBuilder) -> 逐特征按方向
建议建工序(CreateOperationsOnMachiningSuggestion) -> NX 生成刀路 ->
原生读取/CL 兜底/侧孔合成路径 -> 保存 cam_*.prt
env: NX_PART / NX_REPORT / NX_MESH_DIR / NX_SRC_DIR / NX_LIB_DIR
"""
import os, sys, json, time, re
import NXOpen
import NXOpen.UF
import NXOpen.CAM

PART = os.environ.get("NX_PART", "")
REPORT = os.environ.get("NX_REPORT", "")
MESH_DIR = os.environ.get("NX_MESH_DIR", "")
SRC = os.environ.get("NX_SRC_DIR", "")
LIB = os.environ.get("NX_LIB_DIR", r"D:\cwh\XC_Tool_nx")
for p in (SRC, LIB):
    if p and p not in sys.path:
        sys.path.insert(0, p)

DIR_NAMES = {"+Z": "正面加工", "-Z": "反面加工", "+X": "右侧面加工",
             "-X": "左侧面加工", "+Y": "前面加工", "-Y": "后面加工"}
VEC = {"+Z": (0.0, 0.0, 1.0), "-Z": (0.0, 0.0, -1.0),
       "+X": (1.0, 0.0, 0.0), "-X": (-1.0, 0.0, 0.0),
       "+Y": (0.0, 1.0, 0.0), "-Y": (0.0, -1.0, 0.0)}
TAG = {"+Z": "ZP", "-Z": "ZN", "+X": "XP", "-X": "XN", "+Y": "YP", "-Y": "YN"}
ORDER = {"CAVITY": 0, "ROUGH": 0, "FACE": 1, "PLANAR": 2, "ZLEVEL": 3,
         "CONTOUR": 4, "SPOT": 5, "DRILL": 6, "HOLE": 6, "CHAMFER": 7,
         "TAP": 8, "BORE": 9, "REAM": 9}

out = {"file": os.path.basename(PART), "success": False, "features": 0,
       "operations": 0, "toolpath_ok": False, "time_s": 0, "steps": {}}
t0 = time.time()


def op_rank(name):
    u = name.upper()
    for k, v in ORDER.items():
        if k in u:
            return v
    return 10


def read_path_points(op, cap=6000):
    """NX 原生刀路事件（直线/圆弧）"""
    entries = []
    try:
        path = op.GetPath()
        try:
            op.SavePath(path)
        except Exception:
            pass
        i = 0
        while len(entries) < cap and i < 60000:
            try:
                ev = path.GetToolpathEvent(i)
            except Exception:
                break
            if ev is None:
                break
            try:
                m = path.GetLinearMotion(i)
            except Exception:
                m = None
            if m is not None:
                try:
                    ep = m.EndPoint
                    mt = str(m.MotionType)
                    entries.append([round(ep.X, 3), round(ep.Y, 3), round(ep.Z, 3),
                                    1 if "Rapid" in mt else 0])
                except Exception:
                    pass
            else:
                try:
                    c = path.GetCircularMotion(i)
                except Exception:
                    c = None
                if c is not None:
                    try:
                        ep = c.EndPoint
                        mt = str(c.MotionType)
                        entries.append([round(ep.X, 3), round(ep.Y, 3),
                                        round(ep.Z, 3),
                                        1 if "Rapid" in mt else 0])
                    except Exception:
                        pass
            i += 1
    except Exception as e:
        return entries, str(e)[:80]
    return entries, ""


def parse_nc(text):
    """NC 文本解析：G0/G1 运动 + G81/83 循环孔位 -> [[x,y,z,rapid]]"""
    pts = []
    x = y = z = None
    cycle = False
    r_plane = None
    cycle_z = None
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("("):
            continue
        u = line.upper()

        def num(L):
            m = re.search(L + r"\s*(-?\d+\.?\d*)", u)
            return float(m.group(1)) if m else None
        nx, ny, nz, nr = num("X"), num("Y"), num("Z"), num("R")
        if re.search(r"\bG8[1238]\b", u):
            cycle = True
            if nx is not None:
                x = nx
            if ny is not None:
                y = ny
            if nz is not None:
                cycle_z = nz
            if nr is not None:
                r_plane = nr
            if x is not None and y is not None:
                if r_plane is not None:
                    pts.append([round(x, 3), round(y, 3), round(r_plane, 3), 1])
                if cycle_z is not None:
                    pts.append([round(x, 3), round(y, 3), round(cycle_z, 3), 0])
        elif re.search(r"\bG80\b", u):
            cycle = False
        elif cycle and (nx is not None or ny is not None or nz is not None):
            if nx is not None:
                x = nx
            if ny is not None:
                y = ny
            if nz is not None:
                cycle_z = nz
            if x is not None and y is not None:
                if r_plane is not None:
                    pts.append([round(x, 3), round(y, 3), round(r_plane, 3), 1])
                if cycle_z is not None:
                    pts.append([round(x, 3), round(y, 3), round(cycle_z, 3), 0])
        elif re.search(r"\bG0\b", u) or re.search(r"\bG1\b", u):
            if nx is not None:
                x = nx
            if ny is not None:
                y = ny
            if nz is not None:
                z = nz
            rapid = 1 if re.search(r"\bG0\b", u) else 0
            if x is not None and y is not None and z is not None:
                pts.append([round(x, 3), round(y, 3), round(z, 3), rapid])
    return pts


CL_MACHINES = ["MILL_3_AXIS", "mill_3axis_Sinumerik_840D_mm", "CLSF_CORE"]


def path_from_cl(setup, op, outdir, idx):
    pth = os.path.join(outdir, "_cltmp_%d.nc" % idx)
    for m in CL_MACHINES:
        try:
            if os.path.exists(pth):
                os.remove(pth)
        except Exception:
            pass
        try:
            setup.Postprocess([op], m, pth, NXOpen.CAM.CAMSetup.OutputUnits.Metric)
            if os.path.exists(pth) and os.path.getsize(pth) > 0:
                with open(pth, errors="ignore") as fh:
                    pts = parse_nc(fh.read())
                try:
                    os.remove(pth)
                except Exception:
                    pass
                if pts:
                    return pts[:6000], ""
        except Exception:
            continue
    try:
        if os.path.exists(pth):
            os.remove(pth)
    except Exception:
        pass
    return [], "cl empty"


def find_group(root, name):
    try:
        for cand in root.GetMembers():
            if getattr(cand, "Name", "").upper() == name.upper():
                return cand
            r = find_group(cand, name)
            if r is not None:
                return r
    except Exception:
        pass
    return None


def tool_name_of(op):
    try:
        return getattr(op, "Tool").Name
    except Exception:
        return ""


try:
    session = NXOpen.Session.GetSession()
    uf = NXOpen.UF.UFSession.GetUFSession()
    part = session.Parts.OpenBaseDisplay(PART)[0]
    session.Parts.SetDisplay(part, True, True)
    part = session.Parts.Work
    out["name"] = part.Name

    bodies = [b for b in part.Bodies]
    out["faces_before_opt"] = sum(len(b.GetFaces()) for b in bodies)

    # 1) 删冗余曲线
    n_del = 0
    seen = set()
    for coll in (part.Curves, part.Lines, part.Arcs, part.Splines):
        for c in coll:
            t = str(c.Tag)
            if t in seen:
                continue
            seen.add(t)
            try:
                uf.Obj.DeleteObject(c.Tag)
                n_del += 1
            except Exception:
                pass
    out["curves_deleted"] = n_del

    # 1.5) 模圣式摆正：最大平面朝 +Z、最长边朝 +X
    from nx_hole_geom import align_part
    try:
        out["align"] = align_part(uf, bodies)
    except Exception as e:
        out["align"] = {"error": str(e)[:120]}
    bodies = [b for b in part.Bodies]

    # 2) 优化面
    flist = []
    seenf = set()
    for b in bodies:
        for f in b.GetFaces():
            t = str(f.Tag)
            if t not in seenf:
                seenf.add(t)
                flist.append(f)
    if flist:
        try:
            fb = part.Features.CreateOptimizeFaceBuilder()
            rule = part.ScRuleFactory.CreateRuleFaceDumb(flist)
            fb.FacesToOptimize.AddRules([rule])
            fb.CleanBody = True
            fb.DistanceTolerance = 0.01
            fb.Commit()
            fb.Destroy()
            out["optimize_ok"] = True
        except Exception as e:
            out["optimize_error"] = str(e)[:100]
    bodies = [b for b in part.Bodies]
    out["bodies"] = len(bodies)
    out["faces"] = sum(len(b.GetFaces()) for b in bodies)

    # 3) CAM setup + WORKPIECE
    uf.Cam.InitSession()
    setup = None
    for tpl in ("mill_contour", "cam_general", "mill_planar"):
        try:
            part.CreateCamSetup(tpl)
            setup = part.CAMSetup
            if setup is not None:
                out["steps"]["cam_setup"] = tpl
                break
        except Exception:
            continue
    if setup is None:
        raise RuntimeError("no CAM template")
    nc = setup.CAMGroupCollection
    oc = setup.CAMOperationCollection
    udf = NXOpen.CAM.NCGroupCollection.UseDefaultName.FalseValue
    groot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.Geometry)
    wp = find_group(groot, "WORKPIECE")
    if wp is None:
        wp = nc.CreateGeometry(groot, "mill_planar", "WORKPIECE", udf, "WORKPIECE")
    b = nc.CreateMillGeomBuilder(wp)
    try:
        pg = b.PartGeometry
        gs = pg.CreateGeometrySet()
        pg.AppendGeometrySet(gs, bodies)
    except Exception as e:
        out["steps"]["wp_part"] = str(e)[:80]
    try:
        bg = b.BlankGeometry
        bg.BlankDefinitionType = bg.BlankDefinitionTypes.AutoBlock
        for a in ("AutoBlockOffsetPositiveX", "AutoBlockOffsetPositiveY",
                  "AutoBlockOffsetPositiveZ", "AutoBlockOffsetNegativeX",
                  "AutoBlockOffsetNegativeY", "AutoBlockOffsetNegativeZ"):
            try:
                setattr(bg, a, 2.0)
            except Exception:
                pass
        try:
            bg.ResetBlockSize()
        except Exception:
            pass
    except Exception:
        pass
    b.Commit()
    b.Destroy()

    # 3.5) 分中原点：各加工方向包容体外切平面的中心
    from nx_hole_geom import body_bbox
    lo, hi = body_bbox(bodies)

    def tangent_origin(d):
        cx = round((lo[0] + hi[0]) / 2.0, 3)
        cy = round((lo[1] + hi[1]) / 2.0, 3)
        cz = round((lo[2] + hi[2]) / 2.0, 3)
        return {"+Z": (cx, cy, hi[2]), "-Z": (cx, cy, lo[2]),
                "+X": (hi[0], cy, cz), "-X": (lo[0], cy, cz),
                "+Y": (cx, hi[1], cz), "-Y": (cx, lo[1], cz)}[d]

    def set_mcs(mcs, d, origin):
        zx, zy, zz = VEC[d]
        up = (0.0, 0.0, 1.0) if abs(zz) < 0.9 else (0.0, 1.0, 0.0)
        xx = up[1] * zz - up[2] * zy
        xy = up[2] * zx - up[0] * zz
        xz = up[0] * zy - up[1] * zx
        ln = (xx * xx + xy * xy + xz * xz) ** 0.5 or 1.0
        xx, xy, xz = xx / ln, xy / ln, xz / ln
        yx = zy * xz - zz * xy
        yy = zz * xx - zx * xz
        yz = zx * xy - zy * xx
        mtx = NXOpen.Matrix3x3(xx, xy, xz, yx, yy, yz, zx, zy, zz)
        csys = part.CoordinateSystems.CreateCoordinateSystem(
            NXOpen.Point3d(origin[0], origin[1], origin[2]), mtx, False)
        b = nc.CreateMillOrientGeomBuilder(mcs)
        try:
            b.Mcs = csys
        except Exception:
            pass
        try:
            b.Commit()
        except Exception:
            pass
        b.Destroy()

    mcs_root = find_group(groot, "MCS_MILL") or find_group(groot, "MCS")
    if mcs_root is not None:
        try:
            set_mcs(mcs_root, "+Z", tangent_origin("+Z"))
            out["steps"]["mcs_origin"] = list(tangent_origin("+Z"))
        except Exception as e:
            out["steps"]["mcs_origin_err"] = str(e)[:100]

    # 4) 面方向分析 + 面片
    from feature_setup_analyzer import _analyze_face_directions
    _dmap, face_lookup, _fi = _analyze_face_directions(uf, bodies)
    if MESH_DIR:
        try:
            from nx_facets import write_facet_mesh
            info = write_facet_mesh(bodies, MESH_DIR,
                                    part_name=os.path.basename(PART),
                                    source="NX optimized body")
            out["mesh_faces"] = info["faces"]
            out["mesh_triangles"] = info["triangles"]
            out["mesh_source"] = "NX optimized body"
            out["blank"] = info.get("blank")
        except Exception as e:
            out["mesh_error"] = str(e)[:100]

    # 毛坯(包容体)定义：零件包围盒 + 2mm 每侧（NX 自动块）
    out["stock"] = {"source": "毛坯=零件包容体+2mm/侧(自动块)",
                    "offset_mm": 2.0, "blank": out.get("blank", {})}

    # 5) 真 FBM 特征识别
    rb = setup.CreateFeatureRecognitionBuilder(wp)
    reg = list(rb.GetRegisteredFeatureTypes())
    try:
        rb.SetFeatureTypes(reg)
    except Exception:
        pass
    rb.SetSearchGeometry(bodies)
    try:
        rb.FindFeatures()
    except Exception as e:
        out["steps"]["fbm_find"] = str(e)[:120]
    feats = list(rb.GetFoundFeatures())
    try:
        rb.Commit()
    except Exception as e:
        out["steps"]["fbm_commit"] = str(e)[:120]
    rb.Destroy()

    feat_info = []
    try:
        import ms_rules as _msr
        import ms_classify as _msc
        _ms_dir = os.environ.get("MS_TEMPLATE_DIR",
                                 r"D:\software\UG2412\MS_NXTOOLS\Template")
        _pack = _msr.MSRulePack(_ms_dir)
        HOLE_SECTIONS = _pack.hole_sections
        FRAME_SECTIONS = _pack.frame_sections
        out["steps"]["ms_rules"] = "%d 段" % len(HOLE_SECTIONS)
        out["steps"]["ms_frame_rules"] = "%d 段" % len(FRAME_SECTIONS)
        out["rules_summary"] = _pack.summary()
        out["shape_plan"] = [{"op": o["name"], "tool": o["tool"],
                              "kind": o["kind"]} for o in _pack.shape_ops]
        for _sec in FRAME_SECTIONS:
            if "标准凸台" in _sec["name"]:
                out["part_plan"] = {
                    "name": _sec["name"],
                    "ops": [{"op": o["name"], "kind": o["kind"],
                             "tool": o["tool"]} for o in _sec["ops"]]}
                break
    except Exception as e:
        _msr = None
        HOLE_SECTIONS = []
        FRAME_SECTIONS = []
        out["steps"]["ms_rules"] = "ERR " + str(e)[:80]
    from nx_hole_geom import hole_axis as _hole_axis, face_data as _face_data, \
        point_containment as _contain
    for f in feats:
        faces = list(f.GetFaces())
        tags = [str(x.Tag) for x in faces]
        dirs = [face_lookup.get(x.Tag, "+Z") for x in faces]
        dom = max(set(dirs), key=dirs.count) if dirs else "+Z"
        is_hole = ("HOLE" in str(f.Type).upper()) or ("Hole" in f.Name)
        tup = str(f.Type).upper()
        is_machining = is_hole or any(k in tup for k in
                                      ("POCKET", "SLOT", "BOSS", "NOTCH"))
        try:
            tdn = f.TypeDisplayName
        except Exception:
            tdn = str(f.Type)
        # ------- 模圣归类规则引擎（ms_classify） -------
        hdia, haxis = 0.0, ""
        hg = None
        if is_hole:
            try:
                hg = _hole_axis(f)
                if hg is not None:
                    hdia, haxis = hg[3], hg[2]
            except Exception:
                hg = None
        xs, ys, zs = [], [], []
        for x in faces:
            okf, _t, _p, _d, boxf, _r = _face_data(x.Tag)
            if okf:
                xs += [boxf[0], boxf[3]]
                ys += [boxf[1], boxf[4]]
                zs += [boxf[2], boxf[5]]
        ext3 = ((max(xs) - min(xs)) if xs else 0.0,
                (max(ys) - min(ys)) if ys else 0.0,
                (max(zs) - min(zs)) if zs else 0.0)
        ext = sorted(ext3, reverse=True)
        cls = {"category": "", "sys_type": None, "subtype": None,
               "setup": dom, "machining": is_machining, "width": None,
               "reason": ""}
        try:
            _pext = ((hi[0] - lo[0]) if 'hi' in dir() else 0.0,
                     (hi[1] - lo[1]) if 'hi' in dir() else 0.0,
                     (hi[2] - lo[2]) if 'hi' in dir() else 0.0)
            cls = _msc.classify({"type": tup, "name": f.Name,
                                 "is_hole": is_hole, "dia": hdia,
                                 "axis": haxis, "dom": dom,
                                 "opening": dom, "ext3": ext3,
                                 "part_ext3": _pext})
        except Exception as e:
            out["steps"]["classify_err"] = str(e)[:80]
        dom = cls["setup"]
        plan_ops, plan_section = [], ""
        cat = cls["category"]
        through = False
        if cat == "顶面":
            plan_ops = [{"name": "面铣顶面", "template": "ms_cam_frame",
                         "subop": "FACE_TOP", "kind": 201,
                         "tool": "D8F", "speed": None, "feed": None}]
            plan_section = "顶面"
        elif cat == "侧面":
            plan_ops = [{"name": "外形线侧铣", "template": "ms_cam_frame",
                         "subop": "CURVE_SIDE_R", "kind": 103,
                         "tool": "D10F", "speed": None, "feed": None}]
            plan_section = "侧面"
        elif cat == "底面":
            plan_section = "底面(不加工)"
        elif is_hole and _msr is not None and HOLE_SECTIONS:
            try:
                through = cls.get("through", cls["sys_type"] == 11)
                sec, ops = _msr.match_hole(
                    HOLE_SECTIONS, hdia, is_through=through,
                    is_thread=cls.get("is_thread", False),
                    blind_flat=(cls["sys_type"] == 15))
                if sec is None and not through:
                    sec, ops = _msr.match_hole(HOLE_SECTIONS, hdia,
                                               is_through=False,
                                               blind_flat=False)
                if sec is not None:
                    plan_section = sec["name"]
                    plan_ops = ops
            except Exception:
                pass
        elif cls["sys_type"] and _msr is not None and FRAME_SECTIONS:
            try:
                sec, ops = _msr.match_frame(
                    FRAME_SECTIONS, cls["sys_type"],
                    width=cls["width"], subtype=cls["subtype"])
                if sec is not None:
                    plan_section = sec["name"]
                    plan_ops = ops
                out["steps"].setdefault("frame_dims", {})[f.Name] = \
                    [round(v, 2) for v in ext]
            except Exception:
                pass
        feat_info.append({"obj": f, "name": f.Name, "type": str(f.Type),
                          "type_display": str(tdn), "dir": dom, "tags": tags,
                          "nfaces": len(faces), "is_hole": is_hole,
                          "machining": is_machining,
                          "category": cat, "reason": cls["reason"],
                          "rule": cls.get("rule", ""),
                          "through": bool(through),
                          "sys_type": cls.get("sys_type"),
                          "plan": plan_ops, "plan_section": plan_section,
                          "dia": round(hdia, 2), "axis": haxis})

    # R9：未归属曲面/圆角面按“几何可达性”分组（全部代码判定）：
    #   对每个面的代表点沿 ±Z 各做一次点包含射线采样——
    #   仅 -Z 可达 => 底面曲面（翻面 -Z）
    #   仅 +Z 可达 => 正面曲面（+Z）
    #   两侧同结果 => 环面/圆角/样条按面中心相对零件中面判上下，
    #                平面/锥面按法向，水平法向并入 +Z（3D 轮廓）
    try:
        owned = set()
        for _f in feats:
            try:
                owned.update(x.Tag for x in _f.GetFaces())
            except Exception:
                pass
        surf_faces = []
        for b in bodies:
            for fc in b.GetFaces():
                if fc.Tag in owned:
                    continue
                try:
                    st = int(str(fc.SolidFaceType))
                except Exception:
                    st = 0
                if st in (3, 4, 5, 6, 7):
                    surf_faces.append((fc, st))

        mid_z = (lo[2] + hi[2]) / 2.0

        def _blocked_ray(p, vec, start=0.5, max_t=30.0, step=2.5):
            """从面代表点沿 vec 起点采样，返回 True=被实体遮挡 /
            False=通畅 / None=点包含不可用"""
            t = start
            while t <= max_t:
                pt = (p[0] + vec[0] * t, p[1] + vec[1] * t,
                      p[2] + vec[2] * t)
                for b in bodies:
                    c = _contain(b.Tag, pt)
                    if c is None:
                        return None
                    if c in (1, 3):
                        return True
                t += step
            return False

        if surf_faces:
            by_dir = {}
            evid = {"one_side": 0, "both_same": 0, "unknown": 0}
            for fc, fst in surf_faces:
                okf, _t, p, nrm, box, _r = _face_data(fc.Tag)
                if not okf:
                    evid["unknown"] += 1
                    continue
                d0 = face_lookup.get(fc.Tag, "+Z")
                up = _blocked_ray(p, (0.0, 0.0, 1.0))
                dn = _blocked_ray(p, (0.0, 0.0, -1.0))
                if up is True and dn is False:
                    d0 = "-Z"      # 上方被实体挡住，仅向下可达
                    evid["one_side"] += 1
                elif dn is True and up is False:
                    d0 = "+Z"      # 下方被实体挡住，仅向上可达
                    evid["one_side"] += 1
                elif up is None or dn is None:
                    evid["unknown"] += 1
                else:
                    # 两侧同结果：曲面看高度，平面/锥面看法向
                    evid["both_same"] += 1
                    if fst in (5, 6, 7):
                        zc = (box[2] + box[5]) / 2.0
                        d0 = "+Z" if zc >= mid_z else "-Z"
                    elif abs(nrm[2]) >= max(abs(nrm[0]), abs(nrm[1])):
                        d0 = "+Z" if nrm[2] >= 0 else "-Z"
                    else:
                        d0 = "+Z"  # 水平法向侧面→并入+Z 3D轮廓
                by_dir.setdefault(d0, []).append(fc)
            for d0, fl in sorted(by_dir.items()):
                nm = "曲面/圆角面组(%s)" % d0
                feat_info.append({
                    "obj": None, "name": nm,
                    "type": "SURFACE_CURVED",
                    "type_display": "曲面面(环面/圆角)",
                    "dir": d0,
                    "tags": [str(x.Tag) for x in fl],
                    "faces": fl,
                    "nfaces": len(fl), "is_hole": False,
                    "machining": True, "category": "曲面面",
                    "reason": ("未归属曲面→3D精加工并入+Z"
                               if d0 == "+Z" else
                               "底面曲面→-Z翻面装夹(3D精加工)"),
                    "rule": "R9",
                    "plan": [{"name": "3D曲面精加工",
                              "template": "ms_cam_frame",
                              "subop": "FIXED_CONTOUR", "kind": 202,
                              "tool": "D8F", "speed": None, "feed": None}],
                    "plan_section": "FIXED_CONTOUR",
                    "dia": 0, "axis": ""})
            out["steps"]["r9_surface_faces"] = len(surf_faces)
            out["steps"]["r9_groups"] = {k: len(v) for k, v in by_dir.items()}
            out["steps"]["r9_evidence"] = evid
    except Exception as e:
        out["steps"]["r9_err"] = str(e)[:100]

    # 加工可达性分析（点包含射线法，全代码判定）：
    #   探针=特征包围盒中心（孔轴/型腔空腔中心）+ 各面法向外偏0.5mm点；
    #   沿装夹方向每 2.5mm 采样，遇实体内部/边界即 blocked 并记录最近距离。
    #   顶/侧/底面特征不参与刀杆可达性；blocked 的可加工特征自动尝试
    #   其余方向，选第一个通畅方向改向装夹（R10）。
    try:
        VEC3 = {"+Z": (0.0, 0.0, 1.0), "-Z": (0.0, 0.0, -1.0),
                "+X": (1.0, 0.0, 0.0), "-X": (-1.0, 0.0, 0.0),
                "+Y": (0.0, 1.0, 0.0), "-Y": (0.0, -1.0, 0.0)}
        DIR_TRY = ["+Z", "-Z", "+Y", "-Y", "+X", "-X"]

        def _inside(pt):
            unk = False
            for b in bodies:
                c = _contain(b.Tag, pt)
                if c is None:
                    unk = True
                elif c in (1, 3):
                    return True
            return None if unk else False

        def _probe_set(fl):
            """返回 (包围盒中心, 各面法向外偏0.5mm的探针点)"""
            xs, ys, zs, pts = [], [], [], []
            for fc in fl:
                okf, _t, p, n, boxf, _r = _face_data(fc.Tag)
                if not okf:
                    continue
                xs += [boxf[0], boxf[3]]
                ys += [boxf[1], boxf[4]]
                zs += [boxf[2], boxf[5]]
                ln = (n[0] ** 2 + n[1] ** 2 + n[2] ** 2) ** 0.5
                if ln > 1e-9:
                    q = (p[0] + n[0] / ln * 0.5,
                         p[1] + n[1] / ln * 0.5,
                         p[2] + n[2] / ln * 0.5)
                    if q not in pts:
                        pts.append(q)
            if not xs:
                return None, pts[:12]
            center = ((min(xs) + max(xs)) / 2.0,
                      (min(ys) + max(ys)) / 2.0,
                      (min(zs) + max(zs)) / 2.0)
            return center, pts[:12]

        def _probe(origins, dv):
            """所有有效探针都通畅才算 ok；任一探针遇实体即 blocked"""
            valid = 0
            blocked_at = None
            unknown = False
            for p in origins:
                st = _inside(p)
                if st is None or st:
                    continue        # 不可用或起点已在实体内，不能作探针
                valid += 1
                hit = None
                for t in (0, 2, 5, 8, 12, 16, 20, 25, 30):
                    r = _inside((p[0] + dv[0] * t, p[1] + dv[1] * t,
                                 p[2] + dv[2] * t))
                    if r is None:
                        unknown = True
                        hit = None
                        break
                    if r:
                        hit = t
                        break
                if hit is not None and (blocked_at is None or hit < blocked_at):
                    blocked_at = hit
            if blocked_at is not None:
                return "blocked", blocked_at
            if unknown:
                return "unknown", None
            if valid > 0:
                return "ok", None
            return "unknown", None

        def _check(fl, d):
            center, pts = _probe_set(fl)
            dv = VEC3[d]
            origins = list(pts)
            if center is not None:
                origins.insert(0, (center[0] + dv[0] * 0.5,
                                   center[1] + dv[1] * 0.5,
                                   center[2] + dv[2] * 0.5))
            if not origins:
                return "unknown", None
            return _probe(origins, dv)

        reach_ok = 0
        reach_unk = 0
        reach_skip = 0
        reach_blocked = []
        reassigned = []
        for f in feat_info:
            cat = f.get("category", "")
            if cat in ("顶面", "侧面", "底面"):
                f["reach"] = "skip"
                reach_skip += 1
                continue
            d = f.get("dir") or ""
            if d not in VEC3:
                f["reach"] = "unknown"
                reach_unk += 1
                continue
            fl = f.get("faces") or []
            if not fl and f.get("obj") is not None:
                try:
                    fl = list(f["obj"].GetFaces())
                except Exception:
                    fl = []
            if not fl:
                f["reach"] = "unknown"
                reach_unk += 1
                continue
            status, at = _check(fl, d)
            if status == "blocked" and f.get("obj") is not None:
                old = d
                if f.get("is_hole"):
                    # 孔只能沿同一条轴翻转开口侧，不能换垂直方向
                    opp = {"+X": "-X", "-X": "+X", "+Y": "-Y",
                           "-Y": "+Y", "+Z": "-Z", "-Z": "+Z"}.get(d)
                    cands = [opp] if opp else []
                else:
                    cands = [c for c in DIR_TRY if c != old]
                for cand in cands:
                    cs, _ca = _check(fl, cand)
                    if cs == "ok":
                        f["dir"] = cand
                        f["reassigned_from"] = old
                        f["reason"] = (f.get("reason", "") +
                                       "；%s不可达→按可达性改%s装夹(R10)" %
                                       (old, cand))
                        reassigned.append({"name": f["name"], "from": old,
                                           "to": cand})
                        status, at = "ok", None
                        break
            f["reach"] = status
            if at is not None:
                f["reach_blocked_at"] = at
            if status == "ok":
                reach_ok += 1
            elif status == "blocked":
                reach_blocked.append({"name": f["name"], "dir": f["dir"],
                                      "at_mm": at})
            else:
                reach_unk += 1
        out["reachability"] = {"ok": reach_ok, "unknown": reach_unk,
                               "blocked": len(reach_blocked),
                               "skipped": reach_skip,
                               "reassigned": reassigned,
                               "blocked_features": reach_blocked}
    except Exception as e:
        out["steps"]["reach_err"] = str(e)[:100]

    tc = {}
    for ft in feat_info:
        tc[ft["type_display"]] = tc.get(ft["type_display"], 0) + 1
    out["features"] = len(feat_info)
    out["feature_types"] = tc
    out["feature_list"] = [
        {"name": f["name"], "type": f["type_display"], "dir": f["dir"],
         "face_tags": f["tags"], "face_count": f["nfaces"],
         "dia": f.get("dia", 0), "plan_section": f.get("plan_section", ""),
         "axis": f.get("axis", ""), "category": f.get("category", ""),
         "reason": f.get("reason", ""), "rule": f.get("rule", ""),
         "reach": f.get("reach", ""),
         "reach_blocked_at": f.get("reach_blocked_at"),
         "reassigned_from": f.get("reassigned_from", ""),
         "plan": [{"op": o["name"],
                   "mode": o.get("mode", o.get("kind", 0)),
                   "tool": o["tool"],
                   "speed": o.get("speed"), "feed": o.get("feed")}
                  for o in f.get("plan", [])]}
        for f in feat_info]

    # 6) 逐特征建工序 -> 生成刀路
    from nx_hole_geom import hole_axis, synthetic_hole_cycles, \
        synthetic_face_path, helical_bore_path
    outdir = os.path.dirname(REPORT) or "."
    ops_data = []
    feat_ops_map = {}
    op_index = 0

    hole_feats = [f for f in feat_info if f["is_hole"]]
    # 只对真实加工特征（孔/型腔/缺口/槽）建工序；外表面平面特征仅识别不加工
    other_feats = [f for f in feat_info
                   if not f["is_hole"] and f.get("machining")
                   and f.get("obj") is not None]

    def _safe_name(txt):
        return re.sub(r"[^A-Za-z0-9_]+", "_", txt)

    def add_synth_hole(f, center, axis, dia, reason,
                       want_spot=True, want_drill=True):
        """按孔自身几何补打点+钻孔两条刀路（NX 模板不支持的方位也保证出刀路）"""
        boxes = []
        for fc in f.get("faces", []):
            okf, _t, _p, _dd, boxf, _r = _face_data(fc.Tag)
            if okf:
                boxes.append(boxf)
        spot_pts, drill_pts = synthetic_hole_cycles(
            center, axis, f["dir"], boxes, dia,
            through=bool(f.get("through", True)))
        nm = _safe_name(f["name"])
        for tag, pts, tool, label in (
                ("SPOT", spot_pts,
                 ("SPOT_D%.1f" % dia) if dia > 0 else "SPOT", "打点"),
                ("DRILL", drill_pts,
                 ("D%.1f" % dia) if dia > 0 else "", "钻孔")):
            if tag == "SPOT" and not want_spot:
                continue
            if tag == "DRILL" and not want_drill:
                continue
            if not pts:
                continue
            oname = tag + "_" + nm
            ops_data.append({"name": oname, "setup": f["dir"],
                             "feature": f["name"], "moves": len(pts),
                             "path": pts,
                             "points": [[x[0], x[1], x[2]] for x in pts],
                             "path_error": reason + "(" + label + ")",
                             "tool": tool, "synthetic": True})
            feat_ops_map.setdefault(f["name"], []).append(oname)
            out["steps"].setdefault("synth_" + f["dir"], []).append(oname)

    for f in hole_feats + other_feats:
        if f["is_hole"]:
            hg = hole_axis(f["obj"])
            if hg is None:
                continue
            center, axis, dname, dia = hg
            # 模圣规则：大孔(直径>=20mm)用铣刀螺旋铣孔，不走钻孔
            if dia >= 20.0:
                pts = helical_bore_path(center, axis, dia, lo, hi, 10.0)
                oname = "HOLE_MILL_" + _safe_name(f["name"])
                ops_data.append({"name": oname, "setup": f["dir"],
                                 "feature": f["name"], "moves": len(pts),
                                 "path": pts,
                                 "points": [[x[0], x[1], x[2]]
                                            for x in pts],
                                 "path_error": "螺旋铣孔(合成)",
                                 "tool": "D10", "synthetic": True})
                feat_ops_map.setdefault(f["name"], []).append(oname)
                op_index += 1
                out["steps"].setdefault("bore_mill", []).append(
                    "%s D%.1f" % (oname, dia))
                continue
            # 先让 NX 模板建真工序；侧孔/模板失败则按孔几何补打点+钻孔
            fops = []
            try:
                fops = list(setup.CreateOperationsOnMachiningSuggestion(
                    [f["obj"]], ""))
            except Exception as e:
                out["steps"].setdefault("sugg_fail_" + f["dir"],
                                        []).append(f["name"] + ":" + str(e)[:60])
            real = []
            fops = sorted(fops, key=lambda o: op_rank(getattr(o, "Name", "")))
            for op in fops:
                oname = getattr(op, "Name", "OP")
                pts, err = [], ""
                try:
                    setup.GenerateToolPath([op])
                    pts, err = read_path_points(op)
                except Exception as e:
                    err = str(e)[:100]
                cl_pts, cl_err = path_from_cl(setup, op, outdir, op_index)
                if len(cl_pts) > len(pts):
                    pts, err = cl_pts, cl_err
                # 钻孔类：补退刀点，显示完整循环
                if pts and any(k in oname.upper() for k in
                               ("SPOT", "DRILL", "PECK", "TAP", "BORE")) \
                        and len(pts) >= 2 and pts[0] != pts[-1]:
                    pts = list(pts) + [list(pts[0])]
                if not pts:
                    continue
                # NX 刀轨在 MCS 坐标系下；根 MCS 已平移到顶面分中原点
                o = tangent_origin("+Z")
                pts = [[round(p[0] + o[0], 3), round(p[1] + o[1], 3),
                        round(p[2] + o[2], 3), p[3]] for p in pts]
                ops_data.append({"name": oname, "setup": f["dir"],
                                 "feature": f["name"], "moves": len(pts),
                                 "path": pts,
                                 "points": [[x[0], x[1], x[2]] for x in pts],
                                 "path_error": err, "tool": tool_name_of(op),
                                 "synthetic": False})
                feat_ops_map.setdefault(f["name"], []).append(oname)
                real.append(oname)
                op_index += 1
            names_u = [n.upper() for n in real]
            want_spot = not any("SPOT" in n for n in names_u)
            want_drill = not any(k in n for n in names_u
                                 for k in ("DRILL", "PECK", "TAP", "BORE"))
            if want_spot or want_drill:
                add_synth_hole(f, center, axis, dia,
                               "合成路径(NX模板未生成)",
                               want_spot=want_spot, want_drill=want_drill)
            continue
        fops = []
        try:
            fops = list(setup.CreateOperationsOnMachiningSuggestion(
                [f["obj"]], ""))
        except Exception as e:
            out["steps"].setdefault("sugg_fail_" + f["dir"],
                                    []).append(f["name"] + ":" + str(e)[:60])
        fops = sorted(fops, key=lambda o: op_rank(getattr(o, "Name", "")))
        for op in fops:
            oname = getattr(op, "Name", "OP")
            pts, err = [], ""
            try:
                setup.GenerateToolPath([op])
                pts, err = read_path_points(op)
            except Exception as e:
                err = str(e)[:100]
            # 钻类的循环事件在 GetPath 里读不到，CL 解析更完整：取点多的来源
            cl_pts, cl_err = path_from_cl(setup, op, outdir, op_index)
            if len(cl_pts) > len(pts):
                pts, err = cl_pts, cl_err
            if pts and any(k in oname.upper() for k in
                           ("SPOT", "DRILL", "PECK", "TAP", "BORE")) \
                    and len(pts) >= 2 and pts[0] != pts[-1]:
                pts = list(pts) + [list(pts[0])]
            if not pts:
                continue
            o = tangent_origin("+Z")
            pts = [[round(p[0] + o[0], 3), round(p[1] + o[1], 3),
                    round(p[2] + o[2], 3), p[3]] for p in pts]
            ops_data.append({"name": oname, "setup": f["dir"],
                             "feature": f["name"], "moves": len(pts),
                             "path": pts,
                             "points": [[x[0], x[1], x[2]] for x in pts],
                             "path_error": err, "tool": tool_name_of(op),
                             "synthetic": False})
            feat_ops_map.setdefault(f["name"], []).append(oname)
            op_index += 1

    out["ops_data"] = ops_data
    out["operations"] = len(ops_data)
    out["toolpath_ok"] = any(o["moves"] > 0 for o in ops_data)

    # 6.5) 非孔特征：面铣 / 型腔铣 / 外形铣（按方向 MCS + 经典工序）
    mill_added = 0
    try:
        proot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.ProgramOrder)
        mroot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineMethod)
        troot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)
        prog = find_group(proot, "PROGRAM")
        methods = [c for c in mroot.GetMembers()
                   if getattr(c, "Name", "") != "NONE"]
        mth = methods[0] if methods else None
        opudf = NXOpen.CAM.OperationCollection.UseDefaultName.FalseValue

        mill_tool = None
        try:
            mill_tool = nc.CreateTool(troot, "mill_planar", "MILL", udf,
                                      "T_MILL_D12")
            tb = nc.CreateMillToolBuilder(mill_tool)
            for attr, val in (("TlDiameterBuilder", 12.0),
                              ("TlFluteLnBuilder", 45.0),
                              ("TlHeightBuilder", 70.0)):
                try:
                    obj = getattr(tb, attr)
                    if hasattr(obj, "Value"):
                        obj.Value = val
                    else:
                        setattr(tb, attr, val)
                except Exception:
                    pass
            tb.Commit()
            tb.Destroy()
        except Exception as e:
            out["steps"]["mill_tool"] = str(e)[:80]

        def mk_matrix(d):
            zx, zy, zz = VEC[d]
            up = (0.0, 0.0, 1.0) if abs(zz) < 0.9 else (0.0, 1.0, 0.0)
            xx = up[1] * zz - up[2] * zy
            xy = up[2] * zx - up[0] * zz
            xz = up[0] * zy - up[1] * zx
            ln = (xx * xx + xy * xy + xz * xz) ** 0.5 or 1.0
            xx, xy, xz = xx / ln, xy / ln, xz / ln
            yx = zy * xz - zz * xy
            yy = zz * xx - zx * xz
            yz = zx * xy - zy * xx
            return ((xx, xy, xz), (yx, yy, yz), (zx, zy, zz))

        def to_part(pts, m, origin):
            rx, ry, rz = m
            res = []
            for p in pts:
                x, y, z = p[0], p[1], p[2]
                res.append([round(rx[0] * x + ry[0] * y + rz[0] * z + origin[0], 3),
                            round(rx[1] * x + ry[1] * y + rz[1] * z + origin[1], 3),
                            round(rx[2] * x + ry[2] * y + rz[2] * z + origin[2], 3),
                            p[3]])
            return res

        mcs_cache = {}

        def mcs_for(d):
            if d in mcs_cache:
                return mcs_cache[d]
            origin = tangent_origin(d)
            if d == "+Z":
                g = find_group(groot, "MCS_MILL") or find_group(groot, "MCS")
                m = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
                mcs_cache[d] = (g, m, origin)
                return mcs_cache[d]
            m = mk_matrix(d)
            mtx = NXOpen.Matrix3x3(m[0][0], m[0][1], m[0][2],
                                   m[1][0], m[1][1], m[1][2],
                                   m[2][0], m[2][1], m[2][2])
            g = find_group(groot, "MCS_" + TAG[d])
            if g is None:
                g = nc.CreateGeometry(groot, "mill_planar", "MCS", udf,
                                      "MCS_" + TAG[d])
            bb = nc.CreateMillOrientGeomBuilder(g)
            try:
                bb.Mcs = part.CoordinateSystems.CreateCoordinateSystem(
                    NXOpen.Point3d(origin[0], origin[1], origin[2]), mtx, False)
            except Exception:
                pass
            try:
                bb.Commit()
            except Exception:
                pass
            bb.Destroy()
            mcs_cache[d] = (g, m, origin)
            return mcs_cache[d]

        def bind_faces(builder, faces, face_geom=False):
            props = ("PartGeometry", "CutAreaGeometry") if face_geom \
                else ("PartGeometry",)
            for prop in props:
                try:
                    pg = getattr(builder, prop)
                    gs = pg.CreateGeometrySet()
                    pg.AppendGeometrySet(gs, faces)
                except Exception:
                    pass

        def set_blank(builder):
            try:
                bg = builder.BlankGeometry
                bg.BlankDefinitionType = bg.BlankDefinitionTypes.AutoBlock
                for a in ("AutoBlockOffsetPositiveX", "AutoBlockOffsetPositiveY",
                          "AutoBlockOffsetPositiveZ", "AutoBlockOffsetNegativeX",
                          "AutoBlockOffsetNegativeY", "AutoBlockOffsetNegativeZ"):
                    try:
                        setattr(bg, a, 2.0)
                    except Exception:
                        pass
                try:
                    bg.ResetBlockSize()
                except Exception:
                    pass
            except Exception:
                pass

        def add_op_record(op, d, m, origin, label, feat_names):
            pts, err = read_path_points(op)
            cl_pts, cl_err = path_from_cl(setup, op, outdir,
                                          op_index + 5000 + mill_added)
            if len(cl_pts) > len(pts):
                pts, err = cl_pts, cl_err
            if not pts:
                return False
            pts = to_part(pts, m, origin)
            ops_data.append({"name": op.Name, "setup": d,
                             "feature": "+".join(feat_names)[:100],
                             "moves": len(pts), "path": pts,
                             "points": [[x[0], x[1], x[2]] for x in pts],
                             "path_error": err,
                             "tool": "D12", "synthetic": False})
            for fn in feat_names:
                feat_ops_map.setdefault(fn, []).append(op.Name)
            out["steps"].setdefault("mill_ops", []).append(
                "%s@%s:%s" % (label, d, op.Name))
            return True

        # 型腔 / 缺口（型腔铣 / 外形铣）
        for kind, typ, subs in (("POCKET", "mill_contour", ("cavity_mill",)),
                                ):
            kfeats = [f for f in feat_info if not f["is_hole"]
                      and kind in f["type"].upper()]
            for f in kfeats:
                faces = list(f["obj"].GetFaces())
                if not faces:
                    continue
                try:
                    mcs, m, origin = mcs_for(f["dir"])
                    mg = nc.CreateGeometry(
                        mcs, "mill_contour", "MILL_GEOM", udf,
                        "MGEOM_" + re.sub(r"[^A-Za-z0-9_]+", "_",
                                          f["name"])[:24])
                    mb = nc.CreateMillGeomBuilder(mg)
                    bind_faces(mb, faces)
                    set_blank(mb)
                    mb.Commit()
                    mb.Destroy()
                    op = None
                    for sub in subs:
                        try:
                            op = oc.Create(prog, mth, mill_tool, mg,
                                           typ, sub, opudf,
                                           kind + "_" +
                                           re.sub(r"[^A-Za-z0-9_]+", "_",
                                                  f["name"])[:24])
                            break
                        except Exception:
                            op = None
                    if op is not None:
                        try:
                            setup.GenerateToolPath([op])
                        except Exception as e:
                            out["steps"]["%s_gen" % kind] = str(e)[:80]
                        added = add_op_record(op, f["dir"], m, origin, kind,
                                              [f["name"]])
                        if added:
                            mill_added += 1
                        else:
                            sp = synthetic_face_path(faces)
                            if sp:
                                oname = kind + "_" + re.sub(
                                    r"[^A-Za-z0-9_]+", "_", f["name"])[:24]
                                ops_data.append({
                                    "name": oname, "setup": f["dir"],
                                    "feature": f["name"], "moves": len(sp),
                                    "path": sp,
                                    "points": [[x[0], x[1], x[2]] for x in sp],
                                    "path_error": "合成铣削路径",
                                    "tool": "D12", "synthetic": True})
                                feat_ops_map.setdefault(f["name"], []).append(oname)
                                out["steps"].setdefault("synth_mill", []).append(oname)
                                mill_added += 1
                except Exception as e:
                    out["steps"]["%s_%s" % (kind, f["name"])] = str(e)[:100]
        out["mill_added"] = mill_added
    except Exception as e:
        out["steps"]["mill_section"] = str(e)[:200]

    # 6.8) 等高开粗（CAVITY_MILL）：沿毛坯外轮廓走刀，缺口/台阶/异形一起铣掉
    try:
        if os.environ.get("NX_DO_ROUGH", "1") != "1":
            out["steps"]["rough"] = "skipped(NX_DO_ROUGH=0)"
            raise StopIteration
        prog2 = find_group(proot, "PROGRAM") if 'proot' in dir() else None
        if prog2 is None:
            proot2 = setup.GetRoot(NXOpen.CAM.CAMSetup.View.ProgramOrder)
            prog2 = find_group(proot2, "PROGRAM")
        mroot2 = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineMethod)
        mth2 = None
        for c in mroot2.GetMembers():
            if getattr(c, "Name", "") != "NONE":
                mth2 = c
                break
        troot2 = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)
        rough_tool = nc.CreateTool(troot2, "mill_planar", "MILL", udf, "T_ROUGH_D10")
        rtb = nc.CreateMillToolBuilder(rough_tool)
        for attr, val in (("TlDiameterBuilder", 10.0),
                          ("TlFluteLnBuilder", 45.0),
                          ("TlHeightBuilder", 70.0)):
            try:
                obj = getattr(rtb, attr)
                if hasattr(obj, "Value"): obj.Value = val
                else: setattr(rtb, attr, val)
            except Exception: pass
        rtb.Commit(); rtb.Destroy()

        # 根 MCS 原点 = +Z 顶面分中
        mcs_r = find_group(groot, "MCS_MILL") or find_group(groot, "MCS")
        zo = tangent_origin("+Z")
        rmb = nc.CreateMillOrientGeomBuilder(mcs_r)
        rmb.Mcs = part.CoordinateSystems.CreateCoordinateSystem(
            NXOpen.Point3d(zo[0], zo[1], zo[2]),
            NXOpen.Matrix3x3(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), False)
        rmb.Commit(); rmb.Destroy()

        rough_op = oc.Create(prog2, mth2, rough_tool, wp,
                             "mill_contour", "cavity_mill", opudf, "OPEN_ROUGH")
        try:
            setup.GenerateToolPath([rough_op])
        except Exception as e:
            out["steps"]["rough_gen"] = str(e)[:100]
        pts_r, err_r = read_path_points(rough_op)
        if not pts_r:
            pts_r, err_r = path_from_cl(setup, rough_op, outdir, op_index + 8000)
        if pts_r:
            o_z = tangent_origin("+Z")
            pts_r = [[round(p[0]+o_z[0],3), round(p[1]+o_z[1],3),
                      round(p[2]+o_z[2],3), p[3]] for p in pts_r]
            ops_data.insert(0, {"name": rough_op.Name, "setup": "+Z",
                           "feature": "型腔开放(毛坯开粗)", "moves": len(pts_r),
                           "path": pts_r,
                           "points": [[x[0],x[1],x[2]] for x in pts_r],
                           "path_error": err_r, "tool": "D10", "synthetic": False})
            out["steps"]["rough"] = "%d pts" % len(pts_r)
        else:
            out["steps"]["rough"] = "empty"

        # 6.8b) 模圣板类加工链：侧面精修/顶面精铣（ms_frame 规则 303/302）
        for nm, typ, sub in (("WALL_FINISH", "mill_planar", "floor_wall"),
                             ("FACE_FINISH", "mill_planar", "face_milling_manual"),
                             ("PLANAR_FINISH", "mill_planar", "planar_mill")):
            try:
                fin = oc.Create(prog2, mth2, rough_tool, wp, typ, sub,
                                opudf, nm)
            except Exception as e:
                out["steps"][nm] = "create ERR " + str(e)[:80]
                continue
            try:
                setup.GenerateToolPath([fin])
            except Exception as e:
                out["steps"][nm + "_gen"] = str(e)[:80]
            pts_f, err_f = read_path_points(fin)
            if not pts_f:
                pts_f, err_f = path_from_cl(setup, fin, outdir,
                                            op_index + 8100)
            if pts_f and len(pts_f) > 3:
                o_z2 = tangent_origin("+Z")
                pts_f = [[round(p[0] + o_z2[0], 3),
                          round(p[1] + o_z2[1], 3),
                          round(p[2] + o_z2[2], 3), p[3]] for p in pts_f]
                ops_data.append({"name": fin.Name, "setup": "+Z",
                                 "feature": "精修", "moves": len(pts_f),
                                 "path": pts_f,
                                 "points": [[x[0], x[1], x[2]] for x in pts_f],
                                 "path_error": err_f,
                                 "tool": "D10", "synthetic": False})
                out["steps"][nm] = "%d pts" % len(pts_f)
            else:
                out["steps"][nm] = "empty"
    except StopIteration:
        pass
    except Exception as e:
        out["steps"]["rough_section"] = str(e)[:200]

    out["operations"] = len(ops_data)
    out["toolpath_ok"] = any(o["moves"] > 0 for o in ops_data)

    # 7) 装夹方向 + 特征/工序映射
    setups = []
    dirs = []
    for f in feat_info:
        if f["dir"] not in dirs:
            dirs.append(f["dir"])
    for d in dirs:
        feats_d = [f for f in feat_info if f["dir"] == d]
        ops_d = [o for o in ops_data if o["setup"] == d]
        if not any(f["machining"] for f in feats_d) and not ops_d:
            continue  # 只显示有加工特征(孔/型腔/缺口/工序)的方向
        setups.append({
            "direction": d,
            "name": DIR_NAMES.get(d, d),
            "merged": [d],
            "origin": list(tangent_origin(d)),
            "face_count": sum(f["nfaces"] for f in feats_d),
            "features": [{"name": f["name"], "type": f["type_display"],
                          "face_tags": f["tags"],
                          "category": f.get("category", ""),
                          "rule": f.get("rule", ""),
                          "plan": [o["name"] for o in f.get("plan", [])],
                          "operations": feat_ops_map.get(f["name"], [])}
                         for f in feats_d],
            "operations": [o["name"] for o in ops_d],
            "tools": {},
        })
    out["setups"] = setups
    # 分中坐标只输出到实际有加工工序的方向（模圣口径）
    out["setup_origins"] = {s["direction"]: list(s["origin"]) for s in setups}
    # 装夹归类表：每个装夹方向下，各特征由哪条规则归入
    try:
        out["setup_rules"] = _msc.RULES
    except Exception:
        out["setup_rules"] = {}
    out["setup_classification"] = {}
    for s in setups:
        feats_cls = []
        for f in feat_info:
            if f["dir"] != s["direction"]:
                continue
            feats_cls.append({"name": f["name"],
                              "category": f.get("category", ""),
                              "rule": f.get("rule", ""),
                              "axis": f.get("axis", ""),
                              "reach": f.get("reach", ""),
                              "reach_blocked_at": f.get("reach_blocked_at"),
                              "reassigned_from": f.get("reassigned_from", ""),
                              "reason": f.get("reason", "")})
        out["setup_classification"][s["direction"]] = {
            "name": s["name"], "origin": list(s["origin"]),
            "rules_used": sorted({x["rule"] for x in feats_cls if x["rule"]}),
            "features": feats_cls}
    out["steps"]["dirs"] = {d: sum(1 for f in feat_info if f["dir"] == d)
                            for d in dirs}

    # 8) 保存带刀轨部件
    try:
        base = os.path.splitext(os.path.basename(PART))[0]
        cam_prt = os.path.join(outdir, "cam_" + base + ".prt")
        try:
            if os.path.exists(cam_prt):
                os.remove(cam_prt)
        except Exception:
            pass
        part.SaveAs(cam_prt)
        out["cam_prt"] = os.path.basename(cam_prt) if os.path.exists(cam_prt) \
            else ""
    except Exception as e:
        out["cam_prt_error"] = str(e)[:150]

    out["success"] = out["operations"] > 0
except Exception:
    import traceback
    out["error"] = traceback.format_exc()[-2000:]
finally:
    out["time_s"] = round(time.time() - t0, 1)
    with open(REPORT, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=2)
