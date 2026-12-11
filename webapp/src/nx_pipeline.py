# -*- coding: utf-8 -*-
"""NX 一键编程 v3（模圣式）：
清线 -> 优化面 -> 真 FBM 特征识别(FeatureRecognitionBuilder) -> 逐特征按方向
建议建工序(CreateOperationsOnMachiningSuggestion) -> NX 生成刀路 ->
原生读取/CL 兜底/侧孔合成路径 -> 保存 cam_*.prt
env: NX_PART / NX_REPORT / NX_MESH_DIR / NX_SRC_DIR / NX_LIB_DIR
"""
import os, sys, json, time, re, csv, math
import NXOpen
import NXOpen.UF
import NXOpen.CAM

PART = os.environ.get("NX_PART", "")
REPORT = os.environ.get("NX_REPORT", "")
MESH_DIR = os.environ.get("NX_MESH_DIR", "")
SRC = os.environ.get("NX_SRC_DIR", "")
LIB = os.environ.get("NX_LIB_DIR", r"D:\cwh\XC_Tool_nx")
try:
    STOCK_OFF = float(os.environ.get("NX_STOCK_OFFSET", "0") or 0)
except Exception:
    STOCK_OFF = 0.0
for p in (SRC, LIB):
    if p and p not in sys.path:
        sys.path.insert(0, p)

# FBSJ 刀库（用户建立的刀库，JSON 由 xlsx 导出）
TOOL_LIB = {}
try:
    with open(os.path.join(os.path.dirname(SRC), "config", "tools_fbsj.json"),
              encoding="utf-8") as _fh:
        TOOL_LIB = json.load(_fh)
except Exception:
    TOOL_LIB = {}


def lib_tool(nc, troot, rec, ttype="mill_planar", subtype="MILL"):
    """按刀库记录建 NX 刀具（同名复用）；返回 (tool, rec)"""
    if not rec:
        return None, None
    name = rec.get("name") or "LIB_TOOL"
    for c in troot.GetMembers():
        if getattr(c, "Name", "") == name:
            return c, rec
    t = nc.CreateTool(troot, ttype, subtype,
                      NXOpen.CAM.NCGroupCollection.UseDefaultName.FalseValue, name)
    bld = None
    for meth in ("CreateDrillStdToolBuilder", "CreateDrillSpotdrillToolBuilder",
                 "CreateMillToolBuilder"):
        try:
            bld = getattr(nc, meth)(t)
            if bld is not None:
                break
        except Exception:
            bld = None
    if bld is not None:
        for attr, val in (("TlDiameterBuilder", float(rec.get("dia") or 0) or 10.0),
                          ("TlFluteLnBuilder", float(rec.get("flute") or 45.0)),
                          ("TlHeightBuilder", float(rec.get("len") or 75.0)),
                          ("TlCor1RadBuilder", float(rec.get("r1") or 0.0))):
            try:
                obj = getattr(bld, attr)
                if hasattr(obj, "Value"):
                    obj.Value = val
                else:
                    setattr(bld, attr, val)
            except Exception:
                pass
        try:
            bld.TlNumFlutesBuilder.Value = int(rec.get("flutes") or 2)
        except Exception:
            pass
        try:
            no = int(float(rec.get("tool_no") or 0))
            if no > 0:
                bld.TlNumberBuilder.Value = no
        except Exception:
            pass
        try:
            bld.Commit()
        except Exception:
            pass
        bld.Destroy()
    return t, rec


def lib_biggest(kind, dia_max, use=None):
    """从刀库挑不超过 dia_max 的最大直径刀（可限定用途）"""
    ts = [t for t in (TOOL_LIB.get("tools") or []) if t.get("type") == kind
          and (t.get("dia") or 0) <= dia_max + 1e-6]
    if use:
        ts2 = [t for t in ts if t.get("use") == use]
        if ts2:
            ts = ts2
    if not ts:
        return lib_pick(kind, dia_max, use)
    return max(ts, key=lambda t: t.get("dia") or 0)


def lib_pick(kind, dia=None, use=None):
    """从刀库挑刀：kind=平底刀/钻头/点钻刀/..., use=开粗/精光/通用"""
    ts = [t for t in (TOOL_LIB.get("tools") or []) if t.get("type") == kind]
    if use:
        ts2 = [t for t in ts if t.get("use") == use]
        if ts2:
            ts = ts2
    if not ts:
        return None
    if dia:
        near = [t for t in ts if abs((t.get("dia") or 0) - dia) <= max(0.06, dia * 0.03)]
        if near:
            return near[0]
        return min(ts, key=lambda t: abs((t.get("dia") or 0) - dia))
    return ts[0]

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


from nx_path_reader import read_path_points   # 原生刀轨读取（1-based / SavePath 顺序 / 圆弧插值）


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


def tool_info(op, nc):
    """读取工序实际刀具：返回 (显示名 Dxx, 刀具库ID, 直径mm)"""
    tid, dia = "", 0.0
    try:
        t = op.GetParent(NXOpen.CAM.CAMSetup.View.MachineTool)
        tid = getattr(t, "Name", "") or ""
        for meth in ("CreateDrillSpotdrillToolBuilder",
                     "CreateDrillStdToolBuilder",
                     "CreateMillToolBuilder"):
            try:
                b = getattr(nc, meth)(t)
            except Exception:
                continue
            try:
                dia = float(b.TlDiameterBuilder.Value)
            except Exception:
                dia = 0.0
            finally:
                try:
                    b.Destroy()
                except Exception:
                    pass
            if dia > 0:
                break
    except Exception:
        pass
    if dia > 0:
        return ("D%.1f" % dia), tid, dia
    return tid, tid, 0.0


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
    orig_body_tags = {b.Tag for b in bodies}      # 之后新增的块体都视为派生毛坯块，结尾删除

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


    def apply_blank_offsets(geom, off):
        """自动块毛坯：先由零件包围盒算出块尺寸（ResetBlockSize），再加每侧余量。
        注意 ResetBlockSize 会把余量清零，所以必须先 Reset 再设余量；
        底面(-Z)是装夹基准，不放余量。返回 [L, W, H] 或错误串。"""
        try:
            b = nc.CreateMillGeomBuilder(geom)
        except Exception as e:
            return "err " + str(e)[:80]
        try:
            bg = b.BlankGeometry
            try:
                bg.BlankDefinitionType = bg.BlankDefinitionTypes.AutoBlock
            except Exception:
                pass
            try:
                bg.ResetBlockSize()
            except Exception:
                pass
            for a, v in (("AutoBlockOffsetPositiveX", off),
                         ("AutoBlockOffsetPositiveY", off),
                         ("AutoBlockOffsetPositiveZ", off),
                         ("AutoBlockOffsetNegativeX", off),
                         ("AutoBlockOffsetNegativeY", off),
                         ("AutoBlockOffsetNegativeZ", 0.0)):
                try:
                    setattr(bg, a, float(v))
                except Exception:
                    pass
            try:
                size = [round(bg.BlockLength, 3), round(bg.BlockWidth, 3),
                        round(bg.BlockHeight, 3)]
            except Exception:
                size = "?"
        finally:
            try:
                b.Commit()
            except Exception:
                pass
            b.Destroy()
        return size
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
    except Exception:
        pass
    b.Commit()
    b.Destroy()
    out["steps"]["blank_block"] = apply_blank_offsets(wp, STOCK_OFF)

    # 3.5) 分中原点：各加工方向包容体外切平面的中心
    from nx_hole_geom import body_bbox
    lo, hi = body_bbox(bodies)
    stock_off = STOCK_OFF
    stock_lo = [round(lo[i] - stock_off, 3) for i in range(3)]
    stock_lo[2] = round(lo[2], 3)          # 底面是装夹基准，不放余量
    stock_hi = [round(hi[i] + stock_off, 3) for i in range(3)]
    stock_size = [round(stock_hi[i] - stock_lo[i], 3) for i in range(3)]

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
    out["stock"] = {
        "source": ("毛坯=零件包容体(自动块)" if abs(STOCK_OFF) < 1e-9
                   else "毛坯=零件包容体+%.1fmm/侧(自动块)" % STOCK_OFF),
        "offset_mm": stock_off,
        "part_min": [round(v, 3) for v in lo],
        "part_max": [round(v, 3) for v in hi],
        "min": stock_lo,
        "max": stock_hi,
        "size": stock_size,
        "blank": out.get("blank", {})
    }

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

    # R11 最少装夹：只含通孔的装夹，若对面装夹已存在且可达，
    # 通孔可从对面钻进，合并到对面并删除该装夹
    try:
        present = {f["dir"] for f in feat_info}
        merged = []
        for d in list(present):
            if d not in VEC3:
                continue
            fs = [f for f in feat_info
                  if f["dir"] == d and f.get("machining")]
            if not fs:
                continue
            if not all(f.get("is_hole") and f.get("through") for f in fs):
                continue
            opp = {"+X": "-X", "-X": "+X", "+Y": "-Y",
                   "-Y": "+Y", "+Z": "-Z", "-Z": "+Z"}[d]
            if opp not in present:
                continue
            ok_all = True
            for f in fs:
                try:
                    fl = f.get("faces") or list(f["obj"].GetFaces())
                    st, _at = _check(fl, opp)
                    if st != "ok":
                        ok_all = False
                        break
                except Exception:
                    ok_all = False
                    break
            if not ok_all:
                continue
            for f in fs:
                f["dir"] = opp
                f["reassigned_from"] = d
                f["reason"] = (f.get("reason", "") +
                               "；通孔可反向钻进，合并到%s装夹(R11)" % opp)
                merged.append({"name": f["name"], "from": d, "to": opp})
                reassigned.append({"name": f["name"], "from": d, "to": opp})
            present.discard(d)
        if merged:
            out["steps"]["setup_merged"] = merged
    except Exception as e:
        out["steps"]["setup_merge_err"] = str(e)[:100]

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
                 ((lib_pick("点钻刀", min(max(dia, 2.0), 3.0)) or {}).get("name")
                  or ("SPOT_D%.1f" % dia)), "打点"),
                ("DRILL", drill_pts,
                 ((lib_pick("钻头", dia) or {}).get("name")
                  or ("D%.1f" % dia)), "钻孔")):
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
                             "tool": tool, "tool_dia": dia, "synthetic": True})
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
                # 圆柱轴向量方向可能是 -Z，必须翻到装夹/开口方向
                ax_use = axis
                try:
                    _b = VEC[f["dir"]]
                    if axis[0] * _b[0] + axis[1] * _b[1] + axis[2] * _b[2] < 0:
                        ax_use = (-axis[0], -axis[1], -axis[2])
                except Exception:
                    pass
                _bore_max = min(16.0, dia * 0.5 - 0.3)
                _bore_rec = lib_biggest("平底刀", _bore_max, "精光") if _bore_max >= 2.0 else None
                _bore_d = float((_bore_rec or {}).get("dia") or 10.0)
                pts = helical_bore_path(center, ax_use, dia, lo, hi, _bore_d,
                                        through=bool(f.get("through", True)))
                oname = "HOLE_MILL_" + _safe_name(f["name"])
                ops_data.append({"name": oname, "setup": f["dir"],
                                 "feature": f["name"], "moves": len(pts),
                                 "path": pts,
                                 "points": [[x[0], x[1], x[2]]
                                            for x in pts],
                                 "path_error": "螺旋铣孔(合成)",
                                 "tool": (_bore_rec or {}).get("name") or "D10",
                                 "tool_dia": _bore_d,
                                 "synthetic": True})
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
            _troot_h = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)
            for op in fops:
                oname = getattr(op, "Name", "OP")
                # —— 刀具换成 FBSJ 刀库（孔：点钻刀/钻头；能对应就用库刀）
                try:
                    _nm_u = oname.upper()
                    if "SPOT" in _nm_u:
                        _lrec = lib_pick("点钻刀", min(max(dia, 2.0), 3.0))
                        _lt, _ = lib_tool(nc, _troot_h, _lrec, "hole_making",
                                          "SPOTDRILLING_TOOL")
                    else:
                        _lrec = lib_pick("钻头", dia)
                        _lt, _ = lib_tool(nc, _troot_h, _lrec, "hole_making",
                                          "DRILLING_TOOL")
                    if _lt is not None:
                        setup.MoveObjects(NXOpen.CAM.CAMSetup.View.MachineTool, [op],
                                          _lt, NXOpen.CAM.CAMSetup.Paste.Inside)
                        out["steps"].setdefault("tool_swap", []).append(
                            "%s->%s" % (oname, (_lrec or {}).get("name")))
                except Exception as e:
                    out["steps"].setdefault("tool_swap_err", []).append(str(e)[:80])
                pts, err = [], ""
                # —— 用模圣模板重建孔工序（SPOT_DRILLING / DRILLING），失败则保留 FBM 工序
                try:
                    _tsub = "SPOT_DRILLING" if "SPOT" in oname.upper() else "DRILLING"
                    _prog = op.GetParent(NXOpen.CAM.CAMSetup.View.ProgramOrder)
                    _mth = op.GetParent(NXOpen.CAM.CAMSetup.View.MachineMethod)
                    _geo = op.GetParent(NXOpen.CAM.CAMSetup.View.Geometry)
                    _lt2 = op.GetParent(NXOpen.CAM.CAMSetup.View.MachineTool)
                    _top = oc.Create(_prog, _mth, _lt2, _geo, "xc_ms_frame",
                                     _tsub,
                                     NXOpen.CAM.OperationCollection.UseDefaultName.FalseValue,
                                     "MS_" + oname[:24])
                    setup.GenerateToolPath([_top])
                    _pts2, _err2 = read_path_points(_top)
                    if len(_pts2) >= 2:
                        op, oname, pts, err = _top, _top.Name, _pts2, _err2
                        out["steps"].setdefault("ms_hole_ops", []).append(
                            "%s(%s)" % (oname, _tsub))
                    else:
                        # 模板孔工序没出刀路：删掉空壳，保留 FBM 工序
                        try:
                            _mk = session.SetUndoMark(
                                NXOpen.Session.MarkVisibility.Invisible, "del_empty_hole")
                            session.UpdateManager.AddObjectsToDeleteList([_top])
                            session.UpdateManager.DoUpdate(_mk)
                        except Exception:
                            pass
                except Exception as e:
                    out["steps"].setdefault("ms_hole_err", []).append(str(e)[:90])
                if not pts:
                    try:
                        setup.GenerateToolPath([op])
                        pts, err = read_path_points(op)   # 原生坐标=零件绝对坐标
                    except Exception as e:
                        err = str(e)[:100]
                if not pts:
                    cl_pts, cl_err = path_from_cl(setup, op, outdir, op_index)
                    if len(cl_pts) > len(pts):
                        o = tangent_origin("+Z")      # CLSF 为 MCS 坐标，补回分中原点
                        pts = [[round(p[0] + o[0], 3), round(p[1] + o[1], 3),
                                round(p[2] + o[2], 3), p[3]] for p in cl_pts]
                        err = cl_err
                op_index += 1
                # 钻孔类：补退刀点，显示完整循环
                if pts and any(k in oname.upper() for k in
                               ("SPOT", "DRILL", "PECK", "TAP", "BORE")) \
                        and len(pts) >= 2 and pts[0] != pts[-1]:
                    pts = list(pts) + [list(pts[0])]
                if not pts:
                    continue
                tlabel, tid, tdia = tool_info(op, nc)
                ops_data.append({"name": oname, "setup": f["dir"],
                                 "feature": f["name"], "moves": len(pts),
                                 "path": pts,
                                 "points": [[x[0], x[1], x[2]] for x in pts],
                                 "path_error": err, "tool": tlabel,
                                 "tool_id": tid, "tool_dia": tdia,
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
            tlabel, tid, tdia = tool_info(op, nc)
            ops_data.append({"name": oname, "setup": f["dir"],
                             "feature": f["name"], "moves": len(pts),
                             "path": pts,
                             "points": [[x[0], x[1], x[2]] for x in pts],
                             "path_error": err, "tool": tlabel,
                             "tool_id": tid, "tool_dia": tdia,
                             "synthetic": False})
            feat_ops_map.setdefault(f["name"], []).append(oname)
            op_index += 1

    _ord = {"OPEN_ROUGH": 0, "FACE_TOP": 1, "FACE_FLOOR": 2,
            "WALL_FINISH": 3, "OUTER_FINISH": 4}
    try:
        ops_data.sort(key=lambda o: _ord.get(o.get("name"), 9))
    except Exception:
        pass
    out["ops_data"] = ops_data
    out["operations"] = len(ops_data)
    out["toolpath_ok"] = any(o["moves"] > 0 for o in ops_data)
    # 6.9) 刀轨自检（NX 实体包含判定）：切削段取刀盘、快移段取刀轴中心
    #      任何刀盘侵入零件 / 快移穿过零件都会记录到工序和总报告，前端直接显示
    try:
        from nx_hole_geom import point_containment
        _cap = 30000
        _cut_hits = 0
        _rap_hits = 0
        _samples = 0
        _checked = 0
        _body_tag = bodies[0].Tag
        for o in ops_data:
            m = o.get("path") or []
            if len(m) < 3:
                continue
            axv = VEC.get(o.get("setup") or "+Z", (0.0, 0.0, 1.0))
            upv = (0.0, 0.0, 1.0) if abs(axv[2]) < 0.9 else (1.0, 0.0, 0.0)
            ux = (upv[1] * axv[2] - upv[2] * axv[1],
                  upv[2] * axv[0] - upv[0] * axv[2],
                  upv[0] * axv[1] - upv[1] * axv[0])
            ul = (ux[0] ** 2 + ux[1] ** 2 + ux[2] ** 2) ** 0.5 or 1.0
            ux = (ux[0] / ul, ux[1] / ul, ux[2] / ul)
            vx = (axv[1] * ux[2] - axv[2] * ux[1],
                  axv[2] * ux[0] - axv[0] * ux[2],
                  axv[0] * ux[1] - axv[1] * ux[0])
            tr = max(0.3, (o.get("tool_dia") or 10.0) / 2.0 - 0.2)
            cut_hits = 0
            rap_hits = 0
            n_s = 0
            ex = []
            for a, b in zip(m, m[1:]):
                dx = b[0] - a[0]
                dy = b[1] - a[1]
                dz = b[2] - a[2]
                L = (dx * dx + dy * dy + dz * dz) ** 0.5
                if L < 1e-9 or n_s >= _cap:
                    continue
                nstep = max(1, int(L / 3.0))
                for k in range(nstep + 1):
                    f = float(k) / nstep
                    x = a[0] + dx * f
                    y = a[1] + dy * f
                    z = a[2] + dz * f
                    if (x < lo[0] - tr - 1 or x > hi[0] + tr + 1
                            or y < lo[1] - tr - 1 or y > hi[1] + tr + 1
                            or z < lo[2] - tr - 1 or z > hi[2] + tr + 1):
                        continue
                    n_s += 1
                    if a[3] == 0 and b[3] == 0:
                        bad = point_containment(_body_tag, (x, y, z)) == 1
                        if not bad:
                            for j in range(8):
                                ang = 2.0 * math.pi * j / 8.0
                                c = math.cos(ang) * tr
                                s_ = math.sin(ang) * tr
                                q = (x + c * ux[0] + s_ * vx[0],
                                     y + c * ux[1] + s_ * vx[1],
                                     z + c * ux[2] + s_ * vx[2])
                                if point_containment(_body_tag, q) == 1:
                                    bad = True
                                    break
                        if bad:
                            cut_hits += 1
                            if len(ex) < 5:
                                ex.append([round(x, 2), round(y, 2), round(z, 2)])
                    elif a[3] == 1 and b[3] == 1:
                        if point_containment(_body_tag, (x, y, z)) == 1:
                            rap_hits += 1
                            if len(ex) < 5:
                                ex.append([round(x, 2), round(y, 2), round(z, 2)])
                    if n_s >= _cap:
                        break
            if n_s:
                o["verify"] = {"cut_hits": cut_hits, "rapid_hits": rap_hits,
                               "samples": n_s, "examples": ex}
                _cut_hits += cut_hits
                _rap_hits += rap_hits
                _samples += n_s
                _checked += 1
        out["verify"] = {"ops_checked": _checked, "samples": _samples,
                         "cut_hits": _cut_hits, "rapid_hits": _rap_hits,
                         "clean": (_cut_hits == 0 and _rap_hits == 0)}
    except Exception as e:
        out["verify"] = {"error": str(e)[:200]}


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
            except Exception:
                pass
            # 余量在 Commit 之后用 apply_blank_offsets() 加（Reset 会清零余量）

        def add_op_record(op, d, m, origin, label, feat_names):
            pts, err = read_path_points(op)
            if not pts:
                # 原生读取失败时才走 CLSF 后处理兜底（CLSF 是 MCS 坐标，需换回零件坐标）
                cl_pts, cl_err = path_from_cl(setup, op, outdir,
                                              op_index + 5000 + mill_added)
                if len(cl_pts) > len(pts):
                    pts, err = to_part(cl_pts, m, origin), cl_err
            if not pts:
                return False
            ops_data.append({"name": op.Name, "setup": d,
                             "feature": "+".join(feat_names)[:100],
                             "moves": len(pts), "path": pts,
                             "points": [[x[0], x[1], x[2]] for x in pts],
                             "path_error": err,
                             "tool": "D12", "tool_dia": 12.0,
                             "synthetic": False})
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
                    apply_blank_offsets(mg, STOCK_OFF)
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
                                    "tool": "D12", "tool_dia": 12.0,
                                    "synthetic": True})
                                feat_ops_map.setdefault(f["name"], []).append(oname)
                                out["steps"].setdefault("synth_mill", []).append(oname)
                                mill_added += 1
                except Exception as e:
                    out["steps"]["%s_%s" % (kind, f["name"])] = str(e)[:100]
        out["mill_added"] = mill_added
    except Exception as e:
        out["steps"]["mill_section"] = str(e)[:200]

    # 6.7) 毛坯：建实体块体并绑成 WORKPIECE 的 3D 毛坯（FromGeometry）
    #      底壁铣/面铣类模板工序要求 WorkpieceHas3dBlank=TRUE，自动块不满足
    stock_body = None
    out["steps"]["blank_size"] = stock_size
    out["steps"]["blank_note"] = ("毛坯=包容体(无余量)" if abs(STOCK_OFF) < 1e-9
                                  else "毛坯=包容体+%.2fmm/侧, 底面不留" % STOCK_OFF)
    try:
        _before = {b.Tag for b in part.Bodies}
        _sb = part.Features.CreateBlockFeatureBuilder(NXOpen.Features.Block.Null)
        _sb.SetOriginAndLengths(
            NXOpen.Point3d(stock_lo[0], stock_lo[1], stock_lo[2]),
            str(stock_size[0]), str(stock_size[1]), str(stock_size[2]))
        _sb.CommitFeature()
        _sb.Destroy()
        _new = [b for b in part.Bodies if b.Tag not in _before]
        stock_body = _new[0] if _new else None
        if stock_body is not None:
            _wb = nc.CreateMillGeomBuilder(wp)
            _bg = _wb.BlankGeometry
            _bg.BlankDefinitionType = _bg.BlankDefinitionTypes.FromGeometry
            _gs = _bg.CreateGeometrySet()
            _bg.AppendGeometrySet(_gs, [stock_body])
            _wb.Commit()
            _wb.Destroy()
            out["steps"]["blank3d"] = "ok"
    except Exception as e:
        out["steps"]["blank3d_err"] = str(e)[:150]

    # 6.8) 开粗 + 顶面面铣（模圣 CAVITY_ROUGH / 飞顶面 口径，NX 型腔铣真实刀轨）
    def _set_feed_speed(op_b, rpm, feed):
        try:
            fb = op_b.FeedsBuilder
            fb.SpindleRpmBuilder.Value = float(rpm)
            fb.FeedCutBuilder.Value = float(feed)
            fb.FeedEngageBuilder.Value = float(feed)
            fb.FeedFirstCutBuilder.Value = float(feed)
            fb.FeedStepoverBuilder.Value = float(feed)
        except Exception:
            pass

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
        for want in ("MILL_ROUGH", "MILL_METHOD", "MILL_SEMI_FINISH", "MILL_FINISH"):
            mth2 = find_group(mroot2, want)
            if mth2 is not None:
                break
        if mth2 is None:
            for c in mroot2.GetMembers():
                if getattr(c, "Name", "") != "NONE":
                    mth2 = c
                    break
        troot2 = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)
        def _mk_lib_tool(kind, dia, use=None, biggest=False):
            """按 FBSJ 刀库建刀（名称/直径/刃长/刃数/刀号取库值）；库缺失时退回同直径普通刀"""
            rec = lib_biggest(kind, dia, use) if biggest else lib_pick(kind, dia, use)
            name = (rec or {}).get("name") or ("T_%s_D%.1f" % (kind, dia))
            for c in troot2.GetMembers():
                if getattr(c, "Name", "") == name:
                    return c, rec
            t = nc.CreateTool(troot2, "mill_planar", "MILL", udf, name)
            b = nc.CreateMillToolBuilder(t)
            d = float((rec or {}).get("dia") or dia)
            fl = float((rec or {}).get("flute") or 45.0)
            ln = float((rec or {}).get("len") or 75.0)
            r1 = float((rec or {}).get("r1") or 0.0)
            nf = int((rec or {}).get("flutes") or 2)
            for attr, val in (("TlDiameterBuilder", d), ("TlFluteLnBuilder", fl),
                              ("TlHeightBuilder", ln), ("TlCor1RadBuilder", r1)):
                try:
                    obj = getattr(b, attr)
                    if hasattr(obj, "Value"):
                        obj.Value = val
                    else:
                        setattr(b, attr, val)
                except Exception:
                    pass
            try:
                b.TlNumFlutesBuilder.Value = nf
            except Exception:
                pass
            try:
                no = int(float((rec or {}).get("tool_no") or 0))
                if no > 0:
                    b.TlNumberBuilder.Value = no
            except Exception:
                pass
            b.Commit(); b.Destroy()
            return t, rec

        _span = min(hi[0] - lo[0], hi[1] - lo[1])
        _max_rough = min(20.0, 0.32 * _span)
        rough_tool, _rough_rec = _mk_lib_tool("平底刀", _max_rough, "开粗", biggest=True)
        _max_fin = min(16.0, 0.32 * _span)
        finish_tool, _fin_rec = _mk_lib_tool("平底刀", _max_fin, "精光", biggest=True)
        out["steps"]["tool_pick"] = {"span": round(_span, 1),
                                     "rough_max": round(_max_rough, 1),
                                     "fin_max": round(_max_fin, 1)}
        out["steps"]["tool_rough"] = (_rough_rec or {}).get("name") or "?"
        out["steps"]["tool_finish"] = (_fin_rec or {}).get("name") or "?"

        m_id = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        o_z = tangent_origin("+Z")

        def _gouges(op):
            try:
                op.PerformGougeCheck(NXOpen.CAM.GougeCheckResults.Option.UseOperation)
                return int(op.GougeCheckResults.NumberGouges)
            except Exception as e:
                return "err " + str(e)[:40]

        def _mk_cavity(name, cut_faces=None, pattern=None, step_pct=None,
                       depth=None, part_stock=0.0, floor_stock=0.0):
            """建一道 NX 型腔铣(cavity_mill)并生成刀轨。毛坯继承 WORKPIECE 自动块。
            返回 (op, pts, err)；pts 为绝对坐标 [[x,y,z,rapid],...]"""
            op = oc.Create(prog2, mth2, rough_tool, wp, "mill_contour",
                           "cavity_mill", opudf, name)
            b = oc.CreateCavityMillingBuilder(op)
            try:
                pg = b.PartGeometry
                gs = pg.CreateGeometrySet()
                pg.AppendGeometrySet(gs, bodies)
                if cut_faces:
                    try:
                        cg = b.CutAreaGeometry
                        gs2 = cg.CreateGeometrySet()
                        cg.AppendGeometrySet(gs2, cut_faces)
                    except Exception as e:
                        out["steps"][name + "_cutarea"] = str(e)[:90]
                try:
                    if pattern:
                        b.CutPattern.CutPattern = getattr(
                            NXOpen.CAM.CutPatternBuilder.Types, pattern)
                    if step_pct is not None:
                        so = b.CutPattern.Stepover
                        so.StepoverType = NXOpen.CAM.StepoverBuilder.StepoverTypes.PercentToolFlat
                        so.PercentToolFlatBuilder.Value = float(step_pct)
                except Exception as e:
                    out["steps"][name + "_pattern"] = str(e)[:80]
                try:
                    cp = b.CutParameters
                    for attr, val in (("PartStock", part_stock), ("FloorStock", floor_stock)):
                        cur = getattr(cp, attr)
                        if hasattr(cur, "Value"):
                            cur.Value = float(val)
                        else:
                            setattr(cp, attr, float(val))
                except Exception as e:
                    out["steps"][name + "_stock"] = str(e)[:80]
                try:
                    if depth is not None:
                        cur = b.DepthPerCut
                        if hasattr(cur, "Value"):
                            cur.Value = float(depth)
                        else:
                            b.DepthPerCut = float(depth)
                        # 型腔铣切削层：恒定层深 + 单层范围（顶面余量 span），层数取整保证末层落在加工面
                        try:
                            cl = b.CutLevel
                            cl.CutLevelType = NXOpen.CAM.CutLevel.Types.Constant
                            span = float(hi[2] + STOCK_OFF - hi[2])
                            if span > 1e-6:
                                cl.RangeType = NXOpen.CAM.CutLevel.RangeTypes.Single
                                cl.SetRangeDepth(0, span, NXOpen.CAM.CutLevel.MeasureTypes.RangeTop)
                                npass = max(1, int(round(span / float(depth))))
                                cl.SetRangeDepthPerCut(0, span / npass)
                            cl.ApplyGlobalDepthPerCut()
                        except Exception as e2:
                            out["steps"][name + "_cutlevel"] = str(e2)[:80]
                except Exception as e:
                    out["steps"][name + "_depth"] = str(e)[:80]
                _set_feed_speed(b, 2500.0, 3500.0)     # 模圣 CAVITY_ROUGH 示范转速/进给
                b.Commit()
            finally:
                b.Destroy()
            try:
                setup.GenerateToolPath([op])
            except Exception as e:
                out["steps"][name + "_gen"] = str(e)[:100]
            pts, err = read_path_points(op)
            if not pts:
                cl_pts, cl_err = path_from_cl(setup, op, outdir,
                                              op_index + 8000 + len(ops_data))
                if len(cl_pts) > len(pts):
                    pts, err = to_part(cl_pts, m_id, o_z), cl_err
            return op, pts, err

        def _mk_ms(name, tpl_sub, cut_faces=None, overrides=None, tool=None):
            """按模圣模板部件(xc_ms_frame = ms_cam_frame 副本)建工序：
            模板自带的切削模式/步距/余量/进退刀全保留，只覆盖需要随毛坯变的量。"""
            ov = overrides or {}
            op = oc.Create(prog2, mth2, tool or rough_tool, wp, "xc_ms_frame", tpl_sub,
                           opudf, name)
            b = oc.CreateBuilder(op)
            try:
                pg = b.PartGeometry
                gs = pg.CreateGeometrySet()
                pg.AppendGeometrySet(gs, bodies)
                if cut_faces:
                    try:
                        cg = b.CutAreaGeometry
                        gs2 = cg.CreateGeometrySet()
                        cg.AppendGeometrySet(gs2, cut_faces)
                    except Exception as e:
                        out["steps"][name + "_cutarea"] = str(e)[:90]
                try:
                    cp = b.CutParameters
                    for attr, val in (("BlankDistance", ov.get("blank_distance")),
                                      ("BlankThickness", ov.get("blank_thickness")),
                                      ("PartStock", ov.get("part_stock")),
                                      ("FloorStock", ov.get("floor_stock"))):
                        if val is None:
                            continue
                        cur = getattr(cp, attr)
                        if hasattr(cur, "Value"):
                            cur.Value = float(val)
                        else:
                            setattr(cp, attr, float(val))
                except Exception as e:
                    out["steps"][name + "_stock"] = str(e)[:80]
                try:
                    if ov.get("depth") is not None:
                        cur = b.DepthPerCut
                        if hasattr(cur, "Value"):
                            cur.Value = float(ov["depth"])
                        else:
                            b.DepthPerCut = float(ov["depth"])
                except Exception as e:
                    out["steps"][name + "_depth"] = str(e)[:80]
                b.Commit()
            finally:
                b.Destroy()
            try:
                setup.GenerateToolPath([op])
            except Exception as e:
                out["steps"][name + "_gen"] = str(e)[:100]
            p_, e_ = read_path_points(op)
            return op, p_, e_

        # ---- 开粗：整零件型腔铣（毛坯=包容体+余量；模圣 CAVITY_ROUGH：FollowPeriphery，侧余量0.2/底余量0.15）
        rough_op = None
        pts_r, err_r = [], ""
        for tpl_sub in ("CAVITY_ROUGH", "CAVITY_BODY"):
            try:
                rough_op, pts_r, err_r = _mk_ms("OPEN_ROUGH", tpl_sub)
                if pts_r:
                    out["steps"]["rough_mode"] = "ms:" + tpl_sub
                    break
            except Exception as e:
                out["steps"]["OPEN_ROUGH_" + tpl_sub] = "ERR " + str(e)[:90]
        if not pts_r:
            rough_op, pts_r, err_r = _mk_cavity("OPEN_ROUGH", pattern="FollowPeriphery",
                                                part_stock=0.2, floor_stock=0.15)
            out["steps"]["rough_mode"] = "nx:cavity_mill"
        if pts_r:
            ops_data.insert(0, {"name": rough_op.Name, "setup": "+Z",
                                "feature": "毛坯开粗(型腔铣)", "moves": len(pts_r),
                                "path": pts_r,
                                "points": [[x[0], x[1], x[2]] for x in pts_r],
                                "path_error": err_r,
                                "tool": (_rough_rec or {}).get("name") or "D10",
                                "tool_dia": float((_rough_rec or {}).get("dia") or 10.0),
                                "synthetic": False})
            out["steps"]["rough"] = "%d pts" % len(pts_r)
            out["steps"]["rough_gouge"] = _gouges(rough_op)
            try:
                out["steps"]["rough_len"] = round(float(rough_op.GetToolpathCuttingLength()), 1)
            except Exception:
                pass
        else:
            out["steps"]["rough"] = "empty"

        # ---- 顶面面铣：模圣 飞顶面（ZigZag、步距 75%、切深 0.5、侧余量 0.1）
        #      只选最高层朝 +Z 的平面；毛坯=包容体(无余量)时顶面没有材料，不生成
        top_faces = []
        for _b in bodies:
            for _f in _b.GetFaces():
                okf, tf, pf, nf, boxf, rf = _face_data(_f.Tag)
                if (okf and abs(nf[2]) > 0.9
                        and abs(boxf[5] - boxf[2]) < 0.2
                        and boxf[5] > hi[2] - 1.0):
                    top_faces.append(_f)
        out["steps"]["top_faces"] = len(top_faces)
        def _mk_planar(name, sub, cut_faces, op_params, tool=None):
            """建 mill_planar 工序（面铣/底壁铣模板式），返回 (op, pts, err)"""
            op = oc.Create(prog2, mth2, tool or rough_tool, wp, "mill_planar",
                           sub, opudf, name)
            b = oc.CreateBuilder(op)
            try:
                pg = b.PartGeometry
                gs = pg.CreateGeometrySet()
                pg.AppendGeometrySet(gs, bodies)
                cg = b.CutAreaGeometry
                gs2 = cg.CreateGeometrySet()
                cg.AppendGeometrySet(gs2, cut_faces)
                try:
                    if op_params.get("auto_wall") is not None:
                        b.Geometry.AutoWallSelection = bool(op_params["auto_wall"])
                except Exception:
                    pass
                try:
                    cp = b.CutParameters
                    for attr, val in (("BlankDistance", op_params.get("blank_distance")),
                                      ("BlankThickness", op_params.get("blank_thickness")),
                                      ("PartStock", op_params.get("part_stock")),
                                      ("FloorStock", op_params.get("floor_stock"))):
                        if val is None:
                            continue
                        cur = getattr(cp, attr)
                        if hasattr(cur, "Value"):
                            cur.Value = float(val)
                        else:
                            setattr(cp, attr, float(val))
                except Exception as e:
                    out["steps"][name + "_stock"] = str(e)[:80]
                try:
                    so = b.BndStepover
                    so.StepoverType = NXOpen.CAM.StepoverBuilder.StepoverTypes.PercentToolFlat
                    so.PercentToolFlatBuilder.Value = float(op_params.get("step_pct", 75.0))
                except Exception:
                    pass
                try:
                    if op_params.get("depth"):
                        cur = b.DepthPerCut
                        if hasattr(cur, "Value"):
                            cur.Value = float(op_params["depth"])
                        else:
                            b.DepthPerCut = float(op_params["depth"])
                except Exception:
                    pass
                _set_feed_speed(b, 2500.0, 3500.0)
                b.Commit()
            finally:
                b.Destroy()
            try:
                setup.GenerateToolPath([op])
            except Exception as e:
                out["steps"][name + "_gen"] = str(e)[:100]
            p_, e_ = read_path_points(op)
            return op, p_, e_

        if not top_faces:
            out["steps"]["FACE_TOP"] = "no top faces"
        elif abs(STOCK_OFF) < 1e-9:
            out["steps"]["FACE_TOP"] = "skip: 毛坯=包容体，顶面无余量"
        else:
            bd = float(STOCK_OFF)
            _tf_len = 0.0
            for _f in top_faces:
                okf, tf_, pf_, nf_, boxf_, rf_ = _face_data(_f.Tag)
                if okf:
                    _tf_len = max(_tf_len, boxf_[3] - boxf_[0], boxf_[4] - boxf_[1])
            _face_max = min(50.0, 0.55 * _tf_len) if _tf_len else 20.0
            face_tool, _face_rec = _mk_lib_tool("平底刀", _face_max, None, biggest=True)
            _face_dia = float((_face_rec or {}).get("dia") or 10.0)
            out["steps"]["tool_face"] = (_face_rec or {}).get("name") or "?"
            _base = {"blank_distance": bd, "part_stock": 0.1, "floor_stock": 0.0,
                     "depth": 0.5, "step_pct": 75.0}
            _thick = dict(_base)
            _thick["blank_thickness"] = bd
            _nowall = dict(_thick)
            _nowall["auto_wall"] = False
            face_try = (
                ("face_milling_manual", "fm_base", _base),
                ("face_milling_manual", "fm_thick", _thick),
                ("face_milling_manual", "fm_nowall", _nowall),
                ("floor_wall", "fw", dict(_base)),
                ("floor_facing", "ff", dict(_base)),
            )
            done = False
            pts_t, err_t, fop = [], "", None
            for tpl_sub in ("TOP_SWEEP", "FACE_TOP"):
                try:
                    fop, pts_t, err_t = _mk_ms("FACE_TOP", tpl_sub, cut_faces=top_faces,
                                               overrides={"blank_distance": bd,
                                                          "floor_stock": 0.0},
                                               tool=face_tool)
                except Exception as e:
                    out["steps"]["FACE_TOP_" + tpl_sub] = "ERR " + str(e)[:90]
                    pts_t = []
                if pts_t and len(pts_t) >= 4:
                    out["steps"]["FACE_TOP_mode"] = "ms:" + tpl_sub
                    done = True
                    break
                out["steps"]["FACE_TOP_" + tpl_sub] = "empty"
            for sub, tagf, prm in (() if done else face_try):
                try:
                    fop, pts_t, err_t = _mk_planar("FACE_TOP_" + tagf, sub, top_faces, prm,
                                                   tool=face_tool)
                except Exception as e:
                    out["steps"]["FACE_TOP_" + tagf] = "create ERR " + str(e)[:90]
                    continue
                if pts_t and len(pts_t) >= 4:
                    out["steps"]["FACE_TOP_mode"] = sub + "/" + tagf
                    out["steps"]["FACE_TOP_try"] = {k: out["steps"].get("FACE_TOP_" + k)
                                                    for k in ("fm_base", "fm_thick", "fm_nowall", "fw", "ff")}
                    done = True
                    break
                out["steps"]["FACE_TOP_" + tagf] = "empty"
            if done:
                ops_data.insert(1, {"name": "FACE_TOP", "setup": "+Z",
                                    "feature": "顶面面铣(飞顶面)", "moves": len(pts_t),
                                    "path": pts_t,
                                    "points": [[x[0], x[1], x[2]] for x in pts_t],
                                    "path_error": err_t,
                                    "tool": (_face_rec or {}).get("name") or "D10",
                                    "tool_dia": _face_dia, "synthetic": False})
                out["steps"]["FACE_TOP"] = "%d pts" % len(pts_t)
                out["steps"]["FACE_TOP_gouge"] = _gouges(fop)
            else:
                # 退回型腔铣选顶面（保证有顶面刀路）
                fop, pts_t, err_t = _mk_cavity("FACE_TOP_CAV", cut_faces=top_faces,
                                               pattern="ZigZag", step_pct=75.0,
                                               depth=0.5, part_stock=0.1, floor_stock=0.0)
                if pts_t:
                    out["steps"]["FACE_TOP_mode"] = "cavity_fallback"
                    ops_data.insert(1, {"name": "FACE_TOP", "setup": "+Z",
                                        "feature": "顶面面铣(型腔铣兜底)", "moves": len(pts_t),
                                        "path": pts_t,
                                        "points": [[x[0], x[1], x[2]] for x in pts_t],
                                        "path_error": err_t,
                                        "tool": (_face_rec or {}).get("name") or "D10",
                                        "tool_dia": _face_dia, "synthetic": False})
                    out["steps"]["FACE_TOP"] = "%d pts" % len(pts_t)
                    out["steps"]["FACE_TOP_gouge"] = _gouges(fop)
                else:
                    out["steps"]["FACE_TOP"] = "empty"

        # ---- 区域面分类 + 精修链（模圣 CONCAVE_FLOOR / CONCAVE_SIDE_FACE / SHAPE_SIDE_FACE）
        floors = []
        walls_all = []
        walls_out = []
        _topz, _botz = hi[2], lo[2]
        for _f in bodies[0].GetFaces():
            okf, tf_, pf_, nf_, boxf_, rf_ = _face_data(_f.Tag)
            if not okf:
                continue
            dz = boxf_[5] - boxf_[2]
            dx = boxf_[3] - boxf_[0]
            dy = boxf_[4] - boxf_[1]
            if (nf_[2] > 0.9 and dz < 0.2 and boxf_[5] < _topz - 1.0
                    and boxf_[5] > _botz + 0.5 and dx * dy > 50.0):
                floors.append(_f)
                continue
            if abs(nf_[2]) < 0.1 and dz > 1.0:
                walls_all.append(_f)
                if ((nf_[0] > 0.9 and abs(boxf_[3] - lo[0]) < 0.5) or
                        (nf_[0] < -0.9 and abs(boxf_[0] - lo[0]) < 0.5) or
                        (nf_[1] > 0.9 and abs(boxf_[4] - hi[1]) < 0.5) or
                        (nf_[1] < -0.9 and abs(boxf_[1] - lo[1]) < 0.5)):
                    walls_out.append(_f)
        _out_tags = {f.Tag for f in walls_out}
        walls_cav = [f for f in walls_all if f.Tag not in _out_tags]
        out["steps"]["region_faces"] = {"floors": len(floors),
                                        "walls_cav": len(walls_cav),
                                        "walls_out": len(walls_out),
                                        "walls_all": len(walls_all)}
        _flen = 0.0
        for _f in floors:
            okf, tf_, pf_, nf_, boxf_, rf_ = _face_data(_f.Tag)
            if okf:
                _flen = max(_flen, min(boxf_[3] - boxf_[0], boxf_[4] - boxf_[1]))
        floor_tool, _floor_rec = _mk_lib_tool(
            "平底刀", min(20.0, 0.45 * _flen) if _flen else 10.0, "精光", biggest=True)
        _floor_dia = float((_floor_rec or {}).get("dia") or 10.0)
        _fin_dia = float((_fin_rec or {}).get("dia") or 10.0)
        out["steps"]["tool_floor"] = (_floor_rec or {}).get("name") or "?"
        for nm, tpl_sub, faces, ov, label, _tool, _dia in (
                ("FACE_FLOOR", "CONCAVE_FLOOR", floors,
                 {"blank_distance": 0.2, "floor_stock": 0.0}, "凹槽底平面(光底)",
                 floor_tool, _floor_dia),
                ("WALL_FINISH", "CONCAVE_SIDE_FACE", walls_cav, {}, "凹槽侧面(等高)",
                 finish_tool, _fin_dia),
                ("OUTER_FINISH", "SHAPE_SIDE_FACE", walls_all, {}, "外形侧面(等高)",
                 finish_tool, _fin_dia)):
            if not faces:
                out["steps"][nm] = "no faces"
                continue
            try:
                fop2, pts_f2, err_f2 = _mk_ms(nm, tpl_sub, cut_faces=faces,
                                              overrides=ov, tool=_tool)
            except Exception as e:
                out["steps"][nm] = "create ERR " + str(e)[:90]
                continue
            if pts_f2 and len(pts_f2) >= 4:
                ops_data.append({"name": nm, "setup": "+Z", "feature": label,
                                 "moves": len(pts_f2), "path": pts_f2,
                                 "points": [[x[0], x[1], x[2]] for x in pts_f2],
                                 "path_error": err_f2,
                                 "tool": (_tool.Name if hasattr(_tool, "Name") else "精刀"),
                                 "tool_dia": _dia, "synthetic": False})
                out["steps"][nm] = "%d pts" % len(pts_f2)
                out["steps"][nm + "_gouge"] = _gouges(fop2)
            else:
                out["steps"][nm] = "empty"

    except Exception as e:
        out["steps"]["rough_section"] = str(e)[:200]

    # 只过滤退化路径；开粗/面铣作为 [非最终] 预览保留
    def _path_len(o):
        p = o.get("path") or []
        s = 0.0
        for i in range(1, len(p)):
            s += ((p[i][0] - p[i - 1][0]) ** 2 +
                  (p[i][1] - p[i - 1][1]) ** 2 +
                  (p[i][2] - p[i - 1][2]) ** 2) ** 0.5
        return s

    _drop_deg = {o.get("name") for o in ops_data
                 if o.get("moves", 0) <= 3 and _path_len(o) < 1.0}
    ops_data = [o for o in ops_data
                if o.get("name") not in _drop_deg]
    for _k in list(feat_ops_map):
        feat_ops_map[_k] = [n for n in feat_ops_map[_k]
                            if n not in _drop_deg]
    # 丢弃 FBM 建议里没建成、只带模板默认大直径刀具(D50等)的空壳工序
    # （只丢弃"大直径 + 点数极少"的空壳，正常的大盘刀面铣保留）
    _drop_big = {o.get("name") for o in ops_data
                 if (o.get("tool_dia") or 0) >= 30.0 and o.get("moves", 0) <= 25}
    if _drop_big:
        ops_data = [o for o in ops_data if o.get("name") not in _drop_big]
        out["steps"]["dropped_big_tool_ops"] = sorted(_drop_big)
        for _k in list(feat_ops_map):
            feat_ops_map[_k] = [n for n in feat_ops_map[_k]
                                if n not in _drop_big]
    _ord = {"OPEN_ROUGH": 0, "FACE_TOP": 1, "FACE_FLOOR": 2,
            "WALL_FINISH": 3, "OUTER_FINISH": 4}
    try:
        ops_data.sort(key=lambda o: _ord.get(o.get("name"), 9))
    except Exception:
        pass
    out["ops_data"] = ops_data
    out["operations"] = len(ops_data)
    out["toolpath_ok"] = any(o["moves"] > 0 for o in ops_data)
    # 6.9) 刀轨自检（NX 实体包含判定）：切削段取刀盘、快移段取刀轴中心
    #      任何刀盘侵入零件 / 快移穿过零件都会记录到工序和总报告，前端直接显示
    try:
        from nx_hole_geom import point_containment
        _cap = 30000
        _cut_hits = 0
        _rap_hits = 0
        _samples = 0
        _checked = 0
        _body_tag = bodies[0].Tag
        for o in ops_data:
            m = o.get("path") or []
            if len(m) < 3:
                continue
            axv = VEC.get(o.get("setup") or "+Z", (0.0, 0.0, 1.0))
            upv = (0.0, 0.0, 1.0) if abs(axv[2]) < 0.9 else (1.0, 0.0, 0.0)
            ux = (upv[1] * axv[2] - upv[2] * axv[1],
                  upv[2] * axv[0] - upv[0] * axv[2],
                  upv[0] * axv[1] - upv[1] * axv[0])
            ul = (ux[0] ** 2 + ux[1] ** 2 + ux[2] ** 2) ** 0.5 or 1.0
            ux = (ux[0] / ul, ux[1] / ul, ux[2] / ul)
            vx = (axv[1] * ux[2] - axv[2] * ux[1],
                  axv[2] * ux[0] - axv[0] * ux[2],
                  axv[0] * ux[1] - axv[1] * ux[0])
            tr = max(0.3, (o.get("tool_dia") or 10.0) / 2.0 - 0.2)
            cut_hits = 0
            rap_hits = 0
            n_s = 0
            ex = []
            for a, b in zip(m, m[1:]):
                dx = b[0] - a[0]
                dy = b[1] - a[1]
                dz = b[2] - a[2]
                L = (dx * dx + dy * dy + dz * dz) ** 0.5
                if L < 1e-9 or n_s >= _cap:
                    continue
                nstep = max(1, int(L / 3.0))
                for k in range(nstep + 1):
                    f = float(k) / nstep
                    x = a[0] + dx * f
                    y = a[1] + dy * f
                    z = a[2] + dz * f
                    if (x < lo[0] - tr - 1 or x > hi[0] + tr + 1
                            or y < lo[1] - tr - 1 or y > hi[1] + tr + 1
                            or z < lo[2] - tr - 1 or z > hi[2] + tr + 1):
                        continue
                    n_s += 1
                    if a[3] == 0 and b[3] == 0:
                        bad = point_containment(_body_tag, (x, y, z)) == 1
                        if not bad:
                            for j in range(8):
                                ang = 2.0 * math.pi * j / 8.0
                                c = math.cos(ang) * tr
                                s_ = math.sin(ang) * tr
                                q = (x + c * ux[0] + s_ * vx[0],
                                     y + c * ux[1] + s_ * vx[1],
                                     z + c * ux[2] + s_ * vx[2])
                                if point_containment(_body_tag, q) == 1:
                                    bad = True
                                    break
                        if bad:
                            cut_hits += 1
                            if len(ex) < 5:
                                ex.append([round(x, 2), round(y, 2), round(z, 2)])
                    elif a[3] == 1 and b[3] == 1:
                        if point_containment(_body_tag, (x, y, z)) == 1:
                            rap_hits += 1
                            if len(ex) < 5:
                                ex.append([round(x, 2), round(y, 2), round(z, 2)])
                    if n_s >= _cap:
                        break
            if n_s:
                o["verify"] = {"cut_hits": cut_hits, "rapid_hits": rap_hits,
                               "samples": n_s, "examples": ex}
                _cut_hits += cut_hits
                _rap_hits += rap_hits
                _samples += n_s
                _checked += 1
        out["verify"] = {"ops_checked": _checked, "samples": _samples,
                         "cut_hits": _cut_hits, "rapid_hits": _rap_hits,
                         "clean": (_cut_hits == 0 and _rap_hits == 0)}
    except Exception as e:
        out["verify"] = {"error": str(e)[:200]}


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
                          "ms_ops": [
                              {"name": o.get("name", ""),
                               "template": o.get("template", ""),
                               "subop": o.get("subop", ""),
                               "tool": o.get("tool", "")}
                              for o in f.get("plan", [])],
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

    # 7.5) 模圣生产任务包：JSON + 工序表 CSV（给模圣 GUI 用）
    try:
        base_name = os.path.splitext(os.path.basename(PART))[0]
        ms_task = {
            "format": "MS_NXTOOLS_TASK",
            "version": 1,
            "part": out.get("name") or os.path.basename(PART),
            "source": os.path.basename(PART),
            "units": "mm",
            "generated_by": "XC_Tool_nx",
            "notes": [
                "在模圣 GUI 中按 direction 建立 MCS，origin 为分中原点",
                "按 template / subop 调用模圣模板工序",
                "face_tags 为 NX 面 Tag；重新打开后 Tag 可能变化，请优先按 face_samples 的中心/包围盒选面",
                "tool / speed / feed / cut_depth 来自模圣规则匹配",
                "ms_ops 是模圣 GUI 的生产依据；generated_ops 仅为本工具预览，不作为最终刀路",
                "开粗/面铣/侧壁精修最终由模圣模板生成；webapp 中保留 [非最终] 预览",
                "开粗/面铣需要毛坯；stock 默认=零件包容体，可在网页设置每侧余量"
            ],
            "stock": out.get("stock", {}),
            "preprocess": {
                "straighten": out.get("align", {}),
                "curves_deleted": out.get("curves_deleted", 0),
                "optimize_faces": {
                    "ok": bool(out.get("optimize_ok", False)),
                    "faces_before": out.get("faces_before_opt", 0),
                    "faces_after": out.get("faces", 0),
                    "tolerance_mm": 0.01
                },
                "prepared_prt": out.get("cam_prt")
                or ("cam_" + base_name + ".prt"),
                "note": "模圣请打开 prepared_prt，或对原始零件执行同样的摆正+优化面；"
                        "face_samples 用中心/包围盒选面"
            },
            "summary": {},
            "setups": []
        }
        ms_rows = []
        total_ms_ops = 0
        for s in setups:
            d = s["direction"]
            origin = list(s["origin"])
            ms_setup = {"direction": d, "name": s["name"],
                        "mcs_origin": origin, "features": []}
            for f in feat_info:
                if f["dir"] != d:
                    continue
                gen_ops = [o for o in ops_data
                           if o.get("feature") == f["name"]]
                ms_ops = []
                for o in f.get("plan", []):
                    ms_ops.append({
                        "name": o.get("name", ""),
                        "template": o.get("template", ""),
                        "subop": o.get("subop", ""),
                        "mode": o.get("mode", o.get("kind", 0)),
                        "kind": o.get("kind", o.get("mode", 0)),
                        "stage": o.get("stage", ""),
                        "tool": o.get("tool", ""),
                        "speed": o.get("speed"),
                        "feed": o.get("feed"),
                        "cut_depth": o.get("cut_depth"),
                        "side_stock": o.get("side_stock"),
                        "bottom_stock": o.get("bottom_stock")
                    })
                # 大孔兜底：没有匹配到孔段时，按模圣 HOLE_MILLING 模板
                if (not ms_ops and f.get("is_hole")
                        and f.get("dia", 0) >= 20.0):
                    ms_ops.append({
                        "name": "大孔螺旋铣", "template": "ms_cam_frame",
                        "subop": "HOLE_MILLING", "mode": 202, "kind": 202,
                        "stage": "精加工", "tool": "D10",
                        "speed": None, "feed": None,
                        "cut_depth": None, "side_stock": None,
                        "bottom_stock": None})
                total_ms_ops += len(ms_ops)
                fl = f.get("faces") or []
                if not fl and f.get("obj") is not None:
                    try:
                        fl = list(f["obj"].GetFaces())
                    except Exception:
                        fl = []
                face_samples = []
                for fc in fl[:30]:
                    okf, tf, pf, nf, boxf, rf = _face_data(fc.Tag)
                    if not okf:
                        continue
                    face_samples.append({
                        "tag": str(fc.Tag),
                        "type": int(tf),
                        "center": [round((boxf[0] + boxf[3]) / 2.0, 3),
                                   round((boxf[1] + boxf[4]) / 2.0, 3),
                                   round((boxf[2] + boxf[5]) / 2.0, 3)],
                        "normal": [round(v, 3) for v in nf],
                        "box": [round(v, 3) for v in boxf],
                        "radius": round(rf, 3)
                    })
                ms_setup["features"].append({
                    "name": f["name"],
                    "type": f["type_display"],
                    "category": f.get("category", ""),
                    "diameter": f.get("dia", 0),
                    "axis": f.get("axis", ""),
                    "rule": f.get("rule", ""),
                    "reach": f.get("reach", ""),
                    "face_count": f.get("nfaces", 0),
                    "face_tags": f["tags"],
                    "face_samples": face_samples,
                    "ms_ops": ms_ops,
                    "generated_ops": [
                        {"name": g.get("name", ""),
                         "tool": g.get("tool", ""),
                         "moves": g.get("moves", 0),
                         "synthetic": bool(g.get("synthetic"))}
                        for g in gen_ops]
                })
                if not ms_ops:
                    ms_rows.append(
                        [d, s["name"]] + [round(v, 3) for v in origin] +
                        [f["name"], f["type_display"],
                         f.get("category", ""), f.get("dia", 0),
                         f.get("axis", ""), f.get("rule", ""),
                         f.get("reach", ""),
                         "", "", "", "", "", "", "", "",
                         ("仅合成" if gen_ops else "仅规划"),
                         "/".join(g.get("name", "") for g in gen_ops)])
                for o in ms_ops:
                    status = "模圣模板"
                    if any(not g.get("synthetic") for g in gen_ops):
                        status = "NX真实"
                    ms_rows.append(
                        [d, s["name"]] + [round(v, 3) for v in origin] +
                        [f["name"], f["type_display"],
                         f.get("category", ""), f.get("dia", 0),
                         f.get("axis", ""), f.get("rule", ""),
                         f.get("reach", ""),
                         o.get("template", ""), o.get("subop", ""),
                         o.get("name", ""), o.get("mode", o.get("kind", "")),
                         o.get("tool", ""),
                         "" if o.get("speed") is None else o.get("speed"),
                         "" if o.get("feed") is None else o.get("feed"),
                         "" if o.get("cut_depth") is None else o.get("cut_depth"),
                         status,
                         "/".join(g.get("name", "") for g in gen_ops)])
            if ms_setup["features"]:
                ms_task["setups"].append(ms_setup)
        ms_task["summary"] = {
            "setups": len(ms_task["setups"]),
            "features": sum(len(s["features"]) for s in ms_task["setups"]),
            "ms_ops": total_ms_ops,
            "ms_template_ops": total_ms_ops,
            "nx_real_ops": sum(1 for o in ops_data if not o.get("synthetic")),
            "synthetic_ops": sum(1 for o in ops_data if o.get("synthetic"))
        }
        ms_json = os.path.join(outdir, "ms_task_" + base_name + ".json")
        with open(ms_json, "w", encoding="utf-8") as fh:
            json.dump(ms_task, fh, ensure_ascii=False, indent=2)
        out["ms_task_url"] = os.path.basename(ms_json)
        ms_csv = os.path.join(outdir, "ms_sheet_" + base_name + ".csv")
        with open(ms_csv, "w", encoding="utf-8-sig", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["装夹方向", "装夹名称", "分中X", "分中Y", "分中Z",
                        "特征", "特征类型", "类别", "直径mm", "轴向",
                        "归类规则", "可达性", "模圣模板", "模板工序",
                        "工序名称", "模式", "刀具", "转速", "进给",
                        "切深", "自动生成状态", "已生成工序"])
            w.writerows(ms_rows)
        out["ms_sheet_url"] = os.path.basename(ms_csv)
        out["ms_task"] = ms_task
    except Exception as e:
        out["steps"]["ms_task_err"] = str(e)[:150]

    # 7.5) 删除过程中派生出来的块体（特征建议/自动块产生的毛坯块），只保留零件实体
    try:
        stray = [b for b in part.Bodies if b.Tag not in orig_body_tags]
        if stray:
            mark = session.SetUndoMark(NXOpen.Session.MarkVisibility.Invisible, "del_stray")
            session.UpdateManager.AddObjectsToDeleteList(stray)
            session.UpdateManager.DoUpdate(mark)
        out["steps"]["stray_bodies_deleted"] = len(stray)
    except Exception as e:
        out["steps"]["stray_bodies_err"] = str(e)[:100]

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

    # 模板类型/子类型覆盖率（清单见 config/nx_op_types.json）
    try:
        with open(os.path.join(os.path.dirname(SRC), "config", "nx_op_types.json"),
                  encoding="utf-8") as _fh:
            _reg = json.load(_fh)
        _cov = {}
        for _k, _v in (_reg.get("types") or {}).items():
            _cov[_k] = {"used": len(_v.get("used") or []),
                        "total": len(_v.get("subtypes") or []),
                        "called": _v.get("used") or []}
        out["op_coverage"] = _cov
    except Exception as e:
        out["op_coverage"] = {"error": str(e)[:120]}

    out["success"] = out["operations"] > 0
except Exception:
    import traceback
    out["error"] = traceback.format_exc()[-2000:]
finally:
    out["time_s"] = round(time.time() - t0, 1)
    with open(REPORT, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=2)
