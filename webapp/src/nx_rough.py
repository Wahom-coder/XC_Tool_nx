# -*- coding: utf-8 -*-
"""NX 刀路（模圣式）：特征按方向归类 -> 每方向 MCS/WORKPIECE -> 开粗 -> 特征工序 -> 排序 -> 算刀路
不做校验/后处理/NC。env: NX_PART / NX_REPORT / NX_BLANK / NX_SRC_DIR / NX_LIB_DIR
"""
import os, json, sys, time
import NXOpen
import NXOpen.UF
import NXOpen.CAM

PART = os.environ.get("NX_PART", "")
REPORT = os.environ.get("NX_REPORT", "")
BLANK_JSON = os.environ.get("NX_BLANK", "")
SRC = os.environ.get("NX_SRC_DIR", "")
LIB = os.environ.get("NX_LIB_DIR", r"D:\cwh\XC_Tool_nx")
for p in (SRC, LIB):
    if p and p not in sys.path:
        sys.path.insert(0, p)

DIRS = ["+Z", "-Z", "+X", "-X", "+Y", "-Y"]
VEC = {"+Z": (0.0, 0.0, 1.0), "-Z": (0.0, 0.0, -1.0),
       "+X": (1.0, 0.0, 0.0), "-X": (-1.0, 0.0, 0.0),
       "+Y": (0.0, 1.0, 0.0), "-Y": (0.0, -1.0, 0.0)}
TAG = {"+Z": "ZP", "-Z": "ZN", "+X": "XP", "-X": "XN", "+Y": "YP", "-Y": "YN"}
ORDER = {"ROUGH": 0, "SURFACE": 1, "FACE": 2, "SLOT": 3, "WALL": 4,
         "SPOT": 5, "DRILL": 6, "CHAMFER": 7}

out = {"file": os.path.basename(PART), "success": False, "features": 0,
       "operations": 0, "toolpath_ok": False, "time_s": 0, "steps": {}}
t0 = time.time()


def op_rank(name):
    u = name.upper()
    for k in ("ROUGH", "SURFACE", "FACE", "SLOT", "WALL", "SPOT", "DRILL", "CHAMFER"):
        if k in u:
            return ORDER[k]
    return 9


def parse_cl(pth):
    import re
    pts = []
    cur = [0.0, 0.0, 0.0]
    mode = 0
    if not os.path.exists(pth):
        return pts
    with open(pth, errors="ignore") as fh:
        for line in fh:
            t = line.strip()
            if not t or t.startswith("("):
                continue
            if re.search(r"\bG0\b", t):
                mode = 0
            elif re.search(r"\bG[18]\b", t):
                mode = 1
            if not re.search(r"[XYZ]-?\d", t):
                continue
            def num(letter):
                m = re.search(letter + r"(-?\d+\.?\d*)", t)
                return float(m.group(1)) if m else None
            x, y, z = num("X"), num("Y"), num("Z")
            if x is not None:
                cur[0] = x
            if y is not None:
                cur[1] = y
            if z is not None:
                cur[2] = z
            pts.append([round(cur[0], 3), round(cur[1], 3), round(cur[2], 3),
                        1 if mode == 0 else 0])
    return pts


def parse_clsf(pth):
    import re
    pts = []
    mode = 0
    if not os.path.exists(pth):
        return pts
    with open(pth, errors="ignore") as fh:
        for line in fh:
            t = line.strip()
            if t.startswith("RAPID"):
                mode = 1
                continue
            if t.startswith("FEDRATE") or t.startswith("SPINDL") or t.startswith("COOLNT"):
                continue
            if t.startswith("GOTO") or t.startswith("FROM"):
                m = re.findall(r"-?\d+\.?\d*", t)
                if len(m) >= 3:
                    try:
                        pts.append([round(float(m[0]), 3), round(float(m[1]), 3),
                                    round(float(m[2]), 3), 1 if mode else 0])
                    except Exception:
                        pass
    return pts


CANDS = ["CLSF_CORE", "MILL_3_AXIS", "mill_3_axis", "3_axis_mill", "generic_mill", "shop_mill"]


def path_from_cl(setup, op, outdir, idx):
    pth = os.path.join(outdir, "_tp_%03d.nc" % idx)
    for m in CANDS:
        try:
            setup.Postprocess([op], m, pth, NXOpen.CAM.CAMSetup.OutputUnits.Metric)
            if os.path.exists(pth) and os.path.getsize(pth) > 0:
                if pth.lower().endswith(".cls"):
                    pts = parse_clsf(pth)
                else:
                    pts = parse_cl(pth)
                try:
                    os.remove(pth)
                except Exception:
                    pass
                if pts:
                    return pts, ""
        except Exception:
            continue
    try:
        if os.path.exists(pth):
            os.remove(pth)
    except Exception:
        pass
    return [], "cl empty"


def extract(op):
    entries = []
    try:
        path = op.GetPath()
        try:
            op.SavePath(path)
        except Exception:
            pass
        i = 0
        while len(entries) < 4000 and i < 6000:
            ev = None
            try:
                ev = path.GetToolpathEvent(i)
            except Exception:
                break
            if ev is None:
                break
            m = None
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
                c = None
                try:
                    c = path.GetCircularMotion(i)
                except Exception:
                    c = None
                if c is not None:
                    try:
                        ep = c.EndPoint
                        mt = str(c.MotionType)
                        entries.append([round(ep.X, 3), round(ep.Y, 3), round(ep.Z, 3),
                                        1 if "Rapid" in mt else 0])
                    except Exception:
                        pass
            i += 1
    except Exception as e:
        return entries, str(e)[:80]
    return entries, ""


try:
    session = NXOpen.Session.GetSession()
    uf = NXOpen.UF.UFSession.GetUFSession()
    part = session.Parts.OpenBaseDisplay(PART)[0]
    session.Parts.SetDisplay(part, True, True)
    part = session.Parts.Work
    uf.Cam.InitSession()
    setup = None
    for tpl in ("cam_general", "mill_contour", "mill_planar"):
        try:
            part.CreateCamSetup(tpl)
            setup = part.CAMSetup
            out["steps"]["cam_setup"] = tpl
            break
        except Exception:
            continue
    if setup is None:
        raise RuntimeError("no CAM template")
    nc = setup.CAMGroupCollection
    ops = setup.CAMOperationCollection
    udf = NXOpen.CAM.NCGroupCollection.UseDefaultName.FalseValue
    op_udf = NXOpen.CAM.OperationCollection.UseDefaultName.FalseValue
    bodies = [b for b in part.Bodies]

    try:
        blank = json.loads(BLANK_JSON) if BLANK_JSON else {}
    except Exception:
        blank = {}
    dims = blank.get("dimensions", {})
    bl = float(dims.get("Length", 100.0))
    bw = float(dims.get("Width", 100.0))
    bh = float(dims.get("Height", 50.0))
    bmin = blank.get("min") or [0.0, 0.0, 0.0]
    cx, cy, cz = bmin[0] + bl / 2.0, bmin[1] + bw / 2.0, bmin[2] + bh / 2.0

    # 刀具
    tool_grp = None
    try:
        troot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)
        tool_grp = nc.CreateTool(troot, "mill_planar", "MILL", udf, "T01_MILL_D10")
        b = nc.CreateMillToolBuilder(tool_grp)
        for attr, val in (("TlDiameterBuilder", 10.0), ("TlFluteLnBuilder", 30.0),
                          ("TlHeightBuilder", 50.0)):
            obj = getattr(b, attr)
            if hasattr(obj, "Value"):
                obj.Value = val
            else:
                setattr(b, attr, val)
        b.Commit()
        b.Destroy()
        out["steps"]["tool"] = "T01_MILL_D10"
    except Exception as e:
        out["steps"]["tool"] = "ERROR: " + str(e)[:100]

    # 特征识别 + 方向归类
    from feature_setup_analyzer import _analyze_face_directions
    _dmap, face_lookup, _fi = _analyze_face_directions(uf, bodies)
    feats = []
    seen = set()
    for f in [fc for b in bodies for fc in b.GetFaces()]:
        try:
            sug = setup.FindFeaturesForMachiningSuggestion([f])
            for sf in (list(sug) if sug else []):
                if sf.Name not in seen:
                    seen.add(sf.Name)
                    try:
                        dirs = [face_lookup.get(x.Tag, "+Z") for x in sf.GetFaces()]
                        dom = max(set(dirs), key=dirs.count) if dirs else "+Z"
                    except Exception:
                        dom = "+Z"
                    feats.append({"obj": sf, "name": sf.Name, "dir": dom})
        except Exception:
            pass
    out["features"] = len(feats)
    groups = {}
    for ft in feats:
        groups.setdefault(ft["dir"], []).append(ft)
    out["steps"]["dirs"] = {d: len(v) for d, v in groups.items()}

    groot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.Geometry)
    prog = setup.GetRoot(NXOpen.CAM.CAMSetup.View.ProgramOrder)
    meth = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineMethod)

    def mk_csys(d):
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
        m = NXOpen.Matrix3x3(xx, xy, xz, yx, yy, yz, zx, zy, zz)
        return part.CoordinateSystems.CreateCoordinateSystem(
            NXOpen.Point3d(cx, cy, cz), m, False)

    ops_data = []
    rough_done = False
    for d in DIRS:
        fl = groups.get(d) or []
        if not fl:
            continue
        tag = TAG[d]
        try:
            csys = mk_csys(d)
            mcs = nc.CreateGeometry(groot, "mill_planar", "MCS", udf, "MCS_" + tag)
            try:
                b = nc.CreateMillOrientGeomBuilder(mcs)
                try:
                    b.Mcs = csys
                except Exception as e:
                    out["steps"]["csys_" + tag] = "set err: " + str(e)[:60]
                b.Commit()
                b.Destroy()
            except Exception as e:
                out["steps"]["csysb_" + tag] = "ERROR: " + str(e)[:60]
            wp = nc.CreateGeometry(mcs, "mill_planar", "WORKPIECE", udf, "WP_" + tag)
            b = nc.CreateMillGeomBuilder(wp)
            try:
                pg = b.PartGeometry
                gs = pg.CreateGeometrySet()
                pg.AppendGeometrySet(gs, bodies)
            except Exception:
                pass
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
        except Exception as e:
            out["steps"]["geo_" + tag] = "ERROR: " + str(e)[:100]
            continue

        # 模圣等效：把 MCS 旋转到该装夹方向（立装/翻面），孔工序在该装夹下生成
        try:
            csys_d = mk_csys(d)
            mcs_obj = None
            for g in nc:
                if getattr(g, "Name", "") == "MCS":
                    mcs_obj = g
                    break
            if mcs_obj is not None:
                b = nc.CreateMillOrientGeomBuilder(mcs_obj)
                try:
                    b.Mcs = csys_d
                except Exception as e:
                    out["steps"]["mcsset_" + tag] = str(e)[:60]
                b.Commit()
                b.Destroy()
        except Exception as e:
            out["steps"]["mcsrot_" + tag] = "ERROR: " + str(e)[:80]

        try:
            fops = list(setup.CreateOperationsOnMachiningSuggestion(
                [x["obj"] for x in fl], ""))
        except Exception as e:
            out["steps"]["featops_" + tag] = "ERROR: " + str(e)[:100]
            fops = []
        fops = sorted(fops, key=lambda o: op_rank(getattr(o, "Name", "")))
        fops = [o for o in fops
                if any(k in getattr(o, "Name", "").upper()
                       for k in ("SPOT", "DRILL", "HOLE", "TAP", "BORE"))]
        for op in fops:
            try:
                setup.GenerateToolPath([op])
            except Exception:
                continue
            pts, err = path_from_cl(setup, op, os.path.dirname(REPORT), len(ops_data))
            if not pts:
                pts, err = extract(op)
            ops_data.append({"name": getattr(op, "Name", ""), "setup": d,
                             "moves": len(pts), "path": pts,
                             "points": [[x[0], x[1], x[2]] for x in pts],
                             "path_error": err})

    out["ops_data"] = ops_data
    out["operations"] = len(ops_data)
    out["toolpath_ok"] = any(o["moves"] > 0 for o in ops_data)
    out["success"] = out["operations"] > 0
except Exception:
    import traceback
    out["error"] = traceback.format_exc()[-1500:]
finally:
    out["time_s"] = round(time.time() - t0, 1)
    with open(REPORT, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=2)
