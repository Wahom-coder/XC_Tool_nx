# -*- coding: utf-8 -*-
"""NX 模板类型/子类型全量自测：按 config/nx_op_types.json 逐个建工序并生成，
输出每种 type/subtype 是否能出刀路。env: NX_PART / NX_REPORT / NX_STOCK_OFFSET"""
import os, sys, json, time
import NXOpen, NXOpen.CAM, NXOpen.UF

PART = os.environ.get("NX_PART", "")
REPORT = os.environ.get("NX_REPORT", "")
SRC = os.environ.get("NX_SRC_DIR", r"D:\cwh\XC_Tool_nx\webapp\src")
for p in (SRC,):
    if p not in sys.path:
        sys.path.insert(0, p)
from nx_path_reader import read_path_points
from nx_hole_geom import face_data, body_bbox

OUT = {"file": os.path.basename(PART), "results": {}, "time_s": 0}
t0 = time.time()
sess = NXOpen.Session.GetSession()
uf = NXOpen.UF.UFSession.GetUFSession()
p = sess.Parts.OpenBaseDisplay(PART)[0]
sess.Parts.SetDisplay(p, True, True)
p = sess.Parts.Work
part_body = max(list(p.Bodies), key=lambda b: len(b.GetFaces()))
lo, hi = body_bbox([part_body])
uf.Cam.InitSession()
p.CreateCamSetup("mill_contour")
setup = p.CAMSetup
nc = setup.CAMGroupCollection
oc = setup.CAMOperationCollection
groot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.Geometry)
proot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.ProgramOrder)
troot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)
mroot = setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineMethod)


def find_group(root, name):
    try:
        ms = root.GetMembers()
    except Exception:
        return None
    for c in ms:
        if getattr(c, "Name", "").upper() == name.upper():
            return c
        r = find_group(c, name)
        if r is not None:
            return r
    return None


wp = find_group(groot, "WORKPIECE")
prog = find_group(proot, "PROGRAM")
mth = find_group(mroot, "MILL_ROUGH") or [c for c in mroot.GetMembers() if c.Name != "NONE"][0]
# 毛坯块 + WORKPIECE
sb = p.Features.CreateBlockFeatureBuilder(NXOpen.Features.Block.Null)
sb.SetOriginAndLengths(NXOpen.Point3d(lo[0] - 2, lo[1] - 2, lo[2]),
                       str(hi[0] - lo[0] + 4), str(hi[1] - lo[1] + 4), str(hi[2] - lo[2] + 2))
sb.CommitFeature()
sb.Destroy()
stock = [b for b in p.Bodies if b.Tag != part_body.Tag][0]
b = nc.CreateMillGeomBuilder(wp)
pg = b.PartGeometry
gs = pg.CreateGeometrySet()
pg.AppendGeometrySet(gs, [part_body])
bg = b.BlankGeometry
bg.BlankDefinitionType = bg.BlankDefinitionTypes.FromGeometry
gs2 = bg.CreateGeometrySet()
bg.AppendGeometrySet(gs2, [stock])
b.Commit()
b.Destroy()
udf = NXOpen.CAM.OperationCollection.UseDefaultName.FalseValue
tmill = nc.CreateTool(troot, "mill_planar", "MILL", NXOpen.CAM.NCGroupCollection.UseDefaultName.FalseValue, "ST_D10")
tb = nc.CreateMillToolBuilder(tmill)
tb.TlDiameterBuilder.Value = 10.0
tb.Commit()
tb.Destroy()
tdrill = nc.CreateTool(troot, "mill_planar", "MILL", NXOpen.CAM.NCGroupCollection.UseDefaultName.FalseValue, "ST_D3.3")
tb = nc.CreateMillToolBuilder(tdrill)
tb.TlDiameterBuilder.Value = 3.3
tb.Commit()
tb.Destroy()
faces_all = list(part_body.GetFaces())
_top = []
_floors = []
_walls = []
_cyls = []
for _f in faces_all:
    ok, tf_, pf_, nf_, boxf_, rf_ = face_data(_f.Tag)
    if not ok:
        continue
    dz = boxf_[5] - boxf_[2]
    if abs(nf_[2]) > 0.9 and dz < 0.2 and boxf_[5] > hi[2] - 0.3:
        _top.append(_f)
    elif abs(nf_[2]) > 0.9 and dz < 0.2 and boxf_[5] > lo[2] + 0.5:
        _floors.append(_f)
    elif abs(nf_[2]) < 0.1 and dz > 1.0:
        _walls.append(_f)
    if rf_ > 0.5:
        _cyls.append(_f)

def pick_faces(sub):
    u = sub.upper()
    if any(k in u for k in ("FACE", "FACING", "TOP", "SWEEP", "DEBURR")):
        return _top or faces_all
    if any(k in u for k in ("FLOOR", "BOTTOM")):
        return _floors or faces_all
    if any(k in u for k in ("WALL", "SIDE", "PROFILE")):
        return _walls or faces_all
    if any(k in u for k in ("DRILL", "HOLE", "REAM", "TAP", "BORE", "COUNTER")):
        return _cyls or faces_all
    return faces_all
BMAP = {"CavityMilling": "CreateCavityMillingBuilder", "FaceMilling": "CreateFaceMillingBuilder",
        "PlanarMilling": "CreatePlanarMillingBuilder", "ZLevelMilling": "CreateZlevelMillingBuilder",
        "VolumeBased25DMillingOperation": "CreateVolumeBased25dMillingOperationBuilder",
        "CylinderMilling": "CreateCylinderMillingBuilder", "PlungeMilling": "CreatePlungeMillingBuilder",
        "HoleDrilling": "CreateHoleDrillingBuilder", "FeatureMilling": "CreateFeatureMillingBuilder"}
SKIP = {"MILL_CONTROL", "DOCUMENTATION"}
HOLES = {"SPOT_DRILLING", "DRILLING", "DEEP_HOLE_DRILLING", "SEQUENTIAL_DRILLING",
         "SPOT_FACING", "HOLE_MILLING", "BOSS_MILLING", "COUNTERSINKING", "COUNTERBORING",
         "BACK_COUNTER_SINKING", "HOLE_CHAMFER_MILLING", "RADIAL_GROOVE_MILLING",
         "BORING_REAMING", "TAPPING", "THREAD_MILLING", "BOSS_THREAD_MILLING", "REAMING",
         "BORING", "SPOT_DRILLING", "DRILL_CHAMFER", "HOLE_MAKING", "HOLE_MILL",
         "MANUAL_HOLE_MAKING", "PECK_DRILLING"}
reg = json.load(open(os.path.join(os.path.dirname(SRC), "config", "nx_op_types.json"), encoding="utf-8"))
try:
    types_all = list(sess.CAMSession.GetTemplateTypes())
except Exception:
    types_all = []
for _t in types_all:
    if _t in (reg.get("types") or {}):
        continue
    try:
        subs = list(sess.CAMSession.GetTemplateSubtypes(_t, NXOpen.CAM.CAMSession.ObjectSubtype.Operation))
        if subs:
            reg["types"].setdefault(_t, {"subtypes": subs, "used": [], "desc": {}})
    except Exception:
        pass
def attempt(typ, sub, name, faces, tool):
    rec = {}
    try:
        op = oc.Create(prog, mth, tool, wp, typ, sub, udf, name)
        rec["cls"] = op.__class__.__name__
    except Exception as e:
        rec["create_err"] = str(e)[:110]
        return rec
    bld = None
    try:
        meth = BMAP.get(rec["cls"])
        bld = getattr(oc, meth)(op) if meth else oc.CreateBuilder(op)
    except Exception as e:
        rec["builder_err"] = str(e)[:90]
    if bld is not None:
        try:
            pgb = bld.PartGeometry
            g3 = pgb.CreateGeometrySet()
            pgb.AppendGeometrySet(g3, [part_body])
            rec["part"] = "ok"
        except Exception:
            pass
        try:
            cab = bld.CutAreaGeometry
            g4 = cab.CreateGeometrySet()
            cab.AppendGeometrySet(g4, faces)
            rec["cut"] = len(faces)
        except Exception:
            pass
        if sub in HOLES:
            try:
                _hb = bld.Geometry.HoleBossGeom
                if _hb is not None:
                    g5 = _hb.CreateGeometrySet()
                    _hb.AppendGeometrySet(g5, _cyls)
                    rec["holeboss"] = len(_cyls)
            except Exception:
                pass
        try:
            bld.Commit()
        except Exception as e:
            rec["commit_err"] = str(e)[:90]
        try:
            bld.Destroy()
        except Exception:
            pass
    try:
        setup.GenerateToolPath([op])
        rec["status"] = str(op.GetStatus())
    except Exception as e:
        rec["gen_err"] = str(e)[:110]
    pts, err = read_path_points(op)
    cut = [e for e in pts if e[3] == 0]
    rec["n_cut"] = len(cut)
    if cut:
        rec["z"] = [round(min(e[2] for e in cut), 2), round(max(e[2] for e in cut), 2)]
        try:
            op.PerformGougeCheck(NXOpen.CAM.GougeCheckResults.Option.UseOperation)
            rec["gouge"] = int(op.GougeCheckResults.NumbersGouges) if False else int(op.GougeCheckResults.NumberGouges)
        except Exception:
            pass
    return rec

i = 0
for typ, info in (reg.get("types") or {}).items():
    for sub in (info.get("subtypes") or []):
        if sub in SKIP:
            OUT["results"][typ + "/" + sub] = {"skip": "no toolpath"}
            continue
        i += 1
        key = typ + "/" + sub
        tool = tdrill if sub in HOLES else tmill
        sets = [("pick", pick_faces(sub))]
        if sets[0][1] is not faces_all:
            sets.append(("all", faces_all))
        best = None
        for j, (mode, fs) in enumerate(sets):
            rec = attempt(typ, sub, "ST_%d_%d" % (i, j), fs, tool)
            rec["mode"] = mode
            if rec.get("n_cut", 0) > 0:
                best = rec
                break
            if best is None:
                best = rec
        OUT["results"][key] = best
OUT["time_s"] = round(time.time() - t0, 1)
with open(REPORT, "w", encoding="utf-8") as fh:
    json.dump(OUT, fh, ensure_ascii=False, indent=1)
print("SELFTEST DONE", len(OUT["results"]))
