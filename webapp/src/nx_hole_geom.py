# -*- coding: utf-8 -*-
"""孔几何计算（纯 NX UF ctypes）：圆柱面轴线/圆心/半径 + 实体包围盒"""
import ctypes

_func = None


def _ask_face_data():
    global _func
    if _func is not None:
        return _func
    import os
    base = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
    lib = ctypes.CDLL(os.path.join(base, "NXBIN", "libufun.dll"))
    fn = lib.UF_MODL_ask_face_data
    fn.argtypes = [
        ctypes.c_uint,                          # face tag
        ctypes.POINTER(ctypes.c_int),           # type
        ctypes.POINTER(ctypes.c_double * 3),    # point
        ctypes.POINTER(ctypes.c_double * 3),    # direction
        ctypes.POINTER(ctypes.c_double * 6),    # box
        ctypes.POINTER(ctypes.c_double),        # radius
        ctypes.POINTER(ctypes.c_double),        # radial data
        ctypes.POINTER(ctypes.c_int),           # normal reversed
    ]
    fn.restype = ctypes.c_int
    _func = fn
    return fn


def face_data(face_tag):
    """返回 (ok, type, point, dir, box, radius)"""
    fn = _ask_face_data()
    t = ctypes.c_int(0)
    pt = (ctypes.c_double * 3)()
    dr = (ctypes.c_double * 3)()
    box = (ctypes.c_double * 6)()
    rad = ctypes.c_double(0.0)
    rdata = ctypes.c_double(0.0)
    rev = ctypes.c_int(0)
    rc = fn(ctypes.c_uint(face_tag), ctypes.byref(t), pt, dr, box,
            ctypes.byref(rad), ctypes.byref(rdata), ctypes.byref(rev))
    if rc != 0:
        return (False, 0, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0),
                (0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0)
    return (True, int(t.value),
            (float(pt[0]), float(pt[1]), float(pt[2])),
            (float(dr[0]), float(dr[1]), float(dr[2])),
            (float(box[0]), float(box[1]), float(box[2]),
             float(box[3]), float(box[4]), float(box[5])),
            float(rad.value))


def dir_name(vec):
    ax, ay, az = abs(vec[0]), abs(vec[1]), abs(vec[2])
    if az >= ax and az >= ay:
        return "+Z" if vec[2] >= 0 else "-Z"
    if ax >= ay and ax >= az:
        return "+X" if vec[0] >= 0 else "-X"
    return "+Y" if vec[1] >= 0 else "-Y"


def hole_axis(feature):
    """从特征的圆柱面计算孔轴: (center, axis_vec, dir_name, diameter)"""
    pts = []
    axis = None
    boxes = []
    for f in feature.GetFaces():
        if str(f.SolidFaceType) != "2":
            continue
        ok, t, p, d, box, r = face_data(f.Tag)
        if not ok:
            continue
        pts.append(p)
        axis = d
        boxes.append(box)
    if not pts:
        return None
    n = len(pts)
    center = tuple(sum(p[i] for p in pts) / n for i in range(3))
    if axis is None:
        axis = (0.0, 0.0, 1.0)
    # 直径：圆柱面包围盒中非轴向的两个尺寸取均值（更接近孔径）
    dia = 0.0
    if boxes:
        ax, ay, az = abs(axis[0]), abs(axis[1]), abs(axis[2])
        est = []
        for box in boxes:
            dims = [box[3] - box[0], box[4] - box[1], box[5] - box[2]]
            if az >= ax and az >= ay:
                est.extend(dims[:2])
            elif ax >= ay and ax >= az:
                est.extend([dims[1], dims[2]])
            else:
                est.extend([dims[0], dims[2]])
        if est:
            dia = sum(est) / len(est)
    return center, axis, dir_name(axis), dia


def body_bbox(bodies):
    """实体包围盒 (min, max)"""
    lo = [1e30, 1e30, 1e30]
    hi = [-1e30, -1e30, -1e30]
    for body in bodies:
        for f in body.GetFaces():
            ok, t, p, d, box, r = face_data(f.Tag)
            if not ok:
                continue
            for i in range(3):
                lo[i] = min(lo[i], box[i])
                hi[i] = max(hi[i], box[i + 3])
    if lo[0] > hi[0]:
        return ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0])
    return lo, hi


_contain_func = None


def _ask_point_containment():
    """UF_MODL_ask_point_containment(point[3], body, *status)"""
    global _contain_func
    if _contain_func is not None:
        return _contain_func
    import os
    base = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
    lib = ctypes.CDLL(os.path.join(base, "NXBIN", "libufun.dll"))
    fn = lib.UF_MODL_ask_point_containment
    fn.argtypes = [ctypes.POINTER(ctypes.c_double), ctypes.c_uint,
                   ctypes.POINTER(ctypes.c_int)]
    fn.restype = ctypes.c_int
    _contain_func = fn
    return fn


def point_containment(body_tag, point):
    """点与实体的包含关系：1=内部 2=外部 3=边界；None=调用失败"""
    try:
        fn = _ask_point_containment()
        arr = (ctypes.c_double * 3)(float(point[0]), float(point[1]),
                                    float(point[2]))
        st = ctypes.c_int(0)
        rc = fn(arr, ctypes.c_uint(body_tag), ctypes.byref(st))
        if rc != 0:
            return None
        return int(st.value)
    except Exception:
        return None


def synthetic_drill_path(center, axis, dir_name, lo, hi, clearance=5.0):
    """侧孔合成刀路：沿孔轴 快速到安全点 -> 进给钻穿 -> 退回。
    返回 [[x,y,z,rapid], ...]"""
    def dot(a, b):
        return sum(x * y for x, y in zip(a, b))
    extents = [hi[i] - lo[i] for i in range(3)]
    half = max(extents) / 2.0 + 10.0
    ax = axis[0] if dir_name.endswith("X") else 0.0
    ay = axis[1] if dir_name.endswith("Y") else 0.0
    az = axis[2] if dir_name.endswith("Z") else 0.0
    nrm = (ax * ax + ay * ay + az * az) ** 0.5 or 1.0
    ax, ay, az = ax / nrm, ay / nrm, az / nrm
    # 开口端在方向轴上离中心更近的一端
    entry = (center[0] + ax * half, center[1] + ay * half, center[2] + az * half)
    far = (center[0] - ax * half, center[1] - ay * half, center[2] - az * half)
    retract = (entry[0] + ax * clearance, entry[1] + ay * clearance,
               entry[2] + az * clearance)
    return [[round(retract[0], 3), round(retract[1], 3), round(retract[2], 3), 1],
            [round(entry[0], 3), round(entry[1], 3), round(entry[2], 3), 1],
            [round(far[0], 3), round(far[1], 3), round(far[2], 3), 0],
            [round(retract[0], 3), round(retract[1], 3), round(retract[2], 3), 1]]


def synthetic_hole_cycles(center, axis, dir_name, boxes, dia,
                          through=True, clearance=5.0):
    """按孔自身包围盒生成“打点 + 钻孔”两条循环。

    center/axis: hole_axis() 结果
    dir_name: 装夹/开口方向(+X..-Z)，用于把轴向翻到开口侧
    boxes: 孔的圆柱/锥面 bbox 列表 (xmin,ymin,zmin,xmax,ymax,zmax)
    返回 (spot_pts, drill_pts)，元素 [x,y,z,rapid]
    """
    base = {"+X": (1.0, 0.0, 0.0), "-X": (-1.0, 0.0, 0.0),
            "+Y": (0.0, 1.0, 0.0), "-Y": (0.0, -1.0, 0.0),
            "+Z": (0.0, 0.0, 1.0), "-Z": (0.0, 0.0, -1.0)}.get(dir_name)
    ax, ay, az = axis
    n = (ax * ax + ay * ay + az * az) ** 0.5 or 1.0
    ax, ay, az = ax / n, ay / n, az / n
    if base is not None and ax * base[0] + ay * base[1] + az * base[2] < 0:
        ax, ay, az = -ax, -ay, -az

    ct = center[0] * ax + center[1] * ay + center[2] * az
    ts = []
    for b in boxes or []:
        for x in (b[0], b[3]):
            for y in (b[1], b[4]):
                for z in (b[2], b[5]):
                    ts.append(x * ax + y * ay + z * az)
    if ts:
        tmin, tmax = min(ts), max(ts)
    else:
        tmin, tmax = ct - 10.0, ct + 10.0
    if tmax - tmin < 0.5:
        tmin, tmax = ct - 0.25, ct + 0.25

    def P(t):
        return [round(center[0] + ax * (t - ct), 3),
                round(center[1] + ay * (t - ct), 3),
                round(center[2] + az * (t - ct), 3)]

    retract = P(tmax + clearance) + [1]
    entry = P(tmax + 0.5) + [1]
    spot_depth = max(0.5, min(3.0, dia * 0.3)) if dia > 0 else 1.0
    spot_end_t = max(tmin + 0.2, tmax - spot_depth)
    drill_end_t = (tmin - 1.0) if through else tmin
    spot_end = P(spot_end_t) + [0]
    drill_end = P(drill_end_t) + [0]
    return ([retract, entry, spot_end, retract],
            [retract, entry, drill_end, retract])


def synthetic_face_path(faces, step=8.0, clearance=5.0):
    """平面/型腔合成面铣路径：沿面法向俯视的之字形走刀。
    faces: NXOpen.Face 列表（同一方向的一组面）
    返回 [[x,y,z,rapid], ...] 或 None"""
    datas = []
    for f in faces:
        ok, t, p, d, box, r = face_data(f.Tag)
        if not ok:
            continue
        datas.append((p, d, box))
    if not datas:
        return None
    # 主法向
    n = [0.0, 0.0, 0.0]
    for _p, d, _b in datas:
        for i in range(3):
            n[i] += d[i]
    nl = (n[0] ** 2 + n[1] ** 2 + n[2] ** 2) ** 0.5
    if nl < 1e-9:
        return None
    n = [x / nl for x in n]
    # 组包围盒
    lo = [min(b[i] for _p, _d, b in datas) for i in range(3)]
    hi = [max(b[i + 3] for _p, _d, b in datas) for i in range(3)]
    # 平面基向量 u,v (⊥n)
    ref = (0.0, 0.0, 1.0) if abs(n[2]) < 0.9 else (1.0, 0.0, 0.0)
    u = [ref[1] * n[2] - ref[2] * n[1],
         ref[2] * n[0] - ref[0] * n[2],
         ref[0] * n[1] - ref[1] * n[0]]
    ul = (u[0] ** 2 + u[1] ** 2 + u[2] ** 2) ** 0.5 or 1.0
    u = [x / ul for x in u]
    v = [n[1] * u[2] - n[2] * u[1],
         n[2] * u[0] - n[0] * u[2],
         n[0] * u[1] - n[1] * u[0]]
    # 中心与两向跨度
    center = [(lo[i] + hi[i]) / 2.0 for i in range(3)]
    span_u = sum(abs((hi[i] - lo[i]) * u[i]) for i in range(3))
    span_v = sum(abs((hi[i] - lo[i]) * v[i]) for i in range(3))
    if span_u < 1e-6 or span_v < 1e-6:
        # 太窄，退化为单条中线
        span_u = span_v = max(span_u, span_v, 1.0)
    nrows = max(2, int(span_v / step) + 1)
    ncols = max(2, int(span_u / step) + 1)
    def pt(du, dv, off):
        return [round(center[0] + u[0] * du + v[0] * dv + n[0] * off, 3),
                round(center[1] + u[1] * du + v[1] * dv + n[1] * off, 3),
                round(center[2] + u[2] * du + v[2] * dv + n[2] * off, 3)]
    pts = []
    # 起点上方
    pts.append(pt(-span_u / 2, -span_v / 2, clearance) + [1])
    pts.append(pt(-span_u / 2, -span_v / 2, 0.0) + [1])
    for r in range(nrows):
        dv = -span_v / 2 + span_v * r / max(1, nrows - 1)
        us = [(-span_u / 2 + span_u * c / max(1, ncols - 1)) for c in range(ncols)]
        if r % 2 == 1:
            us = list(reversed(us))
        for du in us:
            pts.append(pt(du, dv, 0.0) + [0])
    pts.append(pt(-span_u / 2, -span_v / 2, clearance) + [1])
    return pts


def helical_bore_path(center, axis, dia, lo, hi, tool_d=10.0,
                      stepdown=2.0, per_turn=24, clearance=5.0,
                      stepover=0.7, through=True):
    """大孔铣削：分层 + 同心圆（由内向外），保证中心不剩芯。

    dia <= 2*tool_d 时退化为单圈（刀具可覆盖中心）；
    dia >  2*tool_d 时每层按 stepover*tool_d 由内向外走多圈，直到孔壁。
    center: 轴上一点；axis: 孔轴；dia: 孔径；stepdown: 每层下刀量。
    """
    import math
    n = (axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2) ** 0.5 or 1.0
    ax = [axis[0] / n, axis[1] / n, axis[2] / n]
    ref = (1.0, 0.0, 0.0) if abs(ax[0]) < 0.9 else (0.0, 1.0, 0.0)
    u = [ref[1] * ax[2] - ref[2] * ax[1],
         ref[2] * ax[0] - ref[0] * ax[2],
         ref[0] * ax[1] - ref[1] * ax[0]]
    ul = (u[0] ** 2 + u[1] ** 2 + u[2] ** 2) ** 0.5 or 1.0
    u = [x / ul for x in u]
    v = [ax[1] * u[2] - ax[2] * u[1],
         ax[2] * u[0] - ax[0] * u[2],
         ax[0] * u[1] - ax[1] * u[0]]
    corners = [(lo[0], lo[1], lo[2]), (lo[0], lo[1], hi[2]),
               (lo[0], hi[1], lo[2]), (lo[0], hi[1], hi[2]),
               (hi[0], lo[1], lo[2]), (hi[0], lo[1], hi[2]),
               (hi[0], hi[1], lo[2]), (hi[0], hi[1], hi[2])]
    proj = [sum((c[i] - center[i]) * ax[i] for i in range(3)) for c in corners]
    t_top, t_bot = max(proj), min(proj)
    R = dia / 2.0
    rt = tool_d / 2.0
    # 每层由内向外的一组环半径
    if R <= 2.0 * rt + 1e-6:
        radii = [max(R - rt, 0.0)]
    else:
        radii = []
        r = rt
        while r < R - rt - 1e-6:
            radii.append(r)
            r += stepover * tool_d
        radii.append(R - rt)

    depth = t_top - t_bot
    levels = max(1, int(math.ceil(depth / stepdown)))
    zs = [t_top - depth * (i + 1) / levels for i in range(levels)]
    zs[-1] = t_bot - (0.5 if through else 0.0)

    def pt(t, r, ang):
        return [round(center[0] + ax[0] * t + u[0] * r * math.cos(ang) +
                      v[0] * r * math.sin(ang), 3),
                round(center[1] + ax[1] * t + u[1] * r * math.cos(ang) +
                      v[1] * r * math.sin(ang), 3),
                round(center[2] + ax[2] * t + u[2] * r * math.cos(ang) +
                      v[2] * r * math.sin(ang), 3)]

    pts = []
    safe_t = t_top + clearance
    r0 = radii[0]
    prev_z = t_top
    ang = 0.0
    for z in zs:
        # 快速下到已切过的上一层（或孔口），再螺旋下刀到本层
        pts.append(pt(safe_t, r0, ang) + [1])
        pts.append(pt(prev_z, r0, ang) + [1])
        for i in range(1, per_turn + 1):
            a = ang + 2.0 * math.pi * i / per_turn
            tt = prev_z + (z - prev_z) * i / per_turn
            pts.append(pt(tt, r0, a) + [0])
        ang = ang + 2.0 * math.pi
        # 本层由内向外走同心圆
        for r in radii:
            for i in range(1, per_turn + 1):
                a = ang + 2.0 * math.pi * i / per_turn
                pts.append(pt(z, r, a) + [0])
            ang = ang + 2.0 * math.pi
        pts.append(pt(safe_t, radii[-1], ang) + [1])
        prev_z = z
    return pts


def align_part(uf, bodies):
    """模圣式摆正：平面法向按面积加权 -> 最大面朝下(贴工作台)，最长直边方向朝 +X。
    原地旋转实体（UF_MODL_transform_entities）。
    返回 {"z_axis","x_axis","z_face_area","x_edge_len","big_face_down"} 或 None"""
    import NXOpen
    AXES = ("X", "Y", "Z")
    plan_bins = {"+X": 0.0, "-X": 0.0, "+Y": 0.0, "-Y": 0.0,
                 "+Z": 0.0, "-Z": 0.0}
    for body in bodies:
        for f in body.GetFaces():
            if str(f.SolidFaceType) != "1":
                continue
            ok, t, p, d, box, r = face_data(f.Tag)
            if not ok:
                continue
            dims = [box[3] - box[0], box[4] - box[1], box[5] - box[2]]
            ax, ay, az = abs(d[0]), abs(d[1]), abs(d[2])
            if az >= ax and az >= ay:
                w = dims[0] * dims[1]
            elif ax >= ay and ax >= az:
                w = dims[1] * dims[2]
            else:
                w = dims[0] * dims[2]
            plan_bins[dir_name(d)] += w

    def axis_weight(ax):
        return plan_bins["+" + ax] + plan_bins["-" + ax]

    ranked = sorted(AXES, key=axis_weight, reverse=True)
    z_ax = ranked[0]
    z_sgn = 1.0 if plan_bins["+" + z_ax] >= plan_bins["-" + z_ax] else -1.0
    z_vec = [0.0, 0.0, 0.0]
    z_vec[AXES.index(z_ax)] = z_sgn

    # 边方向统计（排除平行 z 的轴）
    edge_bins = {"+X": 0.0, "-X": 0.0, "+Y": 0.0, "-Y": 0.0,
                 "+Z": 0.0, "-Z": 0.0}
    seen_edges = set()
    for body in bodies:
        for f in body.GetFaces():
            try:
                edges = list(f.GetEdges())
            except Exception:
                continue
            for e in edges:
                if e.Tag in seen_edges:
                    continue
                seen_edges.add(e.Tag)
                try:
                    vv = e.GetVertices()
                    p0 = vv[0]
                    p1 = vv[1]
                except Exception:
                    continue
                dv = [p1.X - p0.X, p1.Y - p0.Y, p1.Z - p0.Z]
                ln = (dv[0] ** 2 + dv[1] ** 2 + dv[2] ** 2) ** 0.5
                if ln < 1e-9:
                    continue
                try:
                    full = e.GetLength()
                except Exception:
                    full = ln
                if abs(full - ln) > 0.5:
                    continue  # 非直线（圆弧等）
                dv = [x / ln for x in dv]
                key = dir_name(dv)
                if ln > edge_bins[key]:
                    edge_bins[key] = ln

    cand = [a for a in AXES if a != z_ax]
    edge_max = max(max(edge_bins["+" + a], edge_bins["-" + a]) for a in AXES)
    lo, hi = body_bbox(bodies)
    ext = {"X": hi[0] - lo[0], "Y": hi[1] - lo[1], "Z": hi[2] - lo[2]}
    if edge_max <= 0:
        # 没有直线边时退化为包容体最长尺寸方向
        cand = sorted(cand, key=lambda a: ext[a], reverse=True)
    else:
        cand = sorted(cand, key=lambda a: edge_bins["+" + a] + edge_bins["-" + a],
                      reverse=True)
    x_ax = cand[0]
    x_sgn = 1.0 if edge_bins["+" + x_ax] >= edge_bins["-" + x_ax] else -1.0
    x_vec = [0.0, 0.0, 0.0]
    x_vec[AXES.index(x_ax)] = x_sgn
    y_vec = [z_vec[1] * x_vec[2] - z_vec[2] * x_vec[1],
             z_vec[2] * x_vec[0] - z_vec[0] * x_vec[2],
             z_vec[0] * x_vec[1] - z_vec[1] * x_vec[0]]
    # 世界坐标 = M * part；最大面法向映射到 -Z（大面朝下贴工作台），
    # 等价于先把法向对到 +Z 再绕 X 轴翻转 180°。
    m16 = [x_vec[0], x_vec[1], x_vec[2], 0.0,
           -y_vec[0], -y_vec[1], -y_vec[2], 0.0,
           -z_vec[0], -z_vec[1], -z_vec[2], 0.0,
           0.0, 0.0, 0.0, 1.0]
    uf.Modl.TransformEntities(len(bodies),
                                  [b.Tag for b in bodies], m16)
    return {"z_axis": ("+" if z_sgn > 0 else "-") + z_ax,
            "x_axis": ("+" if x_sgn > 0 else "-") + x_ax,
            "z_face_area": round(axis_weight(z_ax), 1),
            "x_edge_len": round(max(edge_bins["+" + x_ax],
                                    edge_bins["-" + x_ax]), 1)
            if edge_max > 0 else round(ext[x_ax], 1),
            "applied": True, "big_face_down": True}
