# -*- coding: utf-8 -*-
"""NX 面片提取：从 NXOpen Body 生成可点选面的 STL + face_data.json"""
import os, json, struct, math

import NXOpen
import NXOpen.UF

FACE_TYPE_NAMES = {
    1: "Planar", 2: "Cylindrical", 3: "Conical", 4: "Spherical",
    5: "Toroidal", 6: "Spline", 7: "Blend", 8: "Offset",
    9: "Extruded", 10: "Revolved",
}
DIR_NAMES = {"+Z": "顶面", "-Z": "底面", "+X": "右侧面", "-X": "左侧面",
             "+Y": "后面", "-Y": "前面"}


def face_type_id(face):
    try:
        return int(str(face.SolidFaceType))
    except Exception:
        return 0


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _norm(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _smallest_eigvec(m):
    a = [list(r) for r in m]
    v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    for _ in range(30):
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda ij: abs(a[ij[0]][ij[1]]))
        if abs(a[p][q]) < 1e-12:
            break
        phi = 0.5 * math.atan2(2.0 * a[p][q], a[q][q] - a[p][p])
        c, s = math.cos(phi), math.sin(phi)
        app, aqq, apq = a[p][p], a[q][q], a[p][q]
        a[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq
        a[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq
        a[p][q] = a[q][p] = 0.0
        for r in range(3):
            if r != p and r != q:
                arp, arq = a[r][p], a[r][q]
                a[r][p] = a[p][r] = c * arp - s * arq
                a[r][q] = a[q][r] = s * arp + c * arq
        for r in range(3):
            vrp, vrq = v[r][p], v[r][q]
            v[r][p] = c * vrp - s * vrq
            v[r][q] = s * vrp + c * vrq
    idx = min(range(3), key=lambda i: a[i][i])
    return [v[0][idx], v[1][idx], v[2][idx]], [a[0][0], a[1][1], a[2][2]]


def _axis_dir(vec):
    ax, ay, az = abs(vec[0]), abs(vec[1]), abs(vec[2])
    if az >= ax and az >= ay:
        return "+Z" if vec[2] >= 0 else "-Z"
    if ax >= ay:
        return "+X" if vec[0] >= 0 else "-X"
    return "+Y" if vec[1] >= 0 else "-Y"


def write_facet_mesh(bodies, out_dir, part_name="part", source="NX body"):
    uf = NXOpen.UF.UFSession.GetUFSession()
    params = uf.Facet.AskDefaultParameters()
    os.makedirs(out_dir, exist_ok=True)

    tris = []
    face_entries = []
    cursor = 0
    face_id = 0
    gmin = [float("inf")] * 3
    gmax = [float("-inf")] * 3

    for body in bodies:
        model = uf.Facet.FacetSolid(body.Tag, params)
        try:
            n_faces = uf.Facet.AskNumFaces(model)
            face_by_tag = {str(f.Tag): f for f in body.GetFaces()}
            for fi in range(n_faces):
                tag = uf.Facet.AskSolidFaceOfFaceId(model, fi)
                nf = uf.Facet.AskNumFacetsInFace(model, fi)
                fid = uf.Facet.CycleFacetsInFace(model, fi, -1)
                local = []
                for _k in range(nf):
                    nv, verts = uf.Facet.AskVerticesOfFacet(model, fid)
                    if nv >= 3:
                        p0 = verts[0]
                        for j in range(1, nv - 1):
                            p1, p2 = verts[j], verts[j + 1]
                            n = _cross(_sub(p1, p0), _sub(p2, p0))
                            ln = _norm(n)
                            if ln < 1e-12:
                                continue
                            local.append((n[0] / ln, n[1] / ln, n[2] / ln,
                                          p0, p1, p2, 0.5 * ln))
                    fid = uf.Facet.CycleFacetsInFace(model, fi, fid)
                if not local:
                    continue

                area_sum = sum(t[6] for t in local)
                ns = [sum(t[0] * t[6] for t in local) / area_sum,
                      sum(t[1] * t[6] for t in local) / area_sum,
                      sum(t[2] * t[6] for t in local) / area_sum]
                nlen = _norm(ns)
                avg_n = [ns[0] / nlen, ns[1] / nlen, ns[2] / nlen] if nlen > 1e-9 else [0.0, 0.0, 1.0]

                face = face_by_tag.get(str(tag))
                ft = face_type_id(face) if face is not None else 0
                type_name = FACE_TYPE_NAMES.get(ft, "Spline")

                if ft in (2, 3, 5) and nlen > 1e-9:
                    cov = [[0.0] * 3 for _ in range(3)]
                    for t in local:
                        for r in range(3):
                            for c in range(3):
                                cov[r][c] += t[6] * t[r] * t[c]
                    for r in range(3):
                        for c in range(3):
                            cov[r][c] /= area_sum
                    eig, vals = _smallest_eigvec(cov)
                    direction = _axis_dir(eig) if min(vals) < 0.05 * max(vals) else _axis_dir(avg_n)
                else:
                    direction = _axis_dir(avg_n)

                pts = []
                for t in local:
                    pts.extend((t[3], t[4], t[5]))
                xs = [p[0] for p in pts]
                ys = [p[1] for p in pts]
                zs = [p[2] for p in pts]
                bmin = [min(xs), min(ys), min(zs)]
                bmax = [max(xs), max(ys), max(zs)]
                for i in range(3):
                    gmin[i] = min(gmin[i], bmin[i])
                    gmax[i] = max(gmax[i], bmax[i])
                span = [bmax[i] - bmin[i] for i in range(3)]
                center = [sum(xs) / len(xs), sum(ys) / len(ys), sum(zs) / len(zs)]

                diameter = None
                if type_name in ("Cylindrical", "Conical", "Spherical", "Toroidal"):
                    axis = direction[1]
                    if axis == "Z":
                        diameter = round(min(span[0], span[1]), 2)
                    elif axis == "X":
                        diameter = round(min(span[1], span[2]), 2)
                    else:
                        diameter = round(min(span[0], span[2]), 2)

                for t in local:
                    tris.append((t[0:3], t[3], t[4], t[5]))
                face_entries.append({
                    "face_id": face_id, "nx_face_tag": int(tag),
                    "type": type_name, "face_type_id": ft,
                    "direction": direction,
                    "direction_name": DIR_NAMES.get(direction, direction),
                    "normal": [round(v, 4) for v in avg_n],
                    "diameter": diameter,
                    "center": [round(v, 2) for v in center],
                    "bbox_min": [round(v, 2) for v in bmin],
                    "bbox_max": [round(v, 2) for v in bmax],
                    "tri_start": cursor, "tri_count": len(local),
                })
                cursor += len(local)
                face_id += 1
        finally:
            try:
                uf.Facet.DeleteAllFacetsFromModel(model)
            except Exception:
                pass

    stl_path = os.path.join(out_dir, "model.stl")
    with open(stl_path, "wb") as fh:
        fh.write(b"XC_Tool_nx NX facet export".ljust(80, b" "))
        fh.write(struct.pack("<I", len(tris)))
        for n, p0, p1, p2 in tris:
            fh.write(struct.pack("<12fH", n[0], n[1], n[2],
                                 p0[0], p0[1], p0[2], p1[0], p1[1], p1[2],
                                 p2[0], p2[1], p2[2], 0))

    dims = [gmax[i] - gmin[i] for i in range(3)]
    blank = {"length": round(dims[0], 2), "width": round(dims[1], 2),
             "height": round(dims[2], 2),
             "volume": round(dims[0] * dims[1] * dims[2], 1),
             "min": [round(gmin[0], 2), round(gmin[1], 2), round(gmin[2], 2)],
             "max": [round(gmax[0], 2), round(gmax[1], 2), round(gmax[2], 2)],
             "source": "包容体(优化后)"}

    face_json = os.path.join(out_dir, "face_data.json")
    with open(face_json, "w", encoding="utf-8") as fh:
        json.dump({"part": part_name, "source": source,
                   "total": len(face_entries), "total_triangles": len(tris),
                   "faces": face_entries}, fh, ensure_ascii=False, indent=2)
    return {"faces": len(face_entries), "triangles": len(tris),
            "stl": stl_path, "face_data": face_json, "blank": blank}
