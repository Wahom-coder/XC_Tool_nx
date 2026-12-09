# -*- coding: utf-8 -*-
"""原始 STEP/IGES -> binary STL + face_data.json（仅用于前端“原始模型”预览）
不做任何清理/优化/特征识别，几何就是原始导入结果。

独立运行:
    python step_to_mesh.py <step文件> <输出目录>
"""
import os, json, sys, struct

DIR_NAMES = {"+Z": "顶面", "-Z": "底面", "+X": "右侧面", "-X": "左侧面", "+Y": "后面", "-Y": "前面"}
TYPE_NAMES = {"Plane": "Planar", "Cylinder": "Cylindrical", "Cone": "Conical",
              "Sphere": "Spherical", "Torus": "Toroidal", "BSplineSurface": "Spline"}


def export_step(step_file, out_dir, mesh_size_max=None, mesh_size_min=None):
    import numpy as np
    import gmsh

    os.makedirs(out_dir, exist_ok=True)
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    try:
        gmsh.model.occ.importShapes(step_file)
        gmsh.model.occ.synchronize()
        if mesh_size_max is None:
            bb = gmsh.model.getBoundingBox(-1, -1)
            diag = ((bb[3]-bb[0])**2 + (bb[4]-bb[1])**2 + (bb[5]-bb[2])**2) ** 0.5
            mesh_size_max = max(diag / 70.0, 0.01)
        if mesh_size_min is None:
            mesh_size_min = mesh_size_max / 10.0
        gmsh.option.setNumber("Mesh.MeshSizeMax", mesh_size_max)
        gmsh.option.setNumber("Mesh.MeshSizeMin", mesh_size_min)
        gmsh.option.setNumber("Mesh.Algorithm", 6)
        gmsh.model.mesh.generate(2)

        node_tags, coords, _ = gmsh.model.mesh.getNodes()
        node_coords = {}
        for i, nt in enumerate(node_tags):
            node_coords[int(nt)] = (float(coords[3*i]), float(coords[3*i+1]), float(coords[3*i+2]))

        surfaces = gmsh.model.getEntities(2)
        face_entries = []
        tri_cursor = 0
        all_tris = []

        for face_id, (dim, tag) in enumerate(surfaces):
            stype = gmsh.model.getType(2, tag)
            elem_types, _, elem_nodes = gmsh.model.mesh.getElements(2, tag)
            triangles = []
            for et, enodes in zip(elem_types, elem_nodes):
                if et == 2:
                    for j in range(0, len(enodes), 3):
                        triangles.append((int(enodes[j]), int(enodes[j+1]), int(enodes[j+2])))
            if not triangles:
                continue

            pts_list = []
            normals, areas = [], []
            for tri in triangles:
                p0 = np.array(node_coords[tri[0]])
                p1 = np.array(node_coords[tri[1]])
                p2 = np.array(node_coords[tri[2]])
                n = np.cross(p1-p0, p2-p0)
                a = float(np.linalg.norm(n))
                n_unit = n / a if a > 1e-12 else np.array([0.0, 0.0, 1.0])
                normals.append(n_unit)
                areas.append(a)
                all_tris.append((n_unit, p0, p1, p2))
                pts_list.extend([p0, p1, p2])

            avg_n = np.average(np.array(normals), axis=0, weights=areas) if normals else np.array([0, 0, 1.0])
            ln = np.linalg.norm(avg_n)
            avg_n = avg_n/ln if ln > 1e-12 else np.array([0, 0, 1.0])

            nx, ny, nz = avg_n
            ax, ay, az = abs(nx), abs(ny), abs(nz)
            if az >= ax and az >= ay:
                direction = "+Z" if nz > 0 else "-Z"
            elif ax >= ay and ax >= az:
                direction = "+X" if nx > 0 else "-X"
            else:
                direction = "+Y" if ny > 0 else "-Y"

            pts = np.array(pts_list)
            center = pts.mean(axis=0)
            bbox_min = pts.min(axis=0)
            bbox_max = pts.max(axis=0)

            diameter = None
            if stype in ("Cylinder", "Cone", "Sphere", "Torus"):
                span = bbox_max - bbox_min
                if direction in ("+Z", "-Z"):
                    diameter = round(float(min(span[0], span[1])), 2)
                elif direction in ("+X", "-X"):
                    diameter = round(float(min(span[1], span[2])), 2)
                else:
                    diameter = round(float(min(span[0], span[2])), 2)

            face_entries.append({
                "face_id": face_id, "gmsh_tag": tag,
                "type": TYPE_NAMES.get(stype, stype), "gmsh_type": stype,
                "direction": direction, "direction_name": DIR_NAMES.get(direction, direction),
                "normal": [round(float(v), 4) for v in avg_n],
                "diameter": diameter,
                "center": [round(float(v), 2) for v in center],
                "bbox_min": [round(float(v), 2) for v in bbox_min],
                "bbox_max": [round(float(v), 2) for v in bbox_max],
                "tri_start": tri_cursor, "tri_count": len(triangles),
            })
            tri_cursor += len(triangles)

        stl_path = os.path.join(out_dir, "model.stl")
        with open(stl_path, "wb") as f:
            f.write(b"XC_Tool_nx gmsh export".ljust(80, b" "))
            f.write(struct.pack("<I", len(all_tris)))
            for n, p0, p1, p2 in all_tris:
                f.write(struct.pack("<12fH",
                    float(n[0]), float(n[1]), float(n[2]),
                    float(p0[0]), float(p0[1]), float(p0[2]),
                    float(p1[0]), float(p1[1]), float(p1[2]),
                    float(p2[0]), float(p2[1]), float(p2[2]), 0))

        face_json = os.path.join(out_dir, "face_data.json")
        with open(face_json, "w", encoding="utf-8") as f:
            json.dump({"part": os.path.basename(step_file),
                       "source": "original",
                       "total": len(face_entries),
                       "total_triangles": len(all_tris),
                       "faces": face_entries}, f, ensure_ascii=False, indent=2)
        return {"faces": len(face_entries), "triangles": len(all_tris),
                "stl": stl_path, "face_data": face_json}
    finally:
        gmsh.finalize()


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print("usage: python step_to_mesh.py <step_file> <out_dir>")
        sys.exit(2)
    info = export_step(sys.argv[1], sys.argv[2])
    print(json.dumps(info, ensure_ascii=False))
