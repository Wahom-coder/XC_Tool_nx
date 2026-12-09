# -*- coding: utf-8 -*-
"""NX journal: 只打开零件并提取原始面片（不删线、不优化面、不识别特征）
用于前端“原始模型”显示。
环境变量: NX_PART / NX_REPORT / NX_MESH_DIR / NX_SRC_DIR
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
from nx_facets import write_facet_mesh


def main():
    session = NXOpen.Session.GetSession()
    out = {"name": "", "bodies": 0, "faces": 0, "stage": "preview"}

    result = session.Parts.OpenBaseDisplay(PART)
    part = result[0]
    session.Parts.SetDisplay(part, True, True)
    part = session.Parts.Work
    out["name"] = part.Name

    bodies = [b for b in part.Bodies]
    out["bodies"] = len(bodies)
    out["faces"] = sum(len(b.GetFaces()) for b in bodies)

    if MESH_DIR:
        info = write_facet_mesh(bodies, MESH_DIR,
                                part_name=os.path.basename(PART),
                                source="original")
        out["mesh_faces"] = info["faces"]
        out["mesh_triangles"] = info["triangles"]
        out["mesh_source"] = "original"

    with open(REPORT, "w", encoding="utf-8") as fp:
        json.dump(out, fp, ensure_ascii=False)


main()
