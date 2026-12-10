# -*- coding: utf-8 -*-
"""NX CAM 一键编程 Web 应用
两步流程：
  1) 选择文件 → 立即显示原始模型（NX 只做面片提取，不做任何修改）
  2) 点击开始分析 → NX 清理曲线 → 优化面 → 特征识别 → 优化后模型面片

启动: python app.py
"""
import os, json, re, shutil, subprocess, sys, threading, uuid
from pathlib import Path
from flask import Flask, render_template, request, jsonify, send_file, redirect, \
    make_response

NX_EXE = r"D:\software\UG2412\NXBIN\run_journal.exe"
BASE = Path(__file__).resolve().parent
UPLOAD = BASE / "uploads"
RESULTS = BASE / "results"
SRC = BASE / "src"
NX_JOURNAL = SRC / "nx_journal.py"
NX_PREVIEW = SRC / "nx_preview.py"
MESHER = SRC / "step_to_mesh.py"
NX_ROUGH = SRC / "nx_rough.py"
NX_PIPELINE = SRC / "nx_pipeline.py"
NX_READ_PATHS = SRC / "nx_read_paths.py"
NX_LIB = r"D:\cwh\XC_Tool_nx"
# STEP/IGES 预览网格必须用带 gmsh 的 Python（服务本身可由其他环境启动）
MESH_PY = os.environ.get("NX_MESH_PY", r"D:\software\miniconda3\python.exe")
if not Path(MESH_PY).exists():
    MESH_PY = sys.executable

app = Flask(__name__)
app.config["TEMPLATES_AUTO_RELOAD"] = True
app.jinja_env.auto_reload = True
jobs = {}
UPLOADED_NAMES = set()


def nx_env():
    env = os.environ.copy()
    env["UGII_BASE_DIR"] = r"D:\software\UG2412"
    env["UGII_ROOT_DIR"] = r"D:\software\UG2412\UGII"
    env["SPLM_LICENSE_SERVER"] = r"C:\ProgramData\Siemens\siemens_SSQ.dat"
    env["UGII_LANG"] = "simpl_chinese"
    env["PATH"] = r"D:\software\UG2412\UGII;D:\software\UG2412\NXBIN;" + env.get("PATH", "")
    env["NX_SRC_DIR"] = str(SRC)
    env["NX_LIB_DIR"] = NX_LIB
    return env


def _cleanup_translation(pf):
    try:
        for f in os.listdir(UPLOAD):
            fp = os.path.join(UPLOAD, f)
            if not os.path.isfile(fp):
                continue
            fl = f.lower()
            if f in UPLOADED_NAMES:
                continue
            if fl.endswith(".log") or fl.endswith(".prt"):
                os.remove(fp)
    except Exception:
        pass


def _load_report(report_file, item):
    if report_file.exists():
        try:
            with open(report_file, encoding="utf-8") as fh:
                item.update(json.load(fh))
        except Exception as e:
            item["nx_error"] = "report read: " + str(e)
    else:
        item.setdefault("nx_error", "NX produced no report")


def _attach_mesh(item, mesh_dir, url_name):
    if (mesh_dir / "model.stl").exists() and (mesh_dir / "face_data.json").exists():
        try:
            with open(mesh_dir / "face_data.json", encoding="utf-8") as fh:
                fd = json.load(fh)
            item["mesh_url"] = url_name
            item["mesh_faces"] = fd["total"]
            item["mesh_triangles"] = fd["total_triangles"]
            item.setdefault("faces", fd["total"])
            return True
        except Exception as e:
            item["mesh_error"] = "mesh data: " + str(e)
    return False


def _clean_generated(job_dir):
    """重跑前删除上一次的刀路/网格/报告，保留原始预览 preview_*"""
    if not job_dir.exists():
        return
    for p in job_dir.iterdir():
        n = p.name
        if n.startswith(("mesh_", "cam_", "report_", "_cltmp_",
                         "ms_task_", "ms_sheet_")):
            try:
                if p.is_dir():
                    shutil.rmtree(p)
                else:
                    p.unlink()
            except Exception:
                pass


def _run_preview(job_id):
    job = jobs[job_id]
    job["stage"] = "preview"
    job["status"] = "running"
    results = []
    job_dir = RESULTS / job_id
    job_dir.mkdir(parents=True, exist_ok=True)

    for idx, pf in enumerate(job["files"]):
        job["progress"] = "读取原始模型 %d/%d: %s" % (idx + 1, len(job["files"]), Path(pf).name)
        mesh_dir = job_dir / ("preview_%d" % idx)
        ext = Path(pf).suffix.lower()
        item = {"file": Path(pf).name}

        if ext in (".step", ".stp", ".igs", ".iges"):
            # 轻量网格：1~3 秒显示原始几何，不启动 NX
            try:
                res = subprocess.run([MESH_PY, str(MESHER), pf, str(mesh_dir)],
                                     timeout=120, capture_output=True, text=True,
                                     encoding="utf-8", errors="replace")
                if not _attach_mesh(item, mesh_dir, "preview_%d" % idx):
                    item["mesh_error"] = (res.stderr or res.stdout or "preview failed")[-300:]
            except Exception as e:
                item["mesh_error"] = str(e)
        elif ext in (".cls", ".clsf", ".nc", ".txt"):
            item["toolpath_file"] = True
        else:
            # PRT 只能走 NX 只读面片
            report_file = job_dir / ("preview_%d.json" % idx)
            env = nx_env()
            env["NX_PART"] = pf
            env["NX_REPORT"] = str(report_file)
            env["NX_MESH_DIR"] = str(mesh_dir)
            try:
                subprocess.run([NX_EXE, str(NX_PREVIEW)], env=env, timeout=300,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except Exception as e:
                item["nx_error"] = str(e)
            _load_report(report_file, item)
            if not _attach_mesh(item, mesh_dir, "preview_%d" % idx):
                item.setdefault("mesh_error", "未生成原始模型预览")

        results.append(item)
        job["results"] = results[:]

    job["stage"] = "ready"
    job["status"] = "done"
    job["progress"] = "原始模型已加载，点击开始分析"


def _run_analysis(job_id, do_mesh=True):
    job = jobs[job_id]
    job["stage"] = "analyzing"
    job["status"] = "running"
    job["results"] = []
    job["toolpaths"] = []
    results = []
    job_dir = RESULTS / job_id
    _clean_generated(job_dir)
    job_dir.mkdir(parents=True, exist_ok=True)

    for idx, pf in enumerate(job["files"]):
        job["progress"] = "NX清理+优化+识别 %d/%d: %s" % (idx + 1, len(job["files"]), Path(pf).name)
        report_file = job_dir / ("report_%d.json" % idx)
        mesh_dir = job_dir / ("mesh_%d" % idx)

        env = nx_env()
        env["NX_PART"] = pf
        env["NX_REPORT"] = str(report_file)
        env["NX_MESH_DIR"] = str(mesh_dir) if do_mesh else ""
        env["NX_STOCK_OFFSET"] = str(job.get("stock_offset", "0"))
        item = {"file": Path(pf).name, "preview_url": "preview_%d" % idx}
        try:
            subprocess.run([NX_EXE, str(NX_PIPELINE)], env=env, timeout=1800,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            item["nx_error"] = str(e)
        _load_report(report_file, item)
        if report_file.exists():
            item["report_url"] = report_file.name

        if do_mesh:
            if not _attach_mesh(item, mesh_dir, "mesh_%d" % idx):
                item.setdefault("mesh_error", "NX 未生成优化后的面片")
        else:
            item["mesh_skipped"] = True

        # 毛坯(包容体) + 开粗建议 + 装夹方向JSON
        if (mesh_dir / "face_data.json").exists():
            try:
                with open(mesh_dir / "face_data.json", encoding="utf-8") as fh:
                    fd = json.load(fh)
                gmin = [min(f["bbox_min"][i] for f in fd["faces"]) for i in range(3)]
                gmax = [max(f["bbox_max"][i] for f in fd["faces"]) for i in range(3)]
                dims = [round(gmax[i] - gmin[i], 2) for i in range(3)]
                item["blank"] = {"length": dims[0], "width": dims[1],
                                 "height": dims[2],
                                 "volume": round(dims[0] * dims[1] * dims[2], 1),
                                 "min": [round(gmin[0], 2), round(gmin[1], 2), round(gmin[2], 2)],
                                 "max": [round(gmax[0], 2), round(gmax[1], 2), round(gmax[2], 2)],
                                 "source": "包容体(优化后)"}
                job.setdefault("blanks", {})[str(idx)] = {
                    "type": "Block",
                    "min": [round(gmin[0], 2), round(gmin[1], 2), round(gmin[2], 2)],
                    "dimensions": {"Length": dims[0], "Width": dims[1], "Height": dims[2]}}
                item["roughing_plan"] = {
                    "strategy": "型腔铣开粗（从包容体顶面逐层）",
                    "tool": "D10 平底立铣刀",
                    "stepdown": 2.0, "side_stock": 0.3, "bottom_stock": 0.2,
                    "semi_finish": "等高精修 0.15 残留（可选）"}
            except Exception:
                pass
        if item.get("cam_prt"):
            item["cam_prt_url"] = item["cam_prt"]
        _cleanup_translation(pf)
        results.append(item)
        job["results"] = results[:]

    # 刀路数据与结果同源（同一 NX 会话生成）
    job["toolpaths"] = list(results)

    job["stage"] = "done"
    job["status"] = "done"
    job["progress"] = "一键编程完成"


def _bg(job_id, fn, *args):
    try:
        fn(job_id, *args)
    except Exception:
        import traceback
        tb = traceback.format_exc()
        print(tb)
        j = jobs.get(job_id)
        if j is not None:
            j["stage"] = "error"
            j["status"] = "error"
            j["progress"] = tb.splitlines()[-1] if tb else "error"


@app.route("/")
def index():
    resp = make_response(render_template("index.html"))
    # 前端改动立即生效，避免浏览器拿旧 JS 继续显示旧刀路
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    return resp


@app.route("/demo/<path:name>")
def demo(name):
    fp = UPLOAD / name
    if not fp.exists():
        return jsonify({"error": "not found"}), 404
    job_id = str(uuid.uuid4())[:8]
    jobs[job_id] = {"stage": "queued", "status": "queued",
                    "progress": "queued", "files": [str(fp)], "results": []}
    threading.Thread(target=_bg, args=(job_id, _run_preview),
                     daemon=True).start()
    return redirect("/?job=" + job_id)


@app.route("/upload", methods=["POST"])
def upload():
    files = request.files.getlist("files")
    if not files:
        return jsonify({"error": "no files"}), 400
    part_files = []
    for f in files:
        if not f or not f.filename:
            continue
        fp = UPLOAD / f.filename
        f.save(str(fp))
        UPLOADED_NAMES.add(f.filename)
        part_files.append(str(fp))
    if not part_files:
        return jsonify({"error": "no valid files"}), 400
    job_id = str(uuid.uuid4())[:8]
    jobs[job_id] = {"stage": "queued", "status": "queued", "progress": "queued",
                    "files": part_files, "results": []}
    threading.Thread(target=_bg, args=(job_id, _run_preview), daemon=True).start()
    return jsonify({"job_id": job_id, "count": len(part_files)})


@app.route("/analyze/<job_id>", methods=["POST"])
def analyze(job_id):
    job = jobs.get(job_id)
    if not job:
        return jsonify({"error": "job not found"}), 404
    if job.get("stage") in ("preview", "analyzing"):
        return jsonify({"error": "job busy"}), 409
    do_mesh = request.form.get("mesh", "1") not in ("0", "false", "off")
    job["stock_offset"] = request.form.get("stock_offset", "0")
    job["stage"] = "analyzing"
    job["status"] = "running"
    job["progress"] = "分析中..."
    job["results"] = []
    job["toolpaths"] = []
    threading.Thread(target=_bg, args=(job_id, _run_analysis, do_mesh), daemon=True).start()
    return jsonify({"job_id": job_id})


def _toolpath_one(job_id, job, idx, pf):
    job_dir = RESULTS / job_id
    job_dir.mkdir(parents=True, exist_ok=True)
    report_file = job_dir / ("rough_%d.json" % idx)
    nc_file = job_dir / ("rough_%d.nc" % idx)
    blank = (job.get("blanks") or {}).get(str(idx))

    env = nx_env()
    env["NX_PART"] = pf
    env["NX_REPORT"] = str(report_file)
    env["NX_NC"] = str(nc_file)
    env["NX_BLANK"] = json.dumps(blank) if blank else ""
    item = {"file": Path(pf).name, "preview_url": "preview_%d" % idx}
    try:
        subprocess.run([NX_EXE, str(NX_ROUGH)], env=env, timeout=1800,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception as e:
        item["error"] = str(e)
    if report_file.exists():
        try:
            with open(report_file, encoding="utf-8") as fh:
                item.update(json.load(fh))
        except Exception as e:
            item["error"] = "report read: " + str(e)
        item["report_url"] = report_file.name
    if nc_file.exists():
        item["nc_url"] = nc_file.name
    _cleanup_translation(pf)
    tps = job.setdefault("toolpaths", [])
    tps.append(item)
    job["toolpaths"] = tps[:]


def _run_toolpaths(job_id):
    job = jobs[job_id]
    job["stage"] = "toolpath"
    job["status"] = "running"
    job_dir = RESULTS / job_id
    job_dir.mkdir(parents=True, exist_ok=True)

    for idx, pf in enumerate(job["files"]):
        job["progress"] = "生成开粗+特征刀路 %d/%d: %s" % (idx + 1, len(job["files"]), Path(pf).name)
        _toolpath_one(job_id, job, idx, pf)

    job["stage"] = "toolpath_done"
    job["status"] = "done"
    job["progress"] = "刀路完成"

@app.route("/toolpaths/<job_id>", methods=["POST"])
def toolpaths(job_id):
    job = jobs.get(job_id)
    if not job:
        return jsonify({"error": "job not found"}), 404
    if job.get("stage") in ("preview", "analyzing", "toolpath"):
        return jsonify({"error": "job busy"}), 409
    job["stage"] = "analyzing"
    job["status"] = "running"
    job["progress"] = "重新生成..."
    job["results"] = []
    job["toolpaths"] = []
    threading.Thread(target=_bg, args=(job_id, _run_analysis), daemon=True).start()
    return jsonify({"job_id": job_id})


@app.route("/status/<job_id>")
def status(job_id):
    job = jobs.get(job_id)
    if not job:
        return jsonify({"error": "job not found"}), 404
    return jsonify({"stage": job.get("stage", ""), "status": job.get("status", ""),
                    "progress": job.get("progress", ""), "results": job.get("results", []),
                    "toolpaths": job.get("toolpaths", [])})


@app.route("/results/<path:filename>")
def serve_result(filename):
    filepath = RESULTS / filename
    if filepath.exists():
        return send_file(str(filepath))
    return jsonify({"error": "file not found"}), 404


@app.route("/jobs")
def jobs_debug():
    return jsonify(list(jobs.keys()))


@app.route("/readpaths/<job_id>/<int:idx>", methods=["POST"])
def readpaths(job_id, idx):
    try:
        return _readpaths_impl(job_id, idx)
    except Exception as e:
        import traceback
        return jsonify({"error": traceback.format_exc()[-800:]}), 500


def _readpaths_impl(job_id, idx):
    job = jobs.get(job_id)
    if not job:
        return jsonify({"error": "job not found"}), 404
    if idx < 0 or idx >= len(job.get("files", [])):
        return jsonify({"error": "bad index"}), 400
    pf = job["files"][idx]
    if not str(pf).lower().endswith(".prt"):
        return jsonify({"error": "only .prt"}), 400
    job_dir = RESULTS / job_id
    job_dir.mkdir(parents=True, exist_ok=True)
    report_file = job_dir / ("paths_%d.json" % idx)
    env = nx_env()
    env["NX_PART"] = pf
    env["NX_REPORT"] = str(report_file)
    try:
        subprocess.run([NX_EXE, str(NX_READ_PATHS)], env=env, timeout=1800,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception as e:
        return jsonify({"error": str(e)[:200]}), 500
    item = {"file": Path(pf).name}
    if report_file.exists():
        try:
            with open(report_file, encoding="utf-8") as fh:
                item.update(json.load(fh))
        except Exception as e:
            item["error"] = "report read: " + str(e)
    _cleanup_translation(pf)
    job["toolpaths"] = [item]
    return jsonify({"ok": True, "toolpath": item})


def _parse_clsf_text(text):
    """解析 CLSF/NC 文本为多道工序 [{name, pts}]。
    识别 G 代码头 '(SPOT_DRILL , 刀具 : UGT...)' 与 CLSF 的 'LOAD/工具' 分段。"""
    ops = []
    cur_name = None
    cur_pts = []
    mode = 0
    cur = [0.0, 0.0, 0.0]

    def flush():
        nonlocal cur_name, cur_pts
        if cur_pts:
            ops.append({"name": cur_name or ("OP_%d" % (len(ops) + 1)),
                        "pts": cur_pts})
        cur_pts = []

    for raw in text.splitlines():
        t = raw.strip()
        if not t:
            continue
        if t.startswith("("):
            mh = re.match(r"^\(([^,()]+?)\s*,\s*刀具\s*[:：]\s*(\S+?)\s*\)", t)
            if mh:
                flush()
                cur_name = "%s_%s" % (mh.group(1).strip(), mh.group(2).strip())
            continue
        u = t.upper()
        if u.startswith("LOAD/"):
            flush()
            cur_name = t.split("/", 1)[1].strip() or cur_name
            mode = 1
            continue
        if u.startswith("RAPID"):
            mode = 1
            continue
        if u.startswith("FEDRATE"):
            mode = 0
            continue
        if u.startswith(("SPINDL", "COOLNT", "TOOL",
                         "PPRINT", "MSG", "END", "FINI", "STOP", "OPSTOP",
                         "CYCLE", "DELAY")):
            continue
        m = re.match(r"(?:GOTO|FROM)\s*/?\s*(-?\d+\.?\d*)\s*,\s*"
                     r"(-?\d+\.?\d*)\s*,\s*(-?\d+\.?\d*)", u)
        if m:
            cur = [float(m.group(1)), float(m.group(2)), float(m.group(3))]
            cur_pts.append([round(cur[0], 3), round(cur[1], 3),
                            round(cur[2], 3), 1 if mode else 0])
            continue
        if re.search(r"\bG0\b", u) or re.search(r"\bG1\b", u) or \
                re.search(R"\bG8[1238]\b", u) or re.search(r"\bX-?\d", u):
            def num(L):
                mm = re.search(L + r"\s*(-?\d+\.?\d*)", u)
                return float(mm.group(1)) if mm else None
            x, y, z = num("X"), num("Y"), num("Z")
            if x is not None:
                cur[0] = x
            if y is not None:
                cur[1] = y
            if z is not None:
                cur[2] = z
            if x is not None or y is not None or z is not None:
                rap = 1 if re.search(r"\bG0\b", u) else (0 if re.search(r"\bG[18]", u) else mode)
                cur_pts.append([round(cur[0], 3), round(cur[1], 3),
                                round(cur[2], 3), rap])
    flush()
    return ops


@app.route("/readcl/<job_id>/<int:idx>", methods=["POST"])
def readcl(job_id, idx):
    job = jobs.get(job_id)
    if not job:
        return jsonify({"error": "job not found"}), 404
    if idx < 0 or idx >= len(job.get("files", [])):
        return jsonify({"error": "bad index"}), 400
    pf = job["files"][idx]
    try:
        with open(pf, encoding="utf-8", errors="ignore") as fh:
            text = fh.read()
    except Exception as e:
        return jsonify({"error": "read file: " + str(e)[:150]}), 500
    ops = _parse_clsf_text(text)
    if not ops:
        ops = [{"name": Path(pf).stem, "pts": []}]
    ops_data = []
    for o in ops:
        pts = o["pts"]
        ops_data.append({
            "name": o["name"], "setup": "", "feature": "",
            "moves": len(pts), "path": pts,
            "points": [[p[0], p[1], p[2]] for p in pts],
            "path_error": "" if pts else "未解析到 GOTO 运动",
            "tool": "", "synthetic": False})
    item = {"file": Path(pf).name, "ops_data": ops_data,
            "operations": sum(1 for o in ops_data if o["moves"] > 0),
            "success": any(o["moves"] > 0 for o in ops_data)}
    job["toolpaths"] = [item]
    return jsonify({"ok": bool(pts), "toolpath": item})


if __name__ == "__main__":
    UPLOAD.mkdir(exist_ok=True)
    RESULTS.mkdir(exist_ok=True)
    app.run(host="0.0.0.0", port=5050)
