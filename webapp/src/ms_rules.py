# -*- coding: utf-8 -*-
"""模圣工艺规则解析与匹配（纯 Python，无 NX 依赖）。
数据源：
  Template\\Cam\\FrameCamFiles\\CamHole\\HoleTempls\\mstemp1.csv   孔规则
  Template\\Cam\\FrameCamFiles\\CamFrame\\ms_frame_cam_opers.csv    板类规则
  Template\\Cam\\FrameCamFiles\\CamFrame\\ms_cam_frame_sys_type_opers.txt 类别→工序
"""
import os

MODE_NAMES = {11: "打点", 12: "钻孔", 13: "铣孔", 14: "铰孔", 15: "攻牙",
              16: "铣牙", 17: "钻倒角", 18: "铣倒角", 19: "镗孔",
              20: "面铣选底", 21: "2D仅底面", 22: "2D恒定", 23: "型腔粗",
              24: "等高粗", 25: "型腔光底", 26: "等高精", 27: "钻埋头",
              28: "特征钻孔", 29: "底壁铣选底面", 30: "底壁铣选壁"}
SYS_TYPES = {11: "通孔", 12: "盲锥底孔", 13: "多段孔", 14: "胶圈孔",
             15: "盲平底孔"}
MILL_MODES = (13, 21, 22, 23, 24, 25, 26, 29, 30)


def _iter_lines(path):
    raw = open(path, "rb").read().decode("gbk", errors="replace")
    for line in raw.splitlines():
        yield line.strip()


def _tail_numbers(cols, n=5):
    nums = []
    for c in reversed(cols):
        try:
            nums.append(float(c))
        except Exception:
            break
    return list(reversed(nums[:n]))


def load_hole_rules(path):
    """解析孔规则 CSV → [{name, sys_type, ranges[(lo,hi)], ops[...]}]"""
    sections = []
    cur = None
    state = 0
    for s in _iter_lines(path):
        if not s:
            continue
        if s.startswith("[MSHOLE]"):
            p = [x.strip() for x in s.split(",")]
            cur = {"name": p[1] if len(p) > 1 else "",
                   "sys_type": int(p[2]) if len(p) > 2 and p[2].isdigit() else 0,
                   "ranges": [], "ops": []}
            sections.append(cur)
            state = 0
            continue
        if s.startswith("#"):
            if "孔段数据" in s or "阶梯直径" in s:
                state = 1
            elif "孔加工策略" in s or "孔加工工序" in s:
                state = 2
            continue
        if cur is None:
            continue
        cols = [x.strip() for x in s.split(",")]
        if state == 1:
            try:
                cur["ranges"].append((float(cols[0]), float(cols[1])))
            except Exception:
                pass
        elif state == 2 and len(cols) >= 6:
            tail = _tail_numbers(cols)
            op = {"name": cols[0], "template": cols[1], "subop": cols[2],
                  "mode": int(cols[3]) if cols[3].isdigit() else 0,
                  "stage": cols[4], "tool": cols[5],
                  "speed": tail[0] if len(tail) > 0 else None,
                  "feed": tail[1] if len(tail) > 1 else None,
                  "cut_depth": tail[2] if len(tail) > 2 else None,
                  "side_stock": tail[3] if len(tail) > 3 else None,
                  "bottom_stock": tail[4] if len(tail) > 4 else None}
            cur["ops"].append(op)
    return sections


def match_hole(sections, dia, is_through=True, is_thread=False,
               blind_flat=False, window=0.06):
    """按孔径匹配模圣孔加工段，返回 (section, ops) 或 (None, [])。
    is_through: 通孔→11；盲孔→12(锥底)/15(平底)；is_thread: 优先螺纹段。
    window: 直径容差（FBM 直径略有测量偏差时使用）。"""
    sys_type = 11 if is_through else (15 if blind_flat else 12)
    cands = []
    for sec in sections:
        if sec["sys_type"] != sys_type:
            continue
        nm = sec["name"]
        if not is_thread and ("螺纹" in nm or "沉头" in nm or "多段" in nm):
            continue
        if is_thread and "螺纹" not in nm:
            continue
        for lo, hi in sec["ranges"]:
            if lo - window <= dia <= hi + window:
                cands.append((hi - lo, sec))
                break
    if not cands and not is_through and not blind_flat:
        sec, ops = match_hole(sections, dia, True, is_thread, False, window)
        if sec is not None:
            return sec, ops
    if not cands and not is_thread:
        # 最近段兜底：直径超出所有区间时选最接近的一段
        best = None
        best_d = 1e9
        for sec in sections:
            if sec["sys_type"] != sys_type:
                continue
            nm = sec["name"]
            if "螺纹" in nm or "沉头" in nm or "多段" in nm:
                continue
            for lo, hi in sec["ranges"]:
                mid = (lo + hi) / 2.0
                d = abs(mid - dia)
                if d < best_d:
                    best_d = d
                    best = sec
        if best is not None:
            return best, best["ops"]
    if not cands:
        return None, []
    cands.sort(key=lambda x: x[0])
    sec = cands[0][1]
    return sec, sec["ops"]


def load_frame_rules(path):
    """解析板类规则 CSV → [{name, template, subop, kind, tool, speed, feed}]"""
    rows = []
    for s in _iter_lines(path):
        if not s or s.startswith("#") or s.startswith("version"):
            continue
        cols = [x.strip() for x in s.split(",")]
        if len(cols) < 7:
            continue
        tail = _tail_numbers(cols, n=2)
        rows.append({"name": cols[0], "template": cols[1],
                     "subop": cols[2],
                     "kind": int(cols[3]) if cols[3].isdigit() else 0,
                     "tool": cols[6],
                     "speed": tail[0] if len(tail) > 0 else None,
                     "feed": tail[1] if len(tail) > 1 else None})
    return rows


def load_frame_categories(path):
    """解析 sys_type_opers.txt → {类别名: 模板操作名}"""
    cats = {}
    for s in _iter_lines(path):
        if not s or s.startswith("#") or "=" not in s:
            continue
        name, target = s.split("=", 1)
        cats[name.strip()] = target.strip()
    return cats


def plan_summary(ops):
    """工序链摘要，如 打点→钻孔→铣倒角"""
    return "→".join(o["name"] for o in ops)


def load_frame_templates(path):
    """解析板类工序链表（FrameTempls/mstemp1.csv）→ sections"""
    sections = []
    cur = None
    state = 0
    for s in _iter_lines(path):
        if not s:
            continue
        if s.startswith("[MSFRAME]"):
            p = [x.strip() for x in s.split(",")]
            st = (p[2] if len(p) > 2 else "0|0").split("|")
            cur = {"name": p[1] if len(p) > 1 else "",
                   "sys_type": int(st[0]) if st[0].isdigit() else 0,
                   "subtype": int(st[1]) if len(st) > 1 and st[1].isdigit() else 0,
                   "dims": None, "ops": []}
            sections.append(cur)
            state = 0
            continue
        if s.startswith("#"):
            if "框类型数据" in s:
                state = 1
            elif "框加工策略数据" in s:
                state = 2
            continue
        if cur is None:
            continue
        cols = [x.strip() for x in s.split(",")]
        if state == 1 and len(cols) >= 12:
            try:
                nums = [float(x) for x in cols[:13]]
                cur["dims"] = {"len": (nums[1], nums[2]),
                               "w": (nums[3], nums[4]),
                               "h": (nums[5], nums[6]),
                               "r": (nums[7], nums[8]),
                               "rb": (nums[9], nums[10]),
                               "ang": (nums[11], nums[12] if len(nums) > 12 else nums[11])}
            except Exception:
                pass
        elif state == 2 and len(cols) >= 7:
            def num(i):
                try:
                    return float(cols[i])
                except Exception:
                    return None
            cur["ops"].append({"name": cols[0], "template": cols[1],
                               "subop": cols[2],
                               "kind": int(cols[3]) if cols[3].isdigit() else 0,
                               "tool": cols[6],
                               "usage": cols[7] if len(cols) > 7 else "",
                               "speed": num(26), "feed": num(27),
                               "cut_depth": num(28)})
    return sections


def _in_range(rng, val):
    lo, hi = rng
    if lo <= 0 and hi <= 0:
        return True
    if lo > 0 and val < lo:
        return False
    if hi > 0 and val > hi:
        return False
    return True


def match_frame(sections, sys_type, width=None, length=None,
                subtype=None, prefer_named=None):
    """按 系统类型(11凸台/12封闭槽/13开放槽/14通槽) + 宽度匹配板类工序链。
    返回 (section, ops) 或 (None, [])。"""
    best = None
    best_span = None
    for sec in sections:
        if sec["sys_type"] != sys_type:
            continue
        if subtype is not None and sec["subtype"] != subtype:
            continue
        dims = sec.get("dims")
        if dims is None:
            continue
        if width is not None and not _in_range(dims["w"], width):
            continue
        if length is not None and not _in_range(dims["len"], length):
            continue
        span = (dims["w"][1] - dims["w"][0]) if dims["w"][1] > 0 else 1e6
        if best is None or span < best_span:
            best, best_span = sec, span
    if best is None:
        # 最近段兜底：宽度超出所有区间时选最接近的一段
        best_d = 1e9
        for sec in sections:
            if sec["sys_type"] != sys_type:
                continue
            if subtype is not None and sec["subtype"] != subtype:
                continue
            dims = sec.get("dims")
            if dims is None:
                continue
            lo, hi = dims["w"]
            mid = (lo + hi) / 2.0 if (lo > 0 and hi > 0) else (hi if hi > 0 else lo)
            d = abs(mid - (width or 0))
            if d < best_d:
                best_d = d
                best = sec
    if best is None:
        return None, []
    return best, best["ops"]


# ============================================================
# 完整规则模块（MSRulePack）：一次加载模圣全部规则文件
# ============================================================

def load_simple_list(path):
    """加载纯文本清单（操作名/刀具名/参考刀具/切削参数项）。"""
    items = []
    for s in _iter_lines(path):
        if not s or s.startswith("#"):
            continue
        items.append(s)
    return items


def load_rule_rows(path):
    """加载外形/板类策略行（30 列风格）：
    策略名称,调用模板,调用操作,加工类型,选面颜色,选面属性,刀具,...
    参数取行尾数值串（转速/进给/切深/步距）。"""
    rows = []
    for s in _iter_lines(path):
        if not s or s.startswith("#") or s.startswith("version") \
                or s.startswith("[MSFRAME]"):
            continue
        cols = [x.strip() for x in s.split(",")]
        if len(cols) < 8:
            continue
        nums = []
        for t in reversed(cols):
            try:
                nums.append(float(t))
            except Exception:
                break
        suf = list(reversed(nums))
        rows.append({
            "name": cols[0], "template": cols[1], "subop": cols[2],
            "kind": int(cols[3]) if cols[3].isdigit() else 0,
            "color": cols[4] if len(cols) > 4 else "",
            "attr": cols[5] if len(cols) > 5 else "",
            "tool": cols[6] if len(cols) > 6 else "",
            "speed": suf[-4] if len(suf) >= 4 else None,
            "feed": suf[-3] if len(suf) >= 3 else None,
            "cut_depth": suf[-2] if len(suf) >= 2 else None,
            "stepover": suf[-1] if suf else None,
            "params_tail": suf[-8:]})
    return rows


def load_face_selection(base_dir):
    """加载选面规则：颜色号列表 + 属性(标题,值)列表。"""
    colors = []
    attrs = []
    fcolor = os.path.join(base_dir, "ms_cam_frame_oper_face_color.txt")
    fattr = os.path.join(base_dir, "ms_cam_frame_oper_face_attr.txt")
    try:
        for s in _iter_lines(fcolor):
            if not s or s.startswith("#"):
                continue
            for part in s.split(","):
                part = part.strip()
                if part.isdigit():
                    colors.append(int(part))
    except Exception:
        pass
    try:
        for s in _iter_lines(fattr):
            if not s or s.startswith("#") or "=" not in s:
                continue
            k, v = s.split("=", 1)
            attrs.append((k.strip(), v.strip()))
    except Exception:
        pass
    return {"colors": sorted(set(colors)), "attrs": attrs}


def load_config(path):
    cfg = {}
    try:
        for s in _iter_lines(path):
            if not s or s.startswith("#") or "=" not in s:
                continue
            k, v = s.split("=", 1)
            cfg[k.strip()] = v.strip()
    except Exception:
        pass
    return cfg


class MSRulePack(object):
    """模圣全部工艺规则的一站式加载器。"""

    def __init__(self, template_dir):
        cam = os.path.join(template_dir, "Cam", "FrameCamFiles")
        self.errors = {}
        self.hole_sections = []
        self.frame_sections = []
        self.shape_ops = []
        self.frame_opers = []
        self.sys_type_map = {}
        self.opt_names = []
        self.opt_opers = []
        self.opt_tools = []
        self.ref_tools = []
        self.cut_param_names = []
        self.face_select = {"colors": [], "attrs": []}
        self.config = {}
        self._load(os.path.join(cam, "CamHole", "HoleTempls", "mstemp1.csv"),
                   "hole_sections", load_hole_rules)
        self._load(os.path.join(cam, "CamFrame", "FrameTempls", "mstemp1.csv"),
                   "frame_sections", load_frame_templates)
        self._load(os.path.join(cam, "CamFrame", "ShapeTempls", "mstemp1.csv"),
                   "shape_ops", load_rule_rows)
        self._load(os.path.join(cam, "CamFrame", "ms_frame_cam_opers.csv"),
                   "frame_opers", load_rule_rows)
        base = os.path.join(cam, "CamFrame")
        for attr, fn in (("opt_names", "ms_cam_frame_oper_opt_names.txt"),
                         ("opt_opers", "ms_cam_frame_oper_opt_opers.txt"),
                         ("opt_tools", "ms_cam_frame_oper_opt_tools.txt"),
                         ("ref_tools", "ms_cam_frame_oper_opt_ref_tools.txt"),
                         ("cut_param_names",
                          "ms_cam_frame_oper_tool_cut_param_names.txt")):
            try:
                setattr(self, attr, load_simple_list(os.path.join(base, fn)))
            except Exception as e:
                self.errors[attr] = str(e)[:80]
        try:
            self.sys_type_map = load_frame_categories(
                os.path.join(base, "ms_cam_frame_sys_type_opers.txt"))
        except Exception as e:
            self.errors["sys_type_map"] = str(e)[:80]
        self.face_select = load_face_selection(base)
        self.config = load_config(os.path.join(cam, "Config",
                                               "ms_part_cam_auto_config.txt"))

    def _load(self, path, attr, fn):
        try:
            setattr(self, attr, fn(path))
        except Exception as e:
            self.errors[attr] = str(e)[:120]

    def summary(self):
        return {
            "hole_sections": len(self.hole_sections),
            "frame_sections": len(self.frame_sections),
            "shape_ops": len(self.shape_ops),
            "frame_oper_rows": len(self.frame_opers),
            "sys_type_categories": len(self.sys_type_map),
            "opt_names": self.opt_names[:2],
            "opt_opers": len(self.opt_opers),
            "opt_tools": len(self.opt_tools),
            "ref_tools": len(self.ref_tools),
            "cut_param_names": self.cut_param_names,
            "face_colors": self.face_select["colors"],
            "face_attrs": self.face_select["attrs"],
            "config": self.config,
            "errors": self.errors}
