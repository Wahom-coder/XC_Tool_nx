# -*- coding: utf-8 -*-
"""模圣归类规则引擎（复刻版，纯 Python 无 NX 依赖）。

规则来源：
1) HoleTempls/mstemp1.csv   孔系统类型：11通孔 12盲锥底 13多段 14胶圈 15盲平底
2) FrameTempls/mstemp1.csv  板类系统类型：11凸台 12封闭槽 13开放槽 14通槽
   子类型：0无 1腰型 2斜槽 3三边 4两边 5一边
3) 可达性归并（逆向自模圣行为）：
   R1 孔：轴线 ±Z → +Z 装夹；通孔取正方向（两端任选，减少装夹）
   R2 盲孔：取开口方向；开口在 ±X/±Y 的盲孔 → 独立立装
   R3 侧面平面（法向 ±X/±Y）→ 外形线侧铣，并入 +Z
   R4 顶面平面（法向 +Z）→ 面铣顶面，并入 +Z
   R5 底面平面（法向 -Z）→ 并入 +Z 但不加工（基准面；要加工需翻面 -Z 装夹）
   R6 开口朝上的缺口/槽/型腔/凸台 → 并入 +Z（立铣下刀可及）
   R7 仅当特征刀轴必须换向（横孔）才新开装夹
   装夹排序：+Z 优先，其后 ±X、±Y
"""

SYS_HOLE = {11: "通孔", 12: "盲锥底孔", 13: "多段孔", 14: "胶圈孔",
            15: "盲平底孔"}
SYS_FRAME = {11: "凸台", 12: "封闭槽", 13: "开放槽", 14: "通槽"}

SETUP_ORDER = {"+Z": 0, "-Z": 1, "+X": 2, "-X": 3, "+Y": 4, "-Y": 5}

RULES = {
    "R1": "孔轴线为±Z → 并入+Z装夹（立铣/钻头垂直下刀）",
    "R2": "通孔取正方向（两端任选，-Z→+Z、-Y→+Y、-X→+X）",
    "R3": "盲孔取开口方向（水平开口的盲孔立装到该方向）",
    "R4": "侧面平面(±X/±Y法向) → 外形线侧铣，并入+Z",
    "R5": "顶面平面(+Z法向) → 面铣顶面，并入+Z",
    "R6": "底面平面(-Z法向) → 并入+Z但不加工（基准面，翻面才加工）",
    "R7": "开口朝上的缺口/槽/型腔/凸台 → 对应链并入+Z（立铣下刀可及）",
    "R8": "仅刀轴必须换向的特征（横孔）独立装夹",
    "R9": "未归属曲面/圆角面按朝向分组：+Z与侧面→+Z；底面(-Z)→-Z翻面装夹（3D精加工链）",
}


def _axis_setup(axis, through, opening):
    """孔装夹方向：通孔取正方向；盲孔取开口方向。"""
    if not axis:
        return "+Z"
    letter = axis[-1]
    if through:
        return "+" + letter
    if opening:
        return opening
    return axis


def classify(feat):
    """归类单个特征。
    feat 需包含：
      type     FBM 类型字符串
      name     特征名
      is_hole  是否孔
      dia      孔径（孔）
      axis     孔轴方向 '+Z'/'-Y'...（孔）
      dom      面法向主方向（非孔）
      opening  盲孔开口方向（可选，缺省用 dom）
      ext3     特征包围尺寸 (dx,dy,dz)（轴对齐，未排序）
      part_ext3 零件包围尺寸 (dx,dy,dz)
    返回 dict：
      category  类别中文名
      sys_type  系统类型码（孔 11-15 / 板类 11-14）
      subtype   板类子类型
      setup     归属装夹方向
      machining 是否需要加工
      width     板类匹配用宽度
      through   是否通（孔/槽）
      is_thread 是否螺纹特征
      reason    归类原因
    """
    t = (feat.get("type") or "").upper()
    name = feat.get("name") or ""
    is_hole = feat.get("is_hole")
    axis = feat.get("axis") or ""
    dom = feat.get("dom") or "+Z"
    opening = feat.get("opening") or dom
    ext3 = tuple(feat.get("ext3") or (0, 0, 0))
    pext3 = tuple(feat.get("part_ext3") or (0, 0, 0))
    letters = ("X", "Y", "Z")
    through_axes = [letters[i] for i in range(3)
                    if pext3[i] > 0 and ext3[i] >= pext3[i] * 0.9 - 0.01
                    and ext3[i] > 0]
    ext_sorted = sorted(ext3, reverse=True)
    nonthrough = [ext3[i] for i in range(3)
                  if letters[i] not in through_axes and ext3[i] > 0]
    width_min = min(nonthrough) if nonthrough else (min(ext_sorted) if ext_sorted else 0)
    width_mid = ext_sorted[1] if len(ext_sorted) > 1 else (ext_sorted[0] if ext_sorted else 0)

    # ---------- 孔 ----------
    if is_hole:
        is_thread = "THREAD" in t
        through = ("THROUGH" in name.upper()) or ("THROUGH" in t)
        if is_thread:
            category = "螺纹孔"
            sys_type = 11 if through else 12
            setup = _axis_setup(axis, through, opening)
            r = "R3" if not through else "R2"
            if setup != "+Z":
                r += "+R8"
            return {"category": category, "sys_type": sys_type,
                    "subtype": None, "setup": setup, "machining": True,
                    "width": None, "through": through, "is_thread": True,
                    "rule": r,
                    "reason": "螺纹特征→螺纹段匹配(%s→%s)" % (axis or "?", setup)}
        if through:
            sys_type = 11
            category = "通孔"
        elif "POCKET" in t:      # 盲台阶孔 STEP*POCKET
            sys_type = 12
            category = "盲台阶孔"
        else:
            sys_type = 15        # 盲平底孔（匹配时若无段退回 12）
            category = "盲平底孔"
        setup = _axis_setup(axis, through, opening)
        r = ("R1" if (axis or "").endswith("Z") else
             ("R2" if through else "R3"))
        if setup != "+Z":
            r += "+R8"
        reason = ("通孔取正方向(%s→%s)" if through else "盲孔取开口方向(%s→%s)") % (
            axis or "?", setup)
        return {"category": category, "sys_type": sys_type, "subtype": None,
                "setup": setup, "machining": True, "width": None,
                "through": through, "is_thread": is_thread,
                "rule": r,
                "reason": reason}

    # ---------- 平面面 ----------
    if "SURFACE_PLANAR" in t or "Surface Planar" in name:
        if dom == "+Z":
            return {"category": "顶面", "sys_type": None, "subtype": None,
                    "setup": "+Z", "machining": True, "width": None,
                    "rule": "R5",
                    "reason": "顶面→面铣顶面并入+Z"}
        if dom == "-Z":
            return {"category": "底面", "sys_type": None, "subtype": None,
                    "setup": "+Z", "machining": False, "width": None,
                    "rule": "R6",
                    "reason": "底面基准面不加工(需翻面才加工)"}
        return {"category": "侧面", "sys_type": None, "subtype": None,
                "setup": "+Z", "machining": True, "width": None,
                "rule": "R4",
                "reason": "侧面→外形线侧铣并入+Z(侧刃铣)"}

    # ---------- 板类 ----------
    through_cut = len(through_axes) > 0
    width = width_mid

    if "CORNER_NOTCH" in t or "SIDE_NOTCH" in t:
        sys_type = 14 if through_cut else 13
        return {"category": SYS_FRAME[sys_type], "sys_type": sys_type,
                "subtype": 0, "setup": "+Z", "machining": True,
                "width": width_min, "through": through_cut, "is_thread": False,
                "rule": "R7",
                "reason": "开口朝上缺口→%s链并入+Z(立铣下刀)" % SYS_FRAME[sys_type]}
    if "POCKET" in t:
        return {"category": "封闭槽", "sys_type": 12, "subtype": None,
                "setup": "+Z", "machining": True, "width": width,
                "through": through_cut, "is_thread": False,
                "rule": "R7",
                "reason": "型腔→封闭槽链并入+Z(型腔铣)"}
    if "SLOT" in t:
        sys_type = 14 if through_cut else 13
        return {"category": SYS_FRAME[sys_type], "sys_type": sys_type,
                "subtype": 0, "setup": "+Z", "machining": True,
                "width": width, "through": through_cut, "is_thread": False,
                "rule": "R7",
                "reason": "槽→%s链并入+Z" % SYS_FRAME[sys_type]}
    if "BOSS" in t:
        return {"category": "凸台", "sys_type": 11, "subtype": None,
                "setup": "+Z", "machining": True, "width": width,
                "through": through_cut, "is_thread": False,
                "rule": "R7",
                "reason": "凸台→凸台链并入+Z"}

    return {"category": "其它", "sys_type": None, "subtype": None,
            "setup": dom, "machining": False, "width": width,
            "through": False, "is_thread": False,
            "rule": "",
            "reason": "未匹配规则"}


def sort_setups(dirs):
    return sorted(dirs, key=lambda d: SETUP_ORDER.get(d, 9))
