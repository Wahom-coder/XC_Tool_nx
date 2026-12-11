# -*- coding: utf-8 -*-
"""NX 原生刀轨读取（NXOpen.CAM.Path）。
要点（实测 NX 2412）：
  * 事件下标从 1 开始（0 会抛 "index out of range"）
  * 必须先读事件再 SavePath，SavePath 之后旧 Path 句柄失效
  * 原生坐标是绝对坐标（零件坐标系），CLSF 后处理输出才是 MCS 坐标
  * MotionType 用 int(str(...)) 取数值：1=Rapid 2=Engage 3=Cut 4=Retract
    5=FirstCut 6=Approach 7=Stepover 8=Departure 9=Return 10=Traversal 11=SideCut
"""
import math

import NXOpen.CAM

CUT_MT = {2, 3, 5, 7, 11, 14}       # 进给（切削/切入/步进/钻孔循环）
ARC_STEP_DEG = 12.0                 # 圆弧插值角度


def _rot(v, ax, ay, az, th):
    c, s = math.cos(th), math.sin(th)
    dot = ax * v[0] + ay * v[1] + az * v[2]
    cr = (ay * v[2] - az * v[1], az * v[0] - ax * v[2], ax * v[1] - ay * v[0])
    return (v[0] * c + cr[0] * s + ax * dot * (1 - c),
            v[1] * c + cr[1] * s + ay * dot * (1 - c),
            v[2] * c + cr[2] * s + az * dot * (1 - c))


def _arc_pts(c, p0, p1):
    """圆弧事件按 ARC_STEP_DEG 补中间点；失败返回 []。
    角度用带符号值（NX 的 ArcAxis 已含方向），按符号方向插值；
    起终点 Z 不同(螺旋进刀)时 Z 线性插值。起点≈终点视为整圆。"""
    try:
        cx, cy, cz = c.ArcCenter.X, c.ArcCenter.Y, c.ArcCenter.Z
        ax, ay, az = c.ArcAxis.X, c.ArcAxis.Y, c.ArcAxis.Z
    except Exception:
        return []
    n = (ax * ax + ay * ay + az * az) ** 0.5
    if n < 1e-9:
        return []
    ax, ay, az = ax / n, ay / n, az / n
    v0 = (p0[0] - cx, p0[1] - cy, p0[2] - cz)
    v1 = (p1[0] - cx, p1[1] - cy, p1[2] - cz)
    l0 = (v0[0] ** 2 + v0[1] ** 2 + v0[2] ** 2) ** 0.5
    l1 = (v1[0] ** 2 + v1[1] ** 2 + v1[2] ** 2) ** 0.5
    if l0 < 1e-9 or l1 < 1e-9:
        return []
    cr = (v0[1] * v1[2] - v0[2] * v1[1],
          v0[2] * v1[0] - v0[0] * v1[2],
          v0[0] * v1[1] - v0[1] * v1[0])
    dot = v0[0] * v1[0] + v0[1] * v1[1] + v0[2] * v1[2]
    ang = math.atan2(cr[0] * ax + cr[1] * ay + cr[2] * az, dot)
    chord = ((p1[0] - p0[0]) ** 2 + (p1[1] - p0[1]) ** 2 +
             (p1[2] - p0[2]) ** 2) ** 0.5
    if abs(ang) < 1e-9 and chord < 1e-6:
        ang = 2 * math.pi             # 起点=终点：整圆
    steps = max(1, int(abs(ang) / math.radians(ARC_STEP_DEG)))
    out = []
    for k in range(1, steps):
        th = ang * k / steps
        r = _rot(v0, ax, ay, az, th)
        f = float(k) / steps
        out.append((cx + r[0], cy + r[1], p0[2] + (p1[2] - p0[2]) * f))
    return out


def read_path_points(op, cap=12000):
    """返回 ([[x, y, z, rapid], ...], err)。rapid=1 快移，0 进给。坐标为绝对坐标。"""
    entries = []
    try:
        path = op.GetPath()
        nev = path.NumberOfToolpathEvents
        prev = None
        i = 1
        while i <= nev and len(entries) < cap:
            try:
                m = path.GetLinearMotion(i)
            except Exception:
                m = None
            if m is not None:
                try:
                    ep = m.EndPoint
                    mt = int(str(m.MotionType))
                    prev = (ep.X, ep.Y, ep.Z)
                    entries.append([round(ep.X, 3), round(ep.Y, 3),
                                    round(ep.Z, 3), 0 if mt in CUT_MT else 1])
                except Exception:
                    pass
            else:
                try:
                    c = path.GetCircularMotion(i)
                except Exception:
                    c = None
                if c is not None:
                    try:
                        ep = c.EndPoint
                        mt = int(str(c.MotionType))
                        rapid = 0 if mt in CUT_MT else 1
                        if prev is not None and not rapid:
                            for q in _arc_pts(c, prev, (ep.X, ep.Y, ep.Z)):
                                entries.append([round(q[0], 3), round(q[1], 3),
                                                round(q[2], 3), 0])
                                if len(entries) >= cap:
                                    break
                        prev = (ep.X, ep.Y, ep.Z)
                        entries.append([round(ep.X, 3), round(ep.Y, 3),
                                        round(ep.Z, 3), rapid])
                    except Exception:
                        pass
            i += 1
    except Exception as e:
        return entries, str(e)[:80]
    try:
        op.SavePath(op.GetPath())
    except Exception:
        pass
    return entries, ""
