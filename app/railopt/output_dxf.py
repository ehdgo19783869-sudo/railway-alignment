"""AutoCAD 용 DXF 출력: 평면 대안비교도, 종단면도."""
import math

import numpy as np
import ezdxf
from ezdxf.enums import TextEntityAlignment

from .cost import E, B, T
from .fmt import sta, dms

COLORS = [1, 3, 5, 6, 4, 30, 2]
MC = TextEntityAlignment.MIDDLE_CENTER
BC = TextEntityAlignment.BOTTOM_CENTER
ML = TextEntityAlignment.MIDDLE_LEFT
MR = TextEntityAlignment.MIDDLE_RIGHT
BL = TextEntityAlignment.BOTTOM_LEFT


def _new_doc():
    doc = ezdxf.new("R2013", setup=True)
    # 도면 단위 (회사 표준): 길이 십진·0.0000, 각도 십진 도수·0, 시계 방향 아님, 삽입 축척 '단위 없음'
    h = doc.header
    h["$LUNITS"], h["$LUPREC"] = 2, 4
    h["$AUNITS"], h["$AUPREC"] = 0, 0
    h["$ANGDIR"], h["$ANGBASE"] = 0, 0.0
    h["$INSUNITS"] = 0
    if "KOR" not in doc.styles:
        doc.styles.new("KOR", dxfattribs={"font": "malgun.ttf"})
    return doc


def _layer(doc, name, color, lt="CONTINUOUS", lw=-3):
    if name not in doc.layers:
        doc.layers.add(name, color=color, linetype=lt, lineweight=lw)
    return name


def _text(msp, txt, p, h, layer, align=MC, rot=0.0):
    t = msp.add_text(txt, height=h, rotation=rot, dxfattribs={"layer": layer, "style": "KOR"})
    t.set_placement((float(p[0]), float(p[1])), align=align)
    return t


def _readable(deg):
    deg = (deg + 360) % 360
    return deg - 180 if 90 < deg < 270 else deg


# ====================================================================== 평면
def write_plan(path, results, ctrl, cfg):
    oc = cfg["output"]
    base = float(oc["start_station"])
    h = float(oc["drawing_scale"]) * float(oc["text_mm"]) / 1000.0
    doc = _new_doc()
    msp = doc.modelspace()
    for n, r in enumerate(results, 1):
        col = COLORS[(n - 1) % len(COLORS)]
        pre = f"대안{n}_"
        L_c = _layer(doc, pre + "중심선", col, lw=50)
        L_ip = _layer(doc, pre + "IP선", col, "DASHED", 13)
        L_tx = _layer(doc, pre + "제원", col)
        L_st = _layer(doc, pre + "측점", col)
        L_tn = _layer(doc, pre + "터널", col, "DASHED", 35)
        L_br = _layer(doc, pre + "교량", col, lw=70)
        L_cr = _layer(doc, pre + "회랑", 8, "DOT", 9)
        al = r.align
        # 중심선
        for e in al.elements:
            if e[0] == "line":
                p0 = e[3]
                p1 = e[3] + e[2] * e[4]
                msp.add_line(tuple(p0), tuple(p1), dxfattribs={"layer": L_c})
            elif e[0] == "arc":
                _, s0, ln, C, R, a0, sg = e
                sweep = ln / R
                a_s, a_e = (a0, a0 + sweep) if sg > 0 else (a0 - sweep, a0)
                msp.add_arc(tuple(C), R, math.degrees(a_s), math.degrees(a_e), dxfattribs={"layer": L_c})
            else:
                ss = np.linspace(e[1], e[1] + e[2], max(5, int(e[2] / 2) + 1))
                msp.add_lwpolyline([tuple(p) for p in al.xy_at(ss)], dxfattribs={"layer": L_c})
        if r.corridor is not None:
            msp.add_lwpolyline([tuple(p) for p in r.corridor], dxfattribs={"layer": L_cr})
        # IP 선과 제원
        msp.add_lwpolyline([tuple(p) for p in al.ips], dxfattribs={"layer": L_ip})
        for i, c in enumerate(al.curves, 1):
            msp.add_circle(tuple(c.IP), h * 0.4, dxfattribs={"layer": L_tx})
            bis = c.u_out - c.u_in
            nb = np.linalg.norm(bis)
            out = -bis / nb if nb > 1e-9 else np.array([0.0, 1.0])
            p = c.IP + out * h * 3
            side = "좌" if c.s > 0 else "우"
            lines = [f"IP.{i} ({side})", f"I={dms(c.I, '%%d')}", f"R={c.R:,.0f}  L={c.L:,.0f}",
                     f"TL={c.TL:,.2f}  CL={c.CL:,.2f}", f"C={c.cant:.0f}mm"]
            for j, t in enumerate(lines):
                _text(msp, t, p + np.array([0, -j * h * 1.4]), h, L_tx, ML if out[0] >= 0 else MR)
            for key, lab in (("sta_TS", "BTC"), ("sta_SC", "BCC"), ("sta_CS", "ECC"), ("sta_ST", "ETC")):
                sv = getattr(c, key)
                q = al.xy_at([sv])[0]
                hd = al.heading_at([sv])[0]
                nrm = np.array([-math.sin(hd), math.cos(hd)]) * -c.s
                msp.add_line(tuple(q - nrm * h), tuple(q + nrm * h), dxfattribs={"layer": L_st})
                _text(msp, f"{lab} {sta(sv, base)}", q + nrm * h * 1.3, h * 0.7, L_st, ML,
                      _readable(math.degrees(hd) + 90 * (-c.s)))
        # 측점
        for sv in np.arange(0, al.length + 1e-6, 200.0):
            q = al.xy_at([sv])[0]
            hd = al.heading_at([sv])[0]
            nrm = np.array([-math.sin(hd), math.cos(hd)])
            major = abs(sv % 1000) < 1e-6
            k = 1.5 if major else 0.8
            msp.add_line(tuple(q - nrm * h * k), tuple(q + nrm * h * k), dxfattribs={"layer": L_st})
            if major:
                _text(msp, sta(sv, base, 0), q + nrm * h * 2.2, h, L_st, MC, _readable(math.degrees(hd)))
        # 구조물(양측 평행선)
        for st in r.structures:
            ss = np.linspace(st["s0"], st["s1"], max(3, int(st["length"] / 5) + 1))
            q = al.xy_at(ss)
            hd = al.heading_at(ss)
            nrm = np.column_stack([-np.sin(hd), np.cos(hd)]) * h * 0.8
            lay = L_tn if st["type"] == "터널" else L_br
            for sgn in (1, -1):
                msp.add_lwpolyline([tuple(p) for p in q + sgn * nrm], dxfattribs={"layer": lay})
            mid = al.xy_at([(st["s0"] + st["s1"]) / 2])[0]
            hm = al.heading_at([(st["s0"] + st["s1"]) / 2])[0]
            nm = np.array([-math.sin(hm), math.cos(hm)])
            _text(msp, f"{st['name']} {st['type']} L={st['length']:,.0f}m", mid - nm * h * 2.5, h * 0.9, lay,
                  MC, _readable(math.degrees(hm)))
            # 시·종점 측점 (끝 표시선 + 문자)
            for sv, lab in ((st["s0"], "시점"), (st["s1"], "종점")):
                q0 = al.xy_at([sv])[0]
                h0 = al.heading_at([sv])[0]
                n0 = np.array([-math.sin(h0), math.cos(h0)])
                msp.add_line(tuple(q0 - n0 * h * 1.5), tuple(q0 + n0 * h * 1.5), dxfattribs={"layer": lay})
                _text(msp, f"{st['name']} {st['type']} {lab} {sta(sv, base, 0)}", q0 - n0 * h * 2.0, h * 0.8, lay,
                      ML, _readable(math.degrees(h0) - 90))
        # 정거장 (TPS 기준 위치)
        if getattr(r, "tps", None):
            L_sn = _layer(doc, pre + "정거장", col)
            for nm, sv in r.tps.stations:
                q = al.xy_at([sv])[0]
                hd = al.heading_at([sv])[0]
                nrm = np.array([-math.sin(hd), math.cos(hd)])
                tg = np.array([math.cos(hd), math.sin(hd)])
                box = [q + tg * h * 3 + nrm * h * 0.8, q - tg * h * 3 + nrm * h * 0.8,
                       q - tg * h * 3 - nrm * h * 0.8, q + tg * h * 3 - nrm * h * 0.8]
                msp.add_lwpolyline([tuple(p) for p in box], close=True, dxfattribs={"layer": L_sn})
                _text(msp, f"{nm} ({sta(sv, base, 0)})", q + nrm * h * 3, h * 1.1, L_sn, MC,
                      _readable(math.degrees(hd)))
    # 시·종점, 범례
    L_g = _layer(doc, "선형_범례", 7)
    for key, lab in (("start", "시점"), ("end", "종점")):
        p = np.array(ctrl[key])
        msp.add_circle(tuple(p), h * 1.2, dxfattribs={"layer": L_g})
        _text(msp, lab, p + np.array([0, h * 2.5]), h * 1.5, L_g)
    allxy = np.vstack([r.xy for r in results])
    x0, y1 = allxy[:, 0].min(), allxy[:, 1].max() + h * 25
    _text(msp, "철도선형 대안 비교 (자동생성)", (x0, y1), h * 2, L_g, BL)
    best = min(range(len(results)), key=lambda i: results[i].total_cost)
    for n, r in enumerate(results, 1):
        yy = y1 - h * 3 * n
        col = COLORS[(n - 1) % len(COLORS)]
        msp.add_line((x0, yy + h * 0.5), (x0 + h * 8, yy + h * 0.5),
                     dxfattribs={"layer": L_g, "color": col, "lineweight": 50})
        mark = "  ★최저" if n - 1 == best else ""
        _text(msp, f"대안{n} {r.name}: 연장 {r.q['연장'] / 1000:,.3f}km, 터널 {r.q['터널연장']:,.0f}m, "
                   f"교량 {r.q['교량연장']:,.0f}m, 개략공사비 {r.total_cost / 1e8:,.0f}억원{mark}",
              (x0 + h * 10, yy), h, L_g, BL)
    doc.saveas(path)


# ====================================================================== 종단
def write_profile(path, results, cfg):
    oc = cfg["output"]
    base = float(oc["start_station"])
    vex = float(oc["profile_vex"])
    hsc = float(oc["drawing_scale"])
    h = hsc * float(oc["text_mm"]) / 1000.0
    doc = _new_doc()
    msp = doc.modelspace()
    L_fr = _layer(doc, "종단_틀", 8)
    L_gd = _layer(doc, "종단_격자", 9, lw=9)
    L_gl = _layer(doc, "종단_지반선", 32, lw=25)
    L_tx = _layer(doc, "종단_문자", 7)
    L_vp = _layer(doc, "종단_VIP", 2)
    L_sb = _layer(doc, "종단_구조물", 4)
    ycursor = 0.0
    for n, r in enumerate(results, 1):
        col = COLORS[(n - 1) % len(COLORS)]
        L_pl = _layer(doc, f"대안{n}_계획선", col, lw=50)
        s, g, z = r.s, r.g, r.z
        Ltot = float(s[-1])
        lo, hi = min(g.min(), z.min()), max(g.max(), z.max())
        rng = hi - lo
        estep = 10 if rng < 150 else (20 if rng < 400 else 50)
        zb = math.floor(lo / estep) * estep - estep
        zt = math.ceil(hi / estep) * estep + estep
        yoff = ycursor - (zt - zb) * vex - h * 5
        Y = lambda e, yoff=yoff, zb=zb: yoff + (e - zb) * vex
        # 틀과 격자
        msp.add_lwpolyline([(0, Y(zb)), (Ltot, Y(zb)), (Ltot, Y(zt)), (0, Y(zt))], close=True,
                           dxfattribs={"layer": L_fr})
        for e in np.arange(zb, zt + 1e-6, estep):
            msp.add_line((0, Y(e)), (Ltot, Y(e)), dxfattribs={"layer": L_gd})
            _text(msp, f"{e:.0f}", (-h, Y(e)), h * 0.8, L_tx, MR)
        for sv in np.arange(0, Ltot + 1e-6, 1000.0):
            msp.add_line((sv, Y(zb)), (sv, Y(zt)), dxfattribs={"layer": L_gd})
        # 지반선, 계획선
        msp.add_lwpolyline([(a, Y(b)) for a, b in zip(s, g)], dxfattribs={"layer": L_gl})
        msp.add_lwpolyline([(a, Y(b)) for a, b in zip(s, z)], dxfattribs={"layer": L_pl})
        # VIP
        pr = r.prof
        for i, (k, zz) in enumerate(zip(pr.ks, pr.zs)):
            msp.add_line((k, Y(zz)), (k, Y(zt) - h * 6), dxfattribs={"layer": L_vp})
            lab = "시점" if i == 0 else ("종점" if i == len(pr.ks) - 1 else f"VIP.{i}")
            txt = [lab, f"STA {sta(k, base)}", f"EL {zz:,.2f}"]
            if pr.vcl[i] > 0:
                txt.append(f"VCL={pr.vcl[i]:,.1f}")
            for j, t in enumerate(txt):
                _text(msp, t, (k + h * 0.4, Y(zt) - h * (1.5 + 1.3 * j)), h * 0.75, L_vp, ML)
        for i, gr in enumerate(pr.gr):
            a, b = pr.ks[i], pr.ks[i + 1]
            m = (a + b) / 2
            ang = math.degrees(math.atan2(gr * vex * (b - a), b - a))
            zm = pr.zs[i] + gr * (m - a)
            _text(msp, f"{gr * 1000:+.1f}‰  L={b - a:,.0f}", (m, Y(zm) + h * 1.2), h * 0.8, L_pl, BC, ang)
        # 하단 띠: 구조물 / 지반고 / 계획고 / 절성고 / 측점
        rows = ["구조물", "지반고", "계획고", "절성고", "측  점"]
        rh = h * 2.2
        ytop = Y(zb)
        for j, lab in enumerate(rows):
            y0 = ytop - rh * (j + 1)
            msp.add_lwpolyline([(0, y0), (Ltot, y0), (Ltot, y0 + rh), (0, y0 + rh)], close=True,
                               dxfattribs={"layer": L_fr})
            _text(msp, lab, (-h, y0 + rh / 2), h * 0.8, L_tx, MR)
        yb = ytop - rh
        for st in r.structures:
            msp.add_lwpolyline([(st["s0"], yb + rh * 0.15), (st["s1"], yb + rh * 0.15),
                                (st["s1"], yb + rh * 0.85), (st["s0"], yb + rh * 0.85)], close=True,
                               dxfattribs={"layer": L_sb})
            _text(msp, f"{st['name']} {st['type']} {st['length']:,.0f}m", ((st["s0"] + st["s1"]) / 2, yb + rh / 2),
                  h * 0.7, L_sb)
        intv = 200.0 if Ltot <= 8000 else (500.0 if Ltot <= 25000 else 1000.0)
        for sv in np.arange(0, Ltot + 1e-6, intv):
            gi, zi = np.interp(sv, s, g), np.interp(sv, s, z)
            for j, t in ((1, f"{gi:.2f}"), (2, f"{zi:.2f}"), (3, f"{zi - gi:+.2f}"), (4, sta(sv, base, 0))):
                _text(msp, t, (sv, ytop - rh * (j + 0.5)), h * 0.6, L_tx, MC)
        title = (f"대안{n} {r.name} 종단면도   H=1:{hsc:,.0f}  V=1:{hsc / vex:,.0f}   연장 {Ltot / 1000:,.3f}km   "
                 f"개략공사비 {r.total_cost / 1e8:,.0f}억원")
        _text(msp, title, (0, Y(zt) + h * 2), h * 1.6, L_tx, BL)
        ycursor = (ytop - rh * len(rows)) - h * 20
    doc.saveas(path)
