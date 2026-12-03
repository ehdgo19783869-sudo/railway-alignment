"""자체검증: 결과가 설계기준·물리 법칙을 지키는지 독립적으로 다시 계산해 확인.

모든 실행 끝에 자동으로 돌고, 엑셀 '자체검증' 시트에 기록됩니다.
  오류 = 프로그램 결함 또는 기준 위반이 '검토사항'에 표시되지 않은 경우 (있으면 안 됨)
  경고 = 조건상 기준을 다 지키지 못했으나 결과에 표시된 경우 (사용자 검토 필요)
"""
import math

import numpy as np

from .config import station_length
from matplotlib.path import Path as MPath

from .cost import E, B, T


class Checker:
    def __init__(self):
        self.items = []

    def err(self, alt, code, msg):
        self.items.append(("오류", alt, code, msg))

    def warn(self, alt, code, msg):
        self.items.append(("경고", alt, code, msg))

    @property
    def n_err(self):
        return sum(1 for i in self.items if i[0] == "오류")

    @property
    def n_warn(self):
        return sum(1 for i in self.items if i[0] == "경고")


def _noted(r, word):
    return any(word in n for n in r.notes)


def verify_results(results, ctrl, crit, cm, cfg):
    ck = Checker()
    cc = cfg["control"]
    via_tol = float(cc.get("via_tolerance", 50.0))
    crit_cfg = cfg["criteria"]
    Gm = crit.max_grade / 1000.0
    for n, r in enumerate(results, 1):
        a = f"대안{n}"
        al = r.align
        # ---------------- 평면
        for i, c in enumerate(al.curves, 1):
            if c.R < crit.r_min - 1e-6:
                ck.err(a, "H1", f"IP.{i} R={c.R:.0f} < 최소곡선반경 {crit.r_min:.0f}")
            if c.L < 0 or c.arc_len < -1e-6:
                ck.err(a, "H5", f"IP.{i} 곡선 요소 길이 음수")
            for p, nm in ((c.TS, "TS"), (c.ST, "ST")):
                if abs(math.hypot(*(p - c.IP)) - c.TL) > 1e-3:
                    ck.err(a, "H5", f"IP.{i} {nm}-IP 거리 ≠ TL")
        for i in range(len(al.curves) - 1):
            gap = al.curves[i + 1].sta_TS - al.curves[i].sta_ST
            if gap < crit.straight_min - 0.01:
                ck.err(a, "H2", f"IP.{i + 1}~IP.{i + 2} 곡선간 직선 {gap:.1f}m < {crit.straight_min:.0f}m")
        if al.curves:
            if al.curves[0].sta_TS < -1e-6 or al.curves[-1].sta_ST > al.length + 1e-6:
                ck.err(a, "H2", "곡선이 시·종점을 넘어감")
        p0, p1 = al.xy_at([0.0, al.length])
        if math.hypot(*(p0 - np.asarray(ctrl["start"]))) > 0.01 or math.hypot(*(p1 - np.asarray(ctrl["end"]))) > 0.01:
            ck.err(a, "H3", "선형 시·종점이 지정 좌표와 다름")
        s1 = np.arange(0, al.length, 1.0)
        if len(s1) > 3:
            xy = al.xy_at(s1)
            step = np.hypot(*np.diff(xy, axis=0).T)
            if np.abs(step - 1.0).max() > 0.01:
                ck.err(a, "H4", f"선형 좌표 불연속 (1m 간격 오차 {np.abs(step - 1).max():.3f}m)")
            hd = np.unwrap(np.arctan2(*np.diff(xy, axis=0).T[::-1]))
            kmax = np.abs(np.diff(hd)).max() if len(hd) > 1 else 0.0
            r_eff = min([crit.r_min] + [c.R for c in al.curves])    # 기준 미달 반경은 H1 에서 따로 보고
            if kmax > 1.0 / r_eff * 1.05 + 1e-5:
                ck.err(a, "H4", f"방위 급변 (최대 곡률 1/{1 / kmax:.0f}m < 1/{r_eff:.0f}m)")
        # ---------------- 평면 설계기준 (철도의 건설기준에 관한 규정 제8·9·22조)
        V = crit.V
        if crit.has_transition_rule:
            for i, c in enumerate(al.curves, 1):
                k = 11.8 * V * V / c.R
                C = min(crit.cant_max, max(0.0, k - crit.cd_design))
                Cd = max(0.0, k - C)
                omit = C <= 0 and Cd <= (crit.tr_omit_cd if crit.tr_omit_cd > 0 else math.inf)
                need = 0.0 if omit else max(crit.tr_c1 * C, crit.tr_c2 * Cd)
                if c.L < need - 0.01:
                    (ck.warn if _noted(r, "완화곡선 길이 부족") else ck.err)(
                        a, "H6", f"IP.{i} R={c.R:.0f} 완화곡선 {c.L:.0f}m < 규정 최소 {need:.0f}m "
                                 f"(max({crit.tr_c1:g}×캔트 {C:.0f}, {crit.tr_c2:g}×부족캔트 {Cd:.0f}), 제8조)")
        elif al.curves:
            ck.warn(a, "H6", f"설계속도 {V:g}km/h 완화곡선 배수(transition_c1·c2) 미입력 — 완화곡선 길이 규정 판정 생략")
        for i, c in enumerate(al.curves, 1):
            if c.arc_len < crit.arc_min - 0.01:
                (ck.warn if _noted(r, "원곡선 길이") else ck.err)(
                    a, "H7", f"IP.{i} 원곡선 {c.arc_len:.0f}m < 최소 {crit.arc_min:.0f}m (제9조)")
        s1 = np.arange(0, al.length, 1.0)
        xy1 = al.xy_at(s1)
        half = max(station_length(cfg), 1.0) / 2
        off = float(cfg["tps"].get("station_max_offset", 300.0))
        from .engine import zone_of
        for st in ctrl.get("stations", []):
            z = zone_of(st, al, s1, xy1, half, off)
            if z is None:
                continue
            a0, b0, sc = z
            for j, c in enumerate(al.curves, 1):
                ov = min(b0, c.sta_ST) - max(a0, c.sta_TS)
                if ov > 0.5:
                    on_arc = c.sta_SC - 0.5 < sc < c.sta_CS + 0.5
                    where = "원곡선" if on_arc else ("완화곡선" if c.sta_TS < sc < c.sta_ST else "직선(곡선이 구간에 걸침)")
                    (ck.warn if _noted(r, "정거장 직선구간에 곡선") else ck.err)(
                        a, "H8", f"정거장 '{st['name']}' 중심이 {where} 위, 정거장 직선구간 ±{half:.0f}m 에 "
                                 f"IP.{j}(R={c.R:.0f}) 곡선 {ov:.0f}m 걸침 (승강장은 직선, 제22조)")
        # ---------------- 종단
        pr = r.prof
        if np.abs(pr.gr).max() > Gm + 1e-9:
            if pr.feasible or not _noted(r, "구배"):
                ck.err(a, "V1", f"최급구배 초과 {np.abs(pr.gr).max() * 1000:.2f}‰")
        if not pr.feasible:
            ck.warn(a, "V1", "구배 기준으로 종점 계획고에 도달할 수 없는 지형 (검토사항 표시됨)")
        sp = np.diff(pr.ks)
        if len(sp) and sp.min() < crit.min_grade_length - 1.0 and len(sp) > 1:
            ck.err(a, "V2", f"구배 구간 {sp.min():.0f}m < 최소 {crit.min_grade_length:.0f}m")
        for i in range(len(pr.ks) - 1):
            if pr.vcl[i] / 2 + pr.vcl[i + 1] / 2 > sp[i] + 1e-6:
                ck.err(a, "V4", f"종곡선 겹침 VIP.{i}~{i + 1}")
        zz = pr.z_at(np.arange(0, al.length, 1.0))
        g_eff = max(Gm, float(np.abs(pr.gr).max()) if len(pr.gr) else 0.0)  # 기준 초과 구배는 V1 에서 따로 보고
        if len(zz) > 2 and np.abs(np.diff(zz)).max() > g_eff * 1.0 + 1e-6:
            ck.err(a, "V5", "계획고가 1m 사이 최급구배 이상 변함 (종곡선 오류)")
        _free = lambda v: isinstance(v, str) and v.strip().lower() in ("free", "자유")
        z0e = float(cc["start_level"]) if not isinstance(cc["start_level"], str) else float(r.g[0])
        if not _free(cc["start_level"]) and abs(r.z[0] - z0e) > 1e-6:
            ck.err(a, "V3", f"시점 계획고 {r.z[0]:.2f} ≠ {z0e:.2f}")
        z1e = float(cc["end_level"]) if not isinstance(cc["end_level"], str) else float(r.g[-1])
        if not _free(cc["end_level"]) and abs(r.z[-1] - z1e) > 0.5 + 1e-6 and pr.feasible:
            ck.err(a, "V3", f"종점 계획고 {r.z[-1]:.2f} ≠ {z1e:.2f}")
        # ---------------- 설계기준 (KR C-13010 / C-12010 / C-02030)
        s1 = np.arange(0, al.length, 1.0)
        xy1 = al.xy_at(s1)
        half = max(station_length(cfg), 1.0) / 2
        zlim = float(cc.get("station_max_grade", 2.0))
        off = float(cfg["tps"].get("station_max_offset", 300.0))
        in_st = np.zeros(len(s1), bool)     # 정거장 평탄구간 (종곡선 여유 포함) — V7 제외용
        from .vertical import station_pad
        zp = station_pad(crit, zlim)
        for st in ctrl.get("stations", []):
            z = zone_of(st, al, s1, xy1, half, off)
            if z is None:
                continue
            a0, b0, _ = z
            # 정거장 평탄구간 = 정거장(+종곡선 여유)에 걸친 구배 구간 전체
            for j in range(len(pr.gr)):
                if pr.ks[j] < b0 + zp and a0 - zp < pr.ks[j + 1]:
                    in_st |= (s1 >= pr.ks[j]) & (s1 <= pr.ks[j + 1])
            zz = pr.z_at(np.arange(max(0.0, a0), min(al.length, b0) + 0.1, 1.0))
            if len(zz) > 1:
                worst = float(np.abs(np.diff(zz)).max()) * 1000
                if worst > zlim + 0.05:
                    (ck.warn if _noted(r, "정거장 구간 기울기") else ck.err)(
                        a, "V6", f"정거장 '{st['name']}' 구간 기울기 {worst:.1f}‰ > {zlim:g}‰ (KR C-13010)")
        tmin = float(crit_cfg.get("tunnel_min_grade", 0.0))
        if tmin > 0:
            zz = pr.z_at(s1)
            gl = np.abs(np.gradient(zz)) * 1000
            ct = r.cls[np.clip(np.searchsorted(r.s, s1), 0, len(r.s) - 1)] == T
            # 종곡선 안은 기울기가 연속 변화하므로 제외하고 판정
            invc = np.zeros(len(s1), bool)
            for i in range(1, len(pr.ks) - 1):   # 종곡선 없는 VIP도 ±1m(1m 간격 중앙차분 영향) 제외
                invc |= np.abs(s1 - pr.ks[i]) < max(pr.vcl[i] / 2, 1.01)
            bad = int((ct & ~invc & ~in_st & (gl < tmin - 0.05)).sum())
            if bad > 0:
                (ck.warn if _noted(r, "터널 내 기울기") else ck.err)(
                    a, "V7", f"터널 내 기울기 {tmin:g}‰ 미만 {bad}m (KR C-12010)")
        if crit_cfg.get("vip_avoid_transition", True):
            sp = [(c.sta_TS, c.sta_SC) for c in al.curves if c.L > 0] + \
                 [(c.sta_CS, c.sta_ST) for c in al.curves if c.L > 0]
            n_ov = 0
            for i in range(1, len(pr.ks) - 1):
                lo, hi = pr.ks[i] - pr.vcl[i] / 2, pr.ks[i] + pr.vcl[i] / 2
                if any(x < hi and lo < y for x, y in sp) and (pr.vcl[i] > 0 or any(x < pr.ks[i] < y for x, y in sp)):
                    n_ov += 1
            if n_ov:
                (ck.warn if _noted(r, "완화곡선과 겹침") else ck.err)(
                    a, "V8", f"기울기 변경점(종곡선)이 완화곡선 구간과 겹침 {n_ov}개소 (KR C-02030 2.3.2)")
        # ---------------- 회피·경유
        if ctrl["avoid"]:
            xy = al.xy_at(np.arange(0, al.length, 1.0))
            inside = np.zeros(len(xy), bool)
            for poly in ctrl["avoid"]:
                inside |= MPath(np.asarray(poly)).contains_points(xy)
            if cc["avoid_tunnel_ok"]:
                cls1 = r.cls[np.clip(np.searchsorted(r.s, np.arange(0, al.length, 1.0)), 0, len(r.s) - 1)]
                inside &= cls1 != T
            if inside.sum() > 0:
                (ck.warn if _noted(r, "회피구역") else ck.err)(a, "Z1", f"회피구역 통과 {inside.sum():.0f}m")
        xy5 = al.xy_at(np.arange(0, al.length + 5, 5.0))
        for p in ctrl["via"]:
            d = float(np.hypot(*(xy5 - np.asarray(p)).T).min())
            if d > via_tol + 5:
                (ck.warn if _noted(r, "경유점") else ck.err)(a, "Z2", f"경유점·정거장 이격 {d:.0f}m (허용 {via_tol:.0f}m)")
        # ---------------- 구조물·수량·공사비
        q = r.q
        tot = q["토공연장"] + q["교량연장"] + q["터널연장"]
        if abs(tot - q["연장"]) > 0.01 * q["연장"] + 1:
            ck.err(a, "S2", f"토공+교량+터널 {tot:.0f}m ≠ 연장 {q['연장']:.0f}m")
        h = r.z - r.g
        for c in getattr(r, "crossings", None) or []:
            if c["kind"] == "building" or "H" not in c or c.get("flat_ok"):
                continue
            from .crossing import describe
            k = r.cls[int(np.argmin(np.abs(r.s - c["sc"])))]
            if c["lo"] + 0.01 < c["H"] < c["hi"] - 0.01:
                ck.err(a, "X1", f"{describe(c)}: 평면교차 (계획고−지반 {c['H']:+.1f}m, 위 {c['hi']:g}m 이상 또는 아래 {-c['lo']:g}m 이상 필요)")
            elif (c["H"] > 0 and k != 1) or (c["H"] < 0 and k != 2):
                ck.err(a, "X1", f"{describe(c)}: 교차부가 {'교량' if c['H'] > 0 else '터널'}으로 처리되지 않음")
        for st in r.structures:
            m = (r.s >= st["s0"]) & (r.s <= st["s1"])
            if st.get("reason"):              # 도로·철도·하천 교차 때문에 둔 구조물은 높이 기준과 무관
                continue
            if st["type"] == "터널" and (-h[m]).max() < cm.tunnel_depth - 1e-6:
                ck.err(a, "S1", f"{st['name']} 최대 토피 {(-h[m]).max():.1f}m < 터널 기준")
            if st["type"] == "교량" and h[m].max() < cm.bridge_height - 1e-6:
                ck.err(a, "S1", f"{st['name']} 최대 높이 {h[m].max():.1f}m < 교량 기준")
            if st["length"] <= 0:
                ck.err(a, "S1", f"{st['name']} 연장 0")
        for k, v in r.cost.items():
            if not np.isfinite(v) or v < 0:
                ck.err(a, "C1", f"공사비 '{k}' 값 이상: {v}")
        # ---------------- TPS
        tp0 = getattr(r, "tps", None)
        for tp in ([tp0] + ([tp0.rev] if getattr(tp0, "rev", None) is not None else [])) if tp0 is not None else []:
            over = tp.v - (tp.vlim_train if tp.vlim_train is not None else tp.vlim)
            if over.max() > 0.1:
                ck.err(a, "T1", f"운행속도가 제한속도를 {over.max():.1f}km/h 초과")
            if tp.v.max() > tp.train.vmax + 0.1:
                ck.err(a, "T1", "운행속도가 차량 최고속도 초과")
            segs = tp.segments
            # 첫·끝 정차 위치 = 시·종점, 또는 그 가까이 있는 정거장(시·종착역) 중심
            s_first, s_last = tp.stations[0][1], tp.stations[-1][1]
            if abs(segs[0].s0 - s_first) > 5.01 or abs(segs[-1].s1 - s_last) > 5.01 \
                    or s_first > al.length / 2 or s_last < al.length / 2:
                ck.err(a, "T2", "TPS 구간이 시·종점(시·종착역)과 맞지 않음")
            for i, sg in enumerate(segs):
                if i and abs(sg.s0 - segs[i - 1].s1) > 1e-6:
                    ck.err(a, "T2", f"{sg.frm}: 구간 불연속")
                if sg.time_s <= 0 or sg.e_in <= 0 or sg.e_regen < 0:
                    ck.err(a, "T3", f"{sg.frm}-{sg.to}: 시간·에너지 값 이상")
                vmax = min(tp.train.vmax, tp.vlim.max())
                if sg.time_s < sg.dist / (vmax / 3.6) - 1e-6:
                    ck.err(a, "T3", f"{sg.frm}-{sg.to}: 최고속도보다 빨리 도착 (물리적으로 불가)")
                if sg.op_min < sg.tps_min - 1e-9 or sg.op_min - sg.tps_min * (1 + tp.margin / 100) > tp.round_min + 1e-9:
                    ck.err(a, "T4", f"{sg.frm}-{sg.to}: 영업운전 시분 산정 오류")
                if sg.stalled:
                    ck.warn(a, "T5", f"{sg.frm}-{sg.to}: 견인력 부족 구간 (차량 또는 구배 검토)")
            st_s = [sv for _, sv in tp.stations]
            for sv in st_s:
                i = int(np.argmin(np.abs(tp.s - sv)))
                if tp.v[i] > 1.0:
                    ck.err(a, "T2", f"정거장 측점 {sv:.0f}m 에서 정차하지 않음")
            for note in tp.notes:
                ck.warn(a, "T6", note)
    return ck


def verify_outputs(paths):
    """출력 파일을 다시 열어 손상 여부 확인."""
    import ezdxf
    from openpyxl import load_workbook
    ck = Checker()
    for p in paths:
        p = str(p)
        try:
            if p.endswith(".dxf"):
                doc = ezdxf.readfile(p)
                aud = doc.audit()
                if len(aud.errors):
                    ck.err("출력", "O1", f"{p}: DXF 감사 오류 {len(aud.errors)}건")
                if len(doc.modelspace()) == 0:
                    ck.err("출력", "O1", f"{p}: 빈 도면")
            elif p.endswith(".xlsx"):
                load_workbook(p)
        except Exception as e:
            ck.err("출력", "O1", f"{p}: 열기 실패 {e}")
    return ck
