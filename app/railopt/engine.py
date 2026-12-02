"""평면+종단 통합 평가와 IP 위치 국부 최적화(4단계)."""
import math
from dataclasses import dataclass, field

import numpy as np
from matplotlib.path import Path as MPath

from .cost import B, T
from .horizontal import fit_alignment, InfeasibleAlignment
from .vertical import optimize_profile, station_pad

PEN_PER_M = 1e9       # 회피구역·지형자료 밖 통과 벌점 (원/m)
PEN_GRADE = 1e13      # 구배기준으로 종점 도달 불가


@dataclass
class Result:
    name: str
    align: object
    s: np.ndarray
    xy: np.ndarray
    g: np.ndarray
    z: np.ndarray
    cls: np.ndarray
    prof: object
    q: dict
    cost: dict
    structures: list
    penalty: float
    notes: list = field(default_factory=list)
    corridor: np.ndarray = None
    crossings: list = field(default_factory=list)

    @property
    def total_cost(self):
        return sum(self.cost.values())

    @property
    def objective(self):
        return self.total_cost + self.penalty


class Context:
    def __init__(self, dem, ctrl, crit, cm, cfg, e_max):
        self.dem, self.ctrl, self.crit, self.cm, self.cfg = dem, ctrl, crit, cm, cfg
        self.e_max = e_max
        self.avoid = [MPath(np.asarray(p)) for p in ctrl["avoid"]]
        self.via = [np.asarray(p, float) for p in ctrl["via"]]
        self.via_tol = float(cfg["control"].get("via_tolerance", 50.0))
        from .config import station_length
        self.station_straight = station_length(cfg)
        self.station_grade = float(cfg["control"].get("station_max_grade", 2.0))
        self.station_offset = float(cfg["tps"].get("station_max_offset", 300.0))
        self.tunnel_min = float(cfg["criteria"].get("tunnel_min_grade", 3.0))
        self.vip_avoid_tr = bool(cfg["criteria"].get("vip_avoid_transition", True))
        self.caution = [MPath(np.asarray(p)) for p in ctrl["caution"]]
        cc = cfg["control"]
        self.cfactor = float(cc["caution_factor"])
        self.avoid_tunnel_ok = bool(cc["avoid_tunnel_ok"])
        self.lseg = max(float(cfg["criteria"]["min_grade_length"]), 400.0)
        # 노선 통과 분석용 지형도 지물 (도로·철도·하천·건물)
        st = cfg["structure"]
        self.over = float(st.get("over_clear", 7.0))
        self.under = float(st.get("under_clear", 9.0))
        self.cmargin = float(st.get("cross_margin", 10.0))
        self.bfactor = float(st.get("building_factor", 3.0))
        f = ctrl.get("features") or {}
        self.feats = None
        if any(f.get(k) for k in ("road", "rail", "river", "building")):
            from .crossing import Features
            self.feats = Features(f, dem)

    def urban_mask(self, s, xy):
        """도시부(1)/일반부(0) — 예타 지침: 건설공사 표준품셈 도시지역(시가지)은 도시부."""
        a = self.cm.area
        if a in ("도시부", "도시", "urban"):
            return np.ones(len(s))
        if a in ("일반부", "일반", "rural") or self.feats is None:
            return np.zeros(len(s))
        d = self.feats.building_density(xy, 100.0)
        win = 250.0                                   # 앞뒤 250m 평균 (짧게 끊기지 않도록)
        cs = np.concatenate([[0.0], np.cumsum(d * np.gradient(s))])
        lo = np.searchsorted(s, s - win)
        hi = np.searchsorted(s, s + win, side="right")
        avg = (cs[hi] - cs[lo]) / np.maximum(s[np.minimum(hi, len(s) - 1)] - s[lo], 1.0)
        return (avg >= float(self.cm.c.get("urban_building_ratio", 0.15))).astype(float)

    def level(self, key, ground):
        """계획고: 숫자 / 'ground'(지반고) / 'free'(자유 — 종단 최적화가 정함, None)."""
        v = self.cfg["control"][key]
        if isinstance(v, str) and v.strip().lower() in ("free", "자유"):
            return None
        return ground if (isinstance(v, str) or v is None) else float(v)

    def _inside(self, paths, xy):
        m = np.zeros(len(xy), bool)
        for p in paths:
            m |= p.contains_points(xy)
        return m


def _n_free(pts, via):
    return sum(1 for p in pts[1:-1] if not any(np.hypot(*(np.asarray(p) - q)) < 1.0 for q in via))


def evaluate(ips, ctx, name="", fine=False):
    """정거장을 직선 위에 두는 배치(split)를 먼저 시도. 그 과정에서 일반 IP가 지워졌으면
    정거장을 곡선 IP로 두는 배치도 평가해 더 나은 쪽을 택한다."""
    res = []
    for split in (True, False):
        try:
            al = fit_alignment(ips, ctx.crit, ctx.e_max, locked=ctx.via, e_lock=ctx.via_tol * 0.8,
                               station_straight=ctx.station_straight, split=split)
        except InfeasibleAlignment:
            continue
        res.append(_evaluate_al(al, ctx, name, fine))
        if not ctx.via or _n_free(al.ctrl_pts, ctx.via) >= _n_free(np.asarray(ips, float), ctx.via):
            break
    return min(res, key=lambda r: r.objective) if res else None


VARIANTS = [("토공형", (1.0, 5.0, 5.0)), ("교량형", (5.0, 1.0, 5.0)), ("터널형", (5.0, 5.0, 1.0))]


def profile_variants(r, ctx, bias_k=20.0, free_ends=("토공형", "터널형")):
    """같은 평면선형에 종단 3안: 토공형·교량형·터널형.
    종단 최적화 때만 해당 형식 외 단가에 배율을 걸어 그 형식을 우선하게 하고(지형상 불가능한 곳은 그대로),
    공사비는 실제 단가로 다시 계산한다. free_ends: 그 안에서 시·종점 계획고를 자유로 둘 형식 이름들."""
    cc = ctx.cfg["control"]
    k = float(bias_k or 20.0)
    out = []
    for nm, b in VARIANTS:
        b = tuple(1.0 if x == 1.0 else k for x in b)
        keep = (cc["start_level"], cc["end_level"])
        if free_ends and nm in free_ends:
            cc["start_level"] = cc["end_level"] = "free"
        ctx.road_flat_ok = nm == "토공형"
        try:
            v = _evaluate_al(r.align, ctx, nm, True, bias=b)
        finally:
            cc["start_level"], cc["end_level"] = keep
            ctx.road_flat_ok = False
        v.road_flat = sum(1 for c in v.crossings if c.get("flat_ok"))
        v.free_ends = bool(free_ends and nm in free_ends)
        v.corridor = r.corridor
        out.append(v)
    return out


def _evaluate_al(al, ctx, name, fine, bias=None):
    ds = 10.0 if fine else 25.0
    s, xy = al.sample(ds)
    g = ctx.dem.sample(xy[:, 0], xy[:, 1]).astype(float)
    caution = ctx._inside(ctx.caution, xy)
    avoid = ctx._inside(ctx.avoid, xy)
    outside = ~ctx.dem.is_valid(xy[:, 0], xy[:, 1])
    mult = np.where(caution, ctx.cfactor, 1.0)
    # ---- 노선 통과 분석: 도로·철도·하천 교차, 건물 구간
    crs = []
    if ctx.feats is not None:
        from .crossing import analyze
        crs = analyze(al, ctx.feats, ctx.dem, ctx.cm.Bw)
        bld = ctx.feats.building_at(xy, ctx.cm.Bw / 2)
        mult = np.where(bld, mult * ctx.bfactor, mult)        # 건물을 지상·교량으로 지나면 보상비 할증
    urban = ctx.urban_mask(s, xy)
    cross = []
    road_ok = getattr(ctx, "road_flat_ok", False)      # 종단 토공형: 도로는 평면 점유(이설) 허용
    for c in crs:
        if c["kind"] == "building":
            continue
        lo = -max(ctx.under, ctx.cm.tunnel_depth) if c["kind"] == "river" else -ctx.under
        c["lo"], c["hi"] = lo, ctx.over
        if road_ok and c["kind"] == "road":
            continue
        cross.append((c["sc"], c["zr"], lo, ctx.over, c["width"] + 2 * ctx.cmargin))
    z0 = ctx.level("start_level", g[0])
    z1 = ctx.level("end_level", g[-1])
    s1 = np.arange(0, al.length, 1.0)
    xy1 = al.xy_at(s1)
    zones = station_zones(al, s1, xy1, ctx)
    st_pts = []                                     # 정거장 중심 (측점, 지반고, 이름)
    half = max(ctx.station_straight, 1.0) / 2
    for st in ctx.ctrl.get("stations", []):
        zz = zone_of(st, al, s1, xy1, half, ctx.station_offset)
        if zz:
            st_pts.append((zz[2], float(np.interp(zz[2], s, g)), st.get("name", "")))
    st_zn = ctx.cm.station_zones([p[0] for p in st_pts], float(s[-1]))
    spirals = [(c.sta_TS, c.sta_SC) for c in al.curves if c.L > 0] + \
              [(c.sta_CS, c.sta_ST) for c in al.curves if c.L > 0]
    vpad = 0.5 * ctx.crit.rv * 2.0 * ctx.crit.max_grade / 1000.0   # 종곡선 반길이 여유 (구배차 최대 = 2×최급구배)
    knot_avoid = [(a - vpad, b + vpad) for a, b in spirals]
    ctx.cm.bias = bias
    try:
        prof = optimize_profile(s, g, mult, z0, z1, ctx.crit, ctx.cm, ctx.lseg,
                            dz=0.25 if fine else 1.0, ds=ds, zones=zones, zone_grade=ctx.station_grade,
                            knot_avoid=knot_avoid if ctx.vip_avoid_tr else None, tunnel_min=ctx.tunnel_min,
                            crossings=cross, urban=urban,
                            stations=[(a_, b_, float(np.interp(a_, s, urban)), zb - za)
                                      for (a_, b_, _), (za, zb) in zip(st_pts, st_zn)])
    finally:
        ctx.cm.bias = None
    z = prof.z_at(s)
    # 교차부 처리: 위로 지나면 교량, 아래로 지나면 터널(지하통과). 그 사이(평면교차)는 기준 위반
    forced, n_flat = [], 0
    from .crossing import KIND_NAME
    for c in crs:
        if c["kind"] == "building":
            c["how"] = None
            continue
        H = float(prof.z_at(np.array([c["sc"]]))[0]) - c["zr"]
        c["H"] = H
        a, b = c["s0"] - ctx.cmargin, c["s1"] + ctx.cmargin
        if H >= c["hi"] - 0.01:
            c["how"] = "교량(위로 통과)"
            forced.append((a, b, B, f"{KIND_NAME[c['kind']]} 횡단"))
        elif H <= c["lo"] + 0.01:
            c["how"] = "터널(아래로 통과)"
            forced.append((a, b, T, f"{KIND_NAME[c['kind']]} 하부 통과"))
        elif road_ok and c["kind"] == "road":
            c["how"] = "도로 점유(토공 — 도로 이설 필요)"
            c["flat_ok"] = True
        else:
            c["how"] = "평면교차(기준 위반)"
            n_flat += 1
    cls, q, cost, structures = ctx.cm.evaluate(s, g, z, mult, forced=forced, urban=urban)
    # 정거장 형식(지상·고가·지하)과 공사비 (예타 표준공사비: 노반 − 본선 공제 + 역사 건축 + 통신)
    st_types, parts = [], np.zeros(4)
    wv = np.gradient(s)
    unit_ml = ctx.cm.mainline_unit(cls, z - g, urban)          # 건물 할증(보상비)은 공제하지 않음
    for (sc, zgs, nm), (za, zb) in zip(st_pts, st_zn):
        H = float(prof.z_at(np.array([sc]))[0]) - zgs
        us = float(np.interp(sc, s, urban))
        kind = ctx.cm.station_kind(H)
        if kind == "지하":                            # 지하: 정거장 길이만큼 터널 공제
            hl = min(ctx.cm.Lst, zb - za) / 2
            za, zb = sc - hl, sc + hl
        m_ = (s >= za) & (s <= zb)
        ded = float((unit_ml * wv * m_).sum())       # 실제 계산된 본선 노반비 공제
        n_, _d, b_, c_ = [float(v) for v in ctx.cm.station_parts(np.array(H), us, zb - za)]
        parts += (n_, ded, b_, c_)
        st_types.append((nm, sc, kind, H, "도시부" if us >= 0.5 else "일반부", n_ - ded + b_ + c_, n_, ded, b_, c_, zb - za))
    if st_pts:
        cost["정거장"] = float(parts[0] - parts[1] + parts[2] + parts[3])
    r_parts = {"정거장 노반": float(parts[0]), "정거장 구간 본선 공제": -float(parts[1]),
               "역사 건축": float(parts[2]), "통신(역)": float(parts[3])}
    w = np.gradient(s)
    # 회피구역은 1m 간격으로 정밀 검사 (자체검증과 같은 기준 — 짧은 침범도 놓치지 않도록)
    av1 = ctx._inside(ctx.avoid, xy1) if ctx.avoid else np.zeros(len(s1), bool)
    if ctx.avoid_tunnel_ok:
        av1 &= ~(cls[np.clip(np.searchsorted(s, s1), 0, len(s) - 1)] == T)
    bad_len = float(av1.sum())
    pen = PEN_PER_M * (bad_len + float((w * outside).sum()))
    notes = []
    # 경유점(정거장 포함)은 선형이 via_tol 이내로 지나야 함
    for p in ctx.via:
        d = float(np.hypot(*(xy1 - p).T).min())
        if d > ctx.via_tol:
            pen += PEN_PER_M * (d - ctx.via_tol)
            notes.append(f"경유점 이격 {d:.0f}m")
    if bad_len > 0:
        notes.append(f"회피구역 통과 {bad_len:.0f}m")
    if outside.any():
        notes.append(f"지형자료 범위 밖 {float((w * outside).sum()):.0f}m")
    if not prof.feasible:
        pen += PEN_GRADE
        notes.append("최급구배로 종점 계획고 도달 불가")
    if caution.any():
        notes.append(f"주의구역 통과 {float((w * caution).sum()):.0f}m")
    if n_flat:
        pen += PEN_GRADE * n_flat
        notes.append(f"도로·철도·하천 평면교차 {n_flat}곳")
    # ---- 설계기준 검토 (KR C-13010 정거장 기울기, KR C-12010 터널 기울기, KR C-02030 기울기 변경점 위치)
    for txt, extra in review_profile(al, prof, s, cls, zones, spirals, ctx) + review_plan(al, zones, ctx.crit):
        notes.append(txt)
        pen += extra
    r = Result(name, al, s, xy, g, z, cls, prof, q, cost, structures, pen, notes)
    r.crossings = crs
    r.station_types = st_types
    r.urban = urban
    r.station_parts = r_parts
    return r


def zone_of(st, al, s1, xy1, half, off):
    """정거장 하나의 직선 확보 구간 (a, b, 중심측점). 선형에서 off 보다 멀면 None.
    양 끝을 표시한 정거장(span)은 두 끝 사이 전체, 짧으면 정거장 직선 길이로 넓힘 (시·종점 쪽은 안쪽으로)."""
    d = np.hypot(*(xy1 - np.asarray(st["xy"], float)).T)
    i = int(np.argmin(d))
    if d[i] > off:
        return None
    sc = float(s1[i])
    a, b = sc - half, sc + half
    if st.get("span"):
        ss = [float(s1[int(np.argmin(np.hypot(*(xy1 - np.asarray(p, float)).T)))]) for p in st["span"]]
        a, b = min(ss), max(ss)
        if b - a < 2 * half:
            if b >= al.length - 1.0:
                a = b - 2 * half
            elif a <= 1.0:
                b = a + 2 * half
            else:
                m = (a + b) / 2
                a, b = m - half, m + half
    return max(0.0, a), min(al.length, b), sc


def station_zones(al, s1, xy1, ctx):
    """정거장 직선 확보 구간 목록 [(a, b)] (선형상 측점)."""
    half = max(ctx.station_straight, 1.0) / 2
    out = []
    for st in ctx.ctrl.get("stations", []):
        z = zone_of(st, al, s1, xy1, half, ctx.station_offset)
        if z:
            out.append(z[:2])
    return out


def review_plan(al, zones, crit):
    """평면 기준 위반을 찾아 (검토사항 문구, 벌점) 목록으로 반환. 자체검증(verify)과 같은 판정.
    - 정거장 직선구간(정거장 중심 ± 정거장 직선/2)에 곡선(완화+원곡선)이 걸침  (규정 제22조, 철도건설규칙 제23조)
    - 완화곡선 길이가 규정 최소길이 미만                                      (규정 제8조)
    - 원곡선 길이가 최소길이 미만                                            (규정 제9조)"""
    out = []
    for n, (a, b) in enumerate(zones, 1):
        ov = sum(max(0.0, min(b, c.sta_ST) - max(a, c.sta_TS)) for c in al.curves)
        if ov > 0.5:
            out.append((f"정거장 직선구간에 곡선 걸침 {ov:.0f}m", PEN_PER_M * ov))
    short = []
    for i, c in enumerate(al.curves, 1):
        need = transition_need(c, crit)
        if need is not None and c.L < need - 0.01:
            short.append((i, c, need))
    if short:
        txt = ", ".join(f"IP.{i} R{c.R:.0f} {c.L:.0f}<{need:.0f}m" for i, c, need in short)
        out.append((f"완화곡선 길이 부족 {txt}", 1e8 * sum(need - c.L for _, c, need in short)))
    arc = [(i, c) for i, c in enumerate(al.curves, 1) if c.arc_len < crit.arc_min - 0.01]
    if arc:
        txt = ", ".join(f"IP.{i} {c.arc_len:.0f}m" for i, c in arc)
        out.append((f"원곡선 길이 {crit.arc_min:.0f}m 미만 {txt}", 1e7 * sum(crit.arc_min - c.arc_len for _, c in arc)))
    return out


def transition_need(c, crit):
    """곡선 c의 규정 완화곡선 최소길이(m). 판정 기준이 없으면 None."""
    if not crit.has_transition_rule:
        return None
    return crit.transition_required(c.R)


def review_profile(al, prof, s, cls, zones, spirals, ctx):
    """종단 기준 위반을 찾아 (검토사항 문구, 벌점) 목록으로 반환. 자체검증(verify)과 같은 판정."""
    out = []
    ks, gr, vcl = prof.ks, prof.gr, prof.vcl
    lim = ctx.station_grade / 1000.0
    for a, b in zones:
        zz = prof.z_at(np.arange(a, b + 0.1, 1.0))
        worst = float(np.abs(np.diff(zz)).max()) if len(zz) > 1 else 0.0
        if worst > lim + 0.04e-3:
            out.append((f"정거장 구간 기울기 {worst * 1000:.1f}‰ (기준 {ctx.station_grade:g}‰ 이하)",
                        PEN_PER_M * (b - a) * 0.1))
    if ctx.tunnel_min > 0:
        si = np.clip(np.searchsorted(ks, s, side="right") - 1, 0, len(gr) - 1)
        sg = np.abs(gr[si])
        w = np.gradient(s)
        # 정거장 평탄구간(정거장+종곡선 여유 구간에 걸친 구배)은 제외 (지하정거장 2‰, KR C-13010 7.3)
        zp = station_pad(ctx.crit, ctx.station_grade)
        ex = np.array([any(ks[i] < b + zp and a - zp < ks[i + 1] for a, b in zones) for i in range(len(gr))], bool)
        inz = ex[si]
        bad = float((w * ((cls == T) & ~inz & (sg < ctx.tunnel_min / 1000.0 - 1e-9))).sum())
        if bad > 0:
            out.append((f"터널 내 기울기 {ctx.tunnel_min:g}‰ 미만 {bad:.0f}m", 0.0))
    if ctx.vip_avoid_tr:
        n = 0
        for i in range(1, len(ks) - 1):
            a, b = ks[i] - vcl[i] / 2, ks[i] + vcl[i] / 2
            if any(x < b and a < y for x, y in spirals) and (vcl[i] > 0 or any(x < ks[i] < y for x, y in spirals)):
                n += 1
        if n:
            out.append((f"기울기 변경점(종곡선)이 완화곡선과 겹침 {n}개소", 5e8 * n))
    return out


def improve(ips, ctx, step0, step_min, max_evals, log=None, corridor=None, max_dev=None):
    """패턴탐색: IP 삭제 시도 + 각 IP를 8방향으로 이동, 개선되면 채택, 없으면 보폭 절반.
    corridor/max_dev 가 주어지면 IP가 자기 회랑에서 max_dev 이상 벗어나지 않게 해 대안 성격을 유지."""
    tree = None
    if corridor is not None and max_dev:
        from scipy.spatial import cKDTree
        cs = np.asarray(corridor, float)
        dense = [cs[:1]]
        for a, b in zip(cs[:-1], cs[1:]):
            n = max(1, int(np.hypot(*(b - a)) / 10))
            dense.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
        tree = cKDTree(np.vstack(dense))

    def _dev(r):
        return 0.0 if tree is None else float(tree.query(r.xy[::4])[0].max())

    def _fixed(p):
        return any(np.hypot(*(p - q)) < 1.0 for q in ctx.via)

    best = evaluate(ips, ctx)
    if best is None:
        return ips
    cur = best.align.ctrl_pts.copy()
    best_in = np.asarray(ips, float).copy()   # 최고 결과를 낸 입력 그대로 (최종 계산에서 같은 선형 재현)
    bestv = best.objective
    dev_lim = max(max_dev or 0.0, _dev(best))     # 회랑 이탈은 처음보다 나빠지지 않게

    def _in_corridor(r):
        return tree is None or _dev(r) <= dev_lim
    evals, step = 1, step0
    dirs = [(math.cos(a), math.sin(a)) for a in np.arange(8) * math.pi / 4]
    pen_now = best.penalty
    av_now = any('회피구역' in n for n in best.notes)
    ins_used, ins_budget = 0, 250
    improved_any = True
    while (step >= step_min and evals < max_evals) or (av_now and ins_used < ins_budget and improved_any):
        improved = False
        # 회피구역·경유점 위반이 남아 있으면 IP 추가 시도 (곡선 때문에 IP가 지워져 우회를 못 하는 경우)
        # (위반 해소용 평가는 일반 최적화 횟수와 별도로 최대 ins_budget 회)
        if av_now and ins_used < ins_budget:
            for i in range(len(cur) - 1):
                if improved or ins_used >= ins_budget:
                    break
                a, b = cur[i], cur[i + 1]
                L = float(np.hypot(*(b - a)))
                if L < 4 * ctx.crit.straight_min:
                    continue
                nrm = np.array([-(b - a)[1], (b - a)[0]]) / L
                for t in (0.5, 0.25, 0.75, 0.12, 0.88):
                    for off in (0.04, -0.04, 0.08, -0.08, 0.15, -0.15, 0.25, -0.25):
                        cand = np.insert(cur, i + 1, a + (b - a) * t + nrm * off * L, axis=0)
                        r = evaluate(cand, ctx)
                        ins_used += 1
                        if r is not None and r.objective < bestv - 1.0:
                            cur, bestv, pen_now, improved = r.align.ctrl_pts.copy(), r.objective, r.penalty, True
                            best_in = np.asarray(cand, float).copy()
                            av_now = any('회피구역' in n for n in r.notes)
                            break
                        if ins_used >= ins_budget:
                            break
                    if improved:
                        break
        # IP 삭제 시도
        for i in range(1, len(cur) - 1):
            if evals >= max_evals:
                break
            if _fixed(cur[i]):
                continue
            cand = np.delete(cur, i, axis=0)
            r = evaluate(cand, ctx)
            evals += 1
            if r is not None and r.objective < bestv and (_in_corridor(r) or r.penalty < pen_now):
                cur, bestv, pen_now, improved = r.align.ctrl_pts.copy(), r.objective, r.penalty, True
                best_in = np.asarray(cand, float).copy()
                av_now = any('회피구역' in n for n in r.notes)
                break
        # IP 이동
        i = 1
        while i < len(cur) - 1 and evals < max_evals:
            if _fixed(cur[i]):
                i += 1
                continue
            for dx, dy in dirs:
                cand = cur.copy()
                cand[i] += step * np.array([dx, dy])
                r = evaluate(cand, ctx)
                evals += 1
                if r is not None and r.objective < bestv - 1.0 and (_in_corridor(r) or r.penalty < pen_now):
                    cur, bestv, pen_now, improved = r.align.ctrl_pts.copy(), r.objective, r.penalty, True
                    best_in = np.asarray(cand, float).copy()
                    av_now = any('회피구역' in n for n in r.notes)
                    break
                if evals >= max_evals:
                    break
            i += 1
        improved_any = improved
        if not improved:
            step /= 2
    if log:
        log(f"    최적화 {evals}회 평가, 개략 공사비 {best.objective / 1e8:,.0f} → {bestv / 1e8:,.0f}억원")
    return best_in
