"""5단계: TPS (열차운행 시뮬레이션) — 역간 최단 운전시분, 에너지(입력·회생), 영업운전시분.

운전 방식: 최대 가속 → 제한속도(− 여유속도) 정속 → 상용 감속 (타행 없음, 계획 단계 최단시분)
열차 저항 (Geo-TPS 사용자 매뉴얼 방식 참고):
  주행저항 Davis A + B·v + C·v² (터널 내 C 할증 선택)
  + 출발저항 (정지 직후 저속에서만, kgf/t)
  + 구배저항 (‰ = kgf/t)  + 곡선저항 (계수/R kgf/t, 기본 700/R, 완화곡선은 선형 체감)
  + 터널저항 (kgf/t, 복선 1 · 단선 2 — 속도정수사정기준규정: 500m 이상 터널에만 일괄 적용)
  구배·곡선·터널 저항은 열차 길이에 걸친 평균(등가 기울기)으로 적용 — 열차 질량이 길이 방향으로 분포.
견인력: 속도별 견인력 곡선(TPS 차량 파일 형식) 또는 min(기동 견인력, 출력/속도), 점착 한도,
  가속도 상한, 저크 한계(운전이론 0.8m/s³).
회생: 속도별 전기제동력 곡선 또는 최대 회생출력/속도.
제한속도: 선로·차량 최고속도, 곡선(캔트), 하기울기 제한속도(열차운전시행세칙 별표15),
  정거장 분기기 통과속도(세칙 별표16), 여유속도, 열차 길이(후미 통과까지 유지).
"""
import math
from dataclasses import dataclass, field

import numpy as np

G = 9.81


@dataclass
class Train:
    name: str
    vmax: float
    mass_t: float
    rot_factor: float
    max_tractive_kN: float
    power_kW: float
    davis_A_N: float
    davis_B_N_per_kmh: float
    davis_C_N_per_kmh2: float
    brake_decel: float
    eta_traction: float
    eta_regen: float
    regen_power_kW: float
    aux_kW: float
    train_length_m: float = 140.0
    motor_ratio: float = 0.5          # 동력차(구동축) 중량 비율 — 점착 견인력 한도, 0 = 점착 검토 안 함
    accel_max: float = 0.0            # 가속도 상한 (m/s²), 0 = 제한 없음
    start_resistance: float = 3.0     # 출발저항 (kgf/t) — 정지~3km/h 에서 선형 감소 (운전이론: 3km/h 에서 최소)
    jerk_max: float = 0.0             # 저크 한계 (m/s³), 0 = 제한 없음 (운전이론 0.8)
    traction_curve: str = ""          # 속도별 견인력 'km/h:kN, …' — 있으면 기동 견인력·출력 대신 사용
    brake_curve: str = ""             # 속도별 전기(회생)제동력 'km/h:kN, …' — 있으면 최대 회생출력 대신 사용
    downgrade_limits: str = ""        # 차량별 하기울기 제한속도 '‰:km/h, …' (TPS 운행조건에 값이 없을 때)

    STR_KEYS = ("name", "traction_curve", "brake_curve", "downgrade_limits")
    _tc = None
    _bc = None

    @classmethod
    def from_config(cls, d):
        names = set(cls.__dataclass_fields__)
        tr = cls(**{k: (str(v) if k in cls.STR_KEYS else float(v)) for k, v in d.items() if k in names})
        tr._tc = parse_curve(tr.traction_curve)
        tr._bc = parse_curve(tr.brake_curve)
        return tr

    def regen_force(self, v):
        """최대 회생(전기)제동력 (N), v: m/s"""
        if self._bc is not None:
            return float(np.interp(v * 3.6, self._bc[0], self._bc[1])) * 1000.0
        return self.regen_power_kW * 1000.0 / max(v, 0.1)

    def adhesion(self, v):
        """점착계수 μ (Curtius-Kniffler, 건조 레일) — v: m/s"""
        return 0.161 + 7.5 / (v * 3.6 + 44.0)

    def traction(self, v):
        """최대 견인력 (N), v: m/s — 기동 견인력·출력 한도·점착 한도 중 최솟값"""
        if self._tc is not None:
            f = float(np.interp(v * 3.6, self._tc[0], self._tc[1])) * 1000.0
        else:
            f = min(self.max_tractive_kN * 1000.0, self.power_kW * 1000.0 / max(v, 0.1))
        if self.motor_ratio > 0:
            f = min(f, self.adhesion(v) * self.motor_ratio * self.mass_t * 1000.0 * G)
        return f


@dataclass
class Segment:
    frm: str
    to: str
    s0: float
    s1: float
    time_s: float
    e_in: float      # kWh
    e_regen: float   # kWh
    op_min: float = 0.0
    dwell_min: float = 0.0
    stalled: bool = False

    @property
    def dist(self):
        return self.s1 - self.s0

    @property
    def tps_min(self):
        return self.time_s / 60.0

    @property
    def tps_speed(self):
        return self.dist / 1000.0 / (self.time_s / 3600.0)

    @property
    def op_speed(self):
        return self.dist / 1000.0 / (self.op_min / 60.0)

    @property
    def e_net(self):
        return self.e_in - self.e_regen


@dataclass
class TPSResult:
    train: Train
    stations: list            # [(이름, 측점)]
    segments: list
    s: np.ndarray             # 측점 (m)
    v: np.ndarray             # 운행속도 (km/h)
    vlim: np.ndarray          # 제한속도 (km/h)
    notes: list = field(default_factory=list)
    margin: float = 0.0       # 영업운전 여유율 %
    round_min: float = 0.5
    vlim_train: np.ndarray = None   # 열차 길이 반영 제한속도 (선두 위치 기준)
    cond: str = ""                  # 적용 조건 요약 (엑셀 표시용)
    z: np.ndarray = None            # 계획고 (m) — 운전곡선도 표시용
    label: str = ""                 # 방향 (예: 'A → B')
    rev: "TPSResult" = None         # 반대 방향 운행 결과 (종점 → 시점)

    def totals(self):
        segs = self.segments
        d = sum(x.dist for x in segs)
        t = sum(x.time_s for x in segs)
        op = sum(x.op_min for x in segs)
        dw = sum(x.dwell_min for x in segs)
        return {"dist": d, "tps_min": t / 60, "tps_speed": d / 1000 / (t / 3600),
                "e_in": sum(x.e_in for x in segs), "e_regen": sum(x.e_regen for x in segs),
                "e_net": sum(x.e_net for x in segs), "op_min": op, "op_speed": d / 1000 / (op / 60),
                "dwell_min": dw, "sched_speed": d / 1000 / ((op + dw) / 60)}


def train_length_limit(s, vlim, Lt):
    """선두 위치 s 에서의 허용속도 = 열차가 걸쳐 있는 [s−열차길이, s] 구간 제한속도의 최솟값.
    (제한구간 끝을 선두가 지나도 후미가 빠져나갈 때까지 가속하지 않음)"""
    if Lt <= 0:
        return vlim.copy()
    ds = float(s[1] - s[0])
    w = max(1, int(round(Lt / ds)) + 1)
    pad = np.concatenate([np.full(w - 1, vlim[0]), vlim])
    return np.lib.stride_tricks.sliding_window_view(pad, w).min(axis=1)


def train_average(s, x, Lt):
    """선두 위치 s 에서 열차가 걸친 [s−열차길이, s] 구간의 x 평균 (등가 기울기·곡선·터널 저항용)."""
    if Lt <= 0:
        return np.asarray(x, float).copy()
    ds = float(s[1] - s[0])
    w = max(1, int(round(Lt / ds)) + 1)
    pad = np.concatenate([np.full(w - 1, x[0]), x])
    c = np.concatenate([[0.0], np.cumsum(pad)])
    return (c[w:] - c[:-w]) / w


def parse_curve(txt):
    """'0:210, 60:210, 300:102.7' → (v[km/h], F[kN]) 배열. 비었으면 None"""
    pts = []
    for part in str(txt or "").replace(";", ",").split(","):
        if ":" in part:
            a, b = part.split(":", 1)
            pts.append((float(a), float(b)))
    if len(pts) < 2:
        return None
    pts.sort()
    return np.array([p[0] for p in pts]), np.array([p[1] for p in pts])


# 열차운전시행세칙 [별표 16] 분기기에 의한 속도제한 (직선 분기, 편개 / 양개)
TURNOUT_SPEED = {"8": 25, "10": 35, "12": 45, "15": 55, "18.5": 90, "26": 130, "46": 170}
TURNOUT_SPEED_SYM = {"8": 40, "10": 50, "12": 60, "15": 70}


def turnout_speed(txt):
    """'F12' / '12' → 45, '12양개' → 60, 숫자 > 50 은 속도(km/h)로 봄. 빈칸 → 0 (제한 없음)"""
    s = str(txt or "").strip().upper().replace("F", "").replace("#", "").replace("번", "")
    if not s:
        return 0.0
    sym = "양" in s
    s = s.replace("양개", "").replace("편개", "").replace("양", "").strip()
    try:
        x = float(s)
    except ValueError:
        return 0.0
    if x > 50:
        return x
    key = f"{x:g}"
    return float((TURNOUT_SPEED_SYM if sym else TURNOUT_SPEED).get(key, 0.0))


def parse_downgrade(txt):
    """'5:150, 12.5:130' → [(5, 150), (12.5, 130)] — 하기울기가 ‰ 값을 넘으면(첫 구간은 이상) 제한속도 km/h"""
    out = []
    for part in str(txt or "").replace(";", ",").split(","):
        if ":" in part:
            g, v = part.split(":", 1)
            out.append((abs(float(g)), float(v)))
    return sorted(out)


def _station_list(r, ctrl, tc, cc):
    """정거장을 선형에 투영해 (이름, 측점) 목록 생성. 시·종점 포함."""
    s5, xy5 = r.align.sample(5.0)
    L = r.align.length
    start, end, mids, notes = cc["start_name"], cc["end_name"], [], []
    s_start, s_end = 0.0, L          # 시·종점 쪽 정거장이 있으면 그 중심에 정차
    from .config import station_length
    Lst = station_length({"control": cc, "tps": tc})   # 정거장 길이: 이보다 가까우면 같은 역(시·종점)
    for st in ctrl.get("stations", []):
        p = np.asarray(st["xy"], float)
        d = np.hypot(*(xy5 - p).T)
        i = int(np.argmin(d))
        if d[i] > float(tc["station_max_offset"]):
            notes.append(f"정거장 '{st['name']}' 이 선형에서 {d[i]:.0f}m 떨어져 제외")
            continue
        sv = float(s5[i])
        Lend = max(Lst, float(tc.get("terminal_merge", 0.0) or 0.0))   # 이 거리 안의 끝 정거장 = 시·종착역
        if sv < Lend:                  # 시·종점에 붙은 정거장 = 시·종착역 (그 중심에 정차)
            start, s_start = st["name"], sv
        elif sv > L - Lend:
            end, s_end = st["name"], sv
        else:
            mids.append((st["name"], sv))
    mids.sort(key=lambda x: x[1])
    out = [(start, s_start)]
    for name, sv in mids:
        if sv - out[-1][1] < Lst:
            notes.append(f"정거장 '{name}' 이 앞 역과 {Lst:.0f}m(정거장 길이) 이내라 제외")
            continue
        out.append((name, sv))
    if s_end - out[-1][1] < Lst and len(out) > 1:
        notes.append(f"정거장 '{out[-1][0]}' 이 종점과 {Lst:.0f}m(정거장 길이) 이내라 제외")
        out.pop()
    out.append((end, s_end))
    return out, notes


def run_tps(r, ctrl, crit, cfg):
    tc, cc = cfg["tps"], cfg["control"]
    tr = Train.from_config(tc["train"])
    ds = float(tc["step_m"])
    L = r.align.length
    n = max(2, int(math.ceil(L / ds)))
    s = np.linspace(0, L, n + 1)
    # 선로 조건
    z = np.interp(s, r.s, r.z)
    grade = np.gradient(z, s) * 1000.0                       # ‰
    invR = np.zeros(len(s))                                   # 1/R — 완화곡선 구간은 선형 체감
    line_v = float(tc["line_speed"]) or crit.V
    vlim0 = np.full(len(s), min(tr.vmax, line_v))
    cdmax = float(cfg["criteria"]["cant_deficiency_max"])
    for c in r.align.curves:
        m = (s >= c.sta_TS) & (s <= c.sta_ST)
        ss = s[m]
        k = np.ones(len(ss))
        if c.sta_SC > c.sta_TS:
            k = np.minimum(k, np.clip((ss - c.sta_TS) / (c.sta_SC - c.sta_TS), 0, 1))
        if c.sta_ST > c.sta_CS:
            k = np.minimum(k, np.clip((c.sta_ST - ss) / (c.sta_ST - c.sta_CS), 0, 1))
        invR[m] = np.maximum(invR[m], k / c.R)
        vc = math.floor(math.sqrt((crit.cant(c.R) + cdmax) * c.R / 11.8) / 5.0) * 5.0
        vlim0[m] = np.minimum(vlim0[m], vc)
    dg = parse_downgrade(tc.get("downgrade_limits", "") or tr.downgrade_limits)   # 하기울기 제한속도
    vm_ = float(tc.get("speed_margin", 0.0))                  # 여유속도: 제한속도보다 이만큼 낮게
    tunnel = np.interp(s, r.s, (r.cls == 2).astype(float)) > 0.5
    tmin = float(tc.get("tunnel_min_length", 0.0))           # 이보다 짧은 터널은 터널저항 제외
    if tmin > 0 and tunnel.any():
        ds_ = float(s[1] - s[0])
        edges = np.flatnonzero(np.diff(np.r_[0, tunnel.astype(int), 0]))
        for a_, b_ in zip(edges[::2], edges[1::2]):
            if (b_ - a_) * ds_ < tmin:
                tunnel[a_:b_] = False
    m_kg = tr.mass_t * 1000.0
    me = m_kg * (1 + tr.rot_factor)
    curve_k = float(tc["curve_resistance"])
    t_res = float(tc.get("tunnel_resistance", 0.0))
    Lavg = tr.train_length_m if tc.get("equivalent_grade", True) else 0.0
    st_r = tr.mass_t * G * tr.start_resistance                            # 출발저항 (N, 정지 시)
    stations, notes = _station_list(r, ctrl, tc, cc)
    snap = lambda v_: float(s[int(np.argmin(np.abs(s - v_)))])   # 정차 위치 = 계산 격자점 (방향·기계 무관)
    stations = [(nm, snap(sv)) for nm, sv in stations]
    vto = turnout_speed(tc.get("station_turnout", ""))       # 정거장 분기기 통과속도 (부본선 정차)
    from .config import station_length
    half = station_length({"control": cc, "tps": tc}) / 2 + float(tc.get("turnout_offset", 50.0))
    margin = 1 + float(tc["margin"]) / 100.0
    rnd = float(tc["round_min"])
    b = tr.brake_decel

    def simulate(stations, grade, invR, tunnel, vlim0, notes):
        """한 방향 운행: 측점 s 는 그 방향 시발역 쪽에서 잰 거리, grade 는 진행방향 기준(+ 오르막)."""
        vlim = vlim0.copy()
        for k_, (gth, vv) in enumerate(dg):                  # 하기울기는 진행방향 기준
            md = (grade <= -gth + 1e-9) if k_ == 0 else (grade < -gth - 1e-9)
            vlim[md] = np.minimum(vlim[md], vv)
        if vm_ > 0:
            vlim = np.maximum(vlim - vm_, 5.0)
        if vto > 0:
            for _, sv in stations:
                m_ = np.abs(s - sv) <= half
                vlim[m_] = np.minimum(vlim[m_], vto)
        vlim_line = vlim
        vlim = train_length_limit(s, vlim_line, tr.train_length_m)
        Cfac = np.where(tunnel, float(tc["tunnel_factor"]), 1.0)
        kgft = grade + curve_k * invR + t_res * tunnel                   # 선로저항 (kgf/t = ‰)
        fixed = tr.mass_t * G * train_average(s, kgft, Lavg)             # 열차 길이 평균 (N)

        def resist(v, i):
            vk = v * 3.6
            r_ = tr.davis_A_N + tr.davis_B_N_per_kmh * vk + tr.davis_C_N_per_kmh2 * Cfac[i] * vk * vk + fixed[i]
            if vk < 3.0:
                r_ += st_r * (1.0 - vk / 3.0)
            return r_

        def accel(v, i):
            a = (tr.traction(v) - resist(v, i)) / me
            return min(a, tr.accel_max) if tr.accel_max > 0 else a

        v_all = np.zeros(len(s))
        segs = []
        for k in range(len(stations) - 1):
            (na, sa), (nb, sb) = stations[k], stations[k + 1]
            i0 = int(np.argmin(np.abs(s - sa)))
            i1 = int(np.argmin(np.abs(s - sb)))
            i1 = min(max(i1, i0 + 2), len(s) - 1)
            idx = np.arange(i0, i1 + 1)
            vl = vlim[idx] / 3.6
            dss = np.diff(s[idx])
            vb = np.zeros(len(idx))
            for j in range(len(idx) - 2, -1, -1):
                vb[j] = min(vl[j], math.sqrt(vb[j + 1] ** 2 + 2 * b * dss[j]))
            v = np.zeros(len(idx))
            stalled = False
            a_prev = 0.0
            for j in range(len(idx) - 1):
                vi = v[j]
                a = accel(vi, idx[j])                                    # 2차 (중점) 적분
                vh2 = vi * vi + a * dss[j]
                if vh2 > 0:
                    a = accel(math.sqrt(vh2), idx[j])
                if tr.jerk_max > 0 and a > 0:                            # 저크 한계: 가속도는 서서히 증가
                    dt_ = dss[j] / vi if vi > 0.3 else math.sqrt(2 * dss[j] / max(a_prev, 0.05))
                    a = min(a, a_prev + tr.jerk_max * dt_)
                vn2 = vi * vi + 2 * a * dss[j]
                if vn2 <= 0:
                    stalled = True
                    vn2 = 0.01
                v[j + 1] = min(math.sqrt(vn2), vl[j + 1], vb[j + 1])
                a_prev = (v[j + 1] ** 2 - vi * vi) / (2 * dss[j])
            v[-1] = 0.0
            t = e_tr = e_rg = 0.0
            for j in range(len(idx) - 1):
                v0, v1, d = v[j], v[j + 1], dss[j]
                if v0 + v1 <= 0:
                    continue
                dt = 2 * d / (v0 + v1)
                vm = (v0 + v1) / 2
                freq = me * (v1 * v1 - v0 * v0) / (2 * d) + resist(vm, idx[j])
                if freq > 0:
                    e_tr += freq * d / tr.eta_traction
                else:
                    feb = min(-freq, tr.regen_force(vm)) if tr.regen_power_kW > 0 or tr._bc is not None else 0.0
                    e_rg += feb * d * tr.eta_regen
                e_tr += tr.aux_kW * 1000.0 * dt
                t += dt
            v_all[idx] = np.maximum(v_all[idx], v * 3.6)
            if stalled:
                notes.append(f"{na}~{nb}: 급구배에서 견인력 부족 (기동 불가 구간 있음)")
            segs.append(Segment(na, nb, float(s[idx[0]]), float(s[idx[-1]]), t, e_tr / 3.6e6, e_rg / 3.6e6,
                                stalled=stalled))
        for k, sg in enumerate(segs):
            sg.op_min = math.ceil(sg.tps_min * margin / rnd - 1e-9) * rnd
            sg.dwell_min = float(tc["dwell_min"]) if k < len(segs) - 1 else 0.0
        return segs, v_all, vlim_line, vlim

    segs, v_all, vlim_line, vlim = simulate(stations, grade, invR, tunnel, vlim0, notes)
    tf = float(tc["tunnel_factor"])
    cond = ("저항: 주행 A+Bv+Cv²" + (f"(터널 C×{tf:g})" if tf != 1 else "")
            + f", 곡선 {curve_k:g}/R, 터널 {t_res:g}kgf/t, 출발 {tr.start_resistance:g}kgf/t"
            + (f", 구배·곡선·터널은 열차길이 {Lavg:g}m 평균" if Lavg > 0 else "")
            + f" / 관성계수 {tr.rot_factor:g}"
            + (f", 점착(동력차 {tr.motor_ratio * 100:g}%)" if tr.motor_ratio > 0 else "")
            + (f", 가속도 ≤{tr.accel_max:g}m/s²" if tr.accel_max > 0 else "")
            + f", 감속도 {tr.brake_decel:g}m/s²"
            + (f" / 여유속도 {vm_:g}km/h" if vm_ > 0 else "")
            + (" / 하기울기 제한 " + ", ".join(f"{g:g}‰↓{v:g}" for g, v in dg) if dg else "")
            + (f" / 정거장 분기기 {vto:g}km/h" if vto > 0 else "")
            + (" / 견인력 곡선" if tr._tc is not None else "") + (" / 전기제동 곡선" if tr._bc is not None else "")
            + (f" / 저크 ≤{tr.jerk_max:g}m/s³" if tr.jerk_max > 0 else "")
            + (f" / 터널저항은 {tmin:g}m 이상 터널" if tmin > 0 else ""))
    notes_r = []
    st_r_ = [(nm, snap(L - sv)) for nm, sv in reversed(stations)]
    segs_r, v_r, vl_r, vt_r = simulate(st_r_, -grade[::-1], invR[::-1], tunnel[::-1], vlim0[::-1], notes_r)
    rev = TPSResult(tr, st_r_, segs_r, s, v_r, vl_r, [n_ for n_ in notes_r if n_ not in notes], float(tc["margin"]),
                    rnd, vt_r, cond, z[::-1].copy(), f"{st_r_[0][0]} → {st_r_[-1][0]}")
    return TPSResult(tr, stations, segs, s, v_all, vlim_line, notes, float(tc["margin"]), rnd, vlim, cond,
                     z, f"{stations[0][0]} → {stations[-1][0]}", rev)
