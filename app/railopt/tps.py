"""5단계: TPS (열차운행 시뮬레이션) — 역간 최단 운전시분, 에너지(입력·회생), 영업운전시분.

운전 방식: 최대 가속 → 제한속도 정속 → 상용 감속 (타행 없음, 계획 단계 최단시분)
열차 저항: 주행저항(Davis A + B·v + C·v², 터널 내 C 할증) + 구배저항 + 곡선저항(계수/R kgf/t)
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

    @classmethod
    def from_config(cls, d):
        return cls(**{k: (v if k == "name" else float(v)) for k, v in d.items()})

    def traction(self, v):
        """최대 견인력 (N), v: m/s"""
        return min(self.max_tractive_kN * 1000.0, self.power_kW * 1000.0 / max(v, 0.1))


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
        if sv < Lst:                   # 시·종점에 붙은 정거장 = 시·종착역 (그 중심에 정차)
            start, s_start = st["name"], sv
        elif sv > L - Lst:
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
    Rr = np.full(len(s), np.inf)
    line_v = float(tc["line_speed"]) or crit.V
    vlim = np.full(len(s), min(tr.vmax, line_v))
    cdmax = float(cfg["criteria"]["cant_deficiency_max"])
    for c in r.align.curves:
        m = (s >= c.sta_TS) & (s <= c.sta_ST)
        Rr[m] = c.R
        vc = math.floor(math.sqrt((crit.cant(c.R) + cdmax) * c.R / 11.8) / 5.0) * 5.0
        vlim[m] = np.minimum(vlim[m], vc)
    vlim_line = vlim.copy()
    vlim = train_length_limit(s, vlim, tr.train_length_m)
    tunnel = np.interp(s, r.s, (r.cls == 2).astype(float)) > 0.5
    m_kg = tr.mass_t * 1000.0
    me = m_kg * (1 + tr.rot_factor)
    Cfac = np.where(tunnel, float(tc["tunnel_factor"]), 1.0)
    curve_k = float(tc["curve_resistance"])
    fixed = m_kg * G * grade / 1000.0 + tr.mass_t * G * curve_k / Rr     # 구배·곡선저항 (N)

    def resist(v, i):
        vk = v * 3.6
        return tr.davis_A_N + tr.davis_B_N_per_kmh * vk + tr.davis_C_N_per_kmh2 * Cfac[i] * vk * vk + fixed[i]

    stations, notes = _station_list(r, ctrl, tc, cc)
    v_all = np.zeros(len(s))
    segs = []
    b = tr.brake_decel
    for k in range(len(stations) - 1):
        (na, sa), (nb, sb) = stations[k], stations[k + 1]
        i0 = int(np.searchsorted(s, sa))
        i1 = int(np.searchsorted(s, sb))
        i1 = min(max(i1, i0 + 2), len(s) - 1)
        idx = np.arange(i0, i1 + 1)
        vl = vlim[idx] / 3.6
        dss = np.diff(s[idx])
        vb = np.zeros(len(idx))
        for j in range(len(idx) - 2, -1, -1):
            vb[j] = min(vl[j], math.sqrt(vb[j + 1] ** 2 + 2 * b * dss[j]))
        v = np.zeros(len(idx))
        stalled = False
        for j in range(len(idx) - 1):
            vi = v[j]
            a = (tr.traction(vi) - resist(vi, idx[j])) / me
            vn2 = vi * vi + 2 * a * dss[j]
            if vn2 <= 0:
                stalled = True
                vn2 = 0.01
            v[j + 1] = min(math.sqrt(vn2), vl[j + 1], vb[j + 1])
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
                feb = min(-freq, tr.regen_power_kW * 1000.0 / max(vm, 0.1))
                e_rg += feb * d * tr.eta_regen
            e_tr += tr.aux_kW * 1000.0 * dt
            t += dt
        v_all[idx] = np.maximum(v_all[idx], v * 3.6)
        if stalled:
            notes.append(f"{na}~{nb}: 급구배에서 견인력 부족 (기동 불가 구간 있음)")
        segs.append(Segment(na, nb, float(s[idx[0]]), float(s[idx[-1]]), t, e_tr / 3.6e6, e_rg / 3.6e6,
                            stalled=stalled))
    margin = 1 + float(tc["margin"]) / 100.0
    rnd = float(tc["round_min"])
    for k, sg in enumerate(segs):
        sg.op_min = math.ceil(sg.tps_min * margin / rnd - 1e-9) * rnd
        sg.dwell_min = float(tc["dwell_min"]) if k < len(segs) - 1 else 0.0
    return TPSResult(tr, stations, segs, s, v_all, vlim_line, notes, float(tc["margin"]), rnd, vlim)
