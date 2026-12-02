"""공사비 모델: 토공(절·성토, 사토·순성토), 교량, 터널, 용지, 공통(궤도·시스템)."""
import numpy as np

E, B, T = 0, 1, 2

# ES(물가) 보정 대상 — 공사비 단가. 용지비·구배 운영비는 제외
ES_KEYS = ("common_per_m", "common_urban_per_m", "earthwork_base_per_m", "earthwork_base_urban_per_m",
           "cut_per_m3", "fill_per_m3", "spoil_per_m3", "borrow_per_m3", "bridge_per_m", "bridge_urban_per_m",
           "bridge_height_add_per_m", "tunnel_per_m", "tunnel_urban_per_m", "portal_each",
           "station_ground_each", "station_ground_urban_each", "station_elevated_each", "station_elevated_urban_each",
           "station_building_ground", "station_building_elevated", "station_building_underground",
           "station_comm_each", "station_comm_urban_each")
# 표 Ⅲ-123 중량전철 지하정거장(억원/개소, 2019): 6량 125m / 10량 205m, 개착 2·3·4·5층
UG_STATION = {125.0: (414.0, 528.0, 752.0, 888.0), 205.0: (531.0, 679.0, 939.0, 1199.0)}
# 표 Ⅲ-92 변전설비(복선, 백만원, 2019) — 사업연장(km)별 일식
SUBSTATION = [(7.5, 2820), (15, 4600), (25, 25509), (35, 28329), (45, 32929), (55, 35749), (65, 40349),
              (75, 61258), (85, 65858), (95, 68678), (105, 71498), (115, 76098), (125, 97007), (1e9, 107247)]


def es_factor(c):
    """ES 보정계수 = 목표시점 건설투자 디플레이터 / 단가 기준시점(2019/Q4) 디플레이터."""
    a, b = float(c.get("es_base_index", 100.0) or 100.0), float(c.get("es_target_index", 100.0) or 100.0)
    return b / a if a > 0 else 1.0
NAMES = {E: "토공", B: "교량", T: "터널"}


# ---------------------------------------------------------------- 표준단면 (KR C-02030, C-04020, C-04030)
def track_spacing(V):
    """선로중심간격(m) — KR C-02030 해설6 표준단면(A)."""
    return 3.8 if V <= 70 else 4.0 if V <= 200 else 4.3 if V <= 250 else 4.5


def half_formation(V, electrified=True):
    """선로중심 ~ 시공기면 끝(m) — KR C-02030 표14 토공노반폭. 150km/h 이하 전철화 구간 4.0m 이상."""
    b = 3.0 if V <= 70 else 3.5 if V <= 150 else 4.0 if V <= 200 else 4.25
    return max(b, 4.0) if (electrified and V <= 150) else b


def formation_width(V, tracks=2, electrified=True):
    return 2 * half_formation(V, electrified) + max(0, int(tracks) - 1) * track_spacing(V)


def _side_table(H, bands, slopes, berm_at, berm_w, omit_base=0.0):
    """비탈 한쪽의 수평거리 x(H)와 단면적 ∫x dy (시공기면 끝 기준).
    bands: 기울기 경계(시공기면에서의 거리), slopes: 각 구간 1:n, berm_at: 소단 위치 함수(H → 위치 목록)."""
    xs, areas = np.zeros(len(H)), np.zeros(len(H))
    edges = [0.0] + list(bands) + [1e9]
    for j, h in enumerate(H):
        if h <= 0:
            continue
        berms = [b for b in berm_at(h) if 0 < b < h - omit_base]
        pts = sorted(set([0.0, h] + [min(e, h) for e in edges if e < h] + berms))
        x = area = 0.0
        for y0, y1 in zip(pts[:-1], pts[1:]):
            if y0 in berms:
                x += berm_w
            n = slopes[min(np.searchsorted(edges, y0, side="right") - 1, len(slopes) - 1)]
            dy = y1 - y0
            area += x * dy + 0.5 * n * dy * dy
            x += n * dy
        xs[j], areas[j] = x, area
    return xs, areas


class CostModel:
    def __init__(self, cfg):
        sec, c, st = cfg["section"], cfg["cost"], cfg["structure"]
        self.station_h = float(c.get("station_type_height", 5.0))
        from .config import station_length
        self.Lst = station_length(cfg)
        self.area = str(c.get("area", "auto")).strip()
        V = float(cfg["criteria"]["design_speed"])
        tracks = int(sec.get("tracks", 2))
        self.Bw = float(sec["formation_width"]) or formation_width(V, tracks, bool(sec.get("electrified", True)))
        self.nc = float(sec["cut_slope"])
        self.nf = float(sec["fill_slope"])
        self.std = str(sec.get("slope_standard", "KR")).upper().startswith("KR")
        emb = str(sec.get("embankment_class", "auto"))
        self.hs = (V > 200) if emb == "auto" else ("고속" in emb)
        bw = float(sec.get("berm_width", 1.5))
        Hg = np.arange(0, 300.05, 0.1)
        if self.std:
            if self.hs:   # 고속철도 쌓기: H<3 1:1.8, 3~9 1:1.8, 9~15 1:2.0, ≥15 1:2.3 / 소단: 3m, 이후 6m마다
                xf, af = _side_table(Hg, [3, 9, 15], [1.8, 1.8, 2.0, 2.3],
                                     lambda h: list(np.arange(3.0, h, 6.0)), bw, omit_base=3.0)
            else:         # 일반철도 쌓기: <5 1:1.5, 5~10 1:1.8, 10~15 1:2.0, ≥15 1:2.3 / 소단: 5m마다
                xf, af = _side_table(Hg, [5, 10, 15], [1.5, 1.8, 2.0, 2.3],
                                     lambda h: list(np.arange(5.0, h, 5.0)), bw, omit_base=3.0)
            # 깎기: 아래(시공기면 쪽)부터 암 구간 → 위쪽 토사 구간. 토사 소단은 높이 10m 이상일 때 5m마다, 암은 20m마다
            d_soil = float(sec.get("cut_soil_depth", 0.0))
            nr = float(sec.get("cut_rock_slope", 0.7))

            def cut_side(h):
                rock = max(0.0, h - d_soil) if d_soil > 0 else 0.0
                b = [t for t in np.arange(20.0, rock, 20.0)]
                if h >= 10:
                    b += [t for t in np.arange(5.0, h, 5.0) if t >= rock]
                return b

            xc, ac = np.zeros(len(Hg)), np.zeros(len(Hg))
            for j, h in enumerate(Hg):
                rock = max(0.0, h - d_soil) if d_soil > 0 else 0.0
                x1, a1 = _side_table([h], [rock] if rock > 0 else [], [nr, self.nc] if rock > 0 else [self.nc],
                                     lambda _h, h=h: cut_side(h), bw)
                xc[j], ac[j] = x1[0], a1[0]
        else:
            xf, af = self.nf * Hg, 0.5 * self.nf * Hg ** 2
            xc, ac = self.nc * Hg, 0.5 * self.nc * Hg ** 2
        self._Hg, self._xf, self._af, self._xc, self._ac = Hg, xf, af, xc, ac
        self.margin = float(sec["land_margin"])
        self.shrink = float(sec["shrink_factor"])
        self.bridge_height = float(st["bridge_height"])
        self.tunnel_depth = float(st["tunnel_depth"])
        self.min_len = {B: float(st["min_bridge"]), T: float(st["min_tunnel"])}
        self.merge_gap = float(st["merge_gap"])
        self.c = {k: float(v) for k, v in c.items()
                  if isinstance(v, (int, float)) and not isinstance(v, bool)}
        self.substation = bool(c.get("substation", True))
        self.bias = None            # 종단 3안: (토공, 교량, 터널) 배율 — 종단 최적화(선호)에만 쓰고 공사비 산출에는 안 씀
        for k, v in (("common_urban_per_m", "common_per_m"), ("earthwork_base_urban_per_m", "earthwork_base_per_m"),
                     ("bridge_urban_per_m", "bridge_per_m"), ("tunnel_urban_per_m", "tunnel_per_m"),
                     ("station_ground_urban_each", "station_ground_each"),
                     ("station_elevated_urban_each", "station_elevated_each"),
                     ("station_comm_urban_each", "station_comm_each")):
            self.c.setdefault(k, self.c.get(v, 0.0))       # 도시부 단가가 없으면 일반부 값
        for k in ("station_building_ground", "station_building_elevated", "station_building_underground",
                  "station_comm_each", "station_comm_urban_each"):
            self.c.setdefault(k, 0.0)
        self.es = es_factor(self.c)
        for k in ES_KEYS:
            if k in self.c:
                self.c[k] *= self.es

    # ---- 일반부/도시부 단가 (u: 도시부 비율 0~1)
    def _uc(self, key, u):
        return self.c[key] * (1 - u) + self.c[key.replace("_per_m", "_urban_per_m")] * u

    # ---- 정거장 (H = 레일면 계획고 − 지반고, u = 도시부 0/1)
    def station_kind(self, H):
        return "고가" if H >= self.station_h else ("지하" if H <= -self.station_h else "지상")

    def _ug_noban(self, H):
        """표 Ⅲ-123: 승강장(정거장) 길이로 6량(125m)~10량(205m) 보간, 레일면 깊이로 층수."""
        c = self.c
        f = float(np.clip((self.Lst - 125.0) / 80.0, 0.0, 1.0))
        tab = [(1 - f) * a + f * b for a, b in zip(UG_STATION[125.0], UG_STATION[205.0])]
        d = -np.asarray(H, float)
        v = np.where(d <= c.get("station_ug_depth_2f", 15.0), tab[0],
                     np.where(d <= c.get("station_ug_depth_3f", 22.0), tab[1],
                              np.where(d <= c.get("station_ug_depth_4f", 29.0), tab[2], tab[3])))
        return v * 1e8 * self.es

    def station_zones(self, scs, Ltot):
        """정거장별 공제 구간 [(a, b)] — 중심 ± 1,050/2, 이웃 정거장과는 중간점에서 나눔 (겹치지 않게)."""
        half = self.c.get("station_deduct_length", 1050.0) / 2
        order = sorted(range(len(scs)), key=lambda i: scs[i])
        out = [None] * len(scs)
        for j, i in enumerate(order):
            a, b = max(0.0, scs[i] - half), min(Ltot, scs[i] + half)
            if j > 0:
                a = max(a, (scs[order[j - 1]] + scs[i]) / 2)
            if j < len(order) - 1:
                b = min(b, (scs[order[j + 1]] + scs[i]) / 2)
            out[i] = (a, b)
        return out

    def mainline_unit(self, cls, h, u):
        """본선 노반 단가(원/m, 용지·궤도시스템 제외) — 정거장 구간 공제용."""
        c = self.c
        br = self._uc("bridge_per_m", u) + c["bridge_height_add_per_m"] * np.clip(h - c["bridge_height_add_from"], 0, None)
        return np.where(cls == B, br, np.where(cls == T, self._uc("tunnel_per_m", u), self._uc("earthwork_base_per_m", u)))

    def station_parts(self, H, u=0.0, L=None):
        """정거장 공사비 구성 (원): 노반, 본선 공제(L: 공제 길이 — 기본 정거장 단가에 포함된 1,050m), 역사 건축, 통신(역).
        지하는 정거장 길이만큼 터널 공제."""
        c, H = self.c, np.asarray(H, float)
        L = c.get("station_deduct_length", 1050.0) if L is None else L
        el, ug = H >= self.station_h, H <= -self.station_h
        g = lambda k: c[k] * (1 - u) + c[k.replace("_each", "_urban_each")] * u
        noban = np.where(el, g("station_elevated_each"), np.where(ug, self._ug_noban(H), g("station_ground_each")))
        deduct = np.where(el, L * self._uc("bridge_per_m", u),
                          np.where(ug, min(self.Lst, L) * self._uc("tunnel_per_m", u), L * self._uc("earthwork_base_per_m", u)))
        bld = np.where(el, c["station_building_elevated"],
                       np.where(ug, c["station_building_underground"], c["station_building_ground"]))
        comm = g("station_comm_each") + 0 * H
        return noban, deduct, bld, comm

    def station_net(self, H, u=0.0, L=None):
        n, d, b, m = self.station_parts(H, u, L)
        return n - d + b + m

    def substation_cost(self, L_m):
        if not self.substation:
            return 0.0
        km = L_m / 1000.0
        for lim, v in SUBSTATION:
            if km < lim:
                return v * 1e6 * self.es
        return SUBSTATION[-1][1] * 1e6 * self.es

    # ---- 단면 (평탄 원지반 가정): 단면적(m²), 비탈 끝까지 편측 수평거리(m)
    def _tab(self, h, x_tab, a_tab):
        """등간격(0.1m) 표 선형보간 — 종단 최적화에서 대량 호출되므로 직접 계산."""
        u = np.clip(np.asarray(h, float), 0, self._Hg[-1] - 1e-9) * 10.0
        i = u.astype(np.int64)
        f = u - i
        x = x_tab[i] * (1 - f) + x_tab[i + 1] * f
        a = a_tab[i] * (1 - f) + a_tab[i + 1] * f
        return x, a

    def section(self, h):
        """h = 계획고 − 지반고. 반환: 쌓기 단면적, 깎기 단면적, 편측 비탈 수평거리."""
        h = np.asarray(h, float)
        fill = np.clip(h, 0, None)
        cut = np.clip(-h, 0, None)
        xf, af = self._tab(fill, self._xf, self._af)
        xc, ac = self._tab(cut, self._xc, self._ac)
        Af = fill * self.Bw + 2 * af
        Ac = cut * self.Bw + 2 * ac
        return Af, Ac, np.where(h >= 0, xf, xc)

    # ---- 단위길이당 비용 (종단 최적화용, 원/m)
    def _earth_unit(self, h):
        c = self.c
        Af, Ac, xs = self.section(h)
        wland = self.Bw + 2 * xs + 2 * self.margin
        return Af * c["fill_per_m3"] + Ac * c["cut_per_m3"] + wland * c["land_per_m2"]

    def unit_cost(self, h, mult=1.0, urb=0.0):
        c = self.c
        h = np.asarray(h, float)
        if not hasattr(self, "_eu"):        # 토공 단가 표 (−300~+300m, 0.1m 간격) — 종단 최적화 속도용
            self._eu = self._earth_unit(np.round(np.arange(-3000, 3001) * 0.1, 1))
        u = (np.clip(h, -300.0, 300.0 - 1e-9) + 300.0) * 10.0
        i = u.astype(np.int64)
        f = u - i
        earth = self._eu[i] * (1 - f) + self._eu[i + 1] * f + self._uc("earthwork_base_per_m", urb)
        bridge = (self._uc("bridge_per_m", urb)
                  + c["bridge_height_add_per_m"] * np.clip(h - c["bridge_height_add_from"], 0, None)
                  + (self.Bw + 2 * self.margin) * c["land_per_m2"])
        is_t = -h >= self.tunnel_depth
        kE, kB, kT = self.bias or (1.0, 1.0, 1.0)
        surf = np.where(h >= self.bridge_height, bridge * kB, earth * kE) * mult
        return np.where(is_t, self._uc("tunnel_per_m", urb) * kT, surf) + self._uc("common_per_m", urb)

    # ---- 구간 분류
    def classify(self, s, h):
        cls = np.where(h >= self.bridge_height, B, np.where(-h >= self.tunnel_depth, T, E)).astype(int)
        for _ in range(6):
            changed = False
            runs = rle(cls)
            for i, (k, a, b) in enumerate(runs):
                if k == E and 0 < i < len(runs) - 1 and runs[i - 1][0] == runs[i + 1][0] != E \
                        and s[b] - s[a] < self.merge_gap:
                    cls[a:b + 1] = runs[i - 1][0]
                    changed = True
            for k, a, b in rle(cls):
                if k != E and run_len(s, a, b) < self.min_len[k]:
                    cls[a:b + 1] = E
                    changed = True
            if not changed:
                break
        return cls

    # ---- 최종 수량·공사비
    def evaluate(self, s, g, z, mult, forced=None, urban=None):
        """forced: 교차부 구조물 [(s0, s1, B|T, 이름)] — 높이 판정·최소연장과 관계없이 그 구간을 교량/터널로."""
        c = self.c
        h = z - g
        cls = self.classify(s, h)
        fmask = np.zeros(len(s), bool)
        for f in (forced or []):
            m = (s >= f[0] - 1e-6) & (s <= f[1] + 1e-6)
            if not m.any():                          # 표본 간격보다 짧은 교차부: 가장 가까운 점
                m[int(np.argmin(np.abs(s - (f[0] + f[1]) / 2)))] = True
            cls[m] = f[2]
            fmask |= m
        w = np.gradient(s)
        u = np.zeros(len(s)) if urban is None else np.asarray(urban, float)
        isE, isB, isT = cls == E, cls == B, cls == T
        fill = np.where(isE, np.clip(h, 0, None), 0)
        cut = np.where(isE, np.clip(-h, 0, None), 0)
        Af, Ac, xs = self.section(np.where(isE, h, 0.0))
        V_cut = float((Ac * w).sum())
        V_fill = float((Af * w).sum())
        surplus = V_cut * self.shrink - V_fill
        V_spoil = max(surplus, 0.0) / self.shrink
        V_borrow = max(-surplus, 0.0)
        wland = np.where(isE, self.Bw + 2 * xs + 2 * self.margin,
                         np.where(isB, self.Bw + 2 * self.margin, 0.0))
        runs = [(k, a, b) for k, a, b in rle(cls) if k != E]
        # 갱구비는 산악 터널(100m 이상)만. 도로 아래 짧은 지하통과(개착 BOX)는 갱구 없음
        n_tunnel = sum(1 for k, a, b in runs if k == T and s[b] - s[a] >= 100.0)
        cost = {
            "토공": float(((Ac * c["cut_per_m3"] + Af * c["fill_per_m3"] + self._uc("earthwork_base_per_m", u))
                          * w * mult * isE).sum())
                    + V_spoil * c["spoil_per_m3"] + V_borrow * c["borrow_per_m3"],
            "교량": float(((self._uc("bridge_per_m", u) + c["bridge_height_add_per_m"]
                          * np.clip(h - c["bridge_height_add_from"], 0, None)) * w * mult * isB).sum()),
            "터널": float((w * isT * self._uc("tunnel_per_m", u)).sum() + n_tunnel * 2 * c["portal_each"]),
            "용지": float((wland * w).sum() * c["land_per_m2"]),
            "궤도·시스템(공통)": float((w * self._uc("common_per_m", u)).sum()),
        }
        if self.substation:
            cost["변전설비"] = self.substation_cost(float(s[-1]))
        structures = []
        nb = nt = 0
        for k, a, b in runs:
            if k == T:
                nt += 1
                name = f"T{nt}"
                hmax = float((-h[a:b + 1]).max())
            else:
                nb += 1
                name = f"B{nb}"
                hmax = float(h[a:b + 1].max())
            reason = ""
            for f in (forced or []):
                if f[2] == k and f[0] <= s[b] + 1e-6 and f[1] >= s[a] - 1e-6 and len(f) > 3:
                    reason = (reason + ", " if reason else "") + f[3]
            structures.append({"name": name, "type": NAMES[k], "s0": float(s[a]), "s1": float(s[b]),
                               "length": float(s[b] - s[a]), "hmax": hmax, "reason": reason})
        q = {
            "연장": float(s[-1]),
            "토공연장": float((w * isE).sum()),
            "교량연장": float((w * isB).sum()),
            "터널연장": float((w * isT).sum()),
            "교량개소": nb, "터널개소": nt,
            "절토량": V_cut, "성토량": V_fill, "사토량": V_spoil, "순성토량": V_borrow,
            "용지면적": float((wland * w).sum()),
            "도시부연장": float((w * u).sum()),
            "최대절토고": float(cut.max()), "최대성토고": float(fill.max()),
        }
        return cls, q, cost, structures


def rle(cls):
    runs, a = [], 0
    for i in range(1, len(cls) + 1):
        if i == len(cls) or cls[i] != cls[a]:
            runs.append((int(cls[a]), a, i - 1))
            a = i
    return runs


def run_len(s, a, b):
    lo = s[a - 1] if a > 0 else s[a]
    hi = s[b + 1] if b + 1 < len(s) else s[b]
    return (s[b] - s[a]) + 0.5 * ((s[a] - lo) + (hi - s[b]))
