"""공사비 모델: 토공(절·성토, 사토·순성토), 교량, 터널, 용지, 공통(궤도·시스템)."""
import numpy as np

E, B, T = 0, 1, 2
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
        self.c = {k: float(v) for k, v in c.items()}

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
        return Af * c["fill_per_m3"] + Ac * c["cut_per_m3"] + c["earthwork_base_per_m"] + wland * c["land_per_m2"]

    def unit_cost(self, h, mult=1.0):
        c = self.c
        h = np.asarray(h, float)
        if not hasattr(self, "_eu"):        # 토공 단가 표 (−300~+300m, 0.1m 간격) — 종단 최적화 속도용
            self._eu = self._earth_unit(np.round(np.arange(-3000, 3001) * 0.1, 1))
        u = (np.clip(h, -300.0, 300.0 - 1e-9) + 300.0) * 10.0
        i = u.astype(np.int64)
        f = u - i
        earth = self._eu[i] * (1 - f) + self._eu[i + 1] * f
        bridge = (c["bridge_per_m"] + c["bridge_height_add_per_m"] * np.clip(h - c["bridge_height_add_from"], 0, None)
                  + (self.Bw + 2 * self.margin) * c["land_per_m2"])
        is_t = -h >= self.tunnel_depth
        surf = np.where(h >= self.bridge_height, bridge, earth) * mult
        return np.where(is_t, c["tunnel_per_m"], surf) + c["common_per_m"]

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
    def evaluate(self, s, g, z, mult, forced=None):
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
            "토공": float(((Ac * c["cut_per_m3"] + Af * c["fill_per_m3"] + c["earthwork_base_per_m"]) * w * mult * isE).sum())
                    + V_spoil * c["spoil_per_m3"] + V_borrow * c["borrow_per_m3"],
            "교량": float(((c["bridge_per_m"] + c["bridge_height_add_per_m"]
                          * np.clip(h - c["bridge_height_add_from"], 0, None)) * w * mult * isB).sum()),
            "터널": float((w * isT).sum() * c["tunnel_per_m"] + n_tunnel * 2 * c["portal_each"]),
            "용지": float((wland * w).sum() * c["land_per_m2"]),
            "궤도·시스템(공통)": float(s[-1] * c["common_per_m"]),
        }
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
