"""노선 통과 분석 — 선형이 지형도의 도로·철도·하천·건물을 어디서 지나는지.

- 도로·철도·하천: 선형 중심선이 경계선을 가로지르는 점을 모아 교차 1곳으로 (폭 = 양쪽 경계 사이)
- 건물: 시공기면 폭 안에 건물이 있는 구간
교차부는 평면교차를 하지 않고, 위로(교량) 또는 아래로(터널) 지나도록 종단에서 강제한다.
"""
import math

import numpy as np
from matplotlib.path import Path as MPath
from scipy.spatial import cKDTree

KIND_NAME = {"road": "도로", "rail": "철도", "river": "하천", "building": "건물"}


class Features:
    """지형도 지물을 빠르게 찾도록 미리 정리 (짧은 조각 + KD 트리, 건물은 격자)."""

    def __init__(self, feats, dem, piece=10.0):
        self.lines = {}
        for k in ("road", "rail", "river"):
            segs = []
            for ln in feats.get(k, []):
                a = np.asarray(ln, float)
                for p, q in zip(a[:-1], a[1:]):
                    L = math.hypot(*(q - p))
                    if L < 1e-6:
                        continue
                    n = max(1, int(math.ceil(L / piece)))
                    t = np.linspace(0, 1, n + 1)[:, None]
                    pts = p + (q - p) * t
                    segs.append(np.hstack([pts[:-1], pts[1:]]))
            if segs:
                S = np.vstack(segs)
                self.lines[k] = (S, cKDTree((S[:, :2] + S[:, 2:]) / 2))
        # 건물: DEM 과 같은 범위에 2m 격자로 칠함
        self.bgrid = None
        bl = feats.get("building", [])
        if bl:
            res = 2.0
            x0, y0 = dem.x0, dem.y0
            nx = int(math.ceil(dem.nx * dem.res / res)) + 1
            ny = int(math.ceil(dem.ny * dem.res / res)) + 1
            grid = np.zeros((ny, nx), bool)
            for pg in bl:
                P = np.asarray(pg, float)
                lo, hi = P.min(0), P.max(0)
                c0, c1 = max(0, int((lo[0] - x0) / res)), min(nx - 1, int((hi[0] - x0) / res) + 1)
                r0, r1 = max(0, int((lo[1] - y0) / res)), min(ny - 1, int((hi[1] - y0) / res) + 1)
                if c1 < c0 or r1 < r0:
                    continue
                X, Y = np.meshgrid(x0 + (np.arange(c0, c1 + 1) + 0.5) * res, y0 + (np.arange(r0, r1 + 1) + 0.5) * res)
                inside = MPath(P).contains_points(np.column_stack([X.ravel(), Y.ravel()])).reshape(X.shape)
                grid[r0:r1 + 1, c0:c1 + 1] |= inside
            self.bgrid, self.bres, self.bx0, self.by0 = grid, res, x0, y0

    def building_density(self, xy, radius=100.0, step=10.0):
        """점마다 반경 radius 안 건물 면적비 (0~1) — 도시부/일반부 판정용."""
        if self.bgrid is None:
            return np.zeros(len(xy))
        g, r = self.bgrid, self.bres
        o = np.arange(-radius, radius + 1e-9, step)
        OX, OY = np.meshgrid(o, o)
        keep = OX ** 2 + OY ** 2 <= radius ** 2
        cnt = np.zeros(len(xy))
        for ox, oy in zip(OX[keep], OY[keep]):
            c = ((xy[:, 0] + ox - self.bx0) / r).astype(int)
            rr = ((xy[:, 1] + oy - self.by0) / r).astype(int)
            ok = (c >= 0) & (c < g.shape[1]) & (rr >= 0) & (rr < g.shape[0])
            cnt[ok] += g[rr[ok], c[ok]]
        return cnt / keep.sum()

    def building_at(self, xy, half_w=0.0):
        """점들(xy)이 건물 위인지 (half_w: 선형 좌우 폭 — 중심·좌·우 3점 검사)."""
        if self.bgrid is None:
            return np.zeros(len(xy), bool)
        g, r = self.bgrid, self.bres
        d = np.gradient(xy, axis=0)
        n = np.column_stack([-d[:, 1], d[:, 0]])
        n /= np.maximum(np.linalg.norm(n, axis=1)[:, None], 1e-9)
        hit = np.zeros(len(xy), bool)
        for off in ((0.0, half_w, -half_w) if half_w > 0 else (0.0,)):
            p = xy + n * off
            c = ((p[:, 0] - self.bx0) / r).astype(int)
            rr = ((p[:, 1] - self.by0) / r).astype(int)
            ok = (c >= 0) & (c < g.shape[1]) & (rr >= 0) & (rr < g.shape[0])
            hit[ok] |= g[rr[ok], c[ok]]
        return hit


def _crossings(s, xy, S, tree, rad=12.0):
    """중심선(s, xy) 과 지물 조각 S 의 교차 측점 목록."""
    a, b = xy[:-1], xy[1:]
    mids = (a + b) / 2
    cand = tree.query_ball_point(mids, rad)
    ii = np.repeat(np.arange(len(cand)), [len(c) for c in cand])
    if not len(ii):
        return np.array([])
    jj = np.concatenate([np.asarray(c, int) for c in cand if len(c)])
    p, r = a[ii], b[ii] - a[ii]
    q, u = S[jj, :2], S[jj, 2:] - S[jj, :2]
    den = r[:, 0] * u[:, 1] - r[:, 1] * u[:, 0]
    ok = np.abs(den) > 1e-9
    w = q - p
    t = np.where(ok, (w[:, 0] * u[:, 1] - w[:, 1] * u[:, 0]) / np.where(ok, den, 1), -1)
    v = np.where(ok, (w[:, 0] * r[:, 1] - w[:, 1] * r[:, 0]) / np.where(ok, den, 1), -1)
    m = ok & (t >= 0) & (t <= 1) & (v >= 0) & (v <= 1)
    return np.unique(np.round(s[ii[m]] + t[m] * (s[ii[m] + 1] - s[ii[m]]), 2))


def analyze(al, feats, dem, Bw, gap=30.0, min_w=6.0, ds=4.0, bgap=20.0):
    """선형 al 의 통과 분석 → [{'kind','s0','s1','sc','width','zr'}] (측점 순)."""
    L = al.length
    s = np.linspace(0, L, max(3, int(math.ceil(L / ds)) + 1))
    xy = al.xy_at(s)
    out = []
    for k, (S, tree) in feats.lines.items():
        sc = _crossings(s, xy, S, tree)
        if not len(sc):
            continue
        groups = [[sc[0]]]
        for v in sc[1:]:
            if v - groups[-1][-1] <= gap:
                groups[-1].append(v)
            else:
                groups.append([v])
        for g in groups:
            s0, s1 = float(g[0]), float(g[-1])
            if s1 - s0 < min_w:
                c = (s0 + s1) / 2
                s0, s1 = c - min_w / 2, c + min_w / 2
            c = (s0 + s1) / 2
            p = al.xy_at([c])[0]
            out.append({"kind": k, "s0": max(0.0, s0), "s1": min(L, s1), "sc": c, "width": s1 - s0,
                        "zr": float(dem.sample(np.array([p[0]]), np.array([p[1]]))[0])})
    # 건물 구간 (bgap 이내로 떨어진 건물은 한 구간으로)
    hb = feats.building_at(xy, Bw / 2)
    runs, i = [], 0
    while i < len(hb):
        if hb[i]:
            j = i
            while j + 1 < len(hb) and hb[j + 1]:
                j += 1
            a, b = float(s[i]) - ds / 2, float(s[j]) + ds / 2
            if runs and a - runs[-1][1] <= bgap:
                runs[-1][1] = b
            else:
                runs.append([a, b])
            i = j + 1
        else:
            i += 1
    for a, b in runs:
        a, b = max(0.0, a), min(L, b)
        out.append({"kind": "building", "s0": a, "s1": b, "sc": (a + b) / 2, "width": b - a, "zr": None})
    return sorted(out, key=lambda c: c["s0"])


def describe(cr):
    from .fmt import sta
    k = KIND_NAME[cr["kind"]]
    if cr["kind"] == "building":
        return f"{k} 구간 {sta(cr['s0'], dec=0)}~{sta(cr['s1'], dec=0)} ({cr['width']:.0f}m)"
    return f"{k} {sta(cr['sc'], dec=0)} (폭 {cr['width']:.0f}m, 지반 EL.{cr['zr']:.1f})"
