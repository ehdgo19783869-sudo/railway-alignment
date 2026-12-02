"""3단계: 종단선형 — 동적계획법(DP)으로 구배선 최적화 + VIP 정리 + 종곡선."""
import math

import numpy as np


class Profile:
    def __init__(self, ks, zs, crit, feasible=True):
        self.ks = np.asarray(ks, float)
        self.zs = np.asarray(zs, float)
        self.feasible = feasible
        self.gr = np.diff(self.zs) / np.diff(self.ks)
        n = len(self.ks)
        vcl = np.zeros(n)
        for i in range(1, n - 1):
            dg = self.gr[i] - self.gr[i - 1]
            if abs(dg) * 1000 >= crit.vc_threshold:
                vcl[i] = crit.rv * abs(dg)
        for _ in range(3):
            for i in range(n - 1):
                seg = self.ks[i + 1] - self.ks[i]
                need = vcl[i] / 2 + vcl[i + 1] / 2
                if need > seg * 0.98:
                    f = seg * 0.98 / need
                    vcl[i] *= f
                    vcl[i + 1] *= f
        self.vcl = vcl

    def z_at(self, s):
        s = np.asarray(s, float)
        z = np.interp(s, self.ks, self.zs)
        for i in np.nonzero(self.vcl > 0)[0]:
            Lv = self.vcl[i]
            b0 = self.ks[i] - Lv / 2
            m = (s > b0) & (s < self.ks[i] + Lv / 2)
            x = s[m] - b0
            g1, g2 = self.gr[i - 1], self.gr[i]
            z[m] = self.zs[i] - g1 * Lv / 2 + g1 * x + (g2 - g1) * x ** 2 / (2 * Lv)
        return z


def _merge_vips(ks, zs, thr, ok=None):
    """구배차가 thr 미만인 VIP 제거. ok(a, b, za, zb) 가 False 인 병합(기준 위반)은 하지 않음."""
    ks, zs = list(ks), list(zs)
    while len(ks) > 2:
        gr = np.diff(zs) / np.diff(ks)
        dg = np.abs(np.diff(gr))
        done = False
        for i in np.argsort(dg):
            if dg[i] >= thr:
                break
            if ok is None or ok(ks[i], ks[i + 2], zs[i], zs[i + 2], gr[i], gr[i + 1]):
                del ks[i + 1]
                del zs[i + 1]
                done = True
                break
        if not done:
            break
    return ks, zs


PEN_ZONE = 1e9      # 정거장 구간 기울기 초과 (원/m) — 사실상 금지
PEN_TUNNEL = 2e7    # 터널 내 최소 기울기 미달 (원/m) — 강하게 회피
PEN_CROSS = 1e11    # 도로·철도·하천 평면교차 (교차부 계획고가 금지 범위) — 사실상 금지
CROSS_PAD = 0.0     # 금지 범위 여유(m). 최종 판정은 종곡선을 넣은 실제 계획고로 다시 확인


def _place_knots(Ltot, K, lseg, avoid, fixed=None):
    """균등 배치한 기울기 변경점을 완화곡선 구간(avoid) 밖으로 옮김 (최소 간격 lseg 유지)."""
    knots = np.linspace(0, Ltot, K + 1)
    if (not avoid and not fixed) or K < 2:
        return knots
    iv = sorted((max(0.0, a), min(Ltot, b)) for a, b in (avoid or []) if b > 0 and a < Ltot)
    # 정거장 구간: 양 끝에 반드시 VIP (구간 길이는 최소 lseg 이상으로 넓혀 가운데 정렬)
    fx = []
    for a, b in sorted(fixed or []):
        if b - a < lseg:
            c = (a + b) / 2
            a, b = c - lseg / 2, c + lseg / 2
        # 고정 VIP 가 완화곡선 안이면 정거장 바깥쪽(원곡선 쪽)으로 밀어냄 (KR C-02030 2.3.2(6))
        for _ in range(5):
            a2 = min([x for x, y in iv if x < a < y], default=a)
            b2 = max([y for x, y in iv if x < b < y], default=b)
            if (a2, b2) == (a, b):
                break
            a, b = a2, b2
        a, b = max(0.0, a), min(Ltot, b)
        if a < lseg:
            a = 0.0
        if Ltot - b < lseg:
            b = Ltot
        if b - a < lseg:                       # 시·종점에 붙어 잘린 경우에도 최소 구배길이 확보
            if a == 0.0:
                b = min(Ltot, lseg)
            else:
                a = max(0.0, b - lseg)
        if fx and a < fx[-1][1] + lseg:
            fx[-1] = (fx[-1][0], max(fx[-1][1], b))
        else:
            fx.append((a, b))

    def fill(p0, p1):
        """p0~p1 사이를 lseg 이상 간격으로 채움 (완화곡선 구간은 건너뜀)."""
        out, k = [], p0
        while True:
            k = (out[-1] if out else p0) + lseg
            moved = True
            while moved:
                moved = False
                for a, b in iv:
                    if a < k < b:
                        k, moved = b, True
            if p1 - k < lseg - 1e-6:
                break
            out.append(k)
        return out

    out, p = [0.0], 0.0
    for a, b in fx:
        if a > p:
            out += fill(p, a)
            out.append(a)
        if b > a:
            out.append(b)
        p = b
    if p < Ltot:
        out += fill(p, Ltot)
        out.append(Ltot)
    out = sorted(set(round(x, 6) for x in out))
    return np.asarray(out) if len(out) >= 2 else knots


def station_pad(crit, zone_grade):
    """정거장 구간 양옆 여유 = 이웃 종곡선 반길이 (구배차 최대 = 최급구배 + 정거장 기울기).
    이 여유까지를 '정거장 평탄구간'으로 보고 터널 최소기울기 판정에서 제외 (engine·verify 공통)."""
    Gm = crit.max_grade / 1000.0
    zg = (zone_grade if zone_grade is not None else 1e9) / 1000.0
    return 0.5 * crit.rv * (Gm + min(zg, Gm))


def _overlap(a, b, zones):
    return sum(max(0.0, min(b, y) - max(a, x)) for x, y in zones)


def optimize_profile(s, g, mult, z0, z1, crit, cm, lseg, dz, ds, zones=None, zone_grade=None,
                     knot_avoid=None, tunnel_min=0.0, crossings=None, stations=None, urban=None):
    """zones: 정거장 구간 [(s0,s1)] — 기울기 ≤ zone_grade(‰).  knot_avoid: 완화곡선 구간 — VIP 두지 않음.
    tunnel_min: 터널(깎기 ≥ 터널 판정 깊이) 구간 최소 기울기(‰).
    crossings: 교차부 [(측점, 지물 지반고, 금지 하한 lo, 금지 상한 hi, 폭)] — 계획고−지반고 가 (lo, hi) 이면 안 됨
      (위로 지나면 교량, 아래로 지나면 터널: 평면교차 금지)."""
    Ltot = float(s[-1])
    lseg = max(lseg, crit.min_grade_length)
    K = max(1, int(math.floor(Ltot / lseg + 1e-9)))      # 구배 구간 ≥ 최소길이 (내림)
    Gm = crit.max_grade / 1000.0
    zg = (zone_grade if zone_grade is not None else 1e9) / 1000.0
    # 정거장 구간 양옆에 이웃 종곡선 반길이만큼 여유 → 그 끝에 VIP 고정 (종곡선이 정거장에 들어오지 않게)
    zpad = station_pad(crit, zone_grade) if zones else 0.0
    zones = [(max(0.0, a - zpad), min(Ltot, b + zpad)) for a, b in (zones or [])]
    knots = _place_knots(Ltot, K, lseg, knot_avoid, zones)
    K = len(knots) - 1
    tmin = (tunnel_min or 0.0) / 1000.0
    gc = cm.c["grade_cost_per_m_permil"]
    # 탐색 표고 범위: 지반 + 시·종점 계획고를 모두 포함 (계획고를 지반과 크게 다르게 지정해도 안전)
    free0, free1 = z0 is None, z1 is None          # 계획고 '자유': 최적화가 정함
    if free0:
        z0 = float(g[0])
    zref1 = float(g[-1]) if free1 else z1
    lo = min(float(g.min()), z0, zref1) - 2 * cm.tunnel_depth - 20
    hi = max(float(g.max()), z0, zref1) + 2 * cm.bridge_height + 20
    n_lo = int(math.ceil((z0 - lo) / dz))
    n_hi = int(math.ceil((hi - z0) / dz))
    levels = z0 + dz * np.arange(-n_lo, n_hi + 1)
    M = len(levels)
    cost = np.full(M, np.inf)
    if free0:
        cost[:] = 0.0
    else:
        cost[n_lo] = 0.0
    back = np.full((K, M), -1, np.int32)
    for k in range(K):
        a, b = knots[k], knots[k + 1]
        Lk = b - a
        nseg = max(2, int(math.ceil(Lk / ds)))
        ss = np.linspace(a, b, nseg + 1)
        gg = np.interp(ss, s, g)
        mm = np.interp(ss, s, mult)
        uu = np.interp(ss, s, urban) if urban is not None else np.zeros(len(ss))
        wts = np.full(nseg + 1, Lk / nseg)
        wts[0] *= 0.5
        wts[-1] *= 0.5
        t = (ss - a) / Lk
        w = int(math.floor(Gm * Lk / dz + 1e-9))
        offs = np.arange(-w, w + 1)
        ai = np.nonzero(np.isfinite(cost))[0]
        H = levels[ai][:, None, None] + (offs * dz)[None, :, None] * t[None, None, :] - gg[None, None, :]
        C = (cm.unit_cost(H, mm[None, None, :], uu[None, None, :]) * wts).sum(-1)
        grade = np.abs(offs * dz / Lk)
        C += gc * (grade * 1000)[None, :] * Lk
        ov = _overlap(a, b, zones)
        if ov > 0:
            C += (PEN_ZONE * ov * (grade > zg + 1e-9))[None, :]
        for st_ in (stations or []):                   # 정거장 형식별 공사비 (지상·고가·지하, 예타 단가)
            sc, zgs = st_[0], st_[1]
            us = st_[2] if len(st_) > 2 else 0.0
            Ls_ = st_[3] if len(st_) > 3 else None
            if a <= sc < b or (k == K - 1 and sc == b):
                tc = (sc - a) / Lk
                Hs = levels[ai][:, None] + (offs * dz)[None, :] * tc - zgs
                C += cm.station_net(Hs, us, Ls_)
        for sc, zr, lo, hi, wcr in (crossings or []):
            if a <= sc < b or (k == K - 1 and sc == b):
                tc = (sc - a) / Lk
                Hc = levels[ai][:, None] + (offs * dz)[None, :] * tc - zr
                bad = (Hc > lo - CROSS_PAD) & (Hc < hi + CROSS_PAD)
                # 교차 구조물 비용: 위(교량) / 아래(터널)
                C += PEN_CROSS * bad + np.where(Hc >= 0, cm.c["bridge_per_m"], cm.c["tunnel_per_m"]) * wcr
        if tmin > 0 and ov <= 0:
            # 정거장 구간에 걸친 구배(정거장 평탄구간)는 제외 (지하정거장은 KR C-13010 7.3 에 따라 2‰)
            tl = ((H <= -cm.tunnel_depth) * wts).sum(-1)
            C += PEN_TUNNEL * tl * (grade < tmin - 1e-9)[None, :]
        tot = cost[ai][:, None] + C
        dst = ai[:, None] + offs[None, :]
        ok = (dst >= 0) & (dst < M)
        d, v = dst[ok], tot[ok]
        src = np.broadcast_to(ai[:, None], dst.shape)[ok]
        new = np.full(M, np.inf)
        np.minimum.at(new, d, v)
        hit = v <= new[d]
        arg = np.full(M, -1, np.int32)
        arg[d[hit]] = src[hit]
        cost, back[k] = new, arg
    if free1:
        j_end = int(np.argmin(cost))
        z1 = float(levels[j_end])
    else:
        j_end = int(np.clip(round((z1 - levels[0]) / dz), 0, M - 1))
    feasible = bool(np.isfinite(cost[j_end]))
    if not feasible:
        fin = np.nonzero(np.isfinite(cost))[0]
        j_end = int(fin[np.argmin(np.abs(fin - j_end))])
    idx = np.zeros(K + 1, int)
    idx[K] = j_end
    for k in range(K - 1, -1, -1):
        idx[k] = back[k][idx[k + 1]]
    zk = levels[idx].astype(float)
    if not free0:
        zk[0] = z0
    if feasible:
        g_end = abs(z1 - zk[-2]) / (knots[-1] - knots[-2])
        # 종점 계획고를 격자값에서 정확한 값으로 맞출 때, 정거장 구간 기울기 기준을 넘게 되면 맞추지 않음 (차이 ≤ dz/2)
        in_zone = _overlap(knots[-2], knots[-1], zones) > 0
        if g_end <= Gm and not (in_zone and g_end > zg + 1e-9):
            zk[-1] = z1
    def low_tunnel(ss, zz, gg):
        """기울기 < tmin 인 터널 길이."""
        tun = zz - np.interp(ss, s, g) <= -cm.tunnel_depth
        return float((tun & (np.abs(gg) < tmin - 1e-9)).sum()) * (ss[1] - ss[0])

    def ok(a, b, za, zb, g1, g2):
        gn = (zb - za) / (b - a)
        for sc, zr, lo, hi, _ in (crossings or []):          # 병합 후에도 교차부 평면교차 금지
            if a <= sc <= b:
                Hc = za + gn * (sc - a) - zr
                if lo - CROSS_PAD < Hc < hi + CROSS_PAD:
                    return False
        if _overlap(a, b, zones) > 0:          # 정거장 평탄구간: 정거장 기울기만 확인
            return abs(gn) <= zg + 1e-9
        if tmin > 0:
            ss = np.linspace(a, b, max(3, int((b - a) / ds) + 1))
            # 병합 전: a→(가운데 VIP)→b 두 구배, 가운데 VIP 위치는 두 구배선의 교점
            km = (zb - za - g2 * (b - a)) / (g1 - g2) if abs(g1 - g2) > 1e-12 else (b - a) / 2
            before_z = np.where(ss - a <= km, za + g1 * (ss - a), zb - g2 * (b - ss))
            before_g = np.where(ss - a <= km, g1, g2)
            after_z = za + gn * (ss - a)
            if low_tunnel(ss, after_z, np.full(len(ss), gn)) > low_tunnel(ss, before_z, before_g) + ds:
                return False
        return True

    ks, zs = _merge_vips(knots, zk, crit.vip_merge_grade / 1000.0, ok)
    return Profile(ks, zs, crit, feasible)
