"""2단계: 평면선형 — IP 추출, 원곡선+완화곡선(클로소이드) 배치, 기준 검토."""
import math

import numpy as np
from scipy.special import fresnel


class InfeasibleAlignment(Exception):
    pass


_DEBUG = False


def _unit(v):
    n = math.hypot(v[0], v[1])
    return v / n, n


def _left(u):
    return np.array([-u[1], u[0]])


def clothoid_xy(l, R, L):
    """완화곡선(클로소이드) 시점 기준 국부좌표 (x: 접선방향, y: 곡선 안쪽).
    프레넬 적분으로 정확히 계산 (급곡선·대교각에서도 오차 없음)."""
    l = np.asarray(l, float)
    k = math.sqrt(math.pi * R * L)          # A·√π  (A² = R·L)
    S, C = fresnel(l / k)
    return k * C, k * S


def dp_simplify(pts, tol):
    pts = np.asarray(pts, float)
    n = len(pts)
    keep = np.zeros(n, bool)
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        p0, d = pts[a], pts[b] - pts[a]
        L = math.hypot(*d)
        seg = pts[a + 1:b]
        if L == 0:
            dist = np.hypot(*(seg - p0).T)
        else:
            dist = np.abs(d[0] * (seg[:, 1] - p0[1]) - d[1] * (seg[:, 0] - p0[0])) / L
        i = int(np.argmax(dist))
        if dist[i] > tol:
            k = a + 1 + i
            keep[k] = True
            stack += [(a, k), (k, b)]
    return pts[keep]


class Curve:
    def __init__(self, P0, P1, P2, R, crit):
        u_in, _ = _unit(P1 - P0)
        u_out, _ = _unit(P2 - P1)
        I = math.atan2(u_in[0] * u_out[1] - u_in[1] * u_out[0], float(u_in @ u_out))
        Ia = abs(I)
        self.IP, self.I, self.R = P1, I, R
        self.s = 1.0 if I > 0 else -1.0       # +1 좌곡선, -1 우곡선
        self.u_in, self.u_out = u_in, u_out
        L = crit.transition_length(R)
        tau = L / (2 * R) if L > 0 else 0.0
        if L > 0 and 2 * tau > Ia:
            L, tau = Ia * R, Ia / 2
        if L > 0:
            xs, ys = clothoid_xy(L, R, L)
            Xm = float(xs) - R * math.sin(tau)
            dR = float(ys) - R * (1 - math.cos(tau))
        else:
            Xm = dR = 0.0
        self.L, self.tau, self.Xm, self.dR = L, tau, Xm, dR
        self.TL = (R + dR) * math.tan(Ia / 2) + Xm
        self.E = (R + dR) / math.cos(Ia / 2) - R
        self.arc_len = R * (Ia - 2 * tau)
        self.CL = 2 * L + self.arc_len
        self.cant = crit.cant(R)


def _intersect(a0, a1, b0, b1):
    """직선 a0→a1 연장과 b0→b1 연장의 교점 (양쪽 모두 전방일 때만)."""
    da, db = a1 - a0, b1 - b0
    den = da[0] * db[1] - da[1] * db[0]
    if abs(den) < 1e-12:
        return None
    w = b0 - a0
    ta = (w[0] * db[1] - w[1] * db[0]) / den
    tb = (w[0] * da[1] - w[1] * da[0]) / den
    if ta <= 1.0 or tb <= 1.0:
        return None
    X = a0 + ta * da
    if math.hypot(*(X - (a1 + b1) / 2)) > 3 * math.hypot(*(a1 - b1)):
        return None
    return X


def _split_locked(P, crit, locked, e_lock, Ls, mode, a_max=800.0):
    """고정점(정거장)에서 꺾이는 각이 커서 곡선이 e_lock 밖으로 지나게 되면,
    고정점을 지나는 직선 위의 IP 2개(A·B)로 바꿔 정거장이 직선 구간에 놓이게 한다.
    mode: 직선 방향 — 'bisector'(앞뒤 방향의 이등분) / 'in'(들어오는 방향) / 'out'(나가는 방향)."""
    out, tags = [P[0]], [None]
    m_idx = 0
    for i in range(1, len(P) - 1):
        p = P[i]
        if not any(math.hypot(*(p - q)) < 1.0 for q in locked):
            out.append(p)
            tags.append(None)
            continue
        mode_i = mode[m_idx] if isinstance(mode, (list, tuple)) else mode
        m_idx += 1
        c = Curve(P[i - 1], p, P[i + 1], crit.r_list[-1], crit)
        L1, L2 = math.hypot(*(p - P[i - 1])), math.hypot(*(P[i + 1] - p))
        a = min(0.3 * min(L1, L2), a_max)
        if c.E <= e_lock or a < Ls / 2 + 1.0:
            out.append(p)
            tags.append("lock")
            continue
        u = {"in": c.u_in, "out": c.u_out}.get(mode_i)
        if u is None:
            u, _ = _unit(c.u_in + c.u_out)
        a = max(a, Ls / 2 + 1.0)
        out += [p - a * u, p + a * u]
        tags += [("A", p), ("B", p)]
    out.append(P[-1])
    tags.append(None)
    return out, tags


def fit_alignment(points, crit, e_max=None, max_iter=300, locked=None, e_lock=25.0, station_straight=0.0,
                  split=True):
    """IP 목록에 곡선을 배치. 접선길이가 안 맞으면 반경 축소 → IP 병합/삭제.
    locked: 고정점(정거장·경유점). 삭제·병합하지 않는다.
      - 꺾임이 작으면 그 점을 IP로 두고 곡선이 e_lock 이내로 지나게 반경 선택
      - 꺾임이 크면 그 점을 지나는 직선(앞뒤 IP 2개)으로 바꿔 정거장이 직선 위에 놓이게 함
        (정거장 중심 앞뒤로 station_straight/2 씩 직선 확보)"""
    P0 = [np.asarray(p, float) for p in points]
    locked = [np.asarray(p, float) for p in (locked or [])]
    Ls = max(float(station_straight or 0.0), crit.straight_min)
    is_lk = [0 < i < len(P0) - 1 and any(math.hypot(*(p - q)) < 1.0 for q in locked) for i, p in enumerate(P0)]
    li = [i for i, f in enumerate(is_lk) if f]
    if li and split:
        # 정거장 직선 방향 후보: ① 모두 이등분 ② 이웃 정거장끼리는 서로 잇는 방향(두 역 사이를 한 직선으로)
        # ③ ②에서 한 역씩 방향을 바꿔 보는 좌표탐색
        chain = ["out" if is_lk[i + 1] else ("in" if is_lk[i - 1] else "bisector") for i in li]
        tried, queue = set(), [["bisector"] * len(li), chain]
        for j in range(len(li)):
            for alt in ("bisector", "in", "out"):
                if alt != chain[j]:
                    queue.append(chain[:j] + [alt] + chain[j + 1:])
        for modes in queue:
            if tuple(modes) in tried:
                continue
            tried.add(tuple(modes))
            P, tags = _split_locked(P0, crit, locked, e_lock, Ls, modes)
            if not any(isinstance(t, tuple) for t in tags):
                break
            try:
                return _fit(P, tags, crit, e_max, max_iter, e_lock, Ls)
            except InfeasibleAlignment:
                pass
    tags = [None] + ["lock" if f else None for f in is_lk[1:-1]] + [None]
    return _fit(P0, tags, crit, e_max, max_iter, e_lock, Ls)


def _fit(P, tags, crit, e_max, max_iter, e_lock, Ls=0.0):
    P, tags = list(P), list(tags)
    radii = crit.r_list
    min_defl = math.radians(crit.min_deflection_deg)
    Ls = max(Ls, crit.straight_min)
    n_adj = {}

    def drop(i):
        del P[i]
        del tags[i]

    for _ in range(max_iter):
        # 너무 가까운 점 제거
        i = 1
        while i < len(P) - 1:
            if (math.hypot(*(P[i] - P[i - 1])) < 1.0 or math.hypot(*(P[i + 1] - P[i])) < 1.0) and tags[i] is None:
                drop(i)
            else:
                i += 1
        n = len(P)
        if n <= 2:
            return Alignment(P, [], crit, ctrl_pts=_ctrl(P, tags))
        lk = [0 < i < n - 1 and tags[i] is not None for i in range(n)]
        pair = [isinstance(tags[k], tuple) and tags[k][0] == "A" and k + 1 < n and isinstance(tags[k + 1], tuple)
                and tags[k + 1][0] == "B" for k in range(n)]
        curves = [None] * n
        Ridx = [0] * n
        defl = []
        for i in range(1, n - 1):
            c = Curve(P[i - 1], P[i], P[i + 1], radii[-1], crit)
            defl.append((abs(c.I), i))
        # 꺾임이 거의 없는 IP 제거. 정거장 직선의 보조 IP(A·B)도 꺾임이 없으면 지우고 짝은 고정점으로 남김
        tiny = [d for d in defl if d[0] < min_defl and
                (not lk[d[1]] or (isinstance(tags[d[1]], tuple) and tags[d[1]][0] in "AB"))]
        hair = [d for d in defl if d[0] > math.radians(150)]
        if tiny:
            i = min(tiny)[1]
            t = tags[i]
            if isinstance(t, tuple) and t[0] in "AB":
                j = i + 1 if t[0] == "A" else i - 1
                tags[j] = ("K", t[1])
            drop(i)
            continue
        if hair:
            cand = [i for _, i in hair if not lk[i]] or \
                   [j for _, i in hair for j in (i - 1, i + 1) if 0 < j < n - 1 and not lk[j]]
            if not cand:
                raise InfeasibleAlignment("고정점 부근 급회전")
            drop(cand[0])
            continue
        for i in range(1, n - 1):
            lim = e_lock if tags[i] == "lock" else e_max
            for j in range(len(radii) - 1, -1, -1):
                c = Curve(P[i - 1], P[i], P[i + 1], radii[j], crit)
                if lim is None or c.E <= lim or j == 0:
                    break
            curves[i], Ridx[i] = c, j
        bad = None
        for k in range(n - 1):
            D = math.hypot(*(P[k + 1] - P[k]))
            while True:
                ta = curves[k].TL if 0 < k else 0.0
                tb = curves[k + 1].TL if k + 1 < n - 1 else 0.0
                gap = crit.straight_min if (0 < k and k + 1 < n - 1) else 0.0
                # 정거장 직선(A-B): 정거장 앞뒤로 각각 직선 Ls/2 이상 확보
                need = (2 * max(ta, tb) + Ls) if pair[k] else (ta + tb + gap)
                for idx, tl in ((k, ta), (k + 1, tb)):      # 짝 IP가 지워진 정거장(K): 정거장 쪽 직선 확보
                    t = tags[idx]
                    if isinstance(t, tuple) and t[0] == "K":
                        S = np.asarray(t[1], float)
                        dS0, dS1 = math.hypot(*(S - P[k])), math.hypot(*(P[k + 1] - S))
                        if abs(dS0 + dS1 - D) < 1.0 and tl + Ls / 2 > math.hypot(*(S - P[idx])):
                            need = math.inf
                if need <= D:
                    break
                cand = [i for i in (k, k + 1) if 0 < i < n - 1 and Ridx[i] > 0]
                if not cand:
                    bad = k
                    break
                i = max(cand, key=lambda i: curves[i].TL)
                Ridx[i] -= 1
                curves[i] = Curve(P[i - 1], P[i], P[i + 1], radii[Ridx[i]], crit)
            if bad is not None:
                break
        if bad is None:
            return Alignment(P, curves[1:-1], crit, ctrl_pts=_ctrl(P, tags))
        k = bad
        if _DEBUG:
            print("bad", k, [t if not isinstance(t, tuple) else t[0] for t in tags],
                  [round(math.hypot(*(P[i + 1] - P[i]))) for i in range(n - 1)],
                  [None] + [round(c.TL) for c in curves[1:-1]], [None] + [round(math.degrees(c.I), 1) for c in curves[1:-1]])
        both = [i for i in (k, k + 1) if 0 < i < n - 1]
        free = [i for i in both if not lk[i]]
        if True:
            # (일반 IP를 지우기 전에 먼저) 정거장 직선의 앞뒤 IP 위치를 실제 접선길이에 맞춰 조정 (정거장 직선 ↔ 이웃 구간 길이 배분)
            moved = False
            for j in (k - 1, k, k + 1):
                if not (0 < j < n - 2 and pair[j]):
                    continue
                S = np.asarray(tags[j][1], float)
                key = (round(float(S[0]), 3), round(float(S[1]), 3))
                if n_adj.get(key, 0) >= 12:
                    continue
                u, _ = _unit(P[j + 1] - P[j])
                a_cur = math.hypot(*(P[j] - S))
                a_new = max(curves[j].TL, curves[j + 1].TL) + Ls / 2 + 1.0
                room = min(math.hypot(*(S - P[j - 1])), math.hypot(*(P[j + 2] - S))) * 0.95
                a_new = min(a_new, room)
                if abs(a_new - a_cur) > 1.0 and a_new > Ls / 2:
                    P[j], P[j + 1] = S - a_new * u, S + a_new * u
                    n_adj[key] = n_adj.get(key, 0) + 1
                    moved = True
            for j in (k - 1, k, k + 1, k + 2):           # 짝 없는 정거장 IP(K): 정거장에서 멀어지는 방향으로 조정
                if not (0 < j < n - 1 and isinstance(tags[j], tuple) and tags[j][0] == "K"):
                    continue
                S = np.asarray(tags[j][1], float)
                key = ("K", round(float(S[0]), 3), round(float(S[1]), 3))
                if n_adj.get(key, 0) >= 12:
                    continue
                v, a_cur = _unit(P[j] - S)
                # 정거장이 j 의 앞쪽(j-1 ~ j) 또는 뒤쪽(j ~ j+1) 중 어느 구간에 있는지
                other = P[j + 1] if abs(math.hypot(*(S - P[j - 1])) + a_cur - math.hypot(*(P[j] - P[j - 1]))) < 1.0 else P[j - 1]
                a_new = min(curves[j].TL + Ls / 2 + 1.0, a_cur + math.hypot(*(other - P[j])) * 0.9)
                if a_new > a_cur + 1.0:
                    P[j] = S + a_new * v
                    n_adj[key] = n_adj.get(key, 0) + 1
                    moved = True
            if moved:
                continue
        if len(free) == 2:
            X = _intersect(P[k - 1], P[k], P[k + 2], P[k + 1])
            if X is not None:
                P[k:k + 2] = [X]
                tags[k:k + 2] = [None]
            else:
                drop(min(free, key=lambda i: abs(curves[i].I)))
        elif free:
            drop(free[0])
        else:
            near = [i for i in (k - 1, k + 2) if 0 < i < n - 1 and not lk[i]]
            if not near:
                raise InfeasibleAlignment("고정점 사이 거리가 곡선 배치에 부족")
            drop(min(near, key=lambda i: abs(curves[i].I)))
    raise InfeasibleAlignment("평면선형 구성 실패")


def _ctrl(P, tags):
    """최적화용 제어점: 정거장 직선(A·B)은 다시 정거장 1점으로 되돌린다."""
    out = []
    for p, t in zip(P, tags):
        if isinstance(t, tuple):
            if t[0] in "AK":
                out.append(np.asarray(t[1], float))
        else:
            out.append(p)
    return np.array(out, float)


class Alignment:
    def __init__(self, P, curves, crit, ctrl_pts=None):
        self.ips = np.array(P, float)
        self.ctrl_pts = self.ips if ctrl_pts is None else np.asarray(ctrl_pts, float)
        self.curves = curves
        self.crit = crit
        self._build()

    def _build(self):
        els, s = [], 0.0
        cur = self.ips[0]
        for c in self.curves:
            TS = c.IP - c.TL * c.u_in
            ST = c.IP + c.TL * c.u_out
            n_in, n_out = _left(c.u_in) * c.s, _left(c.u_out) * c.s
            Lt = math.hypot(*(TS - cur))
            if Lt > 1e-6:
                els.append(("line", s, Lt, cur, c.u_in))
                s += Lt
            c.sta_TS = s
            if c.L > 0:
                els.append(("spi", s, c.L, TS, c.u_in, n_in, c.R, c.L))
                s += c.L
                xs, ys = clothoid_xy(c.L, c.R, c.L)
                SC = TS + float(xs) * c.u_in + float(ys) * n_in
            else:
                SC = TS
            c.sta_SC = s
            center = TS + c.Xm * c.u_in + (c.R + c.dR) * n_in
            a0 = math.atan2(SC[1] - center[1], SC[0] - center[0])
            if c.arc_len > 1e-6:
                els.append(("arc", s, c.arc_len, center, c.R, a0, c.s))
                s += c.arc_len
            c.sta_CS = s
            if c.L > 0:
                els.append(("spo", s, c.L, ST, c.u_out, n_out, c.R, c.L))
                s += c.L
            c.sta_ST = s
            c.TS, c.SC, c.ST, c.center, c.a0 = TS, SC, ST, center, a0
            c.sta_IP = c.sta_TS + c.TL
            cur = ST
        Lt = math.hypot(*(self.ips[-1] - cur))
        u = (self.ips[-1] - cur) / Lt if Lt > 0 else np.array([1.0, 0.0])
        els.append(("line", s, Lt, cur, u))
        s += Lt
        self.elements = els
        self.length = s
        self._starts = np.array([e[1] for e in els])

    def xy_at(self, s):
        s = np.atleast_1d(np.asarray(s, float))
        out = np.zeros((len(s), 2))
        k = np.clip(np.searchsorted(self._starts, s, side="right") - 1, 0, len(self.elements) - 1)
        for ei in np.unique(k):
            m = k == ei
            e = self.elements[ei]
            t = np.clip(s[m] - e[1], 0, e[2])
            if e[0] == "line":
                out[m] = e[3] + t[:, None] * e[4]
            elif e[0] == "spi":
                _, _, _, TS, u, n, R, L = e
                x, y = clothoid_xy(t, R, L)
                out[m] = TS + x[:, None] * u + y[:, None] * n
            elif e[0] == "arc":
                _, _, _, C, R, a0, sg = e
                ang = a0 + sg * t / R
                out[m] = C + R * np.column_stack([np.cos(ang), np.sin(ang)])
            else:
                _, _, _, ST, u, n, R, L = e
                x, y = clothoid_xy(L - t, R, L)
                out[m] = ST - x[:, None] * u + y[:, None] * n
        return out

    def heading_at(self, s):
        s = np.atleast_1d(np.asarray(s, float))
        a = self.xy_at(np.clip(s - 0.5, 0, self.length))
        b = self.xy_at(np.clip(s + 0.5, 0, self.length))
        d = b - a
        return np.arctan2(d[:, 1], d[:, 0])

    def sample(self, ds):
        n = max(2, int(math.ceil(self.length / ds)))
        s = np.linspace(0, self.length, n + 1)
        return s, self.xy_at(s)
