"""도면에 그린 노선 선을 그대로 따르는 평면선형.

1) 그린 선의 꺾이는 점 = IP. IP 를 고정한 채 곡선반경(R)을 골라 규정을 모두 맞춘다 (동적계획법).
   - 완화곡선 규정 최소길이(제8조), 원곡선 최소길이(제9조), 곡선 사이 최소 직선(제9조),
     정거장 직선 확보(제22조)
2) IP 를 고정해서는 규정을 다 맞출 수 없으면, 그린 선에서 가장 적게 벗어나도록 IP 를 옮긴다.
   (규정 위반 길이를 0 으로 만드는 것이 우선, 그다음 그린 선과의 최대 이격 최소화)
"""
import math

import numpy as np

from .horizontal import Alignment, Curve

BIG = 1e4                 # 위반 1m 를 이격 몇 m 로 볼지 (위반 해소가 절대 우선)
EXTRA_R = [12000.0, 15000.0, 20000.0, 30000.0, 50000.0]   # 꺾임이 아주 작은 IP 용 (원곡선 최소길이 확보)


def _seg_proj(P, p):
    """점 p 를 꺾은선 P 에 투영 → (구간번호, 구간 시점에서 거리, 수직 이격)."""
    best = None
    for k in range(len(P) - 1):
        a, b = P[k], P[k + 1]
        ab = b - a
        L = math.hypot(*ab)
        t = float(np.clip((p - a) @ ab / max(L * L, 1e-12), 0, 1))
        d = math.hypot(*(a + ab * t - p))
        if best is None or d < best[2] - 1e-9:
            best = (k, t * L, d)
    return best


def _poly_dist(P, p):
    return _seg_proj(P, p)[2]


class FixedFit:
    def __init__(self, P, R, al, viol, items):
        self.P, self.R, self.al, self.viol, self.items = P, R, al, viol, items


def fit_fixed(P, crit, stations, Ls, off_tol=30.0, avoid=None):
    """IP(P) 고정, 곡선반경만 골라 규정 위반 합(m)이 최소가 되게.
    stations: [{'xy', 'span'?}], Ls: 정거장 직선 길이.
    반환 FixedFit (viol = 남은 위반 길이 합, items = 위반 내용)."""
    P = [np.asarray(p, float) for p in P]
    n = len(P)
    radii = list(crit.r_list) + [r for r in EXTRA_R if r > crit.r_list[-1]]
    nr = len(radii)
    D = [math.hypot(*(P[k + 1] - P[k])) for k in range(n - 1)]
    gap_min = crit.straight_min
    # 정거장 → 꺾은선 위 (구간, 앞 IP 에서 필요한 거리 lo, 뒤 IP 까지 필요한 거리 hi)
    st_req, st_items, st_off = [], [], 0.0
    for st in stations:
        pts = [np.asarray(q, float) for q in (st.get("span") or [st["xy"]])]
        pr = [_seg_proj(P, q) for q in pts]
        ks = {q[0] for q in pr}
        off = max(q[2] for q in pr)
        st_off = max(st_off, off)
        if off > off_tol:
            st_items.append((off - off_tol, f"정거장 '{st.get('name', '')}' 이 노선 선에서 {off:.0f}m 떨어짐"))
        if len(ks) > 1:
            # 정거장 구간이 IP 를 넘어감 → IP 에 곡선이 생기므로 위반 (IP 를 옮겨야 함)
            k = min(ks)
            over = min(abs(D[k] - pr[0][1]), abs(pr[-1][1])) if len(pr) > 1 else 0.0
            st_items.append((max(over, 10.0) + Ls / 2, f"정거장 '{st.get('name', '')}' 구간에 IP 가 있음"))
            continue
        k = pr[0][0]
        xs = [q[1] for q in pr]
        a, b = min(xs), max(xs)
        if b - a < Ls:
            if k == n - 2 and b >= D[k] - 1.0:
                a = b - Ls
            elif k == 0 and a <= 1.0:
                b = a + Ls
            else:
                m = (a + b) / 2
                a, b = m - Ls / 2, m + Ls / 2
        # 정거장 구간이 구간 끝 IP 를 넘으면 (시·종점 쪽은 괜찮음) 그만큼 위반
        if a < 0 and k > 0:
            st_items.append((-a, f"정거장 '{st.get('name', '')}' 직선구간이 IP.{k} 를 {-a:.0f}m 넘어감"))
        if b > D[k] and k < n - 2:
            st_items.append((b - D[k], f"정거장 '{st.get('name', '')}' 직선구간이 IP.{k + 1} 를 {b - D[k]:.0f}m 넘어감"))
        a, b = max(a, 0.0), min(b, D[k])
        st_req.append((k, a, D[k] - b, st.get("name", "")))
    # 곡선별 (R 후보마다) 접선길이와 자체 위반
    TL = np.zeros((n, nr))
    own = np.zeros((n, nr))
    cv = [[None] * nr for _ in range(n)]
    for i in range(1, n - 1):
        for j, R in enumerate(radii):
            c = Curve(P[i - 1], P[i], P[i + 1], R, crit)
            cv[i][j] = c
            TL[i, j] = c.TL
            v = 0.0
            if crit.has_transition_rule:
                need = crit.transition_required(R)
                v += max(0.0, need - c.L)
            v += max(0.0, crit.arc_min - c.arc_len)
            own[i, j] = v + 1e-6 * (j >= len(crit.r_list))       # 큰 반경 후보는 필요할 때만
    pref = -np.log(np.asarray(radii)) * 1e-3                    # 위반이 같으면 큰 반경

    def seg_v(k, ja, jb):
        ta = TL[k, ja] if k > 0 else 0.0
        tb = TL[k + 1, jb] if k + 1 < n - 1 else 0.0
        gap = gap_min if (0 < k and k + 1 < n - 1) else 0.0
        v = max(0.0, ta + tb + gap - D[k])
        for kk, lo, hi, _ in st_req:
            if kk == k:
                v += max(0.0, ta - lo) + max(0.0, tb - hi)
        return v

    if n <= 2:
        al = Alignment(P, [], crit)
        v = sum(x for x, _ in st_items)
        f = FixedFit(P, [], al, v, st_items)
        f.st_off = st_off
        return f
    # 동적계획: IP 1..n-2 의 반경 선택 (구간 k 는 IP k, k+1 에 걸림)
    m = n - 2
    cost = np.array([own[1, j] + seg_v(0, 0, j) + pref[j] * 0 for j in range(nr)], float)
    back = []
    for i in range(2, n - 1):
        new = np.full(nr, np.inf)
        arg = np.zeros(nr, int)
        for jb in range(nr):
            best, bj = np.inf, 0
            for ja in range(nr):
                c = cost[ja] + seg_v(i - 1, ja, jb)
                if c < best:
                    best, bj = c, ja
            new[jb] = best + own[i, jb]
            arg[jb] = bj
        back.append(arg)
        cost = new
    tot = cost + np.array([seg_v(n - 2, j, 0) for j in range(nr)])
    # 위반 최소 → (같으면) 반경 큰 쪽: 반경 선호는 위반이 거의 같은 해들 사이에서만
    jl = int(np.argmin(tot))
    sel = [0] * (n)
    sel[n - 2] = jl
    for i in range(n - 2, 1, -1):
        sel[i - 1] = back[i - 2][sel[i]]
    sel = _prefer_large(sel, n, nr, own, seg_v, tot[jl])
    curves = [cv[i][sel[i]] for i in range(1, n - 1)]
    items = list(st_items)
    for i in range(1, n - 1):
        if own[i, sel[i]] > 1e-3:
            c = curves[i - 1]
            items.append((own[i, sel[i]], f"IP.{i} R={c.R:.0f} 완화곡선·원곡선 길이 부족"))
    for k in range(n - 1):
        v = seg_v(k, sel[k] if k > 0 else 0, sel[k + 1] if k + 1 < n - 1 else 0)
        if v > 1e-3:
            items.append((v, f"IP.{k}~IP.{k + 1} 사이 직선(곡선간·정거장) {v:.0f}m 부족"))
    viol = float(sum(v for v, _ in items))
    al = Alignment(P, curves, crit)
    if avoid:                                   # 회피구역(통과 금지) 침범 길이
        s, xy = al.sample(10.0)
        m = np.zeros(len(xy), bool)
        for pth in avoid:
            m |= pth.contains_points(xy)
        if m.any():
            v = float(m.sum()) * 10.0
            items.append((v, f"회피구역 통과 {v:.0f}m"))
            viol += v
    f = FixedFit(P, [c.R for c in curves], al, viol, items)
    f.st_off = st_off
    return f


def _prefer_large(sel, n, nr, own, seg_v, best):
    """위반 합을 늘리지 않는 범위에서 각 IP 반경을 크게 (좌표 상승)."""
    def total(s):
        t = sum(own[i, s[i]] for i in range(1, n - 1))
        for k in range(n - 1):
            t += seg_v(k, s[k] if k > 0 else 0, s[k + 1] if k + 1 < n - 1 else 0)
        return t
    base = total(sel)
    changed = True
    while changed:
        changed = False
        for i in range(1, n - 1):
            for j in range(nr - 1, sel[i], -1):
                if j >= nr - len(EXTRA_R) and own[i, sel[i]] <= 1e-3:
                    continue                          # 이미 규정 만족이면 표 밖 큰 반경은 쓰지 않음
                s2 = list(sel)
                s2[i] = j
                if total(s2) <= base + 1e-6:
                    sel, changed = s2, True
                    break
    return sel


def _deviation(Q, P0, fit=None):
    """그린 선과의 최대 이격 = 두 꺾은선(IP 열)의 대칭 하우스도르프 거리, 정거장 표시와 노선의 이격 중 큰 값."""
    d1 = max(_poly_dist(P0, q) for q in Q)
    d2 = max(_poly_dist(Q, p) for p in P0)
    return max(d1, d2, fit.st_off if fit is not None else 0.0)


def follow_route(P0, crit, stations, Ls, log=None, budget=6000, avoid=None):
    """그린 선(P0)을 따르는 평면선형.
    반환 (FixedFit, 바뀐 내용 [문구], 그린 선과 최대 이격 m)."""
    P0 = [np.asarray(p, float) for p in P0]
    if avoid:                                   # 회피구역을 10m 넓혀서 판정 (검증은 1m 간격이라 여유)
        from matplotlib.path import Path as MPath
        grown = []
        for pth in avoid:
            V = np.asarray(pth.vertices, float)
            c = V.mean(0)
            size = max(float(np.ptp(V, 0).max()) / 2, 1.0)
            grown.append(MPath(c + (V - c) * (1 + 10.0 / size)))
        avoid = grown
    f0 = fit_fixed(P0, crit, stations, Ls, avoid=avoid)
    if f0.viol <= 1e-3:
        return f0, [], 0.0
    if log:
        log("    도면 IP 그대로는 규정을 다 맞출 수 없어 그린 선에서 최소로 벗어나게 보정합니다:")
        for _, txt in f0.items[:6]:
            log(f"      · {txt}")
    # 구조 후보: 그대로 / IP 하나 지우기 / 이웃 IP 둘을 하나로 합치기 / 그 둘의 조합 + 정거장 밖으로 민 배치
    n = len(P0)
    # 구간 가운데에 IP 추가(회피구역 우회 등)도 후보
    ops = [("del", i) for i in range(1, n - 1)] + [("merge", i) for i in range(1, n - 2)] +           [("ins", k) for k in range(n - 1)]
    cands = [list(P0)]
    s2 = _push_from_stations(P0, stations, Ls, crit)
    if s2 is not None:
        cands.append(s2)
    cands += _detours(P0, avoid)
    pairs = len(ops) <= 16                      # IP 가 많으면 조합은 생략 (계산 시간)
    for a in range(len(ops)):
        q = _apply([ops[a]], P0)
        if q is not None:
            cands.append(q)
        if not pairs:
            continue
        for b in range(a + 1, len(ops)):
            q = _apply([ops[a], ops[b]], P0)
            if q is not None:
                cands.append(q)
    # 1차: 짧게 탐색해 좋은 후보 3개 → 2차: 길게 탐색
    short = max(60, budget // (2 * max(len(cands), 1)))
    scored = sorted((_search(Q, P0, crit, stations, Ls, short, avoid) for Q in cands), key=lambda r: r[0])
    best = None
    for F, Q, fit in scored[:3]:
        r = _search(Q, P0, crit, stations, Ls, budget // 6, avoid)
        if best is None or r[0] < best[0]:
            best = r
    F, Q, fit = best
    dev = _deviation(Q, P0, fit)
    return fit, _describe(P0, Q), dev


def _detours(P0, avoid, margin=150.0):
    """회피구역을 가로지르는 구간마다, 구역 모서리 바깥(왼쪽/오른쪽)으로 돌아가는 IP 를 넣은 후보."""
    if not avoid:
        return []
    from matplotlib.path import Path as MPath
    per_seg = []                                  # 구간별 [(왼쪽 IP들), (오른쪽 IP들)]
    for k in range(len(P0) - 1):
        a, b = P0[k], P0[k + 1]
        seg = MPath(np.array([a, b]))
        u = (b - a) / max(np.linalg.norm(b - a), 1e-9)
        opts = []
        for pth in avoid:
            V = np.asarray(pth.vertices, float)
            ts = np.linspace(0, 1, 200)
            if not pth.contains_points(a + (b - a) * ts[:, None]).any():
                continue
            c = V.mean(0)
            lo, hi = V.min(0) - margin, V.max(0) + margin
            corners = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]])
            side = np.sign((corners - a) @ np.array([-u[1], u[0]]))
            for sg in (1, -1):
                cs = corners[side == sg]
                if len(cs):
                    cs = cs[np.argsort((cs - a) @ u)]
                    opts.append([np.asarray(p) for p in cs])
        per_seg.append(opts)
    out = []
    # 구간마다 왼쪽/오른쪽 중 하나 (구간이 여러 개면 같은 쪽끼리 묶은 2가지 + 각 구간 단독)
    crossing = [k for k, o in enumerate(per_seg) if o]
    for pick in range(2):
        for only in [None] + crossing:
            Q = [P0[0]]
            for k in range(len(P0) - 1):
                o = per_seg[k]
                if o and (only is None or only == k):
                    Q += o[min(pick, len(o) - 1)]
                Q.append(P0[k + 1])
            if len(Q) > len(P0):
                out.append(Q)
    return out


def _apply(op_list, P0):
    """IP 지우기(del)·합치기(merge)·구간 가운데 추가(ins) 적용 (겹치는 조작이면 None)."""
    touched = set()
    for kind, i in op_list:
        if kind == "ins":
            s = {("s", i)}
        else:
            s = {i} if kind == "del" else {i, i + 1}
        if touched & s:
            return None
        touched |= s
    n = len(P0)
    ins = {i for k, i in op_list if k == "ins"}
    ops = dict((i, k) for k, i in op_list if k != "ins")
    out = [P0[0]]
    if 0 in ins:
        out.append((P0[0] + P0[1]) / 2)
    i = 1
    while i < n - 1:
        k = ops.get(i)
        if k == "del":
            if i in ins:
                out.append((P0[i] + P0[i + 1]) / 2)
            i += 1
            continue
        if k == "merge" and i + 1 < n - 1:
            out.append(_line_x(P0[i - 1], P0[i], P0[i + 2], P0[i + 1]))
            if i + 1 in ins:
                out.append((P0[i + 1] + P0[i + 2]) / 2)
            i += 2
            continue
        out.append(P0[i])
        if i in ins:
            out.append((P0[i] + P0[i + 1]) / 2)
        i += 1
    out.append(P0[-1])
    return out


def _line_x(a0, a1, b0, b1):
    """직선 a0→a1 과 b0→b1 의 교점 (거의 나란하거나 너무 멀면 두 점의 가운데)."""
    da, db = a1 - a0, b1 - b0
    den = da[0] * db[1] - da[1] * db[0]
    mid = (a1 + b1) / 2
    if abs(den) < 1e-9:
        return mid
    w = b0 - a0
    ta = (w[0] * db[1] - w[1] * db[0]) / den
    X = a0 + ta * da
    if math.hypot(*(X - mid)) > 2 * math.hypot(*(a1 - b1)) + 50:
        return mid
    return X


def _describe(P0, Q):
    """도면 IP 와 보정 IP 비교 문구."""
    out = []
    if len(Q) != len(P0):
        out.append(f"IP {len(P0) - 2}개 → {len(Q) - 2}개로 정리")
    out.append("도면 IP 에서 새 노선까지 " + ", ".join(
        f"IP.{i} {_poly_dist(Q, P0[i]):.1f}m" for i in range(1, len(P0) - 1)))
    return out


def _push_from_stations(P0, stations, Ls, crit):
    """정거장 구간 안에 있는 IP 를 정거장 직선의 연장선 위로, 구간 밖 (Ls/2 + 여유) 만큼 밀어낸 배치."""
    Q = [np.array(p, float) for p in P0]
    moved = False
    for st in stations:
        pts = [np.asarray(q, float) for q in (st.get("span") or [st["xy"]])]
        c = np.mean(pts, axis=0)
        for i in range(1, len(Q) - 1):
            # 정거장 구간 길이(span 또는 Ls) 안에 IP 가 있으면
            half = max(Ls / 2, (math.hypot(*(pts[0] - pts[-1])) / 2) if len(pts) > 1 else 0.0)
            if math.hypot(*(Q[i] - c)) > half + 50:
                continue
            # 정거장 직선 방향: span 이 있으면 그 방향, 없으면 IP 앞뒤 방향의 이등분
            if len(pts) > 1 and math.hypot(*(pts[-1] - pts[0])) > 1:
                u = (pts[-1] - pts[0]) / math.hypot(*(pts[-1] - pts[0]))
            else:
                a = (Q[i] - Q[i - 1]) / max(math.hypot(*(Q[i] - Q[i - 1])), 1e-9)
                b = (Q[i + 1] - Q[i]) / max(math.hypot(*(Q[i + 1] - Q[i])), 1e-9)
                u = (a + b) / max(math.hypot(*(a + b)), 1e-9)
            # IP 가 정거장의 어느 쪽에 있나 (진행방향 기준)
            sgn = 1.0 if (Q[i] - c) @ u >= 0 else -1.0
            dist = half + 120.0
            Q[i] = c + sgn * dist * u
            moved = True
    return Q if moved else None


def _search(Q, P0, crit, stations, Ls, max_evals, avoid=None):
    """패턴 탐색: IP 좌표를 8방향으로 움직이며 (위반×BIG + 최대이격) 최소화. 시·종점 고정."""
    Q = [np.array(p, float) for p in Q]

    def F(Qc):
        fit = fit_fixed(Qc, crit, stations, Ls, avoid=avoid)
        return fit.viol * BIG + _deviation(Qc, P0, fit), fit

    cur, fit = F(Q)
    n_eval = 1
    comp = [np.array([math.cos(a), math.sin(a)]) for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
    # IP 마다: 앞뒤 직선 방향으로 미끄러지기(정거장이 있는 직선을 그대로 유지) + 8방향

    def dirs(Qc, i):
        u_in, u_out = Qc[i] - Qc[i - 1], Qc[i + 1] - Qc[i]
        u_in, u_out = u_in / max(np.linalg.norm(u_in), 1e-9), u_out / max(np.linalg.norm(u_out), 1e-9)
        return [u_in, -u_in, u_out, -u_out] + comp

    step = 256.0
    while step >= 0.5 and n_eval < max_evals:
        improved = False
        for i in range(1, len(Q) - 1):
            for dvec in dirs(Q, i):
                Q2 = list(Q)
                Q2[i] = Q[i] + step * dvec
                v, f2 = F(Q2)
                n_eval += 1
                if v < cur - 1e-6:
                    Q, cur, fit, improved = Q2, v, f2, True
                    break
            if n_eval >= max_evals:
                break
        if not improved:
            step /= 2
    return cur, Q, fit
