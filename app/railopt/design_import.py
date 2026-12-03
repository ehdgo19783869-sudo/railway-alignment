"""설계가 끝난 도면 읽기: 평면선형 DXF → 평면선형(IP·R·완화곡선), 종단계획 DXF → 계획고·지반고·VIP.

선형계획(대안 탐색·최적화)은 하지 않습니다. 도면에 그려진 선형을 그대로 복원해서
공사비·TPS·설계기준 검토에 넘깁니다.

평면도
  - 중심선 레이어의 LINE·ARC·폴리선(볼록 포함)·SPLINE 을 이어 하나의 선으로 만듭니다.
  - 곡률(1/R)을 따라가며 직선·원곡선·완화곡선을 나누고, 직선 연장의 교점 = IP,
    원곡선 곡률 = R, 도면과 가장 잘 맞는 완화곡선 길이 L 을 찾습니다.
  - 곡선 없이 꺾인 선(IP선)만 있으면 설계기준으로 곡선반경을 넣습니다.
종단도
  - 계획선·지반선 레이어의 선을 읽고, 도면의 글자로 축척을 맞춥니다.
    가로(측점): '1k200', 'STA.1+200', '1K200.00' 같은 측점 글자
    세로(표고): 표고 눈금 숫자, 하단 표의 '계획고' 행 숫자, 'EL 123.45' 글자
  - 글자가 없거나 맞지 않으면 [설계도면] 탭의 축척·기준점을 직접 넣습니다.
  - 계획선의 기울기 구간(직선) 연장 교점 = VIP.
"""
import fnmatch
import math
import re

import numpy as np

from .horizontal import Curve, Alignment, _unit
from .terrain import _chain, log, open_doc

DESIGN_DEFAULTS = {
    "plan_file": "",
    "profile_file": "",
    "plan_layer": "",
    "profile_layer": "",
    "ground_layer": "",
    "alt": 1,
    "reverse": False,
    "start_station": -1.0,
    "h_scale": 0.0,
    "v_scale": 0.0,
    "ref_point": [],
    "stations": [],
    "use_drawn_structures": True,
}

PLAN_KEYS = ["중심선", "CENTER", "C.L", "CL", "노선", "선형", "ALIGN", "본선", "CENTRE"]
PROF_KEYS = ["계획선", "계획고", "시공기면", "FL", "F.L", "PL", "P.L", "RL", "R.L", "레일", "계획", "PLAN"]
GROUND_KEYS = ["지반", "GL", "G.L", "현황", "원지반", "지형", "GROUND", "EGL", "현지반"]
NOT_PLAN = ["IP", "측점", "문자", "TEXT", "치수", "DIM", "격자", "GRID", "틀", "회랑", "터널", "교량", "구조물"]

_STA_RE = re.compile(r"(?<!\d)(\d{1,4})\s*(?:[kK][mM]|[kK]|\+)\s*(\d{3}(?:\.\d+)?)(?![\d])")
_NUM_RE = re.compile(r"^\s*(?:EL\.?\s*[=:]?\s*)?([+-]?\d+(?:\.\d+)?)\s*(?:m|M)?\s*$")
_EL_RE = re.compile(r"(?:EL|E\.L|FH|F\.H)\.?\s*[=:]?\s*([+-]?\d+(?:\.\d+)?)", re.I)
_NICE = [0.001, 0.002, 0.0025, 0.005, 0.01, 0.02, 0.025, 0.05, 0.1, 0.2, 0.25, 0.5, 1.0, 2.0, 2.5, 4.0, 5.0,
         10.0, 20.0, 25.0, 40.0, 50.0, 100.0, 200.0, 250.0, 500.0, 1000.0]


class DesignError(SystemExit):
    pass


# ====================================================================== 공통
def _layers_of(doc):
    out = {}
    for e in doc.modelspace():
        try:
            out.setdefault(e.dxf.layer, []).append(e)
        except Exception:
            continue
    return out


def _entity_pts(e, tol=0.002):
    """선 객체 → 점열 (원호·볼록·스플라인은 tol 이내로 잘게)."""
    t = e.dxftype()
    if t not in ("LINE", "ARC", "LWPOLYLINE", "POLYLINE", "SPLINE", "ELLIPSE"):
        return None
    try:
        from ezdxf import path as dpath
        p = dpath.make_path(e)
        pts = [(float(v.x), float(v.y)) for v in p.flattening(tol)]
    except Exception:
        return None
    if len(pts) < 2:
        return None
    return pts


def _key_score(name, keys):
    u = name.upper()
    for i, k in enumerate(keys):
        if k.upper() in u:
            return len(keys) - i
    return 0


def _pick_layers(layers, want, keys, alt_pat, exclude=()):
    """레이어 고르기: 지정값(와일드카드·쉼표) > 대안n_ 이름 > 이름 키워드."""
    names = list(layers)
    if want:
        pats = [p.strip() for p in str(want).split(",") if p.strip()]
        got = [n for n in names if any(fnmatch.fnmatch(n.upper(), p.upper()) for p in pats)]
        return got, "지정"
    if alt_pat:
        got = [n for n in names if n == alt_pat]
        if got:
            return got, "대안 번호"
    sc = {n: _key_score(n, keys) for n in names}
    sc = {n: v for n, v in sc.items() if v > 0 and not any(_key_score(n, [x]) for x in exclude)}
    if not sc:
        return [], ""
    return sorted(sc, key=lambda n: -sc[n]), "이름"


def _texts(doc):
    """(x, y, 글자) — 정렬점(가운데 정렬 등)이 있으면 그 점."""
    out = []
    for e in doc.modelspace():
        t = e.dxftype()
        try:
            if t == "TEXT":
                txt = e.dxf.text
                try:
                    _, p = e.get_placement()
                except Exception:
                    p = e.dxf.insert
            elif t == "MTEXT":
                txt = e.plain_text()
                p = e.dxf.insert
            else:
                continue
        except Exception:
            continue
        txt = (txt or "").strip()
        if txt:
            out.append((float(p[0]), float(p[1]), txt, float(getattr(e.dxf, "height", 0) or getattr(e.dxf, "char_height", 0) or 0)))
    return out


def _sta_value(txt):
    m = _STA_RE.search(txt)
    if not m:
        return None
    return int(m.group(1)) * 1000.0 + float(m.group(2))


def _robust_line(x, y, tol):
    """Theil-Sen 기울기 + 중앙값 절편, 잔차 tol 이내 점으로 최소제곱 재계산. 반환 (a, b, 사용점수, 최대잔차)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    n = len(x)
    if n < 2 or np.ptp(x) <= 0:
        return None
    rng = np.random.default_rng(0)
    i = rng.integers(0, n, 4000) if n > 90 else np.repeat(np.arange(n), n)
    j = rng.integers(0, n, 4000) if n > 90 else np.tile(np.arange(n), n)
    m = np.abs(x[i] - x[j]) > 1e-9 * max(1.0, np.ptp(x))
    if not m.any():
        return None
    a = float(np.median((y[j][m] - y[i][m]) / (x[j][m] - x[i][m])))
    b = float(np.median(y - a * x))
    inl = np.abs(y - (a * x + b)) <= tol
    if inl.sum() >= 2 and np.ptp(x[inl]) > 0:
        a, b = np.polyfit(x[inl], y[inl], 1)
        inl = np.abs(y - (a * x + b)) <= tol
    res = float(np.abs(y[inl] - (a * x[inl] + b)).max()) if inl.any() else 1e9
    return float(a), float(b), int(inl.sum()), res


def _snap(a, rel=0.002):
    """축척을 흔한 값(1, 0.5, 10 …)에 맞춤."""
    s = 1.0 if a >= 0 else -1.0
    for v in _NICE:
        if abs(abs(a) - v) <= rel * v:
            return s * v
    return a


# ====================================================================== 평면
class _PolyDist:
    """점 → 폴리선까지 최단거리 (가까운 꼭짓점 양옆 선분에 수선)."""

    def __init__(self, V):
        from scipy.spatial import cKDTree
        self.V = np.asarray(V, float)
        self.t = cKDTree(self.V)

    def query(self, X):
        X = np.atleast_2d(np.asarray(X, float))
        _, i = self.t.query(X)
        V, n = self.V, len(self.V)
        best = np.full(len(X), np.inf)
        for a, b in ((np.maximum(i - 1, 0), i), (i, np.minimum(i + 1, n - 1))):
            A, Bv = V[a], V[b]
            d = Bv - A
            L2 = np.maximum((d * d).sum(1), 1e-18)
            u = np.clip(((X - A) * d).sum(1) / L2, 0, 1)
            best = np.minimum(best, np.hypot(*(X - (A + u[:, None] * d)).T))
        return best, i


class _FixedL:
    """Curve 에 완화곡선 길이를 직접 주기 위한 설계기준 대리자."""

    def __init__(self, crit, L):
        self._c, self._L = crit, float(L)

    def transition_length(self, R):
        return self._L

    def __getattr__(self, k):
        return getattr(self._c, k)


def read_plan(path, dc):
    doc = open_doc(path)
    layers = _layers_of(doc)
    alt = int(dc.get("alt", 1) or 1)
    cand, how = _pick_layers(layers, dc.get("plan_layer"), PLAN_KEYS, f"대안{alt}_중심선", exclude=NOT_PLAN)
    best = None
    reduced = {}
    for lay in cand:
        segs = [p for p in (_entity_pts(e) for e in layers[lay]) if p]
        if not segs:
            continue
        chains = [np.asarray(c[0], float) for c in _chain(segs, tol=0.5)]
        chains, ndup = _drop_parallel(chains)
        reduced[lay] = (chains, ndup, len(segs))
        ch = max(chains, key=_len)
        L = _len(ch)
        if best is None or L > best[1] * 1.0001:
            best = (lay, L, ch)
    if best is None:
        lst = ", ".join(sorted(layers)[:40])
        raise DesignError("[오류] 평면도에서 중심선을 찾지 못했습니다. [설계도면] 탭의 '평면 중심선 레이어'에 "
                          f"레이어 이름을 넣으세요.\n  도면 레이어: {lst}")
    lay = best[0]
    # 같은 종류 레이어(예: 최종(상)-1__선형중심선 + 최종(복)__선형중심선)로 나뉘어 그린 노선은 끝점끼리 이음
    suf = _layer_suffix(lay)
    same = [l for l in reduced if how not in ("지정", "대안 번호") and suf and _layer_suffix(l) == suf
            and not re.match(r"대안\d+_", l)] or [lay]
    pieces = [(l, c) for l in same for c in reduced[l][0]]
    texts = _texts(doc)
    stx = [(x, y, v) for x, y, tt, _ in texts for v in [_sta_value(tt)] if v is not None]
    P, used = _join_pieces(pieces, best[2], stx=stx)
    L = _len(P)
    ents = [e for l in {u for u, _ in used} for e in layers[l]]
    arcs = _arcs(ents)
    ndup = sum(reduced[l][1] for l in {u for u, _ in used})
    if len(used) > 1:
        log(f"  평면도 중심선: {len(used)}개 구간을 끝점끼리 이어 {L / 1000:.3f}km — "
            + " + ".join(f"'{u}' {lv / 1000:.3f}km" for u, lv in used) + f" ({how}로 선택)")
    else:
        log(f"  평면도 중심선: '{lay}' 레이어 ({how}로 선택), {L / 1000:.3f}km")
    if ndup:
        log(f"    같은 레이어의 나란한 선 {ndup}개(상·하선 등)는 빼고 가운데 선을 중심선으로 씀")
    left = [(l, _len(c)) for l, c in pieces if id(c) not in _join_pieces.ids]
    big = [x for x in left if x[1] > 200]
    if big:
        log("    이어지지 않거나 갈래인 선(제외): " + ", ".join(f"'{l}' {lv / 1000:.3f}km" for l, lv in big[:6]))
    lay = used[0][0] if len(used) == 1 else " + ".join(dict.fromkeys(u for u, _ in used))
    return doc, lay, P, texts, arcs


def _layer_suffix(name):
    """'최종(복)__선형중심선' → '선형중심선' (접두어 뺀 레이어 종류)."""
    parts = re.split(r"__|_|-", name)
    return parts[-1].strip() if len(parts) > 1 else ""


def _point_at(P, frac):
    d = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    v = frac * d[-1]
    return np.array([np.interp(v, d, P[:, 0]), np.interp(v, d, P[:, 1])])


def _drop_parallel(chains, tol=60.0):
    """나란히 그린 같은 길이의 선(상선·중심선·하선) 묶음에서 가운데 선만 남김. 반환 (선 목록, 뺀 개수)."""
    order = sorted(range(len(chains)), key=lambda i: -_len(chains[i]))
    used, out, nd = set(), [], 0
    for i in order:
        if i in used:
            continue
        a = chains[i]
        La = _len(a)
        grp = [i]
        for j in order:
            if j == i or j in used:
                continue
            b = chains[j]
            Lb = _len(b)
            if La < 100 or abs(Lb - La) > 0.03 * La:
                continue
            ok = all(min(np.hypot(*(_point_at(a, f) - _point_at(b, f))), np.hypot(*(_point_at(a, f) - _point_at(b, 1 - f))))
                     < tol for f in (0.0, 0.25, 0.5, 0.75, 1.0))
            if ok:
                grp.append(j)
        used.update(grp)
        if len(grp) >= 3:
            mids = {k: _point_at(chains[k], 0.5) for k in grp}
            k0 = min(grp, key=lambda k: sum(np.hypot(*(mids[k] - mids[q])) for q in grp))
            out.append(chains[k0])
            nd += len(grp) - 1
        else:
            out.extend(chains[k] for k in grp)
    return out, nd


def _heading(P, end, L=30.0):
    """끝(end=True)·시작 쪽 진행 방향 (단위벡터, 바깥쪽이 아닌 선 진행 방향)."""
    d = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    if end:
        q = _point_at(P, max(0.0, 1 - L / max(d[-1], 1e-9)))
        v = P[-1] - q
    else:
        q = _point_at(P, min(1.0, L / max(d[-1], 1e-9)))
        v = q - P[0]
    n = np.hypot(*v)
    return v / n if n > 0 else v


def _chainage_ref(P, stx, dmax=80.0):
    """선 옆 측점 글자로 (P[0] 의 측점, 방향 ±1). 글자 부족하면 None."""
    if len(stx) < 3:
        return None
    from scipy.spatial import cKDTree
    s, Q = _resample(P, 1.0)
    tr = cKDTree(Q)
    pr = []
    for x, y, v in stx:
        d, i = tr.query([x, y])
        if d <= dmax:
            pr.append((s[i], v))
    if len(pr) < 3:
        return None
    a = np.array(pr)
    best = None
    for sg in (1.0, -1.0):
        c = a[:, 1] - sg * a[:, 0]
        m = np.median(c)
        n = int((np.abs(c - m) < 30).sum())
        if best is None or n > best[2]:
            best = (float(np.median(c[np.abs(c - m) < 30])), sg, n)
    return (best[0], best[1]) if best[2] >= 3 else None


def _join_pieces(pieces, start, tol=5.0, max_turn=15.0, stx=()):
    """start 선 양 끝에 끝점이 tol 이내이고 방향이 이어지는 선을 붙여 나감. 갈래가 여럿이면 측점 글자와 맞는 쪽
    (붙였을 때 그 선 끝의 측점이 근처 측점 글자 값과 가장 가까운 쪽), 글자가 없으면 긴 쪽. 반환 (점열, [(레이어, 길이)])."""
    lay0 = next(l for l, c in pieces if c is start)
    P = start.copy()
    used = [(lay0, _len(start))]
    ids = {id(start)}
    cosmax = math.cos(math.radians(max_turn))
    ref = _chainage_ref(P, stx) if len(stx) else None
    sx = np.array([(x, y) for x, y, _ in stx]) if len(stx) else np.zeros((0, 2))
    sv = np.array([v for _, _, v in stx]) if len(stx) else np.zeros(0)

    def score(side, cc):
        if ref is None or not len(sv):
            return -_len(cc)
        c0, sg = ref
        far = cc[0] if side == "start" else cc[-1]
        cv = c0 - sg * _len(cc) if side == "start" else c0 + sg * (_len(P) + _len(cc))
        near = np.hypot(*(sx - far).T) < 500
        if not near.any():
            return 1e6 - _len(cc)
        return float(np.min(np.abs(sv[near] - cv)))

    while True:
        best = None
        for l, c in pieces:
            if id(c) in ids:
                continue
            for cc in (c, c[::-1]):
                if np.hypot(*(cc[0] - P[-1])) < tol and _heading(P, True) @ _heading(cc, False) > cosmax:
                    sc = score("end", cc)
                    if best is None or sc < best[0]:
                        best = (sc, "end", cc, l, c)
                if np.hypot(*(cc[-1] - P[0])) < tol and _heading(cc, True) @ _heading(P, False) > cosmax:
                    sc = score("start", cc)
                    if best is None or sc < best[0]:
                        best = (sc, "start", cc, l, c)
        if best is None:
            break
        _, side, cc, l, c = best
        ids.add(id(c))
        # 끝점이 조금 떨어져 있으면(단선 중심선이 복선 중심선 옆에 붙는 경우 등) 붙일 선을 평행이동해 맞춤
        if side == "end":
            cc = cc + (P[-1] - cc[0])
            P = np.vstack([P, cc[1:]])
            used.append((l, _len(cc)))
        else:
            n0 = _len(P)
            cc = cc + (P[0] - cc[-1])
            P = np.vstack([cc[:-1], P])
            used.insert(0, (l, _len(cc)))
            if ref is not None:
                ref = (ref[0] - ref[1] * (_len(P) - n0), ref[1])
    _join_pieces.ids = ids
    return P, used


def _arcs(ents):
    """원호 객체·폴리선 볼록 구간의 (중간점 x, y, 반경, 호 길이)."""
    from ezdxf.math import bulge_to_arc, Vec2
    out = []
    for e in ents:
        t = e.dxftype()
        try:
            if t == "ARC":
                c, R = e.dxf.center, float(e.dxf.radius)
                a0, a1 = math.radians(e.dxf.start_angle), math.radians(e.dxf.end_angle)
                if a1 < a0:
                    a1 += 2 * math.pi
                am = (a0 + a1) / 2
                out.append((c.x + R * math.cos(am), c.y + R * math.sin(am), R, R * (a1 - a0)))
            elif t == "LWPOLYLINE":
                pts = list(e.get_points("xyb"))
                if e.closed:
                    pts.append(pts[0])
                for (x0, y0, bg), (x1, y1, _) in zip(pts[:-1], pts[1:]):
                    if abs(bg) > 1e-12:
                        c, a0, a1, R = bulge_to_arc(Vec2(x0, y0), Vec2(x1, y1), bg)
                        if a1 < a0:
                            a1 += 2 * math.pi
                        am = (a0 + a1) / 2
                        out.append((c.x + R * math.cos(am), c.y + R * math.sin(am), float(R), float(R * (a1 - a0))))
        except Exception:
            continue
    return out


def _len(pts):
    a = np.asarray(pts, float)
    return float(np.hypot(*np.diff(a, axis=0).T).sum()) if len(a) > 1 else 0.0


def _densify(P, step):
    """원래 꼭짓점은 그대로 두고 사이를 step 간격으로 채운 점열."""
    out = [P[:1]]
    for a, b in zip(P[:-1], P[1:]):
        n = max(1, int(math.ceil(math.hypot(*(b - a)) / step)))
        out.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
    return np.vstack(out)


def _resample(P, step):
    d = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    keep = np.concatenate([[True], np.diff(d) > 1e-9])
    P, d = P[keep], d[keep]
    s = np.arange(0.0, d[-1], step)
    if d[-1] - s[-1] > 1e-6:
        s = np.append(s, d[-1])
    return s, np.column_stack([np.interp(s, d, P[:, 0]), np.interp(s, d, P[:, 1])])


def near_ok(texts, P, v0):
    """시점 근처에 그 측점 값 글자가 정확히 있음 (시점 'STA. 0km000.00' 같은 표시)."""
    return any(v is not None and abs(v - v0) < 1e-6 and math.hypot(x - P[0][0], y - P[0][1]) < 600
               for x, y, t, _ in texts for v in [_sta_value(t)])


def orient_plan(P, texts, reverse):
    """측점 글자가 선을 따라 커지는 방향을 시점→종점으로. 반환 (P, 시점 측점 또는 None, 문구)."""
    s, Q = _resample(P, 1.0)
    from scipy.spatial import cKDTree
    tr = cKDTree(Q)
    pairs = []
    for x, y, t, _ in texts:
        v = _sta_value(t)
        if v is None:
            continue
        d, i = tr.query([x, y])
        if d <= 80.0:
            pairs.append((s[i], v))
    note = ""
    sta0 = None
    if len(pairs) >= 2:
        a = np.array(pairs)
        fit = _robust_line(a[:, 0], a[:, 1], 30.0)
        if fit and fit[2] >= 2 and abs(abs(fit[0]) - 1) < 0.05:
            if fit[0] < 0:
                P = P[::-1]
                note = "측점 글자 방향에 맞춰 선 방향을 뒤집음"
                sta0 = fit[0] * s[-1] + fit[1]
            else:
                sta0 = fit[1]
    if sta0 is not None:                    # 시점 옆 'STA. 0km000.00' 같은 글자가 있으면 그 값으로 맞춤
        near = [v for x, y, t, _ in texts for v in [_sta_value(t)]
                if v is not None and math.hypot(x - P[0][0], y - P[0][1]) < 600 and abs(v - sta0) < 60]
        if near:
            sta0 = min(near, key=lambda v: abs(v - sta0))
    orient_plan.snapped = bool(sta0 is not None and near_ok(texts, P, sta0))
    if reverse:
        P = P[::-1]
        note = "설정에 따라 선 방향을 뒤집음"
        sta0 = None
    return P, sta0, note


def reconstruct_alignment(P, crit, arcs=(), log_fn=log):
    """도면 중심선 점열 → Alignment (IP·R·L). 반환 (al, 표[(IP, X, Y, I, R, L)], 최대이격, 문구목록)."""
    from scipy.spatial import cKDTree
    s, Q = _resample(np.asarray(P, float), 1.0)
    n = len(s)
    w = 5
    idx = np.arange(n)
    a, b = np.clip(idx - w, 0, n - 1), np.clip(idx + w, 0, n - 1)
    d = Q[b] - Q[a]
    th = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    k = (th[b] - th[a]) / np.maximum(s[b] - s[a], 1e-9)
    straight = np.abs(k) < 2.0e-5
    # 직선 구간(10m 이상)
    runs, i = [], 0
    while i < n:
        if straight[i]:
            j = i
            while j + 1 < n and straight[j + 1]:
                j += 1
            if s[j] - s[i] >= 10.0 or i == 0 or j == n - 1:
                runs.append((i, j))
            i = j + 1
        else:
            i += 1
    notes = []
    tangents = []                     # (점, 방향단위벡터, 시작 idx, 끝 idx)

    def fit_line(i0, i1):
        m0, m1 = i0 + w + 1, i1 - w - 1
        if m1 - m0 < 3:
            m0, m1 = i0, i1
        if m1 - m0 < 1:
            m0, m1 = max(0, i0 - 1), min(n - 1, i1 + 1)
        X = Q[m0:m1 + 1]
        c = X.mean(0)
        u = np.linalg.svd(X - c)[2][0]
        if u @ (Q[m1] - Q[m0]) < 0:
            u = -u
        return c, u / np.linalg.norm(u)

    if not runs or runs[0][0] > 0:
        hd = Q[min(n - 1, 2)] - Q[0]
        tangents.append((Q[0], hd / np.linalg.norm(hd), 0, 0))
        notes.append("시점이 곡선 안에서 시작")
    for i0, i1 in runs:
        c, u = fit_line(i0, i1)
        tangents.append((c, u, i0, i1))
    if runs and runs[-1][1] < n - 1 or not runs:
        hd = Q[-1] - Q[max(0, n - 3)]
        tangents.append((Q[-1], hd / np.linalg.norm(hd), n - 1, n - 1))
        notes.append("종점이 곡선 안에서 끝남")
    # 반향곡선(직선 없이 곡선 방향이 바뀜): 곡률 부호가 바뀌는 점에 길이 0 직선
    full = []
    for t0, t1 in zip(tangents[:-1], tangents[1:]):
        full.append(t0)
        r0, r1 = t0[3], t1[2]
        if r1 - r0 > 4:
            kk = k[r0:r1 + 1]
            big = np.abs(kk) > 0.3 * np.abs(kk).max()
            sg = np.sign(kk[big])
            if len(sg) and sg.min() < 0 < sg.max():
                ii = np.nonzero(big)[0]
                flip = [ii[q] for q in range(len(ii) - 1) if np.sign(kk[ii[q]]) != np.sign(kk[ii[q + 1]])]
                for f in flip:
                    seg = kk[f:]
                    z0 = f + int(np.argmax(np.sign(seg) != np.sign(kk[f])))
                    zi = r0 + z0
                    hd = Q[min(n - 1, zi + 1)] - Q[max(0, zi - 1)]
                    full.append((Q[zi], hd / np.linalg.norm(hd), zi, zi))
    full.append(tangents[-1])
    tangents = full
    tree = _PolyDist(_densify(np.asarray(P, float), 0.5))
    ips, curves, table, corners = [Q[0]], [], [], 0
    for t0, t1 in zip(tangents[:-1], tangents[1:]):
        c0, u0, _, e0 = t0
        c1, u1, s1, _ = t1
        I = math.atan2(u0[0] * u1[1] - u0[1] * u1[0], float(u0 @ u1))
        if abs(I) < 2e-4:
            continue
        den = u0[0] * u1[1] - u0[1] * u1[0]
        wv = c1 - c0
        ta = (wv[0] * u1[1] - wv[1] * u1[0]) / den
        IP = c0 + ta * u0
        kk = np.abs(k[e0:s1 + 1])
        clen = s[s1] - s[e0]
        on_line = float(tree.query([IP])[0][0]) < 0.05          # IP 가 도면 선 위 = 꺾인 점(곡선 없음)
        if clen < 3.0 or kk.max() < 1e-9 or on_line:
            corners += 1
            ips.append(IP)
            curves.append(None)
            continue
        seg = Q[e0:s1 + 1]
        R_arc, arc_len = None, 0.0
        if len(arcs):
            stree = cKDTree(seg)
            hit = [(ln, R) for (mx, my, R, ln) in arcs if stree.query([mx, my])[0] < 0.5 and ln > 0.5]
            if hit:
                R_arc = max(hit)[1]
                arc_len = sum(ln for ln, R in hit if abs(R - R_arc) < 0.01)
        if R_arc:
            R0 = float(R_arc)
        else:
            kmax = np.percentile(kk, 90)
            m = kk >= 0.85 * kmax
            R0 = _circle_r(seg[m]) if m.sum() >= 5 else 1.0 / float(np.median(kk[m]))
        P0, P2 = IP - u0 * (R0 * abs(I) + 2000), IP + u1 * (R0 * abs(I) + 2000)

        def dev(R, L):
            cv = Curve(P0, IP, P2, R, _FixedL(crit, L))
            al = Alignment([P0, IP, P2], [cv], crit)
            ss = np.arange(cv.sta_TS, cv.sta_ST + 0.01, 2.0)
            return float(tree.query(al.xy_at(ss))[0].max()), cv

        if R_arc:
            Rc = sorted({round(R0, 2)} | ({round(R0)} if abs(R0 - round(R0)) < 0.01 else set()))
        else:
            Rc = sorted({round(R0), round(R0 / 5) * 5, round(R0 / 10) * 10, round(R0 / 50) * 50,
                         round(R0 / 100) * 100, round(R0, 1)})
            Rc = [r for r in Rc if r > 0 and abs(r - R0) <= max(0.015 * R0, 1.0)]
        Lmax = min(R0 * abs(I), 800.0)
        best = None
        if R_arc:                                    # 원호 길이를 알면 L = R·I − 원곡선 길이 (정확)
            L_a = R0 * abs(I) - arc_len
            L_a = 0.0 if abs(L_a) < 0.05 else (round(L_a) if abs(L_a - round(L_a)) < 0.05 else round(L_a, 2))
            if 0 <= L_a <= Lmax + 0.5:
                dv = dev(R0, L_a)[0]
                if dv < 0.05:
                    best = ((0, 0), R0, float(L_a), dv)
                    Rc = []
        for R in Rc:
            grid = np.arange(0.0, Lmax + 0.01, 5.0)
            ds = [dev(R, L)[0] for L in grid]
            L1 = float(grid[int(np.argmin(ds))])
            for st in (1.0, 0.1):
                grid = np.arange(max(0.0, L1 - 5 * st * (5 if st == 1.0 else 1)), min(Lmax, L1 + 5 * st * (5 if st == 1.0 else 1)) + 1e-9, st)
                ds = [dev(R, L)[0] for L in grid]
                L1 = float(grid[int(np.argmin(ds))])
            dv = dev(R, L1)[0]
            Lr = round(L1)                      # 설계값은 보통 정수 m
            dr = dev(R, Lr)[0]
            if dr <= dv + 0.03:
                L1, dv = float(Lr), dr
            rnd = (R % 50 == 0) * 3 + (R % 10 == 0) * 2 + (R % 5 == 0) + (R % 1 == 0)
            key = (round(dv / 0.02), -rnd)
            if best is None or key < best[0]:
                best = (key, R, L1, dv)
        _, R, L1, dv = best
        ips.append(IP)
        curves.append((R, L1, dv))
    ips.append(Q[-1])
    if corners:
        return None, np.asarray(ips, float), None, notes + [f"곡선 없이 꺾인 점(IP) {corners}개"]
    P_all = np.asarray(ips, float)
    cvs = []
    for i, (R, L1, _) in enumerate(curves, 1):
        cvs.append(Curve(P_all[i - 1], P_all[i], P_all[i + 1], R, _FixedL(crit, L1)))
    al = Alignment(P_all, cvs, crit)
    ss = np.arange(0, al.length, 1.0)
    dmax = float(tree.query(al.xy_at(ss))[0].max())
    for i, c in enumerate(cvs, 1):
        table.append((i, float(c.IP[0]), float(c.IP[1]), math.degrees(abs(c.I)), c.R, c.L, "좌" if c.s > 0 else "우"))
    return al, table, dmax, notes


def _circle_r(X):
    """점들에 원 맞춤(대수적) → 반경."""
    X = np.asarray(X, float)
    c0 = X.mean(0)
    x, y = (X - c0).T
    A = np.column_stack([x, y, np.ones(len(x))])
    bb = x * x + y * y
    sol = np.linalg.lstsq(A, bb, rcond=None)[0]
    return float(math.sqrt(sol[2] + (sol[0] / 2) ** 2 + (sol[1] / 2) ** 2))


def _angle(a, b, c):
    u0, _ = _unit(np.asarray(b) - np.asarray(a))
    u1, _ = _unit(np.asarray(c) - np.asarray(b))
    return math.atan2(u0[0] * u1[1] - u0[1] * u1[0], float(u0 @ u1))


# ====================================================================== 종단
def read_profile(path, dc):
    """반환 dict: s_plan, z_plan (측점 절대값 m, 계획고), s_gl, z_gl (없으면 None), 축척 정보, VIP."""
    doc = open_doc(path)
    layers = _layers_of(doc)
    alt = int(dc.get("alt", 1) or 1)
    cand, how = _pick_layers(layers, dc.get("profile_layer"), PROF_KEYS, f"대안{alt}_계획선", exclude=GROUND_KEYS)
    best = None
    for lay in cand:
        segs = [p for p in (_entity_pts(e) for e in layers[lay]) if p]
        if not segs:
            continue
        alls = []
        for ch, mem in _chain(segs, tol=0.05):
            a = np.asarray(ch, float)
            if np.ptp(a[:, 1]) < 1e-3:              # 수평선(표·격자)은 제외
                continue
            if a[-1, 0] < a[0, 0]:
                a = a[::-1]
            alls.append((a, len(mem)))
        for a, nm in alls:
            sc = np.ptp(a[:, 0])
            if best is None or sc > best[1] * 1.0001:
                best = (lay, sc, a, nm, alls)
        if best and how in ("지정", "대안 번호"):
            break
    if best is None:
        lst = ", ".join(sorted(layers)[:40])
        raise DesignError("[오류] 종단도에서 계획선을 찾지 못했습니다. [설계도면] 탭의 '종단 계획선 레이어'에 "
                          f"레이어 이름을 넣으세요.\n  도면 레이어: {lst}")
    lay, _, PL, nmem, alls = best
    if PL[-1, 0] < PL[0, 0]:
        PL = PL[::-1]
    # 같은 레이어에 가로로 바로 이어지는 조각(단선 구간 등)은 붙임 — 높이 차이가 작으면 그 조각을 위아래로 맞춤
    yr = max(np.ptp(PL[:, 1]), 1e-6)
    joined = []
    while True:
        add = None
        for a, nm in alls:
            if any(a is j for j in joined) or a is best[2] or np.ptp(a[:, 0]) < 0.002 * np.ptp(PL[:, 0]):
                continue
            if abs(a[-1, 0] - PL[0, 0]) <= 0.002 * np.ptp(PL[:, 0]) and abs(a[-1, 1] - PL[0, 1]) <= 0.02 * yr:
                add = ("s", a, nm)
            elif abs(a[0, 0] - PL[-1, 0]) <= 0.002 * np.ptp(PL[:, 0]) and abs(a[0, 1] - PL[-1, 1]) <= 0.02 * yr:
                add = ("e", a, nm)
            if add:
                break
        if not add:
            break
        side, a, nm = add
        joined.append(a)
        nmem += nm
        if side == "s":
            PL = np.vstack([a[:-1] + [0.0, PL[0, 1] - a[-1, 1]], PL])
        else:
            PL = np.vstack([PL, a[1:] + [0.0, PL[-1, 1] - a[0, 1]]])
    if joined:
        log(f"  종단도 계획선: 가로로 이어진 조각 {len(joined)}개를 붙임 (단선·복선 구간 등)")
    keep = np.concatenate([[True], np.diff(np.maximum.accumulate(PL[:, 0])) > 1e-9])
    PL = PL[keep]
    log(f"  종단도 계획선: '{lay}' 레이어 ({how}로 선택), 객체 {nmem}개")
    x0, x1 = PL[0, 0], PL[-1, 0]
    yplan = lambda x: np.interp(x, PL[:, 0], PL[:, 1])
    # ---- 지반선
    GL = None
    gc, ghow = _pick_layers(layers, dc.get("ground_layer"), GROUND_KEYS, "종단_지반선")
    chains = []
    for lay_g in gc[:6]:
        segs = [p for p in (_entity_pts(e) for e in layers[lay_g]) if p]
        for ch, _ in _chain(segs, tol=0.05):
            a = np.asarray(ch, float)
            if a[-1, 0] < a[0, 0]:
                a = a[::-1]
            ov = min(a[:, 0].max(), x1) - max(a[:, 0].min(), x0)
            if ov <= 0.05 * (x1 - x0) or np.ptp(a[:, 1]) < 1e-3:
                continue
            m = (a[:, 0] >= x0) & (a[:, 0] <= x1)
            dy = float(np.median(np.abs(a[m, 1] - yplan(a[m, 0])))) if m.any() else 1e18
            chains.append((dy, ov, a, lay_g))
    if chains:
        chains.sort(key=lambda c: c[0])
        lim = chains[0][0] * 3 + 0.02 * np.ptp(PL[:, 1]) + 1e-6
        use = [c for c in chains if c[0] <= lim]
        pts = np.vstack([c[2] for c in use])
        pts = pts[np.argsort(pts[:, 0], kind="stable")]
        _, ui = np.unique(np.round(pts[:, 0], 6), return_index=True)
        GL = pts[ui]
        log(f"  종단도 지반선: '{use[0][3]}' 레이어 ({ghow}로 선택)")
    # ---- 축척 (글자로 자동, 또는 설정값)
    texts = _texts(doc)
    span = x1 - x0
    ylo = min(PL[:, 1].min(), GL[:, 1].min() if GL is not None else np.inf)
    yhi = max(PL[:, 1].max(), GL[:, 1].max() if GL is not None else -np.inf)
    hx = _calib_x(texts, x0, x1, dc, _vlines(layers, ylo, yhi))
    vy = _calib_y(texts, PL, x0, x1, ylo, yhi, dc)
    ax, bx, hnote = hx
    ay, by, vnote = vy
    s_plan, z_plan = ax * PL[:, 0] + bx, ay * PL[:, 1] + by
    out = {"s": s_plan, "z": z_plan, "layer": lay, "h_note": hnote, "v_note": vnote,
           "s_gl": None, "z_gl": None, "h_scale": ax, "v_scale": ay}
    if GL is not None:
        out["s_gl"], out["z_gl"] = ax * GL[:, 0] + bx, ay * GL[:, 1] + by
    log(f"  가로 축척: {hnote}")
    log(f"  세로 축척: {vnote}")
    out["structures"] = drawn_structures(doc)
    return out


_STRUCT_RE = re.compile(r"(?<![A-Za-z가-힣])((?:TT|T|BR|B|BOX|터널|교량|박스)[^=]{0,20}?)\s*L\s*=\s*([\d,]+(?:\.\d+)?)", re.I)


def drawn_structures(doc):
    """종단도의 구조물 표기 'TT2 L = 1166.89' + 바로 옆 측점 '(현)1km260.00' → [{name, kind(1 교량·2 터널), s0, s1}]."""
    by = {}
    for e in doc.modelspace().query("TEXT MTEXT"):
        try:
            txt = (e.dxf.text if e.dxftype() == "TEXT" else e.plain_text()).strip()
            q = (float(e.dxf.insert.x), float(e.dxf.insert.y))
            h = float(e.dxf.get("height", 0) or e.dxf.get("char_height", 0) or 1.0)
        except Exception:
            continue
        if txt:
            by.setdefault(e.dxf.layer, []).append((txt, q, h))
    out = []
    for lay, items in by.items():
        stas = [(v, q) for txt, q, _ in items for v in [_sta_value(txt)] if v is not None and not _STRUCT_RE.search(txt)]
        for txt, q, h in items:
            m = _STRUCT_RE.search(txt)
            if not m or not stas:
                continue
            L = float(m.group(2).replace(",", ""))
            d = [math.hypot(q[0] - sq[0], q[1] - sq[1]) for _, sq in stas]
            k = int(np.argmin(d))
            if L <= 0 or d[k] > 6 * max(h, 1.0):
                continue
            nm = m.group(1).strip()
            kind = 2 if re.match(r"(T|터널|BOX|박스)", nm, re.I) else 1
            out.append({"name": nm, "kind": kind, "s0": stas[k][0], "s1": stas[k][0] + L, "layer": lay})
    out.sort(key=lambda d_: d_["s0"])
    return out


def _calib_x(texts, x0, x1, dc, vlines=()):
    span = x1 - x0
    hs = float(dc.get("h_scale") or 0)
    ref = dc.get("ref_point") or []
    if hs > 0 and len(ref) >= 4:
        a = hs
        return a, float(ref[2]) - a * float(ref[0]), f"설정값 (도면 1 = {a:g}m, 기준점 X {ref[0]:g} = 측점 {ref[2]:g})"
    pts = [(x, _sta_value(t)) for x, y, t, _ in texts if x0 - 0.05 * span <= x <= x1 + 0.05 * span]
    pts = [(x, v) for x, v in pts if v is not None]
    if len(pts) >= 2:
        A = np.array(pts)
        tol = max(2.0, 0.0015 * span)
        fit = _ransac_line(A[:, 0], A[:, 1], tol)
        if fit and fit[2] >= 2 and fit[0] > 0:
            a = _snap(fit[0]) if hs <= 0 else hs
            inl = np.abs(A[:, 1] - (fit[0] * A[:, 0] + fit[1])) <= tol
            b = float(np.median(A[inl, 1] - a * A[inl, 0]))
            c, nc = _grid_anchor(texts, vlines, a, b, 3 * tol)
            extra = ""
            if nc:
                b += c
                extra = f", 측점 눈금선 {nc}개로 위치 {c:+.1f}m 보정"
            return a, b, (f"측점 글자 {int(inl.sum())}개로 맞춤{extra} (도면 1 = {a:g}m, "
                          f"도면 X {x0:,.1f} = 측점 {a * x0 + b:,.2f}m)")
    a = hs if hs > 0 else 1.0
    s0 = float(dc.get("start_station", -1) or 0)
    s0 = max(s0, 0.0)
    return a, s0 - a * x0, (f"측점 글자를 찾지 못해 도면 1 = {a:g}m, 계획선 왼쪽 끝 = 측점 {s0:g}m 로 둠"
                            " — 다르면 [설계도면] 탭의 가로 축척·기준점을 넣으세요")


_KM_RE = re.compile(r"^\s*(?:STA\.?\s*)?(\d{1,3})\s*(?:km|KM|Km|k|K)\s*$")


def _vlines(layers, ylo, yhi):
    """종단도의 세로선 x (측점 눈금선 후보)."""
    xs = []
    for ents in layers.values():
        for e in ents:
            if e.dxftype() != "LINE":
                continue
            a, b = e.dxf.start, e.dxf.end
            if abs(a.x - b.x) < 1e-3 and abs(a.y - b.y) > 1.0:
                xs.append(float(a.x))
    return np.unique(np.round(xs, 3))


def _grid_anchor(texts, vlines, a, b, lim):
    """'1km'·'12k000' 같은 측점 글자 바로 옆 세로 눈금선 = 그 측점 → 가로 위치 보정량. 반환 (보정 m, 맞은 개수)."""
    vl = np.asarray(vlines, float)
    if len(vl) < 3:
        return 0.0, 0
    cs = []
    for x, y, txt, h in texts:
        m = _KM_RE.match(txt)
        v = float(m.group(1)) * 1000.0 if m else _sta_value(txt)
        if v is None:
            continue
        i = int(np.argmin(np.abs(vl - x)))
        if abs(vl[i] - x) > max(4.0 * (h or 1.0), 1e-6) * 2:
            continue
        cs.append(v - (a * vl[i] + b))
    if len(cs) < 3:
        return 0.0, 0
    cs = np.array(cs)
    cs = cs[np.abs(cs) <= lim]
    if len(cs) < 3:
        return 0.0, 0
    best = max(cs, key=lambda c: (np.abs(cs - c) <= 1.0).sum())
    m = np.abs(cs - best) <= 1.0
    if m.sum() < 3:
        return 0.0, 0
    return float(np.median(cs[m])), int(m.sum())


def _ransac_line(x, y, tol, max_pairs=40000):
    """측점 글자 (x, 측점) 중 한 직선에 가장 많이 놓이는 것들 (구간 길이 글자 같은 잡음 제외). 반환 (a, b, 개수) 또는 None."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    n = len(x)
    if n < 2:
        return None
    if n * (n - 1) // 2 <= max_pairs:
        I, J = np.triu_indices(n, 1)
    else:
        rng = np.random.default_rng(0)
        I, J = rng.integers(0, n, max_pairs), rng.integers(0, n, max_pairs)
    dx = x[J] - x[I]
    ok = np.abs(dx) > 1e-9
    I, J, dx = I[ok], J[ok], dx[ok]
    a = (y[J] - y[I]) / dx
    ok = (a > 1e-3) & (a < 1e3)
    I, J, a = I[ok], J[ok], a[ok]
    if not len(a):
        return None
    b = y[I] - a * x[I]
    best = None
    for k in range(0, len(a), 2000):
        R = np.abs(y[None, :] - (a[k:k + 2000, None] * x[None, :] + b[k:k + 2000, None]))
        cnt = (R <= tol).sum(1)
        err = np.where(R <= tol, R, 0).sum(1)
        q = int(np.lexsort((err, -cnt))[0])
        if best is None or (cnt[q], -err[q]) > (best[0], -best[1]):
            best = (int(cnt[q]), float(err[q]), float(a[k + q]), float(b[k + q]))
    cnt, _, a0, b0 = best
    m = np.abs(y - (a0 * x + b0)) <= tol
    if m.sum() >= 2 and np.ptp(x[m]) > 0:
        a0, b0 = np.polyfit(x[m], y[m], 1)
    return float(a0), float(b0), int(m.sum())


def _calib_y(texts, PL, x0, x1, ylo, yhi, dc):
    span = x1 - x0
    vs = float(dc.get("v_scale") or 0)
    ref = dc.get("ref_point") or []
    if vs > 0 and len(ref) >= 4:
        a = 1.0 / vs
        return a, float(ref[3]) - a * float(ref[1]), f"설정값 (표고 1m = 도면 {vs:g}, 기준점 Y {ref[1]:g} = EL {ref[3]:g})"
    yplan = lambda x: np.interp(x, PL[:, 0], PL[:, 1])
    hgt = ylo, yhi
    pad = 0.35 * max(yhi - ylo, 1e-6)
    cands = []
    # (1) 하단 표 '계획고' 행: 측점 위치의 계획고 숫자
    rows = [(y, h) for x, y, t, h in texts if re.sub(r"\s", "", t) in ("계획고", "계획고(m)", "F.H", "FH", "시공기면고", "레일면고")]
    for ry, rh in rows:
        tol = max(rh, 1e-6) * 0.9 if rh else 0.01 * span
        pts = []
        for x, y, t, _ in texts:
            if abs(y - ry) <= tol and x0 - 1e-6 <= x <= x1 + 1e-6:
                m = _NUM_RE.match(t)
                if m and abs(x - min(x0, x)) >= 0:
                    pts.append((float(yplan(x)), float(m.group(1))))
        if len(pts) >= 3:
            A = np.array(pts)
            fit = _robust_line(A[:, 0], A[:, 1], max(0.02, 0.001 * np.ptp(A[:, 1])))
            if fit and fit[0] > 0:
                cands.append((fit[2], 3, fit, "하단 표 '계획고' 숫자", A))
    # (2) 표고 눈금: 계획선 왼쪽/오른쪽에 세로로 늘어선 숫자
    cols = {}
    for x, y, t, _ in texts:
        if not (ylo - pad <= y <= yhi + pad):
            continue
        if x0 + 0.03 * span < x < x1 - 0.03 * span:
            continue
        m = _NUM_RE.match(t)
        if not m:
            continue
        key = round(x / max(0.004 * span, 1e-6))
        cols.setdefault(key, []).append((y, float(m.group(1))))
    for key, pts in cols.items():
        if len(pts) < 3:
            continue
        A = np.array(pts)
        if np.ptp(A[:, 1]) <= 0:
            continue
        fit = _robust_line(A[:, 0], A[:, 1], max(0.01, 0.002 * np.ptp(A[:, 1])))
        if fit and fit[0] > 0 and fit[2] >= 3:
            cands.append((fit[2], 2, fit, "표고 눈금 숫자", A))
    # (3) EL 글자
    pts = []
    for x, y, t, _ in texts:
        if x0 <= x <= x1:
            m = _EL_RE.search(t)
            if m:
                pts.append((float(yplan(x)), float(m.group(1))))
    if len(pts) >= 3:
        A = np.array(pts)
        fit = _robust_line(A[:, 0], A[:, 1], max(0.5, 0.01 * np.ptp(A[:, 1])))
        if fit and fit[0] > 0:
            cands.append((fit[2], 1, fit, "VIP 'EL' 글자", A))
    if cands:
        cands.sort(key=lambda c: (-min(c[0], 8), -c[1], c[2][3]))
        n_, _, fit, how, A = cands[0]
        a = 1.0 / _snap(1.0 / fit[0]) if vs <= 0 else 1.0 / vs
        inl = np.abs(A[:, 1] - (fit[0] * A[:, 0] + fit[1])) <= max(0.5, 0.01 * np.ptp(A[:, 1]))
        b = float(np.median(A[inl, 1] - a * A[inl, 0])) if inl.any() else fit[1]
        return a, b, f"{how} {n_}개로 맞춤 (표고 1m = 도면 {1 / a:g}, 도면 Y {PL[0, 1]:,.2f} = EL {a * PL[0, 1] + b:,.2f})"
    raise DesignError("[오류] 종단도의 세로 축척(표고)을 글자로 찾지 못했습니다. [설계도면] 탭에\n"
                      "  '세로 축척'(표고 1m 가 도면에서 몇 단위인지, 예: 10)과\n"
                      "  '기준점'(도면 X, 도면 Y, 그 점의 측점 m, 표고 m)을 넣으세요.")


def extract_vips(s, z, min_run=20.0, tol=2e-5):
    """계획선 꼭짓점 (s, z) → VIP (ks, zs) 와 구간 기울기. 기울기 일정 구간의 연장 교점."""
    s, z = np.asarray(s, float), np.asarray(z, float)
    ds = np.diff(s)
    ok = ds > 1e-6
    sa, sb, za, zb = s[:-1][ok], s[1:][ok], z[:-1][ok], z[1:][ok]
    g = (zb - za) / (sb - sa)
    runs = []                                   # [s0, s1, 기울기, 기준점 s, z]
    for i in range(len(g)):
        if runs and abs(g[i] - runs[-1][2]) < tol:
            r = runs[-1]
            L0, L1 = r[1] - r[0], sb[i] - sa[i]
            r[2] = (r[2] * L0 + g[i] * L1) / (L0 + L1)
            r[1] = sb[i]
        else:
            runs.append([sa[i], sb[i], g[i], sa[i], za[i]])
    lines = [r for r in runs if r[1] - r[0] >= min_run]
    if not lines:
        lines = [max(runs, key=lambda r: r[1] - r[0])]
    # 같은 기울기 연속 병합
    merged = [lines[0]]
    for r in lines[1:]:
        if abs(r[2] - merged[-1][2]) < 5e-5:
            merged[-1][1] = r[1]
        else:
            merged.append(r)
    lines = merged
    zl = lambda r, x: r[4] + r[2] * (x - r[3])
    # 기울기 구간 직선의 절편을 그 구간 꼭짓점으로 다시 맞춤 (최소제곱)
    for r in lines:
        m = (s >= r[0] - 1e-6) & (s <= r[1] + 1e-6)
        if m.sum() >= 2:
            r[3], r[4] = float(s[m].mean()), float((z[m] - r[2] * (s[m] - s[m].mean())).mean())
    ks, zs = [s[0]], [zl(lines[0], s[0])]
    for r0, r1 in zip(lines[:-1], lines[1:]):
        dg = r1[2] - r0[2]
        x = (r1[4] - r1[2] * r1[3] - r0[4] + r0[2] * r0[3]) / (r0[2] - r1[2]) if abs(dg) > 1e-12 else (r0[1] + r1[0]) / 2
        if not (r0[0] < x < r1[1]):
            x = (r0[1] + r1[0]) / 2
        ks.append(x)
        zs.append(zl(r0, x))
    ks.append(s[-1])
    zs.append(zl(lines[-1], s[-1]))
    return np.array(ks), np.array(zs)
