"""수치지형도(DXF) 등고선·표고점 → DEM 생성, 도면 제어점(시점·종점·회피구역) 읽기."""
import fnmatch
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import ezdxf
from ezdxf import recover
from scipy import ndimage
from scipy.interpolate import griddata


def log(msg):
    print(msg, flush=True)


def _match(name, pats):
    n = name.upper()
    return any(fnmatch.fnmatchcase(n, p.upper()) for p in pats)


# ---------------------------------------------------------------- 파일 처리
def expand_files(items, base):
    out = []
    for it in items:
        p = Path(it)
        if not p.is_absolute():
            p = Path(base) / p
        if p.is_dir():
            out += sorted(p.glob("*.dxf")) + sorted(p.glob("*.dwg"))
        elif any(ch in p.name for ch in "*?"):
            out += sorted(p.parent.glob(p.name))
        else:
            out.append(p)
    seen, res = set(), []
    for p in out:
        k = str(p.resolve()).lower()
        if k not in seen:
            seen.add(k)
            res.append(p)
    return res


def find_oda(cfg_path):
    cands = [cfg_path] if cfg_path else []
    for root in (r"C:\Program Files\ODA", r"C:\Program Files (x86)\ODA"):
        if os.path.isdir(root):
            cands += [str(p) for p in Path(root).glob("*/ODAFileConverter.exe")]
    for c in cands:
        if c and os.path.isfile(c):
            return c
    return None


def dwg_to_dxf(path, cache_dir, oda):
    out = Path(cache_dir) / (path.stem + "_변환.dxf")
    if out.exists() and out.stat().st_mtime >= path.stat().st_mtime:
        return out
    log(f"  DWG → DXF 변환: {path.name}")
    with tempfile.TemporaryDirectory() as tin, tempfile.TemporaryDirectory() as tout:
        shutil.copy2(path, Path(tin) / path.name)
        subprocess.run([oda, tin, tout, "ACAD2018", "DXF", "0", "1", "*.DWG"], check=True, timeout=1800)
        res = list(Path(tout).glob("*.dxf"))
        if not res:
            raise RuntimeError(f"DWG 변환 실패: {path}")
        shutil.move(str(res[0]), str(out))
    return out


def open_doc(path):
    try:
        return ezdxf.readfile(str(path))
    except ezdxf.DXFStructureError:
        doc, _ = recover.readfile(str(path))
        return doc


# ---------------------------------------------------------------- 등고선 추출
def _densify(arr, step):
    if len(arr) < 2:
        return arr
    seg = np.diff(arr, axis=0)
    d = np.hypot(seg[:, 0], seg[:, 1])
    if d.max() <= step:
        return arr
    out = [arr[:1]]
    for i in range(len(seg)):
        n = max(1, int(math.ceil(d[i] / step)))
        t = np.arange(1, n + 1) / n
        out.append(arr[i] + seg[i] * t[:, None])
    return np.vstack(out)


def extract_points(doc, contour_pats, spot_pats, step):
    chunks, stats = [], {}
    for e in doc.modelspace():
        try:
            lay = e.dxf.layer
            t = e.dxftype()
            arr = None
            if _match(lay, contour_pats):
                if t == "LWPOLYLINE":
                    pts = np.array([(p[0], p[1]) for p in e.get_points("xy")], float)
                    if len(pts) == 0:
                        continue
                    if e.closed:
                        pts = np.vstack([pts, pts[:1]])
                    arr = np.column_stack([pts, np.full(len(pts), float(e.dxf.elevation))])
                elif t == "POLYLINE":
                    arr = np.array([tuple(v.dxf.location) for v in e.vertices], float)
                    if len(arr) == 0:
                        continue
                    if e.is_2d_polyline:
                        arr[:, 2] = e.dxf.elevation.z
                    if e.is_closed:
                        arr = np.vstack([arr, arr[:1]])
                elif t == "LINE":
                    arr = np.array([tuple(e.dxf.start), tuple(e.dxf.end)], float)
                elif t == "SPLINE":
                    arr = np.array([tuple(p) for p in e.flattening(step / 2)], float)
                if arr is not None:
                    arr = _densify(arr, step)
            elif spot_pats and _match(lay, spot_pats):
                p = None
                if t == "POINT":
                    p = tuple(e.dxf.location)
                elif t == "INSERT":
                    p = tuple(e.dxf.insert)
                elif t in ("TEXT", "MTEXT"):
                    txt = e.dxf.text if t == "TEXT" else e.plain_text()
                    try:
                        zt = float(txt.strip())
                        v = e.dxf.insert
                        p = (v.x, v.y, zt)
                    except ValueError:
                        p = None
                if p is not None and p[2] != 0:
                    arr = np.array([p], float)
            if arr is not None and len(arr):
                chunks.append(arr)
                stats[lay] = stats.get(lay, 0) + 1
        except Exception:
            continue
    pts = np.vstack(chunks) if chunks else np.zeros((0, 3))
    return pts, stats


def inspect_layers(path):
    """도면의 레이어별 객체수·Z 범위 출력 (레이어 설정 확인용)."""
    doc = open_doc(path)
    info = {}
    for e in doc.modelspace():
        try:
            lay = e.dxf.layer
            z = None
            t = e.dxftype()
            if t == "LWPOLYLINE":
                z = float(e.dxf.elevation)
            elif t == "POLYLINE":
                vs = list(e.vertices)
                z = vs[0].dxf.location.z if vs else None
                if e.is_2d_polyline:
                    z = e.dxf.elevation.z
            elif t in ("POINT",):
                z = e.dxf.location.z
            elif t == "LINE":
                z = e.dxf.start.z
            d = info.setdefault(lay, {"n": 0, "types": set(), "zmin": None, "zmax": None})
            d["n"] += 1
            d["types"].add(t)
            if z is not None:
                d["zmin"] = z if d["zmin"] is None else min(d["zmin"], z)
                d["zmax"] = z if d["zmax"] is None else max(d["zmax"], z)
        except Exception:
            continue
    log(f"{'레이어':<24}{'객체수':>8}  {'Z최소':>9} {'Z최대':>9}  종류")
    for lay in sorted(info):
        d = info[lay]
        zr = (f"{d['zmin']:9.2f} {d['zmax']:9.2f}" if d["zmin"] is not None else f"{'-':>9} {'-':>9}")
        log(f"{lay:<24}{d['n']:>8}  {zr}  {','.join(sorted(d['types']))}")


# ---------------------------------------------------------------- DEM
class DEM:
    def __init__(self, x0, y0, res, Z, valid):
        self.x0, self.y0, self.res = float(x0), float(y0), float(res)
        self.Z = Z
        self.valid = valid

    @property
    def ny(self):
        return self.Z.shape[0]

    @property
    def nx(self):
        return self.Z.shape[1]

    @property
    def extent(self):
        return (self.x0, self.y0, self.x0 + (self.nx - 1) * self.res, self.y0 + (self.ny - 1) * self.res)

    def sample(self, x, y):
        r = (np.asarray(y, float) - self.y0) / self.res
        c = (np.asarray(x, float) - self.x0) / self.res
        return ndimage.map_coordinates(self.Z, [r, c], order=1, mode="nearest")

    def is_valid(self, x, y):
        r = np.rint((np.asarray(y, float) - self.y0) / self.res).astype(int)
        c = np.rint((np.asarray(x, float) - self.x0) / self.res).astype(int)
        ok = (r >= 0) & (r < self.ny) & (c >= 0) & (c < self.nx)
        out = np.zeros(r.shape, bool)
        out[ok] = self.valid[r[ok], c[ok]]
        return out


def build_dem(P, res):
    x, y, z = P[:, 0], P[:, 1], P[:, 2]
    q = res * 0.5
    kx = np.floor((x - x.min()) / q).astype(np.int64)
    ky = np.floor((y - y.min()) / q).astype(np.int64)
    _, idx = np.unique(kx * (ky.max() + 1) + ky, return_index=True)
    x, y, z = x[idx], y[idx], z[idx]
    x0 = math.floor(x.min() / res) * res
    y0 = math.floor(y.min() / res) * res
    gx = np.arange(x0, x.max() + res, res)
    gy = np.arange(y0, y.max() + res, res)
    GX, GY = np.meshgrid(gx, gy)
    log(f"  DEM 보간: 점 {len(x):,}개 → 격자 {len(gx)}×{len(gy)} ({res:g}m)")
    Z = griddata((x, y), z, (GX, GY), method="linear")
    valid = ~np.isnan(Z)
    if (~valid).any():
        ind = ndimage.distance_transform_edt(~valid, return_distances=False, return_indices=True)
        Z = Z[tuple(ind)]
    return DEM(x0, y0, res, Z.astype(np.float32), valid)


# ---------------------------------------------------------------- 제어점
def _entity_point(e):
    t = e.dxftype()
    if t == "POINT":
        v = e.dxf.location
    elif t == "CIRCLE":
        v = e.dxf.center
    elif t in ("INSERT", "TEXT", "MTEXT"):
        v = e.dxf.insert
    else:
        return None
    return [float(v.x), float(v.y)]


def _entity_polygon(e):
    t = e.dxftype()
    if t == "LWPOLYLINE":
        pts = [(float(p[0]), float(p[1])) for p in e.get_points("xy")]
    elif t == "POLYLINE":
        pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
    elif t == "CIRCLE":
        c, r = e.dxf.center, e.dxf.radius
        pts = [(c.x + r * math.cos(a), c.y + r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 65)[:-1]]
    else:
        return None
    return pts if len(pts) >= 3 else None


def _entity_line(e):
    """LINE·열린 폴리선의 꼭짓점 (시점 → 종점, 그린 순서)."""
    t = e.dxftype()
    if t == "LINE":
        s, d = e.dxf.start, e.dxf.end
        return [(float(s.x), float(s.y)), (float(d.x), float(d.y))]
    if t == "LWPOLYLINE":
        if e.closed:
            return None
        pts = [(float(p[0]), float(p[1])) for p in e.get_points("xy")]
    elif t == "POLYLINE":
        if e.is_closed or not (e.is_2d_polyline or e.is_3d_polyline):
            return None
        pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
    else:
        return None
    return pts if len(pts) >= 2 else None


def _route_layers(cc):
    v = cc.get("layer_route", ["선형_노선", "0"])
    return [v] if isinstance(v, str) else list(v)


# ---------------------------------------------------------------- 노선 선·정거장 표시 자동 인식
# 사람마다 정거장을 다르게 표시하므로(짧은 가로선, 원, 블록, 점, 사각형, 역명 글자만 등) 노선 선 주변에서 모두 찾습니다.
_STA_LAYER = re.compile(r"정거장|정차장|STATION|역명|역사|^역|_역|역_|^STA", re.I)
_STA_TEXT = re.compile(r"(역|정거장|정차장|신호장|STA\.?|STATION)\s*(\(.*\))?\s*$|^\s*STA", re.I)
_NOT_NAME = re.compile(r"^[\s\d.,+~:/()kKmM-]*$")      # 측점·숫자·좌표 같은 글자는 역명으로 쓰지 않음


def _plen(pts):
    return float(sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:])))


def _chain(segs, tol=1.0):
    """끝점이 맞닿은 선들을 이어 하나의 노선으로 (여러 LINE 으로 나눠 그린 경우). 그린 순서의 방향 유지."""
    segs = [list(s) for s in segs]
    used = [False] * len(segs)
    out = []
    near = lambda a, b: math.hypot(a[0] - b[0], a[1] - b[1]) <= tol
    for i in range(len(segs)):
        if used[i]:
            continue
        used[i] = True
        ch, members = list(segs[i]), [i]
        grown = True
        while grown:
            grown = False
            for j in range(len(segs)):
                if used[j]:
                    continue
                s = segs[j]
                if near(ch[-1], s[0]):
                    ch += s[1:]
                elif near(ch[-1], s[-1]):
                    ch += s[::-1][1:]
                elif near(ch[0], s[-1]):
                    ch = s[:-1] + ch
                elif near(ch[0], s[0]):
                    ch = s[::-1][:-1] + ch
                else:
                    continue
                used[j] = True
                members.append(j)
                grown = True
        out.append((ch, members))
    return out


def _project(R, cum, p):
    """점 p 를 노선(꼭짓점 R)에 투영 → (거리, 측점, 발점)."""
    a, b = R[:-1], R[1:]
    ab = b - a
    t = np.clip(((p - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    foot = a + ab * t[:, None]
    d = np.hypot(*(foot - p).T)
    i = int(np.argmin(d))
    return float(d[i]), float(cum[i] + t[i] * math.hypot(*ab[i])), foot[i]


def _cross(R, cum, s):
    """짧은 선 s 가 노선과 만나는 점 (측점, 점) 또는 None. 노선과 거의 나란한 선은 제외."""
    p, q = np.asarray(s[0], float), np.asarray(s[-1], float)
    best = None
    for i in range(len(R) - 1):
        a, b = R[i], R[i + 1]
        r, u = b - a, q - p
        den = r[0] * u[1] - r[1] * u[0]
        nr, nu = math.hypot(*r), math.hypot(*u)
        if nr < 1e-9 or nu < 1e-9 or abs(den) / (nr * nu) < 0.5:       # 30° 미만 → 나란한 선
            continue
        w = p - a
        t = (w[0] * u[1] - w[1] * u[0]) / den
        v = (w[0] * r[1] - w[1] * r[0]) / den
        tol_t, tol_v = 30.0 / nr, 30.0 / nu                            # 30m 못 미치거나 넘친 것도 인정
        if -tol_t <= t <= 1 + tol_t and -tol_v <= v <= 1 + tol_v:
            t = min(max(t, 0.0), 1.0)
            pt = a + r * t
            best = (float(cum[i] + t * nr), pt)
            break
    return best


def _auto_stations(R, marks, texts, members_used, tol=200.0, pair_gap=400.0):
    """노선 R 주변의 표시들을 정거장으로. 반환: [{'name','xy','by'}], 인식 내역."""
    R = np.asarray(R, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(R, axis=0).T))])
    L = cum[-1]
    cands = []                                   # (측점, xy, 방식)
    for m in marks:
        kind = m[0]
        if kind == "pt":
            d, sv, _ = _project(R, cum, np.asarray(m[1], float))
            if d <= tol:
                cands.append((sv, list(m[1]), m[2]))
        elif kind == "seg":
            # 정거장 표시용 짧은 선: 곧은 선(꼭짓점 4개 이하) 300m 이하만. 구불구불한 지형 선은 제외
            if m[2] in members_used or len(m[1]) > 4 or _plen(m[1]) > 300:
                continue
            c = _cross(R, cum, m[1])
            if c:
                cands.append((c[0], [float(c[1][0]), float(c[1][1])], "짧은 선"))
        elif kind == "poly":
            d, sv, _ = _project(R, cum, np.asarray(m[1], float))
            if d <= tol and m[2] <= 1000:
                cands.append((sv, list(m[1]), "도형"))
    # 표시 없이 역명 글자만 쓴 경우: 역명처럼 보이는 글자를 노선에 투영
    named = [(np.asarray(xy, float), t) for xy, t in texts if not _NOT_NAME.match(t)]
    for xy, t in named:
        if not _STA_TEXT.search(t):
            continue
        d, sv, foot = _project(R, cum, xy)
        if d <= 2.5 * tol and not any(abs(sv - c[0]) <= 300 for c in cands):
            cands.append((sv, [float(foot[0]), float(foot[1])], "역명 글자"))
    cands.sort(key=lambda c: c[0])
    # 같은 역을 여러 방식으로 표시한 경우(원 + 가로선 등) 하나로
    groups = []
    for c in cands:
        if groups and c[0] - groups[-1][-1][0] <= 150:
            groups[-1].append(c)
        else:
            groups.append([c])
    items = []
    for g in groups:
        pri = {"짧은 선": 0, "원": 1, "점": 1, "블록": 1, "도형": 2, "역명 글자": 3}
        sv, xy, how = min(g, key=lambda c: pri.get(c[2], 9))
        p = np.asarray(xy, float)
        name, best = None, None
        for q, t in named:                       # 가장 가까운 글자(역명처럼 보이면 우선)를 이름으로
            d = math.hypot(*(q - p)) * (0.5 if _STA_TEXT.search(t) else 1.0)
            if d <= 600 and (best is None or d < best):
                name, best = t.strip(), d
        items.append({"sv": sv, "xy": [float(xy[0]), float(xy[1])], "by": how, "name": name})

    merged, notes = items, []          # 표시 하나 = 정거장 하나 (짧은 선은 노선과 만나는 점이 정거장 중심)
    out, by = [], {}
    for k, m in enumerate(merged, 1):
        sv = m["sv"]
        nm = m["name"] or ("시점" if sv < 50 else "종점" if sv > L - 50 else f"정거장{k}")
        d = {"name": nm, "xy": m["xy"], "by": m["by"]}
        if "span" in m:
            d["span"] = m["span"]
        out.append(d)
        by[m["by"]] = by.get(m["by"], 0) + 1
    return out, by, notes


def read_features(docs, st):
    """노선 통과 분석용 지물: 도로·철도·하천 선, 건물 외곽(닫힌 폴리선). 블록 안 객체는 제외."""
    pats = {k: list(st.get(k + "_layers", []) or []) for k in ("road", "rail", "river", "building")}
    out = {k: [] for k in pats}
    for doc in docs:
        for e in doc.modelspace():
            try:
                lay = e.dxf.layer
            except Exception:
                continue
            kind = next((k for k, p in pats.items() if p and _match(lay, p)), None)
            if kind is None:
                continue
            t = e.dxftype()
            if kind == "building":
                pg = _entity_polygon(e)
                if pg:
                    out[kind].append([[round(x, 2), round(y, 2)] for x, y in pg])
                continue
            if t == "LINE":
                s, d = e.dxf.start, e.dxf.end
                pts = [(s.x, s.y), (d.x, d.y)]
            elif t == "LWPOLYLINE":
                pts = [(p[0], p[1]) for p in e.get_points("xy")]
                if e.closed and pts:
                    pts.append(pts[0])
            elif t == "POLYLINE" and (e.is_2d_polyline or e.is_3d_polyline):
                pts = [(v.dxf.location.x, v.dxf.location.y) for v in e.vertices]
                if e.is_closed and pts:
                    pts.append(pts[0])
            else:
                continue
            if len(pts) >= 2:
                out[kind].append([[round(float(x), 2), round(float(y), 2)] for x, y in pts])
    return out


def read_controls(docs, cc):
    res = {"start": None, "end": None, "via": [], "avoid": [], "caution": [], "stations": []}
    st_pts, st_txt = [], []
    route_lays = _route_layers(cc)
    lines = []           # 노선 레이어의 열린 선 (레이어 우선순위, 꼭짓점)
    marks, texts = [], []   # 정거장 자동 인식 후보 (노선 레이어 + 정거장처럼 보이는 레이어)
    for doc in docs:
        for e in doc.modelspace():
            try:
                lay = e.dxf.layer
            except Exception:
                continue
            on_route = lay in route_lays
            if on_route or (lay != cc.get("layer_station") and _STA_LAYER.search(lay)):
                t = e.dxftype()
                pts = _entity_line(e)
                if pts:
                    if on_route:
                        lines.append((route_lays.index(lay), pts, lay))
                        marks.append(("seg", pts, len(lines) - 1))
                    else:
                        marks.append(("seg", pts, None))
                elif t in ("CIRCLE", "ARC", "ELLIPSE"):
                    c = e.dxf.center
                    marks.append(("pt", [float(c.x), float(c.y)], "원"))
                elif t == "POINT":
                    marks.append(("pt", _entity_point(e), "점"))
                elif t == "INSERT":
                    marks.append(("pt", _entity_point(e), "블록"))
                elif t in ("TEXT", "MTEXT"):
                    txt = (e.dxf.text if t == "TEXT" else e.plain_text()).strip()
                    if txt:
                        v = e.dxf.insert
                        texts.append(([float(v.x), float(v.y)], txt))
                else:
                    pg = _entity_polygon(e)
                    if pg:
                        a = np.asarray(pg)
                        marks.append(("poly", a.mean(0).tolist(), float(np.ptp(a, 0).max())))
                if on_route:
                    continue
            if lay == cc.get("layer_station"):
                t = e.dxftype()
                if t in ("TEXT", "MTEXT"):
                    txt = (e.dxf.text if t == "TEXT" else e.plain_text()).strip()
                    v = e.dxf.insert
                    if txt:
                        st_txt.append(([float(v.x), float(v.y)], txt))
                else:
                    p = _entity_point(e)
                    if p:
                        st_pts.append(p)
            elif lay == cc["layer_start"] and res["start"] is None:
                res["start"] = _entity_point(e)
            elif lay == cc["layer_end"] and res["end"] is None:
                res["end"] = _entity_point(e)
            elif lay == cc["layer_via"]:
                p = _entity_point(e)
                if p:
                    res["via"].append(p)
            elif lay == cc["layer_avoid"]:
                p = _entity_polygon(e)
                if p:
                    res["avoid"].append(p)
            elif lay == cc["layer_caution"]:
                p = _entity_polygon(e)
                if p:
                    res["caution"].append(p)
    # 정거장: 점/원 + 가장 가까운 문자(역명). 점이 없으면 문자 위치를 정거장으로 사용
    if st_pts:
        for k, p in enumerate(st_pts, 1):
            name = f"정거장{k}"
            if st_txt:
                d = [math.hypot(q[0] - p[0], q[1] - p[1]) for q, _ in st_txt]
                j = int(np.argmin(d))
                if d[j] <= 1000:
                    name = st_txt[j][1]
            res["stations"].append({"name": name, "xy": p})
    else:
        res["stations"] = [{"name": t, "xy": q} for q, t in st_txt]
    # 노선 선: 끝이 맞닿은 선은 잇고, 우선 레이어 → 가장 긴 것
    route = None
    if lines:
        best = None
        for pri in sorted({p for p, _, _ in lines}):
            idx = [i for i, (p, _, _) in enumerate(lines) if p == pri]
            for ch, mem in _chain([lines[i][1] for i in idx]):
                L = _plen(ch)
                if L > 0 and (best is None or L > best[0]):
                    best = (L, ch, {idx[m] for m in mem}, lines[idx[0]][2])
            if best:
                break
        route = best
    # 시·종점 점이 없으면 노선 선의 양 끝을 사용
    if route and (res["start"] is None or res["end"] is None):
        L, ch, mem, lay = route
        if res["start"] is None:
            res["start"] = list(ch[0])
        if res["end"] is None:
            res["end"] = list(ch[-1])
        n_ch = len(mem)
        res["route_note"] = (f"'{lay}' 레이어의 선(길이 {L / 1000:.2f}km"
                             + (f", 선 {n_ch}개를 이어서" if n_ch > 1 else "") + ") 양 끝을 시·종점으로 사용")
    # 정거장 레이어에 아무것도 없으면 노선 선 주변의 표시(짧은 선·원·블록·점·도형·역명 글자)로 자동 인식
    if route and not res["stations"] and cc.get("station_auto", True):
        sts, by, notes = _auto_stations(route[1], marks, texts, route[2])
        if sts:
            res["stations"] = [{k: s[k] for k in ("name", "xy", "span") if k in s} for s in sts]
            res["station_note"] = (f"정거장 자동 인식 {len(sts)}개 ("
                                   + ", ".join(f"{k} {v}" for k, v in by.items()) + "): "
                                   + ", ".join(s["name"] for s in sts)
                                   + ("".join(f"\n    · {n}" for n in notes)))
    if route:
        res["route"] = [[float(x), float(y)] for x, y in route[1]]
    return res


# ---------------------------------------------------------------- 통합 로드
def load_terrain(cfg, cache_dir):
    ic, cc = cfg["input"], cfg["control"]
    base = cfg["_base"]
    files = expand_files(ic["terrain_files"], base)
    if ic.get("control_file"):
        files_ctrl = expand_files([ic["control_file"]], base)
    else:
        files_ctrl = []
    if not files:
        raise SystemExit("[오류] config.toml 의 terrain_files 에 지형도 파일을 지정하세요.")
    missing = [str(f) for f in files + files_ctrl if not f.exists()]
    if missing:
        raise SystemExit("[오류] 파일이 없습니다:\n  " + "\n  ".join(missing))

    oda = None

    def to_dxf(p):
        nonlocal oda
        if p.suffix.lower() == ".dwg":
            oda = oda or find_oda(ic.get("oda_converter"))
            if not oda:
                raise SystemExit("[오류] DWG 는 직접 읽을 수 없습니다. AutoCAD 에서 DXF 로 저장(SAVEAS → DXF)하거나 "
                                 "ODA File Converter 경로를 oda_converter 에 지정하세요.")
            return dwg_to_dxf(p, cache_dir, oda)
        return p

    files = [to_dxf(p) for p in files]
    files_ctrl = [to_dxf(p) for p in files_ctrl]
    res = float(ic["dem_resolution"])
    sig = [[str(f), f.stat().st_size, f.stat().st_mtime] for f in files + files_ctrl]
    sig += [res, ic["contour_layers"], ic["spot_layers"],
            [cc.get(k) for k in ("layer_start", "layer_end", "layer_via", "layer_avoid", "layer_caution",
                                 "layer_station")], _route_layers(cc), cc.get("station_auto", True), "auto-v5",
            [cfg["structure"].get(k) for k in ("road_layers", "rail_layers", "river_layers", "building_layers")], "feat-v1"]
    key = hashlib.md5(json.dumps(sig, ensure_ascii=False).encode()).hexdigest()[:12]
    cache = Path(cache_dir) / f"_dem_{key}.npz"
    if ic.get("use_cache", True) and cache.exists():
        d = np.load(cache, allow_pickle=False)
        dem = DEM(d["x0"], d["y0"], d["res"], d["Z"], d["valid"])
        ctrl = json.loads(str(d["ctrl"]))
        log(f"  DEM 캐시 사용: {cache.name}")
        return dem, ctrl

    docs, all_pts = [], []
    for f in files:
        log(f"  지형도 읽기: {f.name}")
        doc = open_doc(f)
        docs.append(doc)
        pts, stats = extract_points(doc, ic["contour_layers"], ic["spot_layers"], res)
        if stats:
            log("    " + ", ".join(f"{k}:{v}" for k, v in sorted(stats.items())))
        all_pts.append(pts)
    for f in files_ctrl:
        docs.append(open_doc(f))
    P = np.vstack(all_pts) if all_pts else np.zeros((0, 3))
    if len(P) < 10:
        raise SystemExit("[오류] 등고선을 찾지 못했습니다. 'py run_alignment.py --layers 파일.dxf' 로 레이어를 확인하고 "
                         "config.toml 의 contour_layers 를 수정하세요.")
    if np.ptp(P[:, 2]) < 1e-6:
        raise SystemExit("[오류] 등고선의 표고(Z)가 모두 같습니다. 등고선에 높이값(Elevation)이 들어 있는지 확인하세요.")
    dem = build_dem(P, res)
    ctrl = read_controls(docs, cc)
    ctrl["features"] = read_features(docs, cfg["structure"])
    nf = {k: len(v) for k, v in ctrl["features"].items()}
    log(f"  지형도 지물: 도로선 {nf['road']:,}개, 철도선 {nf['rail']:,}개, 하천선 {nf['river']:,}개, 건물 {nf['building']:,}동")
    np.savez_compressed(cache, x0=dem.x0, y0=dem.y0, res=dem.res, Z=dem.Z, valid=dem.valid,
                        ctrl=json.dumps(ctrl, ensure_ascii=False))
    return dem, ctrl
