"""AutoCAD 평면도(DXF)를 그대로 구글어스(KMZ)로 변환.

- 선·폴리선·호·원·스플라인·블록(INSERT)을 레이어·색 그대로 지표에 그림
- 문자(TEXT/MTEXT)는 위치에 라벨로 표시. 한 덩어리로 쌓인 여러 줄 문자(예: IP 제원)는
  첫 줄을 라벨로, 전체를 클릭 시 설명창으로 묶음
- 레이어마다 폴더 (구글어스 '장소' 목록에서 켜고 끔). '대안n_' 으로 시작하는 레이어는 대안별로 묶음
좌표: 한국 TM(EPSG:5185~5188, 5179) → 경위도 (output_kml.tm_to_lonlat)
"""
import fnmatch
import re
import zipfile
from pathlib import Path
from xml.sax.saxutils import escape

import numpy as np
import ezdxf
from ezdxf import path as ezpath
from ezdxf.colors import aci2rgb

from .output_kml import tm_to_lonlat, _kc

CURVES = {"LINE", "LWPOLYLINE", "POLYLINE", "ARC", "CIRCLE", "ELLIPSE", "SPLINE"}


def _rgb(e, doc):
    """객체 색 (BYLAYER/BYBLOCK 이면 레이어 색) → RRGGBB."""
    try:
        if e.dxf.hasattr("true_color"):
            r, g, b = ezdxf.colors.int2rgb(e.dxf.true_color)
            return f"{r:02x}{g:02x}{b:02x}"
    except Exception:
        pass
    c = e.dxf.get("color", 256)
    if c in (0, 256):
        try:
            c = abs(doc.layers.get(e.dxf.layer).color)
        except Exception:
            c = 7
    if c == 7 or c <= 0 or c > 255:
        return "ffffff"
    r, g, b = aci2rgb(c)
    return f"{r:02x}{g:02x}{b:02x}"


def _width(e, doc):
    lw = e.dxf.get("lineweight", -1)
    if lw < 0:
        try:
            lw = doc.layers.get(e.dxf.layer).dxf.get("lineweight", -3)
        except Exception:
            lw = -3
    return 2.0 if lw < 0 else max(1.5, min(6.0, lw / 15.0))


def _text_of(e):
    try:
        t = e.plain_text() if e.dxftype() == "MTEXT" else e.plain_text()
    except Exception:
        t = e.dxf.get("text", "")
    t = t.replace("%%d", "°").replace("%%D", "°").replace("%%c", "Ø").replace("%%p", "±")
    return " ".join(t.split())


def _text_pos(e):
    if e.dxftype() == "TEXT" and (e.dxf.get("halign", 0) or e.dxf.get("valign", 0)) and e.dxf.hasattr("align_point"):
        p = e.dxf.align_point
    else:
        p = e.dxf.insert
    return float(p[0]), float(p[1])


def _walk(entities, depth=0):
    """블록(INSERT)은 풀어서 하위 객체까지."""
    for e in entities:
        t = e.dxftype()
        if t == "INSERT" and depth < 6:
            try:
                yield from _walk(e.virtual_entities(), depth + 1)
            except Exception:
                continue
        else:
            yield e


def _group_texts(items, tol):
    """같은 레이어에서 세로로 붙어 쌓인 문자들을 한 덩어리로 (첫 줄 = 라벨, 전체 = 설명)."""
    out, used = [], [False] * len(items)
    pts = np.array([[x, y] for x, y, _, _ in items]) if items else np.zeros((0, 2))
    for i, (x, y, t, h) in enumerate(items):
        if used[i]:
            continue
        used[i] = True
        grp, cy = [t], y
        while True:
            cand = [j for j in range(len(items)) if not used[j]
                    and abs(pts[j, 0] - x) < h * 0.6 and 0 < cy - pts[j, 1] < h * 1.8]
            if not cand:
                break
            j = min(cand, key=lambda j: cy - pts[j, 1])
            used[j] = True
            grp.append(items[j][2])
            cy = pts[j, 1]
        out.append((x, y, grp))
    return out


ALWAYS = ("*터널*", "*교량*", "*정거장*", "*범례*", "*역*", "*구조물*")


def convert(dxf_path, crs="EPSG:5186", exclude=(), flat=0.3, always=ALWAYS):
    """DXF → (레이어별 KML 폴더 dict, 전체 경위도 범위). exclude: 제외할 레이어 이름 패턴(* ? 가능).
    always: 문자가 축척과 관계없이 늘 보이는 레이어 (그 밖의 문자는 확대해야 보임)."""
    doc = ezdxf.readfile(str(dxf_path))
    lines, texts = {}, {}
    for e in _walk(doc.modelspace()):
        lay = e.dxf.get("layer", "0")
        if any(fnmatch.fnmatch(lay, p) for p in exclude):
            continue
        t = e.dxftype()
        try:
            if t in CURVES:
                pts = np.array([(v.x, v.y) for v in ezpath.make_path(e).flattening(flat, segments=8)])
                if len(pts) >= 2:
                    lines.setdefault(lay, []).append((pts, _rgb(e, doc), _width(e, doc)))
            elif t in ("TEXT", "MTEXT", "ATTRIB"):
                s = _text_of(e)
                if s:
                    h = float(e.dxf.get("char_height" if t == "MTEXT" else "height", 1.0) or 1.0)
                    x, y = _text_pos(e)
                    texts.setdefault(lay, []).append((x, y, s, h, _rgb(e, doc)))
            elif t == "POINT":
                p = e.dxf.location
                texts.setdefault(lay, []).append((float(p[0]), float(p[1]), "", 1.0, _rgb(e, doc)))
        except Exception:
            continue                                     # 변환 못 하는 객체(손상·특수 객체)는 건너뜀

    allxy = [p for v in lines.values() for p, _, _ in v] + [np.array([[x, y]]) for v in texts.values() for x, y, *_ in v]
    if not allxy:
        raise ValueError("도면에 변환할 객체가 없습니다.")
    A = np.vstack(allxy)
    if str(crs).lower() in ("auto", "자동", ""):
        from .georef import detect_crs
        code, _, _, _, where, _, _ = detect_crs(A[:: max(1, len(A) // 2000)], hints=[Path(dxf_path).stem])
        if code is None:
            raise ValueError(f"도면 좌표계를 자동으로 판정하지 못했습니다 ({where}). 좌표계를 지정하세요.")
        crs = code
    lon, lat = tm_to_lonlat(A[:, 0], A[:, 1], crs)
    ok = (32 < lat) & (lat < 40) & (123 < lon) & (lon < 133)
    if ok.mean() < 0.5:
        raise ValueError(f"좌표가 한반도 범위 밖으로 변환됩니다 (좌표계 {crs}). 도면 좌표계를 확인하세요.")
    if not ok.all():                                     # 멀리 떨어진 일부 객체(도곽·배치용 사본 등)만 뺌
        lo_, la_ = lon[ok], lat[ok]
        box = (np.percentile(lo_, 0.1) - 0.2, np.percentile(lo_, 99.9) + 0.2,
               np.percentile(la_, 0.1) - 0.2, np.percentile(la_, 99.9) + 0.2)

        def inside(P):
            a, b = tm_to_lonlat(P[:, 0], P[:, 1], crs)
            return bool(((box[0] < a) & (a < box[1]) & (box[2] < b) & (b < box[3])).all())
        for lay in list(lines):
            lines[lay] = [v for v in lines[lay] if inside(v[0])]
        for lay in list(texts):
            texts[lay] = [v for v in texts[lay] if inside(np.array([[v[0], v[1]]]))]
        allxy = [p for v in lines.values() for p, _, _ in v] + [np.array([[x, y]]) for v in texts.values() for x, y, *_ in v]
        A = np.vstack(allxy)
        lon, lat = tm_to_lonlat(A[:, 0], A[:, 1], crs)

    styles, folders = {}, {}

    def lstyle(rgb, w):
        sid = f"l{rgb}{int(w * 10)}"
        styles[sid] = (f'<Style id="{sid}"><LineStyle><color>{_kc(rgb)}</color><width>{w:g}</width></LineStyle>'
                       '<PolyStyle><fill>0</fill></PolyStyle></Style>')
        return sid

    def tstyle(rgb):
        sid = f"t{rgb}"
        # 위성사진 위에서 읽히도록 레이어 색을 흰색 쪽으로 60% 밝게
        lt = "".join(f"{int(int(rgb[i:i + 2], 16) * 0.4 + 255 * 0.6):02x}" for i in (0, 2, 4))
        styles[sid] = (f'<Style id="{sid}"><IconStyle><scale>0</scale></IconStyle>'
                       f'<LabelStyle><color>{_kc(lt)}</color><scale>0.85</scale></LabelStyle></Style>')
        return sid

    def region(lo, la, h):
        """확대했을 때만 보이는 문자: 문자 높이의 ±12배 상자가 화면에서 64px 이상일 때."""
        dx, dy = 12 * h / 88000.0, 12 * h / 111000.0
        return (f"<Region><LatLonAltBox><north>{la + dy:.7f}</north><south>{la - dy:.7f}</south>"
                f"<east>{lo + dx:.7f}</east><west>{lo - dx:.7f}</west></LatLonAltBox>"
                "<Lod><minLodPixels>64</minLodPixels></Lod></Region>")

    for lay in sorted(set(lines) | set(texts)):
        pm = []
        for pts, rgb, w in lines.get(lay, []):
            lo, la = tm_to_lonlat(pts[:, 0], pts[:, 1], crs)
            c = " ".join(f"{a:.7f},{b:.7f}" for a, b in zip(lo, la))
            pm.append(f"<Placemark><styleUrl>#{lstyle(rgb, w)}</styleUrl><LineString><tessellate>1</tessellate>"
                      f"<coordinates>{c}</coordinates></LineString></Placemark>")
        tl = texts.get(lay, [])
        by_col = {}
        for x, y, s, h, rgb in tl:
            by_col.setdefault(rgb, []).append((x, y, s, h))
        keep = any(fnmatch.fnmatch(lay, p) for p in always)
        for rgb, items in by_col.items():
            hh = {(x, y): h for x, y, _, h in items}
            for x, y, grp in _group_texts(items, 0):
                lo, la = tm_to_lonlat(np.array([x]), np.array([y]), crs)
                desc = f"<description>{escape(chr(10).join(grp))}</description>" if len(grp) > 1 else ""
                rg = "" if keep else region(lo[0], la[0], hh[(x, y)])
                pm.append(f"<Placemark><name>{escape(grp[0])}</name>{desc}{rg}<styleUrl>#{tstyle(rgb)}</styleUrl>"
                          f"<Point><coordinates>{lo[0]:.7f},{la[0]:.7f}</coordinates></Point></Placemark>")
        folders[lay] = pm
    return folders, styles, (lon.min(), lat.min(), lon.max(), lat.max()), crs


def kml_document(name, folders, styles, bbox, extra="", hidden=(), desc=""):
    """레이어 폴더를 묶어 KML 문서 문자열로. '대안n_xxx' 레이어는 '대안n' 폴더 아래로."""
    groups = {}
    for lay, pm in folders.items():
        m = re.match(r"^(대안\d+)_(.+)$", lay)
        g, sub = (m.group(1), m.group(2)) if m else ("", lay)
        groups.setdefault(g, []).append((sub, lay, pm))
    body = []
    for g in sorted(groups, key=lambda k: (k == "", int(re.sub(r"\D", "", k) or 0))):
        inner = []
        for sub, lay, pm in groups[g]:
            vis = "" if not any(fnmatch.fnmatch(lay, p) for p in hidden) else "<visibility>0</visibility>"
            inner.append(f"<Folder><name>{escape(sub)}</name>{vis}{''.join(pm)}</Folder>")
        body.append(f"<Folder><name>{escape(g)}</name>{''.join(inner)}</Folder>" if g else "".join(inner))
    x0, y0, x1, y1 = bbox
    span = max((x1 - x0) * 88000, (y1 - y0) * 111000, 500.0)
    look = (f"<LookAt><longitude>{(x0 + x1) / 2:.6f}</longitude><latitude>{(y0 + y1) / 2:.6f}</latitude>"
            f"<altitude>0</altitude><heading>0</heading><tilt>0</tilt><range>{span * 1.3:.0f}</range>"
            "<altitudeMode>relativeToGround</altitudeMode></LookAt>")
    return ('<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2"><Document>'
            f"<name>{escape(name)}</name>" + (f"<description>{escape(desc)}</description>" if desc else "")
            + look + "".join(styles.values()) + "".join(body) + extra + "</Document></kml>")


def write_kmz_from_dxf(dxf_path, kmz_path, crs="auto", exclude=(), hidden=(), extra="", name=None, desc="",
                       return_crs=False):
    folders, styles, bbox, crs = convert(dxf_path, crs, exclude)
    kml = kml_document(name or Path(dxf_path).stem, folders, styles, bbox, extra, hidden, desc)
    with zipfile.ZipFile(kmz_path, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("doc.kml", kml)
    n = sum(len(v) for v in folders.values())
    return (n, crs) if return_crs else n


# ---------------------------------------------------------------- 기존 지형도 (위성사진과 맞춰보기용)
BASE_GROUPS = [            # (폴더 이름, 레이어 패턴, 선 색 RRGGBB, 굵기)  — 수치지형도 2.0 코드 기준
    ("도로·교통", ("A*",), "ffff66", 1.6),
    ("건물", ("B*",), "ff9966", 1.2),
    ("시설", ("C*",), "66ffff", 1.0),
    ("식생·지류", ("D*",), "99ff99", 0.8),
    ("하천·수계", ("E*",), "3399ff", 1.4),
    ("계곡선(등고선)", ("F0017114", "*계곡*"), "d2a96a", 1.0),
]


def base_map_kml(dxf_paths, crs, simplify=0.5):
    """수치지형도의 도로·건물·시설·수계·계곡선을 KML 폴더 문자열로 (블록·문자·주곡선·표고점 제외). 반환 (xml, 객체 수)."""
    from .horizontal import dp_simplify
    from .terrain import open_doc
    groups = {g[0]: [] for g in BASE_GROUPS}
    for f in dxf_paths:
        doc = open_doc(f)
        for e in doc.modelspace():
            t = e.dxftype()
            if t not in CURVES:
                continue
            lay = e.dxf.get("layer", "0")
            g = next((g for g in BASE_GROUPS if any(fnmatch.fnmatch(lay.upper(), p.upper()) for p in g[1])), None)
            if g is None:
                continue
            try:
                pts = np.array([(v.x, v.y) for v in ezpath.make_path(e).flattening(0.5, segments=8)])
            except Exception:
                continue
            if len(pts) < 2:
                continue
            if len(pts) > 3:
                pts = dp_simplify(pts, simplify)
            groups[g[0]].append(pts)
    out, n = [], 0
    for name, _, rgb, w in BASE_GROUPS:
        items = groups[name]
        if not items:
            continue
        sid = "base_" + rgb
        pm = [f'<Style id="{sid}"><LineStyle><color>{_kc(rgb, 220)}</color><width>{w:g}</width></LineStyle></Style>']
        for pts in items:
            lo, la = tm_to_lonlat(pts[:, 0], pts[:, 1], crs)
            c = " ".join(f"{a:.7f},{b:.7f}" for a, b in zip(lo, la))
            pm.append(f"<Placemark><styleUrl>#{sid}</styleUrl><LineString><tessellate>1</tessellate>"
                      f"<coordinates>{c}</coordinates></LineString></Placemark>")
        n += len(items)
        out.append(f"<Folder><name>{escape(name)}</name>{''.join(pm)}</Folder>")
    if not out:
        return "", 0
    return ("<Folder><name>기존 지형도 (위성사진과 맞춰보기)</name>"
            "<description>수치지형도의 도로·건물 등이 위성사진과 겹치면 좌표계가 맞는 것입니다.</description>"
            + "".join(out) + "</Folder>"), n
