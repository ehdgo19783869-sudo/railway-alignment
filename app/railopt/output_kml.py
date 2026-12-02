"""구글어스 출력 (KMZ): 평면 대안비교도(DXF)를 그대로 변환 + 회피·주의구역 면.

좌표변환은 외부 패키지 없이 GRS80 횡메르카토르(TM) 역변환으로 계산 (오차 mm 이하).
"""
import math
from xml.sax.saxutils import escape

import numpy as np

# 한국 TM 좌표계 (GRS80): 원점위도, 원점경도, 축척계수, 가산 X(동), 가산 Y(북)
CRS = {
    "EPSG:5185": (38.0, 125.0, 1.0, 200000.0, 600000.0),     # 서부원점
    "EPSG:5186": (38.0, 127.0, 1.0, 200000.0, 600000.0),     # 중부원점
    "EPSG:5187": (38.0, 129.0, 1.0, 200000.0, 600000.0),     # 동부원점
    "EPSG:5188": (38.0, 131.0, 1.0, 200000.0, 600000.0),     # 동해(울릉)원점
    "EPSG:5179": (38.0, 127.5, 0.9996, 1000000.0, 2000000.0),  # UTM-K
}
A_ = 6378137.0
F_ = 1 / 298.257222101
E2 = F_ * (2 - F_)
EP2 = E2 / (1 - E2)


def _crs(name):
    key = str(name).upper().replace(" ", "")
    if not key.startswith("EPSG:"):
        key = "EPSG:" + key
    if key not in CRS:
        raise ValueError(f"지원하지 않는 좌표계 '{name}' — {', '.join(CRS)} 중에서 고르세요.")
    return CRS[key]


def _M(phi):
    e4, e6 = E2 * E2, E2 ** 3
    return A_ * ((1 - E2 / 4 - 3 * e4 / 64 - 5 * e6 / 256) * phi
                 - (3 * E2 / 8 + 3 * e4 / 32 + 45 * e6 / 1024) * np.sin(2 * phi)
                 + (15 * e4 / 256 + 45 * e6 / 1024) * np.sin(4 * phi)
                 - (35 * e6 / 3072) * np.sin(6 * phi))


def tm_to_lonlat(x, y, crs="EPSG:5186"):
    """TM 평면좌표(x=동, y=북) → 경도, 위도 (도)."""
    lat0, lon0, k0, FE, FN = _crs(crs)
    x, y = np.asarray(x, float), np.asarray(y, float)
    M = _M(math.radians(lat0)) + (y - FN) / k0
    e4, e6 = E2 * E2, E2 ** 3
    mu = M / (A_ * (1 - E2 / 4 - 3 * e4 / 64 - 5 * e6 / 256))
    e1 = (1 - math.sqrt(1 - E2)) / (1 + math.sqrt(1 - E2))
    p1 = (mu + (3 * e1 / 2 - 27 * e1 ** 3 / 32) * np.sin(2 * mu)
          + (21 * e1 ** 2 / 16 - 55 * e1 ** 4 / 32) * np.sin(4 * mu)
          + (151 * e1 ** 3 / 96) * np.sin(6 * mu) + (1097 * e1 ** 4 / 512) * np.sin(8 * mu))
    s, c, t = np.sin(p1), np.cos(p1), np.tan(p1)
    C1, T1 = EP2 * c * c, t * t
    N1 = A_ / np.sqrt(1 - E2 * s * s)
    R1 = A_ * (1 - E2) / (1 - E2 * s * s) ** 1.5
    D = (x - FE) / (N1 * k0)
    lat = p1 - (N1 * t / R1) * (D ** 2 / 2 - (5 + 3 * T1 + 10 * C1 - 4 * C1 ** 2 - 9 * EP2) * D ** 4 / 24
                                + (61 + 90 * T1 + 298 * C1 + 45 * T1 ** 2 - 252 * EP2 - 3 * C1 ** 2) * D ** 6 / 720)
    lon = math.radians(lon0) + (D - (1 + 2 * T1 + C1) * D ** 3 / 6
                                + (5 - 2 * C1 + 28 * T1 - 3 * C1 ** 2 + 8 * EP2 + 24 * T1 ** 2) * D ** 5 / 120) / c
    return np.degrees(lon), np.degrees(lat)


def lonlat_to_tm(lon, lat, crs="EPSG:5186"):
    """경도, 위도 → TM (검증용)."""
    lat0, lon0, k0, FE, FN = _crs(crs)
    p, l = np.radians(np.asarray(lat, float)), np.radians(np.asarray(lon, float))
    s, c, t = np.sin(p), np.cos(p), np.tan(p)
    N = A_ / np.sqrt(1 - E2 * s * s)
    T_, C = t * t, EP2 * c * c
    A = (l - math.radians(lon0)) * c
    x = FE + k0 * N * (A + (1 - T_ + C) * A ** 3 / 6 + (5 - 18 * T_ + T_ ** 2 + 72 * C - 58 * EP2) * A ** 5 / 120)
    y = FN + k0 * (_M(p) - _M(math.radians(lat0)) + N * t * (
        A ** 2 / 2 + (5 - T_ + 9 * C + 4 * C ** 2) * A ** 4 / 24
        + (61 - 58 * T_ + T_ ** 2 + 600 * C - 330 * EP2) * A ** 6 / 720))
    return x, y


# ---------------------------------------------------------------------- KML
def _kc(rgb, alpha=255):
    """RRGGBB → KML aabbggrr."""
    return f"{alpha:02x}{rgb[4:6]}{rgb[2:4]}{rgb[0:2]}"


def _coords(lon, lat):
    return " ".join(f"{a:.7f},{b:.7f},0" for a, b in zip(lon, lat))


def _poly(name, style, lon, lat):
    c = _coords(np.r_[lon, lon[:1]], np.r_[lat, lat[:1]])
    return (f"<Placemark><name>{escape(name)}</name><styleUrl>#{style}</styleUrl><Polygon><tessellate>1</tessellate>"
            f"<altitudeMode>clampToGround</altitudeMode><outerBoundaryIs><LinearRing><coordinates>{c}</coordinates>"
            "</LinearRing></outerBoundaryIs></Polygon></Placemark>")




def write_kmz(path, plan_dxf, ctrl, cfg, desc="", base_files=()):
    """평면 대안비교도(DXF)를 그대로 구글어스로 + 회피·주의구역 면."""
    from .dxf2kml import write_kmz_from_dxf
    crs = cfg["output"].get("crs") or "auto"
    st = ('<Style id="avoid"><LineStyle><color>ff0000ff</color><width>2</width></LineStyle>'
          '<PolyStyle><color>500000ff</color></PolyStyle></Style>'
          '<Style id="caution"><LineStyle><color>ff00a5ff</color><width>2</width></LineStyle>'
          '<PolyStyle><color>4000a5ff</color></PolyStyle></Style>')
    zones = []
    for key, lab in (("avoid", "회피구역"), ("caution", "주의구역")):
        for i, p in enumerate(ctrl.get(key, []), 1):
            p = np.asarray(p, float)
            a_, b_ = tm_to_lonlat(p[:, 0], p[:, 1], crs)
            zones.append(_poly(f"{lab} {i}", key, a_, b_))
    extra = st + (f"<Folder><name>회피·주의구역</name>{''.join(zones)}</Folder>" if zones else "")
    n_base = 0
    if base_files:
        from .dxf2kml import base_map_kml
        bx, n_base = base_map_kml(base_files, crs)
        extra = bx + extra
    name = (cfg["_base"].name if "_base" in cfg else "철도선형") + " 평면 대안비교"
    write_kmz_from_dxf(plan_dxf, path, crs, hidden=("*_회랑",), extra=extra, name=name, desc=desc)
    return n_base