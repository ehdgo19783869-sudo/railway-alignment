"""결과 미리보기 PNG (평면: 위성사진 위 대안, 종단: 대안별 지반선·계획선·측점 100m, TPS 운전곡선)."""
import io
import math
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LightSource
from matplotlib.patches import Polygon

from .cost import B, T

plt.rcParams["font.family"] = "Malgun Gothic"
plt.rcParams["axes.unicode_minus"] = False
COLS = ["#d62728", "#2ca02c", "#1f77b4", "#9467bd", "#17becf", "#ff7f0e"]
SAT_ATTR = "위성사진: Esri, Maxar, Earthstar Geographics"


def tps_time_axis(tp):
    """운전곡선을 시간축으로: 측점별 경과시간(초, 정차시분 포함). 반환 (t, v, vlim, z, [(역명, 도착 t)])."""
    s, v = np.asarray(tp.s, float), np.asarray(tp.v, float)
    vm = (v[1:] + v[:-1]) / 2 / 3.6
    dt = np.where(vm > 1e-6, np.diff(s) / np.maximum(vm, 1e-6), 0.0)
    t = np.concatenate([[0.0], np.cumsum(dt)])
    z = np.asarray(tp.z, float) if tp.z is not None else None
    dwell = {round(sg.s1, 3): sg.dwell_min * 60.0 for sg in tp.segments if sg.dwell_min}
    T, V, VL, Z, marks = [], [], [], [], []
    add = 0.0
    st_s = [sv for _, sv in tp.stations]
    for i in range(len(s)):
        T.append(t[i] + add); V.append(v[i]); VL.append(tp.vlim[i]); Z.append(z[i] if z is not None else 0.0)
        w = dwell.get(round(s[i], 3))
        if w:                                   # 정차: 같은 위치에서 시간만 흐름
            add += w
            T.append(t[i] + add); V.append(0.0); VL.append(tp.vlim[i]); Z.append(z[i] if z is not None else 0.0)
    T = np.array(T)
    for nm, sv in tp.stations:
        i = int(np.argmin(np.abs(s - sv)))
        k = int(np.searchsorted(T, t[i] + sum(w for k_, w in dwell.items() if k_ < s[i] - 1e-6) - 1e-9))
        marks.append((nm, float(T[min(k, len(T) - 1)])))
    return T, np.array(V), np.array(VL), (np.array(Z) if z is not None else None), marks


def _tps_axes(ax, tp, head=""):
    """보고서 양식 운전곡선 (가로축 시간[초], 정차시분 포함): 적색 제한속도, 청색 운행속도, 녹갈색 계획고(오른쪽 축), 위쪽 역명."""
    T, V, VL, Z, marks = tps_time_axis(tp)
    ax.plot(T, VL, color="#ff2020", lw=1.3, label="제한속도", drawstyle="steps-mid")
    ax.plot(T, V, "-", color="#3a3ae0", lw=1.6, label="운행속도")
    top = max(200.0, math.ceil((np.max(VL) + 20) / 20) * 20)
    ax.set_ylim(0, top)
    ax.set_xlim(0, T[-1])
    ax.set_yticks(np.arange(0, top + 1, 20))
    ax.set_xticks(np.arange(0, T[-1] + 1, 200 if T[-1] > 1200 else 100))
    ax.tick_params(labelsize=7)
    ax.set_ylabel("속도 (km/h)", fontsize=8)
    ax.set_xlabel("시간 (초, 정차시분 포함)", fontsize=8)
    ax.grid(alpha=0.25)
    for _, tv in marks:
        ax.axvline(tv, color="#888", lw=0.6)
    sec = ax.secondary_xaxis("top")
    sec.set_xticks([tv for _, tv in marks])
    sec.set_xticklabels([nm for nm, _ in marks], fontsize=8)
    lines = ax.get_lines()[:2]
    if Z is not None:
        az = ax.twinx()
        az.plot(T, Z, "-", color="#9a9a3c", lw=1.2, label="계획고")
        lo, hi = float(np.min(Z)), float(np.max(Z))
        pad = max(5.0, (hi - lo) * 0.15)
        az.set_ylim(lo - pad, hi + pad * 2.5)
        az.set_ylabel("계획고 (EL.m)", fontsize=8)
        az.tick_params(labelsize=7)
        lines = lines + az.get_lines()[:1]
    ax.legend(lines, [l_.get_label() for l_ in lines], loc="lower center", fontsize=7, ncol=3, framealpha=0.8)
    if head:
        ax.set_title(head, fontsize=9, loc="left", pad=16)


def tps_direction_png(tp, head="", dpi=130):
    """한 방향 운전곡선도 PNG (BytesIO) — 엑셀 표 아래에 붙임."""
    fig, ax = plt.subplots(figsize=(11, 3.0))
    _tps_axes(ax, tp, head)
    fig.tight_layout()
    buf = io.BytesIO()
    fig.savefig(buf, dpi=dpi, format="png")
    plt.close(fig)
    buf.seek(0)
    return buf


def write_tps_png(path, r, title):
    """운전곡선도: 정방향(시점→종점)·역방향(종점→시점) 두 단."""
    tp = r.tps
    dirs = [tp] + ([tp.rev] if getattr(tp, "rev", None) is not None else [])
    fig, axs = plt.subplots(len(dirs), 1, figsize=(13, 3.4 * len(dirs)), squeeze=False)
    for ax, d in zip(axs[:, 0], dirs):
        t = d.totals()
        _tps_axes(ax, d, f"{title}  {d.label}  —  {d.train.name}  |  TPS {t['tps_min']:.2f}분, "
                         f"영업 {t['op_min']:.2f}분, 표정속도 {t['sched_speed']:.0f}km/h(정차 포함), "
                         f"전력량 {t['e_net']:,.1f}kWh")
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)


SAT_ERR = ""          # 마지막 위성사진 실패 사유 (로그용)


def _http_get(url, timeout=30):
    if sys.platform == "emscripten":                 # 웹: 브라우저 요청
        from js import XMLHttpRequest
        req = XMLHttpRequest.new()
        req.open("GET", url, False)
        req.responseType = "arraybuffer"
        req.send(None)
        if req.status != 200:
            raise OSError(f"HTTP {req.status}")
        return bytes(req.response.to_py())
    import ssl
    import urllib.request
    try:                                             # PC: 시스템 프록시 설정을 그대로 사용
        with urllib.request.urlopen(url, timeout=timeout) as f:
            return f.read()
    except Exception as e:
        # 회사망 보안장비(SSL 검사)로 인증서 확인이 실패하는 경우: 공개 위성사진이므로 확인 없이 한 번 더
        if "CERTIFICATE" in str(e).upper() or isinstance(getattr(e, "reason", None), ssl.SSLError):
            with urllib.request.urlopen(url, timeout=timeout, context=ssl._create_unverified_context()) as f:
                return f.read()
        raise


def satellite(x0, y0, x1, y1, crs, width=1600):
    """도면 좌표(TM) 범위의 위성사진 (Esri World Imagery). 받지 못하면 None (사유는 SAT_ERR).
    서버 2곳 × 크기 2가지로 다시 시도."""
    global SAT_ERR
    SAT_ERR = ""
    if not crs or not str(crs).upper().startswith("EPSG:"):
        SAT_ERR = f"도면 좌표계를 정하지 못함({crs}) — [출력] 탭에서 좌표계를 지정하세요"
        return None
    wkid = str(crs).split(":")[1]
    last = ""
    for host in ("server.arcgisonline.com", "services.arcgisonline.com"):
        for w in (int(width), 1000):
            h = max(200, min(4000, int(round(w * (y1 - y0) / max(x1 - x0, 1e-9)))))
            url = (f"https://{host}/ArcGIS/rest/services/World_Imagery/MapServer/export"
                   f"?bbox={x0:.2f},{y0:.2f},{x1:.2f},{y1:.2f}&bboxSR={wkid}&imageSR={wkid}"
                   f"&size={w},{h}&format=png&f=image")
            try:
                data = _http_get(url)
                if not data.startswith(b"\x89PNG"):
                    raise ValueError("그림이 아닌 응답: " + data[:120].decode("utf-8", "replace"))
                img = plt.imread(io.BytesIO(data), format="png")
                if img.ndim == 3 and img.shape[0] > 10:
                    return img
                raise ValueError("빈 그림")
            except Exception as e:
                last = f"{host}: {type(e).__name__} {e}"[:200]
    SAT_ERR = last + " — 인터넷(회사망 차단·프록시) 확인"
    return None


def _hillshade(ax, dem, x0, x1, y0, y1):
    c0 = max(0, int((x0 - dem.x0) / dem.res)); c1 = min(dem.nx, int((x1 - dem.x0) / dem.res) + 1)
    r0 = max(0, int((y0 - dem.y0) / dem.res)); r1 = min(dem.ny, int((y1 - dem.y0) / dem.res) + 1)
    step = max(1, int(max(c1 - c0, r1 - r0) / 1400))
    Z = dem.Z[r0:r1:step, c0:c1:step].astype(float)
    ext = (dem.x0 + c0 * dem.res, dem.x0 + (c1 - 1) * dem.res, dem.y0 + r0 * dem.res, dem.y0 + (r1 - 1) * dem.res)
    ls = LightSource(azdeg=315, altdeg=45)
    ax.imshow(ls.shade(Z, cmap=plt.cm.terrain, vert_exag=2, blend_mode="soft", dx=dem.res * step, dy=dem.res * step),
              extent=ext, origin="lower")
    X = np.linspace(ext[0], ext[1], Z.shape[1]); Y = np.linspace(ext[2], ext[3], Z.shape[0])
    cs = ax.contour(X, Y, Z, levels=np.arange(np.floor(Z.min() / 20) * 20, Z.max() + 20, 20),
                    colors="k", linewidths=0.3, alpha=0.4)
    ax.clabel(cs, cs.levels[::5], fontsize=6, fmt="%.0f")


def write_previews(plan_png, prof_png, dem, ctrl, results, crs=None, base=0.0, variants=None, alt_label="",
                   prof_alt_png=None):
    """반환: 평면 배경 ('위성사진' / '음영기복도').
    variants 가 있으면 종단 미리보기는 '평면 1개 + 종단 3안(토공·교량·터널)', 대안 여러 개의 종단은 prof_alt_png 로."""
    from .fmt import sta
    allxy = np.vstack([r.xy for r in results])
    pad = 0.15 * max(np.ptp(allxy[:, 0]), np.ptp(allxy[:, 1]))
    x0, x1 = allxy[:, 0].min() - pad, allxy[:, 0].max() + pad
    y0, y1 = allxy[:, 1].min() - pad, allxy[:, 1].max() + pad
    img = satellite(x0, y0, x1, y1, crs)
    fig, ax = plt.subplots(figsize=(14, 10))
    if img is not None:
        ax.imshow(img, extent=(x0, x1, y0, y1), origin="upper")
        ax.text(0.995, 0.005, SAT_ATTR, transform=ax.transAxes, ha="right", va="bottom", fontsize=7, color="w",
                bbox=dict(fc=(0, 0, 0, 0.4), ec="none", pad=1.5))
        t_col, b_col, lab_col = "#ffe600", "#00e5ff", "w"
    else:
        _hillshade(ax, dem, x0, x1, y0, y1)
        t_col, b_col, lab_col = "k", "white", "k"
    for p in ctrl["avoid"]:
        ax.add_patch(Polygon(p, closed=True, fc=(1, 0, 0, 0.25), ec="red", hatch="//", lw=1))
    for p in ctrl["caution"]:
        ax.add_patch(Polygon(p, closed=True, fc=(1, 0.6, 0, 0.2), ec="orange", lw=1))
    for n, r in enumerate(results, 1):
        col = COLS[(n - 1) % len(COLS)]
        if r.corridor is not None:
            ax.plot(r.corridor[:, 0], r.corridor[:, 1], ":", color=col, lw=0.8, alpha=0.7)
        ax.plot(r.xy[:, 0], r.xy[:, 1], "-", color=col, lw=2.2,
                label=f"대안{n} {r.name}  {r.q['연장'] / 1000:.2f}km  {r.total_cost / 1e8:,.0f}억원")
        for k, mk in ((T, "--"), (B, "-")):
            m = r.cls == k
            if m.any():
                xy = np.where(m[:, None], r.xy, np.nan)
                ax.plot(xy[:, 0], xy[:, 1], mk, color=t_col if k == T else b_col, lw=4 if k == B else 1.6, alpha=0.9)
        ax.plot(r.align.ips[1:-1, 0], r.align.ips[1:-1, 1], "o", color=col, ms=4, mfc="white")
    for key, lab in (("start", "시점"), ("end", "종점")):
        p = ctrl[key]
        ax.plot(*p, "^", color="k" if img is None else "w", mec="k", ms=10)
        ax.annotate(lab, p, textcoords="offset points", xytext=(6, 6), fontsize=12, weight="bold", color=lab_col)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal")
    ax.legend(loc="upper left", fontsize=10, framealpha=0.9)
    sat = img is not None
    ax.set_title("철도선형 대안 평면 (" + ("위성사진" if sat else "음영기복도 — 위성사진을 받지 못함")
                 + f", 점선=탐색회랑, {'황색' if sat else '흑색'}파선=터널, {'청록' if sat else '백색'}굵은선=교량)")
    ax.ticklabel_format(useOffset=False, style="plain")
    fig.tight_layout(); fig.savefig(plan_png, dpi=150); plt.close(fig)

    if variants:
        _profile_png(prof_png, variants, base, variant_titles(variants), alt_label)
        if prof_alt_png is not None and len(results) > 1:
            _profile_png(prof_alt_png, results, base, None)
    else:
        _profile_png(prof_png, results, base, None)
    return "위성사진" if sat else "음영기복도"


VCOL = {"토공형": "#2ca02c", "교량형": "#1f77b4", "터널형": "#7f3fbf"}


def variant_titles(variants):
    best = min(v.total_cost for v in variants)
    out = []
    for v in variants:
        c = v.cost
        etc = v.total_cost - sum(c.get(k, 0.0) for k in ("토공", "교량", "터널", "정거장"))
        sty = ", ".join(f"{t[0]} {t[2]}" for t in getattr(v, "station_types", []))
        ck = getattr(v, "check", None)
        d = v.total_cost - best
        cond = []
        if getattr(v, "free_ends", False):
            cond.append(f"시·종점 계획고 자유 (시점 {v.z[0]:.1f}/지반 {v.g[0]:.1f}, 종점 {v.z[-1]:.1f}/지반 {v.g[-1]:.1f})")
        if getattr(v, "road_flat", 0):
            cond.append(f"도로 평면 점유 {v.road_flat}곳(이설비 별도)")
        out.append(f"{v.name}{' ★최저' if d < 1 else f' (+{d / 1e8:,.0f}억)'}" + (f" [{'; '.join(cond)}]" if cond else "") + "\n" + f"공사비 {v.total_cost / 1e8:,.0f}억원 = "
                   f"토공 {c.get('토공', 0) / 1e8:,.0f} + 교량 {c.get('교량', 0) / 1e8:,.0f} + 터널 {c.get('터널', 0) / 1e8:,.0f}"
                   f" + 정거장 {c.get('정거장', 0) / 1e8:,.0f} + 용지·궤도·시스템 {etc / 1e8:,.0f}  |  "
                   f"토공 {v.q['토공연장']:,.0f}m, 교량 {v.q['교량연장']:,.0f}m, 터널 {v.q['터널연장']:,.0f}m"
                   + (f"  |  정거장: {sty}" if sty else "")
                   + (f"  |  검증 오류 {ck.n_err}·경고 {ck.n_warn}" if ck is not None else ""))
    return out


def _profile_png(prof_png, results, base, titles, alt_label=""):
    """종단: 측점 100m 마다, 도로·철도·하천 교차 위치와 지반고(▼)."""
    from .fmt import sta
    Lmax = max(r.s[-1] for r in results)
    fw = float(np.clip(Lmax / 180.0, 14, 60))
    fig, axs = plt.subplots(len(results), 1, figsize=(fw, 3.8 * len(results)), squeeze=False)
    kname = {"road": "도로", "rail": "철도", "river": "하천"}
    for n, (ax, r) in enumerate(zip(axs[:, 0], results), 1):
        col = VCOL.get(r.name, COLS[(n - 1) % len(COLS)]) if titles else COLS[(n - 1) % len(COLS)]
        s = r.s
        ybot = min(r.g.min(), r.z.min()) - 20
        ytop = max(r.g.max(), r.z.max()) + 15
        ax.fill_between(s, r.g, ybot, color="#c8b48c", alpha=0.6, lw=0)
        ax.plot(s, r.g, color="#7a5c2e", lw=1, label="지반선")
        ax.plot(s, r.z, color=col, lw=2, label="계획선")
        for st in r.structures:
            ax.axvspan(st["s0"], st["s1"], color="gray" if st["type"] == "터널" else "skyblue", alpha=0.35)
            ax.text((st["s0"] + st["s1"]) / 2, ytop - 3, st["name"], ha="center", va="top", fontsize=8)
        for c in (getattr(r, "crossings", None) or []):
            if c["kind"] in kname:
                ax.axvline(c["sc"], color="#555", lw=0.6, ls=":")
                ax.plot(c["sc"], c["zr"], "v", color="k", ms=5)
                ax.text(c["sc"], ybot + 1, kname[c["kind"]], rotation=90, ha="center", va="bottom", fontsize=7)
        ax.plot(r.prof.ks, r.prof.zs, "o", color=col, ms=3)
        ticks = np.arange(0, s[-1] + 1e-6, 100.0)
        ax.set_xticks(ticks)
        ax.set_xticklabels([sta(v, base, dec=0) for v in ticks], rotation=90, fontsize=7)
        ax.set_xlim(0, s[-1]); ax.set_ylim(ybot, ytop)
        ax.set_ylabel("표고(m)")
        if titles:
            ax.set_title(titles[n - 1].replace("\n", f"  |  최급구배 {np.abs(r.prof.gr).max() * 1000:.1f}‰\n", 1),
                         fontsize=10, loc="left",
                         color=col, weight="bold")
        else:
            ax.set_title(f"대안{n} {r.name}: 터널 {r.q['터널연장']:,.0f}m, 교량 {r.q['교량연장']:,.0f}m, "
                         f"최급구배 {np.abs(r.prof.gr).max() * 1000:.1f}‰", fontsize=10, loc="left")
        ax.grid(alpha=0.3)
    if titles:
        fig.suptitle(f"종단 3안 비교 — 평면선형 {alt_label} 하나에 토공형·교량형·터널형 종단 (공사비: 예타 단가·ES 보정)",
                     fontsize=12, x=0.01, ha="left")
    axs[-1, 0].set_xlabel("측점 (100m 간격)  — 회색: 터널, 하늘색: 교량, ▼ 도로·철도·하천 지반고")
    fig.tight_layout(); fig.savefig(prof_png, dpi=130); plt.close(fig)
