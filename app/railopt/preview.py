"""결과 미리보기 PNG (평면: 음영기복도 위 대안, 종단: 대안별 지반선·계획선, TPS 운전곡선)."""
import math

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


def write_tps_png(path, r, title):
    """운전곡선도: 거리-속도 (적색 실선 운행속도, 자색 점선 제한속도, 하단 역명)."""
    tp = r.tps
    fig, ax = plt.subplots(figsize=(13, 3.6))
    x = tp.s / 1000
    ax.plot(x, tp.vlim, ":", color="#cc33cc", lw=1.6, label="제한속도")
    ax.plot(x, tp.v, "-", color="#e8221b", lw=2.0, label="운행속도")
    top = max(200.0, math.ceil((tp.vlim.max() + 30) / 50) * 50)
    ax.set_ylim(0, top)
    ax.set_xlim(x[0], x[-1])
    ax.set_yticks(np.arange(0, top + 1, 50))
    ax.set_xticks([sv / 1000 for _, sv in tp.stations])
    ax.set_xticklabels([nm for nm, _ in tp.stations], fontsize=9)
    for _, sv in tp.stations:
        ax.axvline(sv / 1000, color="#999", lw=0.6)
    ax.grid(axis="y", alpha=0.3)
    ax.set_ylabel("속도(km/h)")
    t = tp.totals()
    ax.set_title(f"{title}  —  {tp.train.name}  |  TPS {t['tps_min']:.2f}분, 영업운전 {t['op_min']:.2f}분, "
                 f"표정속도 {t['op_speed']:.2f}km/h, 소비전력 {t['e_net']:,.1f}kWh", fontsize=10, loc="left")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)


def write_previews(plan_png, prof_png, dem, ctrl, results):
    allxy = np.vstack([r.xy for r in results])
    pad = 0.15 * max(np.ptp(allxy[:, 0]), np.ptp(allxy[:, 1]))
    x0, x1 = allxy[:, 0].min() - pad, allxy[:, 0].max() + pad
    y0, y1 = allxy[:, 1].min() - pad, allxy[:, 1].max() + pad
    c0 = max(0, int((x0 - dem.x0) / dem.res)); c1 = min(dem.nx, int((x1 - dem.x0) / dem.res) + 1)
    r0 = max(0, int((y0 - dem.y0) / dem.res)); r1 = min(dem.ny, int((y1 - dem.y0) / dem.res) + 1)
    step = max(1, int(max(c1 - c0, r1 - r0) / 1400))
    Z = dem.Z[r0:r1:step, c0:c1:step].astype(float)
    ext = (dem.x0 + c0 * dem.res, dem.x0 + (c1 - 1) * dem.res, dem.y0 + r0 * dem.res, dem.y0 + (r1 - 1) * dem.res)
    fig, ax = plt.subplots(figsize=(14, 10))
    ls = LightSource(azdeg=315, altdeg=45)
    ax.imshow(ls.shade(Z, cmap=plt.cm.terrain, vert_exag=2, blend_mode="soft", dx=dem.res * step, dy=dem.res * step),
              extent=ext, origin="lower")
    X = np.linspace(ext[0], ext[1], Z.shape[1]); Y = np.linspace(ext[2], ext[3], Z.shape[0])
    cs = ax.contour(X, Y, Z, levels=np.arange(np.floor(Z.min() / 20) * 20, Z.max() + 20, 20),
                    colors="k", linewidths=0.3, alpha=0.4)
    ax.clabel(cs, cs.levels[::5], fontsize=6, fmt="%.0f")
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
                ax.plot(xy[:, 0], xy[:, 1], mk, color="k" if k == T else "white", lw=4 if k == B else 1.2,
                        alpha=0.8)
        ax.plot(r.align.ips[1:-1, 0], r.align.ips[1:-1, 1], "o", color=col, ms=4, mfc="white")
    for key, lab in (("start", "시점"), ("end", "종점")):
        p = ctrl[key]
        ax.plot(*p, "k^", ms=10)
        ax.annotate(lab, p, textcoords="offset points", xytext=(6, 6), fontsize=12, weight="bold")
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal")
    ax.legend(loc="upper left", fontsize=10, framealpha=0.9)
    ax.set_title("철도선형 대안 평면 (점선=탐색회랑, 흑색파선=터널, 백색굵은선=교량)")
    ax.ticklabel_format(useOffset=False, style="plain")
    fig.tight_layout(); fig.savefig(plan_png, dpi=150); plt.close(fig)

    fig, axs = plt.subplots(len(results), 1, figsize=(14, 3.2 * len(results)), squeeze=False)
    for n, (ax, r) in enumerate(zip(axs[:, 0], results), 1):
        col = COLS[(n - 1) % len(COLS)]
        s = r.s / 1000
        ax.fill_between(s, r.g, r.g.min() - 20, color="#c8b48c", alpha=0.6, lw=0)
        ax.plot(s, r.g, color="#7a5c2e", lw=1, label="지반선")
        ax.plot(s, r.z, color=col, lw=2, label="계획선")
        for st in r.structures:
            ax.axvspan(st["s0"] / 1000, st["s1"] / 1000, color="gray" if st["type"] == "터널" else "skyblue",
                       alpha=0.35)
            ax.text((st["s0"] + st["s1"]) / 2000, ax.get_ylim()[1] if False else max(r.g.max(), r.z.max()),
                    f"{st['name']}", ha="center", va="bottom", fontsize=8)
        ax.plot(r.prof.ks / 1000, r.prof.zs, "o", color=col, ms=3)
        ax.set_ylabel("표고(m)")
        ax.set_title(f"대안{n} {r.name}: 터널 {r.q['터널연장']:,.0f}m, 교량 {r.q['교량연장']:,.0f}m, "
                     f"최급구배 {np.abs(r.prof.gr).max() * 1000:.1f}‰", fontsize=10, loc="left")
        ax.grid(alpha=0.3)
    axs[-1, 0].set_xlabel("거리(km)  — 회색: 터널, 하늘색: 교량")
    fig.tight_layout(); fig.savefig(prof_png, dpi=130); plt.close(fig)
