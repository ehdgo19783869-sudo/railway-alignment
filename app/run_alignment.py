"""철도선형 대안 자동생성 — 실행 파일.

사용법
  py run_alignment.py config.toml            대안 생성
  py run_alignment.py --layers 지형도.dxf      도면 레이어·표고 확인
  py run_alignment.py --kmz 평면도.dxf [EPSG:5186] [--exclude 등고선*]   DXF 도면을 구글어스(KMZ)로
"""
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from railopt.config import load_config
from railopt.cost import CostModel
from railopt.corridor import generate_corridors
from railopt.criteria import Criteria
from railopt.engine import Context, evaluate, improve, _evaluate_al
from railopt.fixed import follow_route
from railopt.horizontal import dp_simplify
from railopt.output_dxf import write_plan, write_profile
from railopt.output_excel import write_excel
from railopt.terrain import load_terrain, inspect_layers, log


def simplify_keep_via(path, via, tol):
    """경유점에서 경로를 끊어 구간별로 IP 추출 (경유점이 IP로 남아 선형이 그 근처를 지나도록)."""
    path = np.asarray(path, float)
    cut = sorted({int(np.argmin(np.hypot(*(path - np.asarray(p)).T))) for p in via} - {0, len(path) - 1})
    idx = [0] + cut + [len(path) - 1]
    parts = []
    for a, b in zip(idx[:-1], idx[1:]):
        seg = dp_simplify(path[a:b + 1], tol)
        parts.append(seg if not parts else seg[1:])
    return np.vstack(parts)


def _out(path):
    """파일이 열려 있어 저장할 수 없으면 시각을 붙인 새 이름으로."""
    try:
        if path.exists():
            with open(path, "ab"):
                pass
        return path
    except PermissionError:
        return path.with_name(f"{path.stem}_{datetime.now():%H%M%S}{path.suffix}")


def _resolve_crs(cfg, dem):
    """도면 좌표계: auto 면 도면(지형) 범위가 남한 육지에 오는 원점을 고르고 위치를 기록.
    직접 지정했어도 그 좌표계로 위치가 육지가 아니면 경고."""
    from railopt.georef import detect_crs, nearest_place
    from railopt.output_kml import tm_to_lonlat
    iy, ix = np.nonzero(dem.valid)
    step = max(1, len(ix) // 400)
    xy = np.column_stack([dem.x0 + ix[::step] * dem.res, dem.y0 + iy[::step] * dem.res])
    hints = [Path(f).stem for f in cfg["input"]["terrain_files"]] + [Path(str(cfg.get("_base", ""))).name]
    code, name, lo, la, where, others, sure = detect_crs(xy, hints)
    want = str(cfg["output"].get("crs", "auto")).strip()
    if want.lower() in ("", "auto", "자동"):
        if code is None:
            log(f"[좌표계] [경고] 자동 판정 실패 — {where}. 구글어스 파일은 만들지 않습니다. [출력] 탭에서 좌표계를 지정하세요.")
            cfg["output"]["crs"] = None
            return
        if sure:
            log(f"[좌표계] 자동 판정 {code}({name}) — 도면 위치 {where}")
        else:
            log(f"[좌표계] [확인 필요] 원점만 다르고 좌표 숫자가 같아 두 곳 이상이 가능합니다. 일단 {code}({name}) — {where}")
            log("  파일명에 지역명(예: 부산_○○.dxf)을 넣거나 [출력] 탭의 도면 좌표계를 지정하면 확정됩니다.")
        if others:
            log("  다른 후보: " + "; ".join(others))
        cfg["output"]["crs"] = code
    else:
        lon, lat = tm_to_lonlat(xy[:, 0], xy[:, 1], want)
        pl, d = nearest_place(float(np.median(lon)), float(np.median(lat)))
        log(f"[좌표계] 지정 {want} — 도면 위치 {float(np.median(lon)):.3f}°E {float(np.median(lat)):.3f}°N, {pl} 부근")
        if code and code != want.upper():
            log(f"  [경고] {want} 로는 도면이 남한 육지에 오지 않습니다. 자동 판정은 {code}({name}) — {where}")


def _log_crossings(results):
    """노선 통과 분석 결과: 노선이 지형도의 무엇을 어디서 지나고, 어떻게 처리했는지."""
    from railopt.crossing import describe, KIND_NAME
    for n, r in enumerate(results, 1):
        cr = getattr(r, "crossings", None)
        if not cr:
            continue
        cnt = {}
        for c in cr:
            cnt[c["kind"]] = cnt.get(c["kind"], 0) + 1
        bl = sum(c["width"] for c in cr if c["kind"] == "building")
        log(f"[노선 통과 분석] 대안{n} {r.name}: " + ", ".join(
            f"{KIND_NAME[k]} {v}곳" for k, v in cnt.items() if k != "building")
            + (f", 건물 구간 {bl:,.0f}m" if bl else ""))
        for c in cr:
            if c["kind"] == "building":
                cls = r.cls[np.clip(np.searchsorted(r.s, [c["s0"], c["s1"]]), 0, len(r.s) - 1)]
                how = "지하 통과" if (cls == 2).all() else ("교량" if (cls == 1).all() else "지상 통과(보상)")
                log(f"    · {describe(c)} → {how}")
            else:
                log(f"    · {describe(c)} → {c.get('how')}  (계획고−지반 {c.get('H', 0):+.1f}m)")


_PLAN_NOTES = ("정거장 직선구간에 곡선", "완화곡선 길이 부족", "원곡선 길이", "회피구역 통과", "경유점 이격")


def _rule_finish(r, ctx, crit, ctrl, name):
    """자동 탐색 대안 마무리: 평면 규정 위반이 남았으면 같은 IP 에서 곡선반경을 다시 고르고,
    그래도 안 되면 IP 를 최소로 옮겨 규정을 맞춘다 (위반이 줄어들 때만 바꿈)."""
    bad = [n for n in r.notes if n.startswith(_PLAN_NOTES)]
    if not bad:
        return r
    fit, _, dev = follow_route(list(r.align.ips), crit, ctrl.get("stations", []), ctx.station_straight,
                               avoid=None if ctx.avoid_tunnel_ok else ctx.avoid, budget=3000)
    r2 = _evaluate_al(fit.al, ctx, name, fine=True)
    bad2 = [n for n in r2.notes if n.startswith(_PLAN_NOTES)]
    if len(bad2) < len(bad):
        log(f"    규정 마무리: {', '.join(bad)} → " + ("해소" if not bad2 else ', '.join(bad2))
            + (f" (IP 최대 {dev:.0f}m 보정)" if dev > 0.5 else " (곡선반경만 조정)"))
        return r2
    return r


def follow_drawn(dem, ctrl, crit, cm, cfg):
    """도면에 그린 노선 선을 따르는 선형 (꺾이는 점 = IP). 규정을 못 맞추면 IP 를 최소로 옮김."""
    log("[2/5] 도면 노선 선 사용 (꺾이는 점 = IP)")
    P0 = [list(p) for p in ctrl["route"]]
    P0[0], P0[-1] = list(ctrl["start"]), list(ctrl["end"])
    log(f"  IP {len(P0) - 2}개, 선 길이 {sum(np.hypot(*(np.subtract(b, a))) for a, b in zip(P0[:-1], P0[1:])) / 1000:.3f}km")
    ctx = Context(dem, ctrl, crit, cm, cfg, e_max=None)
    log("[3/5] 곡선반경 선정·종단 최적화")
    fit, moves, dev = follow_route(P0, crit, ctrl.get("stations", []), ctx.station_straight, log=log,
                                   avoid=None if ctx.avoid_tunnel_ok else ctx.avoid)
    if fit.viol > 1e-3:
        log("    [경고] IP 를 옮겨도 다 맞추지 못한 항목: " + "; ".join(t for _, t in fit.items))
    if moves:
        log(f"    보정 결과: 그린 선에서 최대 {dev:.1f}m 벗어남 — " + ", ".join(moves))
        name = "도면노선(보정)"
    else:
        log("    도면 IP 그대로 평면 규정을 모두 만족합니다.")
        name = "도면노선"
    log("    곡선반경: " + ", ".join(f"IP.{i} R={R:,.0f}" for i, R in enumerate(fit.R, 1)))
    r = _evaluate_al(fit.al, ctx, name, fine=True)
    r.corridor = np.asarray(P0, float)
    if moves:
        r.notes.append(f"그린 선에서 최대 {dev:.0f}m 보정")
    log(f"  ▶ {name}: 연장 {r.q['연장'] / 1000:.3f}km, 곡선 {len(r.align.curves)}개, 터널 {r.q['터널연장']:,.0f}m, "
        f"교량 {r.q['교량연장']:,.0f}m, 개략공사비 {r.total_cost / 1e8:,.0f}억원"
        + (f"  ※ {', '.join(r.notes)}" if r.notes else ""))
    return [r], ctx


def main(argv):
    if len(argv) >= 2 and argv[0] == "--kmz":
        # 아무 DXF 도면이나 구글어스로: --kmz 도면.dxf [EPSG:5186] [--exclude 등고선*,표고*]
        from railopt.dxf2kml import write_kmz_from_dxf
        rest = argv[1:]
        exc = []
        if "--exclude" in rest:
            i = rest.index("--exclude")
            exc = [p for p in rest[i + 1].split(",") if p]
            rest = rest[:i] + rest[i + 2:]
        is_crs = lambda a: a.upper().startswith("EPSG") or a.lower() == "auto"
        crs = next((a for a in rest if is_crs(a)), "auto")
        for f in [a for a in rest if not is_crs(a)]:
            src = Path(f)
            if src.suffix.lower() == ".dwg":
                raise SystemExit("[오류] DWG 는 AutoCAD 에서 DXF 로 저장(SAVEAS → DXF)한 뒤 변환하세요.")
            dst = _out(src.with_suffix(".kmz"))
            n, used = write_kmz_from_dxf(src, dst, crs, exclude=exc, return_crs=True)
            log(f"구글어스 파일: {dst}  (객체 {n:,}개, 좌표계 {used})")
        return
    if len(argv) >= 2 and argv[0] == "--layers":
        for f in argv[1:]:
            log(f"\n== {f}")
            inspect_layers(f)
        return
    cfg_path = Path(argv[0] if argv else "config.toml")
    t0 = time.time()
    cfg = load_config(cfg_path)
    out_dir = cfg["_base"] / cfg["output"]["folder"]
    out_dir.mkdir(parents=True, exist_ok=True)
    crit = Criteria.from_config(cfg["criteria"])
    cm = CostModel(cfg)
    for w in cfg["_warnings"]:
        log(f"[경고] {w}")
    log(f"[프로젝트] {cfg_path.resolve()}")
    log(f"[설계기준] {crit.summary()}")
    sec = cfg["section"]
    log(f"[단면] 시공기면폭 {cm.Bw:.2f}m" + (" (KR C-02030 자동)" if not float(sec["formation_width"]) else "")
        + f", {'단선' if int(sec.get('tracks', 2)) == 1 else '복선'}, 비탈 "
        + (f"KR C-04020 {'고속' if cm.hs else '일반'}철도 쌓기 + KR C-04030 깎기 1:{cm.nc:g}" if cm.std
           else f"쌓기 1:{cm.nf:g} / 깎기 1:{cm.nc:g}")
        + f" / 정거장 기울기 ≤ {float(cfg['control'].get('station_max_grade', 2.0)):g}‰"
        + f", 터널 기울기 ≥ {float(cfg['criteria'].get('tunnel_min_grade', 0)):g}‰")

    from railopt.config import station_length
    _Lst = station_length(cfg)
    _tr = cfg["tps"]["train"]
    log(f"[정거장] 직선(승강장) 길이 {_Lst:.0f}m" + (
        f" = 열차 길이 {float(_tr['train_length_m']):g}m({_tr.get('name', '')}) + 정차 여유 "
        f"{float(cfg['control'].get('platform_margin', 10)):g}m, 10m 단위 올림"
        if not float(cfg["control"].get("station_straight", 0) or 0) else " (설정값)"))
    log("[1/5] 지형 읽기")
    dem, ctrl = load_terrain(cfg, out_dir)
    cc = cfg["control"]
    if cc["start"]:
        ctrl["start"] = list(map(float, cc["start"]))
    if cc["end"]:
        ctrl["end"] = list(map(float, cc["end"]))
    if cc["via"]:
        ctrl["via"] = [list(map(float, p)) for p in cc["via"]]
    ctrl.setdefault("stations", [])
    if cc["stations"]:
        ctrl["stations"] = [{"name": d["name"], "xy": [float(d["x"]), float(d["y"])]} for d in cc["stations"]]
    if cc["stations_as_via"] and ctrl["start"] and ctrl["end"]:
        for st in ctrl["stations"]:      # 정거장은 반드시 지나도록 경유점에 추가 (시·종점 근처 제외)
            p = st["xy"]
            if min(np.hypot(p[0] - q[0], p[1] - q[1]) for q in (ctrl["start"], ctrl["end"])) > 300:
                ctrl["via"].append(list(p))
    if ctrl.get("route_note") and not (cc["start"] and cc["end"]):
        log(f"  {ctrl['route_note']}")
    if ctrl.get("station_note") and not cc["stations"]:
        log(f"  {ctrl['station_note']}")
    if not ctrl["start"] or not ctrl["end"]:
        lays = ", ".join(f"'{x}'" for x in (cc.get("layer_route") or []))
        raise SystemExit("[오류] 시점/종점을 찾지 못했습니다. 다음 중 하나만 하면 됩니다.\n"
                         f"  1) 도면에 {lays} 레이어로 시점→종점 방향 선(LINE/폴리선)을 하나 그린다 (가장 쉬움)\n"
                         f"  2) '{cc['layer_start']}', '{cc['layer_end']}' 레이어에 점이나 원을 그린다\n"
                         "  3) [제어점·정거장] 탭의 시점·종점 좌표 칸에 X, Y 를 적는다")
    if ctrl["via"]:   # 경유점은 시점→종점 방향 순서로 정렬
        a, b = np.array(ctrl["start"]), np.array(ctrl["end"])
        d = (b - a) / np.linalg.norm(b - a)
        ctrl["via"].sort(key=lambda p: float((np.array(p) - a) @ d))
    for k in ("start", "end"):
        if not dem.is_valid(*ctrl[k]):
            ex = dem.extent
            raise SystemExit(
                f"[오류] {'시점' if k == 'start' else '종점'} 좌표 ({ctrl[k][0]:,.1f}, {ctrl[k][1]:,.1f}) 가 "
                f"지형자료(등고선·표고점)가 덮는 범위 밖입니다.\n"
                f"       지형자료 범위: X {ex[0]:,.0f}~{ex[2]:,.0f}, Y {ex[1]:,.0f}~{ex[3]:,.0f}\n"
                f"       → 주변 도엽을 추가하거나, 평탄지라 등고선이 없으면 표고점 레이어를 [입력] 탭에 포함하세요.")
    ex = dem.extent
    log(f"  DEM 범위 X {ex[0]:,.0f}~{ex[2]:,.0f}, Y {ex[1]:,.0f}~{ex[3]:,.0f}, 표고 {dem.Z.min():.1f}~{dem.Z.max():.1f}m")
    _resolve_crs(cfg, dem)
    log(f"  회피구역 {len(ctrl['avoid'])}개, 주의구역 {len(ctrl['caution'])}개, 경유점 {len(ctrl['via'])}개, "
        f"정거장 {len(ctrl['stations'])}개" + (f" ({', '.join(s['name'] for s in ctrl['stations'])})"
                                            if ctrl["stations"] else ""))

    follow = bool(ctrl.get("route")) and bool(cc.get("route_follow", True))
    if follow:
        results, ctx = follow_drawn(dem, ctrl, crit, cm, cfg)
    else:
        log("[2/5] 회랑 탐색 (최소비용경로)")
        corridors, cg = generate_corridors(dem, ctrl, crit, cfg)
        D = float(np.linalg.norm(np.array(ctrl["end"]) - np.array(ctrl["start"])))
        tol = float(cfg["search"]["simplify_tol"]) or max(3 * cg.res, D / 60.0)
        ctx = Context(dem, ctrl, crit, cm, cfg, e_max=tol * 1.5)
        buf = float(cfg["search"]["diversity_buffer"]) or max(3 * cg.res, 0.06 * D)

        log("[3/5] 평면·종단 선형 구성 및 최적화")
        results = []
        for name, path in corridors:
            log(f"  ▶ {name}")
            # 초기 IP: 회피구역을 침범하면 허용오차를 줄여 다시 추출
            best0 = None
            for f in (1.0, 0.5, 0.25, 0.12):
                cand = simplify_keep_via(path, ctrl["via"], tol * f)
                ctx.e_max = tol * f * 1.5
                r0 = evaluate(cand, ctx)
                if r0 is not None and (best0 is None or r0.objective < best0[0]):
                    best0 = (r0.objective, cand, ctx.e_max)
                if r0 is not None and r0.penalty == 0:
                    break
            if best0 is None:
                log("    [경고] 평면선형 구성 실패로 제외합니다.")
                continue
            _, ips, ctx.e_max = best0
            if cfg["optimize"]["enabled"]:
                ips = improve(ips, ctx, step0=2 * cg.res, step_min=cg.res / 2,
                              max_evals=int(cfg["optimize"]["max_evals"]), log=log,
                              corridor=path, max_dev=0.5 * buf)
            r = evaluate(ips, ctx, name, fine=True)
            if r is None:
                log("    [경고] 기준을 만족하는 평면선형을 만들지 못해 제외합니다.")
                continue
            r = _rule_finish(r, ctx, crit, ctrl, name)
            r.corridor = path
            from scipy.spatial import cKDTree
            for n0, prev in enumerate(results, 1):
                if np.mean(cKDTree(prev.xy).query(r.xy)[0]) < 0.25 * buf:
                    r.notes.append(f"대안{n0}과 유사")
            results.append(r)
            log(f"    연장 {r.q['연장'] / 1000:.3f}km, 곡선 {len(r.align.curves)}개, 터널 {r.q['터널연장']:,.0f}m, "
                f"교량 {r.q['교량연장']:,.0f}m, 개략공사비 {r.total_cost / 1e8:,.0f}억원"
                + (f"  ※ {', '.join(r.notes)}" if r.notes else ""))
    if not results:
        raise SystemExit("[오류] 생성된 대안이 없습니다.")

    _log_crossings(results)
    tps_pngs = {}
    outs = []
    if cfg["tps"]["enabled"]:
        log("[4/5] TPS 열차운행 시뮬레이션")
        from railopt.tps import run_tps
        from railopt.preview import write_tps_png
        for n, r in enumerate(results, 1):
            r.tps = run_tps(r, ctrl, crit, cfg)
            t = r.tps.totals()
            log(f"  대안{n} {r.name}: 역 {len(r.tps.stations)}개, TPS {t['tps_min']:.2f}분 / 영업운전 {t['op_min']:.2f}분, "
                f"표정속도 {t['op_speed']:.2f}km/h, 소비전력 {t['e_net']:,.1f}kWh"
                + (f"  ※ {', '.join(r.tps.notes)}" if r.tps.notes else ""))
            png = _out(out_dir / f"TPS_대안{n}.png")
            write_tps_png(png, r, f"대안{n} {r.name}")
            tps_pngs[n] = png
            outs.append(png)

    from railopt.verify import verify_results
    ck = verify_results(results, ctrl, crit, cm, cfg)

    # ---- 종단 3안: 공사비 최저 대안의 평면선형 하나에 토공형·교량형·터널형 종단
    variants, vbest = [], min(range(len(results)), key=lambda i: results[i].total_cost)
    if cfg["output"].get("profile_variants", True):
        from railopt.engine import profile_variants
        alt_label = f"대안{vbest + 1} {results[vbest].name}"
        log(f"[종단 3안] {alt_label} 평면선형으로 토공형·교량형·터널형 종단을 따로 최적화")
        variants = profile_variants(results[vbest], ctx)
        vmin = min(v.total_cost for v in variants)
        for v in variants:
            keep = (cfg["control"]["start_level"], cfg["control"]["end_level"])
            if getattr(v, "free_ends", False):          # 이 안은 시·종점 계획고를 자유로 둔 안
                cfg["control"]["start_level"] = cfg["control"]["end_level"] = "free"
            try:
                v.check = verify_results([v], ctrl, crit, cm, cfg)
            finally:
                cfg["control"]["start_level"], cfg["control"]["end_level"] = keep
            sty = ", ".join(f"{t[0]} {t[2]}" for t in getattr(v, "station_types", []))
            log(f"  {v.name}: 공사비 {v.total_cost / 1e8:,.0f}억원 (토공 {v.cost.get('토공', 0) / 1e8:,.0f}, "
                f"교량 {v.cost.get('교량', 0) / 1e8:,.0f}, 터널 {v.cost.get('터널', 0) / 1e8:,.0f}, "
                f"정거장 {v.cost.get('정거장', 0) / 1e8:,.0f}) / 토공 {v.q['토공연장']:,.0f}m, 교량 {v.q['교량연장']:,.0f}m, "
                f"터널 {v.q['터널연장']:,.0f}m" + (f" / 정거장 {sty}" if sty else "")
                + f" / 검증 오류 {v.check.n_err}·경고 {v.check.n_warn}" + ("  ★" if v.total_cost <= vmin + 1 else ""))

    log("[5/5] 도면·엑셀 출력")
    f_plan = _out(out_dir / "평면_대안비교.dxf")
    f_prof = _out(out_dir / "종단_대안비교.dxf")
    f_xls = _out(out_dir / "대안비교표.xlsx")
    write_plan(f_plan, results, ctrl, cfg)
    write_profile(f_prof, results, cfg)
    write_excel(f_xls, results, crit, cfg, tps_pngs, ck)
    outs = [f_plan, f_prof, f_xls] + outs
    if variants:
        from railopt.output_excel import write_variant_sheet
        write_variant_sheet(f_xls, variants, f"대안{vbest + 1} {results[vbest].name}")
        f_v = _out(out_dir / "종단_3안비교.dxf")
        write_profile(f_v, variants, cfg)
        outs.insert(2, f_v)
    if cfg["output"]["preview_png"]:
        from railopt.preview import write_previews
        p1, p2 = _out(out_dir / "미리보기_평면.png"), _out(out_dir / "미리보기_종단.png")
        p3 = _out(out_dir / "미리보기_종단_대안비교.png") if (variants and len(results) > 1) else None
        bg = write_previews(p1, p2, dem, ctrl, results, crs=cfg["output"].get("crs"),
                            base=float(cfg["output"].get("start_station", 0.0)), variants=variants,
                            alt_label=f"대안{vbest + 1} {results[vbest].name}", prof_alt_png=p3)
        if bg != "위성사진":
            from railopt import preview as _pv
            log(f"  [경고] 평면 미리보기: 위성사진을 받지 못해 음영기복도로 그렸습니다 — {_pv.SAT_ERR}")
        else:
            log("  평면 미리보기: 위성사진 배경")
        outs += [p1, p2] + ([p3] if p3 else [])
    if cfg["output"].get("google_earth", True) and cfg["output"].get("crs"):
        from railopt.output_kml import write_kmz
        from railopt.terrain import expand_files
        fk = _out(out_dir / "구글어스_대안비교.kmz")
        try:
            base = [f for f in expand_files(cfg["input"]["terrain_files"], cfg["_base"]) if f.suffix.lower() == ".dxf"]
            n_base = write_kmz(fk, f_plan, ctrl, cfg, base_files=base)
            outs.append(fk)
            log(f"  구글어스: 좌표계 {cfg['output']['crs']}, 기존 지형도 {n_base:,}개 객체를 함께 넣음 "
                "('기존 지형도' 폴더의 도로·건물이 위성사진과 겹치는지 확인)")
        except ValueError as e:
            log(f"[경고] 구글어스 파일을 만들지 못했습니다: {e}")

    log("\n================ 대안 비교 ================")
    log(f"{'대안':<16}{'연장(km)':>9}{'터널(m)':>9}{'교량(m)':>9}{'최소R':>7}{'최급‰':>7}{'공사비(억)':>11}")
    best = min(results, key=lambda r: r.total_cost)
    for n, r in enumerate(results, 1):
        rmin = min([c.R for c in r.align.curves], default=0)
        log(f"{f'대안{n} ' + r.name:<16}{r.q['연장'] / 1000:>9.3f}{r.q['터널연장']:>9,.0f}{r.q['교량연장']:>9,.0f}"
            f"{rmin:>7,.0f}{np.abs(r.prof.gr).max() * 1000:>7.1f}{r.total_cost / 1e8:>11,.0f}"
            + ("  ★" if r is best else ""))
    log(f"\n[자체검증] 오류 {ck.n_err}건, 경고 {ck.n_warn}건"
        + ("  — 모든 기준 검사 통과" if ck.n_err == 0 else "  — 엑셀 '자체검증' 시트를 확인하세요"))
    for lv, alt, code, msg in ck.items:
        log(f"  [{lv}] {alt} {code}: {msg}")
    log("\n결과 파일:")
    for f in outs:
        log(f"  {f}")
    log(f"완료 ({time.time() - t0:.0f}초)")
    return {"results": results, "ctrl": ctrl, "crit": crit, "cm": cm, "cfg": cfg, "dem": dem,
            "outs": outs, "check": ck, "seconds": time.time() - t0}


if __name__ == "__main__":
    main(sys.argv[1:])
