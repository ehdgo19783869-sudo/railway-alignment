"""설계선형 공사비·TPS 산정 — 평면선형·종단계획이 끝난 도면 2개로 공사비·TPS·기준검토를 차례로 실행.

사용법
  py run_cost.py 평면도.dxf 종단도.dxf            기본 설정으로 실행 (결과는 평면도 폴더의 '공사비산정_결과')
  py run_cost.py config.toml                      설정 파일로 실행 ([design] 에 도면 2개 지정)

선형계획(대안 탐색·최적화)은 하지 않습니다. 도면의 선형을 그대로 읽어서 그 뒤 단계만 진행합니다.
  [1/5] 도면 읽기 (평면 IP·R·L 복원, 종단 계획고·지반고·VIP)
  [2/5] 구조물 판정·공사비 (토공·교량·터널·정거장, 예타 단가 + ES 보정)
  [3/5] TPS 열차운행 시뮬레이션
  [4/5] 설계기준 자체검증
  [5/5] 도면·엑셀·미리보기·구글어스 출력
"""
import copy
import math
import sys
import time
import tomllib
from pathlib import Path

import numpy as np

from railopt import schema
from railopt.config import DEFAULTS, _merge, station_length
from railopt.cost import CostModel, B, T
from railopt.criteria import Criteria
from railopt.design_import import (DESIGN_DEFAULTS, DesignError, read_plan, orient_plan, reconstruct_alignment,
                                   read_profile, extract_vips)
from railopt.engine import Context, Result, station_zones, zone_of, review_plan, review_profile
from railopt.fmt import sta
from railopt.fmt import sta as fmt_sta
from railopt.terrain import log, read_controls, build_dem
from railopt.vertical import Profile

TITLE = "설계선형 공사비·TPS 산정 설정"


def cost_defaults():
    d = copy.deepcopy(DEFAULTS)
    d["design"] = copy.deepcopy(DESIGN_DEFAULTS)
    return d


def cost_sections():
    """설정창 탭: 설계도면 + (기존 탭 중 공사비·TPS·기준검토에 쓰는 것)."""
    F = schema.F
    design = ("design", "설계도면", [
        F("plan_file", "평면선형 도면", "file", "평면선형이 끝난 DXF (중심선에 직선·원곡선·완화곡선이 그려진 도면)"),
        F("profile_file", "종단계획 도면", "file", "종단계획이 끝난 DXF (계획선·지반선이 그려진 종단면도)"),
        F("plan_layer", "평면 중심선 레이어", "str", "빈칸 = 자동 ('중심선'·'CL'·'노선'·'선형' 이 들어간 레이어 중 가장 긴 선). 쉼표·* 가능"),
        F("profile_layer", "종단 계획선 레이어", "str", "빈칸 = 자동 ('계획선'·'계획고'·'FL'·'시공기면' 이 들어간 레이어)"),
        F("ground_layer", "종단 지반선 레이어", "str", "빈칸 = 자동 ('지반'·'GL'·'현황' 이 들어간 레이어). 없으면 지형도에서 지반고"),
        F("alt", "대안 번호", "int", "이 프로그램(대안 자동생성)이 만든 도면을 넣을 때 몇 번 대안을 쓸지 (대안n_중심선·대안n_계획선)"),
        F("reverse", "평면 방향 뒤집기", "bool", "시점·종점이 반대로 잡히면 켜세요 (도면의 측점 글자가 있으면 자동)"),
        F("start_station", "시점 측점(m)", "float", "-1 = 자동 (종단도 측점 글자). 예: 12k300 이면 12300"),
        F("h_scale", "가로 축척(m/도면단위)", "float", "0 = 자동 (측점 글자). 도면 1단위가 측점 몇 m 인지 — 보통 1"),
        F("v_scale", "세로 축척(도면단위/m)", "float", "0 = 자동 (표고 눈금·계획고 표). 표고 1m 가 도면에서 몇 단위인지 — 예: 10 (H1:1200 V1:120)"),
        F("ref_point", "축척 기준점", "floatlist", "축척을 직접 넣을 때: 도면X, 도면Y, 그 점의 측점(m), 표고(m)"),
        F("stations", "정거장", "stations", "한 줄에 '역명, X, Y' (평면도 좌표). 빈칸 = 평면도의 정거장 표시·역명 글자로 자동 인식"),
        F("use_drawn_structures", "종단도 구조물 표기 사용", "bool",
          "켜면 종단도의 'B1 L=600 (현)0k260', 'TT2 L=1166.89' 같은 교량·터널 표기를 그대로 씀 (없으면 지반고로 판정)"),
    ])
    keep = {"input", "criteria", "structure", "section", "cost", "tps", "tps.train", "output"}
    secs = [design] + [s for s in schema.SECTIONS if s[0] in keep]
    out = []
    for sec, title, fields in secs:
        if sec == "output":
            fields = [f for f in fields if f.key not in ("profile_variants",)]
        if sec == "input":
            title = "지형도(선택)"
            fields = [f for f in fields if f.key in ("terrain_files", "contour_layers", "spot_layers", "dem_resolution")]
        out.append((sec, title, fields))
    return out


def dump_cost_config(cfg, path):
    keep = schema.SECTIONS
    try:
        schema.SECTIONS = cost_sections()
        schema.dump_config(cfg, path, TITLE)
    finally:
        schema.SECTIONS = keep


def load_cost_config(path):
    path = Path(path)
    try:
        with open(path, "rb") as f:
            user = tomllib.load(f)
    except tomllib.TOMLDecodeError as e:
        raise SystemExit(f"[오류] 설정파일 형식이 잘못되었습니다: {path}\n  {e}")
    d = cost_defaults()
    cfg = _merge(d, user)
    cfg["_base"] = path.resolve().parent
    cfg["_warnings"] = [f"알 수 없는 설정 항목(오타?): {k}" for k in schema.unknown_keys(user, cost_defaults())]
    return cfg


def _ground_dem(s_xy, g):
    """지반선을 따라 좁은 띠의 DEM (미리보기·좌표계 판정용)."""
    xy = s_xy
    hd = np.gradient(xy, axis=0)
    nrm = np.column_stack([-hd[:, 1], hd[:, 0]]) / np.maximum(np.hypot(*hd.T), 1e-9)[:, None]
    pts = [np.column_stack([xy + nrm * o, g]) for o in (-150, -75, 0, 75, 150)]
    return build_dem(np.vstack(pts), 10.0)


def evaluate_design(al, prof, z_fn, s, xy, g, ctx, name, crossings=(), drawn=None):
    """도면 선형(평면 al, 종단 z) 그대로 공사비·정거장·기준검토. engine._evaluate_al 에서 종단 최적화만 뺀 것."""
    z = z_fn(s)
    mult = np.ones(len(s))
    if ctx.feats is not None:                      # 건물을 지상·교량으로 지나면 보상비 할증 (대안 자동생성과 같게)
        bld = ctx.feats.building_at(xy, ctx.cm.Bw / 2)
        mult = np.where(bld, mult * ctx.bfactor, mult)
    urban = ctx.urban_mask(s, xy)
    forced = []
    from railopt.crossing import KIND_NAME
    if drawn:                                       # 종단도 구조물 표기를 그대로: 나머지는 토공
        forced = [(float(s[0]), float(s[-1]), 0, "")] + [(d["a"], d["b"], d["kind"], "도면 " + d["name"]) for d in drawn]
    for c in ([] if drawn else crossings):
        if c["kind"] == "building":
            c["how"] = None
            continue
        H = float(z_fn(np.array([c["sc"]]))[0]) - c["zr"]
        c["H"] = H
        a, b = c["s0"] - ctx.cmargin, c["s1"] + ctx.cmargin
        lo = -max(ctx.under, ctx.cm.tunnel_depth) if c["kind"] == "river" else -ctx.under
        c["lo"], c["hi"] = lo, ctx.over
        if H >= ctx.over - 0.01:
            c["how"] = "교량(위로 통과)"
            forced.append((a, b, B, f"{KIND_NAME[c['kind']]} 횡단"))
        elif H <= lo + 0.01:
            c["how"] = "터널(아래로 통과)"
            forced.append((a, b, T, f"{KIND_NAME[c['kind']]} 하부 통과"))
        else:
            c["how"] = "평면교차(기준 위반)"
    cls, q, cost, structures = ctx.cm.evaluate(s, g, z, mult, forced=forced, urban=urban)
    if drawn:                                       # 구조물표: 도면 이름·시종점 그대로 (계산 간격 오차 없이)
        for st in structures:
            k = 2 if st["type"] == "터널" else 1
            hit = [d for d in drawn if d["kind"] == k and d["a"] <= st["s1"] + 15 and d["b"] >= st["s0"] - 15]
            if hit:
                st["s0"], st["s1"] = min(d["a"] for d in hit), max(d["b"] for d in hit)
                st["length"] = st["s1"] - st["s0"]
                st["name"] = "·".join(dict.fromkeys(d["name"] for d in hit))
                st["reason"] = "종단도 표기"
    s1 = np.arange(0, al.length, 1.0)
    xy1 = al.xy_at(s1)
    zones = station_zones(al, s1, xy1, ctx)
    half = max(ctx.station_straight, 1.0) / 2
    st_pts = []
    for st in ctx.ctrl.get("stations", []):
        zz = zone_of(st, al, s1, xy1, half, ctx.station_offset)
        if zz:
            st_pts.append((zz[2], float(np.interp(zz[2], s, g)), st.get("name", "")))
    st_zn = ctx.cm.station_zones([p[0] for p in st_pts], float(s[-1]))
    st_types, parts = [], np.zeros(4)
    wv = np.gradient(s)
    unit_ml = ctx.cm.mainline_unit(cls, z - g, urban)
    for (sc, zgs, nm), (za, zb) in zip(st_pts, st_zn):
        H = float(z_fn(np.array([sc]))[0]) - zgs
        us = float(np.interp(sc, s, urban))
        kind = ctx.cm.station_kind(H)
        if kind == "지하":
            hl = min(ctx.cm.Lst, zb - za) / 2
            za, zb = sc - hl, sc + hl
        m_ = (s >= za) & (s <= zb)
        ded = float((unit_ml * wv * m_).sum())
        n_, _d, b_, c_ = [float(v) for v in ctx.cm.station_parts(np.array(H), us, zb - za)]
        parts += (n_, ded, b_, c_)
        st_types.append((nm, sc, kind, H, "도시부" if us >= 0.5 else "일반부", n_ - ded + b_ + c_, n_, ded, b_, c_, zb - za))
    if st_pts:
        cost["정거장"] = float(parts[0] - parts[1] + parts[2] + parts[3])
    notes = []
    spirals = [(c.sta_TS, c.sta_SC) for c in al.curves if c.L > 0] + [(c.sta_CS, c.sta_ST) for c in al.curves if c.L > 0]
    for txt, _ in review_profile(al, prof, s, cls, zones, spirals, ctx) + review_plan(al, zones, ctx.crit):
        notes.append(txt)
    n_flat = sum(1 for c in crossings if c.get("how") == "평면교차(기준 위반)")
    if n_flat:
        notes.append(f"도로·철도·하천 평면교차 {n_flat}곳")
    r = Result(name, al, s, xy, g, z, cls, prof, q, cost, structures, 0.0, notes)
    r.mult = mult
    r.crossings = list(crossings)
    r.station_types = st_types
    r.urban = urban
    r.station_parts = {"정거장 노반": float(parts[0]), "정거장 구간 본선 공제": -float(parts[1]),
                       "역사 건축": float(parts[2]), "통신(역)": float(parts[3])}
    return r


def station_texts(doc, al, s_start, alt):
    """정거장 레이어의 글자 → 정거장. '역명 (1k510)' 처럼 측점이 있으면 그 측점, 없으면 글자 위치를 선형에 투영."""
    import re
    from railopt.terrain import _STA_LAYER
    from railopt.design_import import _sta_value
    want = f"대안{alt}_정거장"
    ents = [e for e in doc.modelspace().query("TEXT MTEXT") if _STA_LAYER.search(e.dxf.layer)]
    if any(e.dxf.layer == want for e in ents):
        ents = [e for e in ents if e.dxf.layer == want]
    elif any(re.match(r"대안\d+_", e.dxf.layer) for e in ents):
        return []
    s1 = np.arange(0, al.length, 1.0)
    xy1 = al.xy_at(s1)
    out = []
    for e in ents:
        txt = (e.dxf.text if e.dxftype() == "TEXT" else e.plain_text()).strip()
        name = re.sub(r"\s*\(.*?\)\s*$", "", txt).strip()
        if name in ("시점", "종점", "기점"):
            continue
        if not name or re.fullmatch(r"[\s\d.,+~:/()kKmM-]*", name):
            continue
        v = _sta_value(txt)
        if v is not None and -1 <= v - s_start <= al.length + 1:
            p = al.xy_at([min(max(v - s_start, 0.0), al.length)])[0]
        else:
            q = np.array([e.dxf.insert.x, e.dxf.insert.y])
            d = np.hypot(*(xy1 - q).T)
            if d.min() > 300:
                continue
            p = xy1[int(np.argmin(d))]
        out.append({"name": name, "xy": [float(p[0]), float(p[1])]})
    return out


# 정거장이 아닌 시설 (환기구·수직구·경사갱·작업구·변전소·신호소·분기점 …)
NOT_STATION = __import__("re").compile(r"환기|수직구|경사갱|작업구|출입구|변전|급전|구분소|신호소|분기|교량|터널|IC|JC|나들목|"
                                      r"교차|하천|도로|고속|국도|철도|시점|종점|과업", __import__("re").I)


# 설계도면 자체의 기준 충족 여부 검사 코드 (곡선반경·직선·완화곡선·원곡선·정거장 직선, 구배·구배길이·종곡선·정거장·터널 기울기)
DESIGN_CODES = {"H1", "H2", "H6", "H7", "H8", "V1", "V2", "V4", "V6", "V7", "V8"}


def station_pairs(doc, al, s_start):
    """'역명' 글자 + 바로 옆 'STA. 7km520.00' 글자 쌍(정거장 아이콘 등)을 정거장으로. 측점 값으로 선형 위 위치를 정함.
    곡선제원·측점·IP 글자 레이어는 제외."""
    import re
    from railopt.design_import import _sta_value
    skip = re.compile(r"곡선|측점|IP|제원|VIP|종단|표", re.I)
    by = {}
    for e in doc.modelspace().query("TEXT MTEXT"):
        lay = e.dxf.layer
        if skip.search(lay):
            continue
        try:
            txt = (e.dxf.text if e.dxftype() == "TEXT" else e.plain_text()).strip()
            q = (float(e.dxf.insert.x), float(e.dxf.insert.y))
        except Exception:
            continue
        if txt:
            by.setdefault(lay, []).append((txt, q))
    out, seen = [], set()
    for lay, items in by.items():
        stas = [(v, q) for txt, q in items for v in [_sta_value(txt)] if v is not None and re.search(r"STA|km|KM|\+", txt)]
        names = [(txt, q) for txt, q in items if _sta_value(txt) is None and "=" not in txt
                 and re.search(r"[가-힣A-Za-z]", txt) and len(txt) <= 24]
        for v, q in stas:
            if not names:
                break
            d = [math.hypot(q[0] - nq[0], q[1] - nq[1]) for _, nq in names]
            k = int(np.argmin(d))
            if d[k] > 400:
                continue
            nm = re.sub(r"(?<=[가-힣])\s+(?=[가-힣])", "", names[k][0]).strip()
            if nm in ("시점", "종점", "기점") or nm in seen or NOT_STATION.search(nm):
                continue
            sv = v - s_start
            if not (-50 <= sv <= al.length + 50):
                continue
            seen.add(nm)
            p_ = al.xy_at([min(max(sv, 0.0), al.length)])[0]
            out.append({"name": nm, "xy": [float(p_[0]), float(p_[1])], "sta": float(v)})
    out.sort(key=lambda d_: d_["sta"])
    return out


# 수치지형도 레이어 코드 (A0013111, F0017111 …): 원본 평면도 오버레이에서는 빼고 '수치지형도' 폴더로 따로
TOPO_PATS = ("[A-H]00[0-9][0-9]*", "N[A-H]00*", "*등고*", "*CONTOUR*", "*표고*")


def resolve_crs_cost(cfg, xy, files, texts):
    """도면 좌표계: 파일명 + 평면도 안의 글자(지명·주소)를 힌트로 원점을 판정. 직접 지정했으면 그대로 확인만."""
    from railopt.georef import detect_crs, nearest_place
    from railopt.output_kml import tm_to_lonlat
    hints = [Path(str(f)).stem for f in files] + [Path(str(f)).parent.name for f in files] + list(texts)[:20000]
    want = str(cfg["output"].get("crs", "auto")).strip()
    code, name, lo, la, where, others, sure = detect_crs(xy[:: max(1, len(xy) // 400)], hints)
    if want.lower() in ("", "auto", "자동"):
        if code is None:
            log(f"[좌표계] [경고] 자동 판정 실패 — {where}. [출력] 탭에서 도면 좌표계를 지정하세요.")
            cfg["output"]["crs"] = None
            return
        if sure:
            log(f"[좌표계] 자동 판정 {code}({name}) — 도면 위치 {where}")
        else:
            log(f"[좌표계] [확인 필요] 원점만 다르고 좌표 숫자가 같아 두 곳 이상이 가능합니다. 일단 {code}({name}) — {where}")
            log("  구글어스에서 '수치지형도'·'원본 평면도'가 위성사진과 어긋나면 [출력] 탭의 도면 좌표계를 지정하세요.")
        if others:
            log("  다른 후보: " + "; ".join(others))
        cfg["output"]["crs"] = code
    else:
        lon, lat = tm_to_lonlat(xy[:, 0], xy[:, 1], want)
        pl, d = nearest_place(float(np.median(lon)), float(np.median(lat)))
        log(f"[좌표계] 지정 {want} — 도면 위치 {float(np.median(lon)):.3f}°E {float(np.median(lat)):.3f}°N, {pl} 부근")
        if code and code != want.upper() and sure:
            log(f"  [경고] 자동 판정은 {code}({name}) — {where}")


def write_cost_kmz(path, out_plan, plan_f, terrain_dxfs, crs, name):
    """구글어스: ① 산정 노선(중심선·구조물·정거장) ② 원본 평면도(설계 레이어, 블록 포함) ③ 수치지형도(도로·건물·수계·계곡선).
    ③은 지형도 파일과 원본 평면도 안의 수치지형도 레이어에서 모음."""
    import zipfile
    from xml.sax.saxutils import escape
    from railopt.dxf2kml import convert, kml_document, base_map_kml
    folders, styles, bbox, crs = convert(out_plan, crs)
    extra = ""
    n_base = 0
    bx, n_base = base_map_kml(list(terrain_dxfs) + [plan_f], crs)
    try:
        of, ost, _, _ = convert(plan_f, crs, exclude=TOPO_PATS)
        styles.update(ost)
        inner = "".join(f"<Folder><name>{escape(lay)}</name>{''.join(pm)}</Folder>" for lay, pm in of.items())
        extra += f"<Folder><name>원본 평면도 ({escape(Path(plan_f).name)})</name>{inner}</Folder>"
        n_orig = sum(len(v) for v in of.values())
    except ValueError as ex:
        n_orig = 0
        log(f"  [경고] 원본 평면도를 구글어스로 바꾸지 못함: {ex}")
    extra = bx + extra
    folders = {f"산정 노선 — {k[4:] if k.startswith('대안1_') else k}": v for k, v in folders.items()}
    kml = kml_document(name, folders, styles, bbox, extra, hidden=("*회랑*",))
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("doc.kml", kml)
    log(f"  구글어스: 좌표계 {crs}, 수치지형도 {n_base:,}개 객체" + (" (지형도 파일·평면도 안의 지형도 레이어)" if n_base else
        " — 평면도에 수치지형도 레이어가 없고 지형도 파일도 없어 넣지 못함 ([지형도(선택)] 탭에 수치지형도 DXF 를 넣으세요)")
        + f", 원본 평면도 {n_orig:,}개 객체")


def _resolve(p, base):
    p = Path(str(p))
    return p if p.is_absolute() else (base / p)


def main(argv):
    from run_alignment import _out, _log_crossings
    t0 = time.time()
    if len(argv) >= 2 and all(a.lower().endswith(".dxf") for a in argv[:2]):
        plan_f, prof_f = Path(argv[0]).resolve(), Path(argv[1]).resolve()
        proj = plan_f.parent / "공사비산정_결과"
        proj.mkdir(parents=True, exist_ok=True)
        cfg_path = proj / "config.toml"
        if not cfg_path.exists():
            c = cost_defaults()
            c["design"]["plan_file"], c["design"]["profile_file"] = str(plan_f), str(prof_f)
            c["output"]["folder"] = "."
            dump_cost_config(c, cfg_path)
            log(f"[설정] 기본 설정을 만들었습니다: {cfg_path}  (단가·차량 등은 이 파일에서 바꾸세요)")
        cfg = load_cost_config(cfg_path)
        cfg["design"]["plan_file"], cfg["design"]["profile_file"] = str(plan_f), str(prof_f)
    else:
        cfg_path = Path(argv[0] if argv else "config.toml")
        cfg = load_cost_config(cfg_path)
    base = cfg["_base"]
    dc = cfg["design"]
    out_dir = (base / cfg["output"]["folder"]).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    for w in cfg["_warnings"]:
        log(f"[경고] {w}")
    if not dc["plan_file"] or not dc["profile_file"]:
        raise SystemExit("[오류] 평면선형 도면과 종단계획 도면을 모두 지정하세요 ([설계도면] 탭).")
    plan_f, prof_f = _resolve(dc["plan_file"], base), _resolve(dc["profile_file"], base)
    for f in (plan_f, prof_f):
        if not f.exists():
            raise SystemExit(f"[오류] 파일이 없습니다: {f}")
        if f.suffix.lower() == ".dwg":
            raise SystemExit("[오류] DWG 는 AutoCAD 에서 DXF 로 저장(SAVEAS → DXF)한 뒤 넣으세요.")
    crit = Criteria.from_config(cfg["criteria"])
    cm = CostModel(cfg)
    log(f"[설계기준] {crit.summary()}")

    # ------------------------------------------------------------------ 1. 도면 읽기
    log("[1/5] 설계도면 읽기 (선형계획 단계는 건너뜀)")
    log(f"  평면도: {plan_f.name}")
    pdoc, play, P, ptexts, parcs = read_plan(plan_f, dc)
    P, sta0_plan, onote = orient_plan(P, ptexts, bool(dc.get("reverse")))
    if onote:
        log(f"  {onote}")
    al, table, dmax, rnotes = reconstruct_alignment(P, crit, parcs)
    for n_ in rnotes:
        log(f"  ※ {n_}")
    if al is None:
        from railopt.fixed import follow_route
        log("  곡선이 그려지지 않은 IP선으로 보고 설계기준 곡선반경을 넣습니다.")
        fit, moves, dev = follow_route([list(p) for p in table], crit, [], station_length(cfg), log=log)
        al, dmax = fit.al, 0.0
        table = [(i, float(c.IP[0]), float(c.IP[1]), float(np.degrees(abs(c.I))), c.R, c.L, "좌" if c.s > 0 else "우")
                 for i, c in enumerate(al.curves, 1)]
    log(f"  평면선형 복원: IP {len(al.curves)}개, 연장 {al.length:,.2f}m (도면 선 {float(np.hypot(*np.diff(P, axis=0).T).sum()):,.2f}m), "
        f"도면과 최대 차이 {dmax:.3f}m")
    for i, x, y, I, R, L, side in table:
        log(f"    IP.{i} ({side}) I={I:.4f}°  R={R:,.1f}  L={L:,.1f}")
    if dmax > 0.5:
        log(f"  [경고] 복원한 선형이 도면과 {dmax:.2f}m 까지 다릅니다. 중심선 레이어·완화곡선 형식을 확인하세요.")

    log(f"  종단도: {prof_f.name}")
    pr = read_profile(prof_f, dc)
    sp, zp = pr["s"], pr["z"]
    s_start = float(dc.get("start_station", -1))
    if s_start < 0 and sta0_plan is not None and getattr(orient_plan, "snapped", False) and abs(sta0_plan - float(sp[0])) < 50:
        s_start = float(sta0_plan)               # 평면도 측점 글자(시점 'STA. 0km000' 등)가 있으면 그 값
    elif s_start < 0:
        s_start = float(sp[0])
    p_len = float(sp[-1] - sp[0])
    log(f"  종단 계획선: 측점 {sta(sp[0])} ~ {sta(sp[-1])} (길이 {p_len:,.2f}m), 평면 시점 측점 {sta(s_start)}")
    diff_a, diff_b = sp[0] - s_start, sp[-1] - (s_start + al.length)
    if abs(diff_a) > 1.0 or abs(diff_b) > 1.0:
        log(f"  [경고] 평면 연장과 종단 측점 범위가 다릅니다 (시점 {diff_a:+.1f}m, 종점 {diff_b:+.1f}m). "
            "모자란 구간은 끝 기울기로 연장합니다. 시점 측점·축척을 확인하세요.")
    ks, zs = extract_vips(sp, zp)
    ks_rel = ks - s_start
    ks_rel[0], ks_rel[-1] = min(ks_rel[0], 0.0), max(ks_rel[-1], al.length)
    gr0 = (zs[1] - zs[0]) / (ks[1] - ks[0])
    grn = (zs[-1] - zs[-2]) / (ks[-1] - ks[-2])
    zs = zs.copy()
    zs[0] = zs[1] - gr0 * (ks_rel[1] - ks_rel[0])
    zs[-1] = zs[-2] + grn * (ks_rel[-1] - ks_rel[-2])
    prof = Profile(ks_rel, zs, crit)
    srel = sp - s_start

    def z_fn(x):
        x = np.asarray(x, float)
        zz = np.interp(x, srel, zp)
        lo, hi = x < srel[0], x > srel[-1]
        zz[lo] = zp[0] + gr0 * (x[lo] - srel[0])
        zz[hi] = zp[-1] + grn * (x[hi] - srel[-1])
        return zz

    vip_only = len(sp) <= len(ks) + 2          # 계획선이 VIP 끼리만 이은 꺾은선 → 종곡선은 설계기준(종곡선반경)으로 넣음
    if vip_only:
        zp_line = z_fn

        def z_fn(x):
            x = np.asarray(x, float)
            zz = prof.z_at(np.clip(x, prof.ks[0], prof.ks[-1]))
            out_ = (x < prof.ks[0]) | (x > prof.ks[-1])
            zz[out_] = zp_line(x[out_])
            return zz
        log(f"  계획선이 VIP 만 이은 선이라 종곡선(R={crit.rv:,.0f}m, 설계기준)을 넣어 계획고를 계산합니다.")
    else:
        log("  계획고: 도면 계획선 그대로 (그려진 종곡선 포함)")
    log(f"  VIP {len(ks) - 2}개: " + ", ".join(f"{sta(k)} EL{z:,.2f}" for k, z in zip(ks[1:-1], zs[1:-1]))
        + f"  /  기울기: " + ", ".join(f"{g * 1000:+.2f}‰" for g in prof.gr))

    # ------------------------------------------------------------------ 지반고·정거장·지형도
    s, xy = al.sample(10.0)
    dem, ctrl = None, {"start": None, "end": None, "via": [], "avoid": [], "caution": [], "stations": []}
    terrain = [f for f in (cfg["input"].get("terrain_files") or []) if str(f).strip()]
    if terrain:
        from railopt.terrain import load_terrain
        log("  지형도 읽기 (지반선 없는 구간·도로·하천 교차 판정용)")
        dem, tctrl = load_terrain(cfg, out_dir)
        ctrl["features"] = tctrl.get("features")
        ctrl["stations"] = tctrl.get("stations", [])
    if pr["s_gl"] is not None:
        g = np.interp(s + s_start, pr["s_gl"], pr["z_gl"])
        cov = (s + s_start >= pr["s_gl"][0] - 1) & (s + s_start <= pr["s_gl"][-1] + 1)
        if not cov.all():
            if dem is not None:
                g = np.where(cov, g, dem.sample(xy[:, 0], xy[:, 1]))
            log(f"  [경고] 종단 지반선이 {float((~cov).sum() * 10):,.0f}m 구간을 덮지 않습니다"
                + (" — 지형도 값으로 채움" if dem is not None else " — 끝 값으로 이어 씀"))
        log(f"  지반고: 종단도 지반선 사용")
    elif dem is not None:
        g = dem.sample(xy[:, 0], xy[:, 1]).astype(float)
        log("  지반고: 종단도에 지반선이 없어 지형도에서 읽음")
    else:
        raise SystemExit("[오류] 종단도에서 지반선을 찾지 못했습니다. [설계도면] 탭의 '종단 지반선 레이어'를 넣거나, "
                         "지형도(수치지형도 DXF)를 함께 넣으세요.")
    if dem is None:
        dem = _ground_dem(xy, g)
    ctrl["start"], ctrl["end"] = [float(v) for v in al.ips[0]], [float(v) for v in al.ips[-1]]
    if dc.get("stations"):
        ctrl["stations"] = [{"name": d["name"], "xy": [float(d["x"]), float(d["y"])]} for d in dc["stations"]]
        log(f"  정거장: 설정값 {len(ctrl['stations'])}개")
    else:
        sts = station_texts(pdoc, al, s_start, int(dc.get("alt", 1) or 1))
    if not dc.get("stations") and sts:
        ctrl["stations"] = sts
        log(f"  정거장: 평면도 정거장 글자 {len(sts)}개 — " + ", ".join(f"{st['name']}" for st in sts))
    elif not dc.get("stations") and (sts := station_pairs(pdoc, al, s_start)):
        ctrl["stations"] = sts
        log(f"  정거장: 평면도의 역명+측점 표시 {len(sts)}개 — "
            + ", ".join(f"{st['name']}({fmt_sta(st['sta'])})" for st in sts))
    elif not dc.get("stations"):
        cc = dict(cfg["control"])
        cc["layer_route"] = [play]
        rc = read_controls([pdoc], cc)
        import re
        sts = rc.get("stations") or []
        for st in sts:
            st["name"] = re.sub(r"\s*\(.*?\)\s*$", "", str(st.get("name", ""))).strip() or st.get("name")
        if sts:
            ctrl["stations"] = sts
        if ctrl["stations"]:
            log(f"  정거장: 평면도에서 {len(ctrl['stations'])}개 인식 — " + ", ".join(st["name"] for st in ctrl["stations"]))
            if rc.get("station_note"):
                log("    " + rc["station_note"].split("\n")[0])
        else:
            log("  정거장: 찾지 못함 (시점·종점만으로 TPS) — [설계도면] 탭에 '역명, X, Y' 로 넣을 수 있습니다")
    cfg["tps"].setdefault("terminal_merge", 1000.0)   # 노선 끝 1km 안의 정거장(인상선 너머)은 시·종착역
    cfg["control"]["start_level"] = cfg["control"]["end_level"] = "free"   # 계획고는 도면값 (시·종점 지반고 맞춤 검사 안 함)
    resolve_crs_cost(cfg, xy, [plan_f, prof_f] + [Path(str(f)) for f in terrain], [t_[2] for t_ in ptexts])
    if not float(cfg["output"].get("start_station") or 0):
        cfg["output"]["start_station"] = s_start

    # ------------------------------------------------------------------ 2. 공사비
    log("[2/5] 구조물 판정·공사비")
    ctx = Context(dem, ctrl, crit, cm, cfg, e_max=None)
    crs = []
    if ctx.feats is not None:
        from railopt.crossing import analyze
        crs = analyze(al, ctx.feats, dem, cm.Bw)
    drawn = None
    if dc.get("use_drawn_structures", True) and pr.get("structures"):
        drawn = [dict(d, a=max(0.0, d["s0"] - s_start), b=min(al.length, d["s1"] - s_start)) for d in pr["structures"]]
        drawn = [d for d in drawn if d["b"] > d["a"]]
        if drawn:
            nb = sum(d["b"] - d["a"] for d in drawn if d["kind"] == 1)
            nt = sum(d["b"] - d["a"] for d in drawn if d["kind"] == 2)
            log(f"  구조물: 종단도 표기 {len(drawn)}개를 그대로 사용 (교량 {nb:,.0f}m, 터널 {nt:,.0f}m, 나머지 토공) — "
                + ", ".join(f"{d['name']} {sta(d['s0'], 0, 0)}~{sta(d['s1'], 0, 0)}" for d in drawn))
    r = evaluate_design(al, prof, z_fn, s, xy, g, ctx, "설계노선", crs, drawn)
    r.design = {"table": table, "dmax": dmax, "plan": plan_f.name, "profile": prof_f.name, "layer": play,
                "h_note": pr["h_note"], "v_note": pr["v_note"], "ks": ks, "zs": zs, "s_start": s_start}
    results = [r]
    for st in r.structures:
        log(f"    {st['name']} {st['type']} {sta(st['s0'], s_start, 0)}~{sta(st['s1'], s_start, 0)} L={st['length']:,.0f}m")
    log(f"  ▶ 연장 {r.q['연장'] / 1000:.3f}km, 토공 {r.q['토공연장']:,.0f}m, 교량 {r.q['교량연장']:,.0f}m, "
        f"터널 {r.q['터널연장']:,.0f}m, 개략공사비 {r.total_cost / 1e8:,.0f}억원")
    log("    " + ", ".join(f"{k} {v / 1e8:,.0f}억" for k, v in r.cost.items() if v))
    for nm, sc, kind, H, area, tot, *_ in getattr(r, "station_types", []):
        log(f"    정거장 {nm} {sta(sc, s_start, 0)}: {kind} (계획고−지반 {H:+.1f}m, {area}) {tot / 1e8:,.0f}억")
    if r.notes:
        log("  설계기준 검토: " + "; ".join(r.notes))
    _log_crossings(results)

    # ------------------------------------------------------------------ 3. TPS
    tps_pngs, outs = {}, []
    if cfg["tps"]["enabled"]:
        log("[3/5] TPS 열차운행 시뮬레이션")
        from railopt.tps import run_tps
        from railopt.preview import write_tps_png
        r.tps = run_tps(r, ctrl, crit, cfg)
        t = r.tps.totals()
        log(f"  역 {len(r.tps.stations)}개, TPS {t['tps_min']:.2f}분 / 영업운전 {t['op_min']:.2f}분, "
            f"표정속도 {t['op_speed']:.2f}km/h, 소비전력 {t['e_net']:,.1f}kWh"
            + (f"  ※ {', '.join(r.tps.notes)}" if r.tps.notes else ""))
        png = _out(out_dir / "TPS_설계노선.png")
        write_tps_png(png, r, "설계노선")
        tps_pngs[1] = png
        outs.append(png)

    # ------------------------------------------------------------------ 4. 검증
    log("[4/5] 설계기준 자체검증")
    from railopt.verify import verify_results
    ck = verify_results(results, ctrl, crit, cm, cfg)
    # 이 버전은 이미 끝난 설계도면을 그대로 쓰므로, 도면 자체가 설계기준에 못 미치는 항목은 '오류'(프로그램 결함)가
    # 아니라 '경고'(설계 검토사항)로 표시
    ck.items = [("경고", a, c, m + " — 설계도면 그대로 (기준 검토사항)") if lv == "오류" and c in DESIGN_CODES
                else (lv, a, c, m) for lv, a, c, m in ck.items]

    # ------------------------------------------------------------------ 5. 출력
    log("[5/5] 도면·엑셀 출력")
    from railopt.output_dxf import write_plan, write_profile
    from railopt.output_excel import write_excel
    f_plan = _out(out_dir / "평면_설계노선.dxf")
    f_prof = _out(out_dir / "종단_설계노선.dxf")
    f_xls = _out(out_dir / "공사비_TPS_산정표.xlsx")
    write_plan(f_plan, results, ctrl, cfg)
    write_profile(f_prof, results, cfg)
    write_excel(f_xls, results, crit, cfg, tps_pngs, ck)
    write_design_sheet(f_xls, r)
    outs = [f_xls, f_plan, f_prof] + outs
    if cfg["output"]["preview_png"]:
        from railopt.preview import write_previews
        p1, p2 = _out(out_dir / "미리보기_평면.png"), _out(out_dir / "미리보기_종단.png")
        write_previews(p1, p2, dem, ctrl, results, crs=cfg["output"].get("crs"),
                       base=float(cfg["output"].get("start_station", 0.0)))
        outs += [p1, p2]
    if cfg["output"].get("google_earth", True) and cfg["output"].get("crs"):
        from railopt.terrain import expand_files
        fk = _out(out_dir / "구글어스_설계노선.kmz")
        try:
            tfiles = [f for f in expand_files(terrain, base) if f.suffix.lower() == ".dxf"] if terrain else []
            write_cost_kmz(fk, f_plan, plan_f, tfiles, cfg["output"]["crs"], f"{plan_f.stem} 설계노선")
            outs.append(fk)
        except ValueError as e:
            log(f"[경고] 구글어스 파일을 만들지 못했습니다: {e}")

    log("\n================ 산정 결과 ================")
    log(f"연장 {r.q['연장'] / 1000:,.3f}km  토공 {r.q['토공연장']:,.0f}m  교량 {r.q['교량연장']:,.0f}m  터널 {r.q['터널연장']:,.0f}m"
        f"  최소R {min([c.R for c in al.curves], default=0):,.0f}  최급 {np.abs(prof.gr).max() * 1000:.1f}‰")
    log(f"개략공사비 {r.total_cost / 1e8:,.0f}억원")
    if getattr(r, "tps", None):
        t = r.tps.totals()
        log(f"TPS {t['tps_min']:.2f}분, 영업운전 {t['op_min']:.2f}분, 표정속도 {t['op_speed']:.2f}km/h")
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


def write_design_sheet(path, r):
    """엑셀에 '설계도면 읽기' 시트: 읽은 레이어·축척, 복원한 IP 표, VIP 표."""
    import openpyxl
    from openpyxl.styles import Font
    d = r.design
    wb = openpyxl.load_workbook(path)
    for w in wb.worksheets:                       # 대안 자동생성용 시트 이름을 이 버전에 맞게
        if w.title == "대안비교":
            w.title = "공사비 총괄"
            if isinstance(w["A1"].value, str) and "대안 비교표" in w["A1"].value:
                w["A1"].value = "설계선형 공사비·TPS 산정표 (도면 선형 그대로, 개략)"
        elif w.title.startswith("대안1_"):
            w.title = "설계노선_" + w.title[4:]
    ws = wb.create_sheet("설계도면 읽기", 1)
    b = Font(bold=True)
    ws.append(["설계도면에서 읽은 선형 (선형계획 단계 없이 도면 그대로)"])
    ws["A1"].font = Font(bold=True, size=13)
    ws.append([f"평면도 {d['plan']} — 중심선 레이어 '{d['layer']}', 복원 선형과 도면 최대 차이 {d['dmax']:.3f}m"])
    ws.append([f"종단도 {d['profile']} — 가로: {d['h_note']}"])
    ws.append([f"종단도 세로: {d['v_note']}"])
    ws.append([])
    ws.append(["평면 IP", "X", "Y", "교각 I(°)", "R(m)", "완화곡선 L(m)", "방향", "BTC 측점", "ETC 측점"])
    for c in ws[ws.max_row]:
        c.font = b
    for (i, x, y, I, R, L, side), cv in zip(d["table"], r.align.curves):
        ws.append([f"IP.{i}", round(x, 4), round(y, 4), round(I, 4), round(R, 2), round(L, 2), side,
                   sta(cv.sta_TS, d["s_start"]), sta(cv.sta_ST, d["s_start"])])
    ws.append([])
    ws.append(["종단 VIP", "측점", "계획고(m)", "앞 기울기(‰)", "종곡선 길이(m)"])
    for c in ws[ws.max_row]:
        c.font = b
    pr = r.prof
    for i, (k, z) in enumerate(zip(d["ks"], d["zs"])):
        lab = "시점" if i == 0 else ("종점" if i == len(d["ks"]) - 1 else f"VIP.{i}")
        ws.append([lab, sta(k), round(float(z), 3), round(float(pr.gr[i - 1]) * 1000, 3) if i > 0 else "",
                   round(float(pr.vcl[i]), 1) if 0 < i < len(pr.vcl) else ""])
    for col, wdt in zip("ABCDEFGHI", (12, 16, 16, 12, 12, 14, 8, 14, 14)):
        ws.column_dimensions[col].width = wdt
    wb.save(path)


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    except DesignError as e:
        print(e)
        sys.exit(1)
