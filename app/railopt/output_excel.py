"""엑셀 출력: 대안 비교표, 평면·종단 제원표, 구조물표, 측점별 계획고."""
import numpy as np
from openpyxl import Workbook
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side

from .cost import NAMES
from .fmt import sta, dms

THIN = Side(style="thin", color="999999")
BOX = Border(left=THIN, right=THIN, top=THIN, bottom=THIN)
HEAD = PatternFill("solid", fgColor="DDE7F3")
BEST = PatternFill("solid", fgColor="FFF2CC")
CENTER = Alignment(horizontal="center", vertical="center", wrap_text=True)


def _table(ws, r0, headers, rows, widths=None, fmts=None):
    for j, hd in enumerate(headers, 1):
        c = ws.cell(r0, j, hd)
        c.fill, c.font, c.border, c.alignment = HEAD, Font(bold=True), BOX, CENTER
    for i, row in enumerate(rows, 1):
        for j, v in enumerate(row, 1):
            c = ws.cell(r0 + i, j, v)
            c.border = BOX
            if fmts and fmts[j - 1] and isinstance(v, (int, float)):
                c.number_format = fmts[j - 1]
    if widths:
        for j, w in enumerate(widths, 1):
            ws.column_dimensions[ws.cell(1, j).column_letter].width = w
    return r0 + len(rows) + 1


def _tps_table(ws, row, tp, title):
    """보고서 양식: 구분 | 역간거리(km) | TPS 결과(시간·속도) | 전력량(kWh) | 영업운전(보정·영업·속도) | 정차시분"""
    ws.cell(row, 1, title).font = Font(bold=True, size=11)
    h1, h2 = row + 1, row + 2
    heads = [("구분", 1, 1), ("역간\n거리\n(km)", 2, 2), ("TPS 결과", 3, 4), ("전력량\n(kWh)", 5, 5),
             ("영업운전", 6, 8), ("정차\n시분", 9, 9)]
    for txt, a, b in heads:
        ws.cell(h1, a, txt)
        if a == b:
            ws.merge_cells(start_row=h1, start_column=a, end_row=h2, end_column=b)
        else:
            ws.merge_cells(start_row=h1, start_column=a, end_row=h1, end_column=b)
    for j, txt in zip((3, 4, 6, 7, 8), ["시간\n(분)", "속도\n(km/h)", "보정\n(분)", "영업\n(분)", "속도\n(km/h)"]):
        ws.cell(h2, j, txt)
    for rr in (h1, h2):
        for j in range(1, 10):
            c = ws.cell(rr, j)
            c.fill, c.font, c.border, c.alignment = HEAD, Font(bold=True), BOX, CENTER
    ws.row_dimensions[h2].height = 32
    fm = [None, "0.000", "0.00", "0", "0.00", "0.00", "0.00", "0", "0.0"]
    m = 1 + tp.margin / 100.0
    row = h2 + 1
    for sg in tp.segments:
        vals = [f"{sg.frm} - {sg.to}", sg.dist / 1000, sg.tps_min, sg.tps_speed, sg.e_net,
                sg.tps_min * m, sg.op_min, sg.op_speed, sg.dwell_min or None]
        for j, v in enumerate(vals, 1):
            c = ws.cell(row, j, v)
            c.border, c.number_format = BOX, fm[j - 1] or "General"
            c.alignment = Alignment(horizontal="center")
        row += 1
    t = tp.totals()
    tot_min = t["op_min"] + t["dwell_min"]
    vals = ["표정시간/표정속도", t["dist"] / 1000, t["tps_min"], t["tps_speed"], t["e_net"],
            t["tps_min"] * m, t["op_min"], t["op_speed"], t["dwell_min"]]
    for j, v in enumerate(vals, 1):
        c = ws.cell(row, j, v)
        c.border, c.number_format, c.font = BOX, fm[j - 1] or "General", Font(bold=True)
        c.fill, c.alignment = BEST, Alignment(horizontal="center")
    ws.cell(row + 1, 1, f"※ 표정시간 {tot_min:.2f}분 (영업운전 {t['op_min']:.2f}분 + 정차 {t['dwell_min']:.2f}분), "
                        f"표정속도 {t['sched_speed']:.1f}km/h = 역간거리 합 ÷ 표정시간.  "
                        f"정차 제외 영업운전 속도 {t['op_speed']:.1f}km/h").font = Font(size=9, color="555555")
    row += 2
    for note in tp.notes:
        ws.cell(row, 1, "※ " + note).font = Font(color="C00000")
        row += 1
    return row


def write_tps_sheet(wb, n, r, png=None):
    """보고서 양식으로 방향별(시점→종점, 종점→시점) 역간 TPS 표와 그 아래 운전곡선도."""
    from openpyxl.drawing.image import Image as XLImage
    from .preview import tps_direction_png
    tp = r.tps
    ws = wb.create_sheet(f"대안{n}_TPS")
    ws["A1"] = f"대안{n} {r.name} — 열차운행 시뮬레이션 (TPS)"
    ws["A1"].font = Font(bold=True, size=13)
    tr = tp.train
    ws["A2"] = (f"차량: {tr.name}, 최고 {tr.vmax:.0f}km/h, 중량 {tr.mass_t:.0f}t, 출력 {tr.power_kW:,.0f}kW  /  "
                f"보정 = TPS × (1+{tp.margin:g}%), 영업 = 보정을 {tp.round_min:g}분 단위 올림  /  "
                f"전력량 = 역행 소비 − 회생 (보조전원 포함)")
    if getattr(tp, "cond", ""):
        ws["A3"] = "적용 조건 — " + tp.cond
    row = 5
    dirs = [tp] + ([tp.rev] if getattr(tp, "rev", None) is not None else [])
    for k, d in enumerate(dirs):
        lab = d.label or ("정방향" if k == 0 else "역방향")
        row = _tps_table(ws, row, d, f"{'①②'[k] if k < 2 else ''} {lab}  ({'시점 → 종점' if k == 0 else '종점 → 시점'})")
        img = XLImage(tps_direction_png(d))
        img.width, img.height = img.width * 0.62, img.height * 0.62
        ws.add_image(img, f"A{row}")
        row += int(img.height / 20) + 3
    for j, w in enumerate([24, 9, 9, 9, 11, 9, 9, 9, 8], 1):
        ws.column_dimensions[ws.cell(1, j).column_letter].width = w


def write_check_sheet(wb, ck):
    ws = wb.create_sheet("자체검증", 1)
    ws["A1"] = "자체검증 결과 — 결과값을 독립적으로 다시 계산해 기준 준수 여부 확인"
    ws["A1"].font = Font(bold=True, size=13)
    ws["A2"] = (f"오류 {ck.n_err}건 / 경고 {ck.n_warn}건.  오류=프로그램 결함 또는 미표시 기준위반, "
                "경고=지형·조건상 기준을 다 지키지 못해 검토사항에 표시된 항목")
    rules = [("H1", "곡선반경 ≥ 최소곡선반경"), ("H2", "곡선 사이 직선 ≥ 최소직선"), ("H3", "시·종점 좌표 일치"),
             ("H4", "선형 좌표·방위 연속 (1m 간격)"), ("H5", "곡선 제원(TL·요소길이) 정합"),
             ("H6", "완화곡선 길이 ≥ 규정 최소 (제8조)"), ("H7", "원곡선 길이 ≥ 최소 (제9조)"),
             ("H8", "정거장 직선구간에 곡선 없음 (제22조)"),
             ("V1", "구배 ≤ 최급구배"), ("V2", "구배 구간 ≥ 최소길이"), ("V3", "시·종점 계획고"),
             ("V4", "종곡선 겹침 없음"), ("V5", "계획고 연속성"), ("V6", "정거장 구간 기울기 (KR C-13010)"),
             ("V7", "터널 내 최소 기울기 (KR C-12010)"), ("V8", "종곡선이 완화곡선 밖 (KR C-02030)"), ("Z1", "회피구역 미통과"),
             ("Z2", "경유점·정거장 통과"), ("S1", "구조물 판정 기준 일치"), ("S2", "토공+교량+터널 = 연장"),
             ("C1", "공사비 유효값"), ("T1", "운행속도 ≤ 제한속도"), ("T2", "역 정차·구간 연속"),
             ("T3", "시간·에너지 물리적 타당성"), ("T4", "영업운전 시분 산정"), ("T5", "견인력 부족 여부"),
             ("T6", "정거장 투영")]
    rows = [[code, desc, "통과" if not any(i[2] == code for i in ck.items) else
             ("오류" if any(i[2] == code and i[0] == "오류" for i in ck.items) else "경고")] for code, desc in rules]
    _table(ws, 4, ["코드", "검사 항목", "결과"], rows, [8, 36, 10, 60])
    r0 = 6 + len(rows)
    if ck.items:
        _table(ws, r0, ["구분", "대안", "코드", "내용"], [[a, b, c, d] for a, b, c, d in ck.items])
    for row in ws.iter_rows(min_row=5, max_row=4 + len(rows), min_col=3, max_col=3):
        for c in row:
            c.font = Font(bold=True, color={"통과": "1A7F37", "경고": "B7791F", "오류": "C00000"}[c.value])


def write_excel(path, results, crit, cfg, tps_pngs=None, ck=None):
    base = float(cfg["output"]["start_station"])
    wb = Workbook()
    ws = wb.active
    ws.title = "대안비교"
    ws["A1"] = "철도선형 대안 비교표 (자동생성, 개략)"
    ws["A1"].font = Font(bold=True, size=14)
    ws["A2"] = crit.summary()
    best = min(range(len(results)), key=lambda i: results[i].total_cost)
    headers = ["구분", "단위"] + [f"대안{n}\n{r.name}" for n, r in enumerate(results, 1)]
    items = [
        ("총연장", "km", lambda r: r.q["연장"] / 1000, "0.000"),
        ("토공 연장", "m", lambda r: r.q["토공연장"], "#,##0"),
        ("교량 연장", "m", lambda r: r.q["교량연장"], "#,##0"),
        ("교량 개소", "개소", lambda r: r.q["교량개소"], "0"),
        ("터널 연장", "m", lambda r: r.q["터널연장"], "#,##0"),
        ("터널 개소", "개소", lambda r: r.q["터널개소"], "0"),
        ("구조물 비율", "%", lambda r: (r.q["교량연장"] + r.q["터널연장"]) / r.q["연장"] * 100, "0.0"),
        ("최소곡선반경", "m", lambda r: min([c.R for c in r.align.curves], default=0), "#,##0"),
        ("곡선 개소", "개소", lambda r: len(r.align.curves), "0"),
        ("최급구배", "‰", lambda r: float(np.abs(r.prof.gr).max() * 1000), "0.0"),
        ("절토량", "m³", lambda r: r.q["절토량"], "#,##0"),
        ("성토량", "m³", lambda r: r.q["성토량"], "#,##0"),
        ("사토량", "m³", lambda r: r.q["사토량"], "#,##0"),
        ("순성토량", "m³", lambda r: r.q["순성토량"], "#,##0"),
        ("최대 절토고", "m", lambda r: r.q["최대절토고"], "0.0"),
        ("최대 성토고", "m", lambda r: r.q["최대성토고"], "0.0"),
        ("용지면적", "m²", lambda r: r.q["용지면적"], "#,##0"),
    ]
    if getattr(results[0], "tps", None):
        items += [
            ("TPS 운전시분", "분", lambda r: r.tps.totals()["tps_min"], "0.00"),
            ("영업운전시분", "분", lambda r: r.tps.totals()["op_min"], "0.00"),
            ("표정속도(정차 제외)", "km/h", lambda r: r.tps.totals()["op_speed"], "0.00"),
            ("표정속도(정차 포함)", "km/h", lambda r: r.tps.totals()["sched_speed"], "0.00"),
            ("소비전력량(계)", "kWh", lambda r: r.tps.totals()["e_net"], "#,##0.0"),
        ]
    for k in results[0].cost:
        items.append((f"공사비-{k}", "억원", lambda r, k=k: r.cost[k] / 1e8, "#,##0.0"))
    items.append(("개략 총공사비", "억원", lambda r: r.total_cost / 1e8, "#,##0.0"))
    items.append(("km당 공사비", "억원/km", lambda r: r.total_cost / 1e8 / (r.q["연장"] / 1000), "#,##0.0"))
    items.append(("검토사항", "", lambda r: ", ".join(r.notes) or "-", None))
    rows = [[nm, u] + [f(r) for r in results] for nm, u, f, _ in items]
    fm = {i: f for i, (_, _, _, f) in enumerate(items)}
    _table(ws, 4, headers, rows, [18, 9] + [20] * len(results))
    for i in range(len(rows)):
        for j in range(len(results)):
            c = ws.cell(5 + i, 3 + j)
            if fm[i]:
                c.number_format = fm[i]
            if j == best:
                c.fill = BEST
    ws.row_dimensions[4].height = 32
    rr = 6 + len(rows)
    ws.cell(rr, 1, f"※ 노란색: 개략공사비 최저 대안 (대안{best + 1})").font = Font(color="996600")
    ws.cell(rr + 1, 1, "※ 단가·단면·구조물 판정기준은 config.toml 값이며 회사 단가로 교체해서 사용하세요.")

    for n, r in enumerate(results, 1):
        al = r.align
        w = wb.create_sheet(f"대안{n}_평면")
        rows = [["시점", al.ips[0][0], al.ips[0][1], "", "", "", "", "", "", sta(0, base), "", "", ""]]
        for i, c in enumerate(al.curves, 1):
            rows.append([f"IP.{i}", c.IP[0], c.IP[1], ("좌 " if c.s > 0 else "우 ") + dms(c.I), c.R, c.L,
                         c.TL, c.CL, c.cant, sta(c.sta_TS, base), sta(c.sta_SC, base), sta(c.sta_CS, base),
                         sta(c.sta_ST, base)])
        rows.append(["종점", al.ips[-1][0], al.ips[-1][1], "", "", "", "", "", "", sta(al.length, base), "", "", ""])
        _table(w, 1, ["IP", "X(동)", "Y(북)", "교각(I)", "R(m)", "완화곡선L(m)", "TL(m)", "CL(m)", "캔트(mm)",
                      "BTC", "BCC", "ECC", "ETC"], rows, [8, 14, 14, 18, 9, 12, 11, 11, 9, 13, 13, 13, 13],
               [None, "#,##0.000", "#,##0.000", None, "#,##0", "#,##0", "#,##0.00", "#,##0.00", "0"] + [None] * 4)

        w = wb.create_sheet(f"대안{n}_종단")
        pr = r.prof
        rows = []
        for i in range(len(pr.ks)):
            lab = "시점" if i == 0 else ("종점" if i == len(pr.ks) - 1 else f"VIP.{i}")
            g_in = pr.gr[i - 1] * 1000 if i > 0 else None
            g_out = pr.gr[i] * 1000 if i < len(pr.gr) else None
            rows.append([lab, sta(pr.ks[i], base), pr.zs[i], g_in, g_out, pr.vcl[i] or None,
                         float(np.interp(pr.ks[i], r.s, r.g))])
        _table(w, 1, ["VIP", "측점", "계획고(m)", "전구배(‰)", "후구배(‰)", "종곡선장(m)", "지반고(m)"], rows,
               [9, 13, 12, 11, 11, 12, 12], [None, None, "0.00", "+0.00;-0.00", "+0.00;-0.00", "0.0", "0.00"])

        w = wb.create_sheet(f"대안{n}_구조물")
        rows = [[st["name"], st["type"], sta(st["s0"], base), sta(st["s1"], base), st["length"], st["hmax"],
                 st.get("reason") or "높이 기준"] for st in r.structures]
        _table(w, 1, ["번호", "구분", "시작측점", "끝측점", "연장(m)", "최대높이·심도(m)", "사유"], rows,
               [8, 8, 13, 13, 11, 16, 30], [None, None, None, None, "#,##0", "0.0", None])

        # 노선 통과 분석: 노선이 지형도의 도로·철도·하천·건물을 어디서 지나고 어떻게 처리했는지
        cr = getattr(r, "crossings", None) or []
        if cr:
            from .crossing import KIND_NAME
            w = wb.create_sheet(f"대안{n}_통과분석")
            rows = []
            for c in cr:
                zc = float(np.interp(c["sc"], r.s, r.z))
                k = int(r.cls[int(np.argmin(np.abs(r.s - c["sc"])))])
                if c["kind"] == "building":
                    a_, b_ = np.searchsorted(r.s, [c["s0"], c["s1"]])
                    ks = set(int(v) for v in r.cls[max(0, a_ - 1):min(len(r.s), b_ + 1)])
                    how = "지하 통과" if ks == {2} else ("교량" if ks == {1} else "지상 통과(보상)")
                    rows.append([KIND_NAME[c["kind"]], sta(c["s0"], base), sta(c["s1"], base), c["width"],
                                 None, zc, None, how])
                else:
                    rows.append([KIND_NAME[c["kind"]], sta(c["s0"], base), sta(c["s1"], base), c["width"],
                                 c["zr"], zc, c.get("H"), c.get("how") or NAMES[k]])
            _table(w, 1, ["대상", "시작측점", "끝측점", "폭·길이(m)", "지물 지반고", "계획고", "계획고−지반(m)", "처리"],
                   rows, [8, 13, 13, 11, 12, 10, 14, 20],
                   [None, None, None, "0.0", "0.00", "0.00", "+0.0;-0.0", None])
            w.freeze_panes = "A2"

        w = wb.create_sheet(f"대안{n}_측점")
        step = float(cfg["output"]["station_interval"])
        sv = np.arange(0, r.s[-1] + 1e-6, step)
        if sv[-1] < r.s[-1] - 1e-3:
            sv = np.append(sv, r.s[-1])
        xy = al.xy_at(sv)
        gv, zv = np.interp(sv, r.s, r.g), np.interp(sv, r.s, r.z)
        cv = r.cls[np.clip(np.searchsorted(r.s, sv), 0, len(r.s) - 1)]
        rows = [[sta(a, base), p[0], p[1], b, c, c - b, NAMES[int(k)]] for a, p, b, c, k in zip(sv, xy, gv, zv, cv)]
        _table(w, 1, ["측점", "X(동)", "Y(북)", "지반고", "계획고", "절성고(+성/-절)", "구분"], rows,
               [13, 14, 14, 10, 10, 14, 8], [None, "#,##0.000", "#,##0.000", "0.00", "0.00", "+0.00;-0.00", None])
        w.freeze_panes = "A2"
        if getattr(r, "tps", None):
            write_tps_sheet(wb, n, r, (tps_pngs or {}).get(n))
    if ck is not None:
        write_check_sheet(wb, ck)
    wb.save(path)


def write_variant_sheet(path, variants, alt_label):
    """대안비교표.xlsx 에 '종단3안_비교' 시트 추가 — 같은 평면선형의 토공형·교량형·터널형 종단."""
    from openpyxl import load_workbook
    wb = load_workbook(path)
    ws = wb.create_sheet("종단3안_비교", 1)
    hd = PatternFill("solid", fgColor="DDE7F3")
    ws.append([f"종단 3안 비교 — 평면선형 {alt_label} (공사비: 예타 세부지침 단가 × ES 보정, 억원)"])
    ws["A1"].font = Font(bold=True, size=12)
    ws.append(["항목", "단위"] + [v.name for v in variants])
    for c in ws[2]:
        c.font, c.fill = Font(bold=True), hd
    best = min(v.total_cost for v in variants)
    rows = [("토공 연장", "m", lambda v: round(v.q["토공연장"])),
            ("교량 연장", "m", lambda v: round(v.q["교량연장"])),
            ("터널 연장", "m", lambda v: round(v.q["터널연장"])),
            ("교량 개소", "개", lambda v: v.q["교량개소"]),
            ("터널 개소", "개", lambda v: v.q["터널개소"]),
            ("최급구배", "‰", lambda v: round(float(np.abs(v.prof.gr).max() * 1000), 1)),
            ("절토량", "m³", lambda v: round(v.q["절토량"])),
            ("성토량", "m³", lambda v: round(v.q["성토량"]))]
    keys = []
    for v in variants:
        for k in v.cost:
            if k not in keys:
                keys.append(k)
    for k in keys:
        rows.append((f"공사비-{k}", "억원", lambda v, k=k: round(v.cost.get(k, 0.0) / 1e8, 1)))
    rows += [("공사비 합계", "억원", lambda v: round(v.total_cost / 1e8, 1)),
             ("최저안 대비", "억원", lambda v: round((v.total_cost - best) / 1e8, 1)),
             ("정거장 형식", "", lambda v: ", ".join(f"{t[0]} {t[2]}({t[3]:+.0f}m)" for t in getattr(v, "station_types", []))),
             ("구조물", "", lambda v: ", ".join(f"{s['name']} {sta(s['s0'], 0, dec=0)}~{sta(s['s1'], 0, dec=0)}"
                                               for s in v.structures)),
             ("시·종점 계획고(지반)", "m", lambda v: f"{v.z[0]:.1f}({v.g[0]:.1f}) / {v.z[-1]:.1f}({v.g[-1]:.1f})"
                                                   + (" — 자유" if getattr(v, "free_ends", False) else " — 설정값")),
             ("도로 평면 점유(이설 필요)", "곳", lambda v: getattr(v, "road_flat", 0)),
             ("자체검증", "", lambda v: f"오류 {v.check.n_err} / 경고 {v.check.n_warn}" if getattr(v, "check", None) else "")]
    for name, unit, f in rows:
        ws.append([name, unit] + [f(v) for v in variants])
        if name in ("공사비 합계", "최저안 대비"):
            for c in ws[ws.max_row]:
                c.font = Font(bold=True)
    ws.column_dimensions["A"].width = 26
    ws.column_dimensions["B"].width = 7
    for col in "CDE":
        ws.column_dimensions[col].width = 34
    for row in ws.iter_rows(min_row=3):
        for c in row[2:]:
            c.alignment = Alignment(wrap_text=True, vertical="top")
    ws.append([])
    for line in ["※ 토공형·교량형·터널형: 종단 최적화 때 해당 형식 외의 단가에 20배를 걸어 그 형식을 우선합니다.",
                 "   지형상 불가능한 곳(높은 산은 터널, 도로·하천 횡단은 교량/지하 등)은 형식과 관계없이 정해집니다.",
                 "   공사비는 세 안 모두 실제 단가(배율 없음)로 다시 계산한 값입니다.",
                 "※ 교량형은 설정한 시·종점 계획고 그대로, 토공형·터널형은 시·종점 계획고를 자유로 두어 그 형식이 가능한 높이를 찾습니다.",
                 "※ 토공형은 노선이 도로를 따라가는 구간에서 도로를 평면으로 점유(도로 이설)하는 안입니다 — 도로 이설비는 포함하지 않았습니다.",
                 "   철도·하천 횡단은 세 안 모두 입체(교량/지하)로 처리합니다."]:
        ws.append([line])
    wb.save(path)
