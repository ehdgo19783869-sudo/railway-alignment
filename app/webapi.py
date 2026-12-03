"""웹 화면(브라우저)과 계산 엔진 사이의 연결부.

브라우저 안의 Pyodide 에서 실행됩니다. 엔진(railopt, run_alignment.py)은 PC용과 같은 파일을 씁니다.
"""
import copy
import io
import json
import shutil
import tomllib
import zipfile
from pathlib import Path

import matplotlib
from matplotlib import font_manager

matplotlib.use("Agg")
_FONT = Path(__file__).with_name("fonts") / "NanumGothic.ttf"
if _FONT.exists():
    font_manager.fontManager.addfont(str(_FONT))

import matplotlib.pyplot as plt  # noqa: E402

from railopt import schema  # noqa: E402
from railopt.config import DEFAULTS, _merge  # noqa: E402

ROOT = Path(__file__).resolve().parent
WORK = Path("/work")
INPUT = WORK / "입력"
PROJ = WORK / "프로젝트"


def _fix_font():
    # preview.py 가 불러올 때 'Malgun Gothic' 을 지정하므로, 먼저 불러온 뒤 웹용 한글 글꼴로 바꿉니다.
    import railopt.preview  # noqa: F401
    plt.rcParams["font.family"] = "NanumGothic"
    plt.rcParams["axes.unicode_minus"] = False


def _presets(name):
    try:
        with open(ROOT / "presets" / name, "rb") as f:
            return tomllib.load(f).get("preset", [])
    except Exception:
        return []


def info():
    """화면을 그리는 데 필요한 설정 항목·기본값·프리셋."""
    secs = []
    for sec, title, fields in schema.SECTIONS:
        secs.append({"sec": sec, "title": title,
                     "fields": [{"key": f.key, "label": f.label, "kind": f.kind, "help": f.help} for f in fields]})
    return json.dumps({"sections": secs, "defaults": DEFAULTS,
                       "presets": {"criteria": _presets("설계기준.toml"), "tps.train": _presets("차량.toml")}},
                      ensure_ascii=False)


def parse_toml(text):
    """설정 파일(config.toml) 내용을 기본값과 합쳐 돌려줍니다."""
    try:
        user = tomllib.loads(text)
    except tomllib.TOMLDecodeError as e:
        return json.dumps({"error": f"설정 파일 형식이 잘못되었습니다: {e}"}, ensure_ascii=False)
    cfg = _merge(copy.deepcopy(DEFAULTS), user)
    warn = [f"알 수 없는 설정 항목(오타?): {k}" for k in schema.unknown_keys(user, DEFAULTS)]
    return json.dumps({"cfg": cfg, "warnings": warn}, ensure_ascii=False)


def dump_toml(cfg_json, title="철도선형 대안 자동생성 설정"):
    cfg = json.loads(cfg_json)
    p = WORK / "_dump.toml"
    p.parent.mkdir(parents=True, exist_ok=True)
    schema.dump_config(cfg, p, title)
    return p.read_text(encoding="utf-8")


def reset_inputs():
    shutil.rmtree(INPUT, ignore_errors=True)
    INPUT.mkdir(parents=True, exist_ok=True)


def add_input(name, data):
    """브라우저에서 고른 도면을 가상 디스크에 둡니다 (PC 밖으로 나가지 않음)."""
    INPUT.mkdir(parents=True, exist_ok=True)
    (INPUT / Path(name).name).write_bytes(bytes(data))


def layers(name):
    from railopt.terrain import inspect_layers
    inspect_layers(str(INPUT / Path(name).name))


def run(cfg_json):
    from run_alignment import main
    cfg = json.loads(cfg_json)
    ic = cfg["input"]
    ic["terrain_files"] = [str(INPUT / Path(f).name) for f in ic.get("terrain_files", [])]
    if ic.get("control_file"):
        ic["control_file"] = str(INPUT / Path(ic["control_file"]).name)
    ic["oda_converter"] = ""
    cfg.setdefault("output", {})["folder"] = "결과"
    shutil.rmtree(PROJ, ignore_errors=True)
    PROJ.mkdir(parents=True)
    schema.dump_config(cfg, PROJ / "config.toml")
    _fix_font()
    res = main([str(PROJ / "config.toml")])
    plt.close("all")

    out_dir = PROJ / "결과"
    files = [f for f in res["outs"] if Path(f).exists()]
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for f in files:
            z.write(f, Path(f).name)
        z.write(PROJ / "config.toml", "config.toml")
    zp = WORK / "결과.zip"
    zp.write_bytes(buf.getvalue())

    import numpy as np
    results = res["results"]
    best = min(results, key=lambda r: r.total_cost)
    rows = []
    for n, r in enumerate(results, 1):
        row = {"no": n, "name": r.name, "best": r is best,
               "length_km": r.q["연장"] / 1000, "tunnel_m": r.q["터널연장"], "bridge_m": r.q["교량연장"],
               "rmin": min([c.R for c in r.align.curves], default=0),
               "grade": float(np.abs(r.prof.gr).max() * 1000), "cost_eok": r.total_cost / 1e8,
               "notes": list(r.notes)}
        if getattr(r, "tps", None) is not None:
            t = r.tps.totals()
            row.update(tps_min=t["tps_min"], op_min=t["op_min"], op_speed=t["op_speed"], energy=t["e_net"])
        rows.append(row)
    ck = res["check"]
    return json.dumps({
        "rows": rows, "seconds": res["seconds"],
        "check": {"err": ck.n_err, "warn": ck.n_warn, "items": [list(map(str, i)) for i in ck.items]},
        "files": [str(f) for f in files] + [str(zp)],
        "out_dir": str(out_dir),
    }, ensure_ascii=False)


# ====================================================================== 설계선형 공사비·TPS 산정 (cost.html)
def _cost():
    import run_cost
    return run_cost


def info_cost():
    rc = _cost()
    secs = []
    for sec, title, fields in rc.cost_sections():
        secs.append({"sec": sec, "title": title,
                     "fields": [{"key": f.key, "label": f.label, "kind": f.kind, "help": f.help} for f in fields]})
    return json.dumps({"sections": secs, "defaults": rc.cost_defaults(),
                       "presets": {"criteria": _presets("설계기준.toml"), "tps.train": _presets("차량.toml")}},
                      ensure_ascii=False)


def parse_toml_cost(text):
    rc = _cost()
    try:
        user = tomllib.loads(text)
    except tomllib.TOMLDecodeError as e:
        return json.dumps({"error": f"설정 파일 형식이 잘못되었습니다: {e}"}, ensure_ascii=False)
    cfg = _merge(rc.cost_defaults(), user)
    warn = [f"알 수 없는 설정 항목(오타?): {k}" for k in schema.unknown_keys(user, rc.cost_defaults())]
    return json.dumps({"cfg": cfg, "warnings": warn}, ensure_ascii=False)


def dump_toml_cost(cfg_json):
    p = WORK / "_dump_cost.toml"
    p.parent.mkdir(parents=True, exist_ok=True)
    _cost().dump_cost_config(json.loads(cfg_json), p)
    return p.read_text(encoding="utf-8")


def run_cost(cfg_json):
    rc = _cost()
    cfg = json.loads(cfg_json)
    dc, ic = cfg["design"], cfg["input"]
    for k in ("plan_file", "profile_file"):
        dc[k] = str(INPUT / Path(dc[k]).name) if dc.get(k) else ""
    ic["terrain_files"] = [str(INPUT / Path(f).name) for f in ic.get("terrain_files", [])]
    ic["oda_converter"] = ""
    cfg.setdefault("output", {})["folder"] = "결과"
    shutil.rmtree(PROJ, ignore_errors=True)
    PROJ.mkdir(parents=True)
    rc.dump_cost_config(cfg, PROJ / "config.toml")
    _fix_font()
    res = rc.main([str(PROJ / "config.toml")])
    plt.close("all")
    files = [f for f in res["outs"] if Path(f).exists()]
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for f in files:
            z.write(f, Path(f).name)
        z.write(PROJ / "config.toml", "config.toml")
    zp = WORK / "결과.zip"
    zp.write_bytes(buf.getvalue())
    import numpy as np
    r = res["results"][0]
    row = {"no": 1, "name": r.name, "best": False,
           "length_km": r.q["연장"] / 1000, "earth_m": r.q["토공연장"], "tunnel_m": r.q["터널연장"],
           "bridge_m": r.q["교량연장"], "rmin": min([c.R for c in r.align.curves], default=0),
           "grade": float(np.abs(r.prof.gr).max() * 1000), "cost_eok": r.total_cost / 1e8,
           "parts": {k: v / 1e8 for k, v in r.cost.items() if v}, "notes": list(r.notes),
           "ips": [[i, R, L, side] for i, x, y, I, R, L, side in r.design["table"]],
           "n_vip": len(r.design["ks"]) - 2, "h_note": r.design["h_note"], "v_note": r.design["v_note"],
           "dmax": r.design["dmax"],
           "stations": [[t[0], t[2], t[5] / 1e8] for t in getattr(r, "station_types", [])]}
    if getattr(r, "tps", None) is not None:
        t = r.tps.totals()
        row.update(tps_min=t["tps_min"], op_min=t["op_min"], op_speed=t["op_speed"], energy=t["e_net"])
    ck = res["check"]
    return json.dumps({
        "rows": [row], "seconds": res["seconds"],
        "check": {"err": ck.n_err, "warn": ck.n_warn, "items": [list(map(str, i)) for i in ck.items]},
        "files": [str(f) for f in files] + [str(zp)],
    }, ensure_ascii=False)
