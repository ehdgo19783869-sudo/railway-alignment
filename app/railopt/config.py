"""설정 파일(config.toml) 읽기와 기본값."""
import copy
import math
import tomllib
from pathlib import Path

DEFAULTS = {
    "input": {
        "terrain_files": [],
        "control_file": "",
        "contour_layers": ["F001711*", "*등고*", "*CONTOUR*"],
        "spot_layers": ["F00272*", "*표고*"],
        "dem_resolution": 10.0,
        "use_cache": True,
        "oda_converter": "",
    },
    "control": {
        "start": [],
        "end": [],
        "via": [],
        "start_level": "ground",
        "end_level": "ground",
        "layer_start": "선형_시점",
        "layer_end": "선형_종점",
        "layer_via": "선형_경유",
        "layer_avoid": "선형_회피",
        "layer_caution": "선형_주의",
        "layer_station": "선형_정거장",
        "layer_route": ["선형_노선", "0"],
        "station_auto": True,
        "route_follow": True,
        "stations": [],
        "stations_as_via": True,
        "via_tolerance": 50.0,
        "station_straight": 0.0,
        "platform_margin": 10.0,
        "station_max_grade": 2.0,
        "start_name": "시점",
        "end_name": "종점",
        "caution_factor": 3.0,
        "avoid_tunnel_ok": False,
    },
    "criteria": {
        "design_speed": 150.0,
        "r_min": 0.0,
        "r_list": [600, 700, 800, 1000, 1100, 1200, 1500, 2000, 2500, 3000,
                   4000, 5000, 6000, 8000, 10000],
        "max_grade": 25.0,
        "cant_max": 160.0,
        "cant_deficiency_max": 100.0,
        "cant_deficiency_design": 60.0,
        "transition_coef": 0.008,
        "transition_c1": 0.0,
        "transition_c2": 0.0,
        "transition_omit_cd": 0.0,
        "straight_min": 0.0,
        "arc_min": 0.0,
        "vertical_radius": 0.0,
        "vc_grade_diff": 4.0,
        "min_grade_length": 400.0,
        "vip_merge_grade": 3.0,
        "tunnel_min_grade": 3.0,
        "vip_avoid_transition": True,
    },
    "structure": {
        "bridge_height": 12.0,
        "tunnel_depth": 25.0,
        "min_bridge": 30.0,
        "min_tunnel": 150.0,
        "merge_gap": 100.0,
        "road_layers": ["A001*", "A002*", "*도로*"],
        "rail_layers": ["A015*", "A016*", "A017*", "*철도*"],
        "river_layers": ["E001*", "E002*", "E003*", "*하천*"],
        "building_layers": ["B001*", "*건물*"],
        "over_clear": 7.0,
        "under_clear": 9.0,
        "cross_margin": 10.0,
        "building_factor": 3.0,
    },
    "section": {
        "tracks": 2,
        "electrified": True,
        "formation_width": 0.0,
        "slope_standard": "KR",
        "embankment_class": "auto",
        "fill_slope": 1.8,
        "cut_slope": 1.2,
        "cut_soil_depth": 0.0,
        "cut_rock_slope": 0.7,
        "berm_width": 1.5,
        "land_margin": 3.0,
        "shrink_factor": 0.9,
    },
    "cost": {
        "common_per_m": 12_000_000,
        "earthwork_base_per_m": 4_000_000,
        "cut_per_m3": 15_000,
        "fill_per_m3": 8_000,
        "spoil_per_m3": 10_000,
        "borrow_per_m3": 18_000,
        "bridge_per_m": 28_000_000,
        "bridge_height_add_from": 15.0,
        "bridge_height_add_per_m": 600_000,
        "tunnel_per_m": 25_000_000,
        "portal_each": 2_000_000_000,
        "land_per_m2": 60_000,
        "grade_cost_per_m_permil": 20_000,
        "station_ground_each": 15_000_000_000,
        "station_elevated_each": 30_000_000_000,
        "station_underground_each": 70_000_000_000,
        "station_type_height": 5.0,
    },
    "search": {
        "grid_cell": 0.0,
        "simplify_tol": 0.0,
        "diversity_buffer": 0.0,
        "diversity_penalty": 1.5,
        "profiles": [
            {"name": "연장최소형", "grade_weight": 8.0, "side_weight": 0.3},
            {"name": "지형순응형", "grade_weight": 40.0, "side_weight": 1.0},
            {"name": "우회검토형", "grade_weight": 20.0, "side_weight": 0.6},
        ],
    },
    "optimize": {
        "enabled": True,
        "max_evals": 200,
    },
    "tps": {
        "enabled": True,
        "line_speed": 0.0,
        "dwell_min": 0.5,
        "margin": 8.0,
        "round_min": 0.5,
        "station_max_offset": 300.0,
        "curve_resistance": 600.0,
        "tunnel_factor": 1.3,
        "step_m": 5.0,
        "train": {
            "name": "EMU-150급 6량 (예시값)",
            "vmax": 150.0,
            "mass_t": 300.0,
            "rot_factor": 0.08,
            "max_tractive_kN": 200.0,
            "power_kW": 2600.0,
            "davis_A_N": 3000.0,
            "davis_B_N_per_kmh": 40.0,
            "davis_C_N_per_kmh2": 0.6,
            "brake_decel": 0.8,
            "eta_traction": 0.85,
            "eta_regen": 0.75,
            "regen_power_kW": 2000.0,
            "aux_kW": 150.0,
            "train_length_m": 140.0,
        },
    },
    "output": {
        "folder": "결과",
        "drawing_scale": 5000,
        "text_mm": 3.0,
        "profile_vex": 10.0,
        "station_interval": 20.0,
        "start_station": 0.0,
        "preview_png": True,
        "google_earth": True,
        "crs": "auto",
    },
}


def _merge(base, user):
    for k, v in user.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v
    return base


def load_config(path):
    from .schema import unknown_keys
    path = Path(path)
    try:
        with open(path, "rb") as f:
            user = tomllib.load(f)
    except tomllib.TOMLDecodeError as e:
        raise SystemExit(f"[오류] 설정파일 형식이 잘못되었습니다: {path}\n  {e}")
    cfg = _merge(copy.deepcopy(DEFAULTS), user)
    cfg["_base"] = path.resolve().parent
    cfg["_warnings"] = [f"알 수 없는 설정 항목(오타?): {k}" for k in unknown_keys(user, DEFAULTS)]
    return cfg


def station_length(cfg):
    """정거장 직선(승강장) 길이 m. 설정값이 0 이면 열차 길이 + 정차 여유를 10m 단위로 올림."""
    cc = cfg["control"]
    v = float(cc.get("station_straight", 0) or 0)
    if v > 0:
        return v
    Lt = float(cfg.get("tps", {}).get("train", {}).get("train_length_m", 140.0))
    m = float(cc.get("platform_margin", 10.0) or 0)
    return math.ceil((Lt + m) / 10.0 - 1e-9) * 10.0


def default_config():
    return copy.deepcopy(DEFAULTS)
