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
        # 예타 세부지침(KDI, 2021.05) 철도부문 표준공사비 — 2019년 말 가격(복선전철, 제비율 포함·VAT 제외)
        # 아래 금액에 ES 보정계수(es_target_index / es_base_index)를 곱해 사용 (용지비·구배 운영비 제외)
        "es_base_index": 99.99,               # 2019/Q4 건설투자 디플레이터 (2020=100, 한국은행)
        "es_target_index": 129.766,           # 2026/Q3 추정 (2025Q3 124.093 × 2026Q2 전년비 126.153/120.638). 12/9 잠정 공표 후 교체
        "area": "auto",                        # auto(건물 밀도로 판정) / 일반부 / 도시부
        "urban_building_ratio": 0.15,          # auto: 반경 100m 안 건물 면적비가 이 이상이면 도시부
        "common_per_m": 5_345_000,             # 궤도 20.1 + 전차선 9.2 + 전력 8.94 + 신호 10.22 + 통신 4.99 (억/km)
        "common_urban_per_m": 6_148_000,       # 궤도 22.3 + 전차선 9.2 + 전력 14.51 + 신호 10.22 + 통신 5.25
        "earthwork_base_per_m": 10_500_000,    # 표 Ⅲ-65 토공 일반부 105억/km
        "earthwork_base_urban_per_m": 13_300_000,  # 도시부 133억/km
        "cut_per_m3": 4_090,                   # 표 Ⅲ-66 깎기(토사50·풍화암30·발파암20%)×기타·제비율 — 높이 반영용
        "fill_per_m3": 2_570,                  # 쌓기(상·하부노반 평균)×기타·제비율
        "spoil_per_m3": 9_720,                 # 사토 운반 토사 10km
        "borrow_per_m3": 20_650,               # 순성토 운반 10km
        "bridge_per_m": 31_700_000,            # 표 Ⅲ-72 교량 직접기초 일반부 317억/km
        "bridge_urban_per_m": 41_200_000,      # 도시부 412억/km
        "bridge_height_add_from": 15.0,
        "bridge_height_add_per_m": 0,          # 예타 개략 단가에는 높이 할증 없음
        "tunnel_per_m": 19_200_000,            # 표 Ⅲ-76 NATM 일반부 192억/km (갱구 포함)
        "tunnel_urban_per_m": 25_300_000,      # 도시부 253억/km
        "portal_each": 0,                      # 터널 단가에 갱구부 포함
        "land_per_m2": 60_000,                 # 용지비 — 예타 표준단가 없음(공시지가×보상배율로 바꾸세요), ES 미적용
        "grade_cost_per_m_permil": 20_000,
        "station_ground_each": 11_300_000_000,        # 표 Ⅲ-81 토공부 2홈2선 일반부 113억
        "station_ground_urban_each": 15_600_000_000,  # 도시부 156억
        "station_elevated_each": 53_500_000_000,      # 표 Ⅲ-81 교량부 2홈2선 일반부 535억
        "station_elevated_urban_each": 74_900_000_000,  # 도시부 749억
        "station_deduct_length": 1050.0,       # 표 Ⅲ-81 정거장 단가에 포함된 총길이(m) — 그만큼 본선 공사비 공제
        "station_ug_depth_2f": 15.0,           # 지하정거장 층수 판정: 레일면 깊이 ≤15m 개착2층
        "station_ug_depth_3f": 22.0,           # ≤22m 3층
        "station_ug_depth_4f": 29.0,           # ≤29m 4층, 그 이상 5층 (표 Ⅲ-123)
        "station_building_ground": 5_250_000_000,      # 표 Ⅲ-86 지상 중간역 52.5억
        "station_building_elevated": 8_260_000_000,    # 선하 중간역 82.6억
        "station_building_underground": 5_250_000_000,  # 지하역사(도시철도 표 Ⅲ-126, 면적 필요) — 지상 중간역 값으로 가정
        "station_comm_each": 3_028_000_000,    # 표 Ⅲ-102 통신 개소당 복선전철(간선) 30.28억
        "station_comm_urban_each": 3_587_000_000,  # 도심 35.87억
        "substation": True,                    # 표 Ⅲ-92 변전설비(사업연장별 일식) 포함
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
        "margin": 5.0,
        "round_min": 0.5,
        "station_max_offset": 300.0,
        "curve_resistance": 700.0,
        "tunnel_resistance": 1.0,
        "tunnel_min_length": 500.0,
        "station_turnout": "",
        "tunnel_factor": 1.0,
        "equivalent_grade": True,
        "speed_margin": 0.0,
        "downgrade_limits": "",
        "step_m": 5.0,
        "train": {                       # 기본: EMU-180 (GTX-A형 8량) — presets/차량.toml 과 같게
            "name": 'EMU-180 (GTX-A형 8량)',
            "vmax": 180.0,
            "mass_t": 373.0,
            "rot_factor": 0.088,
            "max_tractive_kN": 280.0,
            "power_kW": 5930.0,
            "davis_A_N": 9139.0,
            "davis_B_N_per_kmh": 67.99,
            "davis_C_N_per_kmh2": 0.7538,
            "brake_decel": 0.83,
            "eta_traction": 0.88,
            "eta_regen": 0.8,
            "regen_power_kW": 5000.0,
            "aux_kW": 250.0,
            "train_length_m": 158.3,
            "motor_ratio": 0.5,
            "accel_max": 0.69,
            "start_resistance": 3.0,
            "jerk_max": 0.8,
            "traction_curve": '',
            "brake_curve": '',
            "downgrade_limits": '',          # 기본 끔 (동남권 예타 TPS 결과와 같게). 적용: '5:150, 12.5:130, 15:110, 20:95, 30:85'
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
        "profile_variants": True,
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
