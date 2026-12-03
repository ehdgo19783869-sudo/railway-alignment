"""설정 항목 정의 — 설정창(GUI), 설정파일 저장, 오타 검사가 모두 이 목록을 씁니다.
새 설정을 추가할 때는 config.DEFAULTS 와 여기 두 곳에 넣으면 됩니다."""
import json
from dataclasses import dataclass


@dataclass
class F:
    key: str
    label: str
    kind: str          # str float int bool strlist floatlist files file points stations level profiles
    help: str = ""


SECTIONS = [
    ("input", "입력 파일", [
        F("terrain_files", "지형도 파일", "files", "수치지형도 DXF (여러 도엽·폴더 가능, DWG는 ODA 변환기 필요)"),
        F("control_file", "제어점 도면", "file", "시·종점·정거장을 별도 도면에 그렸을 때만"),
        F("contour_layers", "등고선 레이어", "strlist", "쉼표로 구분, * 와일드카드 (예: F001711*)"),
        F("spot_layers", "표고점 레이어", "strlist", "POINT 의 Z 또는 숫자 TEXT"),
        F("dem_resolution", "DEM 격자 간격(m)", "float", "작을수록 정밀·느림 (5~20)"),
        F("use_cache", "DEM 캐시 사용", "bool", "같은 도면은 다시 읽지 않음 (도면 수정 시 자동 갱신)"),
        F("oda_converter", "ODA 변환기 경로", "file", "DWG 를 직접 넣을 때 ODAFileConverter.exe"),
    ]),
    ("control", "제어점·정거장", [
        F("start", "시점 좌표", "floatlist", "비우면 도면 레이어에서 읽음. 예: 190500, 444300"),
        F("end", "종점 좌표", "floatlist", "비우면 도면 레이어에서 읽음"),
        F("via", "경유점", "points", "한 줄에 'X, Y' 하나씩"),
        F("stations", "정거장", "stations", "한 줄에 '역명, X, Y' (비우면 도면 레이어에서 읽음)"),
        F("stations_as_via", "정거장 반드시 통과", "bool", "모든 대안이 정거장을 지나도록 강제"),
        F("via_tolerance", "경유·정거장 허용 이격(m)", "float", "선형이 이 거리 이내로 지나야 함"),
        F("station_straight", "정거장 직선 길이(m)", "float",
          "0 = 자동 (열차 길이 + 정차 여유, 10m 단위 올림 — [TPS 차량] 탭의 열차 길이 사용). 값을 넣으면 그 길이로 고정"),
        F("platform_margin", "승강장 정차 여유(m)", "float", "열차 길이에 더할 정차 위치 여유 (앞뒤 합). 회사·과업 기준으로 확인"),
        F("station_max_grade", "정거장 구간 최대 기울기(‰)", "float",
          "KR C-13010: 차량 해결 정거장 2‰, 전동차전용선 10‰, 그 외 8‰ 이하 (정거장 직선 길이 구간에 적용)"),
        F("start_level", "시점 계획고", "level", "ground(지반고) / 숫자(m) / free(자유 — 공사비가 가장 적은 높이로 자동)"),
        F("end_level", "종점 계획고", "level", "ground(지반고) / 숫자(m) / free(자유 — 공사비가 가장 적은 높이로 자동)"),
        F("start_name", "시점 역명", "str", "TPS 표에 표시"),
        F("end_name", "종점 역명", "str", ""),
        F("layer_route", "노선 선 레이어", "strlist",
          "이 레이어에 선(LINE/폴리선)을 그으면 양 끝을 시·종점으로 사용 (시·종점 점이 없을 때). 그린 방향 = 시점→종점"),
        F("route_follow", "그린 노선 선 따르기", "bool",
          "켜면 노선 선의 꺾이는 점을 IP 로 그대로 쓰고 규정을 맞춤 (안 되면 IP 를 최소로 옮김). 끄면 회랑을 자동 탐색"),
        F("station_auto", "정거장 표시 자동 인식", "bool",
          "정거장 레이어가 비어 있으면 노선 선 위·옆의 짧은 선, 원, 블록, 점, 사각형, '○○역' 글자를 정거장으로 인식"),
        F("layer_start", "시점 레이어", "str", "도면에서 점/원"),
        F("layer_end", "종점 레이어", "str", ""),
        F("layer_via", "경유점 레이어", "str", ""),
        F("layer_station", "정거장 레이어", "str", "점/원 + 역명 문자"),
        F("layer_avoid", "회피구역 레이어", "str", "닫힌 폴리선 — 통과 금지"),
        F("layer_caution", "주의구역 레이어", "str", "닫힌 폴리선 — 지상 공사비 할증"),
        F("caution_factor", "주의구역 할증배수", "float", "터널은 할증 없음"),
        F("avoid_tunnel_ok", "회피구역 터널 통과 허용", "bool", ""),
    ]),
    ("criteria", "설계기준", [
        F("design_speed", "설계속도(km/h)", "float", ""),
        F("r_min", "최소곡선반경(m)", "float", "0 = 자동 11.8V²/(Cmax+Cdmax)"),
        F("r_list", "사용 곡선반경 목록(m)", "floatlist", "쉼표로 구분. 최소반경 미만은 자동 제외"),
        F("max_grade", "최급구배(‰)", "float", ""),
        F("cant_max", "최대 설정캔트(mm)", "float", ""),
        F("cant_deficiency_max", "최대 부족캔트(mm)", "float", "최소반경·곡선 제한속도 계산"),
        F("cant_deficiency_design", "캔트 산정 부족캔트(mm)", "float", "설정캔트 = 11.8V²/R − 이 값"),
        F("transition_coef", "완화곡선 길이 계수", "float", "L = 계수 × V × C (개략식)"),
        F("transition_c1", "완화곡선 배수 C1(캔트)", "float",
          "규정 제8조: L ≥ C1×ΔC. 0 = 설계속도 표값(150km/h: 1.10), 표에 없으면 판정 생략"),
        F("transition_c2", "완화곡선 배수 C2(부족캔트)", "float",
          "규정 제8조: L ≥ C2×ΔCd. 0 = 설계속도 표값(150km/h: 1.00)"),
        F("transition_omit_cd", "완화곡선 생략 부족캔트 한계(mm)", "float",
          "캔트 0이고 부족캔트가 이 값 이하면 생략. 0 = 표값(150km/h: 57)"),
        F("straight_min", "곡선 간 최소 직선(m)", "float", "0 = 규정 제9조 (0.5V를 10m 단위 올림, 150km/h: 80m)"),
        F("arc_min", "원곡선 최소 길이(m)", "float", "0 = 곡선 간 최소 직선과 같은 값 (규정 제9조)"),
        F("vertical_radius", "종곡선 반경(m)", "float", "0 = 0.35V²"),
        F("vc_grade_diff", "종곡선 설치 구배차(‰)", "float", ""),
        F("min_grade_length", "구배 최소 길이(m)", "float", "= VIP 최소 간격"),
        F("vip_merge_grade", "VIP 병합 구배차(‰)", "float", "클수록 VIP 수 감소"),
        F("tunnel_min_grade", "터널 내 최소 기울기(‰)", "float", "KR C-12010: 자연배수 위해 3‰ 이상"),
        F("vip_avoid_transition", "기울기 변경점을 완화곡선 밖에", "bool",
          "KR C-02030 2.3.2(6): 기울기 변경점은 직선 또는 원곡선 구간에 설치"),
    ]),
    ("structure", "구조물 판정", [
        F("bridge_height", "교량 판정 성토고(m)", "float", "이 높이 이상 → 교량"),
        F("tunnel_depth", "터널 판정 절토고(m)", "float", "이 깊이 이상 → 터널"),
        F("min_bridge", "최소 교량 연장(m)", "float", "이보다 짧으면 토공"),
        F("min_tunnel", "최소 터널 연장(m)", "float", "이보다 짧으면 깎기"),
        F("merge_gap", "구조물 연속화 간격(m)", "float", "같은 구조물 사이 토공이 짧으면 연결"),
        F("road_layers", "도로 레이어", "strlist", "수치지형도 2.0: A001 도로경계. 노선이 이 선을 가로지르면 도로 교차"),
        F("rail_layers", "철도 레이어", "strlist", "기존 철도 경계·중심선"),
        F("river_layers", "하천 레이어", "strlist", "하천경계·중심선·실폭하천 (하천은 위로 교량 통과)"),
        F("building_layers", "건물 레이어", "strlist", "건물 구역을 지상·교량으로 지나면 보상비 할증"),
        F("over_clear", "도로·철도 위 통과 높이(m)", "float",
          "교차부 계획고 − 도로면 ≥ 이 값이면 교량 (도로 건축한계 4.5m + 상부구조). 교차부는 평면교차 금지"),
        F("under_clear", "도로·철도 아래 통과 깊이(m)", "float", "도로면 − 계획고 ≥ 이 값이면 터널(지하 통과) (철도 건축한계 + 토피)"),
        F("cross_margin", "교차부 구조물 여유(m)", "float", "교차 폭 앞뒤로 더할 교량·터널 길이"),
        F("building_factor", "건물 구역 지상통과 할증배수", "float", "건물을 지상·교량으로 지날 때 공사비 배수 (지하 통과는 할증 없음)"),
    ]),
    ("section", "토공 단면", [
        F("tracks", "선로 수", "int", "1 = 단선, 2 = 복선"),
        F("electrified", "전철화", "bool", "150km/h 이하 전철화 구간은 시공기면 편측 4.0m 이상 (KR C-02030)"),
        F("formation_width", "시공기면폭(m)", "float",
          "0 = 자동 (KR C-02030 표14 노반폭×2 + 선로중심간격: V≤70 3.8, ≤200 4.0, ≤250 4.3, >250 4.5m)"),
        F("slope_standard", "비탈면 기준", "str",
          "KR = KR C-04020/04030 표준(쌓기 높이별 1:1.5~2.3 + 소단) / 단일 = 아래 1:n 값 하나로"),
        F("embankment_class", "쌓기 기준 구분", "str", "auto(설계속도 200 초과 → 고속철도) / 일반 / 고속"),
        F("fill_slope", "쌓기 경사 1:n (단일 기준일 때)", "float", ""),
        F("cut_slope", "깎기 경사(토사) 1:n", "float", "KR C-04030 표1: 토사 1:1.0~1.5"),
        F("cut_soil_depth", "토사층 두께(m)", "float",
          "0 = 전부 토사로 봄. 값을 넣으면 그 아래는 암 기울기 적용"),
        F("cut_rock_slope", "깎기 경사(암) 1:n", "float", "KR C-04030 표2: 리핑암 1:1.0~1.2, 발파암 1:0.3~1.0"),
        F("berm_width", "소단 폭(m)", "float", "KR: 1.5m (쌓기 일반 5m·고속 6m마다, 깎기 토사 10m 이상 시 5m·암 20m마다)"),
        F("land_margin", "용지 여유폭(편측 m)", "float", ""),
        F("shrink_factor", "토량환산계수", "float", "깎기→쌓기 유용"),
    ]),
    ("cost", "공사비 단가(원)", [
        F("es_base_index", "ES 기준지수(단가 기준시점)", "float", "예타 지침 단가 = 2019년 말 → 2019/Q4 건설투자 디플레이터 99.99 (2020=100)"),
        F("es_target_index", "ES 목표지수(평가 시점)", "float", "한국은행 ECOS 건설투자 디플레이터 최신값. 보정계수 = 목표/기준"),
        F("area", "지역 구분", "str", "auto(건물 밀도로 판정) / 일반부 / 도시부 — 예타 지침 도시부·일반부 단가"),
        F("urban_building_ratio", "도시부 판정 건물 면적비", "float", "auto일 때 반경 100m 안 건물 면적비 기준"),
        F("common_per_m", "궤도·시스템 일반부(원/m)", "float", "궤도+전차선+전력+신호+통신 (2019년, ES 전)"),
        F("common_urban_per_m", "궤도·시스템 도시부(원/m)", "float", ""),
        F("earthwork_base_per_m", "토공 일반부(원/m)", "float", "예타 표 Ⅲ-65 105억/km"),
        F("earthwork_base_urban_per_m", "토공 도시부(원/m)", "float", "133억/km"),
        F("cut_per_m3", "깎기(원/m³)", "float", ""),
        F("fill_per_m3", "쌓기(원/m³)", "float", ""),
        F("spoil_per_m3", "사토(원/m³)", "float", ""),
        F("borrow_per_m3", "순성토(원/m³)", "float", ""),
        F("bridge_per_m", "교량 일반부(원/m)", "float", "예타 표 Ⅲ-72 직접기초 317억/km (말뚝기초 425억)"),
        F("bridge_urban_per_m", "교량 도시부(원/m)", "float", "412억/km (말뚝기초 554억)"),
        F("bridge_height_add_from", "교량 높이 할증 시작(m)", "float", ""),
        F("bridge_height_add_per_m", "교량 높이 할증(원/m/m)", "float", ""),
        F("tunnel_per_m", "터널 일반부(원/m)", "float", "예타 표 Ⅲ-76 NATM 192억/km (갱구 포함)"),
        F("tunnel_urban_per_m", "터널 도시부(원/m)", "float", "253억/km"),
        F("portal_each", "갱구 1개소(원)", "float", "예타 단가는 갱구 포함 → 0"),
        F("land_per_m2", "용지(원/m²)", "float", "ES 미적용 — 공시지가×보상배율로 바꾸세요"),
        F("grade_cost_per_m_permil", "구배 운영비 환산(원/m/‰)", "float", "급구배 억제용"),
        F("station_ground_each", "정거장 지상 일반부(원/개소)", "float", "예타 표 Ⅲ-81 토공부 2홈2선 113억"),
        F("station_ground_urban_each", "정거장 지상 도시부(원/개소)", "float", "156억"),
        F("station_elevated_each", "정거장 고가 일반부(원/개소)", "float", "예타 표 Ⅲ-81 교량부 2홈2선 535억"),
        F("station_elevated_urban_each", "정거장 고가 도시부(원/개소)", "float", "749억"),
        F("station_deduct_length", "정거장 단가 포함 길이(m)", "float", "표 Ⅲ-81 기준 1,050m — 그만큼 본선 토공·교량비 공제 (지하는 정거장 길이만큼 터널 공제)"),
        F("station_ug_depth_2f", "지하정거장 2층 한계 깊이(m)", "float", "표 Ⅲ-123 개착 층수 판정 (레일면 깊이)"),
        F("station_ug_depth_3f", "지하정거장 3층 한계 깊이(m)", "float", ""),
        F("station_ug_depth_4f", "지하정거장 4층 한계 깊이(m)", "float", "이보다 깊으면 5층"),
        F("station_building_ground", "역사 건축 지상(원)", "float", "예타 표 Ⅲ-86 지상 중간역 52.5억"),
        F("station_building_elevated", "역사 건축 고가(원)", "float", "선하 중간역 82.6억"),
        F("station_building_underground", "역사 건축 지하(원)", "float", "도시철도 표 Ⅲ-126 (면적 필요) — 기본은 지상 중간역 값"),
        F("station_comm_each", "통신 개소당 일반부(원)", "float", "예타 표 Ⅲ-102 30.28억"),
        F("station_comm_urban_each", "통신 개소당 도시부(원)", "float", "35.87억"),
        F("substation", "변전설비 포함", "bool", "예타 표 Ⅲ-92 사업연장별 일식"),
        F("station_type_height", "정거장 형식 판정 높이(m)", "float", "지반과의 차이가 이보다 작으면 지상 정거장"),
    ]),
    ("search", "대안 탐색", [
        F("grid_cell", "탐색 격자(m)", "float", "0 = 자동"),
        F("simplify_tol", "IP 추출 허용오차(m)", "float", "0 = 자동"),
        F("diversity_buffer", "대안 간 이격 기준(m)", "float", "0 = 자동"),
        F("diversity_penalty", "앞 대안 근처 가중", "float", "클수록 대안끼리 멀어짐"),
        F("profiles", "대안 성향 (대안 수)", "profiles",
          "한 줄에 '이름, 구배가중, 경사가중'. 줄 수 = 대안 수. 구배가중이 크면 지형 따라 우회"),
    ]),
    ("optimize", "최적화", [
        F("enabled", "IP 위치 최적화", "bool", ""),
        F("max_evals", "대안당 평가 횟수", "int", "늘리면 느리지만 개선 가능"),
    ]),
    ("tps", "TPS 운행조건", [
        F("enabled", "TPS 실행", "bool", "선형 생성 후 마지막에 실행"),
        F("line_speed", "선로 최고속도(km/h)", "float", "0 = 설계속도. 곡선부는 캔트로 자동 제한"),
        F("dwell_min", "정차시분(분)", "float", ""),
        F("margin", "영업운전 여유율(%)", "float", "TPS × (1+여유율) — 보정 여유율 5% 이내 (TPS 보정 기준)"),
        F("round_min", "영업운전 올림 단위(분)", "float", "표준운전시분 구분단위 30초(0.5). 특급 이상·전동차는 15초(0.25) 가능 — 속도정수사정 및 열차설정 규정 제55조"),
        F("station_max_offset", "정거장 인정 거리(m)", "float", "선형에서 이보다 멀면 제외"),
        F("curve_resistance", "곡선저항 계수", "float", "계수/R (kgf/t) — Geo-TPS 기본 700. 완화곡선은 선형 체감"),
        F("tunnel_resistance", "터널저항(kgf/t)", "float", "복선 1 · 단선 2 (Geo-TPS, 운전이론)"),
        F("tunnel_min_length", "터널저항 적용 최소 길이(m)", "float", "속도정수사정기준규정: 500m 이상 터널에 일괄 적용"),
        F("station_turnout", "정거장 분기기(부본선 정차)", "str", "빈칸 = 본선 정차(제한 없음). F8·F10·F12·F15·F18.5·F26·F46 → 25·35·45·55·90·130·170km/h, '12양개' 60km/h (세칙 별표16)"),
        F("tunnel_factor", "터널 공기저항 할증", "float", "Davis C항 배수 — 터널저항과 중복되므로 보통 1"),
        F("equivalent_grade", "등가 기울기(열차 길이 평균)", "bool", "구배·곡선·터널저항을 열차가 걸친 구간 평균으로 적용"),
        F("speed_margin", "여유속도(km/h)", "float", "제한속도보다 이만큼 낮게 운행 (0 = 제한속도까지)"),
        F("downgrade_limits", "하기울기 제한속도", "str", "기울기‰:속도km/h 를 쉼표로 — 빈칸이면 차량 프리셋 값 사용 (프리셋 기본은 끔)"),
        F("step_m", "계산 간격(m)", "float", ""),
    ]),
    ("tps.train", "TPS 차량", [
        F("name", "차량명", "str", ""),
        F("vmax", "최고속도(km/h)", "float", ""),
        F("mass_t", "열차 중량(t)", "float", "승객 포함"),
        F("rot_factor", "회전부 관성계수", "float", "부가관성계수: 전동열차 0.088 · 고속열차 0.05 · 일반열차 0.06 (운전이론)"),
        F("max_tractive_kN", "기동 견인력(kN)", "float", ""),
        F("power_kW", "동륜 출력(kW)", "float", "고속 견인력 = 출력/속도"),
        F("davis_A_N", "주행저항 A(N)", "float", "R = A + B·v + C·v² (v: km/h)"),
        F("davis_B_N_per_kmh", "주행저항 B", "float", ""),
        F("davis_C_N_per_kmh2", "주행저항 C", "float", ""),
        F("brake_decel", "상용 감속도(m/s²)", "float", ""),
        F("eta_traction", "견인 효율", "float", "전차선→동륜"),
        F("eta_regen", "회생 효율", "float", ""),
        F("regen_power_kW", "최대 회생출력(kW)", "float", "0 = 회생 없음"),
        F("aux_kW", "보조전원(kW)", "float", "냉난방 등"),
        F("train_length_m", "열차 길이(m)", "float", "후미가 제한구간을 벗어난 뒤 가속"),
        F("motor_ratio", "동력차 중량 비율", "float", "점착 견인력 = μ(v)×비율×중량×g (Curtius-Kniffler). 0 = 검토 안 함"),
        F("accel_max", "가속도 상한(m/s²)", "float", "0 = 제한 없음 (예: 전동차 3.0km/h/s = 0.83)"),
        F("start_resistance", "출발저항(kgf/t)", "float", "정지~3km/h 에서만 적용 (운전이론)"),
        F("jerk_max", "저크 한계(m/s³)", "float", "0 = 제한 없음. 운전이론 0.8 이하"),
        F("traction_curve", "견인력 곡선(km/h:kN)", "str", "예: 0:210, 60:210, 300:102.7 — 있으면 기동 견인력·출력 대신 사용 (TPS 차량 파일)"),
        F("brake_curve", "전기제동력 곡선(km/h:kN)", "str", "회생제동 한도. 비우면 최대 회생출력 사용"),
        F("downgrade_limits", "하기울기 제한속도(차량)", "str", "‰:km/h — 빈칸 = 끔(기본, 동남권 예타 TPS와 같게). 세칙 별표15 적용 시 EMU: 5:150, 12.5:130, 15:110, 20:95, 30:85"),
    ]),
    ("output", "출력", [
        F("folder", "결과 폴더명", "str", "설정파일 폴더 기준"),
        F("drawing_scale", "도면 축척 1:", "float", "문자 크기 계산"),
        F("text_mm", "문자 높이(mm)", "float", ""),
        F("profile_vex", "종단 수직 과장", "float", ""),
        F("station_interval", "측점표 간격(m)", "float", ""),
        F("start_station", "시점 측점(m)", "float", "예: 12340 → 12k340"),
        F("preview_png", "미리보기 그림", "bool", ""),
        F("profile_variants", "종단 3안(토공·교량·터널) 비교", "bool", "공사비 최저 대안의 평면선형에 종단 3안을 따로 만들어 그림·엑셀·DXF로 비교"),
        F("google_earth", "구글어스 파일 (KMZ)", "bool", "더블클릭하면 구글어스에서 노선이 계획고 높이로 3D 표시"),
        F("crs", "도면 좌표계", "str",
          "auto = 자동 판정(도면 위치가 남한 육지에 오는 원점, 실행 기록에 위치 표시) / EPSG:5186 중부 / 5185 서부 / 5187 동부 / 5188 동해 / 5179 UTM-K"),
    ]),
]


def get(cfg, sec):
    d = cfg
    for k in sec.split("."):
        d = d.setdefault(k, {})
    return d


# ---------------------------------------------------------------- TOML 저장
def _val(v, kind):
    if kind == "bool":
        return "true" if v else "false"
    if kind in ("str", "file"):
        return json.dumps(str(v), ensure_ascii=False)
    if kind == "level":
        return json.dumps(v, ensure_ascii=False) if isinstance(v, str) else _num(v)
    if kind in ("strlist", "files"):
        return "[" + ", ".join(json.dumps(str(x), ensure_ascii=False) for x in v) + "]"
    if kind == "floatlist":
        return "[" + ", ".join(_num(x) for x in v) + "]"
    if kind == "points":
        return "[" + ", ".join(f"[{_num(p[0])}, {_num(p[1])}]" for p in v) + "]"
    if kind == "stations":
        return "[" + ", ".join(f"{{name = {json.dumps(str(d['name']), ensure_ascii=False)}, "
                               f"x = {_num(d['x'])}, y = {_num(d['y'])}}}" for d in v) + "]"
    if kind == "int":
        return str(int(v))
    return _num(v)


def _num(x):
    x = float(x)
    return str(int(x)) if x.is_integer() and abs(x) < 1e15 else repr(x)


def dump_config(cfg, path, title="철도선형 대안 자동생성 설정"):
    L = ["# " + "=" * 60, f"#  {title}",
         "#  설정창(실행기)에서 바꾸거나 메모장으로 직접 고쳐도 됩니다.",
         "#  경로는 이 파일이 있는 폴더 기준 상대경로 또는 절대경로.", "# " + "=" * 60, ""]
    for sec, title_s, fields in SECTIONS:
        d = get(cfg, sec)
        L.append(f"# ---- {title_s}")
        L.append(f"[{sec}]")
        profiles = None
        for f in fields:
            if f.kind == "profiles":
                profiles = d.get(f.key, [])
                continue
            if f.key not in d:
                continue
            line = f"{f.key} = {_val(d[f.key], f.kind)}"
            cmt = f.label + (f" — {f.help}" if f.help else "")
            L.append(f"{line:<44} # {cmt}")
        if profiles is not None:
            L.append("")
            L.append("# 대안별 탐색 성향 (블록 수 = 대안 수)")
            for p in profiles:
                L += [f"[[{sec}.profiles]]", f"name = {json.dumps(p['name'], ensure_ascii=False)}",
                      f"grade_weight = {_num(p['grade_weight'])}", f"side_weight = {_num(p['side_weight'])}"]
        L.append("")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(L))


def unknown_keys(user, defaults, prefix=""):
    """설정파일의 오타(알 수 없는 항목) 찾기."""
    out = []
    for k, v in user.items():
        if k not in defaults:
            out.append(prefix + k)
        elif isinstance(v, dict) and isinstance(defaults[k], dict):
            out += unknown_keys(v, defaults[k], prefix + k + ".")
    return out
