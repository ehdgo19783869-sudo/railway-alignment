"""선형 설계기준 (일반철도, 철도설계기준 KDS 47 10 15 개략 적용)."""
import math
from dataclasses import dataclass

# 완화곡선 길이 배수 (C1: 캔트 변화량, C2: 부족캔트 변화량, 생략 한계 부족캔트 mm)
# 「철도의 건설기준에 관한 규정」 제8조 — 확인된 설계속도만 넣음. 다른 속도는 config의
# transition_c1 / transition_c2 / transition_omit_cd 에 규정 표 값을 직접 넣는다.
TRANSITION_TABLE = {
    150: (1.10, 1.00, 57.0),
}


@dataclass
class Criteria:
    V: float                 # 설계속도 km/h
    r_min: float             # 최소곡선반경 m
    r_list: list             # 사용 곡선반경 후보(오름차순)
    max_grade: float         # 최급구배 ‰
    cant_max: float          # 최대 설정캔트 mm
    cd_design: float         # 설계용 부족캔트 mm
    transition_coef: float   # 완화곡선 길이 계수 (L = 계수 x V x C)
    straight_min: float      # 곡선 사이 최소 직선 길이 m
    rv: float                # 종곡선 반경 m
    vc_threshold: float      # 종곡선 설치 구배차 ‰
    min_grade_length: float  # 구배 구간 최소 길이 m
    vip_merge_grade: float   # 이 값(‰) 미만의 구배차 VIP는 병합
    min_deflection_deg: float = 0.2
    tr_c1: float = 0.0       # 완화곡선 최소길이 배수 C1 (L ≥ C1 × 캔트 변화량 ΔC)   0 = 판정 안 함
    tr_c2: float = 0.0       # 완화곡선 최소길이 배수 C2 (L ≥ C2 × 부족캔트 변화량 ΔCd)
    tr_omit_cd: float = 0.0  # 완화곡선 생략 가능한 부족캔트 변화량 한계 mm (0 = 캔트 0이면 생략)
    arc_min: float = 0.0     # 원곡선 최소 길이 m

    @classmethod
    def from_config(cls, c):
        V = float(c["design_speed"])
        cmax = float(c["cant_max"])
        cdmax = float(c["cant_deficiency_max"])
        r_min = float(c["r_min"]) or math.ceil(11.8 * V * V / (cmax + cdmax) / 100.0) * 100.0
        r_list = sorted({float(r) for r in c["r_list"] if float(r) >= r_min} | {r_min})
        # 「철도의 건설기준에 관한 규정」 제9조 직선·원곡선 최소길이 표는 0.5V를 10m 단위로 올린 값과 같다
        # (V=150 → 80m, 250 → 130m, 350 → 180m)
        straight = float(c["straight_min"]) or math.ceil(0.5 * V / 10.0 - 1e-9) * 10.0
        arc = c.get("arc_min", None)
        arc = straight if arc is None or float(arc) <= 0 else float(arc)
        rv = float(c["vertical_radius"]) or math.ceil(0.35 * V * V / 500.0) * 500.0
        c1, c2, om = float(c.get("transition_c1", 0) or 0), float(c.get("transition_c2", 0) or 0), \
            float(c.get("transition_omit_cd", 0) or 0)
        tab = TRANSITION_TABLE.get(int(round(V)))
        if tab and not (c1 or c2):
            c1, c2 = tab[0], tab[1]
        if tab and not om:
            om = tab[2]
        return cls(V=V, r_min=r_min, r_list=r_list, max_grade=float(c["max_grade"]),
                   cant_max=cmax, cd_design=float(c["cant_deficiency_design"]),
                   transition_coef=float(c["transition_coef"]), straight_min=straight,
                   rv=rv, vc_threshold=float(c["vc_grade_diff"]),
                   min_grade_length=float(c["min_grade_length"]),
                   vip_merge_grade=float(c["vip_merge_grade"]),
                   tr_c1=c1, tr_c2=c2, tr_omit_cd=om, arc_min=arc)

    def cant(self, R):
        """설정캔트 C = 11.8V²/R - Cd (0 ~ Cmax)."""
        return min(self.cant_max, max(0.0, 11.8 * self.V ** 2 / R - self.cd_design))

    def cant_deficiency(self, R):
        """부족캔트 Cd = 11.8V²/R - 설정캔트."""
        return max(0.0, 11.8 * self.V ** 2 / R - self.cant(R))

    @property
    def has_transition_rule(self):
        return self.tr_c1 > 0 or self.tr_c2 > 0

    def transition_required(self, R):
        """규정상 완화곡선 최소 길이(m, 올림 전). 0이면 생략 가능.
        「철도의 건설기준에 관한 규정」 제8조: 캔트 0이고 부족캔트 변화량이 생략 한계 이하이면 생략,
        아니면 L ≥ max(C1·ΔC, C2·ΔCd)."""
        C, Cd = self.cant(R), self.cant_deficiency(R)
        if C <= 0 and Cd <= (self.tr_omit_cd if self.tr_omit_cd > 0 else math.inf):
            return 0.0
        return max(self.tr_c1 * C, self.tr_c2 * Cd)

    def transition_length(self, R):
        """적용 완화곡선 길이: 개략식(계수×V×C)과 규정 최소길이 중 큰 값을 10m 단위로 올림."""
        L = max(self.transition_coef * self.V * self.cant(R), self.transition_required(R))
        return math.ceil(L / 10.0 - 1e-9) * 10.0 if L > 0 else 0.0

    def summary(self):
        return (f"설계속도 {self.V:.0f}km/h, 최소곡선반경 {self.r_min:.0f}m, 최급구배 {self.max_grade:.1f}‰, "
                f"종곡선반경 {self.rv:.0f}m, 곡선간 최소직선 {self.straight_min:.0f}m")
