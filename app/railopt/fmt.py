"""측점·각도 표기."""
import math


def sta(s, base=0.0, dec=2):
    v = s + base
    if -1.0 < v < 0:                      # -0.3m 처럼 0 바로 앞은 '-1k999.70' 이 아니라 0k000.00
        v = 0.0
    km = int(v // 1000)
    m = v - km * 1000
    if dec == 0:
        return f"{km}k{int(round(m)):03d}"
    return f"{km}k{m:0{4 + dec}.{dec}f}"


def dms(rad, deg_sym="°"):
    deg = abs(math.degrees(rad))
    d = int(deg)
    mf = (deg - d) * 60
    m = int(mf)
    sec = round((mf - m) * 60, 1)
    if sec >= 60:
        sec -= 60
        m += 1
    if m >= 60:
        m -= 60
        d += 1
    return f"{d}{deg_sym}{m:02d}'{sec:04.1f}\""


def won_eok(v):
    return v / 1e8
