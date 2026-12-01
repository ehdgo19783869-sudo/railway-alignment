"""1단계: 비용면 위 최소비용경로로 대안 회랑 탐색."""
import math

import numpy as np
from matplotlib.path import Path as MPath
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .terrain import log

# 16방향 이웃 (대칭이라 절반만)
NEIGH = [(0, 1), (1, 0), (1, 1), (1, -1), (1, 2), (2, 1), (2, -1), (1, -2)]
KNIGHT_MIDS = {(1, 2): [(0, 1), (1, 1)], (2, 1): [(1, 0), (1, 1)],
               (2, -1): [(1, 0), (1, -1)], (1, -2): [(0, -1), (1, -1)]}


def polygons_mask(polys, X, Y):
    m = np.zeros(X.shape, bool)
    pts = np.column_stack([X.ravel(), Y.ravel()])
    for poly in polys:
        m |= MPath(np.asarray(poly)).contains_points(pts).reshape(X.shape)
    return m


class CostGrid:
    def __init__(self, dem, bbox, cell):
        f = max(1, int(round(cell / dem.res)))
        c0 = max(0, int((bbox[0] - dem.x0) / dem.res))
        c1 = min(dem.nx, int(math.ceil((bbox[2] - dem.x0) / dem.res)) + 1)
        r0 = max(0, int((bbox[1] - dem.y0) / dem.res))
        r1 = min(dem.ny, int(math.ceil((bbox[3] - dem.y0) / dem.res)) + 1)
        sub = dem.Z[r0:r1, c0:c1].astype(float)
        if f > 1:
            sub = ndimage.uniform_filter(sub, size=f, mode="nearest")
        self.Z = sub[::f, ::f]
        self.valid = ndimage.binary_erosion(dem.valid[r0:r1, c0:c1], iterations=1, border_value=1)[::f, ::f]
        self.res = dem.res * f
        self.x0 = dem.x0 + c0 * dem.res
        self.y0 = dem.y0 + r0 * dem.res
        ny, nx = self.Z.shape
        self.X, self.Y = np.meshgrid(self.x0 + np.arange(nx) * self.res, self.y0 + np.arange(ny) * self.res)
        gy, gx = np.gradient(self.Z, self.res)
        self.slope = np.hypot(gx, gy)

    def cell_of(self, p):
        c = int(round((p[0] - self.x0) / self.res))
        r = int(round((p[1] - self.y0) / self.res))
        ny, nx = self.Z.shape
        return min(max(r, 0), ny - 1), min(max(c, 0), nx - 1)

    def graph(self, mult, blocked, G, gw, sw):
        Z, ny, nx = self.Z, *self.Z.shape
        N = ny * nx
        idx = np.arange(N).reshape(ny, nx)
        zf, sf, mf, bf = Z.ravel(), self.slope.ravel(), mult.ravel(), blocked.ravel()
        rows, cols, vals = [], [], []
        for dr, dc in NEIGH:
            ra, rb = slice(0, ny - dr), slice(dr, ny)
            ca, cb = (slice(0, nx - dc), slice(dc, nx)) if dc >= 0 else (slice(-dc, nx), slice(0, nx + dc))
            A, B = idx[ra, ca].ravel(), idx[rb, cb].ravel()
            L = self.res * math.hypot(dr, dc)
            dz = np.abs(zf[B] - zf[A])
            excess = np.maximum(0.0, dz - G * L)
            w = (L * (1.0 + sw * 0.5 * (sf[A] + sf[B])) + gw * excess) * 0.5 * (mf[A] + mf[B])
            bl = bf[A] | bf[B]
            if (dr, dc) in KNIGHT_MIDS:
                ar, ac = np.divmod(A, nx)
                for mr, mc in KNIGHT_MIDS[(dr, dc)]:
                    bl |= blocked[ar + mr, ac + mc]
            k = ~bl
            rows.append(A[k]); cols.append(B[k]); vals.append(w[k] + 1e-6)
        return coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(N, N)).tocsr()

    def route(self, graph, pts):
        """pts(시점, 경유점..., 종점)를 차례로 잇는 최소비용경로."""
        ny, nx = self.Z.shape
        out = [np.asarray(pts[0], float)]
        for a, b in zip(pts[:-1], pts[1:]):
            ra, ca = self.cell_of(a)
            rb, cb = self.cell_of(b)
            src, dst = ra * nx + ca, rb * nx + cb
            _, pred = dijkstra(graph, directed=False, indices=src, return_predecessors=True)
            if pred[dst] < 0 and src != dst:
                raise SystemExit("[오류] 시점~종점을 잇는 경로가 없습니다. 회피구역이 길을 막고 있는지 확인하세요.")
            chain, k = [], dst
            while k != src and k >= 0:
                chain.append(k)
                k = pred[k]
            chain = chain[::-1]
            cells = np.array([(self.X.flat[k], self.Y.flat[k]) for k in chain[:-1]]).reshape(-1, 2)
            out += list(cells)
            out.append(np.asarray(b, float))
        return np.array(out)


def _route_len(pts):
    pts = np.asarray(pts)
    return float(np.hypot(*np.diff(pts, axis=0).T).sum())


def generate_corridors(dem, ctrl, crit, cfg):
    sc = cfg["search"]
    pts = [ctrl["start"]] + list(ctrl["via"]) + [ctrl["end"]]
    D = _route_len(pts)
    cell = float(sc["grid_cell"]) or max(dem.res, D / 250.0)
    margin = max(0.35 * D, 1500.0)
    P = np.array(pts)
    bbox = (P[:, 0].min() - margin, P[:, 1].min() - margin, P[:, 0].max() + margin, P[:, 1].max() + margin)
    cg = CostGrid(dem, bbox, cell)
    log(f"  탐색격자 {cg.Z.shape[1]}×{cg.Z.shape[0]} (셀 {cg.res:g}m)")
    blocked = ~cg.valid
    if ctrl["avoid"]:
        blocked |= polygons_mask(ctrl["avoid"], cg.X, cg.Y)
    for p in pts:
        r, c = cg.cell_of(p)
        if blocked[r, c] and polygons_mask(ctrl["avoid"], np.array([[p[0]]]), np.array([[p[1]]]))[0, 0]:
            raise SystemExit(f"[오류] 제어점 {p} 이(가) 회피구역 안에 있습니다.")
        blocked[r, c] = False
    base = np.ones(cg.Z.shape)
    if ctrl["caution"]:
        base[polygons_mask(ctrl["caution"], cg.X, cg.Y)] = float(cfg["control"]["caution_factor"])
    buf = float(sc["diversity_buffer"]) or max(3 * cg.res, 0.06 * D)
    pen = float(sc["diversity_penalty"])
    G = crit.max_grade / 1000.0
    div = np.ones(cg.Z.shape)
    results = []
    for prof in sc["profiles"]:
        path = None
        for attempt in range(4):
            mult = base * div ** (attempt + 1)
            gph = cg.graph(mult, blocked, G, float(prof["grade_weight"]), float(prof["side_weight"]))
            path = cg.route(gph, pts)
            if not results:
                break
            dmin = min(np.mean(cKDTree(r[1]).query(path)[0]) for r in results)
            if dmin >= 0.4 * buf:
                break
        results.append((prof["name"], path))
        mask = np.zeros(cg.Z.shape, bool)
        for p in path:
            r, c = cg.cell_of(p)
            mask[r, c] = True
        dist = ndimage.distance_transform_edt(~mask) * cg.res
        div = div * (1.0 + pen * np.exp(-(dist / buf) ** 2))
        log(f"  회랑 [{prof['name']}] 경로연장 {_route_len(path) / 1000:.2f}km")
    return results, cg
