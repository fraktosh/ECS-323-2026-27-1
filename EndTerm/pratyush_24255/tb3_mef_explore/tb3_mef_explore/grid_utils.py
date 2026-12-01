"""Pure numpy/scipy grid helpers (no ROS imports, so they can be unit-tested).

Occupancy convention (same as the paper / nav_msgs): -1 unknown, 0 free, 100 occupied.
"""
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

SQ2 = math.sqrt(2.0)
_ST8 = np.ones((3, 3), dtype=bool)


def merge_grids(a, b):
    """Map-merge operator (the paper's boxed-plus). Idempotent, commutative, associative.
    Occupied wins; free fills unknown."""
    out = a.copy()
    out[b >= 50] = 100
    out[(b >= 0) & (b < 50) & (out < 0)] = 0
    return out


def _bbox(mask, margin=0):
    rows = np.flatnonzero(mask.any(axis=1))
    if rows.size == 0:
        return None
    cols = np.flatnonzero(mask.any(axis=0))
    h, w = mask.shape
    return (max(int(rows[0]) - margin, 0), min(int(rows[-1]) + 1 + margin, h),
            max(int(cols[0]) - margin, 0), min(int(cols[-1]) + 1 + margin, w))


def detect_frontiers(grid, min_cells=8, occ_clear_cells=2):
    """Frontier cells = free cells 8-adjacent to unknown, away from walls.
    Clusters them by 8-connectivity (continuity clustering).
    Returns (sizes[K] = C_q, reps[K,2] = (row, col) of the cell closest to each cluster mean)."""
    bb = _bbox(grid >= 0, margin=2)
    if bb is None:
        return np.zeros(0), np.zeros((0, 2), dtype=int)
    r0, r1, c0, c1 = bb
    sub = grid[r0:r1, c0:c1]
    free = (sub >= 0) & (sub < 50)
    occ = sub >= 50
    unk = sub < 0
    front = free & ndimage.binary_dilation(unk, structure=_ST8)
    if occ_clear_cells > 0 and occ.any():
        front &= ~ndimage.binary_dilation(occ, structure=_ST8, iterations=occ_clear_cells)
    labels, _ = ndimage.label(front, structure=_ST8)
    sizes, reps = [], []
    for k, sl in enumerate(ndimage.find_objects(labels), start=1):
        if sl is None:
            continue
        cells = np.argwhere(labels[sl] == k)
        if len(cells) < min_cells:
            continue
        mean = cells.mean(axis=0)
        j = int(np.argmin(((cells - mean) ** 2).sum(axis=1)))
        rep = cells[j] + np.array([sl[0].start, sl[1].start]) + np.array([r0, c0])
        sizes.append(float(len(cells)))
        reps.append(rep)
    return np.array(sizes), np.array(reps, dtype=int).reshape(-1, 2)


class Geodesic:
    """Wavefront-style path distance d*(p, q) through known free space.
    Uses a coarse grid (factor x resolution) + Dijkstra, which is fast enough for 2 Hz planning."""

    def __init__(self, grid, res, factor=4):
        self.ok = False
        self.f = factor
        H, W = grid.shape
        Hc, Wc = H // factor, W // factor
        g = grid[:Hc * factor, :Wc * factor].reshape(Hc, factor, Wc, factor)
        occ = (g >= 50).any(axis=(1, 3))
        free = ((g >= 0) & (g < 50)).any(axis=(1, 3))
        bb = _bbox(free | occ, margin=1)
        if bb is None:
            return
        r0, r1, c0, c1 = bb
        trav = (free & ~occ)[r0:r1, c0:c1]
        n = int(trav.sum())
        if n == 0:
            return
        self.r0, self.c0, self.n = r0, c0, n
        h, w = trav.shape
        ids = np.full((h, w), -1, dtype=np.int64)
        ids[trav] = np.arange(n)
        rs, cs, ws = [], [], []
        for dr, dc, wt in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, SQ2), (1, -1, SQ2)):
            ar, br = slice(0, h - dr), slice(dr, h)
            if dc >= 0:
                ac, bc = slice(0, w - dc), slice(dc, w)
            else:
                ac, bc = slice(-dc, w), slice(0, w + dc)
            m = trav[ar, ac] & trav[br, bc]
            if dr != 0 and dc != 0:
                m &= trav[ar, bc] & trav[br, ac]
            rs.append(ids[ar, ac][m])
            cs.append(ids[br, bc][m])
            ws.append(np.full(int(m.sum()), wt * res * factor))
        self.ids = ids
        self.graph = coo_matrix((np.concatenate(ws), (np.concatenate(rs), np.concatenate(cs))),
                                shape=(n, n)).tocsr()
        self.ok = True

    def snap(self, rc):
        """Full-grid (row, col) -> exact coarse-cell node id, or -1."""
        if not self.ok:
            return -1
        cr = int(rc[0]) // self.f - self.r0
        cc = int(rc[1]) // self.f - self.c0
        h, w = self.ids.shape
        if 0 <= cr < h and 0 <= cc < w:
            return int(self.ids[cr, cc])
        return -1

    def dist_from(self, nodes):
        """Distances in metres from each source node to every node -> array [S, n]."""
        return dijkstra(self.graph, directed=False, indices=list(nodes))
