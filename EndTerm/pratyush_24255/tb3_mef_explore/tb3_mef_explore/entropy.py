"""MEF-Explore entropy terms (Pongsirijinda et al., IEEE T-ASE 2025), eqs. (7)-(11). No ROS imports."""
import math

import numpy as np


def k_f(n_robots):
    """Scale factor k_f(N_r) = 2^(N_r - 3) (paper, Sec. IV)."""
    return 2.0 ** (n_robots - 3)


def h_frontiers(d_star, cluster_sizes, n_robots, d_min=0.1):
    """H_f(p) = sum_q  -k_f * C_q / d*(p,q) * log(N_C * C_q)      (eq. 9, summed over centroids q)
    d_star[q]: path distance from candidate p to centroid q (inf = unreachable -> no pull)."""
    nc = len(cluster_sizes)
    if nc == 0:
        return 0.0
    d = np.maximum(np.asarray(d_star, dtype=float), d_min)
    c = np.asarray(cluster_sizes, dtype=float)
    term = k_f(n_robots) * c / d * np.log(nc * c)
    term = np.where(np.isfinite(d), term, 0.0)
    return float(-term.sum())


def h_robots(p, peers_xy, d_s, k_r, sigma_r, n_robots, eps=0.1):
    """H_r(p) = sum over peers n with d(n,p) < d_s of  k_r*sigma_r*N_r / (d - d_s) * log N_r   (eq. 11).
    (d - d_s) is negative inside the sensor range, so this is attractive in a minimisation; clamped by eps
    to avoid the pole at d = d_s. Returns (value, any_peer_within_range)."""
    ln = math.log(n_robots) if n_robots > 1 else 0.0
    h, inside = 0.0, False
    for qx, qy in peers_xy:
        d = math.hypot(p[0] - qx, p[1] - qy)
        if d < d_s:
            inside = True
            h += k_r * sigma_r * n_robots / min(d - d_s, -eps) * ln
    return h, inside


class ColoredNoise:
    """1/f^alpha noise (alpha=2 -> red noise), as used for the potential-field escape noise in [8]."""

    def __init__(self, alpha, sigma, seed=0, n=256):
        self.alpha, self.sigma, self.n = alpha, sigma, n
        self.rng = np.random.default_rng(seed)
        self._buf, self._i = None, 0

    def _refill(self):
        f = np.fft.rfftfreq(self.n)
        f[0] = f[1]
        amp = f ** (-self.alpha / 2.0)
        spec = (self.rng.normal(size=f.size) + 1j * self.rng.normal(size=f.size)) * amp
        x = np.fft.irfft(spec, n=self.n)
        x = (x - x.mean()) / (x.std() + 1e-12)
        self._buf, self._i = x * self.sigma, 0

    def sample(self):
        if self._buf is None or self._i >= self.n:
            self._refill()
        v = self._buf[self._i]
        self._i += 1
        return float(v)
