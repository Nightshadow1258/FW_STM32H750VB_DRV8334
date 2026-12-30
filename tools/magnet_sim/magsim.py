"""Magnetostatic model of the AS5047P encoder magnet with steel shaft and screws.

Units: lengths in mm, fields in tesla (the plots show mT).

Rotor frame (turns with the shaft): z along the shaft axis towards the chip,
z = 0 is the magnet face on the chip side, the shaft axis is x = y = 0.
Magnet, shaft and screw holder are one rigid rotor, so the steel is solved
once in the rotor frame; rotation, shaft tilt and chip position only change
where the field is evaluated.

Lab frame (fixed with the mount and the board): equal to the rotor frame for
a shaft without tilt at angle 0. The rotation axis is tilted around a pivot on
the motor mounting surface, pivot_mm below the magnet face.

Physics:
  * Diametric disc magnet: surface charge Br*cos(phi) on its rim.
  * Steel: linear, relative permeability MU_R, no saturation. Surface charge
    sigma = 2*lambda*(H0n + K sigma), lambda = (mu_r - 1)/(mu_r + 1), with zero
    net charge enforced on every body (Gauss diagonal and projection).
  * Sensor: 4 Hall points on a 1.1 mm radius, DIE_DEPTH below the package
    surface (AS5047P datasheet DS000324, figure 44). Signals are the
    differences of the vertical field Bz of opposite points.
"""
from dataclasses import dataclass, field as dc_field, replace

import numpy as np

MU_R = 1000.0
HALL_R = 1.1       # mm, Hall array radius
DIE_DEPTH = 0.236  # mm, Hall plane below the package surface
FOUR_PI = 4.0 * np.pi
CASES = ("Magnet only", "With shaft", "With screws", "Shaft and screws")


@dataclass
class RotorParams:
    """Everything that turns with the shaft. Changing it needs a new solve."""
    D: float = 8.0              # magnet diameter
    h: float = 1.0              # magnet thickness
    Br: float = 1.30            # remanence [T]
    magnet_x: float = 0.0       # magnet centre beside the shaft axis
    magnet_y: float = 0.0
    wobble_deg: float = 0.0     # magnet face tilted against the shaft axis
    wobble_dir_deg: float = 0.0
    shaft_steel: bool = True
    shaft_d: float = 6.0
    shaft_gap: float = 7.0      # shaft end to the back of the magnet
    shaft_len: float = 30.0
    screw_steel: bool = True
    circle_d: float = 18.0      # screw circle, 3 screws at 120 deg
    head_d: float = 6.0
    head_h: float = 2.0
    screw_d: float = 2.5
    screw_len: float = 10.0     # thread length below the head
    recess: float = 0.0         # screw head top below the magnet face


@dataclass
class MountParams:
    """Chip position and shaft tilt. Changing it needs no new solve."""
    gap: float = 1.3            # magnet face to package surface
    chip_x: float = 0.0         # chip centre beside the motor axis
    chip_y: float = 0.0
    tilt_deg: float = 0.0       # rotation axis tilted against the mount normal
    tilt_dir_deg: float = 0.0   # direction the axis leans to, in the lab x/y plane
    pivot_mm: float = 60.0      # mounting surface below the magnet face


# ---------------------------------------------------------------------------
# Sources and fields
# ---------------------------------------------------------------------------

def rot_axis(axis, angle):
    """Rotation matrix for a rotation by angle [rad] around a unit axis."""
    x, y, z = axis / np.linalg.norm(axis)
    c, s = np.cos(angle), np.sin(angle)
    C = 1.0 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def tilt_matrix(angle_deg, dir_deg):
    """Tilt the z axis by angle_deg towards the direction dir_deg in the x/y plane."""
    d = np.deg2rad(dir_deg)
    # rotating around (-sin d, cos d, 0) moves +z towards (cos d, sin d, 0)
    return rot_axis(np.array([-np.sin(d), np.cos(d), 0.0]), np.deg2rad(angle_deg))


def magnet_sources(p: RotorParams, n_phi=120):
    """Point charges (x, y, z, q) of the diametric magnet in the rotor frame.

    Magnetised along +x of the rotor frame, face centre at (magnet_x, magnet_y, 0),
    tilted by the wobble around its face centre.
    """
    R = p.D / 2.0
    m = max(3, int(np.ceil(p.h / 0.35)))
    phi = 2 * np.pi * (np.arange(n_phi) + 0.5) / n_phi
    z = -p.h * (np.arange(m) + 0.5) / m
    P, Z = np.meshgrid(phi, z, indexing="ij")
    pts = np.stack([R * np.cos(P), R * np.sin(P), Z], axis=-1).reshape(-1, 3)
    q = (p.Br * np.cos(P) * R * (2 * np.pi / n_phi) * (p.h / m)).reshape(-1)
    if p.wobble_deg:
        pts = pts @ tilt_matrix(p.wobble_deg, p.wobble_dir_deg).T
    pts += np.array([p.magnet_x, p.magnet_y, 0.0])
    return np.column_stack([pts, q])


def field(src, pts, chunk=4096):
    """Field [T] of point charges src (N, 4) at the points pts (P, 3)."""
    pts = np.atleast_2d(pts)
    out = np.empty((len(pts), 3))
    for a in range(0, len(pts), chunk):
        d = pts[a:a + chunk, None, :] - src[None, :, :3]
        r2 = np.einsum("pnk,pnk->pn", d, d)
        w = src[None, :, 3] / (r2 * np.sqrt(r2))
        out[a:a + chunk] = np.einsum("pn,pnk->pk", w, d) / FOUR_PI
    return out


# ---------------------------------------------------------------------------
# Steel bodies (boundary element method)
# ---------------------------------------------------------------------------

@dataclass
class Body:
    """Surface panels of a steel body of revolution."""
    c: np.ndarray       # (n, 3) panel centres
    n: np.ndarray       # (n, 3) outward normals
    A: np.ndarray       # (n,) areas
    L: np.ndarray       # (n,) panel size
    sub: np.ndarray     # (n, 9, 4) sub-points (x, y, z, area) for near pairs
    key: tuple = dc_field(default=())


def revolve(profile, x0, y0, na, size):
    """Body from an outline (r, z) turned around the vertical axis at (x0, y0).

    The outline runs from the top centre outwards and down to the bottom centre,
    so the outward normal of a segment (dr, dz) is (-dz, dr). Panels grow with
    the distance from the top, where the field is strongest.
    """
    c, n, A, L, sub = [], [], [], [], []
    ztop = profile[0][1]
    dphi = 2 * np.pi / na
    phi = (np.arange(na) + 0.5) * dphi
    for (r1, z1), (r2, z2) in zip(profile[:-1], profile[1:]):
        seg = np.hypot(r2 - r1, z2 - z1)
        if seg < 1e-9:
            continue
        cuts = [0.0]
        while cuts[-1] < seg - 1e-9:
            zz = z1 + (z2 - z1) * cuts[-1] / seg
            cuts.append(cuts[-1] + size * (1 + 0.15 * max(0.0, ztop - zz)))
        cuts = np.array(cuts) * seg / cuts[-1]
        nr, nz = -(z2 - z1) / seg, (r2 - r1) / seg
        for a, b in zip(cuts[:-1], cuts[1:]):
            mid = (a + b) / 2
            r = r1 + (r2 - r1) * mid / seg
            z = z1 + (z2 - z1) * mid / seg
            c.append(np.column_stack([x0 + r * np.cos(phi), y0 + r * np.sin(phi), np.full(na, z)]))
            n.append(np.column_stack([nr * np.cos(phi), nr * np.sin(phi), np.full(na, nz)]))
            A.append(np.full(na, r * dphi * (b - a)))
            L.append(np.full(na, max(b - a, r * dphi)))
            u = (np.arange(3) + 0.5) / 3
            s = a + (b - a) * u                         # 3 positions along the outline
            rr = r1 + (r2 - r1) * s / seg
            zs = z1 + (z2 - z1) * s / seg
            q = (np.arange(na)[:, None] + u[None, :]) * dphi  # 3 angles per panel
            S = np.empty((na, 3, 3, 4))
            S[..., 0] = x0 + rr[None, :, None] * np.cos(q)[:, None, :]
            S[..., 1] = y0 + rr[None, :, None] * np.sin(q)[:, None, :]
            S[..., 2] = zs[None, :, None]
            S[..., 3] = (rr * dphi * (b - a) / 9)[None, :, None]
            sub.append(S.reshape(na, 9, 4))
    return Body(np.vstack(c), np.vstack(n), np.concatenate(A), np.concatenate(L), np.vstack(sub),
                (tuple(map(tuple, profile)), na, size))


def block(T: Body, S: Body, self_block: bool):
    """K[i, j]: normal field at panel i of T from a unit charge density on panel j of S."""
    d = T.c[:, None, :] - S.c[None, :, :]
    r2 = np.einsum("ijk,ijk->ij", d, d)
    near = r2 < 9.0 * S.L[None, :] ** 2
    if self_block:
        np.fill_diagonal(near, False)
        np.fill_diagonal(r2, 1.0)
    g = S.A[None, :] * np.einsum("ijk,ik->ij", d, T.n) / (r2 * np.sqrt(r2))
    ii, jj = np.nonzero(near)
    if len(ii):
        e = T.c[ii, None, :] - S.sub[jj, :, :3]
        q2 = np.einsum("pmk,pmk->pm", e, e)
        g[ii, jj] = np.sum(S.sub[jj, :, 3] * np.einsum("pmk,pk->pm", e, T.n[ii]) / (q2 * np.sqrt(q2)), axis=1)
    K = g / FOUR_PI
    if self_block:
        np.fill_diagonal(K, 0.0)
        # Gauss: half of the flux of a surface charge passes its own closed surface
        K[np.diag_indices_from(K)] = (S.A / 2 - T.A @ K) / S.A
    return K


_SELF_CACHE = {}


def self_block(b: Body):
    """Self block of a body; cached, it only depends on the shape (not the position)."""
    if b.key not in _SELF_CACHE:
        if len(_SELF_CACHE) > 16:
            _SELF_CACHE.clear()
        _SELF_CACHE[b.key] = block(b, b, True)
    return _SELF_CACHE[b.key]


def solve(bodies, h0):
    """Surface charge densities of the steel bodies in the applied normal field h0."""
    sizes = [len(b.A) for b in bodies]
    off = np.concatenate([[0], np.cumsum(sizes)])
    N = off[-1]
    K = np.empty((N, N))
    for a, ba in enumerate(bodies):
        for b, bb in enumerate(bodies):
            K[off[a]:off[a + 1], off[b]:off[b + 1]] = self_block(ba) if a == b else block(ba, bb, False)
    lam2 = 2 * (MU_R - 1) / (MU_R + 1)
    rhs = np.concatenate(h0)
    for a, ba in enumerate(bodies):
        rows = slice(off[a], off[a + 1])
        w = ba.A / ba.A.sum()
        # zero net charge per body: remove the area-weighted mean of the rows
        K[rows] -= w @ K[rows]
        rhs[rows] -= w @ rhs[rows]
    M = np.eye(N) - lam2 * K
    sigma = np.linalg.solve(M, lam2 * rhs)
    return [sigma[off[a]:off[a + 1]] for a in range(len(bodies))]


def shaft_body(p: RotorParams, q=1.0):
    r, top = p.shaft_d / 2, -p.h - p.shaft_gap
    return revolve([(0, top), (r, top), (r, top - p.shaft_len), (0, top - p.shaft_len)],
                   0.0, 0.0, int(round(24 * q)), 0.6 / q)


def screw_bodies(p: RotorParams, q=1.0):
    z0, R, r = -p.recess, p.head_d / 2, p.screw_d / 2
    prof = [(0, z0), (R, z0), (R, z0 - p.head_h), (r, z0 - p.head_h),
            (r, z0 - p.head_h - p.screw_len), (0, z0 - p.head_h - p.screw_len)]
    out = []
    for k in range(3):
        a = 2 * np.pi * k / 3
        out.append(revolve(prof, p.circle_d / 2 * np.cos(a), p.circle_d / 2 * np.sin(a),
                           int(round(16 * q)), 0.75 / q))
    return out


def screws_overlap(p: RotorParams):
    """True if the screw heads touch the magnet (also with the magnet offset)."""
    return p.screw_steel and (p.circle_d - p.head_d) / 2 <= p.D / 2 + np.hypot(p.magnet_x, p.magnet_y) + 0.2


class Rotor:
    """Charges of magnet and magnetised steel in the rotor frame, for all four cases."""

    def __init__(self, p: RotorParams, q=1.0):
        self.p, self.q = p, q
        self.magnet = magnet_sources(p)
        self.screws = screw_bodies(p, q) if p.screw_steel else []
        self.shaft = shaft_body(p, q) if p.shaft_steel else None
        self._charges = {}

    def cases(self):
        """Case names that differ for this geometry (steel switched off = no case)."""
        out = ["Magnet only"]
        if self.shaft is not None:
            out.append("With shaft")
        if self.screws:
            out.append("With screws")
        if self.shaft is not None and self.screws:
            out.append("Shaft and screws")
        return out

    def charges(self, case):
        if case not in self._charges:
            bodies = []
            if case in ("With shaft", "Shaft and screws") and self.shaft is not None:
                bodies.append(self.shaft)
            if case in ("With screws", "Shaft and screws"):
                bodies += self.screws
            if not bodies:
                self._charges[case] = self.magnet
            else:
                h0 = [np.einsum("ik,ik->i", field(self.magnet, b.c), b.n) for b in bodies]
                sig = solve(bodies, h0)
                steel = np.vstack([np.column_stack([b.c, s * b.A]) for b, s in zip(bodies, sig)])
                self._charges[case] = np.vstack([self.magnet, steel])
        return self._charges[case]


# ---------------------------------------------------------------------------
# Sensor over one turn
# ---------------------------------------------------------------------------

@dataclass
class TurnResult:
    angle_deg: np.ndarray   # shaft angle
    X: np.ndarray           # Hall signals [T]
    Y: np.ndarray
    B_centre: np.ndarray    # (n, 3) field at the chip centre, lab frame [T]
    amp_mT: np.ndarray      # amplitude sqrt(X^2 + Y^2)
    err_deg: np.ndarray     # measured - shaft angle, mean removed

    @property
    def mean_mT(self):
        return float(self.amp_mT.mean())

    @property
    def spread_pct(self):
        return float(100 * np.ptp(self.amp_mT) / self.amp_mT.mean())

    @property
    def peak_err(self):
        return float(np.abs(self.err_deg).max())

    def harmonic(self, k):
        """Amplitude [deg] of the k-per-turn part of the error (needs a full, even turn)."""
        F = np.fft.rfft(self.err_deg) / len(self.err_deg)
        return float(2 * abs(F[k])) if k < len(F) else 0.0


def hall_points(m: MountParams):
    """Hall points (+x, -x, +y, -y) and the chip centre, lab frame."""
    z = m.gap + DIE_DEPTH
    cx, cy = m.chip_x, m.chip_y
    return np.array([[cx + HALL_R, cy, z], [cx - HALL_R, cy, z],
                     [cx, cy + HALL_R, z], [cx, cy - HALL_R, z], [cx, cy, z]])


def sense(charges, m: MountParams, n=72):
    """Hall signals over one turn of the shaft (n equal steps)."""
    th = 2 * np.pi * np.arange(n) / n
    Rt = tilt_matrix(m.tilt_deg, m.tilt_dir_deg)
    pivot = np.array([0.0, 0.0, -m.pivot_mm])
    lab = hall_points(m)
    c, s = np.cos(th), np.sin(th)
    Rz = np.zeros((n, 3, 3))
    Rz[:, 0, 0], Rz[:, 0, 1], Rz[:, 1, 0], Rz[:, 1, 1], Rz[:, 2, 2] = c, -s, s, c, 1.0
    R = Rt[None] @ Rz                                   # rotor -> lab, per angle
    # lab = pivot + R (r - pivot)  =>  r = pivot + R^T (lab - pivot)
    rotor_pts = pivot + np.einsum("nji,pj->npi", R, lab - pivot)
    B_rot = field(charges, rotor_pts.reshape(-1, 3)).reshape(n, len(lab), 3)
    B = np.einsum("nij,npj->npi", R, B_rot)              # back to the lab frame
    X = (B[:, 0, 2] - B[:, 1, 2]) / 2
    Y = (B[:, 2, 2] - B[:, 3, 2]) / 2
    e = np.angle(np.exp(1j * (np.arctan2(Y, X) - th)))
    e = np.angle(np.exp(1j * (e - np.angle(np.mean(np.exp(1j * e))))))
    return TurnResult(np.rad2deg(th), X, Y, B[:, 4, :], 1000 * np.hypot(X, Y), np.rad2deg(e))


def with_changes(obj, **kw):
    """Copy of a parameter dataclass with some fields changed."""
    return replace(obj, **kw)
