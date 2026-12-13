"""A real-time washcloth for the headset teleop: XPBD on a particle grid, numba, about 1 ms a tick.

This is for feel, not for data: it is tuned to run in real time beside the arms, not validated
against real terry cloth.

Model: an nx x ny grid of particles (a terry washcloth: 30 x 30 cm, 0.45 kg/m^2).
Constraints are distances along the grid (stretch), across each cell (shear) and two cells along
(bending), each with an XPBD compliance, solved Gauss-Seidel in small substeps. Contacts are
oriented boxes: the bench, the breadboards, the cubes and the four finger pads, with positional
Coulomb friction; plus particle-particle self-collision through a spatial hash, so a fold stacks.

Coupling is one-way: boxes move the cloth, the cloth never pushes back on MuJoCo. A gripper pinches
the cloth when its pads close past the cloth: the particles between the pads are then carried in the
pads' frame until the gripper opens. The caller holds the fingers at the cloth's thickness while they
pinch (scripts/quest_sim.py CellCloth.floor), so they stop on the cloth instead of closing through it.
"""

from __future__ import annotations

from dataclasses import dataclass

import numba as nb
import numpy as np

SIDE = 0.30            # m, a washcloth
AREAL_MASS = 0.45      # kg/m^2, terry (est.)
THICKNESS = 3.0e-3     # m (est.)
RADIUS = 2.5e-3        # m, particle contact radius against boxes: half the drawn slab (the app's CLOTH_THICK)
SELF_DIST = 6.0e-3     # m, closest two non-neighbouring particles may come (two plies stack this far apart)
STRETCH_C = 1e-7       # m/N compliances (XPBD alpha)
SHEAR_C = 1e-5
BEND_C = 0.1
SUBSTEPS = 12
DRAG = 1.5             # 1/s, velocity decay (air and internal damping together)
GRAVITY = np.array([0.0, 0.0, -9.81])


@dataclass
class Box:
    """An oriented box collider: centre c, rotation R (columns = box axes in world), half extents h."""
    c: np.ndarray
    R: np.ndarray
    h: np.ndarray
    mu: float = 0.6


def grid(nx: int, ny: int, side: float, centre, yaw: float = 0.0, z: float = 0.0) -> np.ndarray:
    u = (np.arange(nx) / (nx - 1) - 0.5) * side
    v = (np.arange(ny) / (ny - 1) - 0.5) * side
    U, V = np.meshgrid(u, v, indexing="ij")
    c, s = np.cos(yaw), np.sin(yaw)
    x = centre[0] + c * U - s * V
    y = centre[1] + s * U + c * V
    return np.stack([x, y, np.full_like(x, z)], -1).reshape(-1, 3)


def triangles(nx: int, ny: int) -> np.ndarray:
    """(2 (nx-1)(ny-1), 3) vertex indices, row-major grid (index = i * ny + j)."""
    i, j = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1), indexing="ij")
    a = (i * ny + j).ravel()
    b, c, d = a + ny, a + 1, a + ny + 1
    return np.concatenate([np.stack([a, b, d], 1), np.stack([a, d, c], 1)]).astype(np.int32)


def _constraints(nx: int, ny: int, x: np.ndarray):
    idx = np.arange(nx * ny).reshape(nx, ny)
    pairs, comp = [], []
    for (a, b), cc in (((idx[:-1, :], idx[1:, :]), STRETCH_C), ((idx[:, :-1], idx[:, 1:]), STRETCH_C),
                       ((idx[:-1, :-1], idx[1:, 1:]), SHEAR_C), ((idx[1:, :-1], idx[:-1, 1:]), SHEAR_C),
                       ((idx[:-2, :], idx[2:, :]), BEND_C), ((idx[:, :-2], idx[:, 2:]), BEND_C)):
        pairs.append(np.stack([a.ravel(), b.ravel()], 1))
        comp.append(np.full(a.size, cc))
    e = np.concatenate(pairs).astype(np.int32)
    return e, np.linalg.norm(x[e[:, 0]] - x[e[:, 1]], axis=1), np.concatenate(comp)


@nb.njit(cache=True, fastmath=True)
def _vhash(x, inv, T, cell_head, cell_next):
    for t in range(T):
        cell_head[t] = -1
    for i in range(x.shape[0]):
        h = (int(np.floor(x[i, 0] * inv)) * 73856093 ^ int(np.floor(x[i, 1] * inv)) * 19349663
             ^ int(np.floor(x[i, 2] * inv)) * 83492791) % T
        if h < 0:
            h += T
        cell_next[i] = cell_head[h]
        cell_head[h] = i


@nb.njit(cache=True, fastmath=True)
def _seg_closest(p1, q1, p2, q2):
    """Closest parameters (s, t) of segments p1 + s (q1 - p1) and p2 + t (q2 - p2) (Ericson 5.1.9)."""
    d10, d11, d12 = q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2]
    d20, d21, d22 = q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2]
    r0, r1, r2 = p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]
    a = d10 * d10 + d11 * d11 + d12 * d12
    e = d20 * d20 + d21 * d21 + d22 * d22
    f = d20 * r0 + d21 * r1 + d22 * r2
    c = d10 * r0 + d11 * r1 + d12 * r2
    b = d10 * d20 + d11 * d21 + d12 * d22
    den = a * e - b * b
    s = 0.0
    if den > 1e-20:
        s = min(1.0, max(0.0, (b * f - c * e) / den))
    t = (b * s + f) / e if e > 1e-20 else 0.0
    if t < 0.0:
        t = 0.0
        s = min(1.0, max(0.0, -c / a)) if a > 1e-20 else 0.0
    elif t > 1.0:
        t = 1.0
        s = min(1.0, max(0.0, (b - c) / a)) if a > 1e-20 else 0.0
    return s, t


@nb.njit(cache=True, fastmath=True)
def near_flags(x, gi, gj, r, cell_head, cell_next, flags):
    """flags[i] = 1 where some vertex more than 2 grid steps away on the pattern (another ply, or a
    distant part of this one) is within r. Computed once per tick with r covering the tick's
    motion; the per-substep self-collision then only visits faces and edges touching a flag."""
    T = cell_head.shape[0]
    inv = 1.0 / r
    _vhash(x, inv, T, cell_head, cell_next)
    r2 = r * r
    for i in range(x.shape[0]):
        flags[i] = 0
    for i in range(x.shape[0]):
        ix, iy, iz = int(np.floor(x[i, 0] * inv)), int(np.floor(x[i, 1] * inv)), int(np.floor(x[i, 2] * inv))
        for ox in range(-1, 2):
            for oy in range(-1, 2):
                for oz in range(-1, 2):
                    h = ((ix + ox) * 73856093 ^ (iy + oy) * 19349663 ^ (iz + oz) * 83492791) % T
                    if h < 0:
                        h += T
                    j = cell_head[h]
                    while j >= 0:
                        if j > i and (abs(gi[j] - gi[i]) > 2 or abs(gj[j] - gj[i]) > 2):
                            d0, d1, d2 = x[i, 0] - x[j, 0], x[i, 1] - x[j, 1], x[i, 2] - x[j, 2]
                            if d0 * d0 + d1 * d1 + d2 * d2 < r2:
                                flags[i] = 1
                                flags[j] = 1
                        j = cell_next[j]


@nb.njit(cache=True, fastmath=True)
def _self_robust(x, x_old, w, att, tris, edges, vptr, vedge, gi, gj, thick, mu, inv, cell_head, cell_next, flags):
    """Self-collision that cannot be slipped through between particles: every vertex against every
    nearby triangle (closest point inside the face), and every edge against every nearby edge, each
    held at `thick` apart ON THE SIDE IT WAS ON AT THE START OF THE SUBSTEP (x_old, which the
    previous substep left collision-free). A vertex that crossed a face during the substep is
    therefore put back, not pushed through: a discrete stand-in for CCD that is exact as long as
    nothing moves more than `thick` in one substep (0.7 ms: 1 m/s is 0.7 mm). Coulomb friction
    `mu` against the face's / edge's own motion over the substep. Pairs closer than 2 grid steps
    on the pattern are skipped (they are the same ply)."""
    T = cell_head.shape[0]
    _vhash(x, inv, T, cell_head, cell_next)
    nt = tris.shape[0]
    reach = thick
    # ---- vertex - triangle
    for t in range(nt):
        a, b, c = tris[t, 0], tris[t, 1], tris[t, 2]
        if flags[a] == 0 and flags[b] == 0 and flags[c] == 0:
            continue
        wa = 0.0 if att[a] >= 0 else w[a]
        wb = 0.0 if att[b] >= 0 else w[b]
        wc = 0.0 if att[c] >= 0 else w[c]
        lo0 = min(x[a, 0], x[b, 0], x[c, 0]) - reach
        lo1 = min(x[a, 1], x[b, 1], x[c, 1]) - reach
        lo2 = min(x[a, 2], x[b, 2], x[c, 2]) - reach
        hi0 = max(x[a, 0], x[b, 0], x[c, 0]) + reach
        hi1 = max(x[a, 1], x[b, 1], x[c, 1]) + reach
        hi2 = max(x[a, 2], x[b, 2], x[c, 2]) + reach
        if not ((hi0 - lo0) * inv < 8.0 and (hi1 - lo1) * inv < 8.0 and (hi2 - lo2) * inv < 8.0):
            continue  # a face or edge stretched past 8 cells (or NaN) is a blown-up cloth, not a contact
        for cx in range(int(np.floor(lo0 * inv)), int(np.floor(hi0 * inv)) + 1):
            for cy in range(int(np.floor(lo1 * inv)), int(np.floor(hi1 * inv)) + 1):
                for cz in range(int(np.floor(lo2 * inv)), int(np.floor(hi2 * inv)) + 1):
                    h = (cx * 73856093 ^ cy * 19349663 ^ cz * 83492791) % T
                    if h < 0:
                        h += T
                    p = cell_head[h]
                    while p >= 0:
                        pn = cell_next[p]
                        if (p == a or p == b or p == c or
                                (abs(gi[p] - gi[a]) <= 2 and abs(gj[p] - gj[a]) <= 2)):
                            p = pn
                            continue
                        wp = 0.0 if att[p] >= 0 else w[p]
                        if wp + wa + wb + wc == 0.0:
                            p = pn
                            continue
                        if (x[p, 0] < lo0 or x[p, 0] > hi0 or x[p, 1] < lo1 or x[p, 1] > hi1
                                or x[p, 2] < lo2 or x[p, 2] > hi2):
                            p = pn
                            continue
                        # current normal and barycentric projection
                        e10, e11, e12 = x[b, 0] - x[a, 0], x[b, 1] - x[a, 1], x[b, 2] - x[a, 2]
                        e20, e21, e22 = x[c, 0] - x[a, 0], x[c, 1] - x[a, 1], x[c, 2] - x[a, 2]
                        n0, n1, n2 = e11 * e22 - e12 * e21, e12 * e20 - e10 * e22, e10 * e21 - e11 * e20
                        nl = np.sqrt(n0 * n0 + n1 * n1 + n2 * n2)
                        if nl < 1e-12:
                            p = pn
                            continue
                        n0, n1, n2 = n0 / nl, n1 / nl, n2 / nl
                        r0, r1, r2 = x[p, 0] - x[a, 0], x[p, 1] - x[a, 1], x[p, 2] - x[a, 2]
                        dist = r0 * n0 + r1 * n1 + r2 * n2
                        q0, q1, q2 = r0 - dist * n0, r1 - dist * n1, r2 - dist * n2
                        d00 = e10 * e10 + e11 * e11 + e12 * e12
                        d01 = e10 * e20 + e11 * e21 + e12 * e22
                        d11 = e20 * e20 + e21 * e21 + e22 * e22
                        d20 = q0 * e10 + q1 * e11 + q2 * e12
                        d21 = q0 * e20 + q1 * e21 + q2 * e22
                        den = d00 * d11 - d01 * d01
                        bv = (d11 * d20 - d01 * d21) / den
                        bw = (d00 * d21 - d01 * d20) / den
                        bu = 1.0 - bv - bw
                        if bu < 0.0 or bv < 0.0 or bw < 0.0:
                            p = pn
                            continue
                        # the side at the start of the substep
                        o10, o11, o12 = x_old[b, 0] - x_old[a, 0], x_old[b, 1] - x_old[a, 1], x_old[b, 2] - x_old[a, 2]
                        o20, o21, o22 = x_old[c, 0] - x_old[a, 0], x_old[c, 1] - x_old[a, 1], x_old[c, 2] - x_old[a, 2]
                        m0, m1, m2 = o11 * o22 - o12 * o21, o12 * o20 - o10 * o22, o10 * o21 - o11 * o20
                        so = ((x_old[p, 0] - x_old[a, 0]) * m0 + (x_old[p, 1] - x_old[a, 1]) * m1
                              + (x_old[p, 2] - x_old[a, 2]) * m2)
                        side = 1.0 if so > 0 else (-1.0 if so < 0 else (1.0 if dist >= 0 else -1.0))
                        C = side * dist - thick
                        if C >= 0.0 or side * dist < -2.0 * thick:
                            p = pn
                            continue
                        sw = wp + bu * bu * wa + bv * bv * wb + bw * bw * wc
                        lam = -C / sw
                        # a nearly pinned pair (p held and the face point by a held corner) leaves sw
                        # ~ b^2 w and throws the one free vertex |C|/b: cap any vertex's move at 2|C|
                        mv = max(wp, bu * wa, bv * wb, bw * wc) * lam
                        if mv > -2.0 * C:
                            lam *= -2.0 * C / mv
                        g0, g1, g2 = side * n0, side * n1, side * n2
                        # friction: tangential motion of the vertex relative to the face point
                        t0 = (x[p, 0] - x_old[p, 0]) - (bu * (x[a, 0] - x_old[a, 0]) + bv * (x[b, 0] - x_old[b, 0]) + bw * (x[c, 0] - x_old[c, 0]))
                        t1 = (x[p, 1] - x_old[p, 1]) - (bu * (x[a, 1] - x_old[a, 1]) + bv * (x[b, 1] - x_old[b, 1]) + bw * (x[c, 1] - x_old[c, 1]))
                        t2 = (x[p, 2] - x_old[p, 2]) - (bu * (x[a, 2] - x_old[a, 2]) + bv * (x[b, 2] - x_old[b, 2]) + bw * (x[c, 2] - x_old[c, 2]))
                        tn = t0 * g0 + t1 * g1 + t2 * g2
                        t0, t1, t2 = t0 - tn * g0, t1 - tn * g1, t2 - tn * g2
                        tl = np.sqrt(t0 * t0 + t1 * t1 + t2 * t2)
                        fr = 0.0
                        if tl > 1e-12:
                            fr = min(1.0, mu * (-C) / tl)
                        lt = fr / sw
                        for k in range(3):
                            dn = (g0, g1, g2)[k] * lam
                            dt_ = (t0, t1, t2)[k] * lt
                            x[p, k] += wp * (dn - dt_)
                            x[a, k] -= bu * wa * (dn - dt_)
                            x[b, k] -= bv * wb * (dn - dt_)
                            x[c, k] -= bw * wc * (dn - dt_)
                        p = pn
    # ---- edge - edge
    ne = edges.shape[0]
    for e1 in range(ne):
        i, j = edges[e1, 0], edges[e1, 1]
        if flags[i] == 0 and flags[j] == 0:
            continue
        lo0 = min(x[i, 0], x[j, 0]) - reach
        lo1 = min(x[i, 1], x[j, 1]) - reach
        lo2 = min(x[i, 2], x[j, 2]) - reach
        hi0 = max(x[i, 0], x[j, 0]) + reach
        hi1 = max(x[i, 1], x[j, 1]) + reach
        hi2 = max(x[i, 2], x[j, 2]) + reach
        if not ((hi0 - lo0) * inv < 8.0 and (hi1 - lo1) * inv < 8.0 and (hi2 - lo2) * inv < 8.0):
            continue  # a face or edge stretched past 8 cells (or NaN) is a blown-up cloth, not a contact
        for cx in range(int(np.floor(lo0 * inv)), int(np.floor(hi0 * inv)) + 1):
            for cy in range(int(np.floor(lo1 * inv)), int(np.floor(hi1 * inv)) + 1):
                for cz in range(int(np.floor(lo2 * inv)), int(np.floor(hi2 * inv)) + 1):
                    h = (cx * 73856093 ^ cy * 19349663 ^ cz * 83492791) % T
                    if h < 0:
                        h += T
                    k = cell_head[h]
                    while k >= 0:
                        for m in range(vptr[k], vptr[k + 1]):
                            e2 = vedge[m]
                            if e2 <= e1:
                                continue
                            if flags[edges[e2, 0]] == 0 and flags[edges[e2, 1]] == 0:
                                continue
                            u, v_ = edges[e2, 0], edges[e2, 1]
                            if (max(x[u, 0], x[v_, 0]) < lo0 or min(x[u, 0], x[v_, 0]) > hi0 or
                                    max(x[u, 1], x[v_, 1]) < lo1 or min(x[u, 1], x[v_, 1]) > hi1 or
                                    max(x[u, 2], x[v_, 2]) < lo2 or min(x[u, 2], x[v_, 2]) > hi2):
                                continue
                            if (u == i or u == j or v_ == i or v_ == j or
                                    (abs(gi[u] - gi[i]) <= 2 and abs(gj[u] - gj[i]) <= 2)):
                                continue
                            wi = 0.0 if att[i] >= 0 else w[i]
                            wj = 0.0 if att[j] >= 0 else w[j]
                            wu = 0.0 if att[u] >= 0 else w[u]
                            wv = 0.0 if att[v_] >= 0 else w[v_]
                            s, t = _seg_closest(x[i], x[j], x[u], x[v_])
                            d0 = (x[i, 0] + s * (x[j, 0] - x[i, 0])) - (x[u, 0] + t * (x[v_, 0] - x[u, 0]))
                            d1 = (x[i, 1] + s * (x[j, 1] - x[i, 1])) - (x[u, 1] + t * (x[v_, 1] - x[u, 1]))
                            d2 = (x[i, 2] + s * (x[j, 2] - x[i, 2])) - (x[u, 2] + t * (x[v_, 2] - x[u, 2]))
                            dl = np.sqrt(d0 * d0 + d1 * d1 + d2 * d2)
                            if dl >= thick or s <= 0.0 or s >= 1.0 or t <= 0.0 or t >= 1.0:
                                continue       # endpoint cases are vertex-triangle's
                            # direction at the start of the substep, same parameters
                            o0 = (x_old[i, 0] + s * (x_old[j, 0] - x_old[i, 0])) - (x_old[u, 0] + t * (x_old[v_, 0] - x_old[u, 0]))
                            o1 = (x_old[i, 1] + s * (x_old[j, 1] - x_old[i, 1])) - (x_old[u, 1] + t * (x_old[v_, 1] - x_old[u, 1]))
                            o2 = (x_old[i, 2] + s * (x_old[j, 2] - x_old[i, 2])) - (x_old[u, 2] + t * (x_old[v_, 2] - x_old[u, 2]))
                            ol = np.sqrt(o0 * o0 + o1 * o1 + o2 * o2)
                            if ol > 1e-9:
                                n0, n1, n2 = o0 / ol, o1 / ol, o2 / ol
                            elif dl > 1e-9:
                                n0, n1, n2 = d0 / dl, d1 / dl, d2 / dl
                            else:
                                continue
                            C = d0 * n0 + d1 * n1 + d2 * n2 - thick
                            if C >= 0.0:
                                continue
                            a0, a1, b0, b1 = 1.0 - s, s, 1.0 - t, t
                            sw = a0 * a0 * wi + a1 * a1 * wj + b0 * b0 * wu + b1 * b1 * wv
                            if sw == 0.0:
                                continue
                            lam = -C / sw
                            mv = max(a0 * wi, a1 * wj, b0 * wu, b1 * wv) * lam
                            if mv > -2.0 * C:
                                lam *= -2.0 * C / mv
                            x[i, 0] += a0 * wi * lam * n0
                            x[i, 1] += a0 * wi * lam * n1
                            x[i, 2] += a0 * wi * lam * n2
                            x[j, 0] += a1 * wj * lam * n0
                            x[j, 1] += a1 * wj * lam * n1
                            x[j, 2] += a1 * wj * lam * n2
                            x[u, 0] -= b0 * wu * lam * n0
                            x[u, 1] -= b0 * wu * lam * n1
                            x[u, 2] -= b0 * wu * lam * n2
                            x[v_, 0] -= b1 * wv * lam * n0
                            x[v_, 1] -= b1 * wv * lam * n1
                            x[v_, 2] -= b1 * wv * lam * n2
                        k = cell_next[k]


@nb.njit(cache=True, fastmath=True)
def _substep(x, v, w, x_old, e, rest, comp, dt, g, drag,
             bc0, bR0, bc1, bR1, bh, bmu, frac0, frac1,
             att, att_box, att_l, gi, gj, self_d, radius, cell_head, cell_next, acc,
             hinge, h_rest, h_comp, sc_tris, sc_edges, sc_vptr, sc_vedge, sc_thick, sc_mu, sc_cell, sc_flags,
             sc_xref, sc_run):
    # gi, gj: each particle's integer grid coordinates (self-collision skips grid neighbours within 2);
    # self_d <= 0 turns self-collision off. acc: per-particle acceleration on top of gravity (n, 3).
    n = x.shape[0]
    # pose of every box at the start and end of this substep (linear in position and in the matrix:
    # a pad turns a few degrees per tick at most)
    nb_ = bc0.shape[0]
    cs = np.empty((nb_, 3))
    ce = np.empty((nb_, 3))
    Rs = np.empty((nb_, 3, 3))
    Re = np.empty((nb_, 3, 3))
    for b in range(nb_):
        for k in range(3):
            cs[b, k] = bc0[b, k] + (bc1[b, k] - bc0[b, k]) * frac0
            ce[b, k] = bc0[b, k] + (bc1[b, k] - bc0[b, k]) * frac1
            for l in range(3):
                Rs[b, k, l] = bR0[b, k, l] + (bR1[b, k, l] - bR0[b, k, l]) * frac0
                Re[b, k, l] = bR0[b, k, l] + (bR1[b, k, l] - bR0[b, k, l]) * frac1
    damp = max(0.0, 1.0 - drag * dt)
    for i in range(n):
        x_old[i] = x[i]
        if att[i] >= 0:
            b = att_box[i]
            for k in range(3):
                x[i, k] = ce[b, k] + Re[b, k, 0] * att_l[i, 0] + Re[b, k, 1] * att_l[i, 1] + Re[b, k, 2] * att_l[i, 2]
        elif w[i] > 0:
            for k in range(3):
                v[i, k] = v[i, k] * damp + (g[k] + acc[i, k]) * dt
                x[i, k] += v[i, k] * dt
    # distance constraints, Gauss-Seidel
    idt2 = 1.0 / (dt * dt)
    for c in range(e.shape[0]):
        i, j = e[c, 0], e[c, 1]
        wi = 0.0 if att[i] >= 0 else w[i]
        wj = 0.0 if att[j] >= 0 else w[j]
        ws = wi + wj
        if ws == 0.0:
            continue
        dx0, dx1, dx2 = x[i, 0] - x[j, 0], x[i, 1] - x[j, 1], x[i, 2] - x[j, 2]
        dist = np.sqrt(dx0 * dx0 + dx1 * dx1 + dx2 * dx2)
        if dist < 1e-9:
            continue
        lam = -(dist - rest[c]) / (ws + comp[c] * idt2)
        s = lam / dist
        x[i, 0] += wi * s * dx0
        x[i, 1] += wi * s * dx1
        x[i, 2] += wi * s * dx2
        x[j, 0] -= wj * s * dx0
        x[j, 1] -= wj * s * dx1
        x[j, 2] -= wj * s * dx2
    # dihedral bending (optional; the deployed cloth has none and bends through the distance
    # constraints above): hinge = (x1, x2, x3, x4), edge x3-x4 shared, x1 and x2 opposite.
    # C = theta - h_rest, gradients from Bridson et al. 2003 (d theta / d x_i = -u_i).
    for c in range(hinge.shape[0]):
        i1, i2, i3, i4 = hinge[c, 0], hinge[c, 1], hinge[c, 2], hinge[c, 3]
        w1 = 0.0 if att[i1] >= 0 else w[i1]
        w2 = 0.0 if att[i2] >= 0 else w[i2]
        w3 = 0.0 if att[i3] >= 0 else w[i3]
        w4 = 0.0 if att[i4] >= 0 else w[i4]
        if w1 + w2 + w3 + w4 == 0.0:
            continue
        e0, e1, e2 = x[i4, 0] - x[i3, 0], x[i4, 1] - x[i3, 1], x[i4, 2] - x[i3, 2]
        L = np.sqrt(e0 * e0 + e1 * e1 + e2 * e2)
        if L < 1e-9:
            continue
        a0, a1, a2 = x[i1, 0] - x[i3, 0], x[i1, 1] - x[i3, 1], x[i1, 2] - x[i3, 2]   # x1 - x3
        b0, b1, b2 = x[i1, 0] - x[i4, 0], x[i1, 1] - x[i4, 1], x[i1, 2] - x[i4, 2]   # x1 - x4
        c0, c1, c2 = x[i2, 0] - x[i4, 0], x[i2, 1] - x[i4, 1], x[i2, 2] - x[i4, 2]   # x2 - x4
        d0, d1, d2 = x[i2, 0] - x[i3, 0], x[i2, 1] - x[i3, 1], x[i2, 2] - x[i3, 2]   # x2 - x3
        n10, n11, n12 = a1 * b2 - a2 * b1, a2 * b0 - a0 * b2, a0 * b1 - a1 * b0     # (x1-x3) x (x1-x4)
        n20, n21, n22 = c1 * d2 - c2 * d1, c2 * d0 - c0 * d2, c0 * d1 - c1 * d0     # (x2-x4) x (x2-x3)
        q1 = n10 * n10 + n11 * n11 + n12 * n12
        q2 = n20 * n20 + n21 * n21 + n22 * n22
        if q1 < 1e-24 or q2 < 1e-24:
            continue
        s1, s2 = np.sqrt(q1), np.sqrt(q2)
        cr0 = n11 * n22 - n12 * n21
        cr1 = n12 * n20 - n10 * n22
        cr2 = n10 * n21 - n11 * n20
        th = np.arctan2((cr0 * e0 + cr1 * e1 + cr2 * e2) / (s1 * s2 * L),
                        (n10 * n20 + n11 * n21 + n12 * n22) / (s1 * s2))
        C = th - h_rest[c]
        # u_i (theta's gradient is -u_i)
        f1x, f1y, f1z = n10 / q1, n11 / q1, n12 / q1
        f2x, f2y, f2z = n20 / q2, n21 / q2, n22 / q2
        u10, u11, u12 = L * f1x, L * f1y, L * f1z
        u20, u21, u22 = L * f2x, L * f2y, L * f2z
        p1 = (b0 * e0 + b1 * e1 + b2 * e2) / L
        p2 = (c0 * e0 + c1 * e1 + c2 * e2) / L
        p3 = (a0 * e0 + a1 * e1 + a2 * e2) / L
        p4 = (d0 * e0 + d1 * e1 + d2 * e2) / L
        u30, u31, u32 = p1 * f1x + p2 * f2x, p1 * f1y + p2 * f2y, p1 * f1z + p2 * f2z
        u40, u41, u42 = -p3 * f1x - p4 * f2x, -p3 * f1y - p4 * f2y, -p3 * f1z - p4 * f2z
        den = (w1 * (u10 * u10 + u11 * u11 + u12 * u12) + w2 * (u20 * u20 + u21 * u21 + u22 * u22)
               + w3 * (u30 * u30 + u31 * u31 + u32 * u32) + w4 * (u40 * u40 + u41 * u41 + u42 * u42)
               + h_comp[c] * idt2)
        if den < 1e-24:
            continue
        lam = -C / den          # dx_i = lam w_i grad_i = -lam w_i u_i
        x[i1, 0] -= lam * w1 * u10
        x[i1, 1] -= lam * w1 * u11
        x[i1, 2] -= lam * w1 * u12
        x[i2, 0] -= lam * w2 * u20
        x[i2, 1] -= lam * w2 * u21
        x[i2, 2] -= lam * w2 * u22
        x[i3, 0] -= lam * w3 * u30
        x[i3, 1] -= lam * w3 * u31
        x[i3, 2] -= lam * w3 * u32
        x[i4, 0] -= lam * w4 * u40
        x[i4, 1] -= lam * w4 * u41
        x[i4, 2] -= lam * w4 * u42
    # robust self-collision (vertex-triangle + edge-edge, side-tracked) when given triangles;
    # otherwise the deployed particle-particle pass below
    # sc_xref: the state at the last robust pass (collision-free); sides are read from it, so the
    # pass may run every few substeps (sc_run) as long as nothing travels sc_thick in between.
    if sc_tris.shape[0] > 0:
        if sc_run:
            _self_robust(x, sc_xref, w, att, sc_tris, sc_edges, sc_vptr, sc_vedge, gi, gj, sc_thick, sc_mu,
                         1.0 / sc_cell, cell_head, cell_next, sc_flags)
            for i in range(n):
                for k in range(3):
                    sc_xref[i, k] = x[i, k]
        self_d = 0.0
    # self-collision: spatial hash, cell = self_d
    T = cell_head.shape[0] if self_d > 0 else 0
    for t in range(T):
        cell_head[t] = -1
    inv = 1.0 / self_d if self_d > 0 else 0.0
    for i in range(n if T > 0 else 0):
        h = (int(np.floor(x[i, 0] * inv)) * 73856093 ^ int(np.floor(x[i, 1] * inv)) * 19349663
             ^ int(np.floor(x[i, 2] * inv)) * 83492791) % T
        if h < 0:
            h += T
        cell_next[i] = cell_head[h]
        cell_head[h] = i
    d2 = self_d * self_d
    for i in range(n if T > 0 else 0):
        ix, iy, iz = int(np.floor(x[i, 0] * inv)), int(np.floor(x[i, 1] * inv)), int(np.floor(x[i, 2] * inv))
        ri, ci = gi[i], gj[i]
        for ox in range(-1, 2):
            for oy in range(-1, 2):
                for oz in range(-1, 2):
                    h = ((ix + ox) * 73856093 ^ (iy + oy) * 19349663 ^ (iz + oz) * 83492791) % T
                    if h < 0:
                        h += T
                    j = cell_head[h]
                    while j >= 0:
                        if j > i and (abs(gi[j] - ri) > 2 or abs(gj[j] - ci) > 2):
                            dx0, dx1, dx2 = x[i, 0] - x[j, 0], x[i, 1] - x[j, 1], x[i, 2] - x[j, 2]
                            q = dx0 * dx0 + dx1 * dx1 + dx2 * dx2
                            if q < d2 and q > 1e-14:
                                wi = 0.0 if att[i] >= 0 else w[i]
                                wj = 0.0 if att[j] >= 0 else w[j]
                                if wi + wj > 0:
                                    dist = np.sqrt(q)
                                    s = (self_d - dist) / (dist * (wi + wj))
                                    x[i, 0] += wi * s * dx0
                                    x[i, 1] += wi * s * dx1
                                    x[i, 2] += wi * s * dx2
                                    x[j, 0] -= wj * s * dx0
                                    x[j, 1] -= wj * s * dx1
                                    x[j, 2] -= wj * s * dx2
                        j = cell_next[j]
    # boxes: push out along the shallowest axis, then positional friction against the box's own motion
    # (scalar temporaries throughout: a small np.empty inside this loop is a heap allocation per test)
    brad = np.empty(nb_)
    for b in range(nb_):
        brad[b] = np.sqrt(bh[b, 0] ** 2 + bh[b, 1] ** 2 + bh[b, 2] ** 2) + radius
    for i in range(n):
        if att[i] >= 0 or w[i] == 0.0:
            continue
        for b in range(nb_):
            if bmu[b] < 0:
                continue
            px, py, pz = x[i, 0] - ce[b, 0], x[i, 1] - ce[b, 1], x[i, 2] - ce[b, 2]
            if px * px + py * py + pz * pz > brad[b] * brad[b]:
                continue
            l0 = Re[b, 0, 0] * px + Re[b, 1, 0] * py + Re[b, 2, 0] * pz
            l1 = Re[b, 0, 1] * px + Re[b, 1, 1] * py + Re[b, 2, 1] * pz
            l2 = Re[b, 0, 2] * px + Re[b, 1, 2] * py + Re[b, 2, 2] * pz
            d0 = bh[b, 0] + radius - abs(l0)
            d1 = bh[b, 1] + radius - abs(l1)
            d2_ = bh[b, 2] + radius - abs(l2)
            if d0 <= 0 or d1 <= 0 or d2_ <= 0:
                continue
            if d0 <= d1 and d0 <= d2_:
                ax, pen = 0, d0
                sgn = 1.0 if l0 >= 0 else -1.0
                l0 = (bh[b, 0] + radius) * sgn
            elif d1 <= d2_:
                ax, pen = 1, d1
                sgn = 1.0 if l1 >= 0 else -1.0
                l1 = (bh[b, 1] + radius) * sgn
            else:
                ax, pen = 2, d2_
                sgn = 1.0 if l2 >= 0 else -1.0
                l2 = (bh[b, 2] + radius) * sgn
            nx_, ny_, nz_ = Re[b, 0, ax] * sgn, Re[b, 1, ax] * sgn, Re[b, 2, ax] * sgn
            # the particle's motion this substep relative to the surface point it now sits on: that point
            # was at s0 and is now at x, so relative motion = (x - x_old) - (x - s0) = s0 - x_old
            xs0 = ce[b, 0] + Re[b, 0, 0] * l0 + Re[b, 0, 1] * l1 + Re[b, 0, 2] * l2
            xs1 = ce[b, 1] + Re[b, 1, 0] * l0 + Re[b, 1, 1] * l1 + Re[b, 1, 2] * l2
            xs2 = ce[b, 2] + Re[b, 2, 0] * l0 + Re[b, 2, 1] * l1 + Re[b, 2, 2] * l2
            r0 = cs[b, 0] + Rs[b, 0, 0] * l0 + Rs[b, 0, 1] * l1 + Rs[b, 0, 2] * l2 - x_old[i, 0]
            r1 = cs[b, 1] + Rs[b, 1, 0] * l0 + Rs[b, 1, 1] * l1 + Rs[b, 1, 2] * l2 - x_old[i, 1]
            r2 = cs[b, 2] + Rs[b, 2, 0] * l0 + Rs[b, 2, 1] * l1 + Rs[b, 2, 2] * l2 - x_old[i, 2]
            rn = r0 * nx_ + r1 * ny_ + r2 * nz_
            r0 -= rn * nx_
            r1 -= rn * ny_
            r2 -= rn * nz_
            rt = np.sqrt(r0 * r0 + r1 * r1 + r2 * r2)
            lim = bmu[b] * pen
            f = 1.0 if rt < lim else (lim / rt if rt > 0 else 0.0)
            x[i, 0] = xs0 - f * r0
            x[i, 1] = xs1 - f * r1
            x[i, 2] = xs2 - f * r2
    for i in range(n):
        for k in range(3):
            v[i, k] = (x[i, k] - x_old[i, k]) / dt


class Cloth:
    def __init__(self, centre=(0.2745, 0.0), yaw: float = 0.0, n: int = 31, side: float = SIDE, z: float = None):
        self.nx = self.ny = n
        self.side = side
        self.centre, self.yaw = centre, yaw
        self.z = RADIUS if z is None else z
        self.tris = triangles(n, n)
        self.reset()
        m = AREAL_MASS * side * side / (n * n)
        self.w = np.full(n * n, 1.0 / m)
        self.e, self.rest, self.comp = _constraints(n, n, self.x)
        self._head = np.empty(4 * n * n, np.int64)
        self._next = np.empty(n * n, np.int64)
        self._xold = np.empty_like(self.x)
        k = np.arange(n * n)
        self._gi, self._gj = (k // n).astype(np.int64), (k % n).astype(np.int64)
        self._acc = np.zeros_like(self.x)
        self._hinge = np.zeros((0, 4), np.int32)
        self._h0 = np.zeros(0)
        self._sc = (np.zeros((0, 3), np.int64), np.zeros((0, 2), np.int64), np.zeros(1, np.int64),
                    np.zeros(0, np.int64), 0.0, 0.0, 1.0, np.zeros(0, np.uint8), np.zeros((0, 3)))

    def reset(self):
        self.x = grid(self.nx, self.ny, self.side, self.centre, self.yaw, self.z)
        self.v = np.zeros_like(self.x)
        self.att = np.full(len(self.x), -1, np.int64)       # gripper index carrying each particle, or -1
        self.att_box = np.zeros(len(self.x), np.int64)      # which box's frame the carried offset is in
        self.att_l = np.zeros_like(self.x)

    def pinch(self, gripper: int, box: int, b: Box):
        """Carry every free particle inside box `b` (index `box` of this tick's colliders) with it."""
        l = (self.x - b.c) @ b.R
        inside = np.all(np.abs(l) <= b.h + RADIUS, axis=1) & (self.att < 0)
        self.att[inside] = gripper
        self.att_box[inside] = box
        self.att_l[inside] = l[inside]
        return int(inside.sum())

    def release(self, gripper: int):
        self.att[self.att == gripper] = -1

    def held(self, gripper: int) -> int:
        return int((self.att == gripper).sum())

    def step(self, dt: float, boxes0: list[Box], boxes1: list[Box], substeps: int = SUBSTEPS):
        """Advance dt with the colliders moving from boxes0 to boxes1 (same order). A box with mu < 0
        collides with nothing (a pinch frame)."""
        bc0 = np.array([b.c for b in boxes0], float)
        bR0 = np.array([b.R for b in boxes0], float)
        bc1 = np.array([b.c for b in boxes1], float)
        bR1 = np.array([b.R for b in boxes1], float)
        bh = np.array([b.h for b in boxes1], float)
        bmu = np.array([b.mu for b in boxes1], float)
        h = dt / substeps
        for k in range(substeps):
            _substep(self.x, self.v, self.w, self._xold, self.e, self.rest, self.comp, h, GRAVITY, DRAG,
                     bc0, bR0, bc1, bR1, bh, bmu, k / substeps, (k + 1) / substeps,
                     self.att, self.att_box, self.att_l, self._gi, self._gj, SELF_DIST, RADIUS, self._head, self._next,
                     self._acc, self._hinge, self._h0, self._h0, *self._sc, False)
