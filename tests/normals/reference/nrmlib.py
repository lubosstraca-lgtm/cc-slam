"""Reference implementation of per-point normal estimation + trajectory orientation.

Everything here is meant to be ported 1:1 to the CloudCompare plugin (C++), so it avoids
anything that has no cheap C++ counterpart (no Open3D, no sklearn): kNN + 3x3 eigen only.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

CHUNK = 200_000


# ----------------------------------------------------------------------------- helpers
def _cov_eig(nbr):
    """nbr: (m,k,3) -> eigenvalues (m,3) ascending, eigenvectors (m,3,3), centroid (m,3)."""
    c = nbr.mean(axis=1)
    d = nbr - c[:, None, :]
    cov = np.einsum("mki,mkj->mij", d, d) / nbr.shape[1]
    w, v = np.linalg.eigh(cov)
    return w, v, c


def knn(tree, q, k):
    _, idx = tree.query(q, k=k, workers=-1)
    return idx


# ----------------------------------------------------------------------------- phase 1: PCA
def pca_normals(xyz, k, tree=None):
    """Plain PCA on k nearest neighbours. Returns N (n,3), curvature (n,), sigma (n,) and the
    neighbour index array (n,k) so later phases can reuse it (in C++ the octree query is the
    expensive part, so the plugin will also keep / recompute it per cell)."""
    tree = tree or cKDTree(xyz)
    n = len(xyz)
    N = np.empty((n, 3)); curv = np.empty(n); sig = np.empty(n)
    nbr_idx = np.empty((n, k), np.int32)
    for i in range(0, n, CHUNK):
        idx = knn(tree, xyz[i:i + CHUNK], k)
        w, v, _ = _cov_eig(xyz[idx])
        N[i:i + CHUNK] = v[:, :, 0]
        s = np.maximum(w.sum(1), 1e-30)
        curv[i:i + CHUNK] = np.maximum(w[:, 0], 0) / s
        sig[i:i + CHUNK] = np.sqrt(np.maximum(w[:, 0], 0))
        nbr_idx[i:i + CHUNK] = idx
    return N, curv, sig, nbr_idx


# ----------------------------------------------------------------------------- phase 2a: IRLS (pcpipe, as-is)
def irls_pcpipe(xyz, nbr_idx, N0, sel, iters=4, c=2.5):
    """Verbatim port of pcpipe's `_irls_refit` (residuals from the UNWEIGHTED centroid, not
    median-centred, no zero-weight guard) -- kept only to measure the bug."""
    N = N0.copy()
    for i in range(0, len(sel), CHUNK):
        s = sel[i:i + CHUNK]
        nbr = xyz[nbr_idx[s]]
        centered = nbr - nbr.mean(axis=1, keepdims=True)
        Ni = N0[s]
        for _ in range(iters):
            resid = (centered * Ni[:, None, :]).sum(2)
            med = np.median(resid, 1, keepdims=True)
            mad = np.maximum(np.median(np.abs(resid - med), 1, keepdims=True), 1e-9)
            u = resid / (c * 1.4826 * mad)
            w = np.where(np.abs(u) < 1, (1 - u ** 2) ** 2, 0.0)
            wsum = np.maximum(w.sum(1, keepdims=True), 1e-9)
            wc = (nbr * w[..., None]).sum(1, keepdims=True) / wsum[..., None]
            wd = nbr - wc
            wcov = np.einsum("mki,mk,mkj->mij", wd, w, wd) / wsum[..., None]
            _, ev = np.linalg.eigh(wcov)
            Ni = ev[:, :, 0]
        N[s] = Ni
    return N


# ----------------------------------------------------------------------------- phase 2b: IRLS (fixed)
def irls_fixed(xyz, nbr_idx, N0, sel, iters=4, c=2.5, min_scale=0.0):
    """Tukey-biweight IRLS, fixed: residuals measured from the CURRENT weighted plane
    (centroid + normal of the previous iteration), MAD-scaled around the median, floor on the
    scale (`min_scale`, metres -- e.g. the scanner's own noise) so a near-perfect plane can't
    reject everything, and a point whose weights all collapse keeps its previous normal."""
    N = N0.copy()
    for i in range(0, len(sel), CHUNK):
        s = sel[i:i + CHUNK]
        nbr = xyz[nbr_idx[s]]
        Ni = N0[s].copy()
        ci = nbr.mean(axis=1)
        for _ in range(iters):
            resid = ((nbr - ci[:, None, :]) * Ni[:, None, :]).sum(2)
            med = np.median(resid, 1, keepdims=True)
            mad = np.median(np.abs(resid - med), 1, keepdims=True)
            scale = np.maximum(c * 1.4826 * mad, max(min_scale, 1e-9))
            u = (resid - med) / scale
            w = np.where(np.abs(u) < 1, (1 - u ** 2) ** 2, 0.0)
            wsum = w.sum(1)
            ok = wsum > 3.0                                   # need a few real supporters
            wn = w / np.maximum(wsum, 1e-12)[:, None]
            wc = (nbr * wn[..., None]).sum(1)
            wd = nbr - wc[:, None, :]
            wcov = np.einsum("mki,mk,mkj->mij", wd, wn, wd)
            _, ev = np.linalg.eigh(wcov)
            newN = ev[:, :, 0]
            Ni[ok] = newN[ok]
            ci[ok] = wc[ok]
        N[s] = Ni
    return N


# ----------------------------------------------------------------------------- phase 2c: shifted neighbourhood
def shifted_normals_wide(xyz, tree, N0, curv, sig, sel, cand_k, tol_mult=3.0, tol_min=0.002):
    """Same as `shifted_normals`, but candidates are the `cand_k` nearest points of each suspect
    (a wider pool than the PCA neighbourhood itself)."""
    N = N0.copy()
    for i in range(0, len(sel), 100_000):
        s = sel[i:i + 100_000]
        cand = knn(tree, xyz[s], cand_k)
        nq = N0[cand]
        dist = np.abs(((xyz[s][:, None, :] - xyz[cand]) * nq).sum(2))
        tol = np.maximum(tol_min, tol_mult * sig[cand])
        cv = np.where(dist <= tol, curv[cand], np.inf)
        best = cv.argmin(1)
        has = np.isfinite(cv[np.arange(len(s)), best])
        pick = cand[np.arange(len(s)), best]
        N[s[has]] = N0[pick[has]]
    return N


def shifted_normals(xyz, nbr_idx, N0, curv, sig, sel, tol_mult=3.0, tol_min=0.002, n_cand=None):
    """For each suspect point p: among its neighbours q (incl. itself), take the one whose OWN
    (phase-1) neighbourhood is flattest (lowest curvature) AND whose plane passes through p
    (|n_q . (p - q)| <= max(tol_min, tol_mult*sigma_q)). Copy that neighbour's normal. A point
    near an edge thereby inherits the normal of a neighbourhood lying fully on ITS OWN side of
    the edge -> a sharp edge, without any iterative fitting. Neighbourhood centroid would be the
    exact plane anchor; using q itself is a close, cheaper proxy (q lies on its own plane)."""
    N = N0.copy()
    for i in range(0, len(sel), CHUNK):
        s = sel[i:i + CHUNK]
        cand = nbr_idx[s] if n_cand is None else nbr_idx[s, :n_cand]      # (m,k)
        nq = N0[cand]                                                   # (m,k,3)
        dist = np.abs(((xyz[s][:, None, :] - xyz[cand]) * nq).sum(2))  # (m,k)
        tol = np.maximum(tol_min, tol_mult * sig[cand])
        cv = np.where(dist <= tol, curv[cand], np.inf)
        best = cv.argmin(1)
        has = np.isfinite(cv[np.arange(len(s)), best])
        pick = cand[np.arange(len(s)), best]
        N[s[has]] = N0[pick[has]]
    return N


def suspects(curv, nbr_idx, thresh, dilate_k):
    sus = curv > thresh
    if dilate_k > 0 and sus.any():
        d = np.zeros(len(curv), bool)
        d[nbr_idx[sus, :dilate_k].ravel()] = True
        sus |= d
    return np.where(sus)[0]


# ----------------------------------------------------------------------------- pcpipe sharpen (as-is)
def bilateral(xyz, N, k=25, sigma_spatial=0.10, sigma_normal_deg=10.0, iters=2, tree=None):
    tree = tree or cKDTree(xyz)
    out = N.copy()
    ang = 1 - np.cos(np.radians(sigma_normal_deg))
    dist, idx = tree.query(xyz, k=k, workers=-1)
    ws = np.exp(-(dist ** 2) / (2 * sigma_spatial ** 2))
    for _ in range(iters):
        nb = out[idx]
        cs = np.einsum("ni,nki->nk", out, nb)
        w = ws * np.exp(-((1 - cs) ** 2) / (2 * ang ** 2))
        v = (nb * w[..., None]).sum(1)
        nr = np.linalg.norm(v, axis=1, keepdims=True); nr[nr < 1e-9] = 1
        out = v / nr
    return out


def majority(xyz, N, k=25, sigma_spatial=0.10, agree_deg=15.0, tree=None, chunk=50_000):
    tree = tree or cKDTree(xyz)
    out = N.copy(); thr = np.cos(np.radians(agree_deg))
    for i in range(0, len(xyz), chunk):
        dist, idx = tree.query(xyz[i:i + chunk], k=k, workers=-1)
        nb = N[idx]; ws = np.exp(-(dist ** 2) / (2 * sigma_spatial ** 2))
        ag = np.einsum("mki,mji->mkj", nb, nb) > thr
        sup = (ag * ws[:, None, :]).sum(2); best = sup.argmax(1); r = np.arange(len(idx))
        wa = ag[r, best]
        cn = (nb * (wa * ws)[..., None]).sum(1); nr = np.linalg.norm(cn, axis=1, keepdims=True); nr[nr < 1e-9] = 1; cn /= nr
        selfag = (N[i:i + chunk] * cn).sum(1) > thr
        out[i:i + chunk] = np.where(selfag[:, None], N[i:i + chunk], cn)
    return out


# ----------------------------------------------------------------------------- orientation
def load_traj(path):
    import laspy
    t = laspy.read(str(path))
    tt = np.asarray(t.gps_time, np.float64)
    T = np.column_stack([t.x, t.y, t.z]).astype(np.float64)
    o = np.argsort(tt)
    return tt[o], T[o]


def validate_time_base(gt, tt, sensor=None, xyz=None, max_range=120.0):
    """Returns a dict of checks; `ok` = point times overlap the trajectory and the implied
    point-sensor distances are physically plausible."""
    inside = float(((gt >= tt[0]) & (gt <= tt[-1])).mean())
    rep = {"inside_frac": inside, "pt_span": float(gt.max() - gt.min()), "traj_span": float(tt[-1] - tt[0]),
           "traj_dt_median": float(np.median(np.diff(tt)))}
    if sensor is not None:
        r = np.linalg.norm(sensor - xyz, axis=1)
        rep.update(range_p50=float(np.median(r)), range_p99=float(np.percentile(r, 99)),
                   range_max=float(r.max()))
        rep["ok"] = inside > 0.99 and rep["range_p99"] < max_range
    else:
        rep["ok"] = inside > 0.99
    return rep


def sensor_positions(gt, tt, T):
    return np.column_stack([np.interp(gt, tt, T[:, c]) for c in range(3)])


def orient_to_sensor(xyz, N, sensor):
    """Flip toward the scanner position at capture time. Returns (N, cos) with cos = n.ray_unit
    after flipping (>=0); small cos = grazing view, sign less trustworthy."""
    ray = sensor - xyz
    ray /= np.maximum(np.linalg.norm(ray, axis=1, keepdims=True), 1e-9)
    d = (N * ray).sum(1)
    N = N.copy(); N[d < 0] *= -1
    return N, np.abs(d)


def sign_consensus(xyz, N, cosv, nbr_idx, ang_deg=30.0, coplanar=0.003, iters=2, margin=0.0):
    """Sign clean-up after sensor orientation. Every point re-checks its sign against a vote of
    its COPLANAR neighbours (same direction within `ang_deg`, |n_i.(p_j-p_i)| < `coplanar`, so
    the opposite face of a thin element never votes), each vote weighted by that neighbour's own
    view confidence |cos(n, ray)|. Own view counts as one vote of weight |cos_i|. Flip when the
    weighted vote is negative. Fixes isolated outliers: mixed pixels at edges, grazing views."""
    N = N.copy()
    cos_a = np.cos(np.radians(ang_deg))
    total = 0
    for _ in range(iters):
        flips = np.zeros(len(N), bool)
        for i in range(0, len(N), CHUNK):
            ix = nbr_idx[i:i + CHUNK, 1:]
            ni = N[i:i + CHUNK]
            nb = N[ix]
            dots = np.einsum("mi,mki->mk", ni, nb)
            cop = np.abs(((xyz[ix] - xyz[i:i + CHUNK][:, None, :]) * ni[:, None, :]).sum(2)) < coplanar
            w = cosv[ix] * (np.abs(dots) > cos_a) * cop
            vote = (np.sign(dots) * w).sum(1) + cosv[i:i + CHUNK]
            flips[i:i + CHUNK] = vote < -margin
        N[flips] *= -1
        total += int(flips.sum())
        if not flips.any():
            break
    return N, total


def transfer_coplanar(work_xyz, work_N, work_curv, full_xyz, k=8, chunk=500_000):
    """Give every point of the full-resolution cloud the normal of the working-cloud point whose
    plane fits it best (min |n_w.(p - w)|, ties -> flatter neighbourhood). Edge-preserving: a
    full-res point next to a corner takes the normal of the side it actually lies on, not of the
    nearest working point (which may sit on the other side)."""
    tree = cKDTree(work_xyz)
    out = np.empty((len(full_xyz), 3))
    src = np.empty(len(full_xyz), np.int64)
    for i in range(0, len(full_xyz), chunk):
        p = full_xyz[i:i + chunk]
        d, ix = tree.query(p, k=k, workers=-1)
        pd = np.abs(((p[:, None, :] - work_xyz[ix]) * work_N[ix]).sum(2))
        score = pd + 1e-4 * work_curv[ix] + 1e-3 * d          # plane distance first, then flatness, then proximity
        b = score.argmin(1)
        pick = ix[np.arange(len(p)), b]
        out[i:i + chunk] = work_N[pick]; src[i:i + chunk] = pick
    return out, src


def fix_grazing(xyz, N, cosv, nbr_idx, cos_min=0.1, k=None, iters=3):
    """Points seen at grazing incidence (|n.ray| < cos_min) get their SIGN from a weighted vote
    of confident neighbours whose normal agrees in direction (|n_i.n_j| > cos 30deg).
    Direction is untouched -- only the sign is decided."""
    N = N.copy()
    conf = cosv >= cos_min
    weak = np.where(~conf)[0]
    if len(weak) == 0:
        return N, 0
    idx = nbr_idx[weak] if k is None else nbr_idx[weak, :k]
    changed_total = 0
    w_conf = conf.astype(float) * np.clip(cosv, 0, 1)
    for _ in range(iters):
        nb = N[idx]
        dots = np.einsum("mi,mki->mk", N[weak], nb)
        same_dir = np.abs(dots) > np.cos(np.radians(30))
        w = w_conf[idx] * same_dir
        vote = (np.sign(dots) * w).sum(1)
        flip = vote < 0
        N[weak[flip]] *= -1
        changed_total += int(flip.sum())
        if not flip.any():
            break
    return N, changed_total
