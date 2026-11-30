import numpy as np, time, sys, json
from scipy.spatial import cKDTree
import nrmlib as L

g = np.load("gt.npz")
xyz, lab, Ng, edge, S = g["xyz"], g["lab"], g["Ng"], g["edge"], g["S"]
M = lab >= 0
BINS = [(0, 0.01), (0.01, 0.02), (0.02, 0.03), (0.03, 0.05), (0.05, 0.1), (0.1, 9)]
tree = cKDTree(xyz)
_cache = {}


def pca(k):
    if k not in _cache:
        t = time.time(); _cache[k] = L.pca_normals(xyz, k, tree) + (time.time() - t,)
    return _cache[k]


def metrics(N, name, t):
    a = np.degrees(np.arccos(np.clip(np.abs((N[M] * Ng[M]).sum(1)), 0, 1)))
    wrong = ((N[M] * Ng[M]).sum(1) < 0)
    e = edge[M]
    r = {"name": name, "time_s": round(t, 1), "med": round(float(np.median(a)), 2),
         "p95": round(float(np.percentile(a, 95)), 2), "p99": round(float(np.percentile(a, 99)), 2),
         "gt10%": round(100 * float((a > 10).mean()), 3), "wrong_sign%": round(100 * float(wrong.mean()), 3)}
    for lo, hi in BINS:
        b = (e >= lo) & (e < hi)
        r[f"e{int(lo*100)}-{int(hi*100) if hi<9 else 'inf'}cm_med|>10%|wrong%"] = (
            round(float(np.median(a[b])), 1), round(100 * float((a[b] > 10).mean()), 1),
            round(100 * float(wrong[b].mean()), 2))
    return r


def run(variant):
    k = variant.get("k", 30)
    N0, curv, sig, nb, tp = pca(k)
    t = time.time()
    N = N0.copy()
    rob = variant.get("robust")
    if rob:
        sel = L.suspects(curv, nb, variant.get("curv", 0.02), variant.get("dilate", 10))
        if rob == "irls_pcpipe":
            N = L.irls_pcpipe(xyz, nb, N0, sel, 4, 2.5)
        elif rob == "irls_fixed":
            N = L.irls_fixed(xyz, nb, N0, sel, 4, 2.5, variant.get("min_scale", 0.0005))
        elif rob == "shifted":
            N = L.shifted_normals(xyz, nb, N0, curv, sig, sel, variant.get("tol_mult", 3.0),
                                  variant.get("tol_min", 0.002))
        elif rob == "shifted_wide":
            N = L.shifted_normals_wide(xyz, tree, N0, curv, sig, sel, variant.get("cand_k", 60),
                                       variant.get("tol_mult", 3.0), variant.get("tol_min", 0.002))
        elif rob == "shifted+irls":
            N = L.shifted_normals(xyz, nb, N0, curv, sig, sel, variant.get("tol_mult", 3.0),
                                  variant.get("tol_min", 0.002))
            N = L.irls_fixed(xyz, nb, N, sel, 3, 2.5, variant.get("min_scale", 0.0005))
        variant["n_suspect%"] = round(100 * len(sel) / len(xyz), 2)
    N, cosv = L.orient_to_sensor(xyz, N, S)
    if variant.get("grazing"):
        N, nfl = L.fix_grazing(xyz, N, cosv, nb, variant["grazing"])
        variant["grazing_flips"] = nfl
    if variant.get("consensus"):
        kc = variant.get("cons_k")
        nbc = nb if kc is None else L.knn(tree, xyz, kc)
        N, nfl = L.sign_consensus(xyz, N, cosv, nbc, coplanar=variant.get("cons_cop", 0.003),
                                  iters=variant.get("cons_iters", 2))
        variant["consensus_flips"] = nfl
    if variant.get("sharpen"):
        N = L.bilateral(xyz, N, tree=tree)
        N = L.majority(xyz, N, tree=tree)
    return metrics(N, json.dumps(variant), tp + time.time() - t)


if __name__ == "__main__":
    variants = json.loads(sys.argv[1])
    for v in variants:
        r = run(v)
        print(json.dumps(r), flush=True)
