#!/usr/bin/env python3
"""Map quality metrics for dense point cloud maps.

MME (mean map entropy): average differential entropy of each sample's local
neighborhood (kNN covariance, 3D Gaussian). Lower = sharper / more consistent.
Plane thickness: for planar samples (lambda0 < 0.1 * lambda1), the mean RMS
spread along the local surface normal, in cm. Lower = thinner "double walls".
Planar ratio: fraction of planar samples, for reference.

usage: eval_map.py [--voxel 0.1] [--samples 30000] [--k 10] MAP1 [MAP2 ...]
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
from scipy.spatial import cKDTree

from rebuild_dense_map import read_pcd


def load(path):
    if path.lower().endswith(".ply"):
        from convert_map_format import read_ply
        return read_ply(path)
    return read_pcd(path)


def evaluate(xyz, k, samples, seed, max_input, voxel=0.0):
    n = len(xyz)
    rs = np.random.RandomState(seed)
    if voxel > 0.0 and n > 0:
        keys = np.floor(xyz / voxel).astype(np.int64)
        _, keep = np.unique(keys, axis=0, return_index=True)
        xyz = xyz[keep]
        n = len(xyz)
    if n > max_input:
        xyz = xyz[rs.choice(n, max_input, replace=False)]
        n = len(xyz)
    tree = cKDTree(xyz)
    idx = np.arange(n) if n <= samples else rs.choice(n, samples, replace=False)
    _, nn = tree.query(xyz[idx], k=k)

    ent = np.empty(len(idx))
    thick = []
    planar = 0
    for m, row in enumerate(nn):
        P = xyz[row]
        mu = P.mean(axis=0)
        D = P - mu
        C = (D.T @ D) / len(P)
        w = np.linalg.eigvalsh(C)
        w = np.clip(w, 1e-12, None)
        ent[m] = 0.5 * np.log((2.0 * np.pi * np.e) ** 3 * np.prod(w))
        if w[1] > 0 and w[0] < 0.1 * w[1]:
            planar += 1
            thick.append(np.sqrt(w[0]))
    return {
        "points": n,
        "mme": float(np.mean(ent)),
        "thickness_cm": float(np.mean(thick)) * 100.0 if thick else float("nan"),
        "planar": planar / max(1, len(idx)),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("maps", nargs="+")
    ap.add_argument("--samples", type=int, default=30000)
    ap.add_argument("--k", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-input", type=int, default=500000)
    ap.add_argument("--voxel", type=float, default=0.2,
                    help="downsample all maps to this voxel first (fair comparison)")
    args = ap.parse_args()

    print("%-48s %10s %10s %12s %8s" % ("map", "points", "MME", "thick[cm]", "planar"))
    for path in args.maps:
        xyz, _ = load(path)
        r = evaluate(xyz, args.k, args.samples, args.seed, args.max_input, args.voxel)
        print("%-48s %10d %10.3f %12.2f %8.2f" % (
            os.path.basename(path), r["points"], r["mme"], r["thickness_cm"], r["planar"]))


if __name__ == "__main__":
    main()
