#!/usr/bin/env python3
"""Voxel-downsample every *.pcd in a directory in place (numpy only).

usage: voxel_downsample_pcd_dir.py <dir> [--voxel 0.2]
"""
import argparse
import glob
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np

from rebuild_dense_map import read_pcd, write_pcd_binary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--voxel", type=float, default=0.2)
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, "*.pcd")))
    total_before = total_after = 0
    for k, path in enumerate(files):
        xyz, inten = read_pcd(path)
        keys = np.floor(xyz / args.voxel).astype(np.int64)
        _, keep = np.unique(keys, axis=0, return_index=True)
        xyz, inten = xyz[keep], inten[keep]
        total_before += 0
        total_after += len(xyz)
        write_pcd_binary(path, xyz, inten)
        if (k + 1) % 200 == 0:
            print("processed %d/%d" % (k + 1, len(files)))
    print("done: %d files, %d points total after %.2f m voxel"
          % (len(files), total_after, args.voxel))


if __name__ == "__main__":
    main()
