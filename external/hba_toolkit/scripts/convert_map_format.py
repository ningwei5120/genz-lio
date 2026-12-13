#!/usr/bin/env python3
"""Convert dense map files between the formats written by this project.

CloudCompare builds without the PCL plugin cannot read binary PCD, so the
deliverable maps are also provided as binary PLY (CloudCompare native).

usage: convert_map_format.py <input.pcd|.ply> <output.ply|.pcd>
       convert_map_format.py --dir <export>/hba          # converts every map in place
"""
import argparse
import glob
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from rebuild_dense_map import read_pcd, write_map  # noqa: E402


def read_ply(path):
    import numpy as np
    with open(path, "rb") as f:
        n = 0
        fmt_binary = False
        while True:
            line = f.readline()
            if not line:
                raise ValueError("bad ply: %s" % path)
            parts = line.decode("ascii", "replace").strip().split()
            if not parts:
                continue
            if parts[0] == "format" and parts[1].startswith("binary"):
                fmt_binary = True
            if parts[0] == "element" and parts[1] == "vertex":
                n = int(parts[2])
            if parts[0] == "end_header":
                break
        if not fmt_binary:
            raise ValueError("only binary PLY supported: %s" % path)
        arr = np.frombuffer(f.read(n * 16), dtype=[("x", "<f4"), ("y", "<f4"),
                                                   ("z", "<f4"), ("intensity", "<f4")])
    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float64)
    return xyz, arr["intensity"].astype("float32")


def convert(src, dst):
    if src.lower().endswith(".ply"):
        xyz, inten = read_ply(src)
    else:
        xyz, inten = read_pcd(src)
    write_map(dst, xyz, inten)
    print("%s -> %s (%d points)" % (src, dst, len(xyz)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("args", nargs="*", help="input output")
    ap.add_argument("--dir", default=None, help="convert every *.pcd in dir to *.ply")
    opts = ap.parse_args()
    if opts.dir:
        for p in sorted(glob.glob(os.path.join(opts.dir, "*.pcd"))):
            convert(p, p[:-4] + ".ply")
        return
    if len(opts.args) != 2:
        ap.error("expected: input output, or --dir DIR")
    convert(opts.args[0], opts.args[1])


if __name__ == "__main__":
    main()
