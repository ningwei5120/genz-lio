#!/usr/bin/env python3
"""Create a self-contained keyframe-subsampled export for BA input.

GenZ-LIO exports every frame (~10 Hz). Windowed BA over all frames is slower
than needed; a ~2 Hz view plus SE(3) interpolation in the dense rebuild keeps
the final map identical in practice.

Creates <export_dir>/ks/ with:
  ks/pcd/XXXXXX.pcd   symlinks to subsampled frames
  ks/pose.jsonl       matching poses (original idx kept, sorted)
  ks/stamps.txt       matching timestamps

usage: subsample_export.py <export_dir> [--step N]
"""
import argparse
import glob
import json
import os
import shutil


def link_or_copy(src, dst):
    try:
        os.symlink(src, dst)
        return
    except OSError:
        pass
    try:
        os.link(src, dst)
        return
    except OSError:
        pass
    shutil.copyfile(src, dst)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("export_dir")
    ap.add_argument("--step", type=int, default=5)
    args = ap.parse_args()

    src = args.export_dir
    frames = sorted(glob.glob(os.path.join(src, "frames", "*.pcd")))
    if not frames:
        raise SystemExit("no frames/*.pcd in %s" % src)
    with open(os.path.join(src, "pose.jsonl")) as f:
        poses = [json.loads(line) for line in f if line.strip()]
    poses.sort(key=lambda e: int(e["idx"]))

    stamps = None
    stamps_path = os.path.join(src, "frames_stamps.txt")
    if os.path.exists(stamps_path):
        with open(stamps_path) as f:
            stamps = [float(line) for line in f if line.strip()]

    n = min(len(frames), len(poses))
    out_dir = os.path.join(src, "ks")
    pcd_dir = os.path.join(out_dir, "pcd")
    os.makedirs(pcd_dir, exist_ok=True)
    for old in glob.glob(os.path.join(pcd_dir, "*.pcd")):
        os.remove(old)

    kept = 0
    with open(os.path.join(out_dir, "pose.jsonl"), "w") as fp, \
         open(os.path.join(out_dir, "stamps.txt"), "w") as fs:
        for i in range(0, n, args.step):
            fp.write(json.dumps(poses[i]) + "\n")
            stamp = stamps[i] if (stamps is not None and i < len(stamps)) else float(i)
            fs.write("%.9f\n" % stamp)
            link_or_copy(os.path.abspath(frames[i]),
                         os.path.join(pcd_dir, "%06d.pcd" % kept))
            kept += 1
    print("kept %d/%d frames -> %s" % (kept, n, out_dir))


if __name__ == "__main__":
    main()
