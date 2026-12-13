#!/usr/bin/env python3
"""Convert a mapmake verified source map package into the HBA export layout.

Input package (written by mapmake agt_mapping_exporter / ArtifactWriter):
  patches/*.pcd        per-keyframe point-cloud patch
  poses.txt            one line per patch: <patch> tx ty tz qw qx qy qz
  poses_timed.txt      one line per patch: <patch> <sec>.<nsec> tx ty tz qw qx qy qz
  map.pcd              raw fused map (baseline)

Output (HBA export layout):
  <out>/pcd/XXXXXX.pcd    patch clouds renamed in pose-line order
  <out>/pose.jsonl        {"idx":..,"tx":..,...,"qz":..}
  <out>/stamps.txt        timestamps (falls back to line index if timed file absent)

usage: mapmake_package_to_hba.py <package> [--out DIR] [--copy]
"""
import argparse
import json
import os
import shutil


def parse_poses(path, timed):
    poses = []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if not parts:
                continue
            name = parts[0]
            if not name.endswith(".pcd"):
                name += ".pcd"
            if timed:
                if len(parts) != 9:
                    raise ValueError("bad timed pose line: %r" % line)
                stamp = float(parts[1])
                values = [float(v) for v in parts[2:]]
            else:
                if len(parts) != 8:
                    raise ValueError("bad pose line: %r" % line)
                stamp = None
                values = [float(v) for v in parts[1:]]
            tx, ty, tz, qw, qx, qy, qz = values
            poses.append((name, stamp, (tx, ty, tz, qw, qx, qy, qz)))
    return poses


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("package")
    ap.add_argument("--out", default=None)
    ap.add_argument("--copy", action="store_true", help="copy patches instead of hardlink")
    args = ap.parse_args()

    src = args.package
    out = args.out or os.path.join(src, "hba")
    pcd_dir = os.path.join(out, "pcd")
    os.makedirs(pcd_dir, exist_ok=True)
    for old in os.listdir(pcd_dir):
        os.remove(os.path.join(pcd_dir, old))

    patch_dir = os.path.join(src, "patches")
    timed = os.path.join(src, "poses_timed.txt")
    plain = os.path.join(src, "poses.txt")
    if os.path.exists(timed):
        poses = parse_poses(timed, timed=True)
    elif os.path.exists(plain):
        poses = parse_poses(plain, timed=False)
    else:
        raise SystemExit("no poses.txt / poses_timed.txt in %s" % src)

    with open(os.path.join(out, "pose.jsonl"), "w") as fp, \
         open(os.path.join(out, "stamps.txt"), "w") as fs:
        for idx, (name, stamp, values) in enumerate(poses):
            source = os.path.join(patch_dir, name)
            if not os.path.isfile(source):
                raise SystemExit("missing patch %s" % source)
            target = os.path.join(pcd_dir, "%06d.pcd" % idx)
            if args.copy:
                shutil.copyfile(source, target)
            else:
                try:
                    os.link(source, target)
                except OSError:
                    shutil.copyfile(source, target)
            tx, ty, tz, qw, qx, qy, qz = values
            fp.write(json.dumps({"idx": idx, "tx": tx, "ty": ty, "tz": tz,
                                 "qw": qw, "qx": qx, "qy": qy, "qz": qz}) + "\n")
            fs.write("%.9f\n" % (stamp if stamp is not None else float(idx)))
    print("converted %d patches -> %s" % (len(poses), out))


if __name__ == "__main__":
    main()
