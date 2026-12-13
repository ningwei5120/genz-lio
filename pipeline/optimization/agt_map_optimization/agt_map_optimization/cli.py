"""CLI entry for the offline map optimization pipeline."""
from __future__ import annotations

import argparse
import json
import sys

from .pipeline import DEFAULT_TOOLKIT, StageError, optimize
from .pose_io import PackageError


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog='agt_map_optimization',
        description='map_package -> export -> loops -> PGO -> BA -> dense rebuild -> eval')
    sub = parser.add_subparsers(dest='command', required=True)
    run = sub.add_parser('run', help='optimize a verified source map package')
    run.add_argument('--package', required=True, help='map_package directory (patches/ + poses)')
    run.add_argument('--out', default=None, help='bundle directory (default: <package>/optimization)')
    run.add_argument('--toolkit', default=str(DEFAULT_TOOLKIT),
                     help='external HBA toolkit root (default: $AGT_HBA_TOOLKIT or ~/aicode/HBA)')
    run.add_argument('--voxel', type=float, default=0.1, help='dense rebuild voxel size [m]')
    run.add_argument('--eval-voxel', type=float, default=0.2, help='evaluation resample voxel [m]')
    run.add_argument('--ascii', action='store_true',
                     help='also export *_ascii.ply (CloudCompare fallback for old builds)')
    run.add_argument('--skip-loops', action='store_true',
                     help='skip loop re-detection (PGO runs with zero loop edges)')
    run.add_argument('--force', action='store_true', help='overwrite a non-empty bundle')
    args = parser.parse_args(argv)

    try:
        summary = optimize(
            package=args.package, out=args.out, toolkit=args.toolkit,
            voxel=args.voxel, eval_voxel=args.eval_voxel,
            ascii_export=args.ascii, skip_loops=args.skip_loops, force=args.force)
    except (StageError, PackageError) as exc:
        print(f'[agt_map_optimization] FAILED: {exc}', file=sys.stderr)
        return 2
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
