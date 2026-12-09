#!/usr/bin/env python3
"""Create a map.yaml next to an orphan map image.

Useful when a SLAM session left only ``map.pgm`` behind.  The origin must
match the world pose where mapping started; if you are unsure, re-save the
map instead::

    ros2 run nav2_map_server map_saver_cli -f $HOME/map

Examples
--------
    python3 tools/fix_map_yaml.py --image ~/map.pgm --resolution 0.05 \
        --origin -10 -10
"""

from __future__ import annotations

import argparse
from pathlib import Path

import yaml


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', required=True, help='.pgm/.png map image')
    parser.add_argument('--output', default='', help='output YAML path')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--origin', nargs=3, type=float,
                        default=[-10.0, -10.0, 0.0],
                        metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--occupied-thresh', type=float, default=0.65)
    parser.add_argument('--free-thresh', type=float, default=0.196)
    parser.add_argument('--negate', type=int, default=0, choices=(0, 1))
    args = parser.parse_args()

    image = Path(args.image).expanduser().resolve()
    if not image.exists():
        parser.error(f'image not found: {image}')

    output = Path(args.output).expanduser() if args.output else \
        image.with_suffix('.yaml')
    metadata = {
        'image': image.name,
        'resolution': args.resolution,
        'origin': [float(v) for v in args.origin],
        'negate': args.negate,
        'occupied_thresh': args.occupied_thresh,
        'free_thresh': args.free_thresh,
    }
    with output.open('w') as stream:
        yaml.safe_dump(metadata, stream, sort_keys=False)
    print(f'wrote {output}')
    print('Check that the origin matches the robot start pose in the map!')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
