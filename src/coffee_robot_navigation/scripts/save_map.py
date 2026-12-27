#!/usr/bin/env python3
"""Save the map SLAM is drawing now, line it up with the floor plan, and add the zones.

Run this while mapping.launch.py is still running.
"""
import subprocess
import sys
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parent.parent
# Where the robot started on the floor plan. It must match the dock in office_layout.yaml.
DOCK = (1.0, 1.0)


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else 'office'
    target = PACKAGE / 'maps' / name
    # Save under a temporary name first, so a failed save never damages a good map
    new = PACKAGE / 'maps' / f'{name}_new'
    result = subprocess.run(
        ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(new),
         '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0'],
        capture_output=True, text=True)
    if not new.with_suffix('.yaml').exists() or not new.with_suffix('.pgm').exists():
        sys.exit('Could not save. Is mapping.launch.py running?\n' + result.stderr[-500:])

    # "origin" is the position of the picture's bottom-left corner. Shift it by the dock
    # position so that map coordinates equal floor plan coordinates.
    info = yaml.safe_load(new.with_suffix('.yaml').read_text())
    info['origin'][0] += DOCK[0]
    info['origin'][1] += DOCK[1]
    info['image'] = f'{name}.pgm'
    new.with_suffix('.pgm').replace(target.with_suffix('.pgm'))
    target.with_suffix('.yaml').write_text(yaml.safe_dump(info, sort_keys=False))
    new.with_suffix('.yaml').unlink()
    print(f'Saved {target}.pgm and {name}.yaml')

    subprocess.run([sys.executable, str(PACKAGE / 'scripts/make_zones.py'),
                    str(target.with_suffix('.yaml'))], check=True)


if __name__ == '__main__':
    main()
