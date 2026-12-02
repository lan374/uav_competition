#!/usr/bin/env python3
"""Read-only checks for the consolidated repository; never import the driver."""
import hashlib
import json
from pathlib import Path
import subprocess
from catkin_pkg.packages import find_packages
import rospkg
import yaml

root = Path(__file__).resolve().parents[1]
packages = find_packages(str(root / 'src'))
names = [p.name for p in packages.values()]
assert len(names) == len(set(names)), 'Duplicate active ROS package names'
config = root / 'config/mission.yaml'
assert config.is_symlink() and config.resolve() == root / 'src/competition/rmtt_mission/config/mission.yaml'
settings = yaml.safe_load(config.read_text())
assert isinstance(settings['detection']['enable_tracking'], bool)
lookup = rospkg.RosPack()
for name in ('rmtt_mission', 'rmtt_navigation', 'rmtt_perception', 'rmtt_driver'):
    path = Path(lookup.get_path(name)).resolve()
    assert root in path.parents, 'Package resolved outside this repository: ' + name
from rmtt_navigation.planner import Planner
planner_source = Path(Planner._default_python_robotics_root()) / 'PathPlanning/AStar/a_star.py'
assert planner_source.is_file() and root in planner_source.resolve().parents
manifest = json.loads((root / 'docs/MIGRATION_SOURCES.json').read_text())
missing = [r['destination'] for r in manifest['copied_files'] if not (root / r['destination']).is_file()]
assert not missing, 'Missing copied source files: ' + str(missing)
for record in manifest['copied_files']:
    if record['destination'].endswith('.so'):
        assert hashlib.sha256((root / record['destination']).read_bytes()).hexdigest() == record['sha256'], 'Driver binary changed'
for path in (root / 'scripts').glob('*.sh'):
    subprocess.run(['bash', '-n', str(path)], check=True)
print('Repository verified: %d unique packages, local config/planner/driver, %d copied source files present.' % (len(names), len(manifest['copied_files'])))
