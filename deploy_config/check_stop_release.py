"""Check required STOP assets without launching ROS or robot hardware."""
import json
from pathlib import Path
import sys


def main():
    deploy = Path(__file__).resolve().parent
    release = json.loads((deploy / 'STOP-SPEED15-ASSETS.json').read_text())
    root = deploy.parent / release['policy_root']
    launch = root.parents[2] / 'legged_controllers/launch'
    sys.path.insert(0, str(launch))
    from deployment_config import check_speed10_assets, checked_asset

    check_speed10_assets(root / release['decoder'])
    if release.get('selective_repair'):
        for file in ('selector.rknn', 'threshold.json'):
            checked_asset(root / release['decoder'] / 'selective_repair', file)
    for name in ('policy.rknn', 'rl_config.yaml', 'joy_config.yaml'):
        checked_asset(root / release['amp'], name)
    for key in ('stop_tracking_wbc', 'kneeling_tracking_wbc'):
        tracker = root / release[key]
        checked_asset(tracker, 'model/actor.rknn')
        checked_asset(tracker, 'rl_config.yaml')
    print('Required Speed10, AMP 1124 and standalone Sonic800 STOP assets are present.')


if __name__ == '__main__':
    main()
