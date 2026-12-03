"""Check the exported STOP workspace without launching ROS or robot hardware."""
import hashlib
import json
from pathlib import Path


def check(root, files):
    for name, expected in files.items():
        path = root / name
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(block)
        if digest.hexdigest() != expected:
            raise ValueError(f'Checksum mismatch: {path}')


def read_hashes(folder):
    return dict((path, digest) for digest, path in
                (line.split('  ', 1) for line in (folder/'SHA256SUMS').read_text().splitlines()))


def main():
    deploy = Path(__file__).resolve().parent
    release = json.loads((deploy/'STOP-SPEED15-ASSETS.json').read_text())
    root = deploy.parent/release['policy_root']
    assets = release['board_snapshot_sha256']
    playback = ((release['default_wbc'], release['default_wbc_actions']),
                (release['soft_smresumeppo_wbc']['bundle'], release['soft_smresumeppo_wbc']['actions']))
    playback_manifests = {f'{name}/INSTALLATION.json' for name, _ in playback}
    check(root, {path: digest for path, digest in assets.items() if path not in playback_manifests})
    decoder = root / release['decoder']
    check(decoder, read_hashes(decoder))
    for name in (release['stop_tracking_wbc'], release['kneeling_tracking_wbc']):
        tracker = root / name
        if (tracker / 'actions').exists() or (tracker / 'base_manifest.json').exists():
            raise ValueError(f'{name}: standalone STOP tracker contains an action catalog')
        if (tracker / 'SHA256SUMS').is_file():
            check(tracker, read_hashes(tracker))
    for bundle, count in playback:
        folder = root / bundle
        if not folder.exists():
            continue
        manifest = f'{bundle}/INSTALLATION.json'
        check(root, {manifest: assets[manifest]})
        install = json.loads((folder / 'INSTALLATION.json').read_text())
        check(folder, install['files'])
        count_installed = sum(not item.get('json_only') for item in
                              json.loads((folder / 'base_manifest.json').read_text())['actions'])
        if count_installed != count:
            raise ValueError(f'{bundle}: expected {count} actions, found {count_installed}')
        print(f'{bundle}: {count_installed} verified actions')
    mirror = root.parent.parent/'scripts/speed10'
    for source in sorted(mirror.glob('*.py')):
        if source.read_bytes() != (decoder/'enhanced/scripts/upright_stop'/source.name).read_bytes():
            raise ValueError(f'Speed10 source mirror differs from the packaged module: {source.name}')
    print('STOP Speed10, v2000, AMP 1124 and standalone Sonic800 035000 and 73983 assets verified')


if __name__=='__main__':
    main()
