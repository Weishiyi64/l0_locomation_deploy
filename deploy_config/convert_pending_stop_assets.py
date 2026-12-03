"""Convert staged AMP, legacy STOP and the standalone STOP tracker for RK3588."""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import platform
import subprocess
import sys
import tempfile


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def write_atomic(path, data):
    staging = path.with_suffix(path.suffix+'.tmp')
    staging.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    staging.replace(path)


def convert(source, destination, runner):
    if not source.is_file():
        raise FileNotFoundError(source)
    with tempfile.TemporaryDirectory(dir=destination.parent) as work:
        staging=Path(work)/destination.name
        subprocess.run([sys.executable,str(runner),str(source),str(staging)],check=True)
        if not staging.is_file() or staging.stat().st_size==0:
            raise RuntimeError(f'Conversion produced no output for {source}')
        staging.replace(destination)


def update_sonic_manifest(bundle, runner):
    source=bundle/'model/actor.onnx'
    target=bundle/'model/actor.rknn'
    manifest=bundle/'SHA256SUMS'
    records=dict(reversed(line.split('  ',1)) for line in manifest.read_text().splitlines())
    if sha(source)!=records['model/actor.onnx']:
        raise ValueError('035000 source does not match the STOP tracker manifest')
    convert(source,target,runner)
    record=target.with_suffix('.rknn.json')
    write_atomic(record,dict(format='wbc_rknn_conversion_v1',source_sha256=sha(source),rknn_sha256=sha(target),
        precision='float16',do_quantization=False,toolkit_version=importlib.metadata.version('rknn-toolkit2'),
        target_platform='rk3588',rknn_config=dict(target_platform='rk3588',float_dtype='float16',
        disable_rules=['fuse_exnorm_add']),converter_sha256=sha(runner),verification_backend='not_run',
        validation_status='converted_pending_runtime'))
    for item in (target,record):
        records[item.relative_to(bundle).as_posix()]=sha(item)
    staging=manifest.with_suffix('.tmp')
    staging.write_text(''.join(f'{digest}  {path}\n' for path,digest in sorted(records.items())))
    staging.replace(manifest)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('asset',nargs='?',default='all',choices=['all','amp','v2000','sonic035000'])
    a=p.parse_args()
    if platform.system()!='Linux' or platform.machine()!='aarch64':
        p.error('Run on the RK3588 board with the matching RKNN Toolkit2 environment')
    compatible=Path('/proc/device-tree/compatible')
    if not compatible.is_file() or b'rockchip,rk3588' not in compatible.read_bytes():
        p.error('Expected an RK3588 board')
    folder=Path(__file__).resolve().parent
    root=folder.parent/'src/l0_ros2_deploy_v2/legged_deploy/policy/l0_v5'
    runner=folder/'convert_stop_rknn_fp16.py'
    if a.asset in ('all','amp'):
        src=root/'l0_v5_amp_1124'/'policy.onnx'
        convert(src,src.with_suffix('.rknn'),runner)
    if a.asset in ('all','v2000'):
        src=root/'stop_decoder_fp16'/'stop_decoder.onnx'
        convert(src,src.with_suffix('.rknn'),runner)
    if a.asset in ('all','sonic035000'):
        update_sonic_manifest(root/'stop_tracker_sonic800_035000',runner)


if __name__=='__main__':
    main()
