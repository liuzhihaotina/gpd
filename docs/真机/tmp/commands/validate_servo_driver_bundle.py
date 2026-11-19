#!/usr/bin/env python3
"""Local patch/apply/rollback rehearsal only; no robot paths are modified."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE=Path(__file__).resolve().parent


def validate(bundle):
    manifest=json.loads((bundle/'manifest.json').read_text())
    snapshot=Path(manifest['source_snapshot'])
    mapping={'ros_robot_controller_sdk.py':'hardware_sdk_runtime.py',
             'ros_robot_controller_node.py':'hardware_node_runtime.py'}
    with tempfile.TemporaryDirectory() as temporary:
        work=Path(temporary);package=work/'ros_robot_controller';package.mkdir()
        backup=work/'backup';backup.mkdir()
        for target,source in mapping.items():
            data=(snapshot/source).read_bytes()
            if hashlib.sha256(data).hexdigest()!=manifest['files'][target]['base_sha256']:
                raise ValueError('original raw byte hash mismatch')
            (backup/target).write_bytes(data)
            # GNU patch normalizes line context; actual deployment should use
            # exact candidate files after raw-byte preflight, not edit in place.
            (package/target).write_text(data.decode().replace('\r\n','\n'))
        patch=(bundle/'driver.patch').resolve()
        check=subprocess.run(['patch','--dry-run','--batch','-p1','-i',str(patch)],cwd=work,
                             capture_output=True,text=True,check=True,timeout=10)
        subprocess.run(['patch','--batch','-p1','-i',str(patch)],cwd=work,
                       capture_output=True,text=True,check=True,timeout=10)
        for name,entry in manifest['files'].items():
            if hashlib.sha256((package/name).read_bytes()).hexdigest()!=entry['candidate_sha256']:
                raise ValueError('applied candidate differs: '+name)
        # Rehearse rollback by copying exact raw bytes, not patch -R that might
        # fail to restore original CRLF formatting.
        for name in manifest['files']:
            if name in mapping:
                shutil.copyfile(backup/name,package/name)
                if hashlib.sha256((package/name).read_bytes()).hexdigest()!=manifest['files'][name]['base_sha256']:
                    raise ValueError('rollback byte hash mismatch')
            else:
                (package/name).unlink()
        return {'schema':'servo-driver-local-bundle-validation-v1',
            'bundle':str(bundle),'manifest_sha256':hashlib.sha256((bundle/'manifest.json').read_bytes()).hexdigest(),
            'patch_sha256':hashlib.sha256(patch.read_bytes()).hexdigest(),
            'dry_run_passed':True,'four_candidate_file_hashes_matched':True,
            'rollback_original_raw_hashes_restored':True,'new_files_removed_on_rollback':True,
            'robot_connected':False,'runtime_modified':False,'motion_sent':False,
            'real_hardware_transport_tested':False,'ros_service_runtime_tested':False,
            'patch_dry_run_output':check.stdout}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bundle',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    report=validate(a.bundle)
    a.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
