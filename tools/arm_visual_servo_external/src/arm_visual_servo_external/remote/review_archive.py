"""Create and validate a deterministic OFFLINE static Owner review archive.

The archive is never a deployment command. Only explicit source allowlist and
hash-pinned archived SDK are included. No credentials, .env, fake execution
tools, ROS launch files, vendor installed files or runtime ledger are copied.
"""
import hashlib
import io
import json
from pathlib import Path
import tarfile

from arm_visual_servo_external.remote.source_inventory import (
    PACKAGE, SDK, SOURCE_FILES, build_manifest,
)

BUNDLE_ROOT='aurora_static_owner_review'
SDK_MEMBER=BUNDLE_ROOT+'/archived_sdk/ros_robot_controller_sdk.py'
MANIFEST_MEMBER=BUNDLE_ROOT+'/manifest.json'


def _member(name, content):
    info=tarfile.TarInfo(name)
    info.size=len(content)
    info.mode=0o600
    info.mtime=0
    info.uid=info.gid=0
    info.uname=info.gname=''
    return info, io.BytesIO(content)


def build_review_archive(destination, *, package=PACKAGE, sdk=SDK):
    destination=Path(destination)
    if destination.exists():
        raise FileExistsError('review_archive_must_be_new')
    manifest=build_manifest(package=package,sdk=sdk)
    if manifest.get('deployment_allowed') is not False:
        raise ValueError('inventory_overclaims_deployment_permission')
    destination.parent.mkdir(parents=True,exist_ok=True)
    try:
        with tarfile.open(destination,mode='x') as archive:
            raw=(json.dumps(manifest,sort_keys=True,separators=(',',':'))+'\n').encode()
            info,stream=_member(MANIFEST_MEMBER,raw)
            archive.addfile(info,stream)
            for row in manifest['source_files']:
                source=Path(package)/row['relative_path']
                data=source.read_bytes()
                if hashlib.sha256(data).hexdigest()!=row['sha256'] or len(data)!=row['bytes']:
                    raise ValueError('source_changed_during_bundle')
                info,stream=_member(BUNDLE_ROOT+'/arm_visual_servo_external/'+row['relative_path'],data)
                archive.addfile(info,stream)
            data=Path(sdk).read_bytes()
            if hashlib.sha256(data).hexdigest()!=manifest['sdk']['sha256']:
                raise ValueError('sdk_changed_during_bundle')
            info,stream=_member(SDK_MEMBER,data)
            archive.addfile(info,stream)
        verify_review_archive(destination)
        return {'archive':str(destination),'sha256':hashlib.sha256(destination.read_bytes()).hexdigest(),
                'files':len(manifest['source_files'])+2,'deployment_allowed':False,
                'robot_contacted':False,'serial_opened':False}
    except BaseException:
        try:destination.unlink()
        except FileNotFoundError:pass
        raise


def verify_review_archive(path):
    path=Path(path)
    with tarfile.open(path,mode='r') as archive:
        members=archive.getmembers()
        expected={MANIFEST_MEMBER,SDK_MEMBER}
        expected.update(BUNDLE_ROOT+'/arm_visual_servo_external/'+name for name in SOURCE_FILES)
        names=[member.name for member in members]
        if len(names)!=len(expected) or set(names)!=expected:
            raise ValueError('archive_member_set_mismatch')
        if any(not member.isfile() or member.issym() or member.islnk() or
               member.mode!=0o600 for member in members):
            raise ValueError('archive_member_type_or_mode_invalid')
        manifest=json.load(archive.extractfile(MANIFEST_MEMBER))
        if (manifest.get('deployment_allowed') is not False or
                manifest.get('credentials_included') is not False or
                manifest.get('fake_tools_included') is not False):
            raise ValueError('archive_inventory_overclaim')
        for row in manifest['source_files']:
            data=archive.extractfile(BUNDLE_ROOT+'/arm_visual_servo_external/'+row['relative_path']).read()
            if len(data)!=row['bytes'] or hashlib.sha256(data).hexdigest()!=row['sha256']:
                raise ValueError('archive_source_hash_mismatch')
        sdk=archive.extractfile(SDK_MEMBER).read()
        if hashlib.sha256(sdk).hexdigest()!=manifest['sdk']['sha256']:
            raise ValueError('archive_sdk_hash_mismatch')
    return {'valid':True,'deployment_allowed':False,'hardware_io_allowed':False,
            'members':len(expected)}


__all__=['build_review_archive','verify_review_archive']
