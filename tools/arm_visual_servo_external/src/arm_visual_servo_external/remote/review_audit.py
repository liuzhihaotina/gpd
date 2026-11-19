"""Audit OFFLINE review archive import closure and live-entry status.

Static AST only; never imports archived SDK, executes Owner, connects SSH,
opens devices, or changes permissions. A positive import closure is not
production readiness or execution permission.
"""
import ast
import json
from pathlib import Path
import tarfile

from arm_visual_servo_external.remote.review_archive import (
    BUNDLE_ROOT, MANIFEST_MEMBER, verify_review_archive,
)


DENIED_ENTRYPOINTS={
    'remote/remote_control_helper.py': ('main', 'HOLD: host Docker/proc RemoteOps provider not installed'),
    'remote/remote_owner_process.py': ('open', 'HOLD: production_owner_open_not_implemented'),
}


def _const_strings(tree):
    return {value.value for value in ast.walk(tree)
            if isinstance(value,ast.Constant) and isinstance(value.value,str)}


def audit_review_archive(path):
    verified=verify_review_archive(path)
    missing=[]
    blockers=[]
    with tarfile.open(path,mode='r') as archive:
        manifest=json.load(archive.extractfile(MANIFEST_MEMBER))
        files={row['relative_path'] for row in manifest['source_files']}
        modules={name[:-3].replace('/','.') for name in files if name.endswith('.py')}
        for row in manifest['source_files']:
            name=row['relative_path']
            if not name.endswith('.py'):
                continue
            raw=archive.extractfile(BUNDLE_ROOT+'/arm_visual_servo_external/'+name).read()
            tree=ast.parse(raw,filename=name)
            for node in ast.walk(tree):
                if isinstance(node,ast.ImportFrom) and node.module and node.module.startswith('arm_visual_servo_external.'):
                    local=node.module.removeprefix('arm_visual_servo_external.')
                    if local not in modules and local+'/__init__' not in modules:
                        missing.append({'file':name,'missing_module':local})
            if name in DENIED_ENTRYPOINTS:
                marker=DENIED_ENTRYPOINTS[name][1]
                if marker not in _const_strings(tree):
                    blockers.append('missing_live_denial_marker:'+name)
    return {'schema':'aurora-static-owner-review-audit-v1',
            'archive_valid':verified['valid'],
            'import_closure_complete':not missing,
            'missing_modules':missing,
            'denial_markers_present':not blockers,
            'audit_gaps':blockers,
            'go_for_offline_review':not missing and not blockers,
            'go_for_deployment':False,
            'go_for_hardware_io':False,
            'go_for_motion':False,
            'robot_contacted':False,
            'ssh_connected':False,
            'physical_serial_opened':False}


__all__=['audit_review_archive']
