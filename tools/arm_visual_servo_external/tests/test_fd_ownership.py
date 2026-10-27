import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from arm_visual_servo_external.runtime.fd_ownership import audit_existing_path, _identity
from types import SimpleNamespace
import stat


class FDOwnershipTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);os.chmod(self.root,0o700)
        self.target=self.root/'target';self.target.write_bytes(b'fake')
        self.code=('import sys,time,os\nfd=os.open(sys.argv[1],os.O_RDONLY)\n'
                   'print(fd,flush=True)\ntime.sleep(20)')
    def tearDown(self):self.tmp.cleanup()
    def child(self):
        child=subprocess.Popen([sys.executable,'-c',self.code,str(self.target)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        def cleanup():
            if child.poll() is None:child.terminate()
            child.communicate(timeout=3)
        self.addCleanup(cleanup)
        return child
    def test_existing_regular_file_owner_observed_without_opening_target(self):
        child=self.child()
        try:
            fd=int(child.stdout.readline().strip());r=audit_existing_path(self.target)
            self.assertFalse(r['serial_exclusivity_proven'])
            if not r['scan_complete']:self.assertTrue(r['reasons'])
            owners=[x for x in r['owners'] if x['pid']==child.pid and x['fd']==fd]
            self.assertEqual(len(owners),1);self.assertGreater(owners[0]['start_ticks'],0)
            self.assertEqual(self.target.read_bytes(),b'fake')
        finally:
            child.terminate();child.wait(timeout=3)
            child.stdout.close();child.stderr.close()
    def test_owner_disappears_scan_reports_empty_or_race_not_proof(self):
        child=self.child();fd=int(child.stdout.readline().strip());child.terminate();child.wait(timeout=3)
        r=audit_existing_path(self.target)
        self.assertFalse(r['serial_exclusivity_proven']);self.assertFalse(any(x['pid']==child.pid for x in r['owners']))
        if not r['scan_complete']:self.assertTrue(r['reasons'])
        child.stdout.close();child.stderr.close()
    def test_missing_and_wrong_kind_fail_closed(self):
        r=audit_existing_path(self.root/'missing');self.assertFalse(r['scan_complete']);self.assertIn('target_missing',r['reasons'])
        r=audit_existing_path(self.root,expected_kind='regular_file');self.assertFalse(r['scan_complete']);self.assertIn('target_not_regular_file',r['reasons'])
    def test_character_device_claim_requires_character_device(self):
        r=audit_existing_path(self.target,expected_kind='character_device');self.assertFalse(r['scan_complete']);self.assertIn('target_not_character_device',r['reasons'])
    def test_hardlink_identity_seen_as_same_inode(self):
        alias=self.root/'alias';alias.hardlink_to(self.target);child=self.child()
        try:
            fd=int(child.stdout.readline().strip());r=audit_existing_path(alias)
            self.assertTrue(any(x['pid']==child.pid and x['fd']==fd for x in r['owners']))
        finally:
            child.terminate();child.wait(timeout=3)
            child.stdout.close();child.stderr.close()

    def test_unknown_kind_rejected(self):
        r=audit_existing_path(self.target,expected_kind='anything')
        self.assertFalse(r['scan_complete']);self.assertIn('unsupported_target_kind',r['reasons'])
    def test_permission_denied_is_gap_not_empty_owner_proof(self):
        from arm_visual_servo_external.runtime import fd_ownership
        with patch.object(fd_ownership.os,'open',side_effect=PermissionError('injected')):
            r=audit_existing_path(self.target)
        self.assertFalse(r['scan_complete']);self.assertTrue(any('PermissionError' in s for s in r['reasons']))
    def test_target_replacement_is_gap(self):
        original=Path.stat
        calls=0
        def changed(path,*args,**kwargs):
            nonlocal calls
            if path==self.target:
                calls+=1
                if calls==2:
                    replacement=self.root/'replacement'
                    replacement.write_bytes(b'replaced')
                    replacement.replace(self.target)
            return original(path,*args,**kwargs)
        with patch.object(Path,'stat',changed):
            r=audit_existing_path(self.target)
        self.assertFalse(r['scan_complete']);self.assertIn('target_changed_during_scan',r['reasons'])
    def test_character_nodes_match_major_minor_not_filesystem_inode(self):
        a=SimpleNamespace(st_mode=stat.S_IFCHR,st_rdev=123,st_dev=1,st_ino=10)
        b=SimpleNamespace(st_mode=stat.S_IFCHR,st_rdev=123,st_dev=2,st_ino=20)
        self.assertEqual(_identity(a),_identity(b))

if __name__=='__main__':unittest.main(verbosity=2)
