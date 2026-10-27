"""Local Linux subprocess/filesystem tests only; no device or robot access."""
from dataclasses import replace
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from arm_visual_servo_external.runtime.owner_lock import CooperativeOwnerLock
from arm_visual_servo_external.runtime.process_identity import inspect_process, parse_start_ticks, require_same_process


class ProcessIdentityTests(unittest.TestCase):
    def test_self_and_revalidation_expose_hashes_not_raw_command(self):
        identity = inspect_process(os.getpid())
        self.assertEqual(identity.pid, os.getpid())
        self.assertGreater(identity.start_ticks, 0)
        self.assertEqual(len(identity.argv_sha256), 64)
        self.assertEqual(len(identity.exe_sha256), 64)
        self.assertFalse(hasattr(identity, 'argv'))
        self.assertEqual(require_same_process(identity), identity)

    def test_changed_start_or_executable_rejected(self):
        identity = inspect_process(os.getpid())
        for bad in (replace(identity, start_ticks=identity.start_ticks + 1),
                    replace(identity, exe_sha256='0' * 64)):
            with self.assertRaises(RuntimeError):
                require_same_process(bad)

    def test_child_exit_identity_cannot_be_reused(self):
        child = subprocess.Popen([sys.executable, '-c', 'import sys;sys.stdin.read()'],
                                 stdin=subprocess.PIPE)
        try:
            identity = inspect_process(child.pid)
        finally:
            child.communicate(timeout=5)
        with self.assertRaises((OSError, ValueError, RuntimeError)):
            require_same_process(identity)

    def test_stat_comm_parentheses_and_zombie(self):
        tail = ['S'] + ['0'] * 18 + ['123'] + ['0'] * 5
        text = '55 (name with ) parentheses) ' + ' '.join(tail)
        self.assertEqual(parse_start_ticks(text, 55), 123)
        with self.assertRaises(ValueError):
            parse_start_ticks(text, 56)
        with self.assertRaises(ValueError):
            parse_start_ticks(text.replace(') S ', ') Z '), 55)


class CooperativeLockTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        os.chmod(self.tmp.name, 0o700)

    def child_try(self):
        code = ('import sys\nfrom arm_visual_servo_external.runtime.owner_lock import CooperativeOwnerLock\n'
                'try:\n lock=CooperativeOwnerLock(sys.argv[1]);lock.acquire()\n'
                'except BlockingIOError:\n sys.exit(42)\n'
                'else:\n lock.close()\n')
        return subprocess.run([sys.executable, '-c', code, self.tmp.name],
                              capture_output=True, timeout=5)

    def test_real_subprocess_contention_then_release_same_inode(self):
        lock = CooperativeOwnerLock(self.tmp.name).acquire()
        try:
            self.assertFalse(lock.verify()['serial_exclusivity_proven'])
            inode = (Path(self.tmp.name) / lock.name).stat().st_ino
            self.assertEqual(self.child_try().returncode, 42)
        finally:
            lock.close()
        self.assertEqual(self.child_try().returncode, 0)
        self.assertEqual((Path(self.tmp.name) / lock.name).stat().st_ino, inode)
        with self.assertRaises(RuntimeError):
            lock.acquire()

    def test_file_symlink_hardlink_and_public_directory_rejected(self):
        root = Path(self.tmp.name)
        target = root / 'target'
        target.write_text('do not modify')
        (root / 'link').symlink_to(target)
        with self.assertRaises(OSError):
            CooperativeOwnerLock(root, 'link').acquire()
        os.chmod(target, 0o600)
        (root / 'hard').hardlink_to(target)
        with self.assertRaises(PermissionError):
            CooperativeOwnerLock(root, 'hard').acquire()
        os.chmod(root, 0o755)
        with self.assertRaises(PermissionError):
            CooperativeOwnerLock(root).acquire()
        self.assertEqual(target.read_text(), 'do not modify')

    def test_unlinked_lock_detected_and_not_silently_recreated(self):
        lock = CooperativeOwnerLock(self.tmp.name).acquire()
        try:
            path = Path(self.tmp.name) / lock.name
            path.unlink()
            with self.assertRaises(RuntimeError):
                lock.verify()
            self.assertFalse(path.exists())
        finally:
            lock.close()

    def test_inherited_lock_not_unlocked_by_forked_child(self):
        with CooperativeOwnerLock(self.tmp.name) as lock:
            pid = os.fork()
            if pid == 0:
                try:
                    lock.close()
                except RuntimeError:
                    os._exit(0)
                os._exit(1)
            _, status = os.waitpid(pid, 0)
            self.assertEqual(os.waitstatus_to_exitcode(status), 0)
            self.assertTrue(lock.verify()['held_by_current_process'])
            self.assertEqual(self.child_try().returncode, 42)


if __name__ == '__main__':
    unittest.main(verbosity=2)
