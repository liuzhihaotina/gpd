#!/usr/bin/env python3
"""Argument-path tests for capture_around_move.py (no SSH, no capture, no motion)."""
import importlib.util
import io
import json
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace

SCRIPT = Path(__file__).resolve().parents[1] / 'src/human_direct/capture_around_move.py'
spec = importlib.util.spec_from_file_location('capture_around_move', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def ns(**kw):
    base = dict(deltas=None, delta=None, servo_id=None, source=None, tolerance=None,
                duration=None, max_iters=None, max_step=None, settle_extra=None,
                allow_duplicate=False, skip_heartbeat=False, dry_run=False, yes=False)
    base.update(kw)
    return SimpleNamespace(**base)


class CaptureAroundMoveArgs(unittest.TestCase):
    def test_move_argv_multi_axis_hw(self):
        argv = module.build_move_argv(ns(deltas='0,5,0,0,0,0', source='hw',
                                         tolerance=3, yes=True))
        self.assertEqual(argv[1], str(module.MOVE))
        self.assertEqual(argv[2:], ['--deltas=0,5,0,0,0,0',
                                    '--source', 'hw', '--tolerance', '3',
                                    '--yes'])

    def test_move_argv_single_axis_cache(self):
        argv = module.build_move_argv(ns(delta='-5', servo_id=6, yes=True))
        self.assertEqual(argv[2:], ['--servo-id', '6', '--delta=-5', '--yes'])

    def test_refuses_real_move_without_yes(self):
        out = io.StringIO()
        with redirect_stdout(out):
            rc = module.main(['--deltas', '5,0,0,0,0,0'])
        self.assertEqual(rc, 2)
        payload = json.loads(out.getvalue())
        self.assertEqual(payload['status'], 'REFUSED')
        self.assertIn('--yes', payload['reason'])

    def test_no_side_effects_at_import(self):
        text = SCRIPT.read_text()
        self.assertNotIn('if __name__', text.split('def main(')[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
