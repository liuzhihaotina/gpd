#!/usr/bin/env python3
"""Run the pure_vision_grasp probe expert on any object named by a text prompt.

pure_vision_grasp/scripts/probe_grasp.py finds the object with a red threshold
(resident server command ``features``). This wrapper passes it a channel whose
``features`` comes from an open-vocabulary detector instead (OWLv2, see
detector.py). The fingertip midpoint (mu, mv) still comes from the server; it
does not depend on the object. probe_grasp.py itself is not modified.

Everything else in the expert is still tuned to the 30 mm red block, so pick test
objects that match it:
    width between the jaws >= 30 mm: the probe calls ID1 <= 509 "gripped"
    at most ~55 mm wide: at HOME the start gate needs w <= 150 px
    rigid, parallel faces, not black (fingertips are found as dark blobs)
    placed square to the jaws: --id2-auto uses the red mask and is refused here

Usage (all probe_grasp.py options pass through):
    python3 scripts/probe_any.py --prompt "a blue cup" --dry-run
    python3 scripts/probe_any.py --prompt "a blue cup" --probes 4 --lift 40
    python3 scripts/probe_any.py --prompt "a red block" --detector local --dry-run

Each detection is logged with its frame under data/expert_runs/<time>/.
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import sys
import time
from pathlib import Path

from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
import probe_grasp                                   # noqa: E402
from detect_client import make_detector              # noqa: E402
from step_client import StepChannel                  # noqa: E402

OUT = ROOT / 'data/expert_runs'


class DetectorChannel:
    """StepChannel whose ``features`` uses the detector for the object box."""

    def __init__(self, detector, prompt, run_dir):
        self.inner = StepChannel()
        self.detector, self.prompt, self.run_dir = detector, prompt, run_dir
        self.count = 0
        self.last_frame = None
        self.log = (run_dir / 'detections.jsonl').open('a')

    def __enter__(self):
        self.inner.__enter__()
        return self

    def __exit__(self, *exc):
        self.log.close()
        return self.inner.__exit__(*exc)

    def call(self, request):
        if request.get('cmd') != 'features':
            return self.inner.call(request)
        server = self.inner.call(request)            # fingertips (mu, mv); its red box is ignored
        reply = self.inner.call({'cmd': 'rgb', 'quality': 95})
        if not reply.get('image_b64'):
            return {'ok': False, 'status': 'NO_FRAME', 'reason': reply.get('reason')}
        jpeg = base64.b64decode(reply['image_b64'])
        det = self.detector.detect(Image.open(io.BytesIO(jpeg)), self.prompt)
        found = det.get('u') is not None
        mu, mv = server.get('mu'), server.get('mv')
        out = {'ok': found, 'status': 'FEATURES' if found else 'NO_BLOCK',
               'u': det.get('u'), 'v': det.get('v'), 'w': det.get('w'),
               'y_top': det.get('y_top'), 'y_bot': det.get('y_bot'),
               'mu': mu, 'mv': mv, 'tips_ok': server.get('tips_ok'),
               'du': None if not (found and mu is not None) else round(mu - det['u'], 2),
               'dv': None if not (found and mv is not None) else round(mv - det['v'], 2),
               'score': det.get('score'), 'box': det.get('box'), 'detect_s': det.get('seconds')}
        name = f'{self.count:03d}.jpg'
        self.last_frame = name
        (self.run_dir / 'frames' / name).write_bytes(jpeg)
        if det.get('box'):
            marked = Image.open(io.BytesIO(jpeg)).convert('RGB')
            ImageDraw.Draw(marked).rectangle(det['box'], outline=(0, 255, 0), width=3)
            marked.save(self.run_dir / 'frames' / f'{self.count:03d}_box.jpg', quality=90)
        self.log.write(json.dumps({'i': self.count, 'frame': name, 'features': out,
                                   'server_red_box': {k: server.get(k) for k in ('u', 'v', 'w', 'y_top')}},
                                  ensure_ascii=False) + '\n')
        self.log.flush()
        self.count += 1
        print(f'    [检测 {self.prompt!r}] u={out["u"]} w={out["w"]} dv={out["dv"]} '
              f'score={out["score"]} ({det.get("seconds")}s)', flush=True)
        return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 add_help=False)
    ap.add_argument('--prompt', required=True, help='English noun phrase, e.g. "a blue cup"')
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    ap.add_argument('-h', '--help', action='store_true')
    args, rest = ap.parse_known_args()
    if args.help:
        print(__doc__); probe_grasp.main(['--help'])
    if '--id2-auto' in rest:
        sys.exit('--id2-auto estimates the angle from the red mask; place the object square or pass --id2')

    run_dir = OUT / time.strftime('%Y%m%d_%H%M%S')
    (run_dir / 'frames').mkdir(parents=True)
    (run_dir / 'args.json').write_text(json.dumps({'prompt': args.prompt, 'detector': args.detector,
                                                   'probe_grasp_args': rest}, ensure_ascii=False))
    print(f'记录在 {run_dir}')
    with make_detector(args.detector) as detector:
        probe_grasp.StepChannel = lambda: DetectorChannel(detector, args.prompt, run_dir)
        code = probe_grasp.main(rest)
    (run_dir / 'exit.json').write_text(json.dumps({'exit_code': code}))
    return code


if __name__ == '__main__':
    raise SystemExit(main())
