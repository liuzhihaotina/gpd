"""Detector backends with one interface: ``detect(image, prompt) -> dict``.

cloud: detect_server.py on the GPU server, over one SSH session kept open for the
       whole run (same design as pure_vision_grasp step_client.py). ~0.1 s per
       frame on the RTX 4080 SUPER plus transfer. The SSH target is read from
       docs/服务器登录.md (git-ignored) unless DETECT_SSH is set, e.g.
       DETECT_SSH="ssh -p 29318 root@host".
local: detector.py on this CPU, ~9 s per frame.
"""
from __future__ import annotations

import base64
import io
import json
import os
import re
import shlex
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LOGIN = ROOT / 'docs/服务器登录.md'
# The detection server needs torch+transformers on a CUDA box. Two environments qualify:
# the SLA venv (torch 2.7.1+cu128) on the current instance, and the older diffusion env.
# Override with DETECT_PYTHON if neither is right.
REMOTE_CMD = ('cd ~/dg/scripts && P="${DETECT_PYTHON:-}"; '
              '[ -z "$P" ] && P=/root/autodl-tmp/sla/venv/bin/python; '
              '[ -x "$P" ] || P=~/miniconda3/envs/diffusion/bin/python; '
              'HF_ENDPOINT=https://hf-mirror.com exec "$P" -u -W ignore detect_server.py')


def ssh_command():
    line = os.environ.get('DETECT_SSH')
    if not line and LOGIN.exists():
        line = next((l for l in LOGIN.read_text().splitlines() if re.match(r'\s*ssh\s', l)), None)
    if not line:
        raise SystemExit(f'no SSH target: set DETECT_SSH or put the ssh line in {LOGIN}')
    return shlex.split(line.strip()) + ['-o', 'BatchMode=yes', '-o', 'ServerAliveInterval=15']


class RemoteDetector:
    def __enter__(self):
        self.err = tempfile.NamedTemporaryFile(prefix='detect_err_', suffix='.log', delete=False)
        self.proc = subprocess.Popen(ssh_command() + [REMOTE_CMD], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=self.err, text=True, bufsize=1)
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError('detect_server exited before it was ready')
            if line.startswith('{') and json.loads(line).get('ready'):
                return self

    def _ask(self, image, **fields):
        buf = io.BytesIO()
        image.convert('RGB').save(buf, format='JPEG', quality=95)
        self.proc.stdin.write(json.dumps({'jpeg_b64': base64.b64encode(buf.getvalue()).decode(), **fields}) + '\n')
        self.proc.stdin.flush()
        reply = json.loads(self.proc.stdout.readline())
        if not reply.get('ok'):
            raise RuntimeError(f'detect_server: {reply.get("error")}')
        return reply

    def detect(self, image, prompt):
        return self._ask(image, prompt=prompt)

    def segment(self, image, box):
        """SAM outer contour of the object in ``box``: {'contour': [[x, y], ...], 'area', 'iou'}."""
        return self._ask(image, cmd='segment', box=box)

    def __exit__(self, *exc):
        self.proc.stdin.close()
        self.proc.wait(timeout=10)


class LocalDetector:
    def __enter__(self):
        import detector
        self.detector = detector
        return self

    def detect(self, image, prompt):
        return self.detector.detect(image, prompt, 'owlv2')

    def segment(self, image, box):
        raise RuntimeError('SAM is only set up on the cloud detector; use --id2 none or a number with --detector local')

    def __exit__(self, *exc):
        pass


def make_detector(kind):
    return RemoteDetector() if kind == 'cloud' else LocalDetector()
