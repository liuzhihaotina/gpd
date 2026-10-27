"""Episode log format shared by the A and B tracks (robot-side copy).

The analysis twin in tools/pure_vision_grasp re-exports this module.

The archive under ``arm_visual_servo_external/data/tmp`` is *evidence*: it is
shaped for audit (one directory per move, several redundant JSON documents).
It is not a training set. This module defines a flat, append-only episode log
that is both human readable and directly loadable for learning:

    episodes/<episode_id>/meta.json        schema, task, provenance
    episodes/<episode_id>/steps.jsonl      one line per control step
    episodes/<episode_id>/frames/NNNNNN.png (optional, written by the caller)

Step line::

    {"step": 0, "t_mono": 1234.5, "obs": {...}, "action": {...},
     "reward": null, "done": false, "note": ""}

Design rules:

* ``t_mono`` is a monotonic clock, strictly increasing per episode. A step
  without a live monotonic timestamp cannot become training data.
* ``action`` is the *commanded* delta per servo ID plus the readback delta,
  because they differ (tolerance, dead band) and the difference is exactly the
  actuator model we need for simulation.
* Observations carry the raw feature numbers, not only an image path, so a
  missing frame does not destroy the episode.
* Unknown keys are preserved on read: downstream tools may add fields.

No ROS, no hardware. Images are referenced, never embedded.
"""
from __future__ import annotations

import hashlib
import json
import os
import time
from dataclasses import dataclass, field
from pathlib import Path

SCHEMA = 'pvg_episode_v1'
ARM_IDS = (1, 2, 3, 4, 5, 6)
FEATURES = ('u', 'v', 's')
ACTION_SOURCES = ('servo', 'probe', 'manual', 'replay')


class EpisodeError(ValueError):
    pass


def _check_ids(mapping, name: str) -> dict:
    if not isinstance(mapping, dict):
        raise EpisodeError(f'{name} must be a dict')
    out = {}
    for i in ARM_IDS:
        if str(i) not in mapping:
            raise EpisodeError(f'{name} missing ID{i}')
        value = mapping[str(i)]
        if not isinstance(value, int):
            raise EpisodeError(f'{name} ID{i} must be int')
        out[str(i)] = value
    return out


@dataclass
class EpisodeWriter:
    root: Path
    task: str
    meta: dict = field(default_factory=dict)
    episode_id: str = ''
    _dir: Path | None = None
    _steps: int = 0
    _last_t: float | None = None

    def __post_init__(self) -> None:
        if not self.task:
            raise EpisodeError('task is required')
        if not self.episode_id:
            self.episode_id = time.strftime('ep_%Y%m%d_%H%M%S', time.gmtime()) + \
                f'_{os.getpid():d}'
        self._dir = Path(self.root) / self.episode_id
        self._dir.mkdir(parents=True, exist_ok=True)
        doc = {
            'schema': SCHEMA,
            'episode_id': self.episode_id,
            'task': self.task,
            'created_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
            'meta': dict(self.meta),
            'arm_ids': list(ARM_IDS),
            'features': list(FEATURES),
        }
        (self._dir / 'meta.json').write_text(
            json.dumps(doc, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
        (self._dir / 'steps.jsonl').touch()

    @property
    def directory(self) -> Path:
        return self._dir  # type: ignore[return-value]

    def frame_path(self, step: int) -> Path:
        frames = self.directory / 'frames'
        frames.mkdir(exist_ok=True)
        return frames / f'{step:06d}.png'

    def write_frame(self, step: int, data: bytes, *, suffix: str = '.png') -> dict:
        if not isinstance(data, (bytes, bytearray)):
            raise EpisodeError('frame data must be bytes')
        frames = self.directory / 'frames'
        frames.mkdir(exist_ok=True)
        path = frames / f'{step:06d}{suffix}'
        path.write_bytes(bytes(data))
        return {'path': f'frames/{path.name}',
                'sha256': hashlib.sha256(bytes(data)).hexdigest(),
                'bytes': len(data)}

    def add_step(self, t_mono: float, obs: dict, action: dict, *,
                 reward: float | None = None, done: bool = False,
                 note: str = '') -> dict:
        if not isinstance(t_mono, (int, float)) or not isinstance(t_mono, float):
            raise EpisodeError('t_mono must be a float from a monotonic clock')
        if self._last_t is not None and t_mono <= self._last_t:
            raise EpisodeError('t_mono must strictly increase within an episode')
        if not isinstance(obs, dict) or not isinstance(action, dict):
            raise EpisodeError('obs and action must be dicts')
        source = action.get('source', 'servo')
        if source not in ACTION_SOURCES:
            raise EpisodeError(f'action.source must be one of {ACTION_SOURCES}')
        hw = _check_ids(obs.get('hw', {}), 'obs.hw')
        dq = action.get('dq')
        if dq is not None:
            dq = _check_ids(dq, 'action.dq')
        readback = action.get('readback_delta')
        if readback is not None:
            readback = _check_ids(readback, 'action.readback_delta')
        features = obs.get('features')
        if features is not None:
            if not isinstance(features, dict) or 'u' not in features or 'v' not in features:
                raise EpisodeError('obs.features needs at least u and v')
        step = {
            'step': self._steps,
            't_mono': float(t_mono),
            'obs': {**obs, 'hw': hw},
            'action': {**action, 'source': source,
                       **({'dq': dq} if dq is not None else {}),
                       **({'readback_delta': readback} if readback is not None else {})},
            'reward': reward,
            'done': bool(done),
            'note': note,
        }
        self._steps += 1
        self._last_t = float(t_mono)
        with open(self.directory / 'steps.jsonl', 'a', encoding='utf-8') as fh:
            fh.write(json.dumps(step, ensure_ascii=False) + '\n')
            fh.flush()
            os.fsync(fh.fileno())
        return step

    def summary(self) -> dict:
        done = False
        rewards = []
        for step in EpisodeReader(self.directory).steps():
            done = done or step['done']
            if step.get('reward') is not None:
                rewards.append(float(step['reward']))
        return {'episode_id': self.episode_id, 'steps': self._steps,
                'terminal': done, 'reward_sum': round(sum(rewards), 4)}


@dataclass
class EpisodeReader:
    directory: Path

    def __post_init__(self) -> None:
        self.directory = Path(self.directory)
        meta_path = self.directory / 'meta.json'
        if not meta_path.exists():
            raise EpisodeError(f'no meta.json in {self.directory}')
        self.meta = json.loads(meta_path.read_text(encoding='utf-8'))
        if self.meta.get('schema') != SCHEMA:
            raise EpisodeError(f"unexpected schema {self.meta.get('schema')!r}")

    def steps(self):
        last = None
        expected = 0
        path = self.directory / 'steps.jsonl'
        if not path.exists():
            return
        for line in path.read_text(encoding='utf-8').splitlines():
            if not line.strip():
                continue
            step = json.loads(line)
            if step.get('step') != expected:
                raise EpisodeError(f"step index gap: expected {expected}, got {step.get('step')}")
            t = step.get('t_mono')
            if not isinstance(t, float):
                raise EpisodeError('t_mono must be float')
            if last is not None and t <= last:
                raise EpisodeError('t_mono is not strictly increasing')
            job = step.get('obs', {}).get('hw')
            _check_ids(job, 'obs.hw')
            last, expected = t, expected + 1
            yield step

    def final_step(self) -> dict | None:
        last = None
        for step in self.steps():
            last = step
        return last

    def terminal(self) -> bool:
        last = self.final_step()
        return bool(last and last.get('done'))


def list_episodes(root: Path) -> list[Path]:
    root = Path(root)
    if not root.exists():
        return []
    return sorted(p for p in root.iterdir()
                  if p.is_dir() and (p / 'meta.json').exists())
