"""Analysis-side view of the episode log.

The implementation lives next to the robot code
(``arm_visual_servo_external/src/human_direct/episode_log.py``) so the deployed
container has it and the offline track has one source of truth.
"""
from __future__ import annotations

import sys
from pathlib import Path

_HUMAN_DIRECT = (Path(__file__).resolve().parents[3]
                 / 'arm_visual_servo_external' / 'src' / 'human_direct')
if not _HUMAN_DIRECT.is_dir():
    raise ImportError(f'robot-side module directory missing: {_HUMAN_DIRECT}')
if str(_HUMAN_DIRECT) not in sys.path:
    sys.path.insert(0, str(_HUMAN_DIRECT))

from episode_log import (  # noqa: E402,F401
    ACTION_SOURCES,
    ARM_IDS,
    FEATURES,
    SCHEMA,
    EpisodeError,
    EpisodeReader,
    EpisodeWriter,
    list_episodes,
)
