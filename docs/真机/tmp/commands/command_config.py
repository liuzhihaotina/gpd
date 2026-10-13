"""Shared connection configuration for scripts in this directory."""

import os
from pathlib import Path


ENV_FILE = Path(__file__).resolve().parent / ".env"


def _load_env_file(path):
    """Load simple KEY=VALUE entries without overriding process environment."""
    if not path.is_file():
        return
    for number, raw_line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[7:].lstrip()
        key, separator, value = line.partition("=")
        key = key.strip()
        if not separator or not key:
            raise ValueError(f"{path}:{number}: expected KEY=VALUE")
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        os.environ.setdefault(key, value)


_load_env_file(ENV_FILE)

ROBOT_HOST = os.environ.get("ROBOT_HOST", "192.168.1.119")
ROBOT_USER = os.environ.get("ROBOT_USER", "pi")
ROBOT_SSH_TARGET = f"{ROBOT_USER}@{ROBOT_HOST}"
ARM_SSH_PASSWORD = os.environ.get("ARM_SSH_PASSWORD", "raspberrypi")
