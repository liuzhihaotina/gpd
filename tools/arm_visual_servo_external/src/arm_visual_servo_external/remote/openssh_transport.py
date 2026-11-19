"""OpenSSH transport for the static Owner RemoteOps provider.

This module is implementation-only: importing or constructing it performs no
network access. It resolves destination exclusively from command_config.py via
ROBOT_SSH_TARGET. It never prints destination credentials. Control-plane
commands run on the host as pi: a container-only /proc scan cannot prove
host-wide /dev/rrc ownership. A separately supervised Owner process belongs
inside ArmPiUltra as ubuntu; this transport does not launch it.

High-impact transition methods require explicit runtime capability and are
still kept out of this transport layer. This class only transports a fixed
remote helper request; the helper must independently validate every phase.
"""
from dataclasses import dataclass
import importlib.util
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess


CONFIG = Path('/ws/docs/真机/tmp/commands/command_config.py')
CONTAINER = 'ArmPiUltra'
REMOTE_USER = 'ubuntu'
REMOTE_CWD = '/home/ubuntu'
REMOTE_SHELL = '/bin/zsh'


class SSHTransportError(RuntimeError):
    pass


def load_connection_config(path=CONFIG):
    """Load the designated config without exposing target/password to callers."""
    spec = importlib.util.spec_from_file_location('aurora_connection_config', path)
    if spec is None or spec.loader is None:
        raise SSHTransportError('command_config_unavailable')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    target = getattr(module, 'ROBOT_SSH_TARGET', None)
    password = getattr(module, 'ARM_SSH_PASSWORD', None)
    if not isinstance(target, str) or not target.strip() or '\n' in target:
        raise SSHTransportError('ROBOT_SSH_TARGET_missing_or_invalid')
    if not isinstance(password, str) or not password:
        raise SSHTransportError('SSH credential unavailable')
    return target, password


@dataclass(frozen=True)
class SSHPolicy:
    connect_timeout_s: int = 8
    command_timeout_s: int = 12
    host_key_policy: str = 'strict'
    batch_mode: bool = False

    def validate(self):
        if type(self.connect_timeout_s) is not int or not 3 <= self.connect_timeout_s <= 20:
            raise ValueError('connect timeout out of bound')
        if type(self.command_timeout_s) is not int or not 3 <= self.command_timeout_s <= 60:
            raise ValueError('command timeout out of bound')
        if self.host_key_policy != 'strict':
            raise ValueError('strict host key verification required')


class OpenSSHContainerTransport:
    """Fixed host-side control helper transport; no local shell/secret output."""
    def __init__(self, *, config_path=CONFIG, policy=SSHPolicy(), runner=subprocess.run):
        policy.validate()
        self.config_path = Path(config_path)
        self.policy = policy
        self._runner = runner
        self._target = None
        self._password = None

    def connect(self):
        if self._target is not None:
            return True
        if not shutil.which('sshpass') or not shutil.which('ssh'):
            raise SSHTransportError('openssh_or_sshpass_missing')
        target, password = load_connection_config(self.config_path)
        self._target, self._password = target, password
        return True

    def _remote_command(self, helper_path):
        # Exact fixed helper path only. Values are never interpolated into shell.
        return 'python3 ' + shlex.quote(helper_path)

    def request(self, helper_path, request, *, timeout_s=None):
        if self._target is None:
            raise SSHTransportError('connect_not_initialized')
        if helper_path != '/tmp/aurora_static_owner_remote_helper.py':
            raise ValueError('fixed remote control helper required')
        if not isinstance(request, dict):
            raise ValueError('JSON object request required')
        payload = json.dumps(request, separators=(',', ':'), allow_nan=False)+'\n'
        env = dict(os.environ, SSHPASS=self._password)
        argv = [shutil.which('sshpass'), '-e', shutil.which('ssh'), '-T',
                '-o', 'StrictHostKeyChecking=yes',
                '-o', 'BatchMode=no',
                '-o', f'ConnectTimeout={self.policy.connect_timeout_s}',
                '-o', 'NumberOfPasswordPrompts=1',
                self._target, self._remote_command(helper_path)]
        timeout = self.policy.command_timeout_s if timeout_s is None else timeout_s
        try:
            result = self._runner(argv, input=payload, text=True, env=env,
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                  timeout=timeout, check=False)
        except subprocess.TimeoutExpired as exc:
            raise SSHTransportError('remote_command_timeout_no_retry') from exc
        except OSError as exc:
            raise SSHTransportError('ssh_exec_failed:' + type(exc).__name__) from exc
        if result.returncode != 0:
            # Never propagate stdout/stderr; either may contain credentials or
            # target-specific details. Keep only status and a stable code.
            raise SSHTransportError('remote_command_failed_exit_' + str(result.returncode))
        try:
            row = json.loads(result.stdout)
        except (ValueError, TypeError) as exc:
            raise SSHTransportError('remote_response_invalid_no_retry') from exc
        if not isinstance(row, dict):
            raise SSHTransportError('remote_response_not_object')
        return row

    def close(self):
        self._target = None
        self._password = None


__all__ = ['CONTAINER', 'OpenSSHContainerTransport', 'REMOTE_CWD',
           'REMOTE_SHELL', 'REMOTE_USER', 'SSHPolicy', 'SSHTransportError',
           'load_connection_config']
