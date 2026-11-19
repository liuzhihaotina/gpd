#!/usr/bin/env python3
"""Remote static Owner process for Aurora930.

Runs inside ArmPiUltra as ubuntu. Starts parked without opening /dev/rrc.
OPEN currently hard-rejects; a production supervised launcher, authenticated
control channel and durable ledger are not implemented. READ/CLOSE cannot
open a device. This file is a protocol scaffold, not a usable hardware Owner.
"""
import argparse
import json
import os
from pathlib import Path
import socket
import time


def identity(pid=None):
    pid=os.getpid() if pid is None else pid
    stat_text=Path('/proc')/str(pid)/'stat'
    raw=stat_text.read_text()
    tail=raw.rsplit(') ',1)[1].split()
    return {'pid':pid,'start_ticks':int(tail[19]),
            'exe':os.path.realpath('/proc/'+str(pid)+'/exe')}


def response(row):
    return (json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode()


class Owner:
    def __init__(self, sock_path, state_path):
        self.sock_path=Path(sock_path);self.state_path=Path(state_path)
        self.board=None;self.transport=None;self.reader=None
        self.opened=False;self.closed=False;self.next_index=0;self.fault=None
        self.journal=self.state_path.with_name('owner-events.jsonl')
        self.state_path.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
        self._write_state('parked',{'identity':identity(),'fd_open':False})

    def _write_event(self,event,data):
        row={'time_monotonic':time.monotonic(),'event':event,'data':data}
        with self.journal.open('ab') as f:
            raw=(json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode()
            if os.write(f.fileno(),raw)!=len(raw):raise OSError('partial owner journal write')
            os.fsync(f.fileno())

    def _write_state(self,phase,data):
        row={'phase':phase,'pid':os.getpid(),'identity':identity(),'fault':self.fault,**data}
        tmp=self.state_path.with_suffix('.tmp')
        tmp.write_text(json.dumps(row,sort_keys=True)+'\n')
        os.replace(tmp,self.state_path)
        fd=os.open(self.state_path.parent,os.O_RDONLY|os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)

    def _load_sdk(self):
        raise RuntimeError('HOLD: production_sdk_load_not_implemented')

    def open(self):
        # Production open is deliberately unavailable: this prototype Owner
        # has no authenticated controller/ledger binding. Never expose the
        # archived SDK constructor through an unguarded local Unix socket.
        raise RuntimeError('HOLD: production_owner_open_not_implemented')

    def read(self, sid, sequence):
        raise RuntimeError('HOLD: production_owner_read_not_implemented')

    def close(self):
        if self.closed:
            return {'ok': self.fault is None, 'already_closed': True,
                    'fault': self.fault}
        try:
            if self.board is not None:
                self.board.close()
        except BaseException as exc:
            self.fault = self.fault or ('owner_close_uncertain:' + type(exc).__name__)
            # Cannot assert port or receiver release after close failure.
            self._write_event('owner_close_failed', {'fault': self.fault})
            self._write_state('fault', {'fd_open': None,
                                        'thread_exited': False})
            raise
        self.opened = False
        self.closed = True
        self._write_event('owner_closed', {'identity': identity(),
                                           'fault': self.fault})
        self._write_state('closed', {'fd_open': False})
        return {'ok': self.fault is None, 'closed': True, 'fault': self.fault}

    def handle(self, req):
        action=req.get('action') if isinstance(req,dict) else None
        if action=='open':return self.open()
        if action=='read_position_once':return self.read(req.get('servo_id'),req.get('sequence'))
        if action=='close':return self.close()
        if action=='status':return {'ok':True,'phase':'open' if self.opened else ('closed' if self.closed else 'parked'),'identity':identity(),'fd_open':self.opened,'fault':self.fault}
        raise ValueError('owner_action_invalid')

    def run(self):
        if self.sock_path.exists():
            raise RuntimeError('owner_socket_already_exists_no_unlink')
        server=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);server.bind(str(self.sock_path));os.chmod(self.sock_path,0o600);server.listen(1)
        try:
            while not self.closed:
                conn,_=server.accept()
                with conn:
                    data=conn.makefile('rb').readline(65537)
                    try:
                        req=json.loads(data);result=self.handle(req)
                    except BaseException as exc:
                        self.fault=self.fault or type(exc).__name__+':'+str(exc)
                        try:self._write_state('fault',{'fd_open':None,
                                                     'thread_exited':False})
                        except Exception:pass
                        result={'ok':False,'fault':self.fault}
                    conn.sendall(response(result))
        finally:
            server.close()
            try:self.sock_path.unlink()
            except FileNotFoundError:pass
            if self.opened:
                # No blind second close after a failed close; supervisor must
                # independently prove thread exit and fd release.
                self.fault=self.fault or 'owner_exit_cleanup_unverified'
                try:self._write_state('fault',{'fd_open':None,
                                              'thread_exited':False})
                except Exception:pass


def main():
    p=argparse.ArgumentParser();p.add_argument('--socket',required=True);p.add_argument('--state',required=True);a=p.parse_args()
    Owner(a.socket,a.state).run()

if __name__=='__main__':main()
