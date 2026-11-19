"""Actual archived v4 SDK static Owner, fake serial only. No device IO."""
import hashlib
import importlib.util
import queue
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
import types
from unittest.mock import patch

from arm_visual_servo_external.protocol.bounded_servo_readonly import POSITION, encode_query
from arm_visual_servo_external.protocol.bus_owner import frame
from arm_visual_servo_external.runtime.journal import DurableJournal
from arm_visual_servo_external.protocol.sdk_overlay import make_overlay_class
from arm_visual_servo_external.runtime.session_ledger import SessionLedger
from arm_visual_servo_external.protocol.static_owner import StaticReadOnce
from arm_visual_servo_external.protocol.static_read_acceptance import audit_static_reads

SDK=Path('/ws/docs/真机/tmp/data/servo_driver_candidate_v4/candidate/ros_robot_controller/ros_robot_controller_sdk.py')
HASH='796a0e1be543a1cc81b580db4526aad8c78c641ab24fd3220f5848bdf580141f'

class WireCheckingSerial:
    def __init__(self,*args,**kwargs):self.incoming=queue.Queue();self.writes=[];self.timeout=.03;self.is_open=False;self.close_count=0
    def setPort(self,p):self.port=p
    def open(self):self.is_open=True
    def write(self,b):
        b=bytes(b);self.writes.append(b)
        if len(b)!=7:raise AssertionError('read-only query length')
        if b[2:4]!=bytes((5,2)):raise AssertionError('only BUS_SERVO position read')
        if b[4]!=POSITION or b[5] not in (1,2,3,4,5,6):raise AssertionError('no write/motion/offset command')
        body=struct.pack('<BBbh',b[5],POSITION,0,600+b[5]);self.incoming.put(frame(5,body));return len(b)
    def read(self):
        try:return self.incoming.get(timeout=self.timeout)
        except queue.Empty:return b''
    def cancel_read(self):self.incoming.put(b'')
    def close(self):self.close_count+=1;self.is_open=False


def run(output_dir):
    root=Path(output_dir);root.mkdir(mode=0o700,exist_ok=False)
    state=root/'bus-state';SessionLedger.provision(state,bus_id='STATIC-FAKE-BUS')
    result={}
    with SessionLedger(state,bus_id='STATIC-FAKE-BUS') as ledger:
        session='sdk-six-read';auth='TEST-ONLY-NOT-AUTH'
        ledger.begin(session_id=session,authorization_id=auth)
        temp=tempfile.TemporaryDirectory(dir=root);j=None;board=None
        try:
            j=DurableJournal(Path(temp.name)/'journal',authorization_id=auth,boot_id='synthetic-test-boot')
            assert hashlib.sha256(SDK.read_bytes()).hexdigest()==HASH
            serial=types.ModuleType('serial');serial.Serial=WireCheckingSerial
            with patch.dict(sys.modules,{'serial':serial}):
                spec=importlib.util.spec_from_file_location('static_accept_sdk',SDK);sdk=importlib.util.module_from_spec(spec);spec.loader.exec_module(sdk)
                board=make_overlay_class(sdk.Board)(device='/fake-serial-object')
                board.enable_reception(True)
                preflight={'accepted':True,'static_reads_allowed':True,'mode':'static_read_only','hardware_io_allowed':False,'motion_enabled':False,'auto_resume_allowed':False,'reasons':[]}
                owner=StaticReadOnce(board.external_transport,journal=j,ledger=ledger,session_id=session,authorization_id=auth,boot_id='synthetic-test-boot',owner_pid=777,preflight=lambda:dict(preflight),synthetic=True,query_timeout_s=.2)
                outcome=owner.run();records=outcome['records']
                acceptance=audit_static_reads(records,boot_id='synthetic-test-boot',owner_pid=777,session_id=session)
                board.close();thread_exited=not board._external_thread.is_alive();port_closed=not board.port.is_open;count=board.port.close_count
                wire=[x.hex() for x in board.port.writes]
            assert outcome['status']=='STATIC_RECORDS_ACCEPTED_PENDING_CLOSE' and acceptance['accepted']
            assert len(wire)==6 and [r['servo_id'] for r in records]==[6,5,4,3,2,1]
            assert thread_exited and port_closed and count==1
            j.close();j=None
            result={'scenario':'archived_v4_static_position_only','status':'FAKE_STATIC_READ_PASSED','synthetic':True,'wire_frames_hex':wire,'query_ids':[r['servo_id'] for r in records],'values':[r['value'] for r in records],'structural_audit':acceptance,'receiver_thread_exited':thread_exited,'fake_port_closed':port_closed,'fake_port_close_count':count,'journal_records':len(DurableJournal.inspect(Path(temp.name)/'journal')['records']),'real_hardware_acceptance':False,'robot_contacted':False,'physical_serial_opened':False,'production_preflight_passed':False,'motion_sent':False,'offset_commands_sent':False,'hardware_sample_freshness_proven':False}
            # Only this wrapper acts as supervisor: close observed, fd released
            # in fake process, record completion; StaticReadOnce cannot do so.
            ledger.finish()
        except BaseException as e:
            if board is not None:
                try:board.close()
                except Exception:pass
            if j is not None:
                try:j.close()
                except Exception:pass
            if ledger.active:
                try:ledger.finish(fault='static_fake_acceptance:'+type(e).__name__)
                except Exception:pass
            result={'scenario':'archived_v4_static_position_only','status':'HOLD','error':repr(e),'synthetic':True,'robot_contacted':False,'physical_serial_opened':False,'motion_sent':False}
        finally:temp.cleanup()
    (root/'result.json').write_text(__import__('json').dumps(result,indent=2)+'\n')
    return result

if __name__=='__main__':
    import argparse,json
    p=argparse.ArgumentParser();p.add_argument('--output-dir',required=True);a=p.parse_args();print(json.dumps(run(a.output_dir),indent=2))
