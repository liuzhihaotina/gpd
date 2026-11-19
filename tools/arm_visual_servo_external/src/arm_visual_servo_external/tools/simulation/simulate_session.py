"""Offline simulation only: synthetic observation -> proposal -> fake bus.

No serial/SDK imports, no hardware fallback. No CLI option for live transport.
"""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import struct
import numpy as np
from arm_visual_servo_external.protocol.bounded_servo_readonly import Packet
from arm_visual_servo_external.protocol.bus_owner import BusOwner
from arm_visual_servo_external.runtime.journal import DurableJournal
from arm_visual_servo_external.vision.visual_gate import ImageStepGate, Observation


class SimulationClock:
    def __init__(self): self.value = 100.
    def __call__(self): return self.value
    def advance(self, seconds): self.value += seconds


class SimulationBus:
    def __init__(self, clock):
        self.clock = clock
        self.positions = {i:500 for i in range(1,7)}
        self.pending = None
        self.commands = []
        self.drop_replies = False

    def send_query(self, command, sid, deadline):
        if not self.drop_replies:
            self.clock.advance(.005)
            self.pending = Packet(struct.pack('<BBbh',sid,command,0,self.positions[sid]), self.clock())

    def receive(self, timeout):
        if self.pending is not None:
            value,self.pending = self.pending,None
            return value
        self.clock.advance(timeout)
        raise TimeoutError()

    def write(self, data, deadline):
        payload = data[4:-1]
        self.commands.append(bytes(data).hex())
        for k in range(payload[3]):
            sid,value = struct.unpack_from('<BH',payload,4+3*k)
            self.positions[sid] = value


def run_simulation(directory, *, scenario='improve'):
    if scenario not in ('improve','lost_target','worsen','read_timeout'):
        raise ValueError('unknown simulation scenario')
    root = Path(directory)
    clock = SimulationClock()
    journal = DurableJournal(root,authorization_id='OFFLINE-SIMULATION-ONLY',boot_id='fake',clock=clock)
    bus = SimulationBus(clock)
    try:
        owner = BusOwner(bus,clock=clock,journal=journal)
        gate = ImageStepGate(clock=clock)
        before = Observation(clock(),(10.,-8.),'synthetic-reference',True,True,.99)
        proposal = gate.propose(before,np.eye(2)*2,[6,5],model_reference_id='synthetic-reference')
        journal.append('synthetic_visual_proposal',proposal)
        state = owner.snapshot()
        # Simulation preconditions ONLY; never evidence of real clearance.
        owner.arm_once(live_enabled=True,runtime_identity_verified=True,
                       exclusive_owner_verified=True,publishers_quiesced=True,clearance_verified=True)
        command = owner.step(state,proposal['deltas'])
        clock.advance(command['duration_s']+.1)
        if scenario == 'read_timeout':bus.drop_replies=True
        a = owner.snapshot();clock.advance(.15);b = owner.snapshot()
        owner.confirm_arrival([a,b])
        after_error=np.asarray(before.error_xy_px)+(np.eye(2)*2)@np.array([proposal['deltas'].get(i,0) for i in (6,5)])
        if scenario == 'worsen':after_error=[20.,20.]
        after = replace(before,stamp=clock(),error_xy_px=tuple(after_error),target_visible=scenario!='lost_target')
        try:
            assessment=gate.assess(before,after,sent_monotonic=command['sent_monotonic'])
        except ValueError:
            assessment={'improved':False,'hold_reason':gate.hold_reason,'automatic_return_allowed':False,'grasp_ready':False}
        journal.append('synthetic_visual_assessment',assessment)
        result={'scenario':scenario,'status':'assessed','assessment':assessment,
                'fake_motion_count':len(bus.commands),'serial_device_opened':False,
                'robot_contacted':False,'automatic_grasp_allowed':False,
                'observation_is_synthetic':True,'controller_loop_is_single_step':True}
    except Exception as exc:
        result={'scenario':scenario,'status':'fault_stopped','error':repr(exc),
                'fake_motion_count':len(bus.commands),'serial_device_opened':False,
                'robot_contacted':False,'automatic_grasp_allowed':False}
        try:journal.append('simulation_fault',result)
        except Exception:pass
    finally:
        journal.close()
    result['journal_inspection']=DurableJournal.inspect(root)
    (root/'simulation_result.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--scenario',choices=('improve','lost_target','worsen','read_timeout'),default='improve')
    a=p.parse_args();r=run_simulation(a.output_dir,scenario=a.scenario)
    print(json.dumps({k:v for k,v in r.items() if k!='journal_inspection'},indent=2))
