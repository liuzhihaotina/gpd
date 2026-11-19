"""Static audit of archived SDK lifecycle behavior; never imports or executes SDK.

No serial/device/process/ROS operations. Produces evidence for runtime
supervisor design, not permission to instantiate Board.
"""
import ast
import hashlib
from pathlib import Path


def _source(path):
    p=Path(path); text=p.read_text(); return p,text,ast.parse(text),hashlib.sha256(text.encode()).hexdigest()


def audit_sdk(path):
    p,text,tree,digest=_source(path); result={
        'schema':'external-owner-sdk-lifecycle-audit-v1','path':str(p),'sha256':digest,
        'import_or_execution_performed':False,'serial_open_side_effects':[],
        'thread_lifecycle':{},'close_paths':{},'bus_write_paths':[],
        'safe_external_transition_ready':False,'reasons':[]}
    board=None; recv=None
    for n in ast.walk(tree):
        if isinstance(n,ast.ClassDef) and n.name=='Board': board=n
        if isinstance(n,ast.FunctionDef) and n.name=='recv_task': recv=n
    if board is None: result['reasons'].append('Board_class_missing');return result
    init=next((n for n in board.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) and n.name=='__init__'),None)
    if init is None: result['reasons'].append('Board_init_missing')
    else:
        for n in ast.walk(init):
            if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='Serial':
                result['serial_open_side_effects'].append({'kind':'serial_constructor','line':n.lineno})
            if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='open':
                result['serial_open_side_effects'].append({'kind':'port_open','line':n.lineno})
            if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='start':
                result['thread_lifecycle']['constructor_starts_thread']=True;result['thread_lifecycle']['start_line']=n.lineno
        result['thread_lifecycle'].setdefault('constructor_starts_thread',False)
    if recv is None: result['reasons'].append('recv_task_missing')
    else:
        loops=[n for n in ast.walk(recv) if isinstance(n,ast.While)]
        infinite=any(isinstance(n.test,ast.Constant) and n.test.value is True for n in loops)
        result['thread_lifecycle'].update({'recv_task_found':True,'infinite_loop':infinite,'recv_task_line':recv.lineno})
        if infinite: result['reasons'].append('receiver_thread_has_no_stop_condition')
        closes=[n for n in ast.walk(recv) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='close']
        result['close_paths']={'close_calls_in_recv_task':len(closes),'close_lines':[n.lineno for n in closes], 'reachable_after_infinite_loop':False if infinite else None}
        if infinite and closes: result['reasons'].append('port_close_after_nonterminating_loop_unreachable')
    for n in ast.walk(tree):
        if isinstance(n,ast.FunctionDef) and n.name in ('buf_write','bus_servo_set_position','bus_servo_set_offset','bus_servo_save_offset','bus_servo_stop'):
            result['bus_write_paths'].append({'function':n.name,'line':n.lineno})
    if result['serial_open_side_effects']: result['reasons'].append('constructor_opens_device')
    result['safe_external_transition_ready']=not result['reasons']
    return result


def write_audit(path, output):
    import json
    result=audit_sdk(path);Path(output).write_text(json.dumps(result,indent=2)+'\n');return result
