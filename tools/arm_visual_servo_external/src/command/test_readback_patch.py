"""Verify the deployed readback patch on the *installed* modules (no hardware)."""
import sys, types, queue
sys.path.insert(0, '/home/ubuntu/ros2_ws/install/ros_robot_controller/lib/python3.10/site-packages')

from ros_robot_controller.driver_owned_servo_readback import DriverOwnedServoReadback
import ros_robot_controller.ros_robot_controller_sdk as sdk

results = []
def check(name, cond, detail=''):
    results.append((name, bool(cond), detail))
    print(('PASS ' if cond else 'FAIL ') + name + ('  ' + detail if detail else ''))

class FakePort:
    write_timeout = 0.1
    def write(self, b): return len(b)

class FakeBoard:
    def __init__(self):
        self.port = FakePort()
        self.servo_read_lock = __import__('threading').Lock()

# --- 1. 闩锁自愈：write_fault 置位后，read() 必须清掉它并重试 ---
rb = DriverOwnedServoReadback(FakeBoard())
calls = []
def stub_read(servo_id, command, *, timeout_s=.3):
    calls.append((servo_id, command, rb.write_fault))
    return 'ok'
rb.reader = types.SimpleNamespace(read=stub_read)
rb.write_fault = True
rb.queue.put_nowait('stale')
out = rb.read(3, 0x05)
check('1a 闩锁后 read 不再抛异常', out == 'ok')
check('1b 闩锁被清除', rb.write_fault is False)
check('1c 重试时闩锁已是 False', calls and calls[0][2] is False)
check('1d 旧包被丢弃', rb.queue.qsize() == 0, f'qsize={rb.queue.qsize()}')

# --- 2. 队列溢出闩锁也要自愈 ---
rb2 = DriverOwnedServoReadback(FakeBoard())
rb2.reader = types.SimpleNamespace(read=lambda *a, **k: 'ok2')
rb2.overflow = True
out = rb2.read(4, 0x05)
check('2a overflow 闩锁后 read 可用', out == 'ok2')
check('2b overflow 被清除', rb2.overflow is False)

# --- 3. SDK 层：读异常绝不外抛（否则服务回调挂住） ---
board = object.__new__(sdk.Board)
board._diagnostic_readback = types.SimpleNamespace(
    read=lambda *a, **k: (_ for _ in ()).throw(RuntimeError('serial write session faulted')))
board._static_diagnostic_mode = False
try:
    got = board.bus_servo_read_and_unpack(3, 0x05, '<BBbh')
    check('3a 读异常变成返回 None', got is None, f'got={got!r}')
except Exception as exc:
    check('3a 读异常变成返回 None', False, f'抛出了 {exc!r}')

# --- 4. _uncertain（一次超时后永久不发送）也必须自愈 ---
class UncertainReader:
    """Mimics BoundedServoReader: a read-only ``session_uncertain`` property."""
    def __init__(self): self._uncertain = True; self.calls = 0
    @property
    def session_uncertain(self): return self._uncertain
    def read(self, servo_id, command, *, timeout_s=.3):
        self.calls += 1
        if self._uncertain:
            return 'session_uncertain_no_send'
        return 'ok4'
rb3 = DriverOwnedServoReadback(FakeBoard())
rb3.reader = UncertainReader()
check('4a 伪装：未打补丁前会一直拒读', rb3.reader.read(3, 0x05) == 'session_uncertain_no_send')
out = rb3.read(3, 0x05)
check('4b _uncertain 被重置并真正发送', out == 'ok4', f'returned={out!r}')
check('4c 重置后 _uncertain 为 False', rb3.reader._uncertain is False)

ok = sum(1 for _, c, _ in results if c)
print(f'\n{ok}/{len(results)} 通过')
sys.exit(0 if ok == len(results) else 1)
