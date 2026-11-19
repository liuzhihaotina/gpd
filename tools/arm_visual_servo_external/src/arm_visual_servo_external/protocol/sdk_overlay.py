"""Opt-in SDK overlay; original SDK class/files remain unchanged.

This class is not a production launcher. The archived Board constructor opens
its configured port and starts a dynamic receive thread; a real supervisor must
own the transition and prove shutdown/FD release before using this overlay.
"""
import math
import queue
import threading
import time
from arm_visual_servo_external.protocol.bounded_servo_readonly import Packet, encode_query


def checksum_crc8(data):
    crc=0
    for byte in bytes(data):
        crc ^= byte
        for _ in range(8):
            crc=(crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc


class OwnedTransport:
    def __init__(self, board, *, clock=time.monotonic):
        self.board, self.clock = board, clock
        self.queue = queue.Queue(maxsize=64)
        self.lock = threading.Lock()
        self.fault = None
        self.board.port.write_timeout = .1

    def on_payload(self, data):
        try:
            self.queue.put_nowait(Packet(bytes(data), self.clock()))
        except queue.Full:
            self.fault = 'receive_overflow'

    def receive(self, timeout):
        if self.fault: raise RuntimeError(self.fault)
        try:
            packet=self.queue.get_nowait() if timeout == 0 else self.queue.get(timeout=timeout)
        except queue.Empty as exc:
            if self.fault: raise RuntimeError(self.fault) from exc
            raise TimeoutError('no reply') from exc
        # A receiver failure/CRC error can arrive while this consumer blocks.
        if self.fault: raise RuntimeError(self.fault)
        return packet

    def send_query(self, command, servo_id, deadline):
        self.write(encode_query(servo_id, command), deadline)

    def write(self, data, deadline):
        if not math.isfinite(deadline): raise ValueError('finite deadline required')
        if not self.lock.acquire(timeout=max(0., deadline-self.clock())):
            raise TimeoutError('write lock')
        try:
            if self.fault: raise RuntimeError(self.fault)
            remaining=deadline-self.clock()
            if remaining<=0: raise TimeoutError('deadline before write')
            self.board.port.write_timeout=min(.1,remaining)
            try:
                if self.board.port.write(bytes(data)) != len(data): raise OSError('partial write')
                if self.clock()>deadline: raise TimeoutError('write exceeded deadline')
            except Exception as exc:
                self.fault='write_uncertain: '+repr(exc); raise
        finally:
            self.lock.release()


def make_overlay_class(sdk_board_class):
    """Create scoped overlay. Constructor still opens SDK port; caller owns risk."""
    sdk_globals=getattr(sdk_board_class.__init__, '__globals__', {})
    PacketControllerState=sdk_globals.get('PacketControllerState')
    PacketFunction=sdk_globals.get('PacketFunction')
    checksum_crc8=sdk_globals.get('checksum_crc8', globals()['checksum_crc8'])

    class ExternalOwnedBoard(sdk_board_class):
        def __init__(self,*args,**kwargs):
            if kwargs.get('diagnostic_readback'):
                raise ValueError('cannot combine two bus reader owners')
            self._external_stop=threading.Event()
            self._external_ready=threading.Event()
            self._external_done=threading.Event()
            self._external_thread=None
            self._external_close_lock=threading.Lock()
            self._external_closed=False
            self._external_cleanup_fault=None
            self._external_parser_byte=self._parse_byte
            self.external_transport=None
            try:
                super().__init__(*args,**kwargs)
                if self.enable_recv: raise RuntimeError('SDK receive thread unexpectedly active during setup')
                self.external_transport=OwnedTransport(self)
                # Limit read blocking independently of the request/write deadline.
                self.port.timeout=.05
                self._external_ready.set()
            except BaseException as exc:
                self._abort_partial_init()
                if self._external_cleanup_fault is not None:
                    raise RuntimeError('constructor cleanup uncertain: ' +
                                       self._external_cleanup_fault) from exc
                raise

        def _receiver_fault(self, reason):
            if self.external_transport is not None:
                self.external_transport.fault=self.external_transport.fault or reason
            self.enable_recv=False
            self._external_stop.set()

        def _abort_partial_init(self):
            """Best-effort constructor rollback; never writes stop/torque bytes."""
            self.enable_recv=False
            self._external_stop.set()
            port=getattr(self,'port',None)
            cancel=getattr(port,'cancel_read',None)
            if cancel is not None:
                try: cancel()
                except BaseException as exc:
                    self._external_cleanup_fault='cancel_read_failed: '+repr(exc)
            thread=getattr(self,'_external_thread',None)
            if thread is not None and thread is not threading.current_thread():
                try: thread.join(timeout=.5)
                except BaseException as exc:
                    self._external_cleanup_fault='receiver_join_failed: '+repr(exc)
            if thread is not None and thread.is_alive():
                self._external_cleanup_fault='constructor_receiver_shutdown_timeout'
                if self.external_transport is not None:
                    self.external_transport.fault=self._external_cleanup_fault
                return
            if port is not None:
                try:
                    port.close()
                    self._external_closed=True
                except BaseException as exc:
                    self._external_cleanup_fault='port_close_failed: '+repr(exc)

        def _parse_byte(self, dat):
            if self._external_stop.is_set():
                return
            if PacketControllerState is None or PacketFunction is None:
                raise RuntimeError('SDK parser symbols unavailable')
            if self.state == PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1:
                if dat == 0xAA: self.state=PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE2
            elif self.state == PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE2:
                self.state=(PacketControllerState.PACKET_CONTROLLER_STATE_FUNCTION if dat==0x55 else PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1)
            elif self.state == PacketControllerState.PACKET_CONTROLLER_STATE_FUNCTION:
                if dat < int(PacketFunction.PACKET_FUNC_NONE):
                    self.frame=[dat,0];self.state=PacketControllerState.PACKET_CONTROLLER_STATE_LENGTH
                else:self.frame=[];self.state=PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1
            elif self.state == PacketControllerState.PACKET_CONTROLLER_STATE_LENGTH:
                self.frame[1]=dat;self.recv_count=0
                self.state=(PacketControllerState.PACKET_CONTROLLER_STATE_CHECKSUM if dat==0 else PacketControllerState.PACKET_CONTROLLER_STATE_DATA)
            elif self.state == PacketControllerState.PACKET_CONTROLLER_STATE_DATA:
                self.frame.append(dat);self.recv_count+=1
                if self.recv_count>=self.frame[1]:self.state=PacketControllerState.PACKET_CONTROLLER_STATE_CHECKSUM
            elif self.state == PacketControllerState.PACKET_CONTROLLER_STATE_CHECKSUM:
                if checksum_crc8(bytes(self.frame))==dat:
                    try: func=PacketFunction(self.frame[0])
                    except ValueError: func=None
                    if func in self.parsers:self.parsers[func](bytes(self.frame[2:]))
                else:
                    self._receiver_fault('crc_error')
                self.state=PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1

        def recv_task(self):
            self._external_thread=threading.current_thread()
            try:
                while not self._external_stop.is_set():
                    if not self._external_ready.wait(.01):
                        continue
                    if self.enable_recv:
                        data=self.port.read()
                        if self._external_stop.is_set():
                            break
                        for dat in data:
                            if self._external_stop.is_set(): break
                            self._external_parser_byte(dat)
                    else:
                        self._external_stop.wait(.01)
            except Exception as exc:
                self._receiver_fault('receiver_failed: '+repr(exc))
            finally:
                self._external_done.set()

        def packet_report_serial_servo(self,data):
            if self.external_transport is None: raise RuntimeError('external receive not ready')
            self.external_transport.on_payload(data)

        def enable_reception(self,enable=True):
            if type(enable) is not bool: raise ValueError('boolean reception flag required')
            if self._external_stop.is_set(): raise RuntimeError('external board closed or faulted')
            if self.external_transport.fault: raise RuntimeError(self.external_transport.fault)
            self.enable_recv=enable

        def close(self):
            """Stop reception before port close. Never emits stop/torque/motion.

            A stuck reader leaves a latched fault and raises: do not hand off
            this device until a separate supervisor proves fd/process release.
            """
            with self._external_close_lock:
                if self._external_closed:
                    return
                transport=self.external_transport
                if not transport.lock.acquire(timeout=.2):
                    transport.fault='close_write_lock_timeout'
                    raise TimeoutError(transport.fault)
                try:
                    transport.fault=transport.fault or 'owner_closed'
                    self.enable_recv=False
                    self._external_stop.set()
                    cancel=getattr(self.port,'cancel_read',None)
                    if cancel is not None:
                        cancel()
                    thread=self._external_thread
                    if thread is not None:
                        if thread is threading.current_thread():
                            raise RuntimeError('receiver cannot join itself')
                        thread.join(timeout=.5)
                        if thread.is_alive():
                            transport.fault='receiver_shutdown_timeout'
                            raise TimeoutError(transport.fault)
                    self.port.close()
                    self._external_closed=True
                except BaseException:
                    transport.fault=transport.fault or 'owner_close_failed'
                    raise
                finally:
                    transport.lock.release()

        def buf_write(self,*args,**kwargs): raise RuntimeError('inherited commands disabled; use bounded owner')
        def bus_servo_read_and_unpack(self,*args,**kwargs): raise RuntimeError('legacy blocking reads disabled')
        def bus_servo_read_diagnostic(self,*args,**kwargs): raise RuntimeError('use single external owner reader only')

    return ExternalOwnedBoard
