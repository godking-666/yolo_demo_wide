"""YNET v1 reliable UDP byte stream; no third-party Python packages required.

One host session owns the FPGA until KEY0. Data is stop-and-wait in each
direction; acknowledgements mean bounded transport acceptance, not DDR CRC.
"""
import secrets
import socket
import struct
import threading
import time

HEADER = struct.Struct('!4sBBHIIII')
HELLO, DATA, ACK, HELLO_ACK = 1, 2, 3, 4
MAX_BODY = 1000
MASK = 0xffffffff


class EthernetError(OSError):
    pass


class EthernetReset(EthernetError):
    pass


def encode(kind, session, seq=0, ack=0, epoch=0, body=b''):
    if len(body) > MAX_BODY:
        raise ValueError('YNET packet body exceeds 1000 bytes')
    return HEADER.pack(b'YNET', 1, kind, len(body), session, seq, ack, epoch) + body


def decode(packet):
    if len(packet) < HEADER.size or len(packet) > HEADER.size + MAX_BODY:
        return None
    magic, version, kind, length, session, seq, ack, epoch = HEADER.unpack_from(packet)
    if magic != b'YNET' or version != 1 or len(packet) != HEADER.size + length:
        return None
    if kind not in (HELLO, DATA, ACK, HELLO_ACK) or (kind == DATA) != (length > 0):
        return None
    return kind, session, seq, ack, epoch, packet[HEADER.size:]


class EthernetSerial:
    """Serial-like read/write API backed by a separately serviced UDP socket.

    The worker keeps receiving/ACKing image and log packets while write() sends
    a large model. On KEY0 it clears stale bytes and increments reset_generation.
    A reset during write fails explicitly; it never splices two uploads together.
    """
    def __init__(self, host, port=8000, timeout=0.05, write_timeout=10.0,
                 retry=0.05, hello_interval=0.25, receive_limit=4*1024*1024,
                 bind_host='', bind_port=0):
        self.timeout = timeout
        self.write_timeout = write_timeout
        self.retry = retry
        self.hello_interval = hello_interval
        self.receive_limit = receive_limit
        self.session = secrets.randbits(32) or 1
        self.epoch = None
        self.reset_generation = 0
        self.last_read_generation = 0
        self.connected = False
        self._cv = threading.Condition()
        self._write_lock = threading.Lock()
        self._buffer = bytearray()
        self._tx_seq = self._rx_seq = 0
        self._pending = None
        self._last_send = self._last_hello = 0.0
        self._closed = False
        self._error = None
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((bind_host, bind_port))
        self._socket.connect((host, port))  # OS filters datagrams from other peers.
        self._socket.settimeout(min(0.01, retry))
        self.local_address = self._socket.getsockname()
        self._thread = threading.Thread(target=self._service, name='ynet', daemon=True)
        self._thread.start()

    def _send(self, packet):
        try:
            self._socket.send(packet)
        except (ConnectionRefusedError, ConnectionResetError):
            # A board which is reconfiguring/booting may temporarily be absent.
            pass

    def _service(self):
        try:
            while True:
                with self._cv:
                    if self._closed:
                        return
                    now = time.monotonic()
                    if now - self._last_hello >= self.hello_interval:
                        self._send(encode(HELLO, self.session))
                        self._last_hello = now
                    if self.connected and self._pending is not None and now-self._last_send >= self.retry:
                        self._send(encode(DATA, self.session, self._tx_seq, self._rx_seq,
                                          self.epoch, self._pending))
                        self._last_send = now
                try:
                    raw = self._socket.recv(2048)
                except (socket.timeout, ConnectionRefusedError, ConnectionResetError):
                    continue
                message = decode(raw)
                if message is None:
                    continue
                kind, session, seq, ack, epoch, body = message
                if session != self.session or kind == HELLO:
                    continue
                with self._cv:
                    if kind == HELLO_ACK:
                        if not epoch:
                            continue
                        if self.epoch is not None and epoch != self.epoch:
                            # KEY0 epochs advance modulo 2^32. A delayed HELLO
                            # reply from before reset must never roll us back.
                            # Restart the host after reconfiguring/power-cycling
                            # the FPGA, which resets its epoch counter itself.
                            if ((epoch-self.epoch) & MASK) >= 0x80000000:
                                continue
                        if self.epoch != epoch:
                            # Only the handshake can establish a new generation.
                            self._tx_seq = self._rx_seq = 0
                            self._pending = None
                            self._buffer.clear()
                            self.reset_generation += 1
                            self.epoch = epoch
                        self.connected = True
                        self._cv.notify_all()
                        continue
                    if not self.connected or epoch != self.epoch:
                        continue
                    if self._pending is not None and ack == ((self._tx_seq+1) & MASK):
                        self._pending = None
                        self._tx_seq = ack
                        self._cv.notify_all()
                    if kind == DATA:
                        if seq == self._rx_seq and len(self._buffer)+len(body) <= self.receive_limit:
                            self._buffer.extend(body)
                            self._rx_seq = (self._rx_seq+1) & MASK
                            self._cv.notify_all()
                        # Duplicate/out-of-order/full buffer: ACK only what we have.
                        self._send(encode(ACK, self.session, 0, self._rx_seq, self.epoch))
        except OSError as exc:
            with self._cv:
                if not self._closed:
                    self._error = exc
                self._cv.notify_all()

    def _check(self):
        if self._error:
            raise EthernetError(str(self._error)) from self._error
        if self._closed:
            raise EthernetError('network transport is closed')

    def read(self, size=1):
        deadline = time.monotonic() + self.timeout
        with self._cv:
            while not self._buffer:
                self._check()
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    self.last_read_generation = self.reset_generation
                    return b''
                self._cv.wait(remaining)
            result = bytes(self._buffer[:size])
            del self._buffer[:size]
            self.last_read_generation = self.reset_generation
            return result

    def write(self, data, expected_generation=None):
        data = bytes(data)
        with self._write_lock:
            deadline = time.monotonic()+self.write_timeout
            with self._cv:
                if expected_generation is not None and expected_generation != self.reset_generation:
                    raise EthernetReset('FPGA reset after the request was read; stale response cancelled')
                while not self.connected:
                    self._check()
                    remaining = deadline-time.monotonic()
                    if remaining <= 0:
                        raise EthernetError('no YNET handshake; check link, static IP and FPGA build')
                    self._cv.wait(remaining)
                if expected_generation is not None and expected_generation != self.reset_generation:
                    raise EthernetReset('FPGA reset before upload; stale response cancelled')
                generation = self.reset_generation
            for offset in range(0, len(data), MAX_BODY):
                with self._cv:
                    self._check()
                    if generation != self.reset_generation:
                        raise EthernetReset('FPGA reset during upload; reset KEY0 and restart host')
                    self._pending = data[offset:offset+MAX_BODY]
                    self._last_send = 0.0
                    deadline = time.monotonic()+self.write_timeout
                    while self._pending is not None:
                        self._check()
                        if generation != self.reset_generation:
                            raise EthernetReset('FPGA reset during upload; partial upload cancelled')
                        remaining = deadline-time.monotonic()
                        if remaining <= 0:
                            self._error = EthernetError('YNET ACK timeout; reset KEY0 before retrying an upload')
                            raise self._error
                        self._cv.wait(min(remaining, self.retry))
                    if generation != self.reset_generation:
                        raise EthernetReset('FPGA reset during upload; partial upload cancelled')
        return len(data)

    def flush(self):
        # write() only returns after all chunks have been acknowledged.
        self._check()

    def close(self):
        with self._cv:
            self._closed = True
            self._cv.notify_all()
        self._thread.join(timeout=1.0)
        self._socket.close()

    @property
    def in_waiting(self):
        with self._cv:
            return len(self._buffer)
