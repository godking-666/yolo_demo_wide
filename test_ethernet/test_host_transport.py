"""Loopback-only tests: exercise the real host worker with lossy UDP traffic."""
from pathlib import Path
import socket
import sys
import threading
import time
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from ethernet_transport import EthernetSerial, EthernetReset, encode, decode, HELLO, HELLO_ACK, DATA, ACK


class Peer:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.settimeout(.01)
        self.port = self.sock.getsockname()[1]
        self.stop = False
        self.epoch = 1
        self.expected = 0
        self.received = bytearray()
        self.session = None
        self.addr = None
        self.drop_first = True
        self.duplicates = 0
        self.acks = []
        self.reset_on_data = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def send(self, kind, seq=0, ack=None, body=b'', session=None, epoch=None):
        self.sock.sendto(encode(kind, self.session if session is None else session,
                              seq, self.expected if ack is None else ack,
                              self.epoch if epoch is None else epoch, body), self.addr)

    def run(self):
        while not self.stop:
            try:
                raw, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            msg = decode(raw)
            if not msg:
                continue
            kind, session, seq, ack, epoch, body = msg
            self.addr, self.session = addr, session
            if kind == HELLO:
                self.send(HELLO_ACK)
            elif kind == DATA and epoch == self.epoch:
                if self.reset_on_data:
                    self.reset_on_data = False
                    self.epoch += 1
                    self.expected = 0
                    self.send(HELLO_ACK)
                    continue
                if seq == self.expected:
                    self.received.extend(body)
                    self.expected = (self.expected+1) & 0xffffffff
                else:
                    self.duplicates += 1
                if self.drop_first:
                    self.drop_first = False
                    continue
                self.send(ACK)
            elif kind == ACK:
                self.acks.append(ack)

    def close(self):
        self.stop = True
        self.thread.join(1)
        self.sock.close()


def wait_for(predicate, timeout=2):
    until = time.monotonic()+timeout
    while not predicate():
        if time.monotonic() > until:
            raise AssertionError('condition timed out')
        time.sleep(.005)


class Tests(unittest.TestCase):
    def setUp(self):
        self.peer = Peer()
        self.host = EthernetSerial('127.0.0.1', self.peer.port, retry=.015,
                                   hello_interval=.05, write_timeout=1, timeout=.03,
                                   receive_limit=2000)
        wait_for(lambda: self.host.connected)

    def tearDown(self):
        self.host.close()
        self.peer.close()

    def test_model_chunks_and_lost_ack(self):
        data = bytes(range(256))*330  # larger than current ordinary firmware
        self.assertEqual(self.host.write(data), len(data))
        self.assertEqual(bytes(self.peer.received), data)
        self.assertGreaterEqual(self.peer.duplicates, 1)

    def test_wrong_session_epoch_order_and_duplicate(self):
        self.peer.send(DATA, body=b'wrong', session=self.host.session ^ 1)
        self.peer.send(DATA, body=b'wrong', epoch=2)
        self.peer.send(DATA, seq=1, body=b'out of order')
        self.peer.send(DATA, body=b'BOOT\n')
        self.peer.send(DATA, body=b'BOOT\n')
        wait_for(lambda: self.host.in_waiting == 5)
        self.assertEqual(self.host.read(100), b'BOOT\n')
        self.assertEqual(self.host.read(100), b'')
        wait_for(lambda: 1 in self.peer.acks)

    def test_host_receive_backpressure(self):
        self.peer.send(DATA, seq=0, body=b'a'*1000)
        wait_for(lambda: self.host.in_waiting == 1000)
        self.peer.send(DATA, seq=1, body=b'b'*1000)
        wait_for(lambda: self.host.in_waiting == 2000)
        self.peer.send(DATA, seq=2, body=b'c')
        time.sleep(.03)
        self.assertEqual(self.host.in_waiting, 2000)
        self.assertEqual(self.host.read(2000), b'a'*1000+b'b'*1000)
        self.peer.send(DATA, seq=2, body=b'c')
        wait_for(lambda: self.host.in_waiting == 1)
        self.assertEqual(self.host.read(10), b'c')

    def test_reset_drops_stale_bytes_and_restarts_sequence(self):
        self.peer.send(DATA, body=b'stale')
        wait_for(lambda: self.host.in_waiting == 5)
        generation = self.host.reset_generation
        self.peer.epoch += 1
        self.peer.expected = 0
        wait_for(lambda: self.host.reset_generation != generation)
        self.assertEqual(self.host.in_waiting, 0)
        self.peer.send(DATA, seq=0, body=b'BOOT\n')
        wait_for(lambda: self.host.in_waiting == 5)
        self.assertEqual(self.host.read(10), b'BOOT\n')
        self.assertEqual(self.host.last_read_generation, generation+1)

    def test_reset_during_upload_is_not_silently_retried(self):
        self.peer.reset_on_data = True
        with self.assertRaises(EthernetReset):
            self.host.write(b'YFW1'+b'x'*1200)

    def test_packet_lengths(self):
        self.assertIsNone(decode(encode(DATA, 1, body=b'x')[:-1]))
        self.assertIsNone(decode(encode(ACK, 1)+b'x'))
        self.assertIsNone(decode(encode(DATA, 1)))


if __name__ == '__main__':
    unittest.main(verbosity=2)
