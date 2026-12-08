"""Independent regression cases found during integration review (loopback only)."""
import time
import unittest
from test_host_transport import Peer, wait_for
from ethernet_transport import EthernetSerial, HELLO_ACK, DATA


class TransportReview(unittest.TestCase):
    def test_delayed_old_hello_ack_cannot_roll_back_epoch(self):
        peer = Peer()
        host = EthernetSerial('127.0.0.1', peer.port, retry=.015,
                              hello_interval=.05, timeout=.03)
        try:
            wait_for(lambda: host.connected)
            # Control handshakes explicitly so another heartbeat cannot hide
            # an old-epoch rollback before the assertion observes it.
            with host._cv:
                host.hello_interval = 60
                host._last_hello = time.monotonic()
            peer.epoch = 2
            peer.expected = 0
            peer.send(HELLO_ACK)
            wait_for(lambda: host.epoch == 2)
            peer.send(DATA, seq=0, body=b'new epoch output')
            wait_for(lambda: host.in_waiting == len(b'new epoch output'))
            generation = host.reset_generation
            # A packet already in a queue before KEY0 can arrive after the
            # new HELLO_ACK. It must not erase the fresh generation's bytes.
            peer.send(HELLO_ACK, epoch=1)
            time.sleep(.05)
            self.assertEqual(host.epoch, 2)
            self.assertEqual(host.reset_generation, generation)
            self.assertEqual(host.read(100), b'new epoch output')
        finally:
            host.close()
            peer.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
