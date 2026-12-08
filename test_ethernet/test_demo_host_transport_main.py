"""Run the real demo_host.main parser with a scripted, non-network transport."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch
import zlib
import builtins

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / 'tools'))
import demo_host
from ethernet_transport import EthernetReset


class ScriptedTransport:
    def __init__(self, testcase, events):
        self.testcase = testcase
        self.events = iter(events)
        self.last_read_generation = 0
        self.reset_generation = 0
        self.epoch = None
        self.writes = []
        self.closed = False

    def read(self, size):
        try:
            generation, epoch, data, expected_writes = next(self.events)
        except StopIteration:
            raise KeyboardInterrupt
        self.testcase.assertEqual(len(self.writes), expected_writes,
                                  'unexpected upload before next scripted read')
        self.last_read_generation = self.reset_generation = generation
        self.epoch = epoch
        return data

    def write(self, data, expected_generation=None):
        if expected_generation is not None and expected_generation != self.reset_generation:
            raise EthernetReset('stale application request after FPGA reset')
        self.writes.append((self.reset_generation, bytes(data)))
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.closed = True


class DemoHostMainReview(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model_a = PROJECT / 'sim_work_20261112/full/models/fruit4_wood/model.bin'
        cls.model_b = PROJECT / 'sim_work_20261112/full/models/traffic_sign10/model.bin'
        cls.firmware = PROJECT / 'source_demo/fw/demo.bin'

    def run_main(self, events, reset_on_model_prompt=False):
        transport = ScriptedTransport(self, events)
        argv = ['demo_host.py', '--eth', '192.168.1.11', '--quiet',
                '--pack', str(self.model_a), '--pack2', str(self.model_b),
                '--fw', str(self.firmware)]
        output = io.StringIO()
        original_print = builtins.print
        reset_injected = False

        def capture_print(*args, **kwargs):
            nonlocal reset_injected
            original_print(*args, **kwargs)
            if reset_on_model_prompt and args == ('[board]', 'MODEL? slot=A') and not reset_injected:
                # Model an actual worker HELLO_ACK arrival between read() and
                # the parser's response to a line from that returned old batch.
                transport.reset_generation += 1
                transport.epoch += 1
                reset_injected = True

        with patch.object(demo_host, 'EthernetSerial', return_value=transport), \
             patch.object(sys, 'argv', argv), patch.object(sys, 'stdin', io.StringIO()), \
             patch.object(builtins, 'print', side_effect=capture_print), redirect_stdout(output):
            demo_host.main()
        self.assertTrue(transport.closed)
        return transport, output.getvalue()

    def assert_frame(self, actual, generation, magic, path):
        actual_generation, frame = actual
        body = path.read_bytes()
        self.assertEqual(actual_generation, generation)
        self.assertEqual(frame[:4], magic)
        self.assertEqual(struct.unpack_from('<I', frame, 4)[0], len(body))
        self.assertEqual(frame[8:-4], body)
        self.assertEqual(struct.unpack_from('<I', frame, len(frame)-4)[0],
                         zlib.crc32(body) & 0xffffffff)

    def test_first_handshake_waits_for_key0_then_uploads_firmware_and_both_models(self):
        transport, output = self.run_main([
            (1, 10, b'BOOT\n', 0),
            (1, 10, b'BOOT_BUILTIN\nYOLO_DEMO v2\nMODEL? slot=A\nMODEL? slot=B\n', 0),
            (1, 10, b'', 0),
            (2, 11, b'BOOT\n', 0),
            (2, 11, b'BOOT_UART_OK\nYOLO_DEMO v2\nMODEL? slot=A\n', 1),
            (2, 11, b'MODEL_OK slot=A bytes=187424\nMODEL? slot=B\n', 2),
            (2, 11, b'MODEL_OK slot=B bytes=188608\nSTREAM_START\n', 3),
        ])
        self.assertEqual(len(transport.writes), 3)
        self.assert_frame(transport.writes[0], 2, b'YFW1', self.firmware)
        self.assert_frame(transport.writes[1], 2, b'YPK1', self.model_a)
        self.assert_frame(transport.writes[2], 2, b'YPK1', self.model_b)
        self.assertIn('现在按一次KEY0', output)

    def test_expired_boot_in_same_read_waits_for_another_reset(self):
        transport, output = self.run_main([
            (1, 20, b'BOOT\nMODEL? slot=A\nMODEL? slot=B\n', 0),
            (2, 21, b'BOOT\nBOOT_BUILTIN\nYOLO_DEMO v2\nMODEL? slot=A\nMODEL? slot=B\n', 0),
            (2, 21, b'', 0),
            (3, 22, b'BOOT\n', 0),
            (3, 22, b'BOOT_UART_OK\nYOLO_DEMO v2\nMODEL? slot=A\n', 1),
            (3, 22, b'MODEL_OK slot=A\nMODEL? slot=B\n', 2),
            (3, 22, b'STREAM_START\n', 3),
        ])
        self.assertEqual(len(transport.writes), 3)
        self.assert_frame(transport.writes[0], 3, b'YFW1', self.firmware)
        self.assert_frame(transport.writes[1], 3, b'YPK1', self.model_a)
        self.assert_frame(transport.writes[2], 3, b'YPK1', self.model_b)
        self.assertIn('已过上传窗口的BOOT缓存', output)

    def test_reset_after_read_cannot_send_stale_model_request_into_new_epoch(self):
        transport, output = self.run_main([
            (1, 30, b'BOOT\n', 0),
            (2, 31, b'BOOT\n', 0),
            (2, 31, b'BOOT_UART_OK\nYOLO_DEMO v2\nMODEL? slot=A\n', 1),
        ], reset_on_model_prompt=True)
        self.assertEqual(transport.reset_generation, 3)
        self.assertEqual(len(transport.writes), 1,
                         'old MODEL? must not cause a new-epoch upload')
        self.assert_frame(transport.writes[0], 2, b'YFW1', self.firmware)
        self.assertIn('传输失败', output)
        self.assertIn('本次上传未确认成功', output)


if __name__ == '__main__':
    unittest.main(verbosity=2)
