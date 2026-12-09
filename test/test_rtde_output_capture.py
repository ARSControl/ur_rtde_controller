#!/usr/bin/env python3
"""Injected protocol transport tests; no sockets, network or robot required."""
import io
import json
import socket
import struct
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ur_rtde_feedback import protocol as capture


def packet(kind, payload=b''):
    return struct.pack('!HB', len(payload) + 3, ord(kind)) + payload


def sample(robot_time):
    values = (robot_time,) + tuple(float(i) for i in range(30)) + (1.0, 3, 1)
    return packet('U', b'\x01' + capture.DATA.pack(*values))


class FakeSocket:
    """Partial recv fragments and records every outbound wire packet."""
    def __init__(self, *, invalid_recipe=False, samples=True):
        self.requests = []
        self.timeout = 1.0
        self.incoming = bytearray(
            packet('V', b'\x01') +
            packet('v', struct.pack('!IIII', 5, 19, 2, 12345)) +
            packet('O', b'\x01' + ('NOT_FOUND' if invalid_recipe else capture.TYPES).encode()) +
            (b'' if invalid_recipe else packet('S', b'\x01')) +
            (sample(10.0) + sample(10.008) if samples and not invalid_recipe else b''))

    def sendall(self, data):
        self.requests.append(bytes(data))

    def settimeout(self, timeout):
        self.timeout = timeout

    def recv(self, n):
        if not self.incoming:
            time.sleep(self.timeout)
            raise socket.timeout('mock timeout')
        result = bytes(self.incoming[:min(n, 5)])
        del self.incoming[:len(result)]
        return result


class OutputCaptureTests(unittest.TestCase):
    def test_output_only_fragmented_protocol_and_coherent_packets(self):
        sock = FakeSocket()
        out = io.StringIO()
        capture.capture(sock, out, duration=0.01, frequency=125.0, peer='mock')
        self.assertEqual([chr(data[2]) for data in sock.requests], ['V', 'v', 'O', 'S'])
        self.assertEqual(sock.requests[0][3:], struct.pack('!H', 2))
        self.assertEqual(struct.unpack('!d', sock.requests[2][3:11])[0], 125.0)
        self.assertEqual(sock.requests[2][11:].decode(), ','.join(name for name, _ in capture.FIELDS))
        rows = [json.loads(line) for line in out.getvalue().splitlines()]
        self.assertEqual(rows[0]['controller_version'], '5.19.2.12345')
        self.assertEqual(rows[-1]['status'], 'complete')
        self.assertEqual(rows[-1]['samples'], 2)
        self.assertEqual(rows[1]['actual_qd'], list(map(float, range(6, 12))))
        self.assertEqual(rows[1]['target_qd'], list(map(float, range(12, 18))))
        self.assertEqual(rows[1]['robot_status_bits'], 3)
        self.assertEqual(rows[1]['safety_status_bits'], 1)
        self.assertLessEqual(rows[1]['host_packet_read_complete_ns'], rows[2]['host_packet_read_complete_ns'])

    def test_unsupported_recipe_rejected_before_start(self):
        sock = FakeSocket(invalid_recipe=True)
        with self.assertRaisesRegex(capture.ProtocolError, 'incompatible output types'):
            capture.capture(sock, io.StringIO(), duration=0.01, frequency=125.0, peer='mock')
        self.assertEqual([chr(data[2]) for data in sock.requests], ['V', 'v', 'O'])

    def test_empty_capture_does_not_claim_success(self):
        sock = FakeSocket(samples=False)
        out = io.StringIO()
        with self.assertRaisesRegex(capture.ProtocolError, 'without samples'):
            capture.capture(sock, out, duration=0.01, frequency=125.0, peer='mock')
        self.assertEqual(json.loads(out.getvalue().splitlines()[-1])['status'], 'error_no_samples')

    def test_incomplete_header_or_payload_at_deadline_is_error(self):
        for fragment in (b'\x00', packet('U', b'\x01' + b'\x00' * 8)[:-3]):
            with self.subTest(fragment=fragment):
                sock = FakeSocket()
                sock.incoming.extend(fragment)
                out = io.StringIO()
                with self.assertRaisesRegex(capture.ProtocolError, 'timeout|inside'):
                    capture.capture(sock, out, duration=0.01, frequency=125.0, peer='mock')
                self.assertEqual(json.loads(out.getvalue().splitlines()[-1])['status'], 'error')

    def test_blocks_input_or_control_packets(self):
        sock = FakeSocket()
        for kind in ('I', 'U', 'P'):
            with self.assertRaises(capture.ProtocolError):
                capture.send(sock, ord(kind))
        self.assertEqual(sock.requests, [])

    def test_malformed_and_invalid_samples_rejected(self):
        with self.assertRaises(capture.ProtocolError):
            capture.decode(b'\x01\x00', 1)
        values = (float('nan'),) + (0.0,) * 30 + (1.0, 0, 0)
        with self.assertRaisesRegex(capture.ProtocolError, 'non-finite'):
            capture.decode(b'\x01' + capture.DATA.pack(*values), 1)
        with self.assertRaises(capture.ProtocolError):
            capture.decode(b'\x02' + capture.DATA.pack(*((0.0,) * 32 + (0, 0))), 1)


if __name__ == '__main__':
    unittest.main()
