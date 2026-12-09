#!/usr/bin/env python3
"""Exercise output protocol, bounded backpressure and invalid-session paths."""
from pathlib import Path
import sys
import threading
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ur_rtde_feedback.collector import FeedbackCollector
from test_rtde_output_capture import FakeSocket, packet, sample


class FiniteSocket(FakeSocket):
    def recv(self, n):
        if not self.incoming:
            return b''
        return super().recv(n)


class BlockingSocket(FakeSocket):
    def __init__(self):
        super().__init__(samples=False)
        self.reading = threading.Event()
        self.interrupted = threading.Event()

    def recv(self, n):
        if self.incoming:
            return super().recv(n)
        self.reading.set()
        self.interrupted.wait(timeout=2)
        return b''

    def shutdown(self, _how):
        self.interrupted.set()

    def close(self):
        self.interrupted.set()


class TextFloodSocket(FiniteSocket):
    def recv(self, n):
        if not self.incoming:
            self.incoming.extend(packet('M', b'notice'))
        return super().recv(n)


class FeedbackCoreTest(unittest.TestCase):
    def test_output_only_complete_packets_and_disconnect(self):
        peer = FiniteSocket()
        collector = FeedbackCollector('test', 125, 8, expected_version='5.19.2')
        collector.receive_from(peer)
        self.assertEqual([chr(x[2]) for x in peer.requests], ['V', 'v', 'O', 'S'])
        first, second = collector.queue.get_nowait(), collector.queue.get_nowait()
        self.assertEqual((first['sequence'], second['sequence']), (1, 2))
        self.assertEqual(first['actual_qd'], tuple(map(float, range(6, 12))))
        self.assertEqual(first['controller_version'], '5.19.2.12345')
        self.assertEqual(first['collector_session'], second['collector_session'])
        self.assertFalse(first['source_loss_known'])
        health = collector.health()
        self.assertEqual(health['connection_state'], 'disconnected')
        self.assertEqual((health['packets_received'], health['transport_errors']), (2, 1))
        self.assertFalse(health['source_loss_known'])

    def test_wrong_version_never_requests_recipe_or_start(self):
        peer = FiniteSocket()
        collector = FeedbackCollector('test', 125, 8, expected_version='5.9.3')
        collector.receive_from(peer)
        self.assertEqual([chr(x[2]) for x in peer.requests], ['V', 'v'])
        self.assertEqual(collector.health()['connection_state'], 'fault')
        self.assertEqual(collector.health()['packets_received'], 0)
        self.assertEqual(collector.health()['malformed_packets'], 0)

    def test_stalled_publisher_cannot_block_reader(self):
        peer = FiniteSocket()
        collector = FeedbackCollector('test', 125, 1, expected_version='5.19.2')
        reader = threading.Thread(target=collector.receive_from, args=(peer,), daemon=True)
        reader.start()
        reader.join(timeout=1)
        self.assertFalse(reader.is_alive(), 'reader blocked on a full publisher queue')
        health = collector.health()
        self.assertEqual(health['packets_received'], 2)
        self.assertEqual(health['local_queue_dropped'], 1)
        self.assertEqual(health['pending_queue'], 1)
        self.assertEqual(health['last_sequence'], 2)

    def test_gap_regression_and_publisher_failure_are_distinct(self):
        peer = FiniteSocket(samples=False)
        peer.incoming.extend(sample(10.0) + sample(10.040) + sample(10.030))
        collector = FeedbackCollector('test', 125, 8, expected_version='5.19.2')
        collector.receive_from(peer)
        collector.publish_result(False)
        health = collector.health()
        self.assertEqual(health['connection_state'], 'fault')
        self.assertEqual(health['source_gap_observations'], 1)
        self.assertEqual(health['timestamp_regressions'], 1)
        self.assertEqual(health['malformed_packets'], 0)
        self.assertEqual(health['packets_received'], 2)
        self.assertEqual(health['publication_failures'], 1)
        self.assertFalse(health['source_loss_known'])

    def test_stop_before_connection_never_sends_requests(self):
        peer = FiniteSocket()
        peer.close = lambda: None
        collector = FeedbackCollector('test', 125, 8, expected_version='5.19.2',
                                      connector=lambda *args, **kwargs: peer)
        collector.stop()
        collector.run()
        self.assertEqual(peer.requests, [])
        collector.receive_from(peer)
        self.assertEqual(peer.requests, [])
        self.assertEqual(collector.health()['connection_state'], 'stopped')

    def test_text_flood_cannot_extend_data_packet_deadline(self):
        peer = TextFloodSocket()
        collector = FeedbackCollector('test', 125, 8, expected_version='5.19.2', timeout_s=0.1)
        reader = threading.Thread(target=collector.receive_from, args=(peer,), daemon=True)
        reader.start()
        reader.join(timeout=1)
        self.assertFalse(reader.is_alive(), 'text-only traffic kept stale data marked streaming')
        health = collector.health()
        self.assertEqual(health['packets_received'], 2)
        self.assertEqual(health['connection_state'], 'fault')
        self.assertEqual(health['transport_errors'], 1)
        self.assertIn('deadline', health['detail'])
        self.assertEqual(health['reconnects'], 0)

    def test_stop_interrupts_blocked_reader_without_reconnect(self):
        peer = BlockingSocket()
        connects = []
        def connector(*args, **kwargs):
            connects.append((args, kwargs))
            return peer
        collector = FeedbackCollector('test', 125, 8, expected_version='5.19.2', connector=connector)
        reader = threading.Thread(target=collector.run, daemon=True)
        reader.start()
        self.assertTrue(peer.reading.wait(timeout=1), 'fake output reader did not begin')
        collector.stop()
        reader.join(timeout=1)
        self.assertFalse(reader.is_alive(), 'shutdown did not interrupt the blocked reader')
        self.assertEqual(len(connects), 1)
        self.assertEqual(collector.health()['connection_state'], 'stopped')
        self.assertEqual([chr(x[2]) for x in peer.requests], ['V', 'v', 'O', 'S'])

    def test_negative_robot_time_never_becomes_a_packet(self):
        peer = FiniteSocket(samples=False)
        peer.incoming.extend(sample(-1.0))
        collector = FeedbackCollector('test', 125, 8, expected_version='5.19.2')
        collector.receive_from(peer)
        health = collector.health()
        self.assertEqual(health['connection_state'], 'fault')
        self.assertEqual(health['timestamp_regressions'], 1)
        self.assertEqual(health['packets_received'], 0)

    def test_reject_unbounded_or_invalid_configuration(self):
        for freq, cap, version in ((0, 1, '5.9.3'), (501, 1, '5.9.3'),
                                   (500, 0, '5.9.3'), (500, 65537, '5.9.3'),
                                   (500, 1, '5.9')):
            with self.subTest(freq=freq, capacity=cap, version=version):
                with self.assertRaises(ValueError):
                    FeedbackCollector('test', freq, cap, version)
        for timeout in (0, 6, float('nan')):
            with self.assertRaises(ValueError):
                FeedbackCollector('test', 500, 512, timeout_s=timeout)


if __name__ == '__main__':
    unittest.main()
