#!/usr/bin/env python3

import socket
import threading
import unittest

import numpy as np

from graspnet_stream_protocol import ProtocolError, pack_frame, receive_frame


class ProtocolTests(unittest.TestCase):
    def sample(self):
        rng = np.random.default_rng(7)
        xyz = rng.normal(size=(113, 3)).astype(np.float32)
        rgb = rng.random(size=(113, 3)).astype(np.float32)
        grasps = rng.normal(size=(2, 17)).astype(np.float32)
        return xyz, rgb, grasps

    def receive_packet(self, packet: bytes, chunk_size: int):
        sender, receiver = socket.socketpair()

        def send_chunks():
            with sender:
                for offset in range(0, len(packet), chunk_size):
                    sender.sendall(packet[offset : offset + chunk_size])

        thread = threading.Thread(target=send_chunks)
        thread.start()
        try:
            with receiver:
                return receive_frame(receiver)
        finally:
            thread.join()

    def test_round_trip_handles_tcp_fragmentation(self):
        xyz, rgb, grasps = self.sample()
        packet = pack_frame(42, xyz, rgb, grasps, timestamp_ns=123456789)
        frame = self.receive_packet(packet, chunk_size=7)
        self.assertEqual(frame.sequence, 42)
        self.assertEqual(frame.timestamp_ns, 123456789)
        np.testing.assert_allclose(frame.xyz, xyz)
        np.testing.assert_array_equal(frame.rgb, np.rint(rgb * 255).astype(np.uint8))
        np.testing.assert_allclose(frame.grasps, grasps)

    def test_crc_rejects_corruption(self):
        xyz, rgb, grasps = self.sample()
        packet = bytearray(pack_frame(1, xyz, rgb, grasps))
        packet[-1] ^= 0xFF
        with self.assertRaises(ProtocolError):
            self.receive_packet(bytes(packet), chunk_size=4096)


if __name__ == "__main__":
    unittest.main(verbosity=2)
