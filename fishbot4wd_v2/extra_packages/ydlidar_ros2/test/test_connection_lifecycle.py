"""Connection polling stays bounded; EOF allows a fresh TCP connection."""
import socket

import rclpy

from ydlidar.ydlidar_node import FishBotLaserDriverNode


def test_single_poll_timer_and_tcp_eof_reconnect():
    rclpy.init(args=["--ros-args", "-p", "socket_port:=0"])
    node = FishBotLaserDriverNode()
    client = None
    try:
        initial_timers = len(list(node.timers))
        assert initial_timers == 3  # data polling, accept polling, transport diagnostics
        for _ in range(100):
            node._accept_connection()
        assert len(list(node.timers)) == initial_timers
        address = ("127.0.0.1", node.tcp_sock.getsockname()[1])
        for _ in range(2):
            client = socket.create_connection(address, timeout=1)
            node._accept_connection()
            assert node.protocol_mode == "tcp"
            client.close()
            client = None
            node.process_data()
            assert node.protocol_mode is None
            assert node.conn is None
            assert not node.data_buffer
        assert len(list(node.timers)) == initial_timers
    finally:
        if client is not None:
            client.close()
        if node.conn is not None:
            node.conn.close()
        node.tcp_sock.close()
        node.udp_sock.close()
        node.destroy_node()
        rclpy.shutdown()
