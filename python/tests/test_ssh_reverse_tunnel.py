from __future__ import annotations

import unittest
from unittest.mock import Mock, patch

from python.ssh_reverse_tunnel import SSHReverseTunnel


class SSHReverseTunnelTests(unittest.TestCase):
    def test_shared_paramiko_handler_routes_both_destination_ports(self):
        tunnel = SSHReverseTunnel("host", "user", "", (5020, 5021))
        transport = Mock()
        handler = None

        def register(_address, _port, handler_arg=None, **kwargs):
            nonlocal handler
            handler = kwargs.get("handler", handler_arg)

        transport.request_port_forward.side_effect = register
        # Finish after registration while reproducing Paramiko's last-handler behavior.
        transport.is_active.side_effect = [True, False]
        client = Mock()
        client.get_transport.return_value = transport
        client.close.side_effect = tunnel._stop.set
        with patch("python.ssh_reverse_tunnel.paramiko.SSHClient", return_value=client):
            tunnel._run()
        self.assertEqual(transport.request_port_forward.call_count, 2)
        self.assertIsNotNone(handler)
        faro, imu = Mock(), Mock()
        with patch.object(tunnel, "_accept") as accept:
            handler(faro, ("127.0.0.1", 60001), ("127.0.0.1", 5020))
            handler(imu, ("127.0.0.1", 60002), ("127.0.0.1", 5021))
        self.assertEqual(accept.call_args_list[0].args, (faro, 5020))
        self.assertEqual(accept.call_args_list[1].args, (imu, 5021))

    def test_unregistered_destination_is_not_forwarded(self):
        tunnel = SSHReverseTunnel("host", "user", "", (5020, 5021))
        channel = Mock()
        with patch.object(tunnel, "_accept") as accept:
            tunnel._dispatch_forward(channel, ("127.0.0.1", 60001), ("127.0.0.1", 5007))
        accept.assert_not_called()
        channel.close.assert_called_once()

    def test_shutdown_rejects_new_forwarded_channels(self):
        tunnel = SSHReverseTunnel("host", "user", "", (5020, 5021))
        tunnel._stop.set()
        channel = Mock()
        with patch("python.ssh_reverse_tunnel.threading.Thread") as thread:
            tunnel._accept(channel, 5020)
        channel.close.assert_called_once()
        thread.assert_not_called()
        self.assertEqual(tunnel._channels, set())


if __name__ == "__main__":
    unittest.main()
