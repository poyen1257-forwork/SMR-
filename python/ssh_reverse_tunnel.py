"""SSH reverse forwards for remote TCP publishers to local loopback listeners."""

from __future__ import annotations

import select
import socket
import threading
from collections.abc import Callable, Sequence

import paramiko


class SSHReverseTunnel:
    def __init__(
        self,
        host: str,
        username: str,
        password: str,
        ports: Sequence[int],
        on_status: Callable[[str], None] | None = None,
    ) -> None:
        self.host = host
        self.username = username
        self.password = password
        self.ports = tuple(ports)
        self.on_status = on_status or (lambda _message: None)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="faro-ssh-reverse-tunnel", daemon=True)
        self._client: paramiko.SSHClient | None = None
        self._channels: set[paramiko.Channel] = set()
        self._lock = threading.Lock()

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            client = self._client
            channels = tuple(self._channels)
        for channel in channels:
            channel.close()
        if client is not None:
            client.close()
        self._thread.join(timeout=3.0)

    def _run(self) -> None:
        while not self._stop.is_set():
            client = paramiko.SSHClient()
            client.load_system_host_keys()
            client.set_missing_host_key_policy(paramiko.RejectPolicy())
            active_ports: list[int] = []
            try:
                client.connect(
                    self.host,
                    username=self.username,
                    password=self.password,
                    timeout=10,
                    auth_timeout=10,
                    banner_timeout=10,
                )
                transport = client.get_transport()
                if transport is None or not transport.is_active():
                    raise paramiko.SSHException("SSH transport did not become active")
                transport.set_keepalive(10)
                with self._lock:
                    self._client = client
                for port in self.ports:
                    transport.request_port_forward(
                        "127.0.0.1", port,
                        handler=self._dispatch_forward,
                    )
                    active_ports.append(port)
                self.on_status(
                    "SSH reverse tunnel ready for remote loopback: "
                    + ", ".join(str(port) for port in active_ports)
                )
                while not self._stop.wait(0.5) and transport.is_active():
                    pass
            except (OSError, paramiko.SSHException) as error:
                if not self._stop.is_set():
                    self.on_status(f"SSH tunnel unavailable ({error}); retrying")
            finally:
                transport = client.get_transport()
                if transport is not None:
                    for port in active_ports:
                        try:
                            transport.cancel_port_forward("127.0.0.1", port)
                        except (OSError, paramiko.SSHException):
                            pass
                client.close()
                with self._lock:
                    if self._client is client:
                        self._client = None
                if not self._stop.is_set():
                    self._stop.wait(1.0)

    def _dispatch_forward(
        self,
        channel: paramiko.Channel,
        _origin: tuple[str, int],
        server: tuple[str, int],
    ) -> None:
        # Paramiko shares one handler across all requested forwarding ports.
        local_port = server[1]
        if local_port not in self.ports:
            channel.close()
            return
        self._accept(channel, local_port)

    def _accept(self, channel: paramiko.Channel, local_port: int) -> None:
        with self._lock:
            if self._stop.is_set():
                channel.close()
                return
            self._channels.add(channel)
        threading.Thread(
            target=self._bridge,
            args=(channel, local_port),
            name=f"ssh-forward-{local_port}",
            daemon=True,
        ).start()

    def _bridge(self, channel: paramiko.Channel, local_port: int) -> None:
        local: socket.socket | None = None
        try:
            local = socket.create_connection(("127.0.0.1", local_port), timeout=3.0)
            local.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            channel.settimeout(1.0)
            local.settimeout(1.0)
            while not self._stop.is_set() and not channel.closed:
                readable, _, exceptional = select.select([channel, local], [], [channel, local], 0.5)
                if exceptional:
                    break
                for source in readable:
                    data = source.recv(65536)
                    if not data:
                        return
                    (local if source is channel else channel).sendall(data)
        except (OSError, paramiko.SSHException):
            pass
        finally:
            if local is not None:
                local.close()
            channel.close()
            with self._lock:
                self._channels.discard(channel)
