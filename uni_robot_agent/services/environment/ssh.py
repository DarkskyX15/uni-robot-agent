"""Session-owned OpenSSH forwarding to a loopback episode service."""

from __future__ import annotations

import re
import subprocess
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.parse import urlsplit


def validate_forward(host: str, url: str) -> int:
    """Accept only a single OpenSSH destination and the peer's IPv4 loopback."""
    if not re.fullmatch(r"(?:[\w.][\w.-]*@)?[\w][\w.-]*", host, re.ASCII):
        raise ValueError("Expected an SSH host alias or user@host without options")
    target = urlsplit(url)
    if (
        target.scheme != "http"
        or target.hostname != "127.0.0.1"
        or target.username is not None
        or not target.port
        or target.query
        or target.fragment
    ):
        raise ValueError("SSH forwarding requires http://127.0.0.1:PORT[/episode-path]")
    return target.port


@contextmanager
def forward_episode(host: str, url: str) -> Iterator[str]:
    """Keep one private socket for this client. Never reconnect or fall back to TCP."""
    port = validate_forward(host, url)
    with TemporaryDirectory(prefix="ura-") as directory:
        path = Path(directory).absolute() / "env.sock"
        command = [
            "ssh",
            "-NT",
            "-S",
            "none",
            "-o",
            "BatchMode=yes",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            "ExitOnForwardFailure=yes",
            "-o",
            "ConnectTimeout=10",
            "-o",
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=2",
            "-o",
            "ForkAfterAuthentication=no",
            "-L",
            f"{path}:127.0.0.1:{port}",
            host,
        ]
        deadline = time.monotonic() + 15
        with subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL
        ) as process:
            try:
                while not path.is_socket():
                    if process.poll() is not None:
                        raise RuntimeError(
                            f"SSH forward failed (exit {process.returncode})"
                        )
                    if time.monotonic() >= deadline:
                        raise TimeoutError("SSH forward did not become ready")
                    time.sleep(0.05)
                yield str(path)
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
