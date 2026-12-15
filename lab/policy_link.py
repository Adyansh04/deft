"""The local socket between eval_policy.py (Isaac Lab) and policy_server.py (LeRobot).

A message is a numpy archive of named arrays, sent after its length as 8 bytes, big-endian. Only
the standard library and numpy, so both environments import it; archives load without pickles.
Python because both ends are.
"""

from __future__ import annotations

import io
import socket
import struct

import numpy as np

#: A message's length ahead of it on the socket: 8 bytes, big-endian.
HEADER = struct.Struct('>Q')


def send(connection: socket.socket, arrays: dict[str, np.ndarray]) -> None:
    """Send named arrays as one message."""
    buffer = io.BytesIO()
    np.savez(buffer, **arrays)
    payload = buffer.getvalue()
    connection.sendall(HEADER.pack(len(payload)) + payload)


def receive(connection: socket.socket) -> dict[str, np.ndarray] | None:
    """Return the next message's named arrays, or None once the other end has closed."""
    header = _read(connection, HEADER.size)
    if header is None:
        return None
    payload = _read(connection, HEADER.unpack(header)[0])
    if payload is None:
        return None
    with np.load(io.BytesIO(payload), allow_pickle=False) as archive:
        return {name: archive[name] for name in archive.files}


def _read(connection: socket.socket, size: int) -> bytes | None:
    """Return exactly ``size`` bytes, or None if the connection closes first."""
    chunks, left = [], size
    while left:
        chunk = connection.recv(min(left, 1 << 22))
        if not chunk:
            return None
        chunks.append(chunk)
        left -= len(chunk)
    return b''.join(chunks)
