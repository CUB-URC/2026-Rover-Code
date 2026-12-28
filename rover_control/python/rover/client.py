"""connect(): the one-liner for getting a CommandClient on a real link.

    from rover import connect, Mode

    rover = connect("127.0.0.1")              # UDP (Groove radios); default is 10.10.10.5
    rover = connect(serial="COM5")            # or an RFD900 serial modem
    rover.set_mode(Mode.Teleop)
    rover.drive(0.5, 0.0)                     # linear, angular (+ = left); ~20x per second
    rover.poll()                              # read telemetry
    print(rover.telemetry(), rover.link_ok())
    rover.estop()
    rover.close()
"""
from __future__ import annotations

from contextlib import closing
from pathlib import Path
import sqlite3
from typing import Callable, Optional

from . import (DEFAULT_BASE_PORT, DEFAULT_ROVER_PORT, ROVER_PC_IP, ClientConfig,
               CommandClient, EStopCmd, decode)
from .link import SerialLink, UdpLink


class _SequenceBlocks:
    """Reserve before sending. A restart skips the unused tail of the block."""

    SIZE = 128

    def __init__(self, path: Path, endpoint: str):
        self.path = path
        self.endpoint = endpoint
        self.end = None
        self.failed = False
        path.parent.mkdir(parents=True, exist_ok=True)
        self.initial_seq = self._reserve()

    def _reserve(self):
        with closing(sqlite3.connect(self.path, timeout=0)) as db, db:
            db.execute("BEGIN IMMEDIATE")
            db.execute("CREATE TABLE IF NOT EXISTS sequence_blocks "
                       "(endpoint TEXT PRIMARY KEY, last_seq INTEGER NOT NULL)")
            row = db.execute("SELECT last_seq FROM sequence_blocks WHERE endpoint=?",
                             (self.endpoint,)).fetchone()
            previous = row[0] if row else 0
            if not isinstance(previous, int) or not 0 <= previous <= 65535:
                raise ValueError("invalid sequence reservation")
            if self.end is not None and (not row or self.end != previous):
                raise RuntimeError("sequence reservation changed, check for another sender")
            end = (previous + self.SIZE) & 0xffff
            db.execute("INSERT OR REPLACE INTO sequence_blocks VALUES (?, ?)",
                       (self.endpoint, end))
        self.end = end
        self.remaining = self.SIZE
        return previous

    def before_send(self, data: bytes):
        if not self.remaining:
            try:
                if self.failed:
                    raise RuntimeError("reservation failed, restart the client")
                self._reserve()
            except (sqlite3.Error, RuntimeError, ValueError):
                # The encoder has already advanced. Never resume this stream
                # with an unreserved sequence after a failed write.
                self.failed = True
                # A storage failure must not suppress an emergency stop.
                msg = decode(data).msg
                if isinstance(msg, EStopCmd) and msg.engage:
                    return
                raise
        self.remaining -= 1


def connect(rover_ip: str = ROVER_PC_IP, *, rover_port: int = DEFAULT_ROVER_PORT,
            listen_port: int = DEFAULT_BASE_PORT, serial: Optional[str] = None,
            baud: int = 57600, cfg: Optional[ClientConfig] = None,
            on_send: Optional[Callable[[bytes], None]] = None,
            sequence_db: Optional[Path] = None) -> CommandClient:
    """Open a link and return a CommandClient that uses it.

    UDP by default; pass serial="COM5" (or "/dev/ttyUSB0") for an RFD900 modem.
    The link is attached as client.link; call client.close() when done.
    on_send, if given, is called with every encoded packet just before it is sent
    (e.g. to print what is going out; see rover-base --show-sent).
    Pass the same sequence_db on every start to persist per-endpoint reservations.
    Without it, the caller manages ClientConfig.initial_seq.
    """
    if serial:
        link = SerialLink(serial, baud)
    else:
        link = UdpLink(listen_port, peer=(rover_ip, rover_port))

    try:
        config = cfg or ClientConfig()
        blocks = None
        if sequence_db is not None:
            endpoint = f"serial:{serial}" if serial else f"udp:{rover_ip}:{rover_port}"
            blocks = _SequenceBlocks(Path(sequence_db), endpoint)
            # Leave the caller's config unchanged.
            reserved = ClientConfig()
            reserved.telemetry_timeout_s = config.telemetry_timeout_s
            reserved.critical_repeats = config.critical_repeats
            reserved.initial_seq = blocks.initial_seq
            config = reserved

        def send(data: bytes) -> None:
            if blocks is not None:
                blocks.before_send(data)
            if on_send is not None:
                on_send(data)
            link.send_bytes(data)

        client = CommandClient(send, link.recv_bytes, config)
    except Exception:
        link.close()
        raise
    client.link = link
    client.close = link.close
    return client
