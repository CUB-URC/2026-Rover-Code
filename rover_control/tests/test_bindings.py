"""Python-side tests: prove the pybind11 bindings work. Run: python -m pytest tests"""
import time

import pytest
import rover
from rover import (CommandClient, DriveCmd, EStopCmd, LedState, Mode, Packet, RoverController,
                   SetModeCmd, StopReason, Telemetry, connect, decode, encode)


@pytest.fixture(autouse=True)
def loopback_only(monkeypatch):
    """Keep even the bridge's test sockets off physical network interfaces."""
    from rover.link import UdpLink
    create = UdpLink.__init__

    def local(link, bind_port, bind_host="127.0.0.1", peer=None):
        assert bind_host == "127.0.0.1"
        assert peer is None or peer[0] == "127.0.0.1"
        create(link, bind_port, bind_host, peer)

    monkeypatch.setattr(UdpLink, "__init__", local)


# ---------------------------------------------------------------- protocol
def test_encode_decode_roundtrip():
    data = encode(Packet(5, DriveCmd(0.5, -0.5)))
    assert isinstance(data, bytes)
    pkt = decode(data)
    assert pkt.seq == 5 and isinstance(pkt.msg, DriveCmd)
    assert abs(pkt.msg.linear - 0.5) < 1e-6 and abs(pkt.msg.angular + 0.5) < 1e-6


def test_garbage_returns_none():
    assert decode(b"hello") is None
    assert decode(b"") is None


def test_stream_decoder_handles_split_frames():
    dec = rover.StreamDecoder()
    data = b"\x00junk" + encode(Packet(1, DriveCmd(0.2, 0.0))) + encode(Packet(2, EStopCmd(True)))
    got = []
    for i in range(0, len(data), 3):          # arrive in 3-byte chunks
        got += dec.push(data[i:i + 3])
    assert [p.seq for p in got] == [1, 2]


def test_shape_axis():
    assert rover.shape_axis(0.05, 0.08, 0.3) == 0.0
    assert abs(rover.shape_axis(1.0, 0.08, 0.3, 0.7) - 0.7) < 1e-6
    assert rover.sanitize(float("nan")) == 0.0


# ---------------------------------------------------------------- controller
def test_controller_drive_and_estop():
    c = RoverController()
    assert c.handle_bytes(encode(Packet(1, SetModeCmd(Mode.Teleop))), 0.0)
    c.handle_bytes(encode(Packet(2, DriveCmd(0.7, 0.2))), 0.0)
    out = c.update(0.02)
    assert out.enabled and abs(out.linear - 0.7) < 1e-6 and abs(out.angular - 0.2) < 1e-6
    assert out.led == LedState.Blue
    c.handle_bytes(encode(Packet(3, EStopCmd(True))), 0.03)
    out = c.update(0.04)
    assert not out.enabled and out.reason == StopReason.EStop and out.linear == 0.0


def test_link_loss_stops():
    c = RoverController()
    c.handle_packet(Packet(1, SetModeCmd(Mode.Teleop)), 0.0)
    c.handle_packet(Packet(2, DriveCmd(1.0, 0.0)), 0.0)
    assert c.update(1.0).reason == StopReason.LinkLost


def test_configurable_input_deadlines():
    cfg = rover.ControllerConfig()
    cfg.teleop_timeout_s = 0.10
    cfg.autonomy_timeout_s = 0.12
    ctrl = RoverController(cfg)
    ctrl.handle_packet(Packet(1, SetModeCmd(Mode.Teleop)), 0.00)
    ctrl.handle_packet(Packet(2, DriveCmd(0.4, 0.1)), 0.01)
    assert ctrl.update(0.10).enabled
    assert ctrl.update(0.11).reason == StopReason.NoTeleopCmd
    ctrl.handle_packet(Packet(3, SetModeCmd(Mode.Autonomous)), 0.12)
    ctrl.set_autonomy_command(0.4, 0.1, 0.13)
    assert ctrl.update(0.24).enabled
    assert ctrl.update(0.25).reason == StopReason.NoAutonomyCmd


@pytest.mark.parametrize("value", [0.0, -0.01, float("nan"), float("inf")])
def test_invalid_timeouts_fail_construction(value):
    for field in ("watchdog_timeout_s", "teleop_timeout_s", "autonomy_timeout_s",
                  "autonomy_start_timeout_s"):
        cfg = rover.ControllerConfig()
        setattr(cfg, field, value)
        with pytest.raises(ValueError):
            RoverController(cfg)


# ---------------------------------------------------------------- command client
class FakeLink:
    def __init__(self):
        self.sent, self.inbox = [], []

    def send(self, data):
        self.sent.append(data)

    def recv(self):
        return self.inbox.pop(0) if self.inbox else b""


def test_client_functions_send_packets():
    link = FakeLink()
    client = CommandClient(link.send, link.recv)
    client.drive(0.5, 0.25)
    client.set_mode(Mode.Autonomous)       # critical: 3 copies
    client.estop()                         # critical: 3 copies
    client.release_estop()                 # critical: 3 copies
    client.stop()
    msgs = [decode(b).msg for b in link.sent]
    assert len(msgs) == 11
    assert isinstance(msgs[0], DriveCmd) and abs(msgs[0].angular - 0.25) < 1e-6
    assert all(isinstance(m, SetModeCmd) and m.mode == Mode.Autonomous for m in msgs[1:4])
    assert all(isinstance(m, EStopCmd) and m.engage for m in msgs[4:7])
    assert all(isinstance(m, EStopCmd) and not m.engage for m in msgs[7:10])
    assert isinstance(msgs[10], DriveCmd) and msgs[10].linear == 0.0
    assert [decode(b).seq for b in link.sent] == list(range(1, 12))
    assert client.stats.packets_sent == 11


def test_client_sanitizes_drive():
    link = FakeLink()
    client = CommandClient(link.send, link.recv)
    client.drive(float("nan"), 5.0)
    m = decode(link.sent[0]).msg
    assert m.linear == 0.0 and m.angular == 1.0


def test_client_reads_telemetry():
    link = FakeLink()
    client = CommandClient(link.send, link.recv)
    assert client.telemetry() is None and not client.link_ok()
    t = Telemetry()
    t.mode, t.linear = Mode.Teleop, 0.4
    link.inbox.append(encode(Packet(1, t)))
    assert client.poll() == 1
    assert client.telemetry().mode == Mode.Teleop and client.link_ok()


def test_end_to_end_over_localhost_udp():
    """CommandClient -> real UDP socket -> RoverController -> telemetry back."""
    from rover.link import UdpLink
    rover_link = UdpLink(15005)
    client = connect("127.0.0.1", rover_port=15005, listen_port=15006)
    ctrl = RoverController()
    try:
        client.set_mode(Mode.Teleop)
        client.drive(0.6, -0.1)
        time.sleep(0.05)
        now = time.monotonic()
        for data, addr in rover_link.recv_raw():
            ctrl.handle_bytes(data, now)
        out = ctrl.update(now)
        assert out.enabled and abs(out.linear - 0.6) < 1e-6 and abs(out.angular + 0.1) < 1e-6

        rover_link.peer = ("127.0.0.1", 15006)
        rover_link.send(ctrl.make_telemetry(0, 24.0).msg)
        time.sleep(0.05)
        assert client.poll() == 1
        assert client.telemetry().mode == Mode.Teleop
    finally:
        client.close()
        rover_link.close()


# ---------------------------------------------------------------- rover-side bridge core
def test_bridge_core_end_to_end():
    """CommandClient -> UDP -> BridgeCore: scaled cmd_vel, zero when stopped, telemetry back."""
    from rover.bridge_core import BridgeCore
    core = BridgeCore(port=15105, base_port=15106, max_linear=0.5, max_angular=0.25)
    client = connect("127.0.0.1", rover_port=15105, listen_port=15106)
    try:
        client.set_mode(Mode.Teleop)
        client.drive(0.8, -0.4)
        time.sleep(0.05)
        out = core.step(time.monotonic())
        assert out.drive.enabled
        assert abs(out.linear - 0.4) < 1e-6 and abs(out.angular + 0.1) < 1e-6   # scaled

        time.sleep(0.05)
        assert client.poll() >= 1 and client.telemetry().mode == Mode.Teleop

        client.estop()
        time.sleep(0.05)
        out = core.step(time.monotonic())
        assert not out.drive.enabled and out.linear == 0.0 and out.angular == 0.0

        client.release_estop()
        client.drive(0.2, 0.0)
        time.sleep(0.05)
        out = core.step(time.monotonic())
        assert not out.drive.enabled and out.linear == 0.0
        client.set_mode(Mode.Teleop)
        client.drive(0.2, 0.0)
        time.sleep(0.05)
        out = core.step(time.monotonic())
        assert out.drive.enabled and abs(out.linear - 0.1) < 1e-6

        core.local_estop(time.monotonic())                 # rover-side e-stop
        assert core.step(time.monotonic()).drive.reason == StopReason.EStop

        out = core.step(time.monotonic() + 1.0)            # silence -> still stopped, zero
        assert out.linear == 0.0 and not out.drive.enabled
    finally:
        client.close()
        core.close()


def test_show_sent_describes_packets():
    """rover-base --show-sent: decoded text for good packets, BAD for corrupt ones."""
    from rover.base_station import describe_packet
    good = encode(Packet(7, DriveCmd(0.5, -0.25)))
    text = describe_packet(good)
    assert "seq=7" in text and "linear=+0.50" in text and "angular=-0.25" in text and " OK " in text
    assert "E-STOP  engage" in describe_packet(encode(Packet(8, EStopCmd(True))))
    assert "Mode    Teleop" in describe_packet(encode(Packet(9, SetModeCmd(Mode.Teleop))))
    bad = bytearray(good)
    bad[-1] ^= 0xFF                                    # break the CRC
    assert describe_packet(bytes(bad)).startswith("BAD PACKET")


def test_connect_on_send_sees_every_packet():
    sent = []
    client = connect("127.0.0.1", rover_port=15205, listen_port=15206, on_send=sent.append)
    try:
        client.drive(0.3, 0.1)
        client.estop()
        assert len(sent) >= 2 and all(decode(b) is not None for b in sent)
    finally:
        client.close()


class _FakeLink:
    def __init__(self, incoming=b""):
        self.sent, self.incoming = [], incoming

    def send_bytes(self, data):
        self.sent.append(data)

    def recv_bytes(self):
        data, self.incoming = self.incoming, b""
        return data

    def close(self):
        pass


def test_text_mode_sends_readable_lines():
    """rover-base --text: plain ASCII lines a serial terminal can show, drive rate-limited."""
    from rover.base_station import TextClient
    eol = bytes([13, 10])
    link = _FakeLink(b"hello from far" + eol + b"partial")
    c = TextClient(link, drive_hz=5.0)
    c.set_mode(Mode.Teleop)
    c.drive(0.3, -0.08)
    c.drive(0.9, 0.9)                       # within 0.2 s of the last one: not sent
    c.estop()
    c.release_estop()
    assert link.sent == [b"MODE Teleop" + eol, b"DRIVE linear=+0.30 angular=-0.08" + eol,
                         b"ESTOP ON" + eol, b"ESTOP OFF" + eol]
    assert all(b.isascii() for b in link.sent)
    assert c.poll() == 1 and c.rx == b"partial"      # complete lines printed, rest kept
    assert not c.link_ok() and c.telemetry() is None and c.stats.packets_sent == 4


# ---------------------------------------------------------------- rover-sniff
def test_sniff_decodes_jackson_sticks_frames():
    """Same frames comms_node.cpp accepts, split across reads, with junk around them."""
    from rover.sniff import Sniffer, byte_to_float
    sn = Sniffer(print_all=True)
    stream = bytes([0x00, 0x12, 0xFF, 0x01, 254, 127, 0x0A, 0xFF, 0xFF, 0x01, 0, 200, 0x0A])
    lines = sn.feed(stream[:4], now=0.0) + sn.feed(stream[4:], now=0.1)
    assert sn.sticks.frames == 2
    assert "var1=+1.00 var2=+0.00" in lines[0] and "(raw 254, 127)" in lines[0]
    assert "var1=-1.00" in lines[1]
    assert abs(byte_to_float(127) - 0.0) < 0.01
    assert not any(l.startswith("[text]") for l in lines)


def test_sniff_rejects_bad_sticks_frames_like_comms_node():
    from rover.sniff import SticksParser
    p = SticksParser()
    assert p.push(bytes([0xFF, 0x00, 1, 2, 0x0A])) == []       # CONTROL type: not sticks
    assert p.push(bytes([0xFF, 0x01, 1, 2, 0x0B])) == []       # wrong end byte
    assert p.push(bytes([0xFF, 0x01, 10, 65, 0x0A])) == [(10, 65)]   # 0x0A as a value is fine


def test_sniff_handles_rover_packets_and_text_together():
    from rover.sniff import Sniffer
    sn = Sniffer(print_all=True)
    data = (encode(Packet(5, DriveCmd(0.5, -0.25))) + b"hello rover" + bytes([13, 10])
            + bytes([0xFF, 0x01, 10, 65, 0x0A]))
    lines = sn.feed(data, now=0.0)
    assert any("[rover_control] seq=5 Drive linear=+0.50 angular=-0.25" in l for l in lines)
    assert "[text] hello rover" in lines
    assert sn.sticks.frames == 1
    assert not any(l == "[text] A" for l in lines)     # split-frame tail is not text


def test_base_station_restart_reserves_sequences(tmp_path, monkeypatch):
    """Survive an abrupt sender restart without reopening the receiver window."""
    from rover import client
    from rover.base_station import send_input
    radio = _FakeLink()
    monkeypatch.setattr(client, "UdpLink", lambda *a, **kw: radio)
    db = tmp_path / "sequences.sqlite3"
    receiver = RoverController()

    def deliver(now):
        while radio.sent:
            assert receiver.handle_bytes(radio.sent.pop(0), now)
        return receiver.update(now)

    first = connect("127.0.0.1", sequence_db=db)
    for _ in range(300):
        first.heartbeat()
    first.release_estop()
    old_release = radio.sent[-1]
    first.estop()
    assert not deliver(0.0).enabled
    assert receiver.estopped
    # No graceful shutdown or final write by the original process.
    second = connect("127.0.0.1", sequence_db=db)
    assert 0 < second.last_seq - first.last_seq < 128
    assert not receiver.handle_bytes(old_release, 0.7)
    assert receiver.estopped
    selected = send_input(second, 0.4, 0.0, ["release", Mode.Teleop], Mode.Idle)
    assert selected == Mode.Idle
    assert not deliver(0.71).enabled
    assert not receiver.estopped and receiver.mode == Mode.Idle
    selected = send_input(second, 0.0, 0.0, [Mode.Teleop], selected)
    selected = send_input(second, 0.5, 0.0, [], selected)
    assert deliver(0.72).enabled
    selected = send_input(second, 0.5, 0.0, [], selected)
    assert not deliver(0.93).enabled
    selected = send_input(second, 0.5, 0.0, [Mode.Teleop], selected)
    assert not deliver(0.94).enabled
    selected = send_input(second, 0.0, 0.0, [Mode.Teleop], selected)
    selected = send_input(second, 0.5, 0.0, [], selected)
    assert deliver(0.95).enabled
    selected = send_input(second, 0.0, 0.0, ["release", "estop"], selected)
    assert not deliver(0.96).enabled and receiver.estopped


def test_block_wrap_and_changed_reservation(tmp_path, monkeypatch):
    from rover import client
    radio = _FakeLink()
    monkeypatch.setattr(client, "SerialLink", lambda *a: radio)
    db = tmp_path / "sequences.sqlite3"
    blocks = client._SequenceBlocks
    # Start one reservation before rollover, then switch senders.
    import sqlite3
    from contextlib import closing
    endpoint = "serial:fake"
    blocks(db, endpoint)
    with closing(sqlite3.connect(db)) as conn, conn:
        conn.execute("UPDATE sequence_blocks SET last_seq=65408")
    first = connect(serial="fake", sequence_db=db)
    for _ in range(128):
        first.heartbeat()
    assert first.last_seq == 0
    second = connect(serial="fake", sequence_db=db)
    second.heartbeat()
    assert decode(radio.sent[-1]).seq == 1
    with pytest.raises(RuntimeError, match="another sender"):
        first.heartbeat()
    with pytest.raises(RuntimeError, match="restart"):
        first.release_estop()
    first.estop()
    assert decode(radio.sent[-1]).msg.engage


def test_autonomy_startup_wait_is_bounded_and_never_renews_motion():
    cfg = rover.ControllerConfig()
    cfg.autonomy_start_timeout_s = 0.40
    ctrl = RoverController(cfg)
    ctrl.handle_packet(Packet(1, SetModeCmd(Mode.Autonomous)), 0.0)
    assert not ctrl.update(0.2).enabled
    ctrl.set_autonomy_command(0.2, 0.0, 0.25)
    assert ctrl.update(0.39).enabled
    ctrl.handle_packet(Packet(2, SetModeCmd(Mode.Autonomous)), 0.39)
    ctrl.set_autonomy_command(0.6, 0.0, 0.41)
    assert not ctrl.update(0.41).enabled and ctrl.mode == Mode.Idle
    ctrl.handle_packet(Packet(3, SetModeCmd(Mode.Autonomous)), 0.5)
    ctrl.handle_packet(Packet(4, rover.Heartbeat()), 0.8)
    ctrl.set_autonomy_command(0.6, 0.0, 0.91)
    assert not ctrl.update(0.91).enabled
    ctrl.handle_packet(Packet(5, SetModeCmd(Mode.Autonomous)), 1.0)
    ctrl.set_autonomy_command(0.6, 0.0, 1.01)
    assert ctrl.update(1.02).enabled


def test_clock_reset_rejects_replayed_release_and_needs_new_grant():
    c = RoverController()
    assert not c.reset_clock_fault(1.0)
    c.handle_packet(Packet(40100, SetModeCmd(Mode.Teleop)), 4.0)
    c.handle_packet(Packet(40101, DriveCmd(0.3, 0.0)), 4.01)
    assert c.update(4.02).enabled
    c.local_estop()
    assert not c.update(1.0).enabled and c.clock_fault
    release = Packet(40102, EStopCmd(False))
    assert not c.handle_packet(release, 1.1)
    for now in (-1.0, float("nan"), float("inf")):
        assert not c.reset_clock_fault(now)
    assert c.reset_clock_fault(1.2)
    assert c.estopped and not c.clock_fault and not c.link_ok(1.2)
    assert not c.handle_packet(release, 1.3)
    assert c.estopped
    assert c.handle_packet(Packet(40103, EStopCmd(False)), 1.31)
    assert not c.estopped
    c.handle_packet(Packet(40104, DriveCmd(0.5, 0.0)), 1.32)
    assert not c.update(1.33).enabled
    c.handle_packet(Packet(40105, SetModeCmd(Mode.Teleop)), 1.34)
    c.handle_packet(Packet(40106, DriveCmd(0.5, 0.0)), 1.35)
    assert c.update(1.36).enabled


def test_cli_release_waits_for_deliberate_selection(tmp_path, monkeypatch):
    """Exercise two real CLI starts with an in-memory radio and a temporary home."""
    from rover import base_station, client

    monkeypatch.setattr(base_station.Path, "home", lambda: tmp_path)
    link = _FakeLink()
    monkeypatch.setattr(client, "UdpLink", lambda *args, **kwargs: link)
    monkeypatch.setattr(base_station.time, "sleep", lambda _: None)

    def run(*args):
        def poll(self):
            if hasattr(self, "polled"):
                raise KeyboardInterrupt
            self.polled = True
            return 0.0, 0.0, []

        monkeypatch.setattr(base_station.FakeInput, "poll", poll)
        link.sent.clear()
        base_station.main(["--fake", "--rover-ip", "127.0.0.1", *args])
        return [decode(data) for data in link.sent]

    original = run()
    assert any(isinstance(p.msg, SetModeCmd) for p in original)
    released = run("--release")
    assert released[0].seq > original[-1].seq
    assert isinstance(released[0].msg, EStopCmd) and not released[0].msg.engage
    assert not any(isinstance(p.msg, (SetModeCmd, DriveCmd)) for p in released)
    assert any(isinstance(p.msg, rover.Heartbeat) for p in released)
    armed = run("--release", "--mode", "autonomous")
    assert any(isinstance(p.msg, SetModeCmd) and p.msg.mode == Mode.Autonomous for p in armed)
    assert not any(isinstance(p.msg, DriveCmd) for p in armed)


def test_fast_restart_cannot_extend_previous_teleop_grant():
    from rover.base_station import send_input
    radio = FakeLink()
    client = CommandClient(radio.send, radio.recv)
    receiver = RoverController()
    receiver.handle_packet(Packet(65535, SetModeCmd(Mode.Teleop)), 0.0)
    receiver.handle_packet(Packet(0, DriveCmd(0.25, 0.0)), 0.0)
    selected = send_input(client, 0.9, 0.5, [], Mode.Idle)
    assert selected == Mode.Idle
    assert len(radio.sent) == 1 and isinstance(decode(radio.sent[0]).msg, rover.Heartbeat)
    assert len(radio.sent[0]) == 9
    assert receiver.handle_bytes(radio.sent[0], 0.12)
    assert receiver.update(0.13).linear == 0.25
    assert not receiver.update(0.15).enabled
