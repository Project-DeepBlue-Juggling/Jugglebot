"""FW 57 (U7a): a LADDER_EVENT shares PORT_EVENT with STOP_EVENT. The forwarder must relay it to the
parent (its own message type) and must never feed HoldLogic or count it as a bad datagram."""
from __future__ import annotations

import socket
import time

import msgpack

import udp_protocol as gen


def _ladder_frame(seq=9):
    body = gen.LadderEvent.unpack(bytes(137))
    return gen.encode_frame(int(gen.MsgType.LADDER_EVENT), seq, body.pack())


def _forwarder(**kw):
    import teensy_link.stream_forwarder as sf
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    ev = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ev.bind(("127.0.0.1", 0))
    port = ev.getsockname()[1]
    ev.close()
    fwd = sf.StreamForwarder(control=b, sub_addr="tcp://127.0.0.1:1", teensy_addr=rx.getsockname(),
                             event_addr=("127.0.0.1", port), **kw)
    return sf, fwd, a, rx, port


def test_the_forwarder_relays_a_ladder_event_without_touching_hold_or_the_bad_counter():
    sf, fwd, parent, rx, port = _forwarder(wall_us=lambda: 555)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        raw = _ladder_frame()
        s.sendto(raw, ("127.0.0.1", port))
        time.sleep(0.05)
        fwd._read_events()
        m = msgpack.unpackb(parent.recv(65536), raw=False)
        assert m == {'t': sf.MSG_LADDER_EVENT, 'raw': raw, 'rx_wall_us': 555}
        assert fwd._hold.events_rx == 0 and fwd.events_bad_total == 0
    finally:
        s.close(), rx.close(), parent.close()


def test_the_parent_keeps_ladder_events_apart_from_stop_events_and_bounded():
    import teensy_link.stream_forwarder as sf
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    fp = sf.ForwarderProcess._for_socket(a)
    try:
        for k in range(sf.STOP_EVENT_RELAY_MAX + 2):
            b.send(msgpack.packb({'t': sf.MSG_LADDER_EVENT, 'raw': b'l%d' % k, 'rx_wall_us': k},
                                 use_bin_type=True))
        b.send(msgpack.packb({'t': sf.MSG_STOP_EVENT, 'raw': b's', 'rx_wall_us': 1}, use_bin_type=True))
        fp.drain_stats()
        assert len(fp.take_stop_events()) == 1
        ev = fp.take_ladder_events()
        assert len(ev) == sf.STOP_EVENT_RELAY_MAX and fp.ladder_events_lost == 2
        assert fp.take_ladder_events() == []
    finally:
        a.close(), b.close()
