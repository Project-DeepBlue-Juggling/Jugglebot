"""Core UDP client for the Jetson↔can-bridge link.

:class:`TeensyLinkClient` owns the two UDP sockets (the STREAM port for the
high-rate push streams and the RPC port for request/response), runs a single
receive thread that polls both with ``select.select``, decodes each frame, and
dispatches typed events to registered callbacks.

It is **transport-only** — frame-type-specific behaviour (TIME_OF_DAY_QUERY
responses, heartbeat reply, telemetry → ROS topic, etc.) is the caller's
responsibility. The two upper-layer helpers in this package
(:class:`teensy_link.rpc.RpcClient` for outgoing RPCs and
:class:`teensy_link.tod_server.TimeOfDayServer` for incoming RPCs)
are built on top.

Threading model: one RX thread (``_rx_loop``) + optional one heartbeat thread
(spawned by :meth:`start_heartbeat`). UDP ``sendto`` is thread-safe so
``send_*`` methods are callable from any context.

Callback contract: subscribers are invoked **on the RX thread**. Keep them
short — do not block. For heavy work (e.g. ROS publishes), enqueue and process
on a dedicated thread.

Kernel RX timestamping (P2 of
``plans/archived/bridge-temporal-trustworthiness.md``, arc closed 2026-08-15 —
``logbook/2026-08-15-fw14-validated-arc-closed.md``):
the **RPC socket only** is opened with ``SO_TIMESTAMPNS`` so each received frame
carries the kernel's CLOCK_REALTIME receive time ``t2`` in ancillary data. That
``t2`` is handed to timestamp-aware subscribers (``subscribe(..,
with_rx_stamp=True)``) as a fifth argument, and is what lets
:class:`teensy_link.tod_server.TimeOfDayServer` answer a TIME_OF_DAY_QUERY with
the midpoint ``(t2 + t3)/2`` instead of the userspace-only ``t3`` — which
cancels the server's processing delay out of the Teensy's ``stamp + rtt/2``
anchor. The STREAM socket keeps the plain ``recvfrom`` path: it pays nothing.
"""

from __future__ import annotations

import errno
import logging
import select
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from . import protocol as p

logger = logging.getLogger(__name__)

Address = Tuple[str, int]
FrameCallback = Callable[[int, int, bytes, Address], None]
"""``(msg_type, seq, payload, from_addr)`` — invoked on RX thread."""

StampedFrameCallback = Callable[[int, int, bytes, Address, Optional[int]], None]
"""``(msg_type, seq, payload, from_addr, rx_wall_us)`` — the opt-in variant.

``rx_wall_us`` is the kernel's CLOCK_REALTIME receive time in microseconds, or
``None`` when the frame arrived without one (STREAM socket, unsupported
platform, or a degraded probe). Register with
``subscribe(msg_type, cb, with_rx_stamp=True)``.
"""


# ── Kernel RX timestamping constants ──────────────────────────────────────
# Python 3.8.10 (this Jetson's system interpreter, which runs ros_ws/) does NOT
# name SO_TIMESTAMPNS / SCM_TIMESTAMPNS in its ``socket`` module — measured
# 2026-08-11, and the 3.9 on this box is the same. So the numeric constant is
# the fallback, taken from /usr/include/asm-generic/socket.h where
# ``SO_TIMESTAMPNS`` resolves to ``SO_TIMESTAMPNS_OLD = 35`` for a 64-bit
# ``time_t``, and ``SCM_TIMESTAMPNS == SO_TIMESTAMPNS``. ``getattr`` first so a
# future interpreter that DOES name it wins over our hard-coded number.
#
# The constant being right is NOT proof the mechanism works — the setsockopt can
# succeed on a kernel that never delivers the cmsg. Hence the runtime probe in
# _drain_socket: the mode only becomes "kernel" once a real packet has actually
# carried a parseable timestamp.
SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
SCM_TIMESTAMPNS = getattr(socket, "SCM_TIMESTAMPNS", SO_TIMESTAMPNS)

# struct timespec { time_t tv_sec; long tv_nsec; } — two native words, 16 bytes
# on aarch64/x86-64. A platform where it is not 16 bytes (32-bit ARM) simply
# fails the length check in _parse_rx_timestamp_us and degrades to userspace.
_TIMESPEC = struct.Struct("@qq")

# recvmsg/CMSG_SPACE are POSIX-only — absent on Windows (the sim box runs parts
# of this suite). Probed at import so setup can fall back without raising.
_HAS_RECVMSG = hasattr(socket.socket, "recvmsg") and hasattr(socket, "CMSG_SPACE")
_RX_ANCBUF_SIZE = socket.CMSG_SPACE(_TIMESPEC.size) if _HAS_RECVMSG else 0

# Observable-fallback vocabulary (plan § P2: "log the mode once at startup and
# expose it where a bag can see it"). PROBING = setsockopt accepted, no packet
# has confirmed delivery yet; KERNEL = confirmed on a real packet; USERSPACE =
# unavailable or degraded, i.e. today's pre-P2 behaviour.
RX_STAMP_PROBING = "probing"
RX_STAMP_KERNEL = "kernel"
RX_STAMP_USERSPACE = "userspace"


def _parse_rx_timestamp_us(ancdata) -> Optional[int]:
    """Extract the SCM_TIMESTAMPNS CLOCK_REALTIME stamp (µs) from ancillary data.

    Returns ``None`` when no usable timestamp cmsg is present — which is the
    signal the caller uses to degrade the mode rather than silently stamp in
    userspace.
    """
    for level, ctype, cdata in ancdata:
        if (level == socket.SOL_SOCKET and ctype == SCM_TIMESTAMPNS
                and len(cdata) >= _TIMESPEC.size):
            sec, nsec = _TIMESPEC.unpack_from(cdata)
            return sec * 1_000_000 + nsec // 1000
    return None


def _seeded_type_counters() -> Dict[int, int]:
    """A per-msg-type counter dict with every known :class:`MsgType` id at 0.

    The ``default_factory`` for :class:`LinkStats`' two per-type dicts — see
    that class's docstring for why the seeding matters (snapshot race + honest
    zero rows).
    """
    return {int(t): 0 for t in p.MsgType}


class LinkBusyError(OSError):
    """Another process on this host already holds a can-bridge UDP port (BUG-26).

    The link is single-owner: two processes bound to the same port would split the
    inbound stream (the kernel delivers each datagram to ONE socket) and could both
    command the robot. The client never sets ``SO_REUSEADDR``, so the kernel refuses
    the second bind whatever the other program set, and this names the port.
    """


def _bind_exclusive(sock: socket.socket, host: str, port: int, role: str) -> None:
    """Bind ``sock`` WITHOUT ``SO_REUSEADDR``: one owner per port, enforced by the kernel.

    Production binds the fixed ports 5005/5006. Until 2026-11-01 the client set
    ``SO_REUSEADDR`` on them (a habit from a June probe tool, no recorded reason),
    which let a second process bind the same ports silently (the latent hazard in
    logbook 2026-07-12-cone-sync-udp-link-contention). Probed 2026-11-01 on the
    Jetson: two UDP sockets share a port only when BOTH set the option; without it
    the second bind is ``EADDRINUSE`` (whichever binds first), and a relaunch
    re-binds 0.08 ms after the old owner is SIGKILLed (UDP has no TIME_WAIT). The
    ephemeral binds the tests use (port 0) never set it either: on 2026-09-30, 900
    ephemeral binds shared 8-15 ports with the option set, and 0 without it.
    """
    try:
        sock.bind((host, port))
    except OSError as exc:
        sock.close()
        if exc.errno == errno.EADDRINUSE and port:
            raise LinkBusyError(
                errno.EADDRINUSE,
                "can-bridge %s port %s:%d is already bound by another process on this "
                "host; the link is single-owner (stop the other program; "
                "`ss -ulpn 'sport = :%d'` names it)" % (role, host, port, port),
            ) from exc
        raise


@dataclass
class LinkStats:
    """Counters surfaced for diagnostics; updated by the RX/TX paths.

    The two per-type dicts are PRE-SEEDED with every :class:`MsgType` id at
    zero (:func:`_seeded_type_counters`) for two reasons:

    * **Snapshot race.** :meth:`snapshot` copies them with ``dict(...)`` from a
      caller thread (the ROS timer) while the RX thread mutates them, with no
      lock anywhere on this path. Rebinding an EXISTING key is safe under the
      GIL; INSERTING one while ``dict()`` iterates raises ``RuntimeError:
      dictionary changed size during iteration``. Pre-seeding removes every
      insertion for a known type, and every bump site is rebind-only
      (``if key in dict``), so a frame whose msg_type this build's enum does
      not name (``decode_frame`` validates magic/version/length/CRC but not
      the type — the additive-firmware case) never inserts either: it is
      counted only in the aggregates, and snapshot() cannot race an insert
      from this class's own paths.
    * **Honest zeros.** A never-seen type renders as a real ``0`` row on
      ``/udp_diag`` instead of vanishing, so "this type is not flowing" is
      distinguishable from "this consumer forgot about this type".

    Note ``sum(rx_count_by_type) <= rx_frames``: ``rx_frames`` counts every
    datagram received, including the ones that then fail CRC or structural
    decode (``crc_errors`` / ``decode_errors``) and any unknown-type frame.

    ``seq_gaps`` has a NARROWER domain than the other RX counters: 5005/5006
    are fixed ports, so a second binder on this box steals datagrams into this
    process, and frames from a source other than the configured peer are
    excluded from sequence tracking (their seq comes from a foreign counter and
    would manufacture gaps). They stay counted in ``rx_frames`` and the per-type
    rows, so the foreign traffic remains visible as a discrepancy — see
    :meth:`TeensyLinkClient._track_seq`.
    """

    rx_frames: int = 0
    rx_bytes: int = 0
    tx_frames: int = 0
    tx_bytes: int = 0
    crc_errors: int = 0
    decode_errors: int = 0
    drain_capped: int = 0    # times a single drain hit the per-wakeup frame cap
    seq_gaps: int = 0        # aggregate RX sequence skips, both sockets — _track_seq
    rx_count_by_type: Dict[int, int] = field(default_factory=_seeded_type_counters)
    tx_count_by_type: Dict[int, int] = field(default_factory=_seeded_type_counters)
    last_rx_us: int = 0
    last_t2j_heartbeat_us: int = 0

    def snapshot(self) -> "LinkStats":
        return LinkStats(
            rx_frames=self.rx_frames,
            rx_bytes=self.rx_bytes,
            tx_frames=self.tx_frames,
            tx_bytes=self.tx_bytes,
            crc_errors=self.crc_errors,
            decode_errors=self.decode_errors,
            drain_capped=self.drain_capped,
            seq_gaps=self.seq_gaps,
            rx_count_by_type=dict(self.rx_count_by_type),
            tx_count_by_type=dict(self.tx_count_by_type),
            last_rx_us=self.last_rx_us,
            last_t2j_heartbeat_us=self.last_t2j_heartbeat_us,
        )


class TeensyLinkClient:
    """UDP transport for the Jetson side of the can-bridge link.

    Args:
        teensy_addr: Peer address (host, port_for_streams). RPC port is
            derived as ``port_for_streams + 1`` unless ``rpc_port`` overrides.
            Default ``(192.168.42.2, 5005)`` per ADR-0007 / the protocol.
        local_bind_stream: Local UDP port to bind for STREAM RX. Default
            ``5005`` (matches what the Teensy sends to). Pass a different port
            in tests to avoid binding the production port.
        local_bind_rpc: Local UDP port to bind for RPC RX. Default ``5006``.
            Tests can override.
        rpc_port: Override the Teensy-side RPC port. Default ``5006``.
        bind_host: Interface to bind on. Default ``"0.0.0.0"`` (all
            interfaces). Set to ``"127.0.0.1"`` in tests.
    """

    def __init__(
        self,
        teensy_addr: Address = None,  # type: ignore[assignment]
        local_bind_stream: int = p.PORT_STREAM,
        local_bind_rpc: int = p.PORT_RPC,
        rpc_port: Optional[int] = None,
        bind_host: str = "0.0.0.0",
    ):
        if teensy_addr is None:
            teensy_addr = (p.TEENSY_IP, p.PORT_STREAM)
        peer_host, peer_stream_port = teensy_addr
        self._peer_stream: Address = (peer_host, peer_stream_port)
        self._peer_rpc: Address = (peer_host, rpc_port if rpc_port is not None else p.PORT_RPC)
        self._bind_host = bind_host
        self._bind_stream = local_bind_stream
        self._bind_rpc = local_bind_rpc

        self._stream_sock: Optional[socket.socket] = None
        self._rpc_sock: Optional[socket.socket] = None

        # Last RX seq PER SOCKET (key: ``sock is self._rpc_sock``), for the
        # aggregate gap count. Two entries, never more — see _track_seq.
        self._last_rx_seq: Dict[bool, int] = {}

        # seq counters are per-direction. Wire wraps at 16 bits.
        # Each counter has its own lock, held across read-increment-encode-
        # sendto, because send_stream / send_rpc are called from several
        # threads (heartbeat, setpoint, ROS service threads): unlocked, two
        # senders could emit the same seq or put N+1 on the wire before N,
        # which the firmware counts as a downlink gap/duplicate. Holding the
        # lock across sendto is bounded: both sockets are non-blocking
        # (_open_sockets), so a full send buffer raises instead of waiting.
        self._tx_seq_stream = 0
        self._tx_seq_rpc = 0
        self._tx_lock_stream = threading.Lock()
        self._tx_lock_rpc = threading.Lock()
        # The TX stats are shared by all three send paths; always taken
        # INSIDE a per-socket lock (never the other way round), so no cycle.
        self._tx_stats_lock = threading.Lock()

        # Callbacks: list of (callback, wants_rx_stamp) per msg_type. A separate
        # "wildcard" list catches all frames (used by diagnostics) and is always
        # called with the plain 4-argument contract.
        self._callbacks: Dict[int, List[Tuple[FrameCallback, bool]]] = {}
        self._wildcard_callbacks: List[FrameCallback] = []
        self._cb_lock = threading.Lock()

        # Kernel RX timestamping state for the RPC socket (see module docstring).
        # Starts USERSPACE — no socket exists yet, so nothing can be stamped.
        self._rx_stamp_mode = RX_STAMP_USERSPACE

        # Threads
        self._rx_thread: Optional[threading.Thread] = None
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

        # Stats — read-only externally; mutated only on the RX/TX threads
        # (the TX fields under _tx_stats_lock, see _count_tx_frame).
        self.stats = LinkStats()
        # One ERROR per connection when the board speaks another protocol
        # version (reset in start()); see _note_version_mismatch.
        self._version_mismatch_logged = False

    # ── Lifecycle ────────────────────────────────────────────────────────

    def start(self) -> None:
        """Open sockets and start the RX thread. Idempotent."""
        if self._rx_thread is not None and self._rx_thread.is_alive():
            return
        self._stop_event.clear()
        self._version_mismatch_logged = False
        self._open_sockets()
        self._rx_thread = threading.Thread(
            target=self._rx_loop, name="teensy_link_rx", daemon=True
        )
        self._rx_thread.start()
        logger.info(
            "TeensyLinkClient started: peer=%s stream_bind=%s:%d rpc_bind=%s:%d",
            self._peer_stream,
            self._bind_host,
            self._bind_stream,
            self._bind_host,
            self._bind_rpc,
        )

    def stop(self, timeout: float = 1.0) -> None:
        """Stop the RX thread, close sockets. Idempotent."""
        self._stop_event.set()
        for t in (self._heartbeat_thread, self._rx_thread):
            if t and t.is_alive():
                t.join(timeout=timeout)
        self._heartbeat_thread = None
        self._rx_thread = None
        self._close_sockets()

    def __enter__(self) -> "TeensyLinkClient":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()

    def _open_sockets(self) -> None:
        # A NEW socket pair is a new sequence epoch: whatever the far end was
        # counting against the old pair says nothing about the frames arriving
        # on this one (and a peer that restarted alongside us restarts its own
        # counters at 0 — udp_link.cpp:41-42). Dropping the baseline costs the
        # first frame per socket, which _track_seq already treats as free.
        self._last_rx_seq.clear()

        stream = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _bind_exclusive(stream, self._bind_host, self._bind_stream, "stream")
        rpc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            _bind_exclusive(rpc, self._bind_host, self._bind_rpc, "RPC")
        except OSError:
            stream.close()   # never keep half a link
            raise
        self._stream_sock = stream
        self._stream_sock.setblocking(False)
        self._rpc_sock = rpc
        self._rpc_sock.setblocking(False)
        # RPC socket ONLY: ask the kernel to stamp each datagram's receive time.
        # The stream socket does not pay for this (it has no anchor role).
        self._arm_rx_timestamps(self._rpc_sock)

    def _arm_rx_timestamps(self, sock: socket.socket) -> None:
        """Attempt SO_TIMESTAMPNS on ``sock``; set the startup mode and log it once.

        Success here means only that the option was ACCEPTED. Confirmation that
        a timestamp actually arrives is the first-packet probe in
        :meth:`_drain_socket`, which is what moves the mode PROBING → KERNEL (or
        degrades it to USERSPACE).
        """
        if not _HAS_RECVMSG:
            self._rx_stamp_mode = RX_STAMP_USERSPACE
            logger.info(
                "RPC RX kernel timestamping unavailable (no recvmsg/CMSG_SPACE on "
                "this platform) — TIME_OF_DAY stamps fall back to userspace time"
            )
            return
        try:
            sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        except (OSError, OverflowError) as e:
            self._rx_stamp_mode = RX_STAMP_USERSPACE
            logger.warning(
                "RPC RX kernel timestamping setsockopt(SO_TIMESTAMPNS=%d) failed: %s "
                "— TIME_OF_DAY stamps fall back to userspace time",
                SO_TIMESTAMPNS, e,
            )
            return
        self._rx_stamp_mode = RX_STAMP_PROBING
        logger.info(
            "RPC RX kernel timestamping armed (SO_TIMESTAMPNS=%d); awaiting "
            "first-packet confirmation", SO_TIMESTAMPNS,
        )

    def _close_sockets(self) -> None:
        for s in (self._stream_sock, self._rpc_sock):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
        self._stream_sock = None
        self._rpc_sock = None

    @property
    def stream_sock(self) -> socket.socket:
        if self._stream_sock is None:
            raise RuntimeError("client not started")
        return self._stream_sock

    @property
    def rpc_sock(self) -> socket.socket:
        if self._rpc_sock is None:
            raise RuntimeError("client not started")
        return self._rpc_sock

    @property
    def rx_stamp_mode(self) -> str:
        """Kernel-RX-timestamping mode of the RPC socket — the observable fallback.

        One of :data:`RX_STAMP_PROBING` (armed, not yet confirmed by a real
        packet), :data:`RX_STAMP_KERNEL` (confirmed), :data:`RX_STAMP_USERSPACE`
        (unavailable, refused, or degraded after a packet arrived without a
        timestamp). A silent fallback would reintroduce the ``+p/2`` anchor bias
        invisibly, so this is surfaced rather than inferred.
        """
        return self._rx_stamp_mode

    # ── Sending ──────────────────────────────────────────────────────────

    def send_stream(self, msg_type: int, payload: bytes) -> None:
        """Send a frame on the STREAM port to the Teensy.

        Thread-safe: wire order equals seq order across concurrent callers.
        A raising ``sendto`` has still consumed its seq (the far end sees a
        one-frame gap, which is what it was), exactly as before the lock.
        """
        with self._tx_lock_stream:
            seq = self._tx_seq_stream
            self._tx_seq_stream = (seq + 1) & 0xFFFF
            frame = p.encode_frame(msg_type, seq, payload)
            self.stream_sock.sendto(frame, self._peer_stream)
            self._count_tx_frame(msg_type, len(frame))

    def send_rpc(self, msg_type: int, payload: bytes) -> None:
        """Send a frame on the RPC port to the Teensy. Thread-safe, as
        :meth:`send_stream`."""
        with self._tx_lock_rpc:
            seq = self._tx_seq_rpc
            self._tx_seq_rpc = (seq + 1) & 0xFFFF
            frame = p.encode_frame(msg_type, seq, payload)
            self.rpc_sock.sendto(frame, self._peer_rpc)
            self._count_tx_frame(msg_type, len(frame))

    def send_to(self, sock_kind: str, msg_type: int, seq: int, payload: bytes, dest: Address) -> None:
        """Send a frame to an explicit address. Used mainly for RPC responses.

        ``sock_kind`` is ``"stream"`` or ``"rpc"`` to pick which local socket
        to send from (the source port affects how the peer routes the reply).
        ``seq`` is supplied by the caller (we DON'T bump the tx counter here,
        since this is used for replies that should echo the request).
        """
        sock = self.stream_sock if sock_kind == "stream" else self.rpc_sock
        frame = p.encode_frame(msg_type, seq, payload)
        sock.sendto(frame, dest)
        self._count_tx_frame(msg_type, len(frame))

    def _count_tx_frame(self, msg_type: int, nbytes: int) -> None:
        """Bump ``tx_frames``, ``tx_bytes`` and the per-type TX counter (the
        /udp_diag tx_<TYPE> rows) under ``_tx_stats_lock``.

        Called AFTER a successful ``sendto`` in all three send paths, so the
        count is frames that reached the kernel — a raising send counts
        nothing. Rebind-only on the per-type dict (pre-seeded keys), so a
        snapshot() copy never races an insert. Exact under concurrent sends:
        the three senders share these counters, so the read-modify-writes are
        serialised by one lock (taken inside a per-socket lock, never around
        one).
        """
        with self._tx_stats_lock:
            self.stats.tx_frames += 1
            self.stats.tx_bytes += nbytes
            if msg_type in self.stats.tx_count_by_type:
                self.stats.tx_count_by_type[msg_type] += 1

    def send_heartbeat(self, t_jetson_us: Optional[int] = None, flags: int = 0) -> None:
        """Send a J→T heartbeat. Convenience wrapper around send_stream."""
        if t_jetson_us is None:
            t_jetson_us = int(time.time() * 1_000_000)
        hb = p.HeartbeatJ2T(t_jetson_us=t_jetson_us, flags=flags)
        self.send_stream(int(p.MsgType.HEARTBEAT_J2T), hb.pack())

    def start_heartbeat(self, hz: float = float(p.HEARTBEAT_HZ), flags: int = 0) -> None:
        """Spawn a background thread that sends J→T heartbeats at ``hz``.

        Idempotent — calling twice is a no-op.
        """
        if self._heartbeat_thread is not None and self._heartbeat_thread.is_alive():
            return
        period = 1.0 / hz
        self._heartbeat_flags = flags  # capture for the thread

        def _loop() -> None:
            while not self._stop_event.is_set():
                try:
                    self.send_heartbeat(flags=self._heartbeat_flags)
                except OSError as e:
                    logger.warning("heartbeat send failed: %s", e)
                self._stop_event.wait(period)

        self._heartbeat_thread = threading.Thread(
            target=_loop, name="teensy_link_hb", daemon=True
        )
        self._heartbeat_thread.start()

    def set_heartbeat_flags(self, flags: int) -> None:
        """Update the flag bits the heartbeat thread emits on its next tick."""
        self._heartbeat_flags = flags

    # ── Subscription ─────────────────────────────────────────────────────

    def subscribe(
        self,
        msg_type: int,
        callback: FrameCallback,
        *,
        with_rx_stamp: bool = False,
    ) -> Callable[[], None]:
        """Register a callback for a specific msg_type.

        Returns an unsubscribe function. The callback is invoked on the RX
        thread; keep it fast.

        ``with_rx_stamp=False`` (the default, and every pre-existing caller)
        keeps the 4-argument contract ``(msg_type, seq, payload, addr)``.
        ``with_rx_stamp=True`` opts into the 5-argument
        :data:`StampedFrameCallback` contract, whose extra ``rx_wall_us`` is the
        kernel receive time in µs (or ``None``). The opt-in is explicit rather
        than signature-sniffed so adding the argument can never silently break a
        handler that did not ask for it.
        """
        with self._cb_lock:
            self._callbacks.setdefault(int(msg_type), []).append(
                (callback, bool(with_rx_stamp))
            )

        def _unsub() -> None:
            with self._cb_lock:
                lst = self._callbacks.get(int(msg_type), [])
                for i, (cb, _wants) in enumerate(lst):
                    if cb is callback:
                        del lst[i]
                        return

        return _unsub

    def subscribe_all(self, callback: FrameCallback) -> Callable[[], None]:
        """Register a callback that receives every decoded frame.

        Useful for diagnostics, packet capture, and wildcard logging.
        """
        with self._cb_lock:
            self._wildcard_callbacks.append(callback)

        def _unsub() -> None:
            with self._cb_lock:
                try:
                    self._wildcard_callbacks.remove(callback)
                except ValueError:
                    pass

        return _unsub

    # ── RX loop ──────────────────────────────────────────────────────────

    def _rx_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                ready, _, _ = select.select(
                    [self._stream_sock, self._rpc_sock], [], [], 0.1
                )
            except (OSError, ValueError):
                # Socket(s) closed under us — exit gracefully
                return
            for s in ready:
                self._drain_socket(s)

    def _note_version_mismatch(self, data: bytes, addr) -> None:
        """Name a protocol version mismatch once per connection, at ERROR.

        A board on another protocol version has every frame dropped at the
        header check, so the operator would otherwise see only NO_HEARTBEAT.
        Never per frame: the flag is reset only by start().
        """
        if self._version_mismatch_logged:
            return
        self._version_mismatch_logged = True
        try:
            # Header: magic u16, version u8, msg_type u8, seq u16, length u16.
            board = struct.unpack_from("<HBBHH", data, 0)[1]
        except struct.error:
            board = -1
        logger.error(
            "can-bridge PROTOCOL VERSION MISMATCH: the board at %s speaks protocol %d, "
            "this host expects %d, so every frame is dropped (the link will read "
            "NO_HEARTBEAT). Flash the board to FW 57 (protocol 16), or run a host "
            "checkout that expects the board's protocol version.",
            addr[0] if addr else "?", board, p.PROTOCOL_VERSION,
        )

    # Cap frames drained per socket per select-wakeup so a
    # sustained flood on one socket can't starve the other within a single wakeup
    # (the stream socket could otherwise monopolise the RX loop and delay RPC
    # responses). 256 is ~16× the legitimate downlink rate; overflow is counted
    # (stats.drain_capped) and simply picked up on the next wakeup.
    _MAX_DRAIN_PER_WAKE = 256

    def _drain_socket(self, sock: socket.socket) -> None:
        # Drain pending frames on this socket without blocking, bounded per wakeup.
        #
        # The RPC socket uses recvmsg (same syscall class as recvfrom, one call
        # per datagram) so the kernel's RX timestamp rides along in ancillary
        # data. Hoisted out of the loop: one identity check per wakeup, not per
        # frame. The stream socket stays on recvfrom.
        #
        # is_rpc is hoisted for the same reason and doubles as the sequence
        # tracker's key: the two sockets carry independent wire counters.
        is_rpc = sock is self._rpc_sock
        # Expected SOURCE HOST for this socket, hoisted for the same reason: one
        # lookup per wakeup, not per frame. Host only — the peer's source port
        # is its own bound port, which need not be the port we send to. The
        # configured peer is an IP literal by contract (p.TEENSY_IP, an octet
        # quad from the generated protocol constants), so this is a plain
        # string compare with no resolution step on the RX path.
        peer_host = (self._peer_rpc if is_rpc else self._peer_stream)[0]
        stamped = (is_rpc
                   and self._rx_stamp_mode in (RX_STAMP_PROBING, RX_STAMP_KERNEL))
        for _ in range(self._MAX_DRAIN_PER_WAKE):
            rx_wall_us: Optional[int] = None
            try:
                if stamped:
                    data, ancdata, _msg_flags, addr = sock.recvmsg(
                        p.MAX_FRAME + 64, _RX_ANCBUF_SIZE
                    )
                    rx_wall_us = _parse_rx_timestamp_us(ancdata)
                    if rx_wall_us is None:
                        # setsockopt was accepted but the kernel is not actually
                        # delivering — degrade for the life of this client. This
                        # is the RUNTIME half of the probe; without it a silent
                        # userspace fallback would look like kernel stamping.
                        stamped = False
                        self._degrade_rx_stamping()
                    elif self._rx_stamp_mode == RX_STAMP_PROBING:
                        self._confirm_rx_stamping()
                else:
                    data, addr = sock.recvfrom(p.MAX_FRAME + 64)
            except BlockingIOError:
                return
            except OSError:
                return
            self.stats.rx_frames += 1
            self.stats.rx_bytes += len(data)
            # Monotonic clock: last_rx_us is one endpoint of the
            # time_since_last_rx_us / _t2j interval reads below. time.time()
            # (CLOCK_REALTIME) is NTP-steppable — a backward step would underflow
            # the age to a huge positive (spurious link-lost) or a negative;
            # time.monotonic() cannot step. The wire-bound anchor
            # (send_heartbeat's t_jetson_us) stays on time.time().
            self.stats.last_rx_us = int(time.monotonic() * 1_000_000)
            try:
                msg_type, seq, payload = p.decode_frame(data)
            except p.CrcError as e:
                # Typed CRC-16 mismatch — a corrupted frame, counted apart from a
                # structural decode error. (CrcError subclasses ValueError, so this
                # clause must precede the ValueError catch below.) Replaces the
                # former fragile `"CRC" in str(e)` string match.
                self.stats.crc_errors += 1
                logger.debug("CRC failure: %s (%d bytes from %s)", e, len(data), addr)
                continue
            except ValueError as e:
                # Structural decode error (bad magic/version/length/short frame).
                self.stats.decode_errors += 1
                logger.debug("decode failure: %s (%d bytes from %s)", e, len(data), addr)
                if str(e).startswith("bad version"):
                    self._note_version_mismatch(data, addr)
                continue
            # Sequence tracking is PEER-ONLY. 5005/5006 are fixed, well-known
            # ports: a second binder on this box (another client, a bench probe,
            # a stale process) can land datagrams here carrying seq values from
            # an entirely different counter, and feeding those to _track_seq
            # would manufacture gaps out of nothing.
            #
            # rx_frames, rx_bytes and the per-type counts stay UNFILTERED on
            # purpose: foreign traffic must stay VISIBLE. It then shows up as a
            # discrepancy between the aggregates and seq_gaps rather than
            # disappearing from the panel entirely.
            if addr[0] == peer_host:
                self._track_seq(is_rpc, seq)
            if msg_type in self.stats.rx_count_by_type:
                # Rebind-only: an unknown msg_type (newer firmware, same
                # PROTOCOL_VERSION — the additive convention) must not INSERT
                # on the RX thread while snapshot() copies on the ROS timer.
                # It stays counted in rx_frames, the documented superset.
                self.stats.rx_count_by_type[msg_type] += 1
            if msg_type == int(p.MsgType.HEARTBEAT_T2J):
                self.stats.last_t2j_heartbeat_us = self.stats.last_rx_us
            self._dispatch(msg_type, seq, payload, addr, rx_wall_us)
        else:
            # Loop ran the full cap without a BlockingIOError return — the socket
            # still had frames. Count it (surfaced on [diag]); the remainder is
            # drained on the next select wakeup (bounded, never a hard stall).
            self.stats.drain_capped += 1

    def _track_seq(self, is_rpc: bool, seq: int) -> None:
        """Count aggregate RX sequence skips, with one tracker PER SOCKET.

        The wire carries ONE sequence counter per (channel, direction): the
        Teensy bumps ``s_seq_stream_tx`` / ``s_seq_rpc_tx`` once per frame
        inside ``send_to`` (``udp_link.cpp:171``), whatever the message type.
        An aggregate count of skips is therefore the ONLY loss figure a
        receiver can honestly derive — a per-TYPE tally over a shared counter
        measures how often another type interleaved, not loss, which is what
        the predecessor of this method was doing
        (``logbook/2026-08-25-udp-gap-column-artifact.md``).

        Keyed on the socket because the two channels count independently;
        one tracker across both would score a gap on every alternation.

        **Only the STREAM half has a far-end counterpart.** The Teensy's own
        downlink gap counter (``track_downlink_seq``, ``udp_link.cpp:72-79``)
        is called under ``if (!is_rpc)`` (``udp_link.cpp:107``) — it is
        STREAM-ONLY. So the stream half of this counter measures the same
        quantity the Teensy measures for the opposite direction and the two are
        directly comparable; the RPC half has NO far-end counterpart at all,
        and a nonzero TOTAL may carry RPC gaps the far end never counted. A
        mismatch between the two ends is therefore not by itself evidence of
        anything until the halves are separated.

        Only frames from the CONFIGURED peer reach this method: ``_drain_socket``
        gates the call on the source address, so a second binder on the local
        ports cannot inject sequence numbers from a foreign counter (see the
        gate there for why the frame still counts in ``rx_frames``).

        Four caveats worth knowing before reading a nonzero value:

        * **A failed Teensy send is correctly a gap.** ``send_to`` consumes the
          seq (``udp_link.cpp:171``) BEFORE ``beginPacket``/``endPacket``, so a
          send that fails leaves a hole in the sequence. The frame never
          reached the wire, which is exactly what this counter means by
          missing — a feature, not noise.
        * **The echo path would poison this if a new TX type appeared.** The
          Teensy echoes any unhandled valid frame back VERBATIM
          (``udp_link.cpp:122-132``), carrying the Jetson's own seq from the
          opposite direction. Inert today — every msg_type the Jetson sends has
          a case in that switch — but the day a Jetson TX type is added without
          a matching Teensy case, its echoes land in this tracker's stream and
          the count stops meaning anything. Two details sharpen it: the echo is
          addressed to ``sock.remoteIP()`` (``udp_link.cpp:128``), i.e. back to
          WHOEVER sent the frame and not necessarily the Jetson; and it calls
          ``beginPacket``/``write``/``endPacket`` directly, bypassing
          ``send_to`` and therefore the Teensy's TX seq counters entirely — an
          echoed frame consumes no uplink seq of its own.
        * **One silent send-loss path is invisible here.** ``rpc.cpp:403``
          guards the reply with ``if (n)``: when ``pack_response`` fails,
          ``udp_send_rpc`` is never called, so NO seq is consumed and no hole
          appears in the sequence. That is the exact complement of the first
          caveat — a send that fails after the seq is taken shows up, a
          response that is never built does not.
        * **A peer restart costs exactly one gap, and looks like loss.** The
          Teensy's ``s_seq_stream_tx`` / ``s_seq_rpc_tx`` are file-scope
          statics with no reset path (``udp_link.cpp:41-42``), so they restart
          at 0 on a reboot and this tracker scores one skip against the
          pre-reboot baseline. One count, not a storm — but nothing in this
          counter distinguishes it from a real dropped frame. ``uptime_ms`` on
          the 10 Hz heartbeat is the only separating signal: a value that just
          went backwards means the gap on that tick was a reboot.

        Called on the RX thread only, so the increment needs no lock.
        """
        prev = self._last_rx_seq.get(is_rpc)
        self._last_rx_seq[is_rpc] = seq
        if prev is None:
            return                      # first frame on this socket: no baseline
        if seq != ((prev + 1) & 0xFFFF):
            self.stats.seq_gaps += 1

    def _confirm_rx_stamping(self) -> None:
        """PROBING → KERNEL on the first packet that actually carried a stamp.

        Logged ONCE (a state transition, not a per-packet event) — the RX loop
        must not gain per-frame work.
        """
        self._rx_stamp_mode = RX_STAMP_KERNEL
        logger.info(
            "RPC RX kernel timestamping CONFIRMED on first packet — "
            "TIME_OF_DAY stamps use the (t2+t3)/2 midpoint"
        )

    def _degrade_rx_stamping(self) -> None:
        """→ USERSPACE after a real packet arrived with no usable timestamp.

        One-shot: the mode latches, the drain goes back to ``recvfrom``, and the
        warning is emitted once, not per frame.
        """
        if self._rx_stamp_mode == RX_STAMP_USERSPACE:
            return
        self._rx_stamp_mode = RX_STAMP_USERSPACE
        logger.warning(
            "RPC RX kernel timestamping DEGRADED: setsockopt(SO_TIMESTAMPNS=%d) "
            "was accepted but a received packet carried no timestamp — "
            "TIME_OF_DAY stamps fall back to userspace time (anchor regains the "
            "+processing/2 bias)", SO_TIMESTAMPNS,
        )

    def _dispatch(
        self,
        msg_type: int,
        seq: int,
        payload: bytes,
        addr: Address,
        rx_wall_us: Optional[int] = None,
    ) -> None:
        with self._cb_lock:
            type_cbs = list(self._callbacks.get(msg_type, ()))
            wild_cbs = list(self._wildcard_callbacks)
        for cb, wants_stamp in type_cbs:
            try:
                if wants_stamp:
                    cb(msg_type, seq, payload, addr, rx_wall_us)   # type: ignore[call-arg]
                else:
                    cb(msg_type, seq, payload, addr)
            except Exception:
                logger.exception(
                    "callback for msg_type=%d raised; continuing", msg_type
                )
        for cb in wild_cbs:
            try:
                cb(msg_type, seq, payload, addr)
            except Exception:
                logger.exception(
                    "wildcard callback for msg_type=%d raised; continuing", msg_type
                )

    # ── Convenience queries ──────────────────────────────────────────────

    def time_since_last_rx_us(self) -> Optional[int]:
        """Microseconds since any frame was received from the peer, or None."""
        if self.stats.last_rx_us == 0:
            return None
        return int(time.monotonic() * 1_000_000) - self.stats.last_rx_us   # monotonic both endpoints

    def time_since_last_t2j_heartbeat_us(self) -> Optional[int]:
        """Microseconds since the last T→J heartbeat frame, or None."""
        if self.stats.last_t2j_heartbeat_us == 0:
            return None
        return int(time.monotonic() * 1_000_000) - self.stats.last_t2j_heartbeat_us   # monotonic both endpoints
