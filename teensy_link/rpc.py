"""RPC layer over the can-bridge link.

Per ADR-0006 the link is UDP throughout; RPC reliability is therefore the
application's responsibility. This module provides two halves of that:

* :class:`RpcClient` — used to call methods *on the Teensy* (gain writes,
  state changes, encoder-search start, SDO read/write, etc.). Synchronous
  ``call()`` blocks the caller until a response arrives or the timeout
  expires; on timeout it retries up to ``retries`` times with the same
  ``req_id`` — BUT only for IDEMPOTENT methods. The firmware does NOT dedup by
  ``req_id`` (``rpc.cpp`` has no per-(method,req_id) response cache), so retrying a
  NON-idempotent method after a LOST RESPONSE would re-dispatch a
  physically-running op: HOME/ACTIVATE/DEACTIVATE would hit the busy latch and
  surface a spurious ``ERR_REJECTED``, BB_THROW would duplicate a throw,
  REBOOT_ODRIVES would re-arm the watchdog-suppression latch. Those methods
  (:data:`NON_IDEMPOTENT_METHODS`) are forced to ``retries=0``; their callers
  recover a genuinely lost *request* via the higher-level telemetry-completion
  monitors / CMD_RESULT loop, not an RPC re-dispatch. (A firmware
  (method,req_id)→response replay cache is the clean long-term fix — deferred to
  the firmware phase.)

* :class:`RpcServer` — used to *answer* RPCs initiated by the Teensy. The
  only one defined today is :data:`RpcMethod.TIME_OF_DAY_QUERY` (wall-clock
  anchor, see :class:`teensy_link.tod_server.TimeOfDayServer`).
  The infrastructure is generic so additional inbound methods can be
  registered later without rework.

The wire envelope (8-byte header + variable-length args/result) is defined in
the generated protocol module; this file is the *behaviour* layer on top.
"""

from __future__ import annotations

import logging
import struct
import threading
import time
from collections import deque
from typing import Callable, Deque, Dict, Optional, Tuple

from . import protocol as p
from .client import TeensyLinkClient, Address

logger = logging.getLogger(__name__)


# Methods the firmware does NOT dedup and that have SIDE EFFECTS (or hit a busy
# latch) on re-dispatch: retrying after a LOST RESPONSE would double-fire a
# throw, spuriously ERR_REJECT a physically-running move
# (home/activate/deactivate hit the firmware busy latch), or re-arm the reboot
# watchdog-suppression latch. call() forces retries=0 for these; their callers
# recover a genuinely lost REQUEST via telemetry-completion monitors / CMD_RESULT,
# never an RPC re-dispatch. (The clean fix is a firmware (method,req_id)→response
# replay cache — deferred to the firmware phase.)
NON_IDEMPOTENT_METHODS = frozenset({
    int(p.RpcMethod.HOME),
    int(p.RpcMethod.ACTIVATE),
    int(p.RpcMethod.ACTIVATE_TO),   # FW 51: the same busy latch as ACTIVATE
    int(p.RpcMethod.DEACTIVATE),
    int(p.RpcMethod.REBOOT_ODRIVES),
    # FW 58 (FEAT-81, owner decision): NEVER retried. The firmware does not dedup by
    # req_id and has no uptime floor, so a retry after a lost reply could land on the
    # fresh boot and reset it a second time.
    int(p.RpcMethod.REBOOT_BRIDGE),
    int(p.RpcMethod.BB_THROW),
    # A re-dispatched HAND_MOVE_TO (same req_id) would RETARGET the move in
    # flight, and the firmware would answer the original as SUPERSEDED under the
    # very req_id this call is waiting on — a retry would mis-report its own move.
    int(p.RpcMethod.HAND_MOVE_TO),
})


class RpcError(Exception):
    """Raised when an RPC completes with a non-OK status."""

    def __init__(self, method: int, status: int, message: str = "", payload: bytes = b""):
        self.method = method
        self.status = status
        #: The result blob the firmware sent WITH a non-OK status (REBOOT_BRIDGE's
        #: ERR_REJECTED carries refuse_mask / axis_mask); b"" when it sent none.
        self.payload = bytes(payload)
        try:
            status_name = p.RpcStatus(status).name
        except ValueError:
            status_name = f"status_{status}"
        try:
            method_name = p.RpcMethod(method).name
        except ValueError:
            method_name = f"method_{method}"
        super().__init__(f"{method_name}: {status_name}{(' ' + message) if message else ''}")


class RpcTimeout(RpcError):
    """RPC did not receive a response within timeout × retries."""

    def __init__(self, method: int, retries: int, timeout: float):
        super().__init__(method, int(p.RpcStatus.ERR_TIMEOUT), f"after {retries} retries × {timeout:.3f}s")
        self.retries = retries
        self.timeout = timeout


# ── Outgoing RPCs (Jetson → Teensy) ───────────────────────────────────────


class _PendingRpc:
    """Internal: a single in-flight RPC awaiting a response."""

    __slots__ = ("method", "req_id", "event", "response_payload", "response_status")

    def __init__(self, method: int, req_id: int):
        self.method = method
        self.req_id = req_id
        self.event = threading.Event()
        self.response_payload: bytes = b""
        self.response_status: int = 0


class HandTorqueScaleUnavailable(RuntimeError):
    """The hand ODrive's can.input_torque_scale could not be read back: the
    bridge refused (hand fw is not the (board, fw) the endpoint id belongs to, or
    the bus is down) or no reply newer than the trigger arrived in time. A caller
    gating the hand torque feedforward treats this exactly like a mismatch."""

    def __init__(self, reason: str, state: Optional[int] = None):
        super().__init__(reason)
        self.reason = reason
        self.state = state


class HandMoveToUnavailable(RuntimeError):
    """The bridge firmware has no HAND_MOVE_TO (it answered ERR_UNKNOWN_METHOD:
    can-bridge FW <= 25). A hand-jam recovery treats this as "relief only": it
    cannot raise or lower the hand, so it must report the jam unrecovered rather
    than fall back to any other hand-motion path."""

    def __init__(self, reason: str = "firmware has no HAND_MOVE_TO"):
        super().__init__(reason)
        self.reason = reason


class RpcClient:
    """Synchronous RPC client. Thread-safe; multiple callers can ``call()``
    concurrently — each gets a unique ``req_id`` and waits on its own event.

    Construct AFTER :meth:`TeensyLinkClient.start`. The client subscribes to
    ``RPC_RESPONSE`` frames on construction; unsubscribe via :meth:`close`.
    """

    def __init__(self, link: TeensyLinkClient, default_timeout: float = 0.5, default_retries: int = 2):
        self._link = link
        self._default_timeout = default_timeout
        self._default_retries = default_retries
        self._req_id_counter = 0
        self._req_id_lock = threading.Lock()
        # Map (method, req_id) -> _PendingRpc. We key by both because the
        # firmware echoes both fields and we want defence-in-depth against
        # a response for a stale req_id matching a fresh request.
        self._pending: Dict[Tuple[int, int], _PendingRpc] = {}
        self._pending_lock = threading.Lock()
        self._unsubscribe = link.subscribe(
            int(p.MsgType.RPC_RESPONSE), self._on_response
        )

    def read_hand_input_torque_scale(self, *, timeout_s: float = 1.0,
                                     poll_s: float = 0.02,
                                     rpc_timeout: Optional[float] = None) -> int:
        """Read the hand ODrive's ``axis0.config.can.input_torque_scale`` back.

        Returns the uint32 value from a TxSdo reply cached AFTER this call's
        first GET_HAND_TORQUE_SCALE (``reply_seq`` strictly greater than the
        first response's), so a value cached before the call can never pass
        for a fresh read. The first call triggers the RxSdo unless one is already
        in flight (that earlier read's answer is accepted: it reads the same
        register, at most the firmware's 500 ms in-flight window earlier).

        Raises :class:`HandTorqueScaleUnavailable` on a bridge refusal (state 3
        fw mismatch / unverified, state 4 bus down) or when no fresh reply lands
        within ``timeout_s``; :class:`RpcError` passes through (an FW <= 21 board
        answers ERR_UNKNOWN_METHOD). Blocks up to ``timeout_s`` — never call it
        from a control loop.
        """
        from . import rpc_args as _ra
        method = int(p.RpcMethod.GET_HAND_TORQUE_SCALE)

        def _poll():
            r = _ra.decode_hand_torque_scale_result(self.call(method, b"", timeout=rpc_timeout))
            if r.state == _ra.HTS_STATE_FW_MISMATCH:
                raise HandTorqueScaleUnavailable(
                    "hand ODrive firmware is not the (board, fw) the endpoint id belongs to", r.state)
            if r.state == _ra.HTS_STATE_BUS_DOWN:
                raise HandTorqueScaleUnavailable("CAN3 refused the read (bus down / no partner)", r.state)
            return r

        seq0 = _poll().reply_seq
        deadline = time.monotonic() + float(timeout_s)
        while True:
            r = _poll()
            if r.reply_seq > seq0:
                return int(r.value)
            if time.monotonic() >= deadline:
                raise HandTorqueScaleUnavailable(
                    f"no torque-scale reply within {timeout_s:.2f} s", r.state)
            time.sleep(float(poll_s))

    def hand_move_to(self, target_rev: float, vel_rps: float = 2.5,
                     timeout_s: float = 12.0) -> bytes:
        """Move the hand (axis 6) to ``target_rev`` with ACTIVATE's TRAP_TRAJ
        ladder at cruise ``vel_rps``, and block until the MOVE ends.

        The can-bridge (FW 26+) defers the reply to the move's end, so the
        return is the ResultHandMoveTo blob of a move that is over (decode with
        :func:`rpc_args.decode_hand_move_to_result`): outcome ARRIVED (at
        target, handed off to PASSTHROUGH) or SUPERSEDED (a newer HAND_MOVE_TO,
        e.g. from :meth:`hand_move_to_nowait` on another thread, retargeted it),
        plus the measured position at the reply. ``timeout_s`` must exceed the
        firmware's 10 s move timeout so a slow move is reported by the firmware
        (``RpcError`` ERR_TIMEOUT, hand IDLE) rather than by this client
        (:class:`RpcTimeout`, move state unknown).

        Raises :class:`HandMoveToUnavailable` when the firmware answers
        ERR_UNKNOWN_METHOD (FW <= 25); :class:`RpcError` for every refusal or
        abort (ERR_BAD_ARGS / ERR_BUS_DOWN / ERR_REJECTED / ERR_TIMEOUT) and
        :class:`RpcTimeout` when no reply arrives. Never retried (a re-dispatch
        would retarget its own move). Blocks for the whole move — never call it
        from an executor or control loop.
        """
        from . import rpc_args as _ra
        try:
            return self.call(int(p.RpcMethod.HAND_MOVE_TO),
                             _ra.encode_hand_move_to(target_rev, vel_rps),
                             timeout=float(timeout_s), retries=0)
        except RpcTimeout:
            raise
        except RpcError as exc:
            if exc.status == int(p.RpcStatus.ERR_UNKNOWN_METHOD):
                raise HandMoveToUnavailable() from exc
            raise

    def hand_move_to_nowait(self, target_rev: float, vel_rps: float = 2.5) -> "RpcCall":
        """Send HAND_MOVE_TO and return the in-flight :class:`RpcCall` at once,
        so a caller can watch telemetry (tracking, stall) while the move runs
        and retarget it with a second HAND_MOVE_TO. ``RpcCall.result()`` raises
        :class:`RpcError` on a non-OK reply; map ERR_UNKNOWN_METHOD to
        :class:`HandMoveToUnavailable` yourself (see :meth:`hand_move_to`)."""
        from . import rpc_args as _ra
        return self.send_nowait(int(p.RpcMethod.HAND_MOVE_TO),
                                _ra.encode_hand_move_to(target_rev, vel_rps))

    def close(self) -> None:
        """Detach from the underlying link. Pending calls will time out."""
        if self._unsubscribe is not None:
            self._unsubscribe()
            self._unsubscribe = None

    def __enter__(self) -> "RpcClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def _next_req_id(self) -> int:
        with self._req_id_lock:
            self._req_id_counter = (self._req_id_counter + 1) & 0xFFFF
            # Avoid 0 to keep "no req_id" sentinel safely distinct.
            if self._req_id_counter == 0:
                self._req_id_counter = 1
            return self._req_id_counter

    def call(
        self,
        method: int,
        args: bytes = b"",
        *,
        timeout: Optional[float] = None,
        retries: Optional[int] = None,
    ) -> bytes:
        """Send an RPC, block waiting for the response, return the result blob.

        Raises:
            RpcTimeout: no response after timeout × (1 + retries) attempts.
            RpcError: response arrived with non-OK status.
        """
        if timeout is None:
            timeout = self._default_timeout
        if retries is None:
            retries = self._default_retries
        if int(method) in NON_IDEMPOTENT_METHODS:
            # The firmware does not dedup — never re-dispatch a non-idempotent op
            # (a lost response must not double-fire / hit the busy latch). The
            # caller recovers a lost request via its completion monitor. This
            # OVERRIDES any caller-supplied retries by design.
            retries = 0
        req_id = self._next_req_id()
        pending = _PendingRpc(int(method), req_id)
        key = (pending.method, req_id)
        with self._pending_lock:
            self._pending[key] = pending
        try:
            payload_head = p.RpcRequest(
                method=int(method), req_id=req_id, arg_len=len(args), pad=0
            ).pack()
            packet = payload_head + args
            got = False
            for attempt in range(retries + 1):
                self._link.send_rpc(int(p.MsgType.RPC_REQUEST), packet)
                if pending.event.wait(timeout):
                    got = True
                    break
                logger.debug(
                    "rpc retry method=%s req_id=%d attempt=%d/%d",
                    p.RpcMethod(method).name if int(method) in {m.value for m in p.RpcMethod} else int(method),
                    req_id,
                    attempt + 1,
                    retries,
                )
            # Close the response-lands-after-final-wait race: the reply can arrive
            # between the last wait() returning False and here (the _on_response
            # handler runs on the RX thread). Check the event once more before
            # declaring a timeout, so an accepted op is never reported as timed out.
            if not got and not pending.event.is_set():
                raise RpcTimeout(int(method), retries, timeout)

            if pending.response_status != int(p.RpcStatus.OK):
                raise RpcError(int(method), pending.response_status,
                               payload=pending.response_payload)
            return pending.response_payload
        finally:
            with self._pending_lock:
                self._pending.pop(key, None)

    def send_nowait(self, method: int, args: bytes = b"") -> "RpcCall":
        """Send an RPC ONCE and return immediately; collect the response later
        through the returned :class:`RpcCall`.

        For pipelined streams whose delivery is confirmed by something other than
        this ack (the firmware-over-CAN DATA frames: the board's window ACK /
        BAD_SEQ is the proof, the bridge's ack only says "handed to CAN"). There
        is NO retry on this path — a lost request or response is the caller's to
        handle — so it is safe for every method, NON_IDEMPOTENT_METHODS included.
        :meth:`call` is unchanged. The caller MUST :meth:`RpcCall.release` every
        call it makes (``result()`` does so), or its pending entry stays in the
        correlation map.
        """
        req_id = self._next_req_id()
        pending = _PendingRpc(int(method), req_id)
        key = (pending.method, req_id)
        with self._pending_lock:
            self._pending[key] = pending
        try:
            packet = p.RpcRequest(
                method=int(method), req_id=req_id, arg_len=len(args), pad=0
            ).pack() + args
            self._link.send_rpc(int(p.MsgType.RPC_REQUEST), packet)
        except BaseException:
            with self._pending_lock:
                self._pending.pop(key, None)
            raise
        return RpcCall(self, pending)

    def _release(self, pending: _PendingRpc) -> None:
        with self._pending_lock:
            self._pending.pop((pending.method, pending.req_id), None)

    def _on_response(self, msg_type: int, seq: int, payload: bytes, addr: Address) -> None:
        if len(payload) < p.RPC_RESPONSE_SIZE:
            logger.debug("RPC_RESPONSE too short (%d bytes)", len(payload))
            return
        head = p.RpcResponse.unpack(payload[: p.RPC_RESPONSE_SIZE])
        result_blob = payload[p.RPC_RESPONSE_SIZE : p.RPC_RESPONSE_SIZE + head.res_len]
        key = (int(head.method), int(head.req_id))
        with self._pending_lock:
            pending = self._pending.get(key)
        if pending is None:
            logger.debug(
                "stray RPC_RESPONSE method=%d req_id=%d (no pending)",
                head.method, head.req_id,
            )
            return
        pending.response_status = int(head.status)
        pending.response_payload = result_blob
        pending.event.set()


class RpcCall:
    """One request sent by :meth:`RpcClient.send_nowait`, awaiting its response."""

    __slots__ = ("_client", "_pending")

    def __init__(self, client: RpcClient, pending: _PendingRpc):
        self._client = client
        self._pending = pending

    @property
    def method(self) -> int:
        return self._pending.method

    @property
    def req_id(self) -> int:
        return self._pending.req_id

    def done(self) -> bool:
        """True once the response has arrived."""
        return self._pending.event.is_set()

    def wait(self, timeout: float) -> bool:
        """Block up to ``timeout`` for the response; True if it arrived."""
        return self._pending.event.wait(timeout)

    def result(self) -> bytes:
        """Release the call and return its result blob. Raises :class:`RpcTimeout`
        (retries=0, timeout=0) if no response has arrived, or :class:`RpcError`
        for a non-OK status — the same outcomes :meth:`RpcClient.call` raises."""
        self.release()
        if not self._pending.event.is_set():
            raise RpcTimeout(self._pending.method, 0, 0.0)
        if self._pending.response_status != int(p.RpcStatus.OK):
            raise RpcError(self._pending.method, self._pending.response_status)
        return self._pending.response_payload

    def release(self) -> None:
        """Drop the correlation entry; a response arriving later is ignored as
        stray. Idempotent."""
        self._client._release(self._pending)


class PlatformFrameWaiter:
    """Awaits Platform-Teensy relay replies (PLATFORM_FRAME uplinks) by
    ``(can_id, dlc)`` — the correlation TILT_READ/STATE_READ already use
    (``teensy_bridge_node.py``'s ``_await_platform_reply`` /
    ``_on_platform_frame`` / ``_platform_replies`` is the tested mechanism this
    reimplements for standalone, non-ROS callers such as the Platform
    firmware-over-CAN update flow, which correlates FW_UPDATE_REPLY 0x6F1 the
    same way).

    :meth:`clear` drops any stale latched reply for a can_id — call it BEFORE
    sending the triggering RPC so a leftover reply from an earlier read can't
    satisfy a new one. :meth:`wait` then blocks the calling thread for a fresh
    reply on that can_id/dlc.

    :meth:`take` is the arrival-order view of the same frames (2026-11-19): it
    pops the OLDEST unread reply, so a caller that must see every reply of a
    burst (the firmware-update DATA window, whose replies arrive late and in
    batches from the bridge's relay ring) neither loses one to the latest-reply
    slot nor drops a fresh one with a clear() after reading a stale one.
    :meth:`clear` empties both views. :meth:`wait` is unchanged.
    """

    #: Unread replies kept per can_id for :meth:`take`; the oldest falls off.
    TAKE_QUEUE_DEPTH = 64

    def __init__(self, link: TeensyLinkClient):
        self._replies: Dict[int, Tuple[bytes, int]] = {}
        self._queues: Dict[int, Deque[Tuple[bytes, int]]] = {}
        self._cv = threading.Condition()
        self._unsubscribe = link.subscribe(int(p.MsgType.PLATFORM_FRAME), self._on_frame)

    def close(self) -> None:
        if self._unsubscribe is not None:
            self._unsubscribe()
            self._unsubscribe = None

    def __enter__(self) -> "PlatformFrameWaiter":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def _on_frame(self, msg_type: int, seq: int, payload: bytes, addr: Address) -> None:
        try:
            pf = p.PlatformFrame.unpack(payload)
        except Exception:  # noqa: BLE001 — never kill the RX thread on a malformed frame
            return
        data = bytes(pf.data[: pf.dlc])
        with self._cv:
            self._replies[int(pf.can_id)] = (data, int(pf.dlc))
            q = self._queues.get(int(pf.can_id))
            if q is None:
                q = self._queues[int(pf.can_id)] = deque(maxlen=self.TAKE_QUEUE_DEPTH)
            q.append((data, int(pf.dlc)))
            self._cv.notify_all()

    def clear(self, can_id: int) -> None:
        """Drop any latched reply for ``can_id``, and every unread one queued for :meth:`take`."""
        with self._cv:
            self._replies.pop(int(can_id), None)
            self._queues.pop(int(can_id), None)

    def take(self, can_id: int, expected_dlc: int, timeout: float) -> Optional[bytes]:
        """Pop the oldest unread reply on ``can_id`` (replies of another dlc are
        discarded), blocking up to ``timeout`` for one to arrive. Returns the
        raw reply bytes, or ``None`` on timeout."""
        deadline = time.monotonic() + timeout
        with self._cv:
            while True:
                q = self._queues.get(int(can_id))
                while q:
                    data, dlc = q.popleft()
                    if dlc == expected_dlc:
                        return data
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._cv.wait(remaining)

    def wait(self, can_id: int, expected_dlc: int, timeout: float) -> Optional[bytes]:
        """Block for a fresh reply on ``can_id`` with ``expected_dlc``.
        Returns the raw reply bytes, or ``None`` on timeout."""
        deadline = time.monotonic() + timeout
        with self._cv:
            while True:
                entry = self._replies.get(int(can_id))
                if entry is not None and entry[1] == expected_dlc:
                    return entry[0]
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._cv.wait(remaining)


# ── Incoming RPCs (Teensy → Jetson) ───────────────────────────────────────


RpcHandler = Callable[..., Tuple[int, bytes]]
"""``(req_id, args, from_addr) -> (status, result_blob)``.

Status is an :class:`RpcStatus` value; the result_blob is method-specific.
The handler must not raise — return ``ERR_REJECTED`` or similar instead.

A handler registered with ``register(..., wants_rx_stamp=True)`` is instead
called as ``(req_id, args, from_addr, rx_wall_us)``, where ``rx_wall_us`` is the
kernel CLOCK_REALTIME receive time of the request datagram in microseconds, or
``None`` when the platform/kernel did not supply one. The opt-in is explicit so
the extra argument can never reach a 3-argument handler.
"""


class RpcServer:
    """Receives RpcRequest frames from the Teensy and dispatches to handlers.

    Used by :class:`TimeOfDayServer` for the wall-clock anchor handshake.
    Register additional handlers via :meth:`register`.

    Construct AFTER :meth:`TeensyLinkClient.start`.
    """

    def __init__(self, link: TeensyLinkClient):
        self._link = link
        # method -> (handler, wants_rx_stamp)
        self._handlers: Dict[int, Tuple[RpcHandler, bool]] = {}
        self._lock = threading.Lock()
        # with_rx_stamp=True: the RPC socket is the one the client opens with
        # SO_TIMESTAMPNS, so inbound requests carry the kernel receive time t2.
        # It is forwarded only to handlers that asked for it (see register()).
        self._unsubscribe = link.subscribe(
            int(p.MsgType.RPC_REQUEST), self._on_request, with_rx_stamp=True
        )

    def close(self) -> None:
        if self._unsubscribe is not None:
            self._unsubscribe()
            self._unsubscribe = None

    def __enter__(self) -> "RpcServer":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def register(self, method: int, handler: RpcHandler, *,
                 wants_rx_stamp: bool = False) -> None:
        """Register a handler for a specific RPC method.

        Overwrites any prior handler for that method.

        ``wants_rx_stamp=True`` opts the handler into the 4-argument form
        ``(req_id, args, addr, rx_wall_us)``; the default keeps the 3-argument
        contract every existing handler was written against.
        """
        with self._lock:
            self._handlers[int(method)] = (handler, bool(wants_rx_stamp))

    def unregister(self, method: int) -> None:
        with self._lock:
            self._handlers.pop(int(method), None)

    def _on_request(self, msg_type: int, seq: int, payload: bytes, addr: Address,
                    rx_wall_us: Optional[int] = None) -> None:
        # rx_wall_us defaults to None so a direct call (tests, or a caller that
        # dispatches without the client) still works unchanged.
        if len(payload) < p.RPC_REQUEST_SIZE:
            logger.warning("RPC_REQUEST too short (%d bytes) from %s", len(payload), addr)
            return
        head = p.RpcRequest.unpack(payload[: p.RPC_REQUEST_SIZE])
        args = payload[p.RPC_REQUEST_SIZE : p.RPC_REQUEST_SIZE + head.arg_len]
        with self._lock:
            entry = self._handlers.get(int(head.method))
        if entry is None:
            status = int(p.RpcStatus.ERR_UNKNOWN_METHOD)
            result_blob = b""
        else:
            handler, wants_rx_stamp = entry
            try:
                if wants_rx_stamp:
                    status, result_blob = handler(int(head.req_id), args, addr,
                                                  rx_wall_us)
                else:
                    status, result_blob = handler(int(head.req_id), args, addr)
            except Exception:
                logger.exception(
                    "RPC handler for method=%d req_id=%d raised; returning ERR_REJECTED",
                    head.method, head.req_id,
                )
                status = int(p.RpcStatus.ERR_REJECTED)
                result_blob = b""
        self._send_response(int(head.method), int(head.req_id), status, result_blob, addr)

    def _send_response(
        self, method: int, req_id: int, status: int, result_blob: bytes, addr: Address
    ) -> None:
        head = p.RpcResponse(
            method=method, req_id=req_id, status=status, res_len=len(result_blob)
        ).pack()
        # Send back to the source addr on the same RPC socket. seq=0 is
        # conventional for responses since the req_id provides correlation.
        self._link.send_to("rpc", int(p.MsgType.RPC_RESPONSE), 0, head + result_blob, addr)
