"""Backend A on the bus: the vehicle_control/v1 mapping, and the axes at their own rate.

Two daemon threads, apart from the tick:

- The axis publisher repeats the tick's last ``Actuation`` at ``publish_hz`` (10-20 Hz, as the
  interface requires) and stops at its ``valid_until_ns``. A tick loop that stalls therefore goes
  silent, and silence is the vehicle's stop signal.
- The mapping thread reads ``get_control_mapping`` every ``mapping_poll_s`` into the World, and on
  the tick's request installs or releases this processor's mapping. It installs only when the
  vehicle reports an empty mapping, read immediately before: another controller's mapping is never
  overwritten, it is reported (VehicleControl has no token, so this is a read-then-write race that
  keelson cannot close; docs/PLAN.md §7).
"""

from __future__ import annotations

import faulthandler
import logging
import os
import sys
import threading
import time

from .. import config as config_mod
from ..guidance.axes import AXIS_SUBJECTS, FREE, OURS, Actuation, ownership, wanted_mapping

logger = logging.getLogger(__name__)


class RpcFailed(RuntimeError):
    pass


#: Guidance has wanted axes on the bus this long and none have gone out: the axis thread is
#: stuck, and every thread's stack is logged once. On 2026-12-18 her helm went silent while the
#: tick loop drove on (setpoints at 2 Hz, lever 100 %), nothing in the log, and the vessel sat
#: still until the container was restarted. An exception there would have been printed, so the
#: thread was waiting somewhere; this is how the next one says where.
AXES_STALL_S = 2.0

#: After the executor REFUSES an install, wait this long before asking again (unless her mapping
#: changes). It retried on every tick: on 2026-12-23 sim-ted-ferry-rivo's DP system held her
#: conn, the executor refused this processor's mapping (Slipway ADR-0264), and it was asked 428
#: times in about 40 s, each refusal also a KIND_MAPPING_REFUSED decision.
MAPPING_RETRY_S = 5.0

#: Still silent this long after the report: the process exits, and Docker's restart policy brings
#: it back. A restart is what cleared the stall on 2026-12-18; until then she sat with no helm and
#: nobody told. ``os._exit``, because a graceful shutdown joins the stuck thread and undeclares on
#: the session it is stuck in.
AXES_EXIT_S = 10.0
#: The exit status of that exit: EX_SOFTWARE.
STUCK_EXIT_STATUS = 70


def _exit_stuck() -> None:
    for handler in logging.getLogger().handlers:
        handler.flush()
    sys.stderr.flush()
    os._exit(STUCK_EXIT_STATUS)


class HelmBackend:
    def __init__(self, session, conf: dict, world, clock=time.time_ns):
        self.session = session
        self.world = world
        self.clock = clock
        self.gd = conf["guidance"]
        self.realm, self.entity_id = conf["realm"], conf["entity_id"]
        self.source_id = config_mod.module_source_id(conf, "guidance")
        self._lock = threading.Lock()
        self._actuation = Actuation()
        self._want_install = False
        self._want_release = False
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._threads: list[threading.Thread] = []
        self._publishers: dict[str, object] = {}
        self._refused: str | None = None
        # Monotonic seconds of the last refused install, and the mapping it was refused against.
        self._set_refused_at: float | None = None
        self._set_refused_against: str | None = None
        self._conn_key = None
        self.monotonic = time.monotonic
        self._warned_no_responder = False
        self.axis_puts = 0
        # Monotonic seconds: the last axis put, and since when guidance has wanted one.
        self._last_put = time.monotonic()
        self._wanted_since: float | None = None
        self.stall_reported = False
        self.stall_s = AXES_STALL_S
        self.exit_s = AXES_EXIT_S
        self.on_stuck = _exit_stuck

    def start(self) -> None:
        import keelson
        from keelson.scaffolding import declare_publisher_for_subject

        for subject in AXIS_SUBJECTS.values():
            key = keelson.construct_pubsub_key(self.realm, self.entity_id, subject, self.source_id)
            self._publishers[subject] = declare_publisher_for_subject(self.session, key, subject)
        for target, name in ((self._publish_loop, "helm-axes"), (self._mapping_loop, "helm-map")):
            thread = threading.Thread(target=target, name=name, daemon=True)
            thread.start()
            self._threads.append(thread)

    def apply(self, actuation: Actuation, conn_key=None) -> None:
        with self._lock:
            self._actuation = actuation
            self._note_conn(conn_key)
            if actuation.mapping == "install":
                self._want_install = True
            elif actuation.mapping == "release":
                self._want_release = True
        if actuation.mapping is not None:
            self._wake.set()
        self._watch(actuation)

    def _watch(self, actuation: Actuation) -> None:
        """Called from the tick: log every thread's stack, once, when the axes should be going
        out and have not for ``stall_s``, and exit when they are still silent ``exit_s`` later.
        Silence that guidance asked for is not a stall."""
        now = time.monotonic()
        live = actuation.axes is not None and self.clock() <= actuation.valid_until_ns
        if not live:
            self._wanted_since = None
            return
        if self._wanted_since is None:
            self._wanted_since = now
            return
        quiet = now - max(self._wanted_since, self._last_put)
        if quiet < self.stall_s:
            if self.stall_reported:
                self.stall_reported = False
                logger.warning("Helm axes are going out again")
            return
        if not self.stall_reported:
            self.stall_reported = True
            threads = threading.enumerate()
            names = ", ".join(f"{t.name}=0x{t.ident:016x}" for t in threads if t.ident)
            logger.error(
                "Helm axes silent for %.1f s while guidance drives (%d puts so far); "
                "every thread's stack follows (%s)",
                quiet,
                self.axis_puts,
                names,
            )
            faulthandler.dump_traceback(file=sys.stderr, all_threads=True)
        if quiet >= self.stall_s + self.exit_s:
            logger.critical(
                "Helm axes silent for %.1f s: exiting so the container restarts with a new session",
                quiet,
            )
            self.on_stuck()

    def close(self) -> None:
        self._stop.set()
        self._wake.set()
        for thread in self._threads:
            thread.join(timeout=5)
        for pub in self._publishers.values():
            pub.undeclare()
        self._publishers.clear()

    def _publish_loop(self) -> None:
        import keelson

        float_cls = keelson.get_protobuf_message_class_from_type_name("keelson.TimestampedFloat")
        order = (AXIS_SUBJECTS["steering"], AXIS_SUBJECTS["throttle"])
        period = 1.0 / self.gd["publish_hz"]
        deadline = time.monotonic()
        while not self._stop.is_set():
            now = self.clock()
            with self._lock:
                act = self._actuation
            if act.axes is not None and now <= act.valid_until_ns:
                try:
                    for subject, value in zip(order, act.axes, strict=True):
                        msg = float_cls(value=float(value))
                        msg.timestamp.FromNanoseconds(now)
                        self._publishers[subject].put(
                            keelson.enclose(msg.SerializeToString(), enclosed_at=now)
                        )
                    self.axis_puts += 1
                    self._last_put = time.monotonic()
                except Exception:
                    logger.exception("Failed to publish axes")
            deadline += period
            delay = deadline - time.monotonic()
            if delay < 0:
                deadline, delay = time.monotonic(), 0.0
            self._stop.wait(delay)

    def _mapping_loop(self) -> None:
        while not self._stop.is_set():
            self._mapping_once()
            self._wake.wait(self.gd["mapping_poll_s"])
            self._wake.clear()

    def _note_conn(self, conn_key) -> None:
        """Under the lock: a change of conn holder (or token) ends a refused install's back-off.
        When her DP system lets go of the conn, her mapping is as empty as while it was refused,
        so only the conn says the next install may be taken: waiting out the back-off would leave
        her without a helm for up to MAPPING_RETRY_S."""
        if conn_key != self._conn_key:
            self._conn_key = conn_key
            self._set_refused_at = self._set_refused_against = None

    def _install_backed_off(self, mapping) -> bool:
        """Whether a refused install is still too recent to ask again: within MAPPING_RETRY_S of
        the refusal, and her mapping unchanged since. A change (released, someone else's) asks at
        once."""
        if self._set_refused_at is None:
            return False
        if repr(mapping) != self._set_refused_against:
            return False
        return self.monotonic() - self._set_refused_at < MAPPING_RETRY_S

    def _mapping_once(self) -> None:
        """One pass of the mapping thread: read her mapping, then install or release on request."""
        mapping = self._poll()
        with self._lock:
            install, release = self._want_install, self._want_release
            self._want_install = self._want_release = False
        status = ownership(mapping, self.entity_id, self.source_id)
        if install and status == FREE and not self._install_backed_off(mapping):
            if self._set(wanted_mapping(self.source_id, self.gd["max_axis_age_s"])):
                self.world.put_helm_event(
                    "KIND_MAPPING_INSTALLED",
                    f"steering and throttle mapped to {self.source_id}",
                )
                self._refused = None
                self._set_refused_at = self._set_refused_against = None
                self._poll()
            else:
                self._set_refused_at = self.monotonic()
                self._set_refused_against = repr(mapping)
        elif install and status not in (FREE, OURS):
            signature = repr(mapping)
            if signature != self._refused:
                self._refused = signature
                self.world.put_helm_event(
                    "KIND_MAPPING_REFUSED",
                    f"vehicle_control mapping is {status}; not taking the helm",
                )
                logger.warning("vehicle_control mapping is %s; not taking the helm", status)
        if release and status == OURS and self._set({"axes": {}}):
            self.world.put_helm_event("KIND_MAPPING_RELEASED", "vehicle_control mapping cleared")
            self._poll()

    def _poll(self) -> dict | None:
        from google.protobuf import json_format
        from keelson.interfaces.VehicleControl_pb2 import ControlAxisMapping

        mapping = None
        try:
            data = self._call("get_control_mapping", None)
            if data is not None:
                mapping = json_format.MessageToDict(
                    ControlAxisMapping.FromString(data), preserving_proto_field_name=True
                )
                self._warned_no_responder = False
            elif not self._warned_no_responder:
                self._warned_no_responder = True
                logger.warning("No vehicle_control/v1 responder for %s", self.entity_id)
        except Exception as exc:
            logger.warning("get_control_mapping failed: %s", exc)
        self.world.put_helm(mapping, self.clock())
        return mapping

    def _set(self, mapping: dict) -> bool:
        from google.protobuf import json_format
        from keelson.interfaces.VehicleControl_pb2 import ControlAxisMapping

        request = json_format.ParseDict(mapping, ControlAxisMapping()).SerializeToString()
        try:
            if self._call("set_control_mapping", request) is None:
                logger.warning("set_control_mapping: no responder")
                return False
            return True
        except Exception as exc:
            logger.warning("set_control_mapping refused: %s", exc)
            self.world.put_helm_event("KIND_MAPPING_REFUSED", f"set_control_mapping failed: {exc}")
            return False

    def _call(self, procedure: str, payload: bytes | None) -> bytes | None:
        import keelson

        key = keelson.construct_rpc_key(
            self.realm, self.entity_id, "vehicle_control", "v1", procedure, self.gd["responder_id"]
        )
        kwargs = {"timeout": self.gd["rpc_timeout_s"]}
        if payload:
            kwargs["payload"] = payload
        for reply in self.session.get(key, **kwargs):
            if reply.ok is not None:
                return bytes(reply.ok.payload.to_bytes())
            raise RpcFailed(_error_text(bytes(reply.err.payload.to_bytes())))
        return None


def _error_text(data: bytes) -> str:
    try:
        from keelson.interfaces.ErrorResponse_pb2 import ErrorResponse

        err = ErrorResponse.FromString(data)
        return err.error_description or str(err.code)
    except Exception:
        return data.decode("utf-8", "replace")
