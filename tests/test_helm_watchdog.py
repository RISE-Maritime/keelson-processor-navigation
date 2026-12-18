"""Her helm says where it is stuck when guidance drives and no axes go out (2026-12-18).

GOT-DEMO's usv-6m sat still for minutes: the tick loop drove on (setpoints at 2 Hz, lever 100 %),
the mapping thread answered, and not one joystick axis reached the bus, with nothing in the log.
"""

from __future__ import annotations

import logging
import threading
import time

import pytest

from nav.bus.vehicle_control import HelmBackend
from nav.guidance.axes import Actuation

pytestmark = pytest.mark.unit


class _Publisher:
    def __init__(self, gate: threading.Event):
        self.gate, self.puts = gate, 0

    def put(self, _data) -> None:
        self.gate.wait()  # a put that does not return until the gate opens
        self.puts += 1

    def undeclare(self) -> None:
        pass


class _Session:
    def __init__(self):
        self.gate = threading.Event()

    def declare_publisher(self, _key, **_kwargs):
        return _Publisher(self.gate)

    def get(self, *_args, **_kwargs):
        return iter(())


class _World:
    def put_helm(self, *_):
        pass

    def put_helm_event(self, *_):
        pass


def _driving(backend: HelmBackend, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        backend.apply(Actuation((0.0, 60.0), time.time_ns() + 500_000_000))
        time.sleep(0.02)


def test_a_stuck_axis_thread_is_reported_once_with_every_stack(conf, caplog, capfd):
    session = _Session()
    backend = HelmBackend(session, conf, _World())
    backend.stall_s = 0.2
    backend.on_stuck = lambda: pytest.fail("exited while the stall was still short")
    backend.start()
    try:
        with caplog.at_level(logging.WARNING, logger="nav.bus.vehicle_control"):
            _driving(backend, 0.6)
        assert backend.stall_reported
        errors = [r for r in caplog.records if "Helm axes silent" in r.getMessage()]
        assert len(errors) == 1, "once, not every tick"
        assert "_publish_loop" in capfd.readouterr().err, "the stuck thread's stack is in the dump"
        assert "helm-axes=0x" in errors[0].getMessage(), "and the line says which id it ran as"

        session.gate.set()
        with caplog.at_level(logging.WARNING, logger="nav.bus.vehicle_control"):
            _driving(backend, 0.3)
        assert not backend.stall_reported
        assert any("going out again" in r.getMessage() for r in caplog.records)
    finally:
        session.gate.set()
        backend.close()


def test_silence_guidance_asked_for_is_not_a_stall(conf, caplog):
    session = _Session()
    backend = HelmBackend(session, conf, _World())
    backend.stall_s = 0.1
    backend.start()
    try:
        with caplog.at_level(logging.WARNING, logger="nav.bus.vehicle_control"):
            end = time.monotonic() + 0.4
            while time.monotonic() < end:
                backend.apply(Actuation())  # axes None: the failsafe's silence
                time.sleep(0.02)
        assert not backend.stall_reported
        assert not [r for r in caplog.records if "Helm axes silent" in r.getMessage()]
    finally:
        session.gate.set()
        backend.close()


def test_a_stall_that_does_not_clear_exits_so_the_container_restarts(conf, caplog):
    session = _Session()
    backend = HelmBackend(session, conf, _World())
    backend.stall_s, backend.exit_s = 0.1, 0.2
    exits = []
    backend.on_stuck = lambda: exits.append(time.monotonic())
    backend.start()
    try:
        with caplog.at_level(logging.WARNING, logger="nav.bus.vehicle_control"):
            _driving(backend, 0.2)
            assert not exits, "reported, not yet given up on"
            _driving(backend, 0.3)
        assert exits
        assert any("exiting so the container restarts" in r.getMessage() for r in caplog.records)
    finally:
        session.gate.set()
        backend.close()
