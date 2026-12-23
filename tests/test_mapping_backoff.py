"""A refused install is not asked again on every tick (2026-12-23, sim-ted-ferry-rivo on DP).

Slipway refuses this processor's mapping while the ship's own DP system holds her conn
(ADR-0264). The mapping thread asked again on every tick -- 428 refusals in about 40 s, each
one a KIND_MAPPING_REFUSED decision.
"""

import threading

from nav.bus import vehicle_control as vc
from nav.bus.vehicle_control import HelmBackend


class World:
    def __init__(self):
        self.events = []

    def put_helm(self, mapping, now_ns):
        pass

    def put_helm_event(self, kind, text):
        self.events.append(kind)


def backend(set_ok):
    hb = HelmBackend.__new__(HelmBackend)
    conf = {"guidance": {"max_axis_age_s": 1.0, "mapping_poll_s": 0.1}}
    # Only what one pass of the mapping thread touches.
    hb.world, hb.gd = World(), conf["guidance"]
    hb.entity_id, hb.source_id = "sim-ferry", "navigation/0/guidance"
    hb._lock = threading.Lock()
    hb._want_install = hb._want_release = False
    hb._refused = None
    hb._set_refused_at = hb._set_refused_against = None
    hb._conn_key = ("dp@sim-ferry", "t1")
    hb.clock_s = 1000.0
    hb.monotonic = lambda: hb.clock_s
    hb.mapping = {}  # her mapping as polled: empty, FREE
    hb.sets = []
    hb._poll = lambda: hb.mapping
    hb._set = lambda m: (hb.sets.append(m), set_ok(m))[1]
    return hb


def tick(hb, dt=0.1):
    hb.clock_s += dt
    hb._want_install = True
    hb._mapping_once()


def test_a_refused_install_is_not_asked_again_on_every_tick():
    hb = backend(lambda m: False)
    for _ in range(40):  # 4 s of ticks
        tick(hb)
    assert len(hb.sets) == 1


def test_it_asks_again_once_the_retry_interval_has_passed():
    hb = backend(lambda m: False)
    tick(hb)
    hb.clock_s += vc.MAPPING_RETRY_S
    tick(hb, 0.0)
    assert len(hb.sets) == 2


def test_a_change_in_her_mapping_asks_at_once():
    hb = backend(lambda m: False)
    tick(hb)
    hb.mapping = {"max_axis_age_s": 1.0}  # still FREE (no axes), but changed
    tick(hb)
    assert len(hb.sets) == 2


def test_an_accepted_install_clears_the_back_off():
    ok = {"v": False}
    hb = backend(lambda m: ok["v"])
    tick(hb)
    hb.clock_s += vc.MAPPING_RETRY_S
    ok["v"] = True
    tick(hb, 0.0)
    assert hb._set_refused_at is None and "KIND_MAPPING_INSTALLED" in hb.world.events


def test_the_retry_interval_is_five_seconds():
    assert vc.MAPPING_RETRY_S == 5.0


def test_a_change_of_conn_ends_the_back_off():
    """DP lets go: her mapping is as empty as while refused, so only the conn says ask now."""
    hb = backend(lambda m: False)
    tick(hb)
    with hb._lock:
        hb._note_conn(("navigation/0@sim-ferry", "t2"))
    tick(hb)
    assert len(hb.sets) == 2


def test_the_same_conn_keeps_the_back_off():
    hb = backend(lambda m: False)
    tick(hb)
    with hb._lock:
        hb._note_conn(("dp@sim-ferry", "t1"))
    tick(hb)
    assert len(hb.sets) == 1
