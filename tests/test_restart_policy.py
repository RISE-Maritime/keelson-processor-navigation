"""conduct.on_restart: what a restarted ANS does with the order it was carrying out.

Rebuilding the navigation container on 2026-12-19 lost usv-6m's order: she came back with none, the
helm went quiet and she stopped. Ted: "Let it be configurable: resume on restart, stop on restart,
or standby". A restart here is a new Processor on the same world, with the same store -- what the
container gets from its state volume.
"""

from __future__ import annotations

from argparse import Namespace as ns

import pytest

from nav import config as config_mod
from nav.conduct import persist
from nav.conduct.state import Mode
from nav.control.orders import GuidanceOrder, Kind
from nav.route_monitor import geodesy as g
from nav.runtime import Processor
from nav.state_file import StateFile
from tests import test_control
from tests.test_control import OPERATOR, _granted_token, _request, _sailing, caller

# The control suite's fixtures, by name: pytest finds a fixture in the module that uses it.
control_conf = test_control.control_conf
default_conf = test_control.default_conf

pytestmark = pytest.mark.unit


class Memory:
    def __init__(self, doc=None):
        self.doc = doc

    def load(self):
        return self.doc

    def save(self, doc):
        self.doc = doc


def _sailing_kept(conf, policy: str, grace_s: float = 0.0) -> tuple:
    store = Memory()
    rig = _sailing(conf)
    conf["conduct"]["on_restart"] = policy  # the restarted process's: the first one started plain
    conf["conduct"]["startup_grace_s"] = grace_s
    rig.p._store = store  # the first process keeps its order as the container would
    # Half-way along the second leg: she is making for wp2.
    wp1, wp2 = rig.plan.waypoints[1], rig.plan.waypoints[2]
    leg = g.bearing_deg(wp1.lat, wp1.lon, wp2.lat, wp2.lon)
    rig.pos = g.destination(wp1.lat, wp1.lon, leg, 500)
    rig.run(1.0)
    assert rig.p.guidance.state.to_waypoint_id == "wp2"
    assert store.doc is not None and store.doc["making_for"] == "wp2"
    return rig, store


def _restart(rig, store, seconds: float = 1.0, before=None):
    """The container is recreated: a new process, the world it hears, the state volume."""
    ids = iter(range(20_000, 30_000))
    tokens = iter(f"new-{i}" for i in range(100))
    rig.p = Processor(
        rig.p.conf,
        world=rig.p.world,
        id_factory=lambda: f"id{next(ids)}",
        token_factory=lambda: next(tokens),
        store=store,
    )
    if before is not None:
        before()
    rig.out = []
    rig.run(seconds)


def _decisions(rig) -> list[str]:
    return [o.payload.get("summary", "") for o in rig.published("navigation_decision")]


def _state_reason(rig) -> str:
    return rig.published("navigation_state")[-1].payload["reason"]


def test_resume_goes_on_making_for_the_same_waypoint(default_conf):
    rig, store = _sailing_kept(default_conf, "resume")
    _restart(rig, store)
    assert rig.p.conn_held, "nobody held the conn but the ANS: it takes it back"
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    assert rig.p.order.kind is Kind.TRACK and rig.p.order.resume_from_waypoint_id == "wp2"
    assert rig.p.guidance.state.to_waypoint_id == "wp2", "not the route from its first leg"
    assert any(s.startswith("restarted: order track") for s in _decisions(rig)), _decisions(rig)
    assert _state_reason(rig).startswith("restarted: order track from waypoint wp2 resumed")


def test_resume_under_a_station_s_conn_carries_its_order_on(default_conf):
    rig, store = _sailing_kept(default_conf, "resume")
    _request(rig)
    rig.run(0.5)
    token = _granted_token(rig)
    rig.lease(OPERATOR, token)
    p = rig.call(
        "set_guidance_order",
        {"caller": caller(OPERATOR, token=token), "order": {"heading_deg": 90.0}},
    )
    assert p.response["result"] == "COMMAND_RESULT_ACCEPTED", p.response["detail"]
    rig.run(1.0)
    _restart(rig, store, before=lambda: rig.lease(OPERATOR, token))  # its heartbeat goes on
    assert not rig.p.conn_held, "the station keeps the conn it held"
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    assert "carrying out the order of ted@roc1" in rig.p.conduct.reason
    assert rig.p.order.kind is Kind.HEADING and rig.p.order.value_deg == 90.0
    assert rig.p._ordered_by == OPERATOR


def test_the_station_heard_holding_again_needs_no_grace(default_conf):
    """T9 on the live bus: under a station's conn the restart waited the 12 s grace out, and she
    sat stopped. Its heartbeat arriving is what the grace waits for."""
    rig, store = _sailing_kept(default_conf, "resume", grace_s=12.0)
    _request(rig)
    rig.run(0.5)
    token = _granted_token(rig)
    rig.lease(OPERATOR, token)
    rig.run(1.0)
    assert store.doc["conn_holder"] == OPERATOR
    _restart(rig, store, seconds=1.0, before=lambda: rig.lease(OPERATOR, token))
    assert not rig.p.conn_held, "the station keeps the conn it held"
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    assert "carrying out the order of ted@roc1" in rig.p.conduct.reason


def test_standby_holds_her_where_she_is(default_conf):
    rig, store = _sailing_kept(default_conf, "standby")
    _restart(rig, store)
    order = rig.p.order
    assert order.kind is Kind.LOITER, order
    assert order.position == pytest.approx(rig.pos)
    assert order.radius_m == default_conf["conduct"]["unattended_hold_radius_m"]
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    assert _state_reason(rig).startswith("restarted: standing by (loiter 50 m)")


def test_stop_resumes_nothing_and_says_so(default_conf):
    rig, store = _sailing_kept(default_conf, "stop")
    order = {"caller": caller("slipway"), "order": {"heading_deg": 45.0}}
    p = rig.call("set_guidance_order", order)
    assert p.response["result"] == "COMMAND_RESULT_ACCEPTED", p.response["detail"]
    rig.run(6.0)  # past the keep interval
    assert store.doc["order"]["kind"] == "heading_deg"
    _restart(rig, store)
    assert rig.p.order.kind is Kind.TRACK and rig.p.order.resume_from_waypoint_id is None
    assert _state_reason(rig).startswith("restarted: no order (on_restart stop)")


def test_a_stale_order_is_not_resumed_she_stands_by(default_conf):
    rig, store = _sailing_kept(default_conf, "resume")
    rig.now += int(300e9)  # down for five minutes
    _restart(rig, store)
    assert rig.p.order.kind is Kind.LOITER
    assert "the kept order is 30" in _state_reason(rig), _state_reason(rig)


def test_an_order_for_another_voyage_is_not_resumed(default_conf):
    rig, store = _sailing_kept(default_conf, "resume")
    store.doc["voyage_id"] = "an-earlier-voyage"
    _restart(rig, store)
    assert rig.p.order.kind is Kind.LOITER
    assert "voyage an-earlier-voyage is no longer the one selected" in _state_reason(rig)


def test_a_record_it_cannot_read_resumes_nothing(default_conf):
    rig, store = _sailing_kept(default_conf, "resume")
    store.doc = {"version": 99}
    _restart(rig, store)
    assert rig.p.order.kind is Kind.TRACK and rig.p.order.resume_from_waypoint_id is None
    assert "cannot be read" in _state_reason(rig), _state_reason(rig)


def test_the_record_is_not_overwritten_before_it_is_used(default_conf):
    rig, store = _sailing_kept(default_conf, "resume", grace_s=12.0)
    store.doc["conn_holder"] = OPERATOR  # a station held it: the grace is waited out
    kept = dict(store.doc)
    _restart(rig, store, seconds=5.0)
    assert store.doc == kept, "the new process wrote over the order it has yet to resume"


@pytest.mark.parametrize("policy", ["resume", "standby", "stop"])
def test_a_first_start_with_nothing_kept_is_a_plain_start(default_conf, policy):
    default_conf["conduct"]["on_restart"] = policy
    rig = _sailing(default_conf)
    assert rig.p.order.kind is Kind.TRACK
    assert not any(s.startswith("restarted") for s in _decisions(rig))


def test_on_restart_must_be_a_known_policy(tmp_path):
    f = tmp_path / "c.yaml"
    f.write_text("entity_id: v\nconduct:\n  on_restart: drift\n")
    with pytest.raises(config_mod.ConfigError, match="on_restart"):
        config_mod.load(ns(config=str(f)))


def test_the_record_round_trips():
    order = GuidanceOrder(Kind.LOITER, None, None, 6.0, (57.7, 11.9), radius_m=50.0)
    kept = persist.Kept(order, "v1", "ted@roc1", None, "ted@roc1", 123)
    assert persist.decode(persist.encode(kept)) == kept


def test_the_state_file_survives_a_bad_write_and_reads_nothing_it_cannot(tmp_path):
    f = StateFile(str(tmp_path / "state" / "conduct.json"))
    assert f.load() is None
    f.save({"version": 1, "x": 1})
    assert f.load() == {"version": 1, "x": 1}
    f.path.write_text("{half a rec")
    assert f.load() is None


def test_holding_the_conn_itself_before_the_restart_it_takes_it_back_at_once(default_conf):
    rig, store = _sailing_kept(default_conf, "resume", grace_s=12.0)
    assert store.doc["conn_holder"] == test_control.ME
    _restart(rig, store, seconds=1.0)
    assert rig.p.conn_held, "it held the conn a moment ago: no station's heartbeat to wait for"
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    assert rig.p.order.resume_from_waypoint_id == "wp2"


def test_a_station_holding_before_the_restart_still_gets_the_grace(default_conf):
    rig, store = _sailing_kept(default_conf, "resume", grace_s=12.0)
    store.doc["conn_holder"] = OPERATOR
    _restart(rig, store, seconds=5.0)
    assert not rig.p.conn_held, "took the conn before the station's heartbeat could arrive"
