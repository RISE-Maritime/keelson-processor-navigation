"""keelson#493: Track.repeat sails the route as a circuit, and a new voyage starts afresh."""

from __future__ import annotations

import pytest

from nav.control.orders import GuidanceOrder
from nav.guidance.track import Own, TrackGuide
from nav.route_monitor import geodesy as g
from nav.route_monitor.progress import ProgressTracker
from tests.routes import square_route

pytestmark = pytest.mark.unit


def test_repeat_round_trips_and_is_described():
    order = GuidanceOrder.from_payload({"track": {"repeat": True}})
    assert order.repeat and order.to_payload() == {"track": {"repeat": True}}
    assert GuidanceOrder.from_payload({"track": {}}).repeat is False
    assert order.describe().startswith("track repeating")


def test_repeat_survives_the_wire_where_keelson_carries_it():
    from google.protobuf import json_format
    from keelson.payloads.NavigationState_pb2 import GuidanceOrder as Proto

    if "repeat" not in Proto.Track.DESCRIPTOR.fields_by_name:
        pytest.skip("the pinned keelson predates keelson#493")
    back = json_format.MessageToDict(
        json_format.ParseDict({"track": {"repeat": True}}, Proto()),
        preserving_proto_field_name=True,
    )
    assert GuidanceOrder.from_payload(back).repeat


def test_a_closed_plan_returns_to_its_first_waypoint_under_an_id_of_its_own():
    plan = square_route()
    closed = plan.closed()
    assert closed.circuit and not plan.circuit
    assert [w.id for w in closed.waypoints] == ["wp0", "wp1", "wp2", "wp3", "wp0~"]
    first, closing = closed.waypoints[0], closed.waypoints[-1]
    assert (closing.lat, closing.lon) == (first.lat, first.lon)
    assert (closed.route_id, closed.edition) == (plan.route_id, plan.edition)
    assert closed.closed() == closed, "closing a circuit again changes nothing"


def _near_closing(plan, short_m: float):
    """On the closing leg, `short_m` before the first waypoint."""
    a, b = plan.waypoints[-2], plan.waypoints[-1]
    return g.destination(b.lat, b.lon, g.bearing_deg(b.lat, b.lon, a.lat, a.lon), short_m)


def test_guidance_turns_onto_the_first_leg_at_the_closing_mark_and_never_arrives():
    plan = square_route().closed()
    guide = TrackGuide()
    # The closing leg runs west, back to wp0; the first leg leaves north.
    on_closing = _near_closing(plan, 400.0)
    state = guide.follow(plan, Own(*on_closing, heading_deg=270.0))
    assert (state.from_waypoint_id, state.to_waypoint_id) == ("wp3", "wp0~")
    at_wheel_over = _near_closing(plan, 5.0)
    state = guide.follow(plan, Own(*at_wheel_over, heading_deg=270.0))
    assert (state.from_waypoint_id, state.to_waypoint_id) == ("wp0", "wp1")
    assert not state.arrived and not guide.arrived
    # And on round: the first leg again, then the second.
    up = g.destination(plan.waypoints[0].lat, plan.waypoints[0].lon, 0.0, 300.0)
    assert guide.follow(plan, Own(*up, heading_deg=0.0)).to_waypoint_id == "wp1"


def test_the_route_monitor_wraps_too():
    plan = square_route().closed()
    tracker = ProgressTracker()
    tracker.update(plan, *_near_closing(plan, 400.0), 10.0)
    p = tracker.update(plan, *_near_closing(plan, 1.0), 10.0)
    assert not p.arrived and p.from_waypoint_id == "wp0" and p.next_waypoint_id == "wp1"


def test_an_open_route_still_arrives():
    plan = square_route()
    last = plan.waypoints[-1]
    near = g.destination(last.lat, last.lon, 0.0, 5.0)
    guide = TrackGuide()
    guide.follow(plan, Own(*g.destination(last.lat, last.lon, 0.0, 300.0), heading_deg=180.0))
    assert guide.follow(plan, Own(*near, heading_deg=180.0)).arrived


# -- through the processor, as Slipway's handover drives it -------------------------------------


@pytest.fixture
def slipway_conf(conf):
    """test_control's conf, as Slipway's handover finds her: the kernel a permitted controller,
    and the process the conn's default holder."""
    conf["modules"].update(route_monitor=True, guidance=True, decision_log=True, control=True)
    conf["inputs"] = {
        "location_fix": "gnss",
        "heading_true_north_deg": "slipway",
        "course_over_ground_deg": "slipway",
        "speed_over_ground_knots": "slipway",
    }
    conf["conduct"]["fixed_authority_level"] = "AUTHORITY_LEVEL_REMOTE_CONTROLLED"
    conf["guidance"].update(full_ahead_sog_knots=20.0)
    conf["control"]["controllers"] = ["slipway"]
    conf["conduct"].update(take_conn_when_free=True, default_holder=True, startup_grace_s=0.0)
    return conf


def _slipway_rig(conf):
    from tests.test_control import Rig

    return Rig(conf)


def _load(rig, order):
    from tests.test_control import caller, load

    p = rig.call("load_route", load(caller=caller("slipway"), initial_order=order))
    assert p.response["result"] == "COMMAND_RESULT_ACCEPTED", p.response["detail"]
    return p.response["voyage_id"]


def test_a_new_voyage_on_the_same_route_does_not_inherit_the_last_ones_arrival(slipway_conf):
    """Reloading a scenario puts her back at the start and hands her the same route again. The
    finished voyage's arrival latch held the new one "already at the final waypoint"
    (2026-12-17)."""
    from nav.conduct.state import Mode

    rig = _slipway_rig(slipway_conf)
    _load(rig, {"track": {}})
    rig.run(1.0)
    last = rig.plan.waypoints[-1]
    rig.pos = g.destination(last.lat, last.lon, 0.0, 10.0)
    rig.run(5.0)
    assert rig.p.conduct.mode is Mode.ENDED, rig.p.conduct.reason
    wp0 = rig.plan.waypoints[0]
    rig.pos = g.destination(wp0.lat, wp0.lon, 0.0, 100.0)  # back at the start, as a reload is
    _load(rig, {"track": {}})
    rig.run(1.5)
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason


def test_a_repeating_track_sails_past_the_last_waypoint_without_arriving(slipway_conf):
    from nav.conduct.state import Mode

    rig = _slipway_rig(slipway_conf)
    _load(rig, {"track": {"repeat": True}})
    rig.run(1.0)
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    last = rig.plan.waypoints[-1]
    rig.pos = g.destination(last.lat, last.lon, 0.0, 10.0)
    rig.run(5.0)
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    assert rig.p.guidance.track.arrived is False
