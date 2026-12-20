"""Sailing on from a named waypoint (`resume_from_waypoint_id`) is judged there by the route
monitor too, not only steered there by guidance.

Slipway sails a circuit as one voyage after another, each from the first waypoint, until the
pinned keelson carries Track.repeat (2026-12-17). Guidance steered for the first leg, while the
monitor re-acquired the leg nearest her -- from the end of the route, the last one -- and judged
the new voyage arrived within seconds.
"""

from __future__ import annotations

import pytest

from nav.guidance.track import Own, TrackGuide, wrap180
from nav.route_monitor import geodesy as g
from nav.route_monitor.progress import ProgressTracker
from nav.world.route import RouteLimits, RoutePlan, WaypointPlan
from tests.routes import ORIGIN, square_route
from tests.test_track_repeat import _load, _slipway_rig, slipway_conf  # noqa: F401 (fixture)

pytestmark = pytest.mark.unit


def _past_the_end(plan, metres: float = 10.0):
    last = plan.waypoints[-1]
    return g.destination(last.lat, last.lon, 0.0, metres)


def test_rejoined_at_the_first_waypoint_progress_keeps_the_first_leg_from_the_end_of_the_route():
    plan = square_route()
    tracker = ProgressTracker()
    assert tracker.update(plan, *_past_the_end(plan), 10.0).arrived
    assert tracker.rejoin(plan, "wp0")
    p = tracker.update(plan, *_past_the_end(plan), 10.0)
    assert not p.arrived
    assert (p.from_waypoint_id, p.next_waypoint_id) == ("wp0", "wp1")


def test_once_the_rejoined_leg_is_sailed_progress_goes_on_as_usual():
    plan = square_route()
    tracker = ProgressTracker()
    tracker.rejoin(plan, "wp0")
    wp1 = plan.waypoints[1]
    p = tracker.update(plan, *g.destination(wp1.lat, wp1.lon, 0.0, 1.0), 10.0)
    assert (p.from_waypoint_id, p.next_waypoint_id) == ("wp1", "wp2")
    # Held no longer: a leg further on, nearer by more than the margin, is re-acquired again.
    wp3 = plan.waypoints[3]
    p = tracker.update(plan, *g.destination(wp3.lat, wp3.lon, 0.0, 400.0), 10.0)
    assert p.from_waypoint_id == "wp2"


def test_rejoined_at_a_later_waypoint_it_is_judged_on_a_direct_leg_from_where_she_is():
    plan = square_route()
    tracker = ProgressTracker()
    tracker.rejoin(plan, "wp2")
    wp1 = plan.waypoints[1]
    # West of wp1, nearer the first leg than the second: re-acquired, it would be the first.
    p = tracker.update(plan, *g.destination(wp1.lat, wp1.lon, 270.0, 200.0), 10.0)
    assert (p.from_waypoint_id, p.next_waypoint_id) == ("wp1", "wp2")
    # On the line from where she was to wp2, not 200 m off the wp1 -> wp2 leg's.
    assert abs(p.xtd_m) < 1.0 and not p.deviation_active


def test_a_waypoint_not_on_the_plan_changes_nothing():
    plan = square_route()
    tracker = ProgressTracker()
    tracker.update(plan, *_past_the_end(plan), 10.0)
    assert not tracker.rejoin(plan, "nowhere")
    assert tracker.update(plan, *_past_the_end(plan), 10.0).arrived


def test_guidance_rejoined_at_the_first_waypoint_steers_for_it_from_the_end_of_the_route():
    plan = square_route()
    guide = TrackGuide()
    end = _past_the_end(plan)
    assert guide.follow(plan, Own(*end, heading_deg=180.0)).arrived
    guide.rejoin(plan, "wp0")
    state = guide.follow(plan, Own(*end, heading_deg=180.0))
    assert not state.arrived
    assert (state.from_waypoint_id, state.to_waypoint_id) == ("wp0", "wp1")
    # At wp1's wheel-over the hold ends and the route is followed as usual.
    wp1 = plan.waypoints[1]
    state = guide.follow(plan, Own(*g.destination(wp1.lat, wp1.lon, 180.0, 1.0), heading_deg=0.0))
    assert (state.from_waypoint_id, state.to_waypoint_id) == ("wp1", "wp2")


# -- through the processor, as Slipway's lap handover drives it ----------------------------------


def test_a_new_voyage_from_the_first_waypoint_handed_at_the_end_sails_another_lap(slipway_conf):  # noqa: F811
    """The live failure: ENDED at the last waypoint, handed a new voyage resuming from the first,
    she ended again within seconds, still "on the leg from 9"."""
    from nav.conduct.state import Mode

    rig = _slipway_rig(slipway_conf)
    _load(rig, {"track": {}})
    rig.run(1.0)
    rig.pos = _past_the_end(rig.plan)
    rig.run(5.0)
    assert rig.p.conduct.mode is Mode.ENDED, rig.p.conduct.reason
    first = rig.plan.waypoints[0].id
    _load(rig, {"track": {"resume_from_waypoint_id": first}})
    rig.run(5.0)
    assert rig.p.conduct.mode is Mode.UNDERWAY, rig.p.conduct.reason
    progress = rig.p.monitor.status.progress
    assert progress.from_waypoint_id == first and not progress.arrived


# -- Skip WP: a direct leg to the next mark (2026-12-20) ------------------------------------------


def _at(east_m: float, north_m: float):
    lat, lon = g.destination(*ORIGIN, 0.0, north_m)
    return g.destination(lat, lon, 90.0, east_m)


def _gentle_port_turn() -> RoutePlan:
    """North to wp1, then a gentle port turn to wp2 and on north. From 500 m short of wp1, wp2
    is fine on her port bow -- while the wp1 -> wp2 line, extended back, passes to starboard."""
    points = ((0.0, 0.0), (0.0, 1000.0), (-200.0, 1600.0), (-200.0, 2600.0))
    wps = tuple(
        WaypointPlan(id=f"wp{i}", lat=lat, lon=lon, planned_sog_knots=6.0, radius_m=30.0)
        for i, (lat, lon) in enumerate(_at(e, n) for e, n in points)
    )
    return RoutePlan("skip", 1, wps, limits=RouteLimits())


def test_skipping_a_waypoint_turns_her_the_short_way_for_the_next():
    """Crowsnest's Skip WP, as Ted saw it in port: skipping a mark before a port turn put her to
    starboard, onto the line of the leg that arrives at the next mark."""
    plan = _gentle_port_turn()
    guide = TrackGuide()
    here = _at(0.0, 500.0)
    own = Own(*here, heading_deg=0.0)
    assert guide.follow(plan, own).to_waypoint_id == "wp1"

    guide.rejoin(plan, "wp2")
    state = guide.follow(plan, own)
    assert (state.from_waypoint_id, state.to_waypoint_id) == ("wp1", "wp2")
    to_wp2 = g.bearing_deg(*here, plan.waypoints[2].lat, plan.waypoints[2].lon)
    assert abs(state.xte_m) < 0.5
    order = guide.helm(guide.course(state, own), own)
    assert abs(wrap180(order.course_deg - to_wp2)) < 1.0
    assert order.steering_pct < 0.0  # port, the short way round


def test_after_a_skip_the_monitor_judges_the_direct_leg():
    plan = _gentle_port_turn()
    tracker = ProgressTracker()
    here = _at(0.0, 500.0)
    assert tracker.update(plan, *here, 6.0).next_waypoint_id == "wp1"
    assert tracker.rejoin(plan, "wp2")
    p = tracker.update(plan, *here, 6.0)
    assert (p.from_waypoint_id, p.next_waypoint_id) == ("wp1", "wp2")
    # Judged on the wp1 -> wp2 line she would be ~160 m off it, and in deviation at once.
    assert abs(p.xtd_m) < 0.5 and not p.deviation_active


def test_at_the_skipped_to_mark_she_goes_on_along_the_route():
    plan = _gentle_port_turn()
    guide, tracker = TrackGuide(), ProgressTracker()
    here = _at(0.0, 500.0)
    guide.rejoin(plan, "wp2")
    tracker.rejoin(plan, "wp2")
    guide.follow(plan, Own(*here, heading_deg=0.0))
    tracker.update(plan, *here, 6.0)
    wp2 = plan.waypoints[2]
    past = g.destination(wp2.lat, wp2.lon, 0.0, 5.0)
    state = guide.follow(plan, Own(*past, heading_deg=0.0))
    assert (state.from_waypoint_id, state.to_waypoint_id) == ("wp2", "wp3")
    p = tracker.update(plan, *past, 6.0)
    assert (p.from_waypoint_id, p.next_waypoint_id) == ("wp2", "wp3")
    # The route's own leg now: off it to the east is off track again.
    aside = g.destination(*_at(-200.0, 2000.0), 90.0, 40.0)
    assert guide.follow(plan, Own(*aside, heading_deg=0.0)).xte_m > 35.0
    assert tracker.update(plan, *aside, 6.0).xtd_m > 35.0


def test_a_skip_inside_the_marks_wheel_over_turns_for_the_one_after():
    plan = _gentle_port_turn()
    guide = TrackGuide()
    wp2 = plan.waypoints[2]
    # 20 m east of wp2: the direct leg runs west, and its 90-degree turn north wheels over 30 m
    # out (wp2's radius) -- already behind her.
    close = g.destination(wp2.lat, wp2.lon, 90.0, 20.0)
    guide.rejoin(plan, "wp2")
    state = guide.follow(plan, Own(*close, heading_deg=0.0))
    assert state.to_waypoint_id == "wp3"
