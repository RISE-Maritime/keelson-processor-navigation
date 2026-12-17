"""Sailing on from a named waypoint (`resume_from_waypoint_id`) is judged there by the route
monitor too, not only steered there by guidance.

Slipway sails a circuit as one voyage after another, each from the first waypoint, until the
pinned keelson carries Track.repeat (2026-12-17). Guidance steered for the first leg, while the
monitor re-acquired the leg nearest her -- from the end of the route, the last one -- and judged
the new voyage arrived within seconds.
"""

from __future__ import annotations

import pytest

from nav.guidance.track import Own, TrackGuide
from nav.route_monitor import geodesy as g
from nav.route_monitor.progress import ProgressTracker
from tests.routes import square_route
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


def test_rejoined_at_a_later_waypoint_it_is_the_leg_that_arrives_there():
    plan = square_route()
    tracker = ProgressTracker()
    tracker.rejoin(plan, "wp2")
    wp1 = plan.waypoints[1]
    # West of wp1, nearer the first leg than the second: re-acquired, it would be the first.
    p = tracker.update(plan, *g.destination(wp1.lat, wp1.lon, 270.0, 200.0), 10.0)
    assert (p.from_waypoint_id, p.next_waypoint_id) == ("wp1", "wp2")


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
