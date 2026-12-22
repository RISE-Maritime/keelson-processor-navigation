"""keelson#500: a course or heading order may say how she turns onto it -- a radius or a rate."""

from __future__ import annotations

import math

import pytest

from nav.control.orders import GuidanceOrder, OrderError
from nav.guidance.track import KNOT_MPS, Own, TrackConfig, TrackGuide

pytestmark = pytest.mark.unit

S = 1_000_000_000  # ns


@pytest.mark.parametrize(
    "payload",
    [
        {"course_over_ground_deg": 95.0, "turn_radius_m": 200.0},
        {"heading_deg": 10.0, "rate_of_turn_degps": 1.5, "speed_knots": 4.0},
        {"course_over_ground_deg": 95.0},
    ],
)
def test_the_turn_round_trips_through_keelson(payload):
    from google.protobuf import json_format
    from keelson.payloads.NavigationState_pb2 import GuidanceOrder as Proto

    order = GuidanceOrder.from_payload(payload)
    assert order.to_payload() == payload
    back = json_format.MessageToDict(
        json_format.ParseDict(order.to_payload(), Proto()), preserving_proto_field_name=True
    )
    assert GuidanceOrder.from_payload(back) == order


@pytest.mark.parametrize(
    "payload",
    [
        {"course_over_ground_deg": 95.0, "turn_radius_m": 200.0, "rate_of_turn_degps": 1.0},
        {"course_over_ground_deg": 95.0, "turn_radius_m": 0.0},
        {"heading_deg": 95.0, "rate_of_turn_degps": -1.0},
        {"heading_deg": 95.0, "turn_radius_m": float("nan")},
    ],
)
def test_a_turn_that_contradicts_or_is_not_positive_is_refused(payload):
    with pytest.raises(OrderError):
        GuidanceOrder.from_payload(payload)


def test_a_turn_on_any_other_order_is_ignored():
    order = GuidanceOrder.from_payload({"track": {}, "turn_radius_m": 200.0})
    assert order.turn_radius_m is None
    assert order.to_payload() == {"track": {}}


def test_describe_says_how_she_turns():
    assert (
        GuidanceOrder.from_payload(
            {"course_over_ground_deg": 95.0, "turn_radius_m": 200.0}
        ).describe()
        == "course 095.0, turning on 200 m"
    )
    assert (
        GuidanceOrder.from_payload({"heading_deg": 5.0, "rate_of_turn_degps": 1.5}).describe()
        == "heading 005.0, turning at 1.5 deg/s"
    )


def test_a_radius_is_sog_over_r_and_a_rate_is_itself():
    t = TrackGuide()
    own = Own(57.0, 11.0, 0.0, 0.0, 6.0)
    # 6 kn on 200 m: 3.087 m/s / 200 m = 0.01543 rad/s = 0.884 deg/s (53 deg/min).
    assert t.turn_rate_degps(own, radius_m=200.0) == pytest.approx(
        math.degrees(6 * KNOT_MPS / 200.0)
    )
    assert t.turn_rate_degps(own, radius_m=200.0) == pytest.approx(0.884, abs=1e-3)
    assert t.turn_rate_degps(own, radius_m=400.0) == pytest.approx(0.442, abs=1e-3)
    assert t.turn_rate_degps(own, rate_degps=2.0) == 2.0
    assert t.turn_rate_degps(own) is None
    # Stopped: floored at min_sog_for_turn_knots, so she still comes round.
    still = Own(57.0, 11.0, 0.0, None, 0.0)
    assert t.turn_rate_degps(still, radius_m=200.0) == pytest.approx(
        math.degrees(1.0 * KNOT_MPS / 200.0)
    )


def _sail(t: TrackGuide, target: float, rate: float | None, seconds: int, heading=0.0):
    """An ideal hull that points where the helm's setpoint is, one tick a second."""
    steered = []
    for i in range(seconds):
        own = Own(57.0, 11.0, heading, heading, 6.0, 0.0)
        order = t.helm_heading(target, own, rate, i * S)
        steered.append(order.heading_deg)
        heading = order.heading_deg
    return steered


def test_the_setpoint_walks_at_the_rate_and_arrives():
    t = TrackGuide()
    rate = t.turn_rate_degps(Own(57.0, 11.0, 0.0, 0.0, 6.0), radius_m=200.0)
    steered = _sail(t, 90.0, rate, 200)
    assert steered[0] == 0.0  # starts where she points
    steps = [b - a for a, b in zip(steered, steered[1:], strict=False) if b != 90.0]
    assert steps and all(s == pytest.approx(rate) for s in steps)
    assert steered[-1] == 90.0
    # 90 deg at 0.884 deg/s: about 102 s, not one tick.
    assert 100 <= steered.index(90.0) <= 104


def test_a_turn_goes_the_short_way_across_north():
    t = TrackGuide()
    steered = _sail(t, 350.0, 1.0, 30, heading=10.0)
    assert steered[1] == pytest.approx(9.0)  # to port, not 340 deg round to starboard
    assert steered[-1] == pytest.approx(350.0)


def test_without_a_turn_the_setpoint_is_the_target_at_once():
    t = TrackGuide()
    assert _sail(t, 90.0, None, 3) == [90.0, 90.0, 90.0]


def test_a_hull_that_cannot_keep_up_is_never_led_more_than_the_cap():
    t = TrackGuide(TrackConfig(max_turn_lead_deg=30.0))
    for i in range(100):
        order = t.helm_heading(120.0, Own(57.0, 11.0, 0.0, 0.0, 6.0, 0.0), 5.0, i * S)
        assert order.heading_deg <= 30.0 + 1e-9


def test_a_new_turn_after_an_unlimited_order_starts_from_where_she_points():
    t = TrackGuide()
    t.helm_heading(90.0, Own(57.0, 11.0, 0.0), 1.0, 0)
    t.helm_heading(90.0, Own(57.0, 11.0, 0.0), 1.0, S)
    t.helm(45.0, Own(57.0, 11.0, 40.0))  # no turn: forgets the walk
    order = t.helm_heading(180.0, Own(57.0, 11.0, 40.0), 1.0, 2 * S)
    assert order.heading_deg == 40.0
