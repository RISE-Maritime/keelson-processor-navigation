"""The speed loop holds speed over ground on a hull that is not linear, and against a current."""

from __future__ import annotations

import pytest

from nav.guidance.speed import SpeedConfig, SpeedHold, throttle_pct

pytestmark = pytest.mark.unit

FULL = 25.0
CFG = SpeedConfig(full_ahead_sog_knots=FULL)  # the defaults: kp 1, ki 0.5, limit 60
TICK_NS = 100_000_000  # 10 Hz, as guidance ticks


class Hull:
    """First order, tau 4 s; through the water 25 kn * lever^1.5, over ground plus a current.
    Like usv-6m's: 40 % lever makes 6.3 kn, not 40 % of full ahead, so P alone falls short."""

    def __init__(self, current_knots: float = 0.0):
        self.stw = 0.0
        self.current = current_knots

    def step(self, throttle: float, dt: float = 0.1) -> float:
        target = FULL * (throttle / 100.0) ** 1.5
        self.stw += (target - self.stw) * dt / 4.0
        return self.sog

    @property
    def sog(self) -> float:
        return self.stw + self.current


def run(hold, hull, target, seconds, t0_ns=0):
    now, sog, levers = t0_ns, hull.sog, []
    for _ in range(int(seconds * 10)):
        lever = hold.throttle(target, sog, now)
        levers.append(lever)
        sog = hull.step(lever)
        now += TICK_NS
    return sog, levers, now


def test_proportional_alone_leaves_a_steady_error():
    hull = Hull()
    sog = hull.sog
    for _ in range(600):
        sog = hull.step(throttle_pct(CFG, 10.0, sog))
    assert 10.0 - sog > 2.0


def test_the_integral_takes_it_out():
    sog, _, _ = run(SpeedHold(CFG), Hull(), 10.0, 60)
    assert abs(sog - 10.0) < 0.2


@pytest.mark.parametrize("current", [-1.5, 1.5])
def test_it_holds_speed_over_ground_against_a_current(current):
    sog, _, _ = run(SpeedHold(CFG), Hull(current), 10.0, 90)
    assert abs(sog - 10.0) < 0.2


def test_an_unreachable_speed_does_not_wind_it_up():
    hold, hull = SpeedHold(CFG), Hull()
    _, levers, now = run(hold, hull, 30.0, 60)
    assert levers[-1] == 100.0
    assert hold.integral_pct <= CFG.throttle_integral_limit_pct
    # Within the same order band (no reset by a large change), 22 kn is reached without hangover.
    sog, _, _ = run(hold, hull, 22.0, 30, now)
    assert abs(sog - 22.0) < 0.5


def test_a_large_change_of_speed_starts_from_feed_forward():
    hold, hull = SpeedHold(CFG), Hull()
    _, _, now = run(hold, hull, 10.0, 60)
    assert hold.integral_pct > 5.0
    hold.throttle(22.0, hull.sog, now)
    assert hold.integral_pct == pytest.approx(0.0, abs=0.1)


def test_zero_target_is_no_throttle_and_clears():
    hold = SpeedHold(CFG)
    run(hold, Hull(), 10.0, 20)
    assert hold.throttle(0.0, 8.0, 99 * TICK_NS) == 0.0
    assert hold.integral_pct == 0.0


def test_reset_clears_and_a_stalled_tick_is_not_integrated_whole():
    hold = SpeedHold(CFG)
    hold.throttle(10.0, 5.0, 0)
    hold.throttle(10.0, 5.0, 60 * 1_000_000_000)  # a minute's stall: half a second counted
    assert hold.integral_pct == pytest.approx(0.5 * 5.0 * 0.5)
    hold.reset()
    assert hold.integral_pct == 0.0
