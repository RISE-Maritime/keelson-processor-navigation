"""Speed policy: which speed over ground to make, and the throttle for it.

The planned speed of the leg (keelson Route: a waypoint's planned_sog_knots applies to the leg that
leaves it, as route_monitor's ETA reads it), else a configured default. Accepted advice replaces it.
Restricted visibility scales it down (Rule 6/19). Within ``arrival_slowdown_m`` of the final
waypoint it tapers to ``arrival_sog_knots``. The leg's ``sog_max_knots``, the route's
``max_speed_knots`` and the hull's full-ahead speed cap it; ``sog_min_knots`` floors it only while
nothing asked for less.

Throttle is feed-forward on the hull's full-ahead speed plus a proportional correction. No astern:
stopping by reversing the shaft is a manoeuvre, not speed keeping. The correction's loop gain is
``throttle_kp_pct_per_knot * full_ahead_sog_knots / 100``; a hull whose speed follows the throttle
within a tick (Slipway L0) oscillates at a gain of 1 or more, so configuration refuses that.

``SpeedHold`` adds an integral term (2026-12-18). Feed-forward assumes speed is linear in throttle,
which no hull is, and the proportional term alone left a steady error: usv-6m planned 10 kn and
made 6.6. The loop is over ground, so the integral also takes out a current or a wind. It grows only
while the lever is not pinned in the direction of the error (conditional integration), so an
unreachable speed does not wind it up, and it is bounded by ``throttle_integral_limit_pct``.
"""

from __future__ import annotations

from dataclasses import dataclass

from ..world.route import RoutePlan


@dataclass(frozen=True)
class SpeedConfig:
    full_ahead_sog_knots: float
    default_sog_knots: float = 6.0
    arrival_sog_knots: float = 2.0
    arrival_slowdown_m: float = 300.0
    restricted_visibility_factor: float = 0.5
    throttle_kp_pct_per_knot: float = 1.0
    throttle_ki_pct_per_knot_s: float = 0.5
    throttle_integral_limit_pct: float = 60.0


def target_sog(
    cfg: SpeedConfig,
    plan: RoutePlan,
    leg_index: int,
    distance_to_final_m: float,
    restricted_visibility: bool,
    advice_sog_knots: float | None,
) -> tuple[float, str]:
    planned = plan.planned_sog_knots(leg_index)
    if advice_sog_knots is not None:
        sog, why = advice_sog_knots, "accepted advice"
    elif planned is not None and planned > 0:
        sog, why = planned, "planned speed of the leg"
    else:
        sog, why = cfg.default_sog_knots, "default speed (no planned speed)"
    slowed = advice_sog_knots is not None
    if restricted_visibility:
        sog *= cfg.restricted_visibility_factor
        why += ", reduced for restricted visibility"
        slowed = True
    if distance_to_final_m < cfg.arrival_slowdown_m:
        taper = cfg.arrival_sog_knots + (sog - cfg.arrival_sog_knots) * max(
            0.0, distance_to_final_m / cfg.arrival_slowdown_m
        )
        if taper < sog:
            sog, why, slowed = taper, why + ", slowing for the final waypoint", True
    limits = plan.leg(leg_index)
    caps = [cfg.full_ahead_sog_knots, limits.sog_max_knots, plan.limits.max_speed_knots]
    cap = min(c for c in caps if c is not None)
    if sog > cap:
        sog, why = cap, why + f", capped at {cap:g} kn"
    if not slowed and limits.sog_min_knots is not None and sog < limits.sog_min_knots:
        sog, why = limits.sog_min_knots, why + f", raised to the leg minimum {sog:g} kn"
    return max(0.0, sog), why


def throttle_pct(cfg: SpeedConfig, target_knots: float, sog_knots: float | None) -> float:
    feed_forward = 100.0 * target_knots / cfg.full_ahead_sog_knots
    correction = (
        cfg.throttle_kp_pct_per_knot * (target_knots - sog_knots) if sog_knots is not None else 0.0
    )
    if target_knots <= 0.0:
        return 0.0
    return max(0.0, min(100.0, feed_forward + correction))


# A tick that stalled is not integrated whole: its error is stale and would dump a burst.
MAX_STEP_S = 0.5


class SpeedHold:
    """The speed loop's state: feed-forward and P from ``throttle_pct``, plus a bounded integral."""

    def __init__(self, cfg: SpeedConfig):
        self.cfg = cfg
        self.integral_pct = 0.0
        self._last_ns: int | None = None
        self._last_target: float | None = None

    def reset(self) -> None:
        self.integral_pct = 0.0
        self._last_ns = None
        self._last_target = None

    def throttle(self, target_knots: float, sog_knots: float | None, now_ns: int) -> float:
        if target_knots <= 0.0:
            self.reset()
            return 0.0
        base = throttle_pct(self.cfg, target_knots, sog_knots)
        if sog_knots is None:
            # No speed to close on: feed-forward alone, and the integral waits.
            self._last_ns = None
            return max(0.0, min(100.0, base + self.integral_pct))
        if (
            self._last_target is not None
            and abs(target_knots - self._last_target) > self.cfg.full_ahead_sog_knots / 4.0
        ):
            # A large change of speed starts from feed-forward, not from the old speed's trim.
            self.integral_pct = 0.0
        self._last_target = target_knots
        error = target_knots - sog_knots
        if self._last_ns is not None:
            dt = min(MAX_STEP_S, max(0.0, (now_ns - self._last_ns) / 1e9))
            out = base + self.integral_pct
            pinned = (out >= 100.0 and error > 0.0) or (out <= 0.0 and error < 0.0)
            if not pinned:
                limit = self.cfg.throttle_integral_limit_pct
                self.integral_pct += self.cfg.throttle_ki_pct_per_knot_s * error * dt
                self.integral_pct = max(-limit, min(limit, self.integral_pct))
        self._last_ns = now_ns
        return max(0.0, min(100.0, base + self.integral_pct))
