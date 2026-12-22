"""The guidance order in force: ``keelson.GuidanceOrder`` (NavigationState.proto, keelson#282,
go_to from keelson#308).

The frame is the field, as in vehicle_navigation's SteeringOrder: an order is track, a course over
ground, a heading, hold or a position to make for, never a number with a separate discriminator.
The same type is given by ``set_guidance_order`` and ``load_route`` and reported in
``navigation_state.guidance_order``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum


class OrderError(ValueError):
    """A guidance order that cannot be taken up as given."""


class Kind(StrEnum):
    TRACK = "track"
    COURSE = "course_over_ground_deg"
    HEADING = "heading_deg"
    HOLD = "hold"
    GOTO = "go_to"
    DP = "dynamic_positioning"  # keelson#320
    LOITER = "loiter"  # keelson#320


@dataclass(frozen=True)
class GuidanceOrder:
    kind: Kind = Kind.TRACK
    value_deg: float | None = None  # COURSE and HEADING only
    resume_from_waypoint_id: str | None = None  # TRACK only
    speed_knots: float | None = None
    position: tuple[float, float] | None = None  # GOTO, DP, LOITER: (lat, lon)
    arrival_radius_m: float | None = None  # GOTO only; None = the configured default
    radius_m: float | None = None  # LOITER only: how far she may drift
    return_speed_knots: float | None = None  # LOITER only; None = the configured default
    walk_speed_knots: float | None = None  # DP only; value_deg is DP's heading
    # keelson#324, TRACK only: sail parallel to the legs (+ starboard), in metres or as a share of
    # the leg's corridor on that side; sail the route backwards.
    offset_m: float | None = None
    offset_fraction: float | None = None
    reverse: bool = False
    speed_factor: float | None = None  # the planned speed times this (keelson#324)
    # keelson#493, TRACK only: sail the route as a circuit, closing from its last waypoint to its
    # first, round and round; arrival never ends the voyage.
    repeat: bool = False
    # keelson#500, COURSE and HEADING only: how she turns onto it -- on a circle of this radius over
    # the ground, or at this rate of turn. At most one; None = her own way (unlimited).
    turn_radius_m: float | None = None
    turn_rate_degps: float | None = None

    @property
    def steers_off_track(self) -> bool:
        return self.kind in (Kind.COURSE, Kind.HEADING, Kind.GOTO, Kind.DP, Kind.LOITER)

    @property
    def point(self) -> bool:
        """An order to make for a position: go_to, dynamic_positioning, loiter."""
        return self.kind in (Kind.GOTO, Kind.DP, Kind.LOITER)

    def to_payload(self) -> dict:
        """Protobuf JSON mapping of keelson.GuidanceOrder."""
        if self.kind is Kind.TRACK:
            track = {}
            if self.resume_from_waypoint_id is not None:
                track["resume_from_waypoint_id"] = self.resume_from_waypoint_id
            if self.offset_m is not None:
                track["cross_track_offset_m"] = self.offset_m
            if self.offset_fraction is not None:
                track["cross_track_offset_fraction"] = self.offset_fraction
            if self.reverse:
                track["reverse"] = True
            if self.repeat:
                track["repeat"] = True
            payload: dict = {"track": track}
        elif self.kind is Kind.HOLD:
            payload = {"hold": {}}
        elif self.kind is Kind.GOTO:
            lat, lon = self.position
            go_to: dict = {"position": {"latitude_deg": lat, "longitude_deg": lon}}
            if self.arrival_radius_m is not None:
                go_to["arrival_radius_m"] = self.arrival_radius_m
            payload = {"go_to": go_to}
        elif self.kind is Kind.DP:
            dp: dict = {"position": _coordinate(self.position)}
            if self.value_deg is not None:
                dp["heading_deg"] = self.value_deg
            if self.walk_speed_knots is not None:
                dp["walk_speed_knots"] = self.walk_speed_knots
            payload = {"dynamic_positioning": dp}
        elif self.kind is Kind.LOITER:
            loiter: dict = {"position": _coordinate(self.position), "radius_m": self.radius_m}
            if self.return_speed_knots is not None:
                loiter["return_speed_knots"] = self.return_speed_knots
            payload = {"loiter": loiter}
        else:
            payload = {self.kind.value: self.value_deg}
            if self.turn_radius_m is not None:
                payload["turn_radius_m"] = self.turn_radius_m
            elif self.turn_rate_degps is not None:
                payload["rate_of_turn_degps"] = self.turn_rate_degps
        if self.speed_knots is not None:
            payload["speed_knots"] = self.speed_knots
        if self.speed_factor is not None:
            payload["speed_plan_factor"] = self.speed_factor
        return payload

    @classmethod
    def from_payload(cls, payload: dict) -> GuidanceOrder:
        """From the protobuf JSON mapping. Raises OrderError for anything that is not exactly one
        frame with a usable value: an order with no frame is almost always a caller that failed to
        set the field it meant to, so it is refused rather than read as TRACK."""
        frames = [k for k in Kind if k.value in payload]
        if len(frames) != 1:
            raise OrderError(
                "a guidance order needs exactly one of track, course, heading, hold, go_to, "
                "dynamic_positioning, loiter"
            )
        kind = frames[0]
        speed = payload.get("speed_knots")
        if speed is not None:
            speed = float(speed)
            if not math.isfinite(speed) or speed < 0:
                raise OrderError(f"speed_knots must be a finite, non-negative number, not {speed}")
        factor = payload.get("speed_plan_factor")
        if factor is not None:
            if speed is not None:
                raise OrderError("an order names speed_knots or speed_plan_factor, not both")
            factor = float(factor)
            if not math.isfinite(factor) or factor <= 0:
                raise OrderError(f"speed_plan_factor must be greater than 0, not {factor}")
        if kind is Kind.TRACK:
            track = payload["track"] or {}
            resume = track.get("resume_from_waypoint_id")
            off_m = track.get("cross_track_offset_m")
            off_f = track.get("cross_track_offset_fraction")
            if off_m is not None and off_f is not None:
                raise OrderError("a track names cross_track_offset_m or _fraction, not both")
            if off_m is not None:
                off_m = float(off_m)
                if not math.isfinite(off_m):
                    raise OrderError("cross_track_offset_m must be finite")
            if off_f is not None:
                off_f = float(off_f)
                if not math.isfinite(off_f) or not -1.0 <= off_f <= 1.0:
                    raise OrderError(f"cross_track_offset_fraction must be in -1..1, not {off_f}")
            return cls(
                Kind.TRACK,
                None,
                resume or None,
                speed,
                offset_m=off_m or None,
                offset_fraction=off_f or None,
                reverse=bool(track.get("reverse", False)),
                speed_factor=factor,
                repeat=bool(track.get("repeat", False)),
            )
        if kind is Kind.HOLD:
            return cls(Kind.HOLD, None, None, speed)
        if kind is Kind.GOTO:
            return cls._go_to(payload["go_to"] or {}, speed)
        if kind is Kind.DP:
            return cls._dp(payload["dynamic_positioning"] or {}, speed)
        if kind is Kind.LOITER:
            return cls._loiter(payload["loiter"] or {}, speed)
        value = float(payload[kind.value])
        if not math.isfinite(value) or not 0.0 <= value < 360.0:
            raise OrderError(f"{kind.value} must be in [0, 360), not {value}")
        radius = _positive("turn_radius_m", payload.get("turn_radius_m"))
        rate = _positive("rate_of_turn_degps", payload.get("rate_of_turn_degps"))
        if radius is not None and rate is not None:
            raise OrderError("an order names turn_radius_m or rate_of_turn_degps, not both")
        return cls(kind, value, None, speed, turn_radius_m=radius, turn_rate_degps=rate)

    @classmethod
    def _go_to(cls, go_to: dict, speed: float | None) -> GuidanceOrder:
        position = _position("go_to", go_to)
        radius = go_to.get("arrival_radius_m")
        if radius is not None:
            radius = float(radius)
            if not math.isfinite(radius) or radius < 0:
                raise OrderError(f"go_to arrival_radius_m must be non-negative, not {radius}")
        return cls(Kind.GOTO, None, None, speed, position, radius)

    @classmethod
    def _dp(cls, dp: dict, speed: float | None) -> GuidanceOrder:
        position = _position("dynamic_positioning", dp)
        heading = dp.get("heading_deg")
        if heading is not None:
            heading = float(heading)
            if not math.isfinite(heading) or not 0.0 <= heading < 360.0:
                raise OrderError(
                    f"dynamic_positioning heading_deg must be in [0, 360), not {heading}"
                )
        walk = _positive("dynamic_positioning walk_speed_knots", dp.get("walk_speed_knots"))
        return cls(Kind.DP, heading, None, speed, position, walk_speed_knots=walk)

    @classmethod
    def _loiter(cls, loiter: dict, speed: float | None) -> GuidanceOrder:
        position = _position("loiter", loiter)
        radius = _positive("loiter radius_m", loiter.get("radius_m"))
        if radius is None:
            raise OrderError("loiter needs a radius_m greater than 0")
        back = _positive("loiter return_speed_knots", loiter.get("return_speed_knots"))
        return cls(
            Kind.LOITER, None, None, speed, position, radius_m=radius, return_speed_knots=back
        )

    def describe(self) -> str:
        speed = f" at {self.speed_knots:g} kn" if self.speed_knots is not None else ""
        if self.kind is Kind.TRACK:
            resume = (
                f" from waypoint {self.resume_from_waypoint_id}"
                if self.resume_from_waypoint_id
                else ""
            )
            reverse = " reversed" if self.reverse else ""
            reverse += " repeating" if self.repeat else ""
            if self.offset_m:
                side = "STBD" if self.offset_m > 0 else "PORT"
                offset = f", {side} {abs(self.offset_m):g} m"
            elif self.offset_fraction:
                side = "STBD" if self.offset_fraction > 0 else "PORT"
                offset = f", {side} {abs(self.offset_fraction) * 100:g} % of the corridor"
            else:
                offset = ""
            trim = (
                f", plan {(self.speed_factor - 1) * 100:+g} %"
                if self.speed_factor is not None
                else ""
            )
            return f"track{reverse}{resume}{offset}{speed}{trim}"
        if self.kind is Kind.HOLD:
            return "hold"
        if self.kind is Kind.DP:
            lat, lon = self.position
            hdg = f" heading {self.value_deg:05.1f}" if self.value_deg is not None else ""
            return f"dynamic positioning at {lat:.5f}, {lon:.5f}{hdg}"
        if self.kind is Kind.LOITER:
            lat, lon = self.position
            return f"loiter {self.radius_m:g} m round {lat:.5f}, {lon:.5f}{speed}"
        if self.kind is Kind.GOTO:
            lat, lon = self.position
            within = (
                f" within {self.arrival_radius_m:g} m" if self.arrival_radius_m is not None else ""
            )
            return f"go to {lat:.5f}, {lon:.5f}{within}{speed}"
        frame = "course" if self.kind is Kind.COURSE else "heading"
        if self.turn_radius_m is not None:
            turn = f", turning on {self.turn_radius_m:g} m"
        elif self.turn_rate_degps is not None:
            turn = f", turning at {self.turn_rate_degps:g} deg/s"
        else:
            turn = ""
        return f"{frame} {self.value_deg:05.1f}{speed}{turn}"


def _coordinate(position: tuple[float, float]) -> dict:
    lat, lon = position
    return {"latitude_deg": lat, "longitude_deg": lon}


def _position(frame: str, body: dict) -> tuple[float, float]:
    position = body.get("position") or {}
    try:
        lat = float(position["latitude_deg"])
        lon = float(position["longitude_deg"])
    except (KeyError, TypeError, ValueError) as exc:
        raise OrderError(f"{frame} needs a position with latitude_deg and longitude_deg") from exc
    if not (math.isfinite(lat) and -90.0 <= lat <= 90.0):
        raise OrderError(f"{frame} latitude_deg must be in [-90, 90], not {lat}")
    if not (math.isfinite(lon) and -180.0 <= lon <= 180.0):
        raise OrderError(f"{frame} longitude_deg must be in [-180, 180], not {lon}")
    return lat, lon


def _positive(name: str, value) -> float | None:
    if value is None:
        return None
    v = float(value)
    if not math.isfinite(v) or v <= 0:
        raise OrderError(f"{name} must be greater than 0, not {v}")
    return v


TRACK = GuidanceOrder()
