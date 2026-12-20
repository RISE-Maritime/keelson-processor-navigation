"""What a restarted process needs to go on with the order it was carrying out (conduct.on_restart).

Pure: a ``Kept`` record to and from a JSON-able dict. Reading and writing the file is the
app's (``nav.state_file``). The order is kept as the GuidanceOrder it was, plus the waypoint she
was making for, so a resumed track order rejoins there -- on a direct leg from wherever she is by
then -- rather than starting the route again from its first leg.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace

from ..control.orders import GuidanceOrder, Kind

VERSION = 1


@dataclass(frozen=True)
class Kept:
    order: GuidanceOrder
    voyage_id: str | None
    ordered_by: str
    making_for: str | None  # the waypoint id she was sailing for, track orders only
    conn_holder: str | None  # who held the conn when last written
    alive_ns: int  # when the process last wrote it: how fresh it is

    def resumable(self) -> GuidanceOrder:
        """The order to take again: a track order rejoins at the waypoint she was making for."""
        if self.order.kind is Kind.TRACK and self.making_for is not None:
            return replace(self.order, resume_from_waypoint_id=self.making_for)
        return self.order


def encode(kept: Kept) -> dict:
    order = asdict(kept.order)
    order["kind"] = kept.order.kind.value
    if kept.order.position is not None:
        order["position"] = list(kept.order.position)
    return {
        "version": VERSION,
        "order": order,
        "voyage_id": kept.voyage_id,
        "ordered_by": kept.ordered_by,
        "making_for": kept.making_for,
        "conn_holder": kept.conn_holder,
        "alive_ns": kept.alive_ns,
    }


def decode(doc: dict) -> Kept:
    """The record, or ValueError for anything this version did not write."""
    if not isinstance(doc, dict) or doc.get("version") != VERSION:
        raise ValueError(f"not a version {VERSION} conduct state")
    raw = doc.get("order")
    if not isinstance(raw, dict):
        raise ValueError("no order")
    known = {f.name for f in fields(GuidanceOrder)}
    unknown = set(raw) - known
    if unknown:
        raise ValueError(f"unknown order field(s): {sorted(unknown)}")
    args = dict(raw)
    args["kind"] = Kind(args.get("kind", Kind.TRACK.value))
    if args.get("position") is not None:
        lat, lon = args["position"]
        args["position"] = (float(lat), float(lon))
    alive = doc.get("alive_ns")
    if not isinstance(alive, int):
        raise ValueError("no alive_ns")
    return Kept(
        order=GuidanceOrder(**args),
        voyage_id=doc.get("voyage_id"),
        ordered_by=str(doc.get("ordered_by") or ""),
        making_for=doc.get("making_for"),
        conn_holder=doc.get("conn_holder"),
        alive_ns=alive,
    )
