"""The navigation state machine: IDLE -> READY -> UNDERWAY{TRACK, AVOIDING} -> ARRIVED -> ENDED,
with FALLBACK on loss of anything guidance needs (docs/PLAN.md §2).

Pure. ``Gates`` is everything the machine may look at for one tick; ``Conduct.step`` returns the
mode for that tick. Two rules carry the safety case:

- Leaving FALLBACK needs a conn grant with a token other than the one held when it fell back, and
  not one this process issued itself. Pulling the lease must stop the vessel, so a processor that
  may take a free conn must not simply take it back.
- UNDERWAY is entered only with a live conn -- this process's own, or an operator's who has ordered
  it (``directed``) -- a driving authority level, fresh own-ship inputs and a vehicle_control
  mapping that is free or already ours.
- Under an operator's conn it carries out that holder's order and nothing else (keelson
  navigation_conduct, 2026-09-29): the operator keeps the conn and the responsibility. Leaving
  FALLBACK then needs a new order from the live conn holder (``order_serial`` moved on), so a
  lapsed lease or a station taking the helm stops her until someone orders her again.
- As the conn's DEFAULT HOLDER (conduct.default_holder, Ted 2026-11-25) the first rule changes:
  releasing the lease no longer stops her -- the conn comes back to this process and the order in
  force goes on, because "nobody holds it" now means "the ANS does". Stopping her is an order (hold,
  loiter, crash stop) or the E-stop. A FALLBACK is then left by any new order (``orders_taken``
  moved on), whoever gave it, and ARRIVED ends without releasing a conn it keeps by design. A
  station that takes the conn from it is treated as one granted it on request (``directed``), asked
  or not (Ted, 2026-12-19): the order in force goes on under the station's conn.
- A FALLBACK on stale own-ship inputs, or on a station taking the helm, is a pause and not a
  stand-down (Ted, 2026-12-21): once the inputs are fresh again, or the helm is free again (manual
  control released), the order in force goes on -- provided the conn is still under the same
  lease, carried by the holder's order, or has come back to this process as its default holder.
  Any other loss still needs a new order.
"""

from __future__ import annotations

from dataclasses import dataclass

from .state import Mode, SubMode

# The FALLBACK causes that pause the order in force rather than end it.
RESUMABLE = ("inputs", "helm")


@dataclass(frozen=True)
class Gates:
    route: str | None  # the selection's execution token when a plan is selected, else None
    route_reason: str
    guidance: bool
    conn_held: bool
    conn_token: str | None
    conn_self_issued: bool
    may_drive: bool
    authority_note: str
    ownship_fresh: bool
    missing_inputs: tuple[str, ...]
    helm: str  # free | ours | other | unknown
    arrived: bool
    avoiding: bool
    # control.orders.Kind value: track | course_over_ground_deg | heading_deg | hold | go_to
    order: str = "track"
    station_held: bool = False  # a point order holds on its point: go_to arrived, loiter drifting
    # Carrying out the live conn holder's order under that holder's conn (not this process's):
    # an operator holds the lease and has ordered it since it last stood down.
    directed: bool = False
    directed_by: str = ""  # the live holder whose order is carried out, e.g. "ted@roc1"
    order_serial: int = 0  # counts orders from a conn holder, so a new one can be recognised
    conn_holder: str | None = None  # controller_id of the live lease, whoever holds it
    default_holder: bool = False  # conduct.default_holder: it holds the conn whenever nobody does
    orders_taken: int = 0  # counts every order taken, whoever gave it (default_holder's re-arm)


@dataclass(frozen=True)
class Step:
    mode: Mode
    sub_mode: SubMode
    reason: str
    changed: bool
    before: Mode


def _route_arrived(g: Gates) -> bool:
    """Arrival at the route's final waypoint ends only a TRACK order. A course, heading, hold,
    go_to or loiter order is not about the route's end, and a finished route must neither block
    it nor end it; a point order's own arrival is ``station_held``."""
    return g.arrived and g.order == "track"


def _sub_mode(g: Gates) -> SubMode:
    """Accepted advice outranks the order; the order says the rest (keelson.GuidanceOrder)."""
    if g.avoiding:
        return SubMode.AVOIDING
    if g.order == "hold":
        return SubMode.HOLDING
    if g.order in ("go_to", "loiter"):
        # keelson#308/#320: steering while she makes for the position (or back to it), holding
        # once arrived or drifting.
        return SubMode.HOLDING if g.station_held else SubMode.STEERING
    if g.order in ("course_over_ground_deg", "heading_deg"):
        return SubMode.STEERING
    return SubMode.TRACK


class Conduct:
    def __init__(self):
        self.mode = Mode.IDLE
        self.sub_mode = SubMode.UNSPECIFIED
        self.reason = "not started"
        self._fallback_token: str | None = None
        self._fallback_serial = 0
        self._fallback_orders = 0
        self._fallback_cause: str | None = None  # inputs | helm | other
        self._ended_route: str | None = None
        self._under_order = False  # UNDERWAY on the holder's order, not on a conn of its own

    @property
    def under_order(self) -> bool:
        """The last UNDERWAY was on the conn holder's order, not on a conn of its own."""
        return self._under_order

    @property
    def resumable(self) -> bool:
        """In a FALLBACK that pauses the order in force (stale inputs, the helm taken) rather than
        ends it: whoever ordered it is not stood down."""
        return self.mode is Mode.FALLBACK and self._fallback_cause in RESUMABLE

    def step(self, g: Gates) -> Step:
        before, before_sub = self.mode, self.sub_mode
        mode, sub, reason = self._next(g)
        if mode is Mode.FALLBACK and before is not Mode.FALLBACK:
            self._fallback_token = g.conn_token
            self._fallback_serial = g.order_serial
            self._fallback_orders = g.orders_taken
        if mode is Mode.UNDERWAY:
            self._under_order = not g.conn_held
        if mode is Mode.ENDED and before is not Mode.ENDED:
            self._ended_route = g.route
        self.mode, self.sub_mode, self.reason = mode, sub, reason
        return Step(mode, sub, reason, (mode, sub) != (before, before_sub), before)

    def _next(self, g: Gates) -> tuple[Mode, SubMode, str]:
        none = SubMode.UNSPECIFIED
        sub = _sub_mode(g)
        m = self.mode
        if m in (Mode.IDLE, Mode.READY):
            if g.route is None:
                return Mode.IDLE, none, g.route_reason
            if not g.guidance:
                return Mode.READY, none, g.route_reason
            blocker = self._blocker(g)
            if blocker is not None:
                return Mode.READY, none, f"{g.route_reason}; not underway: {blocker}"
            return Mode.UNDERWAY, sub, f"{g.route_reason}; {_acting(g)}"
        if m is Mode.UNDERWAY:
            lost = self._loss(g)
            if lost is not None:
                self._fallback_cause, loss = lost
                return Mode.FALLBACK, none, loss
            if _route_arrived(g):
                return Mode.ARRIVED, none, "final waypoint reached"
            return Mode.UNDERWAY, sub, f"{g.route_reason}; {_acting(g)}"
        if m is Mode.FALLBACK:
            if g.conn_held and g.conn_token != self._fallback_token and not g.conn_self_issued:
                return Mode.READY, none, "conn granted again after fallback"
            if g.directed and not g.conn_held and g.order_serial != self._fallback_serial:
                return Mode.READY, none, f"a new order from the conn holder {g.directed_by}"
            if g.default_holder and g.orders_taken != self._fallback_orders:
                return Mode.READY, none, "a new order after fallback"
            resumed = self._resumes(g)
            if resumed is not None:
                return Mode.READY, none, resumed
            if g.route is None and (not g.conn_held or g.default_holder):
                return Mode.IDLE, none, "fallback cleared: no route selected and conn not held"
            return Mode.FALLBACK, none, self.reason
        if m is Mode.ARRIVED:
            if g.default_holder:
                return Mode.ENDED, none, "arrived; the order is carried out (conn kept: default holder)"
            if not g.conn_held:
                # Under an operator's conn there is no conn of its own to release: it ends at once.
                done = "the conn holder's order is carried out" if self._under_order else None
                return Mode.ENDED, none, f"arrived; {done or 'conn released'}"
            return Mode.ARRIVED, none, "final waypoint reached; releasing the conn"
        if g.route != self._ended_route:
            return Mode.IDLE, none, "voyage ended; the route selection changed"
        return Mode.ENDED, none, self.reason

    @staticmethod
    def _blocker(g: Gates) -> str | None:
        if not g.may_drive:
            return g.authority_note
        if not g.ownship_fresh:
            return f"own-ship inputs missing or stale: {', '.join(g.missing_inputs)}"
        if g.helm == "other":
            return "a station has the helm (the vehicle_control mapping is another controller's)"
        if g.helm == "unknown":
            return "no vehicle_control/v1 responder has answered"
        if not (g.conn_held or g.directed):
            return "conn not held, and the conn holder has given no order"
        if _route_arrived(g):
            return "already at the final waypoint"
        return None

    def _loss(self, g: Gates) -> tuple[str, str] | None:
        """(cause, reason) of a loss that ends UNDERWAY, or None."""
        if g.route is None:
            return "other", f"route no longer selected: {g.route_reason}"
        if not (g.conn_held or g.directed):
            if g.helm == "other":
                return "other", "a station took the helm (the vehicle_control mapping)"
            if not self._under_order:
                return "other", "conn lost"
            if g.conn_holder is None:
                return "other", "the conn holder's lease lapsed"
            return "other", f"the conn is now {g.conn_holder}'s, which has given no order"
        if not g.may_drive:
            return "other", f"authority no longer allows driving: {g.authority_note}"
        if not g.ownship_fresh:
            return "inputs", (
                f"own-ship inputs missing or stale: {', '.join(g.missing_inputs)}; "
                "the order goes on when they are fresh again"
            )
        if g.helm == "other":
            return "helm", (
                "a station took the helm (the vehicle_control mapping); "
                "the order goes on when it is free again"
            )
        return None

    def _resumes(self, g: Gates) -> str | None:
        """Why a paused order goes on now, or None. Everything UNDERWAY needs is back, and the
        conn is in the hands it was in: the same lease of its own, the holder whose order it
        carries out, or (as default holder) back with this process."""
        if self._fallback_cause not in RESUMABLE:
            return None
        if g.route is None or not g.guidance or not g.may_drive:
            return None
        if not g.ownship_fresh or g.helm not in ("free", "ours"):
            return None
        if g.conn_held:
            if not (g.default_holder or g.conn_token == self._fallback_token):
                return None
        elif not g.directed:
            return None
        back = (
            "own-ship inputs are fresh again"
            if self._fallback_cause == "inputs"
            else "the helm is free again"
        )
        return f"{back}: the order in force goes on"


def _acting(g: Gates) -> str:
    """Whose conn it steers under: its own (full automation), or the holder's order."""
    if g.conn_held:
        return f"has the Nav conn; {g.authority_note}"
    return f"carrying out the order of {g.directed_by}; {g.authority_note}"
