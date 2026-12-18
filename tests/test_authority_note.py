"""The authority note is read by an operator (NavigationState.reason): the level in words."""

from __future__ import annotations

import pytest

from nav.conduct.authority import REMOTE_CONTROLLED, in_force, level_words
from nav.conduct.fsm import Conduct
from nav.conduct.state import Mode
from nav.world.latch import Sample

pytestmark = pytest.mark.unit

NOW = 10_000_000_000


def test_a_level_reads_as_words():
    assert level_words("AUTHORITY_LEVEL_REMOTE_CONTROLLED") == "remote controlled"
    assert level_words("AUTHORITY_LEVEL_FULL_AUTONOMOUS") == "full autonomous"


def test_a_fixed_level_still_says_it_is_fixed_by_configuration():
    note = in_force(None, NOW, 5.0, REMOTE_CONTROLLED)
    assert note.level == REMOTE_CONTROLLED
    assert note.note == "authority set by configuration: remote controlled"
    assert "AUTHORITY_LEVEL_" not in note.note


def test_a_heard_level_names_its_source():
    sample = Sample(value="AUTHORITY_LEVEL_FULL_AUTONOMOUS", received_ns=NOW)
    note = in_force(sample, NOW, 5.0, None)
    assert note.note == "authority: full autonomous (operational_authority)"


def test_absence_and_staleness_are_unchanged():
    assert in_force(None, NOW, 5.0, None).note == "no operational_authority heard"
    old = Sample(value=REMOTE_CONTROLLED, received_ns=0)
    assert in_force(old, NOW, 5.0, None).note == "operational_authority is stale"


def test_underway_under_her_own_conn_reads_for_an_operator():
    from tests.test_fsm import GOOD

    c = Conduct()
    for _ in range(5):
        step = c.step(GOOD)
        if step.mode is Mode.UNDERWAY:
            break
    assert step.mode is Mode.UNDERWAY, step.reason
    assert step.reason == (
        "monitoring declared route from source slipway; has the Nav conn; "
        "authority set by configuration: remote controlled"
    )
