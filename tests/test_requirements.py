"""Every requirement in sim/validation.py, run closed-loop against the plant model."""
import pytest

from sim.validation import CASES


@pytest.mark.parametrize("case", CASES, ids=[f"{c.req}-{c.title.replace(' ', '_')}" for c in CASES])
def test_requirement(case):
    measures, _ = case.fn()
    failed = [f"{m.name}: measured {m.text()}, limit {m.limit}" for m in measures if not m.ok]
    assert not failed, f"{case.req} {case.title}\n" + "\n".join(failed)
