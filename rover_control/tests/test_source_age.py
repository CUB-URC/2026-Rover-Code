"""Offline specification of missing time and session semantics.

Only records and intervals. No transport, mode transitions or control output.
Numbers are fixtures. A clock bound must be independently established.
"""

from dataclasses import dataclass, replace
import random
import unittest

MS = 1_000_000
MAX_AGE = 150 * MS
MAX_ERROR = 2 * MS


@dataclass(frozen=True)
class Session:
    writer: str
    run: int
    boot: int
    grant: int


@dataclass(frozen=True)
class Window:
    session: Session
    opened: int
    closes: int
    last_seq: int


@dataclass(frozen=True)
class Clock:
    # Local time in ns = source time + offset, within +/- bound.
    session: Session
    offset: int
    bound: int
    valid_from: int
    valid_until: int


@dataclass(frozen=True)
class Sample:
    session: Session
    seq: int
    source_ns: int
    ttl_ns: int


def verdict(window, clock, sample, now):
    """Return a reason or the exclusive local expiry of this record."""
    if sample.session != window.session or clock.session != window.session:
        return "session"
    if not (0 <= window.last_seq < sample.seq) or sample.source_ns < 0:
        return "order"
    if not 0 <= clock.bound <= MAX_ERROR or sample.ttl_ns <= 0:
        return "bounds"
    if not window.opened <= now < window.closes:
        return "grant"
    center = sample.source_ns + clock.offset
    low, high = center - clock.bound, center + clock.bound
    if low < clock.valid_from or now >= clock.valid_until:
        return "mapping"
    if low <= window.opened:
        return "pre-grant"
    if high > now:
        return "possible future"
    deadline = min(low + min(MAX_AGE, sample.ttl_ns),
                   clock.valid_until, window.closes)
    return "expired" if now >= deadline else deadline


class AgeContract(unittest.TestCase):
    def setUp(self):
        self.session = Session("station-A", 4, 9, 2)
        self.window = Window(self.session, 2_000 * MS, 6_000 * MS, 11)
        self.clock = Clock(self.session, 35 * MS, MS, 0, 7_000 * MS)
        self.now = 5_000 * MS
        self.fresh = Sample(self.session, 12, self.now - 55 * MS, MAX_AGE)

    def check(self, **kw):
        return verdict(self.window, self.clock, replace(self.fresh, **kw), self.now)

    def test_queue_delay(self):
        self.assertEqual(self.check(), self.now + 129 * MS)
        self.assertEqual(self.check(source_ns=2_965 * MS), "expired")

    def test_worst_case_and_exact_boundary(self):
        self.assertEqual(self.check(ttl_ns=21 * MS), "expired")
        self.assertEqual(self.check(ttl_ns=21 * MS + 1), self.now + 1)
        self.assertEqual(self.check(ttl_ns=2000 * MS), self.now + 129 * MS)
        self.assertEqual(self.check(ttl_ns=0), "bounds")
        self.assertEqual(self.check(source_ns=4_965 * MS), "possible future")
        self.assertEqual(self.check(source_ns=1_966 * MS), "pre-grant")

    def test_no_renewal_by_relabeling(self):
        self.assertEqual(self.check(seq=11), "order")
        for name, value in vars(self.session).items():
            other = replace(self.session, **{name: "B" if name == "writer" else value + 1})
            self.assertEqual(self.check(session=other), "session")
            self.assertEqual(verdict(self.window, replace(self.clock, session=other),
                                     self.fresh, self.now), "session")

    def test_mapping_and_permission_also_bound_the_deadline(self):
        self.clock = replace(self.clock, valid_until=self.now + 5 * MS)
        self.assertEqual(self.check(), self.now + 5 * MS)
        self.window = replace(self.window, closes=self.now + 3 * MS)
        self.assertEqual(self.check(), self.now + 3 * MS)
        self.clock = replace(self.clock, valid_until=self.now)
        self.assertEqual(self.check(), "mapping")
        self.clock = replace(self.clock, bound=MAX_ERROR + 1)
        self.assertEqual(self.check(), "bounds")
        self.window = replace(self.window, closes=self.now)
        self.clock = replace(self.clock, bound=0)
        self.assertEqual(self.check(), "grant")

    def test_true_age_within_assumed_error(self):
        rng = random.Random(497)
        checked = 0
        for _ in range(10000):
            true_time = self.now - rng.randint(-10 * MS, 250 * MS)
            uncertainty = rng.randint(0, MAX_ERROR)
            clock = replace(self.clock, bound=uncertainty)
            source = true_time - clock.offset + rng.randint(-uncertainty, uncertainty)
            sample = replace(self.fresh, source_ns=source, ttl_ns=rng.randint(1, 250 * MS))
            result = verdict(self.window, clock, sample, self.now)
            if isinstance(result, int):
                checked += 1
                self.assertTrue(self.window.opened < true_time <= self.now < result)
                self.assertLessEqual(result, true_time + min(MAX_AGE, sample.ttl_ns))
        self.assertGreater(checked, 2000)

    def test_counterexample_for_an_unjustified_error_bound(self):
        # A clock 200 ms farther ahead than its reported interval can make
        # an old sample pass. An unverified mapping cannot support this policy.
        true_time = self.fresh.source_ns + self.clock.offset - 200 * MS
        self.assertGreater(self.now - true_time, MAX_AGE)
        self.assertIsInstance(self.check(), int)


if __name__ == "__main__":
    unittest.main()
