"""One Qt producer for targets, one USB producer for feedback. Per connection."""
import multiprocessing as mp
from struct import Struct

HISTORY = 32_000
# Local observation (s), last sent p/v/t, measured p/v/t, temperatures, fault mask.
# Keep the clock and all 32 error bits exact across the process boundary.
ROW = Struct("=10d")


class LatestTarget:
    """A drag replaces all five fields. Never queue intermediate positions."""

    def __init__(self):
        self._guard = mp.Lock()
        self._values = mp.RawArray("d", 5)
        self._revision = mp.RawValue("Q", 0)
        self.latest = (0, None)  # producer-local copy at the instant of a button press
        self._pending = False
        self._seen = 0  # consumer-local

    def write(self, values):
        self.latest = (self.latest[0]+1, tuple(values))
        self._pending = True
        return self.flush()

    def flush(self):
        if not self._pending:
            return True
        # An abruptly terminated worker might own this lock. Qt must not hang.
        if not self._guard.acquire(timeout=.001):
            return False
        try:
            revision, values = self.latest
            self._values[:] = values
            self._revision.value = revision
            self._pending = False
            return True
        finally:
            self._guard.release()

    def discard_through(self, revision):
        self._seen = max(self._seen, revision)

    def take(self, minimum=None):
        # An enable can overtake publication on the other channel. Its copy
        # sets a lower bound, never rolling back a newer target already sent.
        revision, values = minimum or (0, None)
        if self._guard.acquire(False):
            try:
                if self._revision.value > max(self._seen, revision):
                    revision, values = self._revision.value, tuple(self._values)
            finally:
                self._guard.release()
        if revision > self._seen:
            self._seen = revision
            return values
        return None


class SampleRing:
    """Bounded single-writer history. A slow reader catches up to the newest row."""

    def __init__(self, capacity=HISTORY):
        self.capacity = capacity
        self._data = mp.RawArray("B", capacity * ROW.size)
        self._guard = mp.Lock()
        self._written = mp.RawValue("Q", 0)
        self.consumed = self.overwritten = 0  # reader-local counters

    def publish(self, batch):
        # Keep a contended batch in the producer until the next pass.
        if not self._guard.acquire(False):
            return False
        try:
            start = self._written.value
            for i, row in enumerate(batch, start):
                ROW.pack_into(self._data, i % self.capacity * ROW.size, *row)
            self._written.value = start + len(batch)
            return True
        finally:
            self._guard.release()

    @property
    def published(self):
        return self._written.value

    def read(self):
        import numpy as np  # Only Qt needs NumPy. Keep the worker lightweight.

        if not self._guard.acquire(False):
            return None
        try:
            end = self._written.value
            if end == self.consumed:
                return None
            start = max(self.consumed, end - self.capacity)
            source = np.frombuffer(self._data, dtype=np.float64).reshape(self.capacity, -1)
            index = start % self.capacity
            n = end - start
            if index + n <= self.capacity:
                rows = source[index:index+n].copy()
            else:
                rows = np.concatenate((source[index:], source[:index+n-self.capacity]))
            self.overwritten += start - self.consumed
            self.consumed = end
            return rows
        finally:
            self._guard.release()
