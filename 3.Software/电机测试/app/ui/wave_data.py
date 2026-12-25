"""Read-only waveform projections for HSS and RTT. No GUI or device dependencies."""
import numpy as np


class Samples:
    """One bounded stream. The first lap needs no duplicate samples."""

    def __init__(self, width):
        self.limit = min(500_000, 3_000_000 // width)
        self.data = np.empty((0, width), order="F")
        self._peaks = [PeakCache() for _ in range(width-1)]
        self.pos = self.size = self.written = 0

    def append(self, rows):
        if not len(rows):
            return
        n = self.limit
        if not len(self.data):
            self.data = np.empty((2 * n, self.data.shape[1]), order="F")
        self.written += len(rows)
        rows = rows[-n:]
        a = self.pos
        length = min(len(rows), n-a)
        self.data[a:a+length] = rows[:length]
        # Once full, the extra copy lets a wrapped window stay a single slice.
        if self.size == n:
            self.data[n+a:n+a+length] = rows[:length]
        extra = len(rows)-length
        if extra:
            self.data[:extra] = self.data[n:n+extra] = rows[length:]
        self.pos = (a+len(rows)) % n
        self.size = min(self.size+len(rows), n)

    def view(self):
        if self.size < self.limit:
            return self.data[:self.size]
        return self.data[self.pos:self.pos+self.limit]

    def without_channel(self, channel):
        """Copy the remaining live columns directly, retaining absolute sample IDs."""
        source = self.view()
        result = Samples(source.shape[1]-1)
        if self.size:
            column = channel+1
            result.data = np.empty((2*result.limit, source.shape[1]-1), order="F")
            result.data[:self.size, :column] = source[:, :column]
            result.data[:self.size, column:] = source[:, column+1:]
            result.size, result.pos = self.size, self.size % result.limit
        result.written = self.written
        return result

    def project(self, channel, data, pixels, first_sample):
        return self._peaks[channel].select(data[:, 0], data[:, channel+1], pixels, first_sample)


def visible_rows(rows, start, end):
    """Include neighbours on both edges, even when zoomed between two samples."""
    if not len(rows) or rows[0, 0] > end or rows[-1, 0] < start:
        return 0, rows[:0]
    first, last = np.searchsorted(rows[:, 0], (start, end), side="right")
    begin = max(0, first-1)
    return begin, rows[begin:last+1]


class PeakCache:
    """One channel, one window of extrema. Absolute sample IDs never change value."""

    def __init__(self):
        self.step = self.start = 0
        self.pairs = np.empty((0, 2), dtype=np.intp)
        self._key = self._result = None

    def select(self, x, y, pixels, first_sample=0):
        size = len(y)
        step = round(size / max(pixels, 1))
        if step < 4:
            return x, y
        head = (-first_sample) % step
        count = (size-head) // step
        if count < 1:
            return x, y
        # A vertical pan, highlight or exposure often requests exactly the same
        # samples. Cache only gathered copies, never aliases of a writable ring.
        key = first_sample, size, step
        if key == self._key:
            return self._result

        first = first_sample + head
        end = head + count*step
        # Reuse the intersection in either direction when scrolling or panning.
        offset = (first-self.start)//step
        old, new = max(0, offset), max(0, -offset)
        keep = min(count-new, len(self.pairs)-old) if step == self.step else 0
        if keep <= 0:
            keep = new = 0
        left, right = head+new*step, head+(new+keep)*step
        if (left and not np.isfinite(y[:left]).all()) or (
                right < size and not np.isfinite(y[right:]).all()):
            return x, y
        if count != keep or old or len(self.pairs) != count:
            pairs = np.empty((count, 2), dtype=np.intp)
            if keep:
                pairs[new:new+keep] = self.pairs[old:old+keep]
            if new:
                self._fill(pairs[:new], y[head:left], first, step)
            if right < end:
                self._fill(pairs[new+keep:], y[right:end], first_sample+right, step)
            self.start, self.step, self.pairs = first, step, pairs

        # Keep both incomplete ends raw. Avoid temporary concatenation, including
        # the duplicate endpoints and equal min/max pairs in constant signals.
        middle = self.pairs.ravel()
        prefix = head or int(middle[0] != first_sample)
        tail = end if end < size else size - int(middle[-1] != first_sample+size-1)
        indices = np.empty(prefix+len(middle)+size-tail, dtype=np.intp)
        if prefix:
            indices[:prefix] = np.arange(prefix)
        np.subtract(middle, first_sample, out=indices[prefix:prefix+len(middle)])
        if tail < size:
            indices[prefix+len(middle):] = np.arange(tail, size)
        if (self.pairs[:, 0] == self.pairs[:, 1]).any():
            indices = indices[np.diff(indices, prepend=-1) != 0]
        xx, yy = x[indices], y[indices]
        xx.flags.writeable = yy.flags.writeable = False
        self._key, self._result = key, (xx, yy)
        return self._result

    @staticmethod
    def _fill(pairs, samples, first, step):
        blocks = samples.reshape(-1, step)
        offsets = np.arange(first, first+len(samples), step, dtype=np.intp)
        a, b = blocks.argmin(1), blocks.argmax(1)
        np.minimum(a, b, out=pairs[:, 0])
        np.maximum(a, b, out=pairs[:, 1])
        pairs += offsets[:, None]
