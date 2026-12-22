"""Raw waveform history and snapshots. No Qt or adapter dependency."""
import numpy as np

from app.communication.channels import HISTORY as CAP

HZ = 1000
LIVE_SPAN = 10.0


class Timeline:
    def __init__(self):
        self.buffer = np.empty((CAP, 6), dtype=np.float32, order="F")
        self.reset()

    def reset(self):
        self.count = 0
        self.frozen = None
        self.span = LIVE_SPAN
        self.manual_y = {}
        self.end = 0.
        self.dirty = True
        self._view = None
        self._times = None

    @property
    def paused(self):
        return self.frozen is not None

    def append(self, rows):
        n = len(rows)
        if not n:
            return
        self.count += n
        data = rows[-CAP:, 1:7]
        start = (self.count - len(data)) % CAP
        first = min(CAP-start, len(data))
        self.buffer[start:start+first] = data[:first]
        if first < len(data):
            self.buffer[:len(data)-first] = data[first:]
        if not self.paused:
            self.end = self.count/HZ
            self.dirty = True

    def toggle_pause(self):
        if self.paused:
            self.frozen = None
            self.span = LIVE_SPAN
            self.manual_y.clear()
            self.end = self.count/HZ
        else:
            self.frozen = self.buffer.copy(), self.count
        self.dirty = True

    def set_range(self, span, end=None):
        if not self.paused:
            return
        self.span = min(CAP/HZ, max(.002, span))
        if end is not None:
            latest = self.frozen[1]/HZ
            earliest = max(0., latest-CAP/HZ)
            self.end = min(latest, max(earliest+self.span, end))
        self.dirty = True

    def visible(self):
        """One independent, immutable view for all three deferred paint events."""
        buf, count = self.frozen if self.paused else (self.buffer, self.count)
        if self.end == count/HZ and self.span == LIVE_SPAN:
            # Converting the left boundary from seconds rounds down a sample
            # for e.g. 10.001 - 10. Keep live and initial pause bit-identical.
            start, stop = max(0, count - round(LIVE_SPAN * HZ)), count
        else:
            start = max(0, count-CAP, int(np.floor((self.end-self.span)*HZ)))
            stop = min(count, int(np.ceil(self.end*HZ))+1)
        key = start, stop
        if self._view is not None and self._view[0] == key:
            return self._view[1]
        # Reuse one immutable time block across rolling frames. Old snapshots
        # retain their original block when a new segment is needed.
        if self._times is None or start < self._base or stop > self._base + len(self._times):
            self._base = max(0, stop-CAP)
            self._times = np.arange(self._base, self._base+2*CAP, dtype=np.float64)/HZ
            self._times.flags.writeable = False
        times = self._times[start-self._base:stop-self._base]
        i = start % CAP
        size = len(times)
        first = min(CAP-i, size)
        # Contiguous per-curve vectors, including when the ring wraps.
        rows = np.empty((size, 6), dtype=buf.dtype, order="F")
        rows[:first] = buf[i:i+first]
        if first < size:
            rows[first:] = buf[:size-first]
        times.flags.writeable = rows.flags.writeable = False
        self._view = key, (times, rows)
        return self._view[1]
