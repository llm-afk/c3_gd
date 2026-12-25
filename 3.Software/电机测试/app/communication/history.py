"""Short raw CAN history, independent of GUI pause and decimation."""
import uuid
import numpy as np

FIELDS = ("host_s","target_rad","target_rad_s","target_nm","position_rad","speed_rad_s",
          "torque_nm","motor_c","driver_c","fault_mask")


class History:
    def __init__(self, capacity=8192):
        self.rows = np.empty((capacity,len(FIELDS)),dtype=np.float64)
        self.reset()

    def reset(self):
        self.end = 0
        self.stream = uuid.uuid4().hex

    def append(self, rows):
        if not len(rows):
            return
        self.end += len(rows)
        last = rows[-len(self.rows):]
        first = (self.end-len(last)) % len(self.rows)
        n = min(len(last),len(self.rows)-first)
        self.rows[first:first+n] = last[:n]
        if n < len(last):
            self.rows[:len(last)-n] = last[n:]

    def page(self, stream="", cursor=-1, limit=256):
        if stream and stream != self.stream:
            raise ValueError("采集会话已改变")
        if not 1 <= limit <= 512 or not -1 <= cursor <= self.end:
            raise ValueError("采集范围无效")
        if cursor >= 0 and not stream:
            raise ValueError("续读需要 stream")
        if cursor < 0:
            cursor = max(0,self.end-limit)
        start = max(cursor,self.end-len(self.rows))
        stop = min(start+limit,self.end)
        data = self.rows[np.arange(start,stop) % len(self.rows)]
        if not np.isfinite(data).all():
            raise ValueError("非有限反馈")
        return dict(stream=self.stream, start=start, cursor=stop, end=self.end,
                    overwritten=start-cursor, fields=FIELDS, rows=data.tolist())
