"""Read-only CAN FD task trace. A missing reply retries the same point offset."""
import struct
import math
from app.can_driver.frame import CanFrame


class TraceReader:
    def __init__(self, kind, node, ticket, now):
        self.kind, self.node, self.ticket = kind, node, ticket
        self.offset = 0
        self.epoch = None
        self.next = now + .015
        self.expires = now + 1.0
        self.finished = False
        self.started = now
        self.version = 2
        self.dt = None

    def query(self, now):
        if now >= self.next:
            self.next = now + .060
            if self.epoch is None and now-self.started >= .16:
                self.version = 1
            return CanFrame(0x400+self.node, struct.pack("<BBH",self.version,self.kind,self.offset))

    def accept(self, data, now):
        if len(data) != 64:
            return
        ver,kind,start,op,stage,error,n,epoch,total,direction,dt = struct.unpack_from("<BBH4BIHBB",data)
        cal = kind == 1
        offset = 40 if ver == 2 else 32
        if (ver != self.version or kind != self.kind or start != self.offset or op > 5 or
                stage > (5 if cal else 6) or epoch & 1 or total > (640 if cal else 5120)
                or start+n > total or n > (64-offset)//(2 if cal else 4) or (not cal and (dt not in (5,40) or
                    total > 25600//dt or self.dt not in (None,dt)))):
            return
        if self.epoch is None:
            if op == 0 or (op == 2 and now-self.started < .08):
                return
            self.epoch = epoch
        if epoch != self.epoch:
            self.finished = True
            return {"message":"检测到新任务，已停止读取上次过程"}
        results = struct.unpack_from("<4f",data,16)
        if not all(map(math.isfinite,results)):
            return
        dq = struct.unpack_from("<ff",data,32) if ver == 2 else None
        if dq and not all(map(math.isfinite,dq)):
            dq = None
        points = struct.unpack_from(f"<{n if cal else n*2}h",data,offset)
        self.dt = dt
        self.offset += n
        self.finished = op in (2,3,4,5) and self.offset == total
        self.next = now + (.001 if self.offset < total else .030 if cal else .004)
        self.expires = now + 1
        return dict(sample_ms=dt/10,stage=stage,op=op,error=error,results=results,start=start,
                    points=points,dq=dq,elapsed_s=now-self.started,direction=direction,finished=self.finished,epoch=epoch)
