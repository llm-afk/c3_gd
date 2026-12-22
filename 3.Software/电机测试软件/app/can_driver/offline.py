"""Transport client only. Never probes a physical CAN adapter."""
import json
import os
import socket
import time
from pathlib import Path
from collections import deque
from .frame import CanFrame

SESSION=Path(os.environ["C3_TEST_SESSION"]) if "C3_TEST_SESSION" in os.environ else Path(__file__).resolve().parents[3]/'C3仿真'/'build'/'session.json'


class OfflineBus:
    serial_number='C3-SIM'
    def __init__(self,**options):
        if not SESSION.is_file():
            raise OSError('仿真未启动')
        try: cfg=json.loads(SESSION.read_text())
        except ValueError as e: raise OSError('仿真配置不可用') from e
        if not cfg['port']: raise OSError('正在编译仿真模型')
        self.conn=socket.create_connection(('127.0.0.1',cfg['port']),.8)
        self.conn.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        self.stream=self.conn.makefile('rb')
        self.pending=deque()
        self.next_sample=0
        self.bench_sample=None
        try:
            self.conn.sendall(cfg['token'].encode()+b'\n')
            if self.call(op='claim')!=self.serial_number: raise OSError('仿真握手失败')
        except Exception:
            self.close()
            raise

    def call(self,**message):
        self.conn.sendall(json.dumps(message).encode()+b'\n')
        line=self.stream.readline(2048)
        if not line: raise OSError('仿真已停止')
        reply=json.loads(line)
        if message["op"]=="set" and isinstance(reply,dict) and "error" not in reply: return reply
        if isinstance(reply,dict): raise OSError(reply.get('error','仿真异常'))
        return reply

    def send(self,frame):
        now=time.perf_counter_ns()
        extra={"bench":True} if (frame.can_id & 0x780) in (0x100,0x400) and now>=self.next_sample else {}
        response=self.call(op='frame',id=frame.can_id,hex=frame.data.hex(),**extra)
        if extra:
            self.next_sample=now+50_000_000
            if response and len(response)==3:
                self.bench_sample=dict(response[2],laptop_ns=time.perf_counter_ns())
        if response:
            self.pending.append(CanFrame(response[0],bytes.fromhex(response[1])))

    def recv(self,timeout=0):
        return self.pending.popleft() if self.pending else None

    def close(self):
        self.stream.close()
        self.conn.close()
