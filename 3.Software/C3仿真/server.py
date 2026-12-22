"""Local, headless C3 process. JSON lines on loopback, one simulation clock."""
import argparse
import json
import math
import msvcrt
import os
import secrets
from pathlib import Path
import socket
import socketserver
import threading
import time
from simulator import Bench, HERE

SESSION=Path(os.environ['C3_TEST_SESSION']) if 'C3_TEST_SESSION' in os.environ else HERE/'build/session.json'


class Server(socketserver.ThreadingTCPServer):
    daemon_threads=True
    def __init__(self):
        super().__init__(('127.0.0.1',0),Handler)
        self.guard=threading.Lock()
        self.owner=None
        self.model=None
        self.token=secrets.token_hex(16)
        self.settings=dict(mode=0,target=0,volts=48,motor=25,board=25,winding=25)

    def advance(self):
        now=time.perf_counter_ns()
        n=(now-self.clock)//1000000
        if n>0:
            # Do not replay hours of host sleep.
            self.last=self.model.step(min(n,100))
            self.clock+=n*1000000

    def service_actions(self):
        with self.guard:
            self.advance()

    def request(self,client,args):
        with self.guard:
            self.advance()
            op=args['op']
            if op=='set':
                values={**self.settings,**args['values']}
                self.model.set(**values)
                self.settings=values
                return values
            if op=='sample':
                return {k:v if math.isfinite(v) else None for k,v in self.last._asdict().items()}
            if op=='claim':
                if self.owner and self.owner is not client:
                    raise ValueError('virtual CAN already in use')
                self.owner=client
                return 'C3-SIM'
            if op=='frame' and self.owner is client:
                address=int(args['id'])
                data=bytes.fromhex(args['hex'])
                if not 0<=address<=2047 or len(data)>64:
                    raise ValueError('bad CAN FD frame')
                rx=self.model.frame(address,data)
                if (address & 0x780)==0x680 and not rx:
                    for _ in range(32):
                        time.sleep(.001)
                        self.advance()
                        rx=self.model.frame(0xffff)
                        if rx: break
                if not rx:
                    return None
                result=[rx.can_id,rx.data.hex()]
                if args.get("bench") and (address & 0x780) in (0x100,0x400):
                    s=self.last
                    result.append(dict(ms=s.ms,counts=s.counts,rpm=s.rpm if math.isfinite(s.rpm) else None,
                                       torque_nm=s.torque_nm,load_nm=s.load_nm,friction_nm=s.friction_nm,
                                       enabled=s.enabled,state=s.state,errors=s.errors,volts=self.settings["volts"]))
                return result
            raise ValueError('invalid request')


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(10)
        try:
            if self.rfile.readline(80).strip()!=self.server.token.encode(): return
            for line in iter(lambda:self.rfile.readline(2048),b''):
                try:
                    args=json.loads(line)
                    if args=={'op':'stop'}:
                        self.wfile.write(b'true\n')
                        self.server.shutdown()
                        return
                    result=self.server.request(self,args)
                except (ValueError,TypeError,KeyError,OverflowError) as exc:
                    result={'error':str(exc)}
                self.wfile.write(json.dumps(result,allow_nan=False).encode()+b'\n')
        except OSError:
            pass
        finally:
            with self.server.guard:
                if self.server.owner is self: self.server.owner=None


def run(on_ready=None):
    SESSION.parent.mkdir(exist_ok=True)
    with (SESSION.parent/'server.lock').open('a+b') as lock:
        lock.seek(0)
        try: msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
        except OSError: return
        with Server() as server:
            def announce(port):
                tmp=SESSION.with_suffix('.tmp')
                tmp.write_text(json.dumps(dict(pid=os.getpid(),port=port,token=server.token)))
                tmp.replace(SESSION)
            announce(0)
            try:
                server.model=Bench()
                server.last=server.model.step()
                server.clock=time.perf_counter_ns()
                announce(server.server_address[1])
                if on_ready:
                    on_ready(server)
                server.serve_forever(poll_interval=.01)
            finally:
                SESSION.unlink(missing_ok=True)


def query(op,**kwargs):
    cfg=json.loads(SESSION.read_text())
    with socket.create_connection(('127.0.0.1',cfg['port']),2) as conn:
        conn.sendall((cfg['token']+'\n'+json.dumps(dict(op=op,**kwargs))+'\n').encode())
        with conn.makefile('rb') as stream:
            return json.loads(stream.readline())


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('action',choices=['run','sample','stop','set'],default='run',nargs='?')
    parser.add_argument('values',nargs='*')
    args=parser.parse_args()
    if args.action=='run': run()
    elif args.action=='set':
        values={k:float(v) for k,v in (a.split('=',1) for a in args.values)}
        print(query('set',values=values))
    else: print(query(args.action))
