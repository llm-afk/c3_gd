"""Decode a stopped GD sweep trace. No device access or motion commands."""
import argparse
import csv
from pathlib import Path
import struct

ROW = struct.Struct("<III6H3hH")
HEADER = "tick,time_s,a_cycles,b_cycles,command_phase_deg,A_raw,B_raw,C_raw,fresh_mask,bus_V,Ia_A,Ib_A,Ic_A,command_V".split(",")

FAST_HZ = 10000

def decode(buf, count, hz=FAST_HZ):
    if not 1 <= count <= 128 or len(buf) < count * ROW.size:
        raise ValueError("invalid trace length or row count")
    previous = -1
    for i in range(count):
        t,ta,tb,phase,a,b,c,mask,bus,ia,ib,ic,mv = ROW.unpack_from(buf,i*ROW.size)
        if t <= previous or (not i and t) or mask > 7:
            raise ValueError("invalid trace, check run ID and byte order")
        previous = t
        yield t,t/hz,ta,tb,phase*360/65536,a,b,c,mask,bus/100,ia/1000,ib/1000,ic/1000,mv/1000

if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw",type=Path)
    parser.add_argument("rows",type=int)
    parser.add_argument("output",type=Path)
    parser.add_argument("--hz",type=int,choices=(10000,15000),default=FAST_HZ)
    args=parser.parse_args()
    records=list(decode(args.raw.read_bytes(),args.rows,args.hz))
    with args.output.open("x",encoding="utf-8-sig",newline="") as f:
        out=csv.writer(f)
        out.writerow(HEADER)
        out.writerows(records)
