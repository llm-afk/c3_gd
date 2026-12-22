"""Prepare J-Link MCP requests offline and normalize capture files. No probe access."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

HSS = ["axis_fb.fast_tick", "axis_fb.vbus_v", "axis_fb.position_rad", "axis_fb.speed_rad_s",
       "axis_fb.iq_cmd_a", "axis_fb.iq_measured_a", "axis_fb.output_torque_nm",
       "axis_fb.fault_latched", "axis_fb.pwm_enabled",
       *["axis_current_fb.current.i"+p for p in "abc"]]
RTT = struct.Struct("<4s4I8f")
FIELDS = ["sequence","fast_tick","errors","pwm","position_rad","speed_rad_s","torque_nm",
          "vbus_v","iq_ref_a","iq_a","motor_c","driver_c"]


def plan(elf, sdk):
    from elftools.elf.elffile import ELFFile
    sys.path.insert(0,str(sdk.resolve()/"jlink_mcp"))
    from dwarf_variables import DwarfVariables
    with elf.open("rb") as f:
        image=ELFFile(f)
        variables=DwarfVariables(image)
        fields={name:variables.resolve(name) for name in HSS}
        enabled=any(s.name.split(".")[0]=="c3_rtt_buffer" and s["st_size"]==4096
                    for s in image.get_section_by_name(".symtab").iter_symbols())
    return dict(elf=str(elf.resolve()),sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),
                fields=fields,
                read=dict(action="hss",session_id="<session>",rate_hz=1000,duration_ms=2000,items=HSS),
                channel=dict(action="capture",session_id="<session>",buffer_index=1,size=104000,
                             timeout_ms=4000,output_path="capture.bin") if enabled else None)


def records(raw):
    start=raw.find(b"C3R1")
    if start<0 or start>=RTT.size:
        raise ValueError("缺少 C3R1 帧头")
    last_seq=last_tick=None
    elapsed=0
    for offset in range(start,len(raw)-RTT.size+1,RTT.size):
        tag,seq,tick,errors,pwm,*values=RTT.unpack_from(raw,offset)
        if tag!=b"C3R1" or pwm>1 or not all(map(math.isfinite,values)):
            raise ValueError(f"损坏的 RTT 帧 {offset}")
        gap=0
        if last_seq is not None:
            ds=(seq-last_seq)&0xffffffff
            dt=(tick-last_tick)&0xffffffff
            if not 0<ds<2**31 or dt>=2**31:
                raise ValueError("序号或时间回退，分开处理各次上电")
            gap=ds-1
            elapsed+=dt
        yield dict(device_us=elapsed*50,missing=gap,**dict(zip(FIELDS,[seq,tick,errors,pwm,*values])))
        last_seq,last_tick=seq,tick


def normalize(source, out, anchors=None):
    if source.suffix.lower()==".bin":
        rows=list(records(source.read_bytes()))
    else:
        with source.open(encoding="utf-8-sig",newline="") as f:
            rows=[]
            for row in csv.DictReader(f):
                us=int(row.pop("timestamp_us"))
                data={k:float(v) for k,v in row.items()}
                if not data or not all(map(math.isfinite,data.values())) or (rows and us<=rows[-1]["device_us"]):
                    raise ValueError("HSS 时间戳或数据异常")
                rows.append(dict(device_us=us,**data))
    if len(rows)<2:
        raise ValueError("采样不足")
    if anchors:
        x0,y0,x1,y1=anchors
        if x1<=x0 or y1<=y0:
            raise ValueError("对齐锚点顺序错误")
        for row in rows:
            x=row["device_us"]
            row["host_ns"]=y0+round((x-x0)*(y1-y0)/(x1-x0)) if x0<=x<=x1 else None
    with out.open("x",newline="",encoding="utf8") as f:
        w=csv.DictWriter(f,fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)
    return len(rows)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--sdk",type=Path,default=Path.home()/"Desktop/jlink-mcp")
    p.add_argument("--anchors",type=int,nargs=4)
    a=p.parse_args()
    if a.source.suffix==".elf":
        data=plan(a.source,a.sdk)
        with a.output.open("x",encoding="utf8") as f:
            json.dump(data,f,indent=2,ensure_ascii=False)
    else:
        print(normalize(a.source,a.output,a.anchors))
