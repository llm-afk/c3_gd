"""Record one existing console session. Never start a console or issue control requests."""
import argparse
import asyncio
import csv
from datetime import datetime, timezone
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
UI = HERE.parent


def dump(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")


def check(s, pid, node, mode, bench):
    if (s["pid"],s["node"],s["mode"])!=(pid,node,mode) or not s["online"] or s["switching"]:
        raise ValueError("会话已切换或断线")
    if s["iap"]["active"] or s["periodic_pdo"]!="mit" or s["feedback"] is None:
        raise ValueError("当前没有新鲜 MIT 反馈")
    b=s["bench"]
    if b["source"]!="platform":
        raise ValueError("数据源不匹配")
    if bench and (b["bench"]!=bench or not all(b.get(k) for k in ("meter","encoder","drive","supply"))):
        raise ValueError("台架选路、仪表或电源数据不完整")


async def capture(client,out,pid,node,mode,seconds,bench=None,config=False):
    async def read(name,**kwargs):
        if name not in ("session_snapshot","pdo_samples","read_parameter"):
            raise ValueError("只读记录")
        r=await asyncio.wait_for(client.call_tool(name,dict(pid=pid,**kwargs)),5)
        if r.is_error:
            raise RuntimeError(str(r.content))
        data=r.structured_content
        if (data["pid"],data["node"],data["mode"])!=(pid,node,mode):
            raise ValueError("节点或会话变化")
        return data

    async def page(**args):
        return await read("pdo_samples",node=node,mode=mode,**args)

    def emit(stream,data):
        stream.write(json.dumps(data,ensure_ascii=False,allow_nan=False)+"\n")
        stream.flush()

    meta=dict(mode=mode,pid=pid,node=node,bench=bench,duration_requested_s=seconds,
              firmware_verified=False,rows=0,status="recording",utc=datetime.now(timezone.utc).isoformat())
    out.mkdir(parents=True,exist_ok=False)
    dump(out/"manifest.json",meta)
    try:
        s=await read("session_snapshot")
        check(s,pid,node,mode,bench)
        first=await page(limit=1)
        stream=first["stream"]
        meta.update(stream=stream,initial_transport_overwritten=first["transport_overwritten"])
        if config:
            sys.path.insert(0,str(UI))
            from app.communication.sdo import ENTRIES
            values={}
            for i,e in ENTRIES.items():
                if e.writable and i not in (0x2002,0x2104):
                    values[hex(i)]=(await read("read_parameter",node=node,mode=mode,index=i))["value"]
            if values["0x2040"]!=node or (await page(limit=1))["stream"]!=stream:
                raise ValueError("参数读取期间节点变化")
            dump(out/"config.json",values)
        with (out/"pdo.csv").open("w",newline="",encoding="utf8") as f, (out/"bench.jsonl").open("w",encoding="utf8") as b:
            cursor=(await page(stream=stream,limit=1))["end"]
            writer=csv.writer(f)
            writer.writerow(["seq","host_ns",*first["fields"][1:]])
            start=time.monotonic()
            last=None
            while True:
                await asyncio.sleep(min(.1,seconds))
                s=await read("session_snapshot")
                emit(b,s)
                check(s,pid,node,mode,bench)
                while True:
                    batch=await page(stream=stream,cursor=cursor,limit=512)
                    if (batch["start"]!=cursor or batch["overwritten"] or batch["stream"]!=stream or
                            batch["transport_overwritten"]!=first["transport_overwritten"]):
                        raise ValueError("采集环形缓冲区溢出或会话变化")
                    for row in batch["rows"]:
                        stamp=round(row[0]*1e9)
                        if last is not None and stamp<last:
                            raise ValueError("主机时间戳回退")
                        writer.writerow([cursor,stamp,*row[1:]])
                        last=stamp
                        cursor+=1
                        meta["rows"]+=1
                    if cursor!=batch["cursor"]:
                        raise ValueError("样本序号不连续")
                    if cursor==batch["end"]:
                        break
                f.flush()
                if time.monotonic()-start>=seconds:
                    break
        if not meta["rows"]:
            raise ValueError("没有采集到新样本")
        meta.update(status="complete",elapsed_s=time.monotonic()-start)
    except BaseException as e:
        meta.update(status="incomplete",error=repr(e))
        raise
    finally:
        dump(out/"manifest.json",meta)
    return meta


async def main():
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
    p=argparse.ArgumentParser()
    p.add_argument("--pid",required=True,type=int)
    p.add_argument("--node",required=True,type=int)
    p.add_argument("--mode",default="hardware",choices=["hardware"])
    p.add_argument("--seconds",type=float,default=10)
    p.add_argument("--bench",choices=["500","50"])
    p.add_argument("--config",action="store_true",help="另外发起逐项 SDO 读取")
    a=p.parse_args()
    if not 0<a.seconds<=3600 or not 1<=a.node<=127:
        p.error("duration or node out of bounds")
    out=HERE/"results"/datetime.now(timezone.utc).strftime("capture-%Y%m%dT%H%M%S.%fZ")
    print(out,flush=True)
    params=StdioServerParameters(command=sys.executable,args=["-B",str(UI/"app/mcp_server.py")])
    async with stdio_client(params) as pipes, ClientSession(*pipes) as cl:
        await cl.initialize()
        print(await capture(cl,out,**vars(a)))


if __name__=="__main__":
    asyncio.run(main())
