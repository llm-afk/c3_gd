"""Isolated stdio MCP -> Qt -> virtual CAN -> firmware/bench commissioning."""
import asyncio
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

HERE = Path(__file__).resolve().parent


async def exercise(ui,pid,log):
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
    params = StdioServerParameters(command=sys.executable,args=["-B",str(ui/"app/mcp_server.py")])
    async with stdio_client(params) as streams, ClientSession(*streams) as cl:
        await cl.initialize()

        async def call(name, **kwargs):
            args = {"pid":pid, **kwargs}
            if name.startswith("sim_"):
                args["node"] = 1
            result = await cl.call_tool(name,args)
            if result.is_error:
                raise RuntimeError((name,result.content))
            data = result.structured_content
            assert data["pid"] == pid and data["mode"] == "simulation"
            if name.startswith("sim_"):
                log.append(dict(tool=name,args=args,reply=data))
            return data

        async def point(label, predicate=lambda b,f:True):
            for _ in range(100):
                s = await call("session_snapshot")
                b,f = s["bench"],s["feedback"]
                if f and b["encoder"] and predicate(b,f):
                    assert s["node"]==1 and b["source"]=="simulation"
                    page = await call("pdo_samples",node=1,mode="simulation",limit=512)
                    assert page["rows"] and page["cursor"]==page["end"]
                    log.append(dict(point=label,snapshot=s,raw=page))
                    print(label,b["encoder"]["sim_ms"],b["pwm_enabled"],b["encoder"]["rpm"],f,flush=True)
                    return s
                await asyncio.sleep(.1)
            raise AssertionError((label,s))

        async def action(name):
            r = await call("sim_motor_action",action=name)
            assert r["accepted"],r

        async def target(v=0,kd=0):
            r = await call("sim_mit",position_rad=0,speed_rad_s=v,torque_nm=0,kp=0,kd=kd)
            assert r["published"]==[0,v,0,0,kd]

        async def bench(load=0,v=48):
            r = await call("sim_bench",load_nm=load,volts=v)
            assert r["volts"]==v and r["target"]==load

        async def read(i):
            return (await call("sim_read_parameter",index=i))["value"]

        await point("initial",lambda b,f:not b["pwm_enabled"] and not f["fault_mask"])
        for args in [dict(node=2,action="enable"),dict(node=1,action="invalid")]:
            assert (await cl.call_tool("sim_motor_action",dict(pid=pid,**args))).is_error
        await target()
        await bench()
        # Read the entire configuration, including fields hidden by the compact UI.
        sys.path.insert(0,str(ui))
        from app.communication import sdo
        config = {}
        for idx,entry in sdo.ENTRIES.items():
            if entry.writable and idx not in (0x2002,0x2104):
                config[hex(idx)] = (await call("read_parameter",mode="simulation",node=1,index=idx))["value"]
        log.append(dict(configuration=config))
        assert config["0x2040"]==1
        assert (await cl.call_tool("read_parameter",dict(pid=pid,node=1,mode="hardware",index=0x2102))).is_error
        if os.environ.get("C3_REPORT_DIR"):
            sys.path.insert(0,str(HERE.parent/"验收"))
            from record import capture
            recorded=await capture(cl,Path(os.environ["C3_REPORT_DIR"])/"capture",pid,1,
                                   "simulation",1,bench="500",config=True)
            assert recorded["rows"]>50 and recorded["status"]=="complete"
        old = await read(0x2279)
        for val in (21,old):
            await call("sim_write_parameter", index=0x2279,value=str(val))
            assert await read(0x2279)==val
        for op,idx in [("calibrate",0x2102),("identify",0x2103),("zero",0x2101)]:
            await action(op)
            if op != "zero":
                mode = "calibration" if op=="calibrate" else "identification"
                observed = False
                for _ in range(480):
                    view = await call("session_snapshot")
                    trace = view["task_trace"]
                    if view["periodic_pdo"] == mode:
                        assert view["feedback"] is None and view["online"]
                        observed = True
                    if trace and trace["success"] is not None and view["periodic_pdo"]=="mit":
                        break
                    await asyncio.sleep(.08)
                print("TRACE",trace,flush=True)
                assert observed and trace and trace["success"] and trace["pages"]>1,trace
                assert (trace["samples"]==[256,256,64] if op=="calibrate" else
                        min(trace["samples"])>100 and "—" not in trace["detail"]),trace
            else:
                await asyncio.sleep(.4)
            assert await read(idx)==2,op
            await point(op,lambda b,f:not b["pwm_enabled"] and not f["fault_mask"])
        assert abs(await read(0x2300)-.0458)<.002
        await action("enable")
        await point("enable",lambda b,f:b["pwm_enabled"])
        for load,v in [(0,4),(3,4),(3,-4)]:
            await bench(load)
            await target(v,5)
            await asyncio.sleep(1.3)
            expected=(5*v-((load+.3) if v>0 else -(load+.3)))/5.35
            await point(f"{load} Nm / {v} rad/s",lambda b,f:b["pwm_enabled"] and
                        abs(f["speed_rad_s"]-expected)<.15 and abs(b["encoder"]["rpm"]-expected*9.5493)<2
                        and abs(b["meter"]["torque_nm"]+b["drive"]["load_nm"]-.2*expected)<.1
                        and abs(f["torque_nm"]-b["meter"]["torque_nm"]-b["drive"]["friction_nm"])<.15
                        and not f["fault_mask"])
        await bench()
        await target(0,5)
        await point("brake",lambda b,f:abs(b["encoder"]["rpm"])<.2 and abs(f["speed_rad_s"])<.05)
        await action("disable")
        await target()
        await point("disable",lambda b,f:not b["pwm_enabled"])
        await action("enable")
        await point("rearm",lambda b,f:b["pwm_enabled"])
        await bench(v=19)
        await point("undervoltage",lambda b,f:not b["pwm_enabled"] and f["fault_mask"]==16)
        await call("sim_motor_action",action="enable")
        await asyncio.sleep(.3)
        await point("blocked",lambda b,f:not b["pwm_enabled"] and f["fault_mask"]==16)
        await bench()
        await asyncio.sleep(.4)
        await action("clear")
        await asyncio.sleep(.6)
        await point("recovered",lambda b,f:not b["pwm_enabled"] and not f["fault_mask"] and not b["errors"])
        assert await read(0x2504)==await read(0x2505)==0


def run(log):
    os.environ["QT_QPA_PLATFORM"]="offscreen"
    with tempfile.TemporaryDirectory() as root:
        d=Path(root)/"C3仿真"
        d.mkdir()
        for f in [*HERE.glob("*.py"),HERE/"bench.c"]:
            shutil.copy(f,d)
        ui=d.parent/"电机测试软件"
        shutil.copytree(HERE.parent/"电机测试软件"/"app",ui/"app")
        f=d/"simulator.py"
        f.write_text(f.read_text(encoding="utf8").replace("HERE.parents[1] / '2.Firmware'",
                     "Path("+repr((HERE.parents[1]/"2.Firmware").as_posix())+")"),encoding="utf8")
        # Capture requests at the isolated virtual driver, independent of GUI counters.
        wire = d/"wire.txt"
        server_file = d/"server.py"
        hook = '                rx=self.model.frame(address,data)'
        source = server_file.read_text(encoding="utf8")
        assert hook in source
        server_file.write_text(source.replace(hook, hook+
            '\n                if address in (0x101,0x401,0x601):'
            '\n                    with open("wire.txt","a") as log: log.write(f"{address:x} {data.hex()}\\n")'),encoding="utf8")
        server=subprocess.Popen([sys.executable,"-B","server.py"],cwd=d)
        gui=None
        try:
            for _ in range(600):
                time.sleep(.1)
                if server.poll() is not None:
                    raise RuntimeError("simulator exited")
                session=d/"build/session.json"
                if session.exists() and json.loads(session.read_text())["port"]:
                    break
            else:
                raise TimeoutError("simulator startup")
            gui=subprocess.Popen([sys.executable,"-B","-m","app.ui.window","--sim"],cwd=ui)
            for _ in range(150):
                if f"C3MotorUI-{gui.pid}" in os.listdir(r"\\.\pipe"):
                    break
                time.sleep(.1)
            asyncio.run(asyncio.wait_for(exercise(ui,gui.pid,log),150))
            frames = [row.split() for row in wire.read_text().splitlines() if len(row.split())==2]
            for kind,cmd in [(1,"f1"),(2,"f2")]:
                begin = frames.index(["601","2b022000"+cmd+"000000"])+1
                end = next(i for i in range(begin,len(frames)) if frames[i][0]=="101")
                pages = frames[begin:end]
                assert len(pages)>1 and all(a=="401" and b.startswith(f"02{kind:02x}") for a,b in pages)
                assert len(pages)==next(e["snapshot"]["task_trace"]["pages"] for e in log
                                        if e.get("point")==("calibrate" if kind==1 else "identify"))
                log.append(dict(wire_task=kind,trace_queries=len(pages),mit=0,sdo=0,resumed=True))
                print("wire",log[-1],flush=True)
        finally:
            if gui and gui.poll() is None:
                gui.terminate()
                gui.wait(5)
            if server.poll() is None:
                subprocess.run([sys.executable,"-B","server.py","stop"],cwd=d,timeout=5)
                server.wait(5)


if __name__=="__main__":
    report=dict(source="simulation",passed=False,events=[])
    try:
        run(report["events"])
        report["passed"]=True
    finally:
        out=Path(os.environ.get("C3_REPORT_DIR",HERE/"results"))
        out.mkdir(exist_ok=True)
        (out/"mcp_cycle.json").write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf8")
